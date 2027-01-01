/**
 * @file output/atsc.c
 * @brief ATSC 1.0 (8-VSB) television output module: writes the received MPEG
 * transport stream to standard output or a file.
 */

#include "app_context.h"
#include "argparse.h"
#include "config/constants.h"
#include "libatsc.h"
#include "log.h"
#include "mem_arena.h"
#include "module.h"
#include "module_registry.h"
#include "platform.h"
#include "ring_buffer.h"
#include "signal_handler.h"
#include "thread_manager.h"
#include "utilities.h"
#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#define STATION_INTERVAL_SEC 30
#define STATION_WAIT_SEC 2 // for more channels, before showing some
#define STREAM_BUFFER_BYTES (8 * 1024 * 1024) // about 3 seconds
#define STREAM_WRITE_BYTES (256 * ATSC_TS_PACKET_BYTES)

// --- Private Data ---
typedef struct {
  AtscReceiver *receiver;
  FILE *stream;
  uint64_t bytes_written;

  // The stream is written by its own thread, so that a player that has not
  // started reading yet does not hold up the receiver.
  RingBuffer *stream_buffer;
  ThreadManager writer;
  bool input_can_wait;
  bool drop_reported;

  // Status reporting, used only by the output thread
  AtscStatus last_status;
  double last_status_time;
  AtscStation shown_station;
  double last_station_time; // when it was shown
  double unchanged_time;    // when there was last nothing new to show
  double power_sum;         // of the samples since the last status
  size_t power_count;
  // Bit error ratio, of the readings since the signal was found
  double ber_sum, ber_min, ber_max;
  int ber_count;
} AtscOutputContext;

// --- Helper Functions ---

// The number of the US broadcast channel centred on a frequency, or 0.
static int rf_channel(double hz) {
  static const struct {
    int first, last;
    double first_mhz; // centre
  } bands[] = {{2, 4, 57}, {5, 6, 79}, {7, 13, 177}, {14, 36, 473}};
  for (size_t band = 0; band < sizeof bands / sizeof bands[0]; band++) {
    long offset = lround((hz / 1e6 - bands[band].first_mhz) / 6);
    if (offset >= 0 && offset <= bands[band].last - bands[band].first &&
        fabs(hz / 1e6 - bands[band].first_mhz - 6.0 * (double)offset) < 1)
      return bands[band].first + (int)offset;
  }
  return 0;
}

static void *writer_thread(void *arg) {
  AtscOutputContext *data = (AtscOutputContext *)arg;
  uint8_t packets[STREAM_WRITE_BYTES];
  size_t bytes;

  while ((bytes = ring_buffer_read(data->stream_buffer, packets,
                                   sizeof packets)) > 0) {
    if (fwrite(packets, 1, bytes, data->stream) != bytes ||
        fflush(data->stream) != 0) {
      if (errno == EPIPE)
        log_info("ATSC: The program reading the transport stream has closed.");
      else
        log_error("ATSC: Failed to write transport stream: %s",
                  strerror(errno));
      ring_buffer_shutdown(data->stream_buffer);
      break;
    }
    data->bytes_written += bytes;
  }
  return NULL;
}

// Writes what is still buffered and ends the writer thread.
// Returns false if writing has failed.
static bool finish_writing(AtscOutputContext *data) {
  ring_buffer_drain(data->stream_buffer);
  thread_manager_join_all(&data->writer);
  return ring_buffer_get_state(data->stream_buffer) !=
         RING_BUFFER_STATE_SHUTDOWN;
}

// Runs on a receiver thread.
static bool buffer_packets(const uint8_t *packets, size_t bytes, void *user) {
  AtscOutputContext *data = (AtscOutputContext *)user;

  if (data->input_can_wait)
    ring_buffer_wait_for_threshold(
        data->stream_buffer,
        ring_buffer_get_capacity(data->stream_buffer) - 1 - bytes);
  if (ring_buffer_write(data->stream_buffer, packets, bytes) == bytes)
    return true;

  RingBufferState state = ring_buffer_get_state(data->stream_buffer);
  if (state == RING_BUFFER_STATE_DRAINING ||
      state == RING_BUFFER_STATE_SHUTDOWN)
    return false;
  if (!data->drop_reported) {
    log_warn("ATSC: The transport stream is not being read fast enough, "
             "dropping packets.");
    data->drop_reported = true;
  }
  return true;
}

static bool is_same_station(const AtscStation *station,
                            const AtscStation *other) {
  return station->id_known == other->id_known &&
         station->transport_stream_id == other->transport_stream_id &&
         station->channel_count == other->channel_count &&
         station->missing_channels == other->missing_channels &&
         memcmp(station->channels, other->channels, sizeof other->channels) ==
             0;
}

static void show_station(AtscOutputContext *data, const AtscStation *station) {
  log_info("ATSC: Transport stream ID: %d (0x%04X)",
           station->transport_stream_id, station->transport_stream_id);
  for (int index = 0; index < station->channel_count; index++) {
    const AtscChannel *channel = &station->channels[index];
    const char *audio_marker =
        channel->service_type == ATSC_AUDIO_SERVICE ? " (AUDIO ONLY)" : "";
    const char *hidden_marker = channel->hidden ? " (HIDDEN)" : "";
    if (channel->long_name[0])
      log_info("ATSC: Channel %d.%d: %s (%s)%s%s", channel->major,
               channel->minor, channel->name, channel->long_name, audio_marker,
               hidden_marker);
    else
      log_info("ATSC: Channel %d.%d: %s%s%s", channel->major, channel->minor,
               channel->name, audio_marker, hidden_marker);
  }
  for (int index = 0; index < station->missing_channels; index++)
    log_info("ATSC: Channel ?.?: unknown");
  data->shown_station = *station;
}

// Shows the station with all its channels each time more of them are decoded,
// and repeats it now and then while there is a signal.
static void report_station(AtscOutputContext *data, const AtscStation *station,
                           bool measured, double now) {
  bool changed = !is_same_station(station, &data->shown_station);
  if (!changed)
    data->unchanged_time = now;

  bool due;
  if (changed) { // on a good signal what is missing follows at once
    bool complete =
        station->channel_count > 0 && station->missing_channels == 0;
    due = complete || now - data->unchanged_time >= STATION_WAIT_SEC;
  } else {
    due = station->id_known && measured &&
          now - data->last_station_time >= STATION_INTERVAL_SEC;
  }
  if (due) {
    show_station(data, station);
    data->last_station_time = now;
  }
}

// The share of bits that arrived wrong, in the packets that could be corrected,
// or -1 if there were none.
static double bit_error_ratio(uint64_t corrected_bits, uint64_t decoded_bits) {
  return decoded_bits > 0 ? (double)corrected_bits / (double)decoded_bits : -1;
}

static void report_ber(AtscOutputContext *data, double ber) {
  if (ber < 0) {
    log_info("ATSC: BER: n/a");
    return;
  }
  data->ber_min = data->ber_count > 0 ? fmin(data->ber_min, ber) : ber;
  data->ber_max = data->ber_count > 0 ? fmax(data->ber_max, ber) : ber;
  data->ber_sum += ber;
  data->ber_count++;
  log_info("ATSC: BER: %f, avg: %f, min: %f, max: %f", ber,
           data->ber_sum / data->ber_count, data->ber_min, data->ber_max);
}

static void report_packets(const AtscStatus *status, const AtscStatus *last) {
  log_info("ATSC: Packets: %" PRIu64 " good, %" PRIu64 " corrected, %" PRIu64
           " bad",
           status->good_packets - last->good_packets,
           status->corrected_packets - last->corrected_packets,
           status->bad_packets - last->bad_packets);
}

// How far the search for the channels is. It starts over after each decode.
static void report_psip(const AtscStatus *status) {
  log_info("ATSC: PSIP search: %d, copies: %d, confidence: %.0f%%",
           status->psip_decodes + 1, status->psip_copies,
           100 * status->psip_confidence);
}

static void add_power(AtscOutputContext *data, const float complex *samples,
                      size_t count) {
  double sum = 0;
  for (size_t i = 0; i < count; i++) {
    float real = crealf(samples[i]), imaginary = cimagf(samples[i]);
    sum += (double)(real * real + imaginary * imaginary);
  }
  data->power_sum += sum;
  data->power_count += count;
}

static void report_status(AtscOutputContext *data) {
  AtscStatus status;
  atsc_get_status(data->receiver, &status);

  double now = platform_get_time();
  bool measured = status.state == ATSC_STATE_LOCKED ||
                  status.state == ATSC_STATE_BELOW_VIDEO_THRESHOLD;
  report_station(data, &status.station, measured, now);

  bool changed = status.state != data->last_status.state;
  if (!changed && now - data->last_status_time < CONSOLE_UPDATE_INTERVAL_SEC)
    return;

  if (changed || !measured) {
    log_info("ATSC: %s", atsc_state_text(status.state));
  } else {
    log_info("ATSC: dBFS: %.1f",
             utility_calculate_dbfs(
                 (float)(data->power_sum / (double)data->power_count)));
    log_info("ATSC: MER: %.1f dB", status.mer_db);
    if (status.state == ATSC_STATE_LOCKED)
      report_ber(data,
                 bit_error_ratio(
                     status.corrected_bits - data->last_status.corrected_bits,
                     status.decoded_bits - data->last_status.decoded_bits));
    log_info("ATSC: Carrier: %+.0f Hz, clock: %+.1f ppm", status.carrier_hz,
             status.clock_ppm);
    if (status.state == ATSC_STATE_LOCKED)
      report_packets(&status, &data->last_status);
    else
      report_psip(&status);
  }
  if (!measured) {
    data->ber_sum = 0;
    data->ber_count = 0;
  }
  data->power_sum = 0;
  data->power_count = 0;
  data->last_status = status;
  data->last_status_time = now;
}

static bool check_rate(double sample_rate) {
  const char *problem = atsc_rate_error(sample_rate);
  if (problem)
    log_error("ATSC: %s", problem);
  return !problem;
}

// --- Module Implementation ---

static bool output_atsc_validate_options(AppContext *app) {
  AppConfig *config = (AppConfig *)app->config;
  config->baseband_sample_format.format = CF32;

  // The file is only opened in initialize(), as a later check may still reject
  // the options.
  return utility_verify_output_path(config,
                                    config->output_module.resolved_path);
}

static bool output_atsc_initialize(ModuleContext *context) {
  AppContext *app = context->app;

  // Resampling up cannot restore bandwidth that was never captured, so a slower
  // input has to be fast enough by itself.
  double input_rate = context->config->input_sample_rate_hz;
  double baseband_rate = app->dsp.process_chain_sample_rate_hz;
  if (!check_rate(input_rate < baseband_rate ? input_rate : baseband_rate)) {
    log_error("ATSC: Input rate is %.15g Hz, baseband rate is %.15g Hz.",
              input_rate, baseband_rate);
    return false;
  }

  AtscOutputContext *data = (AtscOutputContext *)mem_arena_alloc(
      &app->process_chain.setup_arena, sizeof(AtscOutputContext), true);
  if (!data)
    return false;

  const char *path = context->config->output_module.resolved_path;
  if (path) {
    data->stream = platform_file_open_write(path);
    if (!data->stream) {
      log_error("ATSC: Error opening output file %s: %s", path,
                strerror(errno));
      return false;
    }
  } else if (platform_set_binary_mode(stdout)) {
    data->stream = stdout;
  } else {
    log_error("ATSC: Failed to set binary mode on stdout: %s", strerror(errno));
    return false;
  }

  data->input_can_wait =
      app->process_chain_mode == PROCESS_CHAIN_MODE_SYNCHRONOUS_PULL;
  data->stream_buffer =
      ring_buffer_create(STREAM_BUFFER_BYTES, &app->process_chain.setup_arena);
  if (!data->stream_buffer)
    return false;

  data->receiver = atsc_create(baseband_rate, buffer_packets, data);
  if (!data->receiver) {
    log_fatal("ATSC: Failed to start the receiver.");
    return false;
  }
  thread_manager_init(&data->writer);
  if (!thread_manager_spawn(&data->writer, "atsc_writer", PRIORITY_NORMAL,
                            writer_thread, data)) {
    atsc_destroy(data->receiver);
    return false;
  }
  app->module.output_private_data = data;
  return true;
}

// Runs after an input discontinuity (e.g. an overrun).
static void output_atsc_reset(ModuleContext *context) {
  AtscOutputContext *data =
      (AtscOutputContext *)context->app->module.output_private_data;
  atsc_reset(data->receiver);
}

static void output_atsc_flush(ModuleContext *context) {
  AppContext *app = context->app;
  AtscOutputContext *data =
      (AtscOutputContext *)app->module.output_private_data;
  if (is_shutdown_requested())
    return;
  bool finished = atsc_finish(data->receiver);
  if (!finish_writing(data) || !finished)
    request_forceful_shutdown("ATSC: Could not write the end of the stream.",
                              app);
}

static size_t output_atsc_write_chunk(ModuleContext *context,
                                      const void *buffer, size_t input_bytes) {
  AtscOutputContext *data =
      (AtscOutputContext *)context->app->module.output_private_data;

  const float complex *samples = (const float complex *)buffer;
  size_t count = input_bytes / sizeof *samples;
  if (count == 0 || !atsc_push(data->receiver, samples, count))
    return 0;
  add_power(data, samples, count);
  report_status(data);
  return input_bytes;
}

static void output_atsc_cleanup(ModuleContext *context) {
  AppContext *app = context->app;
  AtscOutputContext *data =
      (AtscOutputContext *)app->module.output_private_data;
  if (!data)
    return;

  AtscStatus status;
  atsc_get_status(data->receiver, &status);
  finish_writing(data);
  atsc_destroy(data->receiver);
  data->receiver = NULL;
  thread_manager_destroy(&data->writer);
  ring_buffer_destroy(data->stream_buffer);
  if (data->stream != stdout && fclose(data->stream) != 0)
    log_error("ATSC: Failed to finish the output file: %s", strerror(errno));

  // The latest channels may still have been waiting for more to follow.
  if (!is_same_station(&status.station, &data->shown_station))
    show_station(data, &status.station);
  double ber = bit_error_ratio(status.corrected_bits, status.decoded_bits);
  char ber_text[16] = "n/a";
  if (ber >= 0)
    snprintf(ber_text, sizeof ber_text, "%f", ber);
  log_info("ATSC: Total packets: %" PRIu64 " good, %" PRIu64
           " corrected, %" PRIu64 " bad, BER: %s, lock lost %" PRIu64 " times.",
           status.good_packets, status.corrected_packets, status.bad_packets,
           ber_text, status.lock_losses);
  atomic_store_explicit(&app->stats.final_output_size_bytes,
                        (int_least64_t)data->bytes_written,
                        memory_order_relaxed);
}

static void output_atsc_get_summary_info(const ModuleContext *context,
                                         SummaryInfo *info) {
  const AppConfig *config = context->config;
  utility_add_summary_item(info, "Output Type", "ATSC 1.0 TV (MPEG-TS to %s)",
                           config->output_module.path_arg ? "file" : "stdout");
  int channel =
      rf_channel(config->rf_freq_hz - config->sdr_general.frequency_offset_hz);
  if (channel)
    utility_add_summary_item(info, "RF Channel", "%d", channel);
}

// clang-format off
static const struct argparse_option output_atsc_cli_options[] = {
        OPT_GROUP("ATSC 1.0 Television Output (atsc)"),
        OPT_GROUP(" (Writes an MPEG transport stream to the output file, or to stdout without one)"),
        OPT_GROUP(" (No module-specific options)"),
};
// clang-format on

static const struct argparse_option *output_atsc_get_cli_options(int *count) {
  *count = sizeof(output_atsc_cli_options) / sizeof(output_atsc_cli_options[0]);
  return output_atsc_cli_options;
}

// A rate of 0 means the input's native rate, which is what the receiver wants:
// it resamples as part of its matched filter.
static void output_atsc_get_pipeline_requirements(
    const struct AppConfig *config, double *rate, SampleFormat *format,
    float *gain, struct OutputAgcConfig *agc) {
  *rate = config->baseband_sample_rate.rate_hz;
  *format = config->baseband_sample_format.format;
  *gain = config->dsp.baseband_gain;
  *agc = config->dsp.baseband_agc;
}

static OutputModuleInterface s_output_atsc_api = {
    .get_pipeline_requirements = output_atsc_get_pipeline_requirements,
    .validate_options = output_atsc_validate_options,
    .initialize = output_atsc_initialize,
    .reset = output_atsc_reset,
    .flush = output_atsc_flush,
    .write_chunk = output_atsc_write_chunk,
    .cleanup = output_atsc_cleanup,
    .get_summary_info = output_atsc_get_summary_info,
};

// --- Auto-Registration ---
static void __attribute__((constructor)) register_module(void) {
  Module m = {
      .name = "atsc",
      .type = MODULE_TYPE_OUTPUT,
      .payload = PAYLOAD_TRANSPORT_STREAM,
      .api = (void *)&s_output_atsc_api,
      .get_cli_options = output_atsc_get_cli_options,
      .requires_input_path = false,
      .requires_output_path = false,
      .accepts_output_path = true,
      .module_defines_format = true,
  };
  module_registry_add(&m);
}
