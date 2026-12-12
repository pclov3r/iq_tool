/**
 * @file output/wav_common.c
 * @brief Implements the shared logic for WAV and RF64 output modules.
 */

#include "output/wav_common.h"
#include "app_context.h"
#include "log.h"
#include "platform.h"
#include "sample_format_table.h"
#include "utilities.h"
#include "sndfile_win32_wrappers.h"
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

// Written to the metadata when the input gives no center frequency
#define WAV_UNKNOWN_CENTER_FREQ_HZ 10e6

// --- Shared Implementation ---

bool output_wav_common_validate_options(AppContext *app) {
  AppConfig *config = app ? (AppConfig *)app->config : NULL;
  // This logic is identical for both WAV and RF64.
  int pcm_subtype = format_to_pcm_subtype(config->output_sample_format.format);
  SF_INFO probe_info = {.samplerate = 48000,
                        .channels = 2,
                        .format = SF_FORMAT_WAV | pcm_subtype};
  if (pcm_subtype == 0 ||
      format_from_pcm_subtype(pcm_subtype, 2) != config->output_sample_format.format ||
      !sf_format_check(&probe_info)) {
    log_error("Invalid sample format '%s' for WAV/RF64 container. Only 'cu8', "
              "'cs16', 'cs24', 'cs32', and 'cf32' are supported.",
              config->output_sample_format.format_str);
    return false;
  }

  if (!config->output_module.resolved_path || config->output_module.resolved_path[0] == '\0')
    return false;
  const char *path = config->output_module.resolved_path;

  // The file is only opened in initialize(): opening it here would truncate an
  // existing file even if a later option check rejects the command line.
  return utility_verify_output_path(config, path);
}

bool output_wav_common_initialize(ModuleContext *context, int sf_format_flag) {
  const AppConfig *config = context->config;
  AppContext *app = context->app;

  // Allocate the private data struct for this module instance.
  WavCommonContext *data = (WavCommonContext *)mem_arena_alloc(
      &app->process_chain.setup_arena, sizeof(WavCommonContext), true);
  if (!data)
    return false;
  app->module.output_private_data = data;

  const char *out_path = config->output_module.resolved_path;

  // Prepare the libsndfile info struct.
  SF_INFO sfinfo;
  memset(&sfinfo, 0, sizeof(SF_INFO));
  sfinfo.samplerate = (int)app->dsp.process_chain_sample_rate_hz;
  sfinfo.channels = 2;
  sfinfo.format =
      sf_format_flag | format_to_pcm_subtype(config->output_sample_format.format);

  // Verify that libsndfile supports this format combination.
  if (!sf_format_check(&sfinfo)) {
    log_error("libsndfile does not support the requested format (Rate: %d, "
              "Format: 0x%08X).",
              sfinfo.samplerate, sfinfo.format);
    return false;
  }

  data->handle = sf_open(out_path, SFM_WRITE, &sfinfo);

  if (!data->handle) {
    log_error("Error opening output WAV file %s: %s", out_path,
              sf_strerror(NULL));
    return false;
  }

  // --- SDR-XML Metadata Injection ---
  time_t now = time(NULL);
  struct tm tm_buf;
  struct tm *tm_info = platform_gmtime_r(&now, &tm_buf);
  char time_utc[64] = {0};
  char time_created[64] = {0};
  char date_only[64] = {0};
  if (tm_info) {
    strftime(time_utc, sizeof(time_utc), "%d-%m-%Y %H:%M:%S", tm_info);
    strftime(time_created, sizeof(time_created), "%d-%b-%Y %H:%M", tm_info);
    strftime(date_only, sizeof(date_only), "%d-%b-%Y", tm_info);
  }

  int bits_per_sample = get_bits_per_sample(config->output_sample_format.format);
  if (bits_per_sample <= 0) {
    log_error("Invalid sample format '%s': unable to determine bit depth.",
              config->output_sample_format.format_str);
    return false;
  }
  size_t bytes_per_second = (size_t)app->dsp.process_chain_sample_rate_hz *
                            app->module.output_bytes_per_iq_sample;
  const char *radio_model =
      config->input_module.name ? config->input_module.name : "iq_tool";

#ifndef GIT_HASH
#define GIT_HASH "unknown"
#endif

  // Record the frequency being received: with --sdr-freq-offset the hardware
  // was tuned to rf_freq_hz, which includes the offset.
  double center_freq_hz =
      (config->rf_freq_hz > 0.0)
          ? config->rf_freq_hz - config->sdr_general.frequency_offset_hz
          : 0.0;
  // SDR Console can't use a 0 Hz center frequency and assumes 10 MHz when
  // none is known, so do the same (e.g. raw or stdin input).
  if (center_freq_hz <= 0.0) {
    center_freq_hz = WAV_UNKNOWN_CENTER_FREQ_HZ;
    log_info("Center frequency unknown, recording %.0f MHz in the WAV "
             "metadata.",
             center_freq_hz / 1e6);
  }

  // Construct the strictly formatted filename exclusively for the XML
  // attributes to satisfy SDR Console's regex parser
  char sdr_console_xml_filename[256];
  snprintf(sdr_console_xml_filename, sizeof(sdr_console_xml_filename),
           "%s %02d%02d%02d.000 %.3fMHz.wav", date_only,
           tm_info ? tm_info->tm_hour : 0, tm_info ? tm_info->tm_min : 0,
           tm_info ? tm_info->tm_sec : 0,
           center_freq_hz / 1000000.0);

  // Construct the true Title string that SDR Console uses natively for its UI
  char true_title[256];
  snprintf(true_title, sizeof(true_title),
           "%.3f MHz, BW %.0f kHz, %04d-%02d-%02d %02d:%02d",
           center_freq_hz / 1000000.0,
           app->dsp.process_chain_sample_rate_hz / 1000.0,
           tm_info ? tm_info->tm_year + 1900 : 0,
           tm_info ? tm_info->tm_mon + 1 : 0, tm_info ? tm_info->tm_mday : 0,
           tm_info ? tm_info->tm_hour : 0, tm_info ? tm_info->tm_min : 0);

  char xml_buffer[2048];
  int xml_length = snprintf(
      xml_buffer, sizeof(xml_buffer),
      "<?xml version=\"1.0\"?>"
      "<SDR-XML-Root Description=\"Saved recording data\" Created=\"%s\">"
      "<Definition CurrentTimeUTC=\"%s\" "
      "Filename=\"%s\" "
      "FirstFile=\"%s\" "
      "Folder=\"\" "
      "InternalTag=\"iq_tool_recording\" "
      "PreviousFile=\"\" "
      "RadioModel=\"%s\" "
      "RadioSerial=\"\" "
      "SoftwareName=\"iq_tool\" "
      "SoftwareVersion=\"%s\" "
      "UTC=\"%s\" "
      "XMLLevel=\"XMLLevel003\" "
      "CreatedBy=\"iq_tool\" "
      "TimeZoneStatus=\"0\" "
      "TimeZoneInfo=\"\" "
      "DualMode=\"0\" "
      "Sequence=\"0\" "
      "ADFrequency=\"0\" "
      "BitsPerSample=\"%d\" "
      "BytesPerSecond=\"%zu\" "
      "RadioCenterFreq=\"%.0f\" "
      "SampleRate=\"%.0f\" "
      "UTCSeconds=\"%lld\"/>"
      "</SDR-XML-Root>",
      time_created, time_utc, sdr_console_xml_filename,
      sdr_console_xml_filename, radio_model, GIT_HASH, time_utc,
      bits_per_sample, bytes_per_second, center_freq_hz,
      app->dsp.process_chain_sample_rate_hz, (long long)now);

  if (xml_length > 0 && xml_length < (int)sizeof(xml_buffer)) {
    size_t utf16_size = (size_t)(xml_length + 1) * 2;
    uint8_t *utf16_buffer = (uint8_t *)mem_arena_alloc(
        &app->process_chain.setup_arena, utf16_size, true);
    if (utf16_buffer) {
      for (int i = 0; i < xml_length; i++) {
        utf16_buffer[i * 2] = (uint8_t)xml_buffer[i];
        utf16_buffer[i * 2 + 1] = 0x00;
      }
      utf16_buffer[xml_length * 2] = 0x00;
      utf16_buffer[xml_length * 2 + 1] = 0x00;

      SF_CHUNK_INFO chunk;
      memset(&chunk, 0, sizeof(chunk));
      strncpy(chunk.id, "auxi", sizeof(chunk.id));
      chunk.id_size = 4;
      chunk.datalen = utf16_size;
      chunk.data = utf16_buffer;

      int set_res = sf_set_chunk(data->handle, &chunk);
      if (set_res != SF_ERR_NO_ERROR) {
        log_warn("Failed to write XML metadata chunk: %s",
                 sf_error_number(set_res));
      }
    }
  }

  // Fallback: Also write standard WAV RIFF INFO tags!
  // SDR Console (and other audio players) often read Title and Artist from here
  // instead of the custom XML. Use true_title so it perfectly matches the
  // native SDR Console UI format
  sf_set_string(data->handle, SF_STR_TITLE, true_title);
  sf_set_string(data->handle, SF_STR_SOFTWARE, "iq_tool");
  sf_set_string(data->handle, SF_STR_COMMENT, radio_model);
  sf_set_string(data->handle, SF_STR_ARTIST, radio_model);

  return true;
}

size_t output_wav_common_write_chunk(ModuleContext *context, const void *buffer,
                                     size_t bytes_to_write) {
  AppContext *app = context->app;
  WavCommonContext *data = (WavCommonContext *)app->module.output_private_data;
  if (!data || !data->handle || bytes_to_write == 0)
    return 0;
  sf_count_t written = sf_write_raw(data->handle, buffer, bytes_to_write);
  if (written <= 0)
    return 0; // Reported to the pipeline as a short write
  data->total_bytes_written += written;
  return (size_t)written;
}

void output_wav_common_cleanup(ModuleContext *context) {
  AppContext *app = context->app;
  if (!app->module.output_private_data)
    return;
  WavCommonContext *data = (WavCommonContext *)app->module.output_private_data;
  if (data->handle) {
    sf_close(data->handle);
    data->handle = NULL;
  }
  atomic_store_explicit(&app->stats.final_output_size_bytes,
                        (int_least64_t)data->total_bytes_written,
                        memory_order_relaxed);
}
