/**
 * @file input/rtlsdr.c
 * @brief Input source module for RTL-SDR USB dongles.
 */

#include "app_context.h"
#include "argparse.h"
#include "config/constants.h"

#include "driver_state.h"
#include "log.h"
#include "mem_arena.h"
#include "module.h"
#include "module_registry.h"
#include "sample_format_table.h"
#include "signal_handler.h"
#include "utilities.h"
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <strings.h>
#include <string.h>

// Module-specific includes
#include <rtl-sdr.h>

// --- Default Configuration ---
#define RTLSDR_DEFAULT_FILTER_ATTENUATION_DB 60.0f
#define RTLSDR_DEFAULT_SAMPLE_RATE 2400000.0
#define RTLSDR_DEMOD_AUDIO_BUFFER_SIZE (128 * 1024)

// --- Private Module Configuration ---
static struct {
  int device_index;
  int gain;
  bool gain_provided;
  float rtlsdr_gain_db_arg;
  int ppm;
  bool ppm_provided;
  int direct_sampling_mode;
  bool direct_sampling_provided;
} s_rtlsdr_config;

// --- Private Module State ---
typedef struct {
  rtlsdr_dev_t *dev;
  char manufact[256];
  char product[256];
  char serial[256];
  int ppm_correction; // In use on the device, 0 if none
  bool ppm_from_serial;
  atomic_int state;
} RtlSdrContext;

static void input_rtlsdr_set_default_config(AppConfig *config) {
  config->input_sample_rate_hz = RTLSDR_DEFAULT_SAMPLE_RATE;
}

// clang-format off
static const struct argparse_option input_rtlsdr_cli_options[] = {
        OPT_GROUP("RTL-SDR Input (rtlsdr)"),
        OPT_INTEGER( 0, "rtlsdr-device-index", &s_rtlsdr_config.device_index, "Select specific RTL-SDR device by index (0-indexed). (Default: 0)", NULL, 0, 0),
        OPT_FLOAT(0, "rtlsdr-gain", &s_rtlsdr_config.rtlsdr_gain_db_arg, "Set manual tuner gain in dB (e.g., 0, 28.0, 49.6). Disables AGC.", utility_mark_option_provided, (intptr_t)&s_rtlsdr_config.gain_provided, 0),
        OPT_INTEGER( 0, "rtlsdr-ppm", &s_rtlsdr_config.ppm, "Set frequency correction in parts-per-million. Overrides a PPM value in the serial. (Optional, Default: 0)", utility_mark_option_provided, (intptr_t)&s_rtlsdr_config.ppm_provided, 0),
        OPT_INTEGER( 0, "rtlsdr-direct-sampling", &s_rtlsdr_config.direct_sampling_mode, "Enable direct sampling mode for HF reception (1=I-branch, 2=Q-branch)", NULL, 0, 0),
};
// clang-format on

static const struct argparse_option *input_rtlsdr_get_cli_options(int *count) {
  *count =
      sizeof(input_rtlsdr_cli_options) / sizeof(input_rtlsdr_cli_options[0]);
  return input_rtlsdr_cli_options;
}

static void input_rtlsdr_get_summary_info(const ModuleContext *context,
                                          SummaryInfo *info);
static bool input_rtlsdr_validate_options(AppContext *app);
static bool input_rtlsdr_validate_generic_options(const AppConfig *config);

static int rtlsdr_find_nearest_gain(rtlsdr_dev_t *dev,
                                    int requested_gain_tenths,
                                    MemoryArena *arena) {
  int gain_count = rtlsdr_get_tuner_gains(dev, NULL);
  if (gain_count <= 0)
    return requested_gain_tenths;

  // Allocate gains[] array from the memory arena
  int *gains = mem_arena_alloc(arena, sizeof(int) * gain_count, false);
  if (!gains) {
    // Arena exhausted → fallback to no snapping
    return requested_gain_tenths;
  }

  rtlsdr_get_tuner_gains(dev, gains);

  int best_gain = gains[0];
  int best_delta = abs(requested_gain_tenths - best_gain);

  for (int i = 1; i < gain_count; i++) {
    int delta = abs(requested_gain_tenths - gains[i]);
    if (delta < best_delta) {
      best_delta = delta;
      best_gain = gains[i];
    }
  }

  return best_gain;
}

static const char *get_tuner_name_from_enum(enum rtlsdr_tuner tuner_type) {
  switch (tuner_type) {
  case RTLSDR_TUNER_E4000:
    return "Elonics E4000";
  case RTLSDR_TUNER_FC0012:
    return "Fitipower FC0012";
  case RTLSDR_TUNER_FC0013:
    return "Fitipower FC0013";
  case RTLSDR_TUNER_FC2580:
    return "Fitipower FC2580";
  case RTLSDR_TUNER_R820T:
    return "Rafael Micro R820T";
  case RTLSDR_TUNER_R828D:
    return "Rafael Micro R828D";
  case RTLSDR_TUNER_UNKNOWN:
  default:
    return "Unknown Tuner";
  }
}

static bool input_rtlsdr_validate_generic_options(const AppConfig *config) {
  if (config->rf_freq_hz <= 0.0) {
    log_error("RTL-SDR input requires the --sdr-rf-freq option.");
    return false;
  }
  return true;
}

static bool input_rtlsdr_validate_options(AppContext *app) {
  AppConfig *config = app ? (AppConfig *)app->config : NULL;
  if (s_rtlsdr_config.gain_provided) {
    // librtlsdr gains are in tenths of a dB
    s_rtlsdr_config.gain =
        (int)lroundf(s_rtlsdr_config.rtlsdr_gain_db_arg * 10.0f);
  }

  if (s_rtlsdr_config.direct_sampling_mode != 0) {
    if (s_rtlsdr_config.direct_sampling_mode < 1 ||
        s_rtlsdr_config.direct_sampling_mode > 2) {
      log_error("Invalid value for --rtlsdr-direct-sampling. Must be 1 or 2.");
      return false;
    }
    s_rtlsdr_config.direct_sampling_provided = true;
  }

  if (config->input_sample_rate_hz < 225001 ||
      config->input_sample_rate_hz > 3200000) {
    log_error("Invalid sample rate for RTL-SDR: %.15g Hz. Must be between "
              "225001 and 3200000.",
              config->input_sample_rate_hz);
    return false;
  }

  return true;
}

static void input_rtlsdr_stream_callback(unsigned char *buffer, uint32_t length,
                                         void *cb_context) {
  AppContext *app = (AppContext *)cb_context;

  if (is_shutdown_requested() || input_has_error(app)) {
    return;
  }

  // RTL-SDR delivers interleaved CU8 (2 bytes per sample); the whole USB
  // transfer is queued in one call.
  uint32_t num_samples = length / 2;

  if (!app->module.queue_samples(app->module.process_chain_context, buffer,
                                 num_samples, CU8)) {
    /* Warning handled internally by process_chain */
  }
}

// A serial of the form "PPM<n>" (any case) stores the dongle's PPM correction.
static bool rtlsdr_ppm_from_serial(const char *serial, int *ppm) {
  if (strncasecmp(serial, "ppm", 3) != 0)
    return false;
  char *end = NULL;
  errno = 0;
  long value = strtol(serial + 3, &end, 10);
  if (end == serial + 3 || *end != '\0' || errno != 0 || value < -1000 ||
      value > 1000)
    return false;
  *ppm = (int)value;
  return true;
}

static bool input_rtlsdr_initialize(ModuleContext *context) {
  const AppConfig *config = context->config;
  AppContext *app = context->app;
  int result;
  uint32_t device_count;
  uint32_t device_index = s_rtlsdr_config.device_index;
  bool success = false; // Assume failure until the very end

  RtlSdrContext *private_data = (RtlSdrContext *)mem_arena_alloc(
      &app->process_chain.setup_arena, sizeof(RtlSdrContext), true);
  if (!private_data) {
    return false;
  }

  driver_state_init(&private_data->state);

  private_data->dev = NULL; // Initialize resource state
  app->module.input_private_data = private_data;

  device_count = rtlsdr_get_device_count();
  if (device_count == 0) {
    log_error("No RTL-SDR devices found.");
    goto cleanup;
  }
  log_info("Found %d RTL-SDR device(s).", device_count);

  if (device_index >= device_count) {
    log_error("Device index %u is out of range. Found %u devices.",
              device_index, device_count);
    goto cleanup;
  }
  if (rtlsdr_get_device_usb_strings(device_index, private_data->manufact,
                                    private_data->product,
                                    private_data->serial) < 0) {
    log_fatal("Failed to read USB device strings for device %d.", device_index);
    goto cleanup;
  }

  log_info("Opening device %d: %s %s, S/N: %s", device_index,
           private_data->manufact, private_data->product, private_data->serial);
  result = rtlsdr_open(&private_data->dev, device_index);
  if (result < 0) {
    log_fatal("Failed to open RTL-SDR device (error %d).", result);
    private_data->dev = NULL; // Ensure dev is NULL on failure
    goto cleanup;
  }

  enum rtlsdr_tuner tuner_type = rtlsdr_get_tuner_type(private_data->dev);
  const char *tuner_name = get_tuner_name_from_enum(tuner_type);
  log_info("Found RTL-SDR device with tuner: %s", tuner_name);

  result = rtlsdr_set_sample_rate(private_data->dev,
                                  (uint32_t)config->input_sample_rate_hz);
  if (result < 0) {
    log_fatal("Failed to set sample rate (error %d).", result);
    goto cleanup;
  }
  uint32_t actual_rate = rtlsdr_get_sample_rate(private_data->dev);
  log_info(
      "RTL-SDR: Requested sample rate %.15g Hz, actual rate set to %.15g Hz.",
      config->input_sample_rate_hz, (double)actual_rate);
  ((AppConfig *)config)->input_sample_rate_hz = (double)actual_rate;

  result =
      rtlsdr_set_center_freq(private_data->dev, (uint32_t)config->rf_freq_hz);
  if (result < 0) {
    log_fatal("Failed to set center frequency (error %d).", result);
    goto cleanup;
  }

  if (s_rtlsdr_config.gain_provided) {
    rtlsdr_set_tuner_gain_mode(private_data->dev, 1);

    int requested = s_rtlsdr_config.gain;
    int nearest = rtlsdr_find_nearest_gain(private_data->dev, requested,
                                           &app->process_chain.setup_arena);

    result = rtlsdr_set_tuner_gain(private_data->dev, nearest);
    if (result < 0) {
      log_fatal("Failed to set tuner gain to %.1f dB.", nearest / 10.0f);
      goto cleanup;
    }

    int actual = rtlsdr_get_tuner_gain(private_data->dev);

    log_info("Requested gain: %.1f dB -> Actual gain set: %.1f dB",
             requested / 10.0f, actual / 10.0f);
  } else {
    rtlsdr_set_tuner_gain_mode(private_data->dev, 0);
  }

  int resolved_ppm = 0;

  if (s_rtlsdr_config.ppm_provided) {
    resolved_ppm = s_rtlsdr_config.ppm;
    log_info("RTL-SDR: Using manually provided PPM correction: %d",
             resolved_ppm);
  } else {
    if (rtlsdr_ppm_from_serial(private_data->serial, &resolved_ppm)) {
      private_data->ppm_from_serial = true;
      log_info("RTL-SDR: Auto-detected PPM correction from serial: %d",
               resolved_ppm);
    }
  }

  if (resolved_ppm != 0) {
    result = rtlsdr_set_freq_correction(private_data->dev, resolved_ppm);
    if (result < 0) {
      if (private_data->ppm_from_serial) {
        log_warn("RTL-SDR: Failed to set automatic PPM correction from serial "
                 "(%d), error %d.",
                 resolved_ppm, result);
      } else {
        log_warn("RTL-SDR: Failed to set manual PPM correction (%d), error %d.",
                 resolved_ppm, result);
      }
      resolved_ppm = 0;
    }
  }
  private_data->ppm_correction = resolved_ppm;

  if (config->sdr_general.bias_t_enable) {
    result = rtlsdr_set_bias_tee(private_data->dev, 1);
    if (result != 0) {
      log_warn(
          "Failed to enable Bias-T. The device may not support this feature.");
    }
  }

  if (s_rtlsdr_config.direct_sampling_provided) {
    result = rtlsdr_set_direct_sampling(private_data->dev,
                                        s_rtlsdr_config.direct_sampling_mode);
    if (result < 0) {
      log_warn("RTL-SDR: Failed to enable direct sampling (error %d).", result);
    }
  }

  result = rtlsdr_reset_buffer(private_data->dev);
  if (result < 0) {
    log_warn("Failed to reset RTL-SDR buffer.");
  }

  app->module.input_format = CU8;
  app->module.input_bytes_per_iq_sample =
      get_bytes_per_iq_sample(app->module.input_format);
  app->module.input_info.frames = -1;

  // Force the process_chain into BUFFERED_INPUT mode.
  // This ensures we use the Async callback (rtlsdr_read_async) and the large
  // RingBuffer. This decouples the USB read timing from the output pipe
  // backpressure, preventing sample drops when piping to downstream tools.

  success = true; // All steps succeeded

cleanup:
  if (!success) {
    // If we failed, the main cleanup routine will be called.
  }
  return success;
}

static void *input_rtlsdr_push_samples_to_queue(ModuleContext *context,
                                                QueueSamples queue_samples,
                                                void *process_chain_context) {
  context->app->module.queue_samples = queue_samples;
  context->app->module.process_chain_context = process_chain_context;
  AppContext *app = context->app;
  RtlSdrContext *private_data = (RtlSdrContext *)app->module.input_private_data;
  int result;

  // NOTE: rtlsdr_read_async BLOCKS until the stream stops or is cancelled.
  if (!driver_start_streaming(&private_data->state)) {
    return NULL;
  }
  result = rtlsdr_read_async(private_data->dev, input_rtlsdr_stream_callback,
                             app, 0, 0);
  driver_finish_streaming(&private_data->state);

  if (result < 0) {
    char error_buffer[256];
    snprintf(error_buffer, sizeof(error_buffer),
             "rtlsdr_read_async() failed (error %d).", result);
    request_forceful_shutdown(error_buffer, app);
    return NULL;
  }

  return NULL;
}

static void input_rtlsdr_stop_sample_queue_push(ModuleContext *context) {
  AppContext *app = context ? context->app : NULL;
  if (!app) {
    return;
  }
  RtlSdrContext *private_data = (RtlSdrContext *)app->module.input_private_data;
  if (private_data && driver_stop_streaming(&private_data->state)) {
    if (private_data->dev) {
      log_debug("Stopping RTL-SDR stream...");
      rtlsdr_cancel_async(private_data->dev);
    }
  }
}

static void input_rtlsdr_cleanup(ModuleContext *context) {
  AppContext *app = context ? context->app : NULL;
  if (app && app->module.input_private_data) {
    RtlSdrContext *private_data =
        (RtlSdrContext *)app->module.input_private_data;
    if (driver_close(&private_data->state)) {
      if (private_data->dev) {
        rtlsdr_cancel_async(private_data->dev);
      }
    }
    if (private_data->dev) {
      // Reset buffer to clear USB stalls before closing; prevents I2C errors
      rtlsdr_reset_buffer(private_data->dev);
      rtlsdr_close(private_data->dev);
      private_data->dev = NULL;
    }
    app->module.input_private_data = NULL;
  }
}

static void input_rtlsdr_get_summary_info(const ModuleContext *context,
                                          SummaryInfo *info) {
  const AppConfig *config = context->config;
  AppContext *app = context->app;
  RtlSdrContext *private_data = (RtlSdrContext *)app->module.input_private_data;

  char source_name_buffer[775];
  snprintf(source_name_buffer, sizeof(source_name_buffer), "%s %s (S/N: %s)",
           private_data->manufact, private_data->product, private_data->serial);

  utility_add_summary_item(info, "Input Source", "%s", source_name_buffer);
  utility_add_summary_item(info, "Input Format",
                           "8-bit Unsigned Complex (cu8)");
  utility_add_summary_item(info, "Input Sample Rate", "%.15g Hz",
                           config->input_sample_rate_hz);
  if (s_rtlsdr_config.gain_provided) {
    utility_add_summary_item(info, "Gain", "%.1f dB (Manual)",
                             (float)s_rtlsdr_config.gain / 10.0f);
  } else {
    utility_add_summary_item(info, "Gain", "Automatic (AGC)");
  }
  utility_add_summary_item(info, "Bias-T", "%s",
                           config->sdr_general.bias_t_enable ? "Enabled"
                                                             : "Disabled");
  if (s_rtlsdr_config.ppm_provided || private_data->ppm_correction != 0) {
    utility_add_summary_item(info, "PPM Correction", "%d%s",
                             private_data->ppm_correction,
                             private_data->ppm_from_serial
                                 ? " (From Serial Number)"
                                 : "");
  }
}

// --- The InputModuleInterface V-Table ---
static InputModuleInterface s_input_rtlsdr_api = {
    .initialize = input_rtlsdr_initialize,
    .push_samples_to_queue = input_rtlsdr_push_samples_to_queue,
    .stop_sample_queue_push = input_rtlsdr_stop_sample_queue_push,
    .cleanup = input_rtlsdr_cleanup,
    .get_summary_info = input_rtlsdr_get_summary_info,
    .validate_options = input_rtlsdr_validate_options,
    .validate_generic_options = input_rtlsdr_validate_generic_options,
    .pre_stream_iq_correction = NULL,
};

// --- Auto-Registration ---
static void __attribute__((constructor)) register_module(void) {
  Module m = {
      .name = "rtlsdr",
      .type = MODULE_TYPE_INPUT,
      .default_filter_attenuation_db = RTLSDR_DEFAULT_FILTER_ATTENUATION_DB,
      .api = (void *)&s_input_rtlsdr_api,
      .process_chain_mode = PROCESS_CHAIN_MODE_ASYNCHRONOUS_PUSH,
      .set_default_config = input_rtlsdr_set_default_config,
      .get_cli_options = input_rtlsdr_get_cli_options,
      .requires_input_path = false,
      .requires_output_path = false,
      .default_demod_audio_buffer_size = RTLSDR_DEMOD_AUDIO_BUFFER_SIZE,
  };
  module_registry_add(&m);
}
