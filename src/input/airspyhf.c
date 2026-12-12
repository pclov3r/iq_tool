/**
 * @file input/airspyhf.c
 * @brief Input source module for Airspy HF+ SDR devices.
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
#include "wait_event.h"
#include <errno.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Module-specific includes
#include <airspyhf.h>

// --- Default Configuration ---
#define AIRSPYHF_DEFAULT_FILTER_ATTENUATION_DB 100.0f
#define AIRSPYHF_DEFAULT_SAMPLE_RATE 768000
#define AIRSPYHF_DEMOD_AUDIO_BUFFER_SIZE (128 * 1024)

// --- Private Module Configuration ---
static struct {
  char *agc_mode;
  bool agc_mode_provided;
  float attenuation;
  bool attenuation_provided;
  bool preamp_enabled;
  bool preamp_provided;
  char *serial_str;
  uint64_t serial_number;
  bool lib_dsp_disabled;
} s_airspyhf_config;

// --- Private Module State ---
typedef struct {
  struct airspyhf_device *dev;
  atomic_int state;
} AirspyHFContext;

static void input_airspyhf_set_default_config(AppConfig *config) {
  config->input_sample_rate_hz = AIRSPYHF_DEFAULT_SAMPLE_RATE;
}

// clang-format off
static const struct argparse_option input_airspyhf_cli_options[] = {
        OPT_GROUP("Airspy HF+ Input (airspyhf)"),
        OPT_STRING(0, "airspyhf-agc", &s_airspyhf_config.agc_mode, "AGC mode: 'off', 'low', or 'high'. (Default: high)", NULL, 0, 0),
        OPT_FLOAT(0, "airspyhf-attn", &s_airspyhf_config.attenuation, "Manual attenuation in dB (0 to 48, 6 dB steps). Implies --airspyhf-agc off.", utility_mark_option_provided, (intptr_t)&s_airspyhf_config.attenuation_provided, 0),
        OPT_BOOLEAN(0, "airspyhf-preamp", &s_airspyhf_config.preamp_enabled, "Enable LNA/PreAmp.", NULL, 0, 0),
        OPT_STRING(0, "airspyhf-serial", &s_airspyhf_config.serial_str, "Select device by serial number (hex, e.g., 0x123456789ABCDEF0).", NULL, 0, 0),
        OPT_BOOLEAN( 0, "airspyhf-no-lib-dsp", &s_airspyhf_config.lib_dsp_disabled, "Disable library DSP processing (IQ correction, DC removal, etc).", NULL, 0, 0),
};
// clang-format on

static const struct argparse_option *
input_airspyhf_get_cli_options(int *count) {
  *count = sizeof(input_airspyhf_cli_options) /
           sizeof(input_airspyhf_cli_options[0]);
  return input_airspyhf_cli_options;
}

static void input_airspyhf_get_summary_info(const ModuleContext *context,
                                            SummaryInfo *info);
static bool input_airspyhf_validate_options(AppContext *app);
static bool input_airspyhf_validate_generic_options(const AppConfig *config);

static int
input_airspyhf_buffered_stream_callback(airspyhf_transfer_t *transfer);

static bool input_airspyhf_validate_generic_options(const AppConfig *config) {
  if (config->rf_freq_hz <= 0.0) {
    log_error("Airspy HF+ input requires the --sdr-rf-freq option.");
    return false;
  }
  return true;
}

static bool input_airspyhf_validate_options(AppContext *app) {
  AppConfig *config = app ? (AppConfig *)app->config : NULL;
  // AGC Mode Validation
  if (s_airspyhf_config.agc_mode) {
    s_airspyhf_config.agc_mode_provided = true;
    if (strcasecmp(s_airspyhf_config.agc_mode, "off") != 0 &&
        strcasecmp(s_airspyhf_config.agc_mode, "low") != 0 &&
        strcasecmp(s_airspyhf_config.agc_mode, "high") != 0) {
      log_error("Invalid --airspyhf-agc '%s'. Must be 'off', 'low', or 'high'.",
                s_airspyhf_config.agc_mode);
      return false;
    }
  }

  // Attenuation Validation
  if (s_airspyhf_config.attenuation_provided) {
    if (!(s_airspyhf_config.attenuation >= 0.0f &&
          s_airspyhf_config.attenuation <= 48.0f)) {
      log_error("Invalid --airspyhf-attn %.1f. Must be between 0.0 and 48.0.",
                s_airspyhf_config.attenuation);
      return false;
    }
    // Manual attenuation only applies with the AGC off
    if (!s_airspyhf_config.agc_mode_provided) {
      s_airspyhf_config.agc_mode = "off";
      s_airspyhf_config.agc_mode_provided = true;
    }
  }

  // Preamp Validation
  if (s_airspyhf_config.preamp_enabled) {
    s_airspyhf_config.preamp_provided = true;
  }

  // Serial Number Validation
  if (s_airspyhf_config.serial_str != NULL) {
    if (s_airspyhf_config.serial_str[0] == '\0' ||
        strchr(s_airspyhf_config.serial_str, '-') != NULL) {
      log_error("Invalid --airspyhf-serial '%s'. Must be a 64-bit hexadecimal "
                "serial number.",
                s_airspyhf_config.serial_str);
      return false;
    }
    char *end_pointer = NULL;
    errno = 0;
    unsigned long long parsed_serial =
        strtoull(s_airspyhf_config.serial_str, &end_pointer, 16);
    if (errno == ERANGE || end_pointer == s_airspyhf_config.serial_str ||
        *end_pointer != '\0') {
      log_error("Invalid --airspyhf-serial '%s'. Must be a 64-bit hexadecimal "
                "serial number.",
                s_airspyhf_config.serial_str);
      return false;
    }
    s_airspyhf_config.serial_number = (uint64_t)parsed_serial;
  }

  // Sample Rate Validation
  static const uint32_t VALID_AIRSPYHF_RATES[] = {
      192000, // 192 kHz
      228000, // 228 kHz
      384000, // 384 kHz
      456000, // 456 kHz
      768000, // 768 kHz
      912000  // 912 kHz
  };
  const size_t NUM_RATES =
      sizeof(VALID_AIRSPYHF_RATES) / sizeof(VALID_AIRSPYHF_RATES[0]);

  bool rate_found = false;
  uint32_t requested_rate_hz = (uint32_t)config->input_sample_rate_hz;

  for (size_t rate_index = 0; rate_index < NUM_RATES; rate_index++) {
    if (requested_rate_hz == VALID_AIRSPYHF_RATES[rate_index]) {
      rate_found = true;
      break;
    }
  }

  if (!rate_found) {
    log_error("Invalid Airspy HF+ sample rate %u Hz.", requested_rate_hz);
    log_error("Common sample rates: 192000, 228000, 384000, 456000, 768000, "
              "912000");
    log_error("Note: Supported rates vary by device model. The device will "
              "report actual supported rates during initialization.");
    return false;
  }

  // Warn if both AGC and manual attenuation are specified
  if (s_airspyhf_config.agc_mode_provided &&
      strcasecmp(s_airspyhf_config.agc_mode, "off") != 0 &&
      s_airspyhf_config.attenuation_provided) {
    log_warn("Both AGC and manual attenuation specified. Manual attenuation "
             "will be ignored when AGC is active.");
  }

  return true;
}

static int
input_airspyhf_buffered_stream_callback(airspyhf_transfer_t *transfer) {
  AppContext *app = (AppContext *)transfer->ctx;

  // --- HEARTBEAT ---

  if (is_shutdown_requested() || input_has_error(app)) {
    return -1;
  }

  if (transfer->sample_count == 0) {
    return 0;
  }

  // Airspy HF+ always outputs CF32
  if (!app->module.queue_samples(app->module.process_chain_context,
                                 transfer->samples, transfer->sample_count,
                                 CF32)) {
    /* Warning handled internally by process_chain */
  }

  return 0;
}

static void input_airspyhf_get_summary_info(const ModuleContext *context,
                                            SummaryInfo *info) {
  const AppConfig *config = context->config;

  utility_add_summary_item(info, "Input Source", "Airspy HF+");
  utility_add_summary_item(info, "Input Format", "32-bit Float Complex (cf32)");
  utility_add_summary_item(info, "Input Sample Rate", "%.15g Hz",
                           config->input_sample_rate_hz);

  // Gain reporting
  if (s_airspyhf_config.agc_mode_provided) {
    if (strcasecmp(s_airspyhf_config.agc_mode, "off") == 0) {
      utility_add_summary_item(info, "AGC", "Off");
      utility_add_summary_item(info, "Attenuation", "%.1f dB",
                               s_airspyhf_config.attenuation);
    } else if (strcasecmp(s_airspyhf_config.agc_mode, "low") == 0) {
      utility_add_summary_item(info, "AGC", "Low Threshold");
    } else if (strcasecmp(s_airspyhf_config.agc_mode, "high") == 0) {
      utility_add_summary_item(info, "AGC", "High Threshold");
    }
  } else {
    utility_add_summary_item(info, "AGC", "High Threshold (Default)");
  }

  if (s_airspyhf_config.preamp_provided && s_airspyhf_config.preamp_enabled) {
    utility_add_summary_item(info, "LNA/PreAmp", "Enabled");
  }

  if (s_airspyhf_config.lib_dsp_disabled) {
    utility_add_summary_item(info, "Library DSP", "Disabled");
  }

  utility_add_summary_item(info, "Bias-T", "%s",
                           config->sdr_general.bias_t_enable ? "Enabled"
                                                             : "Disabled");
}

static bool input_airspyhf_initialize(ModuleContext *context) {
  const AppConfig *config = context->config;
  AppContext *app = context->app;
  int result;
  bool success = false;

  AirspyHFContext *private_data = (AirspyHFContext *)mem_arena_alloc(
      &app->process_chain.setup_arena, sizeof(AirspyHFContext), true);
  if (!private_data) {
    return false;
  }
  private_data->dev = NULL;

  driver_state_init(&private_data->state);

  app->module.input_private_data = private_data;

  // Open device
  if (s_airspyhf_config.serial_str != NULL) {
    result =
        airspyhf_open_sn(&private_data->dev, s_airspyhf_config.serial_number);
  } else {
    result = airspyhf_open(&private_data->dev);
  }

  if (result != AIRSPYHF_SUCCESS) {
    log_error("airspyhf_open() failed: %d", result);
    private_data->dev = NULL;
    goto cleanup;
  }

  // Read 128-bit Serial Number (4 chunks of 32-bits)
  airspyhf_read_partid_serialno_t part_serial = {0};
  airspyhf_board_partid_serialno_read(private_data->dev, &part_serial);

  log_info("Using Airspy HF+ device (S/N: 0x%08X%08X%08X%08X)",
           part_serial.serial_no[0], part_serial.serial_no[1],
           part_serial.serial_no[2], part_serial.serial_no[3]);

  // Get and validate supported sample rates
  uint32_t num_rates = 0;
  result = airspyhf_get_samplerates(private_data->dev, &num_rates, 0);
  if (result != AIRSPYHF_SUCCESS) {
    log_error("Failed to get number of supported sample rates: %d", result);
    goto cleanup;
  }

  uint32_t *rates = (uint32_t *)mem_arena_alloc(
      &app->process_chain.setup_arena, num_rates * sizeof(uint32_t), false);
  if (!rates) {
    goto cleanup;
  }

  result = airspyhf_get_samplerates(private_data->dev, rates, num_rates);
  if (result != AIRSPYHF_SUCCESS) {
    log_error("Failed to get supported sample rates: %d", result);
    goto cleanup;
  }

  // Find if requested rate is supported
  bool rate_supported = false;
  uint32_t requested_rate = (uint32_t)config->input_sample_rate_hz;
  for (uint32_t rate_index = 0; rate_index < num_rates; rate_index++) {
    if (rates[rate_index] == requested_rate) {
      rate_supported = true;
      break;
    }
  }

  if (!rate_supported) {
    log_error("Requested sample rate %.15g Hz is not supported by this Airspy "
              "HF+ device.",
              config->input_sample_rate_hz);
    log_error("Supported rates are:");
    for (uint32_t rate_index = 0; rate_index < num_rates; rate_index++) {
      log_error("  %u Hz", rates[rate_index]);
    }
    goto cleanup;
  }

  // Set sample rate
  result = airspyhf_set_samplerate(private_data->dev, requested_rate);
  if (result != AIRSPYHF_SUCCESS) {
    log_error("airspyhf_set_samplerate() failed: %d", result);
    goto cleanup;
  }

  // Set frequency
  result = airspyhf_set_freq(private_data->dev, (uint32_t)config->rf_freq_hz);
  if (result != AIRSPYHF_SUCCESS) {
    log_error("airspyhf_set_freq() failed: %d", result);
    goto cleanup;
  }

  // Airspy HF+ always outputs CF32
  app->module.input_format = CF32;

  // Configure AGC
  if (s_airspyhf_config.agc_mode_provided) {
    if (strcasecmp(s_airspyhf_config.agc_mode, "off") == 0) {
      log_info("Disabling AGC (manual attenuation control)...");
      result = airspyhf_set_hf_agc(private_data->dev, 0);
      if (result != AIRSPYHF_SUCCESS) {
        log_error("airspyhf_set_hf_agc() failed: %d", result);
        goto cleanup;
      }
      // Attenuation is set in 6 dB steps
      uint8_t attenuation_step =
          (uint8_t)lroundf(s_airspyhf_config.attenuation / 6.0f);
      if (fabsf(attenuation_step * 6.0f - s_airspyhf_config.attenuation) > 0.01f)
        log_info("Attenuation %.1f dB rounded to %u dB (6 dB steps).",
                 s_airspyhf_config.attenuation, attenuation_step * 6U);
      result = airspyhf_set_hf_att(private_data->dev, attenuation_step);
      if (result != AIRSPYHF_SUCCESS) {
        log_error("airspyhf_set_hf_att() failed: %d", result);
        goto cleanup;
      }
    } else {
      // Enable AGC
      const char *mode_desc =
          (strcasecmp(s_airspyhf_config.agc_mode, "high") == 0) ? "High"
                                                                : "Low";
      log_info("Enabling AGC (%s Threshold)...", mode_desc);

      result = airspyhf_set_hf_agc(private_data->dev, 1);
      if (result != AIRSPYHF_SUCCESS) {
        log_error("airspyhf_set_hf_agc() failed: %d", result);
        goto cleanup;
      }
      // Set AGC threshold
      uint8_t threshold =
          (strcasecmp(s_airspyhf_config.agc_mode, "high") == 0) ? 1 : 0;
      result = airspyhf_set_hf_agc_threshold(private_data->dev, threshold);
      if (result != AIRSPYHF_SUCCESS) {
        log_error("airspyhf_set_hf_agc_threshold() failed: %d", result);
        goto cleanup;
      }
    }
  } else {
    // Default: Enable AGC with high threshold
    log_info("Enabling AGC (default: high threshold)...");
    result = airspyhf_set_hf_agc(private_data->dev, 1);
    if (result != AIRSPYHF_SUCCESS) {
      log_error("airspyhf_set_hf_agc() failed: %d", result);
      goto cleanup;
    }
    result = airspyhf_set_hf_agc_threshold(private_data->dev, 1);
    if (result != AIRSPYHF_SUCCESS) {
      log_error("airspyhf_set_hf_agc_threshold() failed: %d", result);
      goto cleanup;
    }
  }

  // Configure LNA/PreAmp
  if (s_airspyhf_config.preamp_provided && s_airspyhf_config.preamp_enabled) {
    log_info("Enabling LNA/PreAmp...");
    result = airspyhf_set_hf_lna(private_data->dev, 1);
    if (result != AIRSPYHF_SUCCESS) {
      log_error("airspyhf_set_hf_lna() failed: %d", result);
      goto cleanup;
    }
  } else {
    result = airspyhf_set_hf_lna(private_data->dev, 0);
    if (result != AIRSPYHF_SUCCESS) {
      log_error("airspyhf_set_hf_lna() failed: %d", result);
      goto cleanup;
    }
  }

  // Configure Library DSP
  if (s_airspyhf_config.lib_dsp_disabled) {
    log_info("Disabling library DSP processing...");
    result = airspyhf_set_lib_dsp(private_data->dev, 0);
    if (result != AIRSPYHF_SUCCESS) {
      log_error("airspyhf_set_lib_dsp() failed: %d", result);
      goto cleanup;
    }
  } else {
    result = airspyhf_set_lib_dsp(private_data->dev, 1);
    if (result != AIRSPYHF_SUCCESS) {
      log_error("airspyhf_set_lib_dsp() failed: %d", result);
      goto cleanup;
    }
  }

  // Set Bias-T if requested
  if (config->sdr_general.bias_t_enable) {
    log_info("Enabling Bias-T...");
    result = airspyhf_set_user_output(private_data->dev, AIRSPYHF_USER_OUTPUT_0,
                                      AIRSPYHF_USER_OUTPUT_HIGH);
    if (result != AIRSPYHF_SUCCESS) {
      log_warn(
          "Failed to enable Bias-T: %d (this device may not support bias-T)",
          result);
    }
  }

  app->module.input_bytes_per_iq_sample = (get_bytes_per_iq_sample(CF32));
  app->module.input_info.frames = -1;

  success = true;

cleanup:
  if (!success) {
    // Cleanup will be handled by input_airspyhf_cleanup()
  }
  return success;
}

static void input_airspyhf_stop_sample_queue_push(ModuleContext *context);

static void *input_airspyhf_push_samples_to_queue(ModuleContext *context,
                                                  QueueSamples queue_samples,
                                                  void *process_chain_context) {
  context->app->module.queue_samples = queue_samples;
  context->app->module.process_chain_context = process_chain_context;
  AppContext *app = context->app;
  AirspyHFContext *private_data =
      (AirspyHFContext *)app->module.input_private_data;
  int result;
  airspyhf_sample_block_cb_fn callback_fn;
  callback_fn = input_airspyhf_buffered_stream_callback;

  if (!driver_start_streaming(&private_data->state)) {
    return NULL;
  }
  result = airspyhf_start(private_data->dev, callback_fn, app);
  if (result != AIRSPYHF_SUCCESS) {
    driver_finish_streaming(&private_data->state);
    char error_buffer[256];
    snprintf(error_buffer, sizeof(error_buffer), "airspyhf_start() failed: %d",
             result);
    request_forceful_shutdown(error_buffer, app);
    return NULL;
  }

  // Wait for the shutdown signal (Event-driven)
  if (app->process_chain.shutdown_event) {
    wait_event_wait(app->process_chain.shutdown_event);
  }

  // Stop on this thread: shutdown is often requested from the library's own
  // callback thread, where stopping would make the library join itself.
  driver_stop_streaming(&private_data->state);
  if (airspyhf_is_streaming(private_data->dev)) {
    log_debug("Stopping Airspy HF+ stream...");
    result = airspyhf_stop(private_data->dev);
    if (result != AIRSPYHF_SUCCESS) {
      log_error("Failed to stop Airspy HF+ RX: %d", result);
    }
  }
  return NULL;
}

// May run on the library's callback thread, so it only flags the stream; the
// streaming thread stops the hardware once shutdown_event wakes it.
static void input_airspyhf_stop_sample_queue_push(ModuleContext *context) {
  AppContext *app = context ? context->app : NULL;
  if (app && app->module.input_private_data) {
    driver_stop_streaming(
        &((AirspyHFContext *)app->module.input_private_data)->state);
  }
}

static void input_airspyhf_cleanup(ModuleContext *context) {
  AppContext *app = context ? context->app : NULL;
  if (app && app->module.input_private_data) {
    AirspyHFContext *private_data =
        (AirspyHFContext *)app->module.input_private_data;
    if (driver_close(&private_data->state)) {
      if (private_data->dev && airspyhf_is_streaming(private_data->dev)) {
        airspyhf_stop(private_data->dev);
      }
    }
    if (private_data->dev) {
      airspyhf_close(private_data->dev);
      private_data->dev = NULL;
    }
    app->module.input_private_data = NULL;
  }
}

// --- The InputModuleInterface V-Table ---
static InputModuleInterface s_input_airspyhf_api = {
    .initialize = input_airspyhf_initialize,
    .push_samples_to_queue = input_airspyhf_push_samples_to_queue,
    .stop_sample_queue_push = input_airspyhf_stop_sample_queue_push,
    .cleanup = input_airspyhf_cleanup,
    .get_summary_info = input_airspyhf_get_summary_info,
    .validate_options = input_airspyhf_validate_options,
    .validate_generic_options = input_airspyhf_validate_generic_options,
    .pre_stream_iq_correction = NULL,
};

// --- Auto-Registration ---
static void __attribute__((constructor)) register_module(void) {
  Module m = {
      .name = "airspyhf",
      .type = MODULE_TYPE_INPUT,
      .default_filter_attenuation_db = AIRSPYHF_DEFAULT_FILTER_ATTENUATION_DB,
      .api = (void *)&s_input_airspyhf_api,
      .process_chain_mode = PROCESS_CHAIN_MODE_ASYNCHRONOUS_PUSH,
      .set_default_config = input_airspyhf_set_default_config,
      .get_cli_options = input_airspyhf_get_cli_options,
      .requires_input_path = false,
      .requires_output_path = false,
      .default_demod_audio_buffer_size = AIRSPYHF_DEMOD_AUDIO_BUFFER_SIZE,
  };
  module_registry_add(&m);
}
