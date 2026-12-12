/**
 * @file input/hydrasdr.c
 * @brief Input source module for HydraSDR devices.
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
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Module-specific includes
#include <hydrasdr.h>

// --- Default Configuration ---
#define HYDRASDR_DEFAULT_FILTER_ATTENUATION_DB 80.0f
#define HYDRASDR_DEFAULT_SAMPLE_RATE 2500000.0
#define HYDRASDR_DEFAULT_SAMPLE_FORMAT CS16
#define HYDRASDR_DEFAULT_GAIN_VALUE 10
#define HYDRASDR_DEFAULT_LNA_GAIN 5
#define HYDRASDR_DEFAULT_MIXER_GAIN 5
#define HYDRASDR_DEFAULT_VGA_GAIN 5
#define HYDRASDR_DEMOD_AUDIO_BUFFER_SIZE (128 * 1024)

// Max expected buffer size for unpacking.
// HydraSDR USB transfers are typically 128KB - 256KB.
// We'll allocate enough space for 256K complex samples (16-bit I/Q) to be safe.
// 262144 samples * 4 bytes/sample = ~1MB.
#define HYDRASDR_UNPACK_BUFFER_SAMPLES 262144

// --- Private Module Configuration ---
static struct {
  char *gain_mode;
  bool gain_mode_provided;
  int gain_value;
  bool gain_value_provided;
  int hydrasdr_gain_value_arg;
  int lna_gain;
  bool lna_gain_provided;
  int hydrasdr_lna_gain_arg;
  int mixer_gain;
  bool mixer_gain_provided;
  int hydrasdr_mixer_gain_arg;
  int vga_gain;
  bool vga_gain_provided;
  int hydrasdr_vga_gain_arg;
  char *sample_format;
  bool sample_format_provided;
  char *serial_str;
  uint64_t serial_number;
  bool packing_enabled;
} s_hydrasdr_config;

// --- Private Module State ---
typedef struct {
  struct hydrasdr_device *dev;
  enum hydrasdr_sample_type sample_type;
  const char *board_name; // "HydraSDR R2", "HydraSDR Mini", etc.
  atomic_int state;
} HydraSDRContext;

static void input_hydrasdr_set_default_config(AppConfig *config) {
  config->input_sample_rate_hz = HYDRASDR_DEFAULT_SAMPLE_RATE;
  s_hydrasdr_config.gain_value = HYDRASDR_DEFAULT_GAIN_VALUE;
  s_hydrasdr_config.hydrasdr_gain_value_arg = HYDRASDR_DEFAULT_GAIN_VALUE;
  s_hydrasdr_config.lna_gain = HYDRASDR_DEFAULT_LNA_GAIN;
  s_hydrasdr_config.hydrasdr_lna_gain_arg = HYDRASDR_DEFAULT_LNA_GAIN;
  s_hydrasdr_config.mixer_gain = HYDRASDR_DEFAULT_MIXER_GAIN;
  s_hydrasdr_config.hydrasdr_mixer_gain_arg = HYDRASDR_DEFAULT_MIXER_GAIN;
  s_hydrasdr_config.vga_gain = HYDRASDR_DEFAULT_VGA_GAIN;
  s_hydrasdr_config.hydrasdr_vga_gain_arg = HYDRASDR_DEFAULT_VGA_GAIN;
}

// clang-format off
static const struct argparse_option input_hydrasdr_cli_options[] = {
        OPT_GROUP("HydraSDR Input (hydrasdr)"),
        OPT_STRING( 0, "hydrasdr-gain-mode", &s_hydrasdr_config.gain_mode, "Gain mode: 'linearity', 'sensitivity', or 'manual'. (Default: AGC)", NULL, 0, 0),
        OPT_INTEGER( 0, "hydrasdr-gain-value", &s_hydrasdr_config.hydrasdr_gain_value_arg, "Gain value for linearity/sensitivity modes (0-21). (Default: 10)", NULL, 0, 0),
        OPT_INTEGER(0, "hydrasdr-lna-gain", &s_hydrasdr_config.hydrasdr_lna_gain_arg, "Manual LNA gain (0-14). Only with manual mode. (Default: 5)", NULL, 0, 0),
        OPT_INTEGER(0, "hydrasdr-mixer-gain", &s_hydrasdr_config.hydrasdr_mixer_gain_arg, "Manual Mixer gain (0-15). Only with manual mode. (Default: 5)", NULL, 0, 0),
        OPT_INTEGER(0, "hydrasdr-vga-gain", &s_hydrasdr_config.hydrasdr_vga_gain_arg, "Manual VGA gain (0-15). Only with manual mode. (Default: 5)", NULL, 0, 0),
        OPT_STRING(0, "hydrasdr-sample-format", &s_hydrasdr_config.sample_format, "Sample format: 'cf32' or 'cs16'. (Default: cs16)", NULL, 0, 0),
        OPT_STRING(0, "hydrasdr-serial", &s_hydrasdr_config.serial_str, "Select device by serial number (hex, e.g., 0x123456789ABCDEF0).", NULL, 0, 0),
        OPT_BOOLEAN(0, "hydrasdr-packing", &s_hydrasdr_config.packing_enabled, "Enable bit-packing mode (12-bit samples).", NULL, 0, 0),
};
// clang-format on

static const struct argparse_option *
input_hydrasdr_get_cli_options(int *count) {
  *count = sizeof(input_hydrasdr_cli_options) /
           sizeof(input_hydrasdr_cli_options[0]);
  return input_hydrasdr_cli_options;
}

static void input_hydrasdr_get_summary_info(const ModuleContext *context,
                                            SummaryInfo *info);
static bool input_hydrasdr_validate_options(AppContext *app);
static bool input_hydrasdr_validate_generic_options(const AppConfig *config);

static int input_hydrasdr_buffered_stream_callback(hydrasdr_transfer *transfer);

static bool input_hydrasdr_validate_generic_options(const AppConfig *config) {
  if (config->rf_freq_hz <= 0.0) {
    log_error("HydraSDR input requires the --sdr-rf-freq option.");
    return false;
  }
  return true;
}

static bool input_hydrasdr_validate_options(AppContext *app) {
  (void)app;
  // Gain Mode Validation
  if (s_hydrasdr_config.gain_mode) {
    s_hydrasdr_config.gain_mode_provided = true;
    if (strcasecmp(s_hydrasdr_config.gain_mode, "linearity") != 0 &&
        strcasecmp(s_hydrasdr_config.gain_mode, "sensitivity") != 0 &&
        strcasecmp(s_hydrasdr_config.gain_mode, "manual") != 0) {
      log_error("Invalid --hydrasdr-gain-mode '%s'. Must be 'linearity', "
                "'sensitivity', or 'manual'.",
                s_hydrasdr_config.gain_mode);
      return false;
    }
  }

  // Gain Value Validation
  if (s_hydrasdr_config.hydrasdr_gain_value_arg !=
      HYDRASDR_DEFAULT_GAIN_VALUE) {
    if (s_hydrasdr_config.hydrasdr_gain_value_arg < 0 ||
        s_hydrasdr_config.hydrasdr_gain_value_arg > 21) {
      log_error("Invalid --hydrasdr-gain-value %d. Must be between 0 and 21.",
                s_hydrasdr_config.hydrasdr_gain_value_arg);
      return false;
    }
    s_hydrasdr_config.gain_value = s_hydrasdr_config.hydrasdr_gain_value_arg;
    s_hydrasdr_config.gain_value_provided = true;
  }

  // LNA Gain Validation
  if (s_hydrasdr_config.hydrasdr_lna_gain_arg != HYDRASDR_DEFAULT_LNA_GAIN) {
    if (s_hydrasdr_config.hydrasdr_lna_gain_arg < 0 ||
        s_hydrasdr_config.hydrasdr_lna_gain_arg > 14) {
      log_error("Invalid --hydrasdr-lna-gain %d. Must be between 0 and 14.",
                s_hydrasdr_config.hydrasdr_lna_gain_arg);
      return false;
    }
    s_hydrasdr_config.lna_gain = s_hydrasdr_config.hydrasdr_lna_gain_arg;
    s_hydrasdr_config.lna_gain_provided = true;
  }

  // Mixer Gain Validation
  if (s_hydrasdr_config.hydrasdr_mixer_gain_arg !=
      HYDRASDR_DEFAULT_MIXER_GAIN) {
    if (s_hydrasdr_config.hydrasdr_mixer_gain_arg < 0 ||
        s_hydrasdr_config.hydrasdr_mixer_gain_arg > 15) {
      log_error("Invalid --hydrasdr-mixer-gain %d. Must be between 0 and 15.",
                s_hydrasdr_config.hydrasdr_mixer_gain_arg);
      return false;
    }
    s_hydrasdr_config.mixer_gain = s_hydrasdr_config.hydrasdr_mixer_gain_arg;
    s_hydrasdr_config.mixer_gain_provided = true;
  }

  // VGA Gain Validation
  if (s_hydrasdr_config.hydrasdr_vga_gain_arg != HYDRASDR_DEFAULT_VGA_GAIN) {
    if (s_hydrasdr_config.hydrasdr_vga_gain_arg < 0 ||
        s_hydrasdr_config.hydrasdr_vga_gain_arg > 15) {
      log_error("Invalid --hydrasdr-vga-gain %d. Must be between 0 and 15.",
                s_hydrasdr_config.hydrasdr_vga_gain_arg);
      return false;
    }
    s_hydrasdr_config.vga_gain = s_hydrasdr_config.hydrasdr_vga_gain_arg;
    s_hydrasdr_config.vga_gain_provided = true;
  }

  // Sample Format Validation
  if (s_hydrasdr_config.sample_format) {
    s_hydrasdr_config.sample_format_provided = true;
    if (strcasecmp(s_hydrasdr_config.sample_format, "cf32") != 0 &&
        strcasecmp(s_hydrasdr_config.sample_format, "cs16") != 0) {
      log_error(
          "Invalid --hydrasdr-sample-format '%s'. Must be 'cf32' or 'cs16'.",
          s_hydrasdr_config.sample_format);
      return false;
    }
  }

  // Serial Number Validation
  if (s_hydrasdr_config.serial_str != NULL) {
    if (s_hydrasdr_config.serial_str[0] == '\0' ||
        strchr(s_hydrasdr_config.serial_str, '-') != NULL) {
      log_error("Invalid --hydrasdr-serial '%s'. Must be a 64-bit hexadecimal "
                "serial number.",
                s_hydrasdr_config.serial_str);
      return false;
    }
    char *end_pointer = NULL;
    errno = 0;
    unsigned long long parsed_serial =
        strtoull(s_hydrasdr_config.serial_str, &end_pointer, 16);
    if (errno == ERANGE || end_pointer == s_hydrasdr_config.serial_str ||
        *end_pointer != '\0') {
      log_error("Invalid --hydrasdr-serial '%s'. Must be a 64-bit hexadecimal "
                "serial number.",
                s_hydrasdr_config.serial_str);
      return false;
    }
    s_hydrasdr_config.serial_number = (uint64_t)parsed_serial;
  }

  // Validate that manual gain options are only used with manual mode
  if ((s_hydrasdr_config.lna_gain_provided ||
       s_hydrasdr_config.mixer_gain_provided ||
       s_hydrasdr_config.vga_gain_provided) &&
      s_hydrasdr_config.gain_mode_provided &&
      strcasecmp(s_hydrasdr_config.gain_mode, "manual") != 0) {
    log_error("Manual gain options (--hydrasdr-lna-gain, "
              "--hydrasdr-mixer-gain, --hydrasdr-vga-gain) can only be used "
              "with --hydrasdr-gain-mode manual.");
    return false;
  }

  // Validate that gain-value is only used with linearity/sensitivity modes
  if (s_hydrasdr_config.gain_value_provided &&
      s_hydrasdr_config.gain_mode_provided &&
      strcasecmp(s_hydrasdr_config.gain_mode, "manual") == 0) {
    log_error("Option --hydrasdr-gain-value cannot be used with "
              "--hydrasdr-gain-mode manual. Use --hydrasdr-lna-gain, "
              "--hydrasdr-mixer-gain, and --hydrasdr-vga-gain instead.");
    return false;
  }

  return true;
}

static int
input_hydrasdr_buffered_stream_callback(hydrasdr_transfer *transfer) {
  AppContext *app = (AppContext *)transfer->ctx;

  if (is_shutdown_requested() || input_has_error(app)) {
    return -1;
  }

  if (transfer->sample_count == 0) {
    return 0;
  }

  // Determine the sample format from the transfer
  switch (transfer->sample_type) {
  case HYDRASDR_SAMPLE_INT16_IQ:
    // When packing is enabled, the library unpacks to INT16_IQ automatically
    if (!app->module.queue_samples(app->module.process_chain_context,
                                   transfer->samples, transfer->sample_count,
                                   CS16)) {
    }
    break;

  case HYDRASDR_SAMPLE_FLOAT32_IQ:
    if (!app->module.queue_samples(app->module.process_chain_context,
                                   transfer->samples, transfer->sample_count,
                                   CF32)) {
    }
    break;

  case HYDRASDR_SAMPLE_INT16_REAL:
  case HYDRASDR_SAMPLE_FLOAT32_REAL:
  case HYDRASDR_SAMPLE_UINT16_REAL:
    // Real (non-IQ) sample formats are not supported for this device.
    request_forceful_shutdown("HydraSDR real sample format not supported.",
                              app);
    return -1;

  case HYDRASDR_SAMPLE_RAW:
    // We force INT16_IQ mode during initialization, so we should not see RAW
    // here. If we do, it implies the library failed to unpack or configuration
    // is wrong.
    request_forceful_shutdown(
        "HydraSDR unexpected RAW sample type. Library unpacking config error?",
        app);
    return -1;

  default:
    request_forceful_shutdown("HydraSDR unknown sample type received.", app);
    return -1;
  }

  return 0;
}

static void input_hydrasdr_get_summary_info(const ModuleContext *context,
                                            SummaryInfo *info) {
  const AppConfig *config = context->config;
  const AppContext *app = context->app;
  HydraSDRContext *private_data =
      (HydraSDRContext *)app->module.input_private_data;

  // Use dynamic board name if available, else fallback
  const char *source_name = (private_data && private_data->board_name)
                                ? private_data->board_name
                                : "HydraSDR (Unknown)";
  utility_add_summary_item(info, "Input Source", "%s", source_name);

  // Determine format string
  const char *format_str = "Unknown";
  if (private_data && private_data->sample_type == HYDRASDR_SAMPLE_INT16_IQ) {
    format_str = "16-bit Signed Complex (cs16)";
  } else if (private_data &&
             private_data->sample_type == HYDRASDR_SAMPLE_FLOAT32_IQ) {
    format_str = "32-bit Float Complex (cf32)";
  }

  utility_add_summary_item(info, "Input Format", "%s", format_str);
  utility_add_summary_item(info, "Input Sample Rate", "%.15g Hz",
                           config->input_sample_rate_hz);

  // Gain reporting
  if (s_hydrasdr_config.gain_mode_provided) {
    if (strcasecmp(s_hydrasdr_config.gain_mode, "linearity") == 0) {
      utility_add_summary_item(info, "Gain Mode", "Linearity (Level: %d)",
                               s_hydrasdr_config.gain_value);
    } else if (strcasecmp(s_hydrasdr_config.gain_mode, "sensitivity") == 0) {
      utility_add_summary_item(info, "Gain Mode", "Sensitivity (Level: %d)",
                               s_hydrasdr_config.gain_value);
    } else if (strcasecmp(s_hydrasdr_config.gain_mode, "manual") == 0) {
      utility_add_summary_item(info, "Gain Mode", "Manual");
      utility_add_summary_item(info, "LNA Gain", "%d",
                               s_hydrasdr_config.lna_gain);
      utility_add_summary_item(info, "Mixer Gain", "%d",
                               s_hydrasdr_config.mixer_gain);
      utility_add_summary_item(info, "VGA Gain", "%d",
                               s_hydrasdr_config.vga_gain);
    }
  } else {
    utility_add_summary_item(info, "Gain", "Automatic (AGC)");
  }

  if (s_hydrasdr_config.packing_enabled) {
    utility_add_summary_item(info, "Packing", "Enabled");
  }

  utility_add_summary_item(info, "Bias-T", "%s",
                           config->sdr_general.bias_t_enable ? "Enabled"
                                                             : "Disabled");
}

static bool input_hydrasdr_initialize(ModuleContext *context) {
  const AppConfig *config = context->config;
  AppContext *app = context->app;
  int result;
  bool success = false;

  HydraSDRContext *private_data = (HydraSDRContext *)mem_arena_alloc(
      &app->process_chain.setup_arena, sizeof(HydraSDRContext), true);
  if (!private_data) {
    return false;
  }
  private_data->dev = NULL;

  driver_state_init(&private_data->state);
  private_data->board_name = "HydraSDR Unknown"; // Default

  app->module.input_private_data = private_data;

  // Open device
  if (s_hydrasdr_config.serial_str != NULL) {
    result =
        hydrasdr_open_sn(&private_data->dev, s_hydrasdr_config.serial_number);
  } else {
    result = hydrasdr_open(&private_data->dev);
  }

  if (result != HYDRASDR_SUCCESS) {
    log_error("hydrasdr_open() failed: %s (%d)", hydrasdr_error_name(result),
              result);
    private_data->dev = NULL;
    goto cleanup;
  }

  // --- STEP 1: Capability Query & Identify Board ---
  hydrasdr_device_info_t info = {0};
  result = hydrasdr_get_device_info(private_data->dev, &info);
  if (result == HYDRASDR_SUCCESS) {
    private_data->board_name =
        mem_arena_strdup(&app->process_chain.setup_arena, info.board_name);
    if (!private_data->board_name) {
      private_data->board_name = "Unknown HydraSDR";
    }
  } else {
    private_data->board_name = "Unknown HydraSDR";
  }
  log_info("Using HydraSDR device: %s", private_data->board_name);

  // Get and validate supported sample rates
  uint32_t num_rates = 0;
  result = hydrasdr_get_samplerates(private_data->dev, &num_rates, 0);
  if (result != HYDRASDR_SUCCESS) {
    log_error("Failed to get number of supported sample rates: %s (%d)",
              hydrasdr_error_name(result), result);
    goto cleanup;
  }

  uint32_t *rates = (uint32_t *)mem_arena_alloc(
      &app->process_chain.setup_arena, num_rates * sizeof(uint32_t), false);
  if (!rates) {
    goto cleanup;
  }

  result = hydrasdr_get_samplerates(private_data->dev, rates, num_rates);
  if (result != HYDRASDR_SUCCESS) {
    log_error("Failed to get supported sample rates: %s (%d)",
              hydrasdr_error_name(result), result);
    goto cleanup;
  }

  bool rate_supported = false;
  uint32_t requested_rate = (uint32_t)config->input_sample_rate_hz;
  for (uint32_t rate_index = 0; rate_index < num_rates; rate_index++) {
    if (rates[rate_index] == requested_rate) {
      rate_supported = true;
      break;
    }
  }

  if (!rate_supported) {
    log_error("Requested sample rate %.15g Hz is not supported.",
              config->input_sample_rate_hz);
    log_error("Supported rates are:");
    for (uint32_t rate_index = 0; rate_index < num_rates; rate_index++) {
      log_error("  %u Hz", rates[rate_index]);
    }
    goto cleanup;
  }

  // Determine sample format and packing
  // Default assumption
  private_data->sample_type = HYDRASDR_SAMPLE_INT16_IQ;
  app->module.input_format = CS16;

  if (s_hydrasdr_config.packing_enabled) {
    log_info("Enabling bit-packing mode (12-bit).");
    result = hydrasdr_set_packing(private_data->dev, 1);
    if (result != HYDRASDR_SUCCESS) {
      log_warn("Failed to enable packing mode: %s (%d)",
               hydrasdr_error_name(result), result);
    } else {
      // FORCE format to CS16 if packing enabled, even if user asked for CF32.
      if (s_hydrasdr_config.sample_format_provided &&
          strcasecmp(s_hydrasdr_config.sample_format, "cf32") == 0) {
        log_warn("HydraSDR Packing enabled: Overriding sample format to CS16 "
                 "(Packed mode does not support Float).");
      }
      app->module.input_format = CS16;

      // When packing is enabled, we MUST force the sample type to INT16_IQ.
      // This tells the library to unpack the raw 12-bit data into 16-bit
      // integers for us.
      private_data->sample_type = HYDRASDR_SAMPLE_INT16_IQ;
    }
  } else if (s_hydrasdr_config.sample_format_provided) {
    // --- Complex (IQ) Formats ---
    if (strcasecmp(s_hydrasdr_config.sample_format, "cf32") == 0) {
      private_data->sample_type = HYDRASDR_SAMPLE_FLOAT32_IQ;
      app->module.input_format = CF32;
    } else if (strcasecmp(s_hydrasdr_config.sample_format, "cs16") == 0) {
      private_data->sample_type = HYDRASDR_SAMPLE_INT16_IQ;
      app->module.input_format = CS16;
    }
  }

  // Set Bias-T if requested
  if (config->sdr_general.bias_t_enable) {
    log_info("Enabling Bias-T...");
    result = hydrasdr_set_rf_bias(private_data->dev, 1);
    if (result != HYDRASDR_SUCCESS) {
      log_error("hydrasdr_set_rf_bias() failed: %s (%d)",
                hydrasdr_error_name(result), result);
      goto cleanup;
    }
  }

  app->module.input_bytes_per_iq_sample =
      get_bytes_per_iq_sample(app->module.input_format);
  app->module.input_info.frames = -1;

  success = true;

cleanup:
  if (!success) {
    // Cleanup will be handled by input_hydrasdr_cleanup()
  }
  return success;
}

static void input_hydrasdr_stop_sample_queue_push(ModuleContext *context);

static void *input_hydrasdr_push_samples_to_queue(ModuleContext *context,
                                                  QueueSamples queue_samples,
                                                  void *process_chain_context) {
  context->app->module.queue_samples = queue_samples;
  context->app->module.process_chain_context = process_chain_context;
  AppContext *app = context->app;
  HydraSDRContext *private_data =
      (HydraSDRContext *)app->module.input_private_data;
  int result;

  // Initialization order matching libhydrasdr README
  hydrasdr_device_info_t info = {0};
  result = hydrasdr_get_device_info(private_data->dev, &info);
  if (result != HYDRASDR_SUCCESS) {
    char error_buffer[256];
    snprintf(error_buffer, sizeof(error_buffer),
             "hydrasdr_get_device_info() failed: %s (%d)",
             hydrasdr_error_name(result), result);
    request_forceful_shutdown(error_buffer, app);
    return NULL;
  }

  uint32_t sample_rate_count = 0;
  hydrasdr_get_samplerates(private_data->dev, &sample_rate_count, 0);
  uint32_t *samplerates = (uint32_t *)mem_arena_alloc(
      &app->process_chain.setup_arena, sample_rate_count * sizeof(uint32_t),
      false);
  if (samplerates) {
    hydrasdr_get_samplerates(private_data->dev, samplerates, sample_rate_count);
  }

  result =
      hydrasdr_set_freq(private_data->dev, (uint64_t)app->config->rf_freq_hz);
  if (result != HYDRASDR_SUCCESS) {
    char error_buffer[256];
    snprintf(error_buffer, sizeof(error_buffer),
             "hydrasdr_set_freq() failed: %s (%d)", hydrasdr_error_name(result),
             result);
    request_forceful_shutdown(error_buffer, app);
    return NULL;
  }

  // TODO: We skip setting decimation for now so it defaults to LOW_BANDWIDTH.
  // In the future, we may want to expose a CLI option to toggle HD mode.
  // Skipped bandwidth (Auto-bandwidth selected by library)

  result = hydrasdr_set_samplerate(private_data->dev,
                                   (uint32_t)app->config->input_sample_rate_hz);
  if (result != HYDRASDR_SUCCESS) {
    char error_buffer[256];
    snprintf(error_buffer, sizeof(error_buffer),
             "hydrasdr_set_samplerate() failed: %s (%d)",
             hydrasdr_error_name(result), result);
    request_forceful_shutdown(error_buffer, app);
    return NULL;
  }

  result =
      hydrasdr_set_sample_type(private_data->dev, private_data->sample_type);
  if (result != HYDRASDR_SUCCESS) {
    char error_buffer[256];
    snprintf(error_buffer, sizeof(error_buffer),
             "hydrasdr_set_sample_type() failed: %s (%d)",
             hydrasdr_error_name(result), result);
    request_forceful_shutdown(error_buffer, app);
    return NULL;
  }

  bool any_gain_option_specified = s_hydrasdr_config.gain_mode_provided ||
                                   s_hydrasdr_config.lna_gain_provided ||
                                   s_hydrasdr_config.mixer_gain_provided ||
                                   s_hydrasdr_config.vga_gain_provided;

  if (!any_gain_option_specified) {
    // Enable AGC only if supported
    log_info("Enabling automatic gain control (AGC)...");
    if (info.features & HYDRASDR_CAP_LNA_AGC) {
      hydrasdr_set_gain(private_data->dev, HYDRASDR_GAIN_TYPE_LNA_AGC, 1);
    }
    if (info.features & HYDRASDR_CAP_MIXER_AGC) {
      hydrasdr_set_gain(private_data->dev, HYDRASDR_GAIN_TYPE_MIXER_AGC, 1);
    }
  } else {
    // Disable AGC if supported
    if (info.features & HYDRASDR_CAP_LNA_AGC)
      hydrasdr_set_gain(private_data->dev, HYDRASDR_GAIN_TYPE_LNA_AGC, 0);
    if (info.features & HYDRASDR_CAP_MIXER_AGC)
      hydrasdr_set_gain(private_data->dev, HYDRASDR_GAIN_TYPE_MIXER_AGC, 0);

    // Apply gain settings
    if (s_hydrasdr_config.gain_mode_provided) {
      if (strcasecmp(s_hydrasdr_config.gain_mode, "linearity") == 0) {
        if (info.features & HYDRASDR_CAP_LINEARITY_GAIN) {
          hydrasdr_set_gain(private_data->dev, HYDRASDR_GAIN_TYPE_LINEARITY,
                            s_hydrasdr_config.gain_value);
        } else {
          request_forceful_shutdown(
              "Linearity gain mode is not supported by this hardware.", app);
          return NULL;
        }
      } else if (strcasecmp(s_hydrasdr_config.gain_mode, "sensitivity") == 0) {
        if (info.features & HYDRASDR_CAP_SENSITIVITY_GAIN) {
          hydrasdr_set_gain(private_data->dev, HYDRASDR_GAIN_TYPE_SENSITIVITY,
                            s_hydrasdr_config.gain_value);
        } else {
          request_forceful_shutdown(
              "Sensitivity gain mode is not supported by this hardware.", app);
          return NULL;
        }
      } else if (strcasecmp(s_hydrasdr_config.gain_mode, "manual") == 0) {
        if (info.features & HYDRASDR_CAP_LNA_GAIN)
          hydrasdr_set_gain(private_data->dev, HYDRASDR_GAIN_TYPE_LNA,
                            s_hydrasdr_config.lna_gain);
        if (info.features & HYDRASDR_CAP_MIXER_GAIN)
          hydrasdr_set_gain(private_data->dev, HYDRASDR_GAIN_TYPE_MIXER,
                            s_hydrasdr_config.mixer_gain);
        if (info.features & HYDRASDR_CAP_VGA_GAIN)
          hydrasdr_set_gain(private_data->dev, HYDRASDR_GAIN_TYPE_VGA,
                            s_hydrasdr_config.vga_gain);
      }
    }
  }

  hydrasdr_sample_block_cb_fn callback_fn =
      input_hydrasdr_buffered_stream_callback;
  if (!driver_start_streaming(&private_data->state)) {
    return NULL;
  }
  result = hydrasdr_start_rx(private_data->dev, callback_fn, app);
  if (result != HYDRASDR_SUCCESS) {
    driver_finish_streaming(&private_data->state);
    char error_buffer[256];
    snprintf(error_buffer, sizeof(error_buffer),
             "hydrasdr_start_rx() failed: %s (%d)", hydrasdr_error_name(result),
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
  if (hydrasdr_is_streaming(private_data->dev) == HYDRASDR_TRUE) {
    log_debug("Stopping HydraSDR stream...");
    result = hydrasdr_stop_rx(private_data->dev);
    if (result != HYDRASDR_SUCCESS) {
      log_error("Failed to stop HydraSDR RX: %s (%d)", hydrasdr_error_name(result), result);
    }
  }
  return NULL;
}

// May run on the library's callback thread, so it only flags the stream; the
// streaming thread stops the hardware once shutdown_event wakes it.
static void input_hydrasdr_stop_sample_queue_push(ModuleContext *context) {
  AppContext *app = context ? context->app : NULL;
  if (app && app->module.input_private_data) {
    driver_stop_streaming(&((HydraSDRContext *)app->module.input_private_data)->state);
  }
}

static void input_hydrasdr_cleanup(ModuleContext *context) {
  AppContext *app = context ? context->app : NULL;
  if (app && app->module.input_private_data) {
    HydraSDRContext *private_data =
        (HydraSDRContext *)app->module.input_private_data;
    if (driver_close(&private_data->state)) {
      if (private_data->dev &&
          hydrasdr_is_streaming(private_data->dev) == HYDRASDR_TRUE) {
        hydrasdr_stop_rx(private_data->dev);
      }
    }
    if (private_data->dev) {
      hydrasdr_close(private_data->dev);
      private_data->dev = NULL;
    }
    app->module.input_private_data = NULL;
  }
  log_debug("Exiting HydraSDR library...");
}

// --- The InputModuleInterface V-Table ---
static InputModuleInterface s_input_hydrasdr_api = {
    .initialize = input_hydrasdr_initialize,
    .push_samples_to_queue = input_hydrasdr_push_samples_to_queue,
    .stop_sample_queue_push = input_hydrasdr_stop_sample_queue_push,
    .cleanup = input_hydrasdr_cleanup,
    .get_summary_info = input_hydrasdr_get_summary_info,
    .validate_options = input_hydrasdr_validate_options,
    .validate_generic_options = input_hydrasdr_validate_generic_options,
    .pre_stream_iq_correction = NULL,
};

// --- Auto-Registration ---
static void __attribute__((constructor)) register_module(void) {
  Module m = {
      .name = "hydrasdr",
      .type = MODULE_TYPE_INPUT,
      .default_filter_attenuation_db = HYDRASDR_DEFAULT_FILTER_ATTENUATION_DB,
      .api = (void *)&s_input_hydrasdr_api,
      .process_chain_mode = PROCESS_CHAIN_MODE_ASYNCHRONOUS_PUSH,
      .set_default_config = input_hydrasdr_set_default_config,
      .get_cli_options = input_hydrasdr_get_cli_options,
      .requires_input_path = false,
      .requires_output_path = false,
      .default_demod_audio_buffer_size = HYDRASDR_DEMOD_AUDIO_BUFFER_SIZE,
  };
  module_registry_add(&m);
}
