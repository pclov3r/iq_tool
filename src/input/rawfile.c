/**
 * @file input/rawfile.c
 * @brief Input source module for raw binary I/Q sample files.
 */

#include "app_context.h"
#include "argparse.h"

#include "log.h"
#include "mem_arena.h"
#include "module_registry.h"
#include "platform.h"
#include "sample_format_table.h"
#include "signal_handler.h"
#include "utilities.h"
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "dsp/iq_correction.h"

// --- Default Configuration ---
#define RAWFILE_DEMOD_AUDIO_BUFFER_SIZE (128 * 1024)

static struct {
  float raw_file_sample_rate_hz_arg;
  char *format_str;
  bool repeat_enabled; // Loop state
} s_rawfile_config = {.raw_file_sample_rate_hz_arg = 0.0f,
                      .format_str = NULL,
                      .repeat_enabled = false};

// This is the private data structure for the Raw File input module.
typedef struct {
  FILE *infile;
  bool repeat_enabled; // Loop state
} RawfileInputContext;

// clang-format off
static const struct argparse_option input_rawfile_cli_options[] = {
        OPT_GROUP("Raw File Input (rawfile)"),
        OPT_FLOAT(0, "rawfile-input-sample-rate", &s_rawfile_config.raw_file_sample_rate_hz_arg, "(Required) The sample rate of the RAW input file.", NULL, 0, 0),
        OPT_STRING(0, "rawfile-input-sample-format", &s_rawfile_config.format_str, "(Required) The sample format of the RAW input file.", NULL, 0, 0),
        OPT_BOOLEAN(0, "rawfile-repeat", &s_rawfile_config.repeat_enabled, "Loop the RAW input file.", NULL, 0, 0),
};
// clang-format on

static const struct argparse_option *input_rawfile_get_cli_options(int *count) {
  *count =
      sizeof(input_rawfile_cli_options) / sizeof(input_rawfile_cli_options[0]);
  return input_rawfile_cli_options;
}

static void input_rawfile_get_summary_info(const ModuleContext *context,
                                           SummaryInfo *info);
static bool input_rawfile_validate_options(AppContext *app);
static bool input_rawfile_pre_stream_iq_correction(ModuleContext *context);

static SampleFormat rawfile_format(void) {
  const SampleFormatInfo *info =
      get_format_info_by_name(s_rawfile_config.format_str);
  return info ? info->format_enum : FORMAT_UNKNOWN;
}

static bool input_rawfile_validate_options(AppContext *app) {
  AppConfig *config = (AppConfig *)app->config;
  if (s_rawfile_config.raw_file_sample_rate_hz_arg <= 0.0f) {
    log_error("Missing required option --rawfile-input-sample-rate <hz> for "
              "raw file input.");
    return false;
  }
  config->input_sample_rate_hz =
      (double)s_rawfile_config.raw_file_sample_rate_hz_arg;

  if (!s_rawfile_config.format_str) {
    log_error("Missing required option --rawfile-input-sample-format <format> "
              "for raw file input.");
    return false;
  }
  SampleFormat format = rawfile_format();
  if (format == FORMAT_UNKNOWN || get_bytes_per_iq_sample(format) == 0) {
    log_error("Invalid RAW input format '%s'. See --help for valid formats.",
              s_rawfile_config.format_str);
    return false;
  }

  const char *path = config->input_module.resolved_path;
  if (!path || path[0] == '\0') {
    log_error("RAW file input requires an input file path.");
    return false;
  }
  int64_t file_size = platform_file_size(path);
  if (file_size < 0) {
    log_error("Error opening RAW input file '%s': %s",
              config->input_module.path_arg, strerror(errno));
    return false;
  }
  if (s_rawfile_config.repeat_enabled &&
      file_size < (int64_t)get_bytes_per_iq_sample(format)) {
    log_error("--rawfile-repeat: '%s' contains no samples to repeat.",
              config->input_module.path_arg);
    return false;
  }
  return true;
}

static bool input_rawfile_initialize(ModuleContext *context) {
  const AppConfig *config = context->config;
  AppContext *app = context->app;
  const char *path = config->input_module.resolved_path;

  RawfileInputContext *private_data = (RawfileInputContext *)mem_arena_alloc(
      &app->process_chain.setup_arena, sizeof(RawfileInputContext), true);
  if (!private_data)
    return false;
  app->module.input_private_data = private_data;
  private_data->repeat_enabled = s_rawfile_config.repeat_enabled;

  app->module.input_format = rawfile_format();
  app->module.input_bytes_per_iq_sample =
      get_bytes_per_iq_sample(app->module.input_format);

  int64_t file_size = platform_file_size(path);
  private_data->infile = platform_file_open_read(path);
  if (file_size < 0 || !private_data->infile) {
    log_error("Error opening RAW input file '%s': %s",
              config->input_module.path_arg, strerror(errno));
    return false;
  }
  app->module.input_info.frames =
      file_size / (int64_t)app->module.input_bytes_per_iq_sample;

  log_info("Opening RAW input file: %s", path);
  return true;
}

static size_t input_rawfile_read_chunk(ModuleContext *context, void *buffer,
                                       size_t bytes_to_read) {
  AppContext *app = context->app;
  RawfileInputContext *p =
      (RawfileInputContext *)app->module.input_private_data;
  if (!p || !p->infile || bytes_to_read == 0)
    return 0;

  size_t bytes_read_total = 0;
  while (bytes_read_total < bytes_to_read && !is_shutdown_requested()) {
    size_t read_this_pass =
        fread((char *)buffer + bytes_read_total, 1,
              bytes_to_read - bytes_read_total, p->infile);
    bytes_read_total += read_this_pass;
    if (read_this_pass > 0)
      continue;

    if (ferror(p->infile)) {
      log_error("RAW input read error: %s", strerror(errno));
      request_forceful_shutdown("Rawfile Reader: File read error.", app);
      return 0;
    }
    if (!p->repeat_enabled)
      break; // True EOF
    rewind(p->infile);
    log_info("Looping RAW input back to start.");
  }

  return bytes_read_total;
}

static void *input_rawfile_push_samples_to_queue(ModuleContext *context,
                                                 QueueSamples queue_samples,
                                                 void *process_chain_context) {
  (void)context;
  (void)queue_samples;
  (void)process_chain_context;
  return NULL; // Not used for synchronous file readers
}
static void input_rawfile_stop_sample_queue_push(ModuleContext *context) {
  (void)context;
}

static void input_rawfile_cleanup(ModuleContext *context) {
  AppContext *app = context->app;
  if (app->module.input_private_data) {
    RawfileInputContext *private_data =
        (RawfileInputContext *)app->module.input_private_data;
    if (private_data->infile) {
      fclose(private_data->infile);
      private_data->infile = NULL;
    }
    app->module.input_private_data = NULL;
  }
}

static void input_rawfile_get_summary_info(const ModuleContext *context,
                                           SummaryInfo *info) {
  const AppConfig *config = context->config;
  const AppContext *app = context->app;
  const char *display_path = config->input_module.resolved_path
                                 ? config->input_module.resolved_path
                                 : config->input_module.path_arg;

  utility_add_summary_item(info, "Input File", "%s", display_path);
  utility_add_summary_item(info, "Input Type", "RAW FILE");
  utility_add_summary_item(info, "Input Format", "%s",
                           s_rawfile_config.format_str);
  utility_add_summary_item(info, "Input Sample Rate", "%.15g Hz",
                           config->input_sample_rate_hz);

  char size_buffer[40];
  long long file_size_bytes =
      app->module.input_info.frames * app->module.input_bytes_per_iq_sample;
  utility_add_summary_item(
      info, "Input File Size", "%s",
      utility_format_size(file_size_bytes, size_buffer, sizeof(size_buffer)));
}

static size_t raw_iq_cal_read_cb(void *user_data, void *buffer, size_t bytes) {
  return fread(buffer, 1, bytes, (FILE *)user_data);
}

static bool input_rawfile_pre_stream_iq_correction(ModuleContext *context) {
  AppConfig *config = (AppConfig *)context->config;
  RawfileInputContext *private_data =
      (RawfileInputContext *)context->app->module.input_private_data;

  // This routine is only necessary if I/Q correction is enabled.
  if (!config->dsp.iq_correction.enable) {
    return true;
  }

  // The module's only job is to call the calibration service with its private
  // file handle.
  bool result = iq_correction_run_initial_calibration(
      context, raw_iq_cal_read_cb, private_data->infile);

  rewind(private_data->infile);
  return result;
}

// --- The InputModuleInterface V-Table ---
static InputModuleInterface s_input_rawfile_api = {
    .initialize = input_rawfile_initialize,
    .push_samples_to_queue = input_rawfile_push_samples_to_queue,
    .read_chunk = input_rawfile_read_chunk,
    .stop_sample_queue_push = input_rawfile_stop_sample_queue_push,
    .cleanup = input_rawfile_cleanup,
    .get_summary_info = input_rawfile_get_summary_info,
    .validate_options = input_rawfile_validate_options,
    .validate_generic_options = NULL,
    .pre_stream_iq_correction = input_rawfile_pre_stream_iq_correction,
};

// --- Auto-Registration ---
static void __attribute__((constructor)) register_module(void) {
  Module m = {
      .name = "rawfile",
      .type = MODULE_TYPE_INPUT,
      .default_filter_attenuation_db = 0.0f,
      .api = (void *)&s_input_rawfile_api,
      .process_chain_mode = PROCESS_CHAIN_MODE_SYNCHRONOUS_PULL,
      .set_default_config = NULL,
      .get_cli_options = input_rawfile_get_cli_options,
      .requires_input_path = true,
      .requires_output_path = false,
      .default_demod_audio_buffer_size = RAWFILE_DEMOD_AUDIO_BUFFER_SIZE,
  };
  module_registry_add(&m);
}
