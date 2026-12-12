/**
 * @file main.c
 * @brief Application entry point and top-level lifecycle orchestrator.
 */

/*
 * This tool has undergone extensive, long-duration stability testing
 * using live, FM HD Radio signals. Special thanks to the
 * strong signal strength and highly repetitive playlist of KDON 102.5.
 * If the process_chain can survive that, it can survive anything.
 * It is, for all intents and purposes, Kendrick Lamar Certified.
 *
 * It should also be noted that this codebase is a two-time survivor of a
 * catastrophic 'rm -rf *' event in the wrong directory. Its continued
 * existence is a testament to the importance of git, off-site backups, and
 * the 'make clean' command.
 */

#include "app_context.h"
#include "cli.h"
#include "config/constants.h"
#include "log.h"
#include "mem_arena.h"
#include "module.h"
#include "module_registry.h"
#include "platform.h"
#include "presets_loader.h"
#include "process_chain_context.h"
#include "process_chain_manager.h"
#include "sample_format_table.h"
#include "signal_handler.h"
#include "thread_manager.h"
#include "utilities.h"
#include "utility_threads.h"
#include <errno.h>
#include <locale.h>
#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

// --- Global Variable Definitions ---
pthread_mutex_t g_console_mutex;
atomic_bool g_console_mutex_initialized = ATOMIC_VAR_INIT(false);

// --- Forward Declarations for Static Helper Functions ---
static void initialize_app_context(AppConfig *config, AppContext *app);
static void print_configuration_summary(const AppConfig *config,
                                        const AppContext *app);
static void print_summary_section(const char *header, const SummaryInfo *info,
                                  int w);
static void print_final_summary(const AppConfig *config, const AppContext *app,
                                bool success);
static void console_lock_function(bool lock, void *udata);
static void application_progress_callback(
    unsigned long long current_output_frames, long long total_output_frames,
    unsigned long long current_bytes_written, void *udata);
static bool init_input_module(AppConfig *config, AppContext *app);
static bool init_output_module(AppConfig *config, AppContext *app);
static void close_input_module(AppConfig *config, AppContext *app);
static void close_output_module(AppConfig *config, AppContext *app);

// --- Main Application Entry Point ---

int main(int argc, char *argv[]) {
  setlocale(LC_NUMERIC, "C");

  int exit_status = EXIT_FAILURE;
  AppContext app;
  ProcessChainContext process_chain_context = {0};
  bool resources_initialized = false;
  bool arena_initialized = false;
  bool usage_printed = false;

  AppConfig config;
  memset(&config, 0, sizeof(AppConfig));

  int return_code;

  pthread_mutexattr_t attr;
  if ((return_code = pthread_mutexattr_init(&attr)) != 0) {
    fprintf(stderr, "FATAL: Failed to initialize mutex attributes: %s\n",
            strerror(return_code));
    return EXIT_FAILURE;
  }
  if ((return_code =
           pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_RECURSIVE)) != 0) {
    fprintf(stderr, "FATAL: Failed to set mutex type to recursive: %s\n",
            strerror(return_code));
    pthread_mutexattr_destroy(&attr);
    return EXIT_FAILURE;
  }
  if ((return_code = pthread_mutex_init(&g_console_mutex, &attr)) != 0) {
    fprintf(stderr, "FATAL: Failed to initialize console mutex: %s\n",
            strerror(return_code));
    pthread_mutexattr_destroy(&attr);
    return EXIT_FAILURE;
  }
  pthread_mutexattr_destroy(&attr);
  atomic_store(&g_console_mutex_initialized, true);

  log_set_lock(console_lock_function, &g_console_mutex);
  log_set_level(LOG_INFO);

  // Verify CPU hardware requirements immediately before starting
  platform_check_cpu_features();

  initialize_app_context(&config, &app);
  reset_shutdown_flag();
  if (!setup_signal_handlers(NULL)) {
    goto cleanup;
  }

  if (!mem_arena_init(&app.process_chain.setup_arena)) {
    goto cleanup;
  }
  arena_initialized = true;

  if (!presets_load_from_file(&config, &app.process_chain.setup_arena)) {
    goto cleanup;
  }

  if (argc <= 1) {
    cli_print_usage(argv[0], &config, &app.process_chain.setup_arena);
    usage_printed = true;
    exit_status = EXIT_SUCCESS;
    goto cleanup;
  }

  if (!cli_parse(argc, argv, &app)) {
    goto cleanup;
  }

  // Apply frequency offset logic before initializing hardware
  if (config.sdr_general.frequency_offset_hz != 0.0 &&
      config.rf_freq_hz > 0.0) {
    double user_target_hz = config.rf_freq_hz;
    config.rf_freq_hz += config.sdr_general.frequency_offset_hz;

    log_info("Applying Frequency Offset: Target %.15g Hz + Offset %+.15g Hz = "
             "Tuning to %.15g Hz",
             user_target_hz, config.sdr_general.frequency_offset_hz,
             config.rf_freq_hz);

    if (config.rf_freq_hz <= 0.0) {
      log_error("Resulting hardware frequency is %.15g Hz, which is not valid. "
                "Aborting.",
                config.rf_freq_hz);
      goto cleanup;
    }
  }

  if (!init_input_module(&config, &app)) {
    atomic_store_explicit(&app.stats.stream_state, STREAM_STATE_ERROR,
                          memory_order_relaxed);
    goto cleanup;
  }
  // Perform pre-stream calibration if needed (requires open input module)
  if (app.module.input_api->pre_stream_iq_correction) {
    ModuleContext context = {.config = &config, .app = &app};
    if (!app.module.input_api->pre_stream_iq_correction(&context)) {
      atomic_store_explicit(&app.stats.stream_state, STREAM_STATE_ERROR,
                            memory_order_relaxed);
      goto cleanup;
    }
  }
  process_chain_context.config = &config;
  process_chain_context.app = &app;
  if (!process_chain_setup_buffers(&process_chain_context)) {
    log_fatal("Failed to setup pipeline buffers.");
    atomic_store_explicit(&app.stats.stream_state, STREAM_STATE_ERROR,
                          memory_order_relaxed);
    goto cleanup;
  }

  if (!process_chain_init_dsp_modules(&process_chain_context)) {
    log_fatal("Failed to initialize DSP processing chain.");
    atomic_store_explicit(&app.stats.stream_state, STREAM_STATE_ERROR,
                          memory_order_relaxed);
    goto cleanup;
  }

  if (!init_output_module(&config, &app)) {
    log_fatal("Failed to initialize output module.");
    atomic_store_explicit(&app.stats.stream_state, STREAM_STATE_ERROR,
                          memory_order_relaxed);
    goto cleanup;
  }
  resources_initialized = true;

  print_configuration_summary(&config, &app);

  if (app.stream_source_type == STREAM_SOURCE_LIVE_STREAM) {
    log_info("Starting %s live input capture...", config.input_module.name);
  } else {
    log_info("Starting %s file processing...", config.input_module.name);
  }

  if (is_shutdown_requested()) {
    atomic_store_explicit(&app.stats.stream_state, STREAM_STATE_STOPPED,
                          memory_order_release);
    exit_status = EXIT_SUCCESS;
    goto cleanup;
  }

  app.stats.progress_callback = application_progress_callback;
  app.stats.progress_callback_udata = &g_console_mutex;
  atomic_store_explicit(&app.stats.stream_state, STREAM_STATE_RUNNING,
                        memory_order_release);
  app.stats.start_time = platform_get_time();

  if (!process_chain_execute(&process_chain_context)) {
    log_fatal("Processing execution failed.");
    atomic_store_explicit(&app.stats.stream_state, STREAM_STATE_ERROR,
                          memory_order_relaxed);
  }

  bool processing_ok =
      (atomic_load_explicit(&app.stats.stream_state, memory_order_relaxed) !=
       STREAM_STATE_ERROR);
  exit_status = processing_ok ? EXIT_SUCCESS : EXIT_FAILURE;

cleanup:
  thread_manager_join_all(&app.thread_manager);
  signal_handler_clear_context();

  if (!resources_initialized && !usage_printed && exit_status == EXIT_SUCCESS) {
    atomic_store_explicit(&app.stats.stream_state, STREAM_STATE_ERROR,
                          memory_order_relaxed);
    exit_status = EXIT_FAILURE;
  }

  bool final_ok =
      (atomic_load_explicit(&app.stats.stream_state, memory_order_relaxed) !=
       STREAM_STATE_ERROR);
  if (!final_ok) {
    exit_status = EXIT_FAILURE;
  }

  if (app.module.output_api) {
    log_info("Closing %s output module...", config.output_module.name);
    close_output_module(&config, &app);
  }

  // Close DSP components and free buffers (Mirror of setup phase)
  process_chain_close_dsp_modules(&process_chain_context);
  process_chain_teardown_buffers(&process_chain_context);

  if (app.module.input_api) {
    if (resources_initialized) {
      if (app.stream_source_type == STREAM_SOURCE_LIVE_STREAM) {
        log_info("Stopping %s live input capture...", config.input_module.name);
      } else {
        log_info("Finished %s file processing.", config.input_module.name);
      }
    }
    log_info("Closing %s input module...", config.input_module.name);
    close_input_module(&config, &app);
  }

  // Print summary AFTER all buffers are flushed and files are closed
  if (resources_initialized) {
    if (atomic_load(&g_console_mutex_initialized)) {
      pthread_mutex_lock(&g_console_mutex);
    }
    print_final_summary(&config, &app, final_ok);
    if (atomic_load(&g_console_mutex_initialized)) {
      pthread_mutex_unlock(&g_console_mutex);
    }
  }

  thread_manager_destroy(&app.thread_manager);
  if (arena_initialized) {
    mem_arena_destroy(&app.process_chain.setup_arena);
  }

  // Join the signal handler thread (POSIX) / unregister Ctrl handler (Win32)
  // BEFORE destroying g_console_mutex to prevent TOCTOU use-after-free.
  signal_handler_teardown();

  atomic_store_explicit(&g_console_mutex_initialized, false,
                        memory_order_release);
  log_set_lock(NULL, NULL);
  pthread_mutex_destroy(&g_console_mutex);

  return exit_status;
}

// --- Input/Output Lifecycle Management ---

static bool init_input_module(AppConfig *config, AppContext *app) {
  app->config = config;
  app->dsp.config = config;
  ModuleContext context = {.config = config, .app = app};

  const Module *selected_input_module =
      module_get(config->input_module.name, MODULE_TYPE_INPUT);
  if (!selected_input_module) {
    log_error("Input type '%s' is not supported or enabled in this build.",
              config->input_module.name);
    return false;
  }
  app->module.input_api = (InputModuleInterface *)selected_input_module->api;
  app->process_chain_mode = selected_input_module->process_chain_mode;

  app->module.input_info.demod_audio_buffer_size =
      selected_input_module->default_demod_audio_buffer_size;

  log_info("Initializing the '%s' input module...", config->input_module.name);

  ThreadManager watchdog_tm;
  thread_manager_init(&watchdog_tm, &app->process_chain.setup_arena);
  SdrInitWatchdogContext watchdog_ctx = {
      .module_name = config->input_module.name,
      .completion_event = NULL,
  };

  if (app->process_chain_mode == PROCESS_CHAIN_MODE_ASYNCHRONOUS_PUSH) {
    watchdog_ctx.completion_event =
        wait_event_create(&app->process_chain.setup_arena);
    if (watchdog_ctx.completion_event) {
      thread_manager_spawn(&watchdog_tm, "watchdog", PRIORITY_NORMAL,
                           sdr_init_watchdog_thread, &watchdog_ctx);
    }
  }

  bool init_ok = app->module.input_api->initialize(&context);

  if (init_ok) {
    app->stream_source_type = (app->module.input_info.frames > 0)
                                  ? STREAM_SOURCE_FILE
                                  : STREAM_SOURCE_LIVE_STREAM;
  }

  if (watchdog_tm.num_threads_started > 0) {
    wait_event_signal(watchdog_ctx.completion_event);
    thread_manager_join_all(&watchdog_tm);
  }
  if (watchdog_ctx.completion_event) {
    wait_event_destroy(watchdog_ctx.completion_event);
  }
  thread_manager_destroy(&watchdog_tm);

  return init_ok;
}

static bool init_output_module(AppConfig *config, AppContext *app) {
  ModuleContext context = {.config = config, .app = app};

  const Module *selected_output_module =
      module_get(config->output_module.name, MODULE_TYPE_OUTPUT);
  if (!selected_output_module) {
    log_fatal("Internal error: Could not retrieve selected output module.");
    return false;
  }
  app->module.output_api = (OutputModuleInterface *)selected_output_module->api;

  log_info("Initializing the '%s' output module...",
           config->output_module.name);
  return app->module.output_api->initialize(&context);
}

static void close_input_module(AppConfig *config, AppContext *app) {
  if (!app || !app->module.input_api)
    return;
  ModuleContext context = {.config = config, .app = app};
  if (app->module.input_api->cleanup) {
    app->module.input_api->cleanup(&context);
  }
}

static void close_output_module(AppConfig *config, AppContext *app) {
  if (!app || !app->module.output_api)
    return;
  ModuleContext context = {.config = config, .app = app};
  if (app->module.output_api->cleanup) {
    app->module.output_api->cleanup(&context);
  }
}

// --- Static Helper Function Definitions ---

static void print_summary_section(const char *header, const SummaryInfo *info,
                                  int w) {
  fprintf(stderr, "--- %s ---\n", header);
  for (int i = 0; i < info->count; i++)
    fprintf(stderr, " %-*s : %s\n", w, info->items[i].label,
            info->items[i].value);
}

static void initialize_app_context(AppConfig *config, AppContext *app) {
  memset(app, 0, sizeof(AppContext));
  app->config = config;
  thread_manager_init(&app->thread_manager, &app->process_chain.setup_arena);

  // Set global DSP defaults
  config->dsp.input_gain = 1.0f;
  config->dsp.output_gain = 1.0f;
  config->dsp.baseband_gain = 1.0f;

  config->dsp.iq_correction.enable = false;
  config->dsp.dc_block.enable = false;
}

static void print_configuration_summary(const AppConfig *config,
                                        const AppContext *app) {
  if (!config || !app || !app->module.input_api)
    return;

  const ModuleContext context = {.config = config, .app = (AppContext *)app};

  // --- Build input section ---
  SummaryInfo input_info = {0};
  app->module.input_api->get_summary_info(&context, &input_info);

  const Module *input_module =
      module_get(config->input_module.name, MODULE_TYPE_INPUT);
  if (input_module &&
      input_module->process_chain_mode == PROCESS_CHAIN_MODE_ASYNCHRONOUS_PUSH &&
      config->rf_freq_hz > 0.0) {
    if (fabs(config->sdr_general.frequency_offset_hz) > 1e-9) {
      double user_hz =
          config->rf_freq_hz - config->sdr_general.frequency_offset_hz;
      utility_add_summary_item(&input_info, "Actual Frequency", "%.15g Hz",
                               user_hz);
      utility_add_summary_item(&input_info, "Frequency Offset", "%+.0f Hz",
                               config->sdr_general.frequency_offset_hz);
      utility_add_summary_item(&input_info, "Tuned Frequency", "%.15g Hz",
                               config->rf_freq_hz);
    } else {
      utility_add_summary_item(&input_info, "RF Frequency", "%.15g Hz",
                               config->rf_freq_hz);
    }
  }
  utility_add_summary_item(&input_info, "I/Q Correction", "%s",
                           config->dsp.iq_correction.enable ? "Enabled"
                                                            : "Disabled");
  utility_add_summary_item(&input_info, "DC Block", "%s",
                           config->dsp.dc_block.enable ? "Enabled"
                                                       : "Disabled");

  // --- Build output section ---
  SummaryInfo output_info = {0};
  if (app->module.output_api && app->module.output_api->get_summary_info)
    app->module.output_api->get_summary_info(&context, &output_info);

  const char *sample_type_str =
      get_format_info_by_enum(app->dsp.process_chain_sample_format)
          ? get_format_info_by_enum(app->dsp.process_chain_sample_format)
                ->description_str
          : "Unknown";
  utility_add_summary_item(&output_info, "Sample Type", "%s", sample_type_str);

  if (config->output_module.payload == PAYLOAD_AUDIO) {
    utility_add_summary_item(&output_info, "Baseband Sample Rate", "%.15g Hz",
                             app->dsp.process_chain_sample_rate_hz);
  } else {
    utility_add_summary_item(&output_info, "Output Sample Rate", "%.15g Hz",
                             app->dsp.process_chain_sample_rate_hz);
  }

  utility_add_summary_item(&output_info, "Input Gain", "%.5f",
                           config->dsp.input_gain);
  if (config->dsp.output_gain != 1.0f)
    utility_add_summary_item(&output_info, "Output Gain", "%.5f",
                             config->dsp.output_gain);

  if (fabs(app->dsp.nco_shift_hz) > 1e-9)
    utility_add_summary_item(
        &output_info, "Frequency Shift", "%+.2f Hz%s", app->dsp.nco_shift_hz,
        config->dsp.shift_after_resample ? " (Post-Resample)" : "");

  process_chain_get_summary_info(app, &output_info);

  const char *agc_label =
      (config->output_module.payload == PAYLOAD_AUDIO) ? "Baseband AGC" : "Output AGC";

  if (app->dsp.process_chain_agc.enable) {
    if (app->dsp.process_chain_agc.target_level > 0.0f) {
      utility_add_summary_item(&output_info, agc_label, "Enabled (Target: %.2f)",
                               app->dsp.process_chain_agc.target_level);
    } else {
      utility_add_summary_item(&output_info, agc_label,
                               "Enabled (Target: -18.0 dBFS)");
    }
  } else {
    utility_add_summary_item(&output_info, agc_label, "Disabled");
  }

  if (config->output_module.payload == PAYLOAD_AUDIO &&
      app->dsp.process_chain_gain != 1.0f) {
    utility_add_summary_item(&output_info, "Baseband Gain", "%.2fx",
                             app->dsp.process_chain_gain);
  }

  if (config->output_module.path_arg != NULL) {
    utility_add_summary_item(&output_info, "Output File", "%s",
                             config->output_module.resolved_path);
  } else if (config->output_module.payload == PAYLOAD_AUDIO) {
    utility_add_summary_item(&output_info, "Output Target", "Audio Device");
  }

  // --- Single unified width pass ---
  int w = 0;
  for (int i = 0; i < input_info.count; i++) {
    int l = (int)strlen(input_info.items[i].label);
    if (l > w)
      w = l;
  }
  for (int i = 0; i < output_info.count; i++) {
    int l = (int)strlen(output_info.items[i].label);
    if (l > w)
      w = l;
  }

  // --- Render ---
  fprintf(stderr, "\n");
  print_summary_section("Input Details", &input_info, w);
  print_summary_section("Output Details", &output_info, w);
  fprintf(stderr, "\n");
}

// Sample values per frame: 2 for complex I/Q formats, 1 for real formats.
static unsigned int samples_per_frame(SampleFormat format) {
  const SampleFormatInfo *info = get_format_info_by_enum(format);
  if (!info || info->bits_per_sample < 8)
    return 2;
  return (unsigned int)(info->bytes_per_iq_sample /
                        ((size_t)info->bits_per_sample / 8U));
}

static void print_final_summary(const AppConfig *config, const AppContext *app,
                                bool success) {
  // If the output target is not a file (e.g., stdout), don't print a summary.
  if (config->output_module.path_arg == NULL) {
    return;
  }

  const int label_width = 32;
  char size_buffer[40];
  char duration_buffer[40];

  utility_format_size(
      (long long)atomic_load_explicit(&app->stats.final_output_size_bytes,
                                      memory_order_relaxed),
      size_buffer, sizeof(size_buffer));
  double duration_secs = platform_get_time() - app->stats.start_time;
  utility_format_duration(duration_secs, duration_buffer,
                          sizeof(duration_buffer));

  unsigned long long total_input_samples =
      (unsigned long long)atomic_load(&app->stats.total_frames_read) *
      samples_per_frame(app->module.input_format);
  unsigned long long total_output_samples =
      (unsigned long long)atomic_load(&app->stats.total_output_frames) *
      samples_per_frame(config->output_sample_format.format);

  double avg_write_speed_mbps = 0.0;
  if (duration_secs > 0.001) {
    avg_write_speed_mbps =
        (double)atomic_load_explicit(&app->stats.final_output_size_bytes,
                                     memory_order_relaxed) /
        (1024.0 * 1024.0) / duration_secs;
  }

  StreamState stream_state = (StreamState)atomic_load_explicit(
      &app->stats.stream_state, memory_order_relaxed);

  fprintf(stderr, "\n--- Final Summary ---\n");
  if (!success || stream_state == STREAM_STATE_ERROR) {
    fprintf(stderr, "%-*s %s\n", label_width,
            "Status:", "Stopped Due to Error");
    if ((unsigned long long)atomic_load(&app->stats.total_frames_read) > 0) {
      log_error("Processing stopped after %llu input frames.",
                (unsigned long long)atomic_load(&app->stats.total_frames_read));
    }
    fprintf(stderr, "%-*s %s (possibly incomplete)\n", label_width,
            "Output File Size:", size_buffer);
  } else if (stream_state == STREAM_STATE_END_OF_STREAM) {
    fprintf(stderr, "%-*s %s\n", label_width,
            "Status:", "Completed Successfully");
    const char *duration_label =
        (app->stream_source_type == STREAM_SOURCE_LIVE_STREAM)
            ? "Capture Duration:"
            : "Processing Duration:";
    fprintf(stderr, "%-*s %s\n", label_width, duration_label, duration_buffer);
    if (app->stream_source_type == STREAM_SOURCE_FILE &&
        app->module.input_info.frames > 0) {
      fprintf(stderr, "%-*s %llu / %lld (100.0%%)\n", label_width,
              "Input Frames Read:",
              (unsigned long long)atomic_load(&app->stats.total_frames_read),
              (long long)app->module.input_info.frames);
    } else {
      fprintf(stderr, "%-*s %llu\n", label_width,
              "Input Frames Read:",
              (unsigned long long)atomic_load(&app->stats.total_frames_read));
    }
    fprintf(stderr, "%-*s %llu\n", label_width,
            "Input Samples Read:", total_input_samples);
    fprintf(stderr, "%-*s %llu\n", label_width, "Output Frames Written:",
            (unsigned long long)atomic_load(&app->stats.total_output_frames));
    fprintf(stderr, "%-*s %llu\n", label_width,
            "Output Samples Written:", total_output_samples);
    fprintf(stderr, "%-*s %s\n", label_width,
            "Final Output Size:", size_buffer);
    fprintf(stderr, "%-*s %.2f MB/s\n", label_width,
            "Average Write Speed:", avg_write_speed_mbps);
  } else if (stream_state == STREAM_STATE_STOPPED || is_shutdown_requested()) {
    if (app->stream_source_type == STREAM_SOURCE_LIVE_STREAM) {
      fprintf(stderr, "%-*s %s\n", label_width,
              "Status:", "Capture Stopped by User");
      fprintf(stderr, "%-*s %s\n", label_width, "Capture Duration:",
              duration_buffer);
      fprintf(stderr, "%-*s %llu\n", label_width, "Input Frames Read:",
              (unsigned long long)atomic_load(&app->stats.total_frames_read));
      fprintf(stderr, "%-*s %llu\n", label_width,
              "Input Samples Read:", total_input_samples);
    } else {
      fprintf(stderr, "%-*s %s\n", label_width,
              "Status:", "Processing Cancelled by User");
      fprintf(stderr, "%-*s %s\n", label_width, "Processing Duration:",
              duration_buffer);
      double percentage = 0.0;
      if (app->module.input_info.frames > 0) {
        percentage = ((double)(unsigned long long)atomic_load(
                          &app->stats.total_frames_read) /
                      (double)app->module.input_info.frames) *
                     100.0;
      }
      fprintf(stderr, "%-*s %llu / %lld (%.1f%%)\n", label_width,
              "Input Frames Read:",
              (unsigned long long)atomic_load(&app->stats.total_frames_read),
              (long long)app->module.input_info.frames, percentage);
      fprintf(stderr, "%-*s %llu\n", label_width,
              "Input Samples Read:", total_input_samples);
    }
    fprintf(stderr, "%-*s %llu\n", label_width, "Output Frames Written:",
            (unsigned long long)atomic_load(&app->stats.total_output_frames));
    fprintf(stderr, "%-*s %llu\n", label_width,
            "Output Samples Written:", total_output_samples);
    fprintf(stderr, "%-*s %s\n", label_width,
            "Final Output Size:", size_buffer);
    fprintf(stderr, "%-*s %.2f MB/s\n", label_width,
            "Average Write Speed:", avg_write_speed_mbps);
  }
}

static void console_lock_function(bool lock, void *udata) {
  if (!atomic_load(&g_console_mutex_initialized)) {
    return;
  }
  pthread_mutex_t *mutex = (pthread_mutex_t *)udata;
  if (lock) {
    pthread_mutex_lock(mutex);
  } else {
    pthread_mutex_unlock(mutex);
  }
}

static void application_progress_callback(
    unsigned long long current_output_frames, long long total_output_frames,
    unsigned long long current_bytes_written, void *udata) {
  (void)udata;

  if (CONSOLE_UPDATE_INTERVAL_SEC == 0) {
    return;
  }

  static double last_progress_log_time = 0.0;
  static unsigned long long last_bytes_written = 0;

  double current_time = platform_get_time();

  if (current_time - last_progress_log_time >= CONSOLE_UPDATE_INTERVAL_SEC) {
    double rate_mb_per_sec = 0.0;
    if (last_progress_log_time > 0.0) {
      unsigned long long bytes_delta =
          (current_bytes_written >= last_bytes_written)
              ? (current_bytes_written - last_bytes_written)
              : 0;
      double time_delta = current_time - last_progress_log_time;
      if (time_delta > 0) {
        rate_mb_per_sec = (double)bytes_delta / (1024.0 * 1024.0) / time_delta;
      }
    }

    bool is_first_update = (last_progress_log_time == 0.0);

    if (total_output_frames > 0) {
      double percentage =
          ((double)current_output_frames / (double)total_output_frames) * 100.0;
      if (percentage > 100.0)
        percentage = 100.0;
      if (is_first_update) {
        log_info("Writing: %llu / ~%lld frames (%.1f%%)", current_output_frames,
                 total_output_frames, percentage);
      } else {
        log_info("Writing: %llu / ~%lld frames (%.1f%%) %.2f MB/s",
                 current_output_frames, total_output_frames, percentage,
                 rate_mb_per_sec);
      }
    } else {
      if (is_first_update) {
        log_info("Written %llu frames", current_output_frames);
      } else {
        log_info("Written %llu frames %.2f MB/s", current_output_frames,
                 rate_mb_per_sec);
      }
    }

    last_progress_log_time = current_time;
    last_bytes_written = current_bytes_written;
  }
}
