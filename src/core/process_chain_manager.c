/**
 * @file process_chain_manager.c
 * @brief Implements the creation, execution, and destruction of the
 * application's DSP process_chain.
 *
 * This module is the central orchestrator for the application's concurrent
 * processing. It contains the master `process_chain_run` function, as well as
 * the private implementations for all the process_chain's concurrent stages and
 * utility threads.
 */

#include "process_chain_manager.h"
#include "app_context.h"
#include "config/constants.h"
#include "config/process_chain_default.h"
#include "keyboard_handler.h"
#include "log.h"
#include "module_registry.h"
#include "packet_serializer.h"
#include "process_chain_context.h"
#include "process_chain_io.h"
#include "queue.h"
#include "ring_buffer.h"
#include "sample_format_table.h"
#include "signal_handler.h"
#include "thread_manager.h"
#include "utility_threads.h"
#include "wait_event.h"
#include <errno.h>
#include <math.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Helper macro to align a size up to the next power of 2 boundary
#define ALIGN_UP(size, align)                                                  \
  (((size_t)(size) + ((size_t)(align) - 1U)) & ~((size_t)(align) - 1U))

// --- Private Function Prototypes for Setup Helpers ---
static bool _init_queues_and_buffers(AppConfig *config, AppContext *app);
static void _destroy_queues_and_buffers(AppContext *app);

/**
 * @brief Resolves process chain rates, formats, and validates overall rate
 * scalar.
 *
 * @param config Pointer to the application configuration.
 * @param app Pointer to the application context.
 * @return true on success, false if configuration is invalid.
 */
static bool resolve_process_chain_config(AppConfig *config, AppContext *app) {
  if (!config || !app)
    return false;

  // --- Step 1: Determine Target Rate ---
  double target_rate_hz = 0.0;
  SampleFormat target_format = FORMAT_UNKNOWN;
  float target_gain = 0.0f;
  OutputAgcConfig target_agc = {0};

  const Module *out_mod =
      module_get(config->output_module.name, MODULE_TYPE_OUTPUT);
  const struct OutputModuleInterface *out_api =
      out_mod ? (const struct OutputModuleInterface *)out_mod->api : NULL;
  if (out_api && out_api->get_pipeline_requirements) {
    out_api->get_pipeline_requirements(config, &target_rate_hz, &target_format,
                                       &target_gain, &target_agc);
  } else {
    target_rate_hz = config->output_sample_rate.rate_hz;
    target_format = config->output_sample_format.format;
    target_gain = config->dsp.output_gain;
    target_agc = config->dsp.output_agc;
  }

  // --- Step 2: Handle Smart Default (Missing Rate) ---
  // If the user didn't specify a rate (0), use the hardware/file input rate.
  if (target_rate_hz <= 0.0) {
    target_rate_hz = config->input_sample_rate_hz;
    log_info("No explicit output sample rate specified. Defaulting to native "
             "input rate: %.15g Hz",
             target_rate_hz);
  }

  config->output_sample_rate.rate_hz = target_rate_hz;
  config->baseband_sample_rate.rate_hz = target_rate_hz;

  // Set the unified process_chain sample rate, format, gain, and agc
  app->dsp.process_chain_sample_rate_hz = target_rate_hz;

  if (config->dsp.raw_passthrough) {
    if (config->output_sample_format.source >= CONFIG_SOURCE_PRESET &&
        config->output_sample_format.format != app->module.input_format) {
      log_error("Option --raw-passthrough cannot be used with an explicit "
                "--output-sample-format that differs from the input module.");
      return false;
    }
    app->dsp.process_chain_sample_format = app->module.input_format;
    config->output_sample_format.format = app->module.input_format;
  } else {
    app->dsp.process_chain_sample_format = target_format;
  }

  app->dsp.process_chain_gain = target_gain;
  app->dsp.process_chain_agc = target_agc;

  // --- Step 3: Validate Rate Scalar ---
  double input_rate_d = config->input_sample_rate_hz;
  if (!utility_is_finite_f64(input_rate_d) || input_rate_d <= 0.0) {
    log_fatal("Input sample rate is invalid (%.15g Hz).", input_rate_d);
    return false;
  }
  double rate_scalar = app->dsp.process_chain_sample_rate_hz / input_rate_d;

  if (config->dsp.raw_passthrough) {
    log_info("Raw Passthrough mode enabled: Bypassing all DSP blocks.");
    rate_scalar = 1.0;
    app->dsp.process_chain_sample_format = app->module.input_format;
    app->dsp.process_chain_sample_rate_hz = input_rate_d;
  } else if (fabs(rate_scalar - 1.0) < 1e-6) {
    rate_scalar = 1.0;
  }

  if (!utility_is_finite_f64(rate_scalar) ||
      rate_scalar < PROCESS_CHAIN_MIN_RATE_SCALAR ||
      rate_scalar > PROCESS_CHAIN_MAX_RATE_SCALAR) {
    log_error("Calculated rate scalar (%.6f) is invalid or outside "
              "acceptable range.",
              rate_scalar);
    return false;
  }

  if (app->module.input_info.frames > 0) {
    double expected_d =
        round((double)app->module.input_info.frames * rate_scalar);
    int64_t expected_frames =
        (utility_is_finite_f64(expected_d) && expected_d > 0.0 &&
         expected_d < (double)INT64_MAX)
            ? (int64_t)expected_d
            : -1;
    atomic_store_explicit(&app->stats.expected_total_output_frames,
                          expected_frames, memory_order_relaxed);
  } else {
    atomic_store_explicit(&app->stats.expected_total_output_frames, -1,
                          memory_order_relaxed);
  }

  return true;
}

static bool allocate_processing_buffers(AppConfig *config, AppContext *app) {
  if (!config || !app)
    return false;

  // 1. Target block size based on optimal cache size
  size_t target_block_samples =
      PROCESS_CHAIN_TARGET_BLOCK_SAMPLES; // 12,288 samples (~192KB)

  // 2. Adjust target for FFT requirements if necessary by querying DSP modules
  size_t req_block_size = 0;
  if (!config->dsp.raw_passthrough) {
    for (int i = 0; i < DEFAULT_PROCESS_CHAIN_LENGTH; i++) {
      const struct DspModuleInterface *module =
          get_dsp_module(DEFAULT_PROCESS_CHAIN[i].module_name);
      if (module &&
          module->is_active(app, DEFAULT_PROCESS_CHAIN[i].stage_tag) &&
          module->get_required_chunk_size) {
        size_t module_req_size = module->get_required_chunk_size(config);
        if (module_req_size > req_block_size) {
          req_block_size = module_req_size;
        }
      }
    }
  }

  if (req_block_size > target_block_samples) {
    log_info("DSP module required block size (%zu) exceeds optimal "
             "process_chain target (%zu).",
             req_block_size, target_block_samples);
    log_info("Expanding internal chunk size to accommodate DSP requirements "
             "(may reduce CPU cache efficiency).");
    target_block_samples = req_block_size;
  }

  // 3. Ask modules backwards what input size they need to produce the target
  // output size
  size_t calculated_input_samples = target_block_samples;

  if (!config->dsp.raw_passthrough) {
    for (int i = DEFAULT_PROCESS_CHAIN_LENGTH - 1; i >= 0; i--) {
      const struct DspModuleInterface *module =
          get_dsp_module(DEFAULT_PROCESS_CHAIN[i].module_name);
      if (module &&
          module->is_active(app, DEFAULT_PROCESS_CHAIN[i].stage_tag)) {
        if (module->get_ideal_input_size) {
          calculated_input_samples =
              module->get_ideal_input_size(app, calculated_input_samples);
        }
      }
    }
  }

  // Sanity Floor: Prevent tiny read requests that cause excessive locking
  // overhead.
  if (calculated_input_samples < PROCESS_CHAIN_MIN_READ_SAMPLES) {
    calculated_input_samples = PROCESS_CHAIN_MIN_READ_SAMPLES;
  }

  // --- Calculate Elastic Maximum Buffer Size ---
  // We simulate the data flow through the DSP chain to find the maximum
  // possible number of samples at any stage.
  size_t current_max_size = calculated_input_samples;
  size_t absolute_max_size = current_max_size;

  if (!config->dsp.raw_passthrough) {
    for (int i = 0; i < DEFAULT_PROCESS_CHAIN_LENGTH; i++) {
      const struct DspModuleInterface *module =
          get_dsp_module(DEFAULT_PROCESS_CHAIN[i].module_name);
      if (module &&
          module->is_active(app, DEFAULT_PROCESS_CHAIN[i].stage_tag)) {
        if (module->get_max_output_size) {
          current_max_size = module->get_max_output_size(app, current_max_size);
        }
        if (current_max_size > absolute_max_size) {
          absolute_max_size = current_max_size;
        }
      }
    }
  }

  // 3. Absolute Chunk Limit Safety Check (overflow-safe before adding padding)
  if (absolute_max_size >
      (size_t)PROCESS_CHAIN_MAX_CHUNK_SAMPLES -
          (size_t)PROCESS_CHAIN_BUFFER_PADDING_SAMPLES) {
    log_error(
        "Calculated process_chain chunk size (%zu samples) exceeds safety "
        "limit (%d).",
        absolute_max_size, PROCESS_CHAIN_MAX_CHUNK_SAMPLES);
    log_error("Try reducing the output sample rate or manually lowering "
              "--filter-taps.");
    return false;
  }

  size_t sample_allocation_count =
      absolute_max_size + PROCESS_CHAIN_BUFFER_PADDING_SAMPLES;

  // Store the results for runtime usage
  app->process_chain.read_chunk_size = calculated_input_samples;
  app->process_chain.alloc_size_samples = sample_allocation_count;

  // -------------------------------------------------------------------------
  // 4. Calculate Dynamic ProcessChain Depth ("Trays")
  // -------------------------------------------------------------------------
  double input_rate = config->input_sample_rate_hz;

  // FAIL FAST: If the input rate is unknown or invalid, we cannot safely
  // configure the process_chain.
  if (!utility_is_finite_f64(input_rate) || input_rate <= 0.0) {
    log_fatal("Input sample rate is invalid (%.15g Hz). Cannot "
              "calculate buffer depth.",
              input_rate);
    log_error("Please check the input configuration.");
    return false;
  }

  // How much time does one chunk represent?
  double seconds_per_chunk =
      (double)app->process_chain.read_chunk_size / input_rate;

  // Clamp in double BEFORE casting to size_t to avoid float-to-int UB.
  double calculated_chunks_d =
      (double)PROCESS_CHAIN_TARGET_BUFFER_DURATION_SEC / seconds_per_chunk;
  if (!utility_is_finite_f64(calculated_chunks_d) ||
      calculated_chunks_d < (double)PROCESS_CHAIN_MIN_CHUNKS) {
    calculated_chunks_d = (double)PROCESS_CHAIN_MIN_CHUNKS;
  } else if (calculated_chunks_d > (double)PROCESS_CHAIN_MAX_CHUNKS) {
    calculated_chunks_d = (double)PROCESS_CHAIN_MAX_CHUNKS;
  }
  size_t calculated_chunks = (size_t)calculated_chunks_d;

  app->process_chain.num_chunks = calculated_chunks;

  log_info("Buffer sizing: Read=%zu samples, Alloc=%zu samples, Depth=%zu "
           "chunks (%.2f sec buffer at %.15g Hz)",
           app->process_chain.read_chunk_size,
           app->process_chain.alloc_size_samples, app->process_chain.num_chunks,
           app->process_chain.num_chunks * seconds_per_chunk, input_rate);

  // --- Monolithic Tray Allocation (Contiguous Metadata + Data) ---
  size_t raw_stride = ALIGN_UP(app->process_chain.alloc_size_samples *
                                   app->module.input_bytes_per_iq_sample,
                               MEM_ARENA_ALIGNMENT);
  size_t complex_stride =
      ALIGN_UP(app->process_chain.alloc_size_samples * sizeof(ComplexFloat),
               MEM_ARENA_ALIGNMENT);
  app->module.output_bytes_per_iq_sample =
      get_bytes_per_iq_sample(app->dsp.process_chain_sample_format);
  size_t final_stride = ALIGN_UP(app->process_chain.alloc_size_samples *
                                     app->module.output_bytes_per_iq_sample,
                                 MEM_ARENA_ALIGNMENT);

  size_t struct_stride = ALIGN_UP(sizeof(SampleChunk), MEM_ARENA_ALIGNMENT);
  size_t total_tray_size =
      struct_stride + raw_stride + (complex_stride * 2) + final_stride;

  if (total_tray_size == 0 ||
      app->process_chain.num_chunks > SIZE_MAX / total_tray_size) {
    log_fatal("Chunk data pool size overflow (%zu chunks x %zu bytes).",
              app->process_chain.num_chunks, total_tray_size);
    return false;
  }

  // Allocate the big data block from the setup arena
  app->process_chain.chunk_data_pool =
      mem_arena_alloc(&app->process_chain.setup_arena,
                      app->process_chain.num_chunks * total_tray_size, false);
  if (!app->process_chain.chunk_data_pool) {
    log_fatal("Failed to allocate chunk data pool.");
    return false;
  }

  // Allocate the Catalog (The array of pointers)
  app->process_chain.sample_chunk_pool = (SampleChunk **)mem_arena_alloc(
      &app->process_chain.setup_arena,
      app->process_chain.num_chunks * sizeof(SampleChunk *), true);
  if (!app->process_chain.sample_chunk_pool) {
    log_fatal("Failed to allocate sample chunk catalog.");
    return false;
  }

  for (size_t chunk_index = 0; chunk_index < app->process_chain.num_chunks;
       ++chunk_index) {
    // Calculate the base address for this specific tray
    uint8_t *tray_base = (uint8_t *)app->process_chain.chunk_data_pool +
                         (chunk_index * total_tray_size);

    // The Catalog entry points to the struct at the front of the tray
    app->process_chain.sample_chunk_pool[chunk_index] =
        (SampleChunk *)tray_base;
    SampleChunk *item = app->process_chain.sample_chunk_pool[chunk_index];
    memset(item, 0, sizeof(SampleChunk));

    // The buffers follow immediately after the metadata struct
    uint8_t *data_ptr = tray_base + struct_stride;

    item->raw_input_data = data_ptr;
    data_ptr += raw_stride;
    item->ping_buffer = (ComplexFloat *)data_ptr;
    data_ptr += complex_stride;
    item->pong_buffer = (ComplexFloat *)data_ptr;
    data_ptr += complex_stride;
    item->final_output_data = (unsigned char *)data_ptr;

    // Set capacities and metadata
    item->raw_input_capacity_bytes = raw_stride;
    item->complex_buffer_capacity_samples =
        app->process_chain.alloc_size_samples;
    item->final_output_capacity_bytes = final_stride;
    item->input_bytes_per_iq_sample = app->module.input_bytes_per_iq_sample;
    item->frames_read = 0;
    item->frames_to_write = 0;
    item->state = CHUNK_STATE_EMPTY;
  }

  // -------------------------------------------------------------------------
  // 5. Calculate Dynamic Ring Buffer Sizes
  // -------------------------------------------------------------------------

  // Calculate input buffer size (for buffered mode when not pre-allocated by
  // the input module)
  if (app->process_chain_mode != PROCESS_CHAIN_MODE_SYNCHRONOUS_PULL &&
      app->process_chain.input_ring_buffer == NULL) {
    double input_buffer_d = input_rate * (double)INPUT_BUFFER_DURATION_SEC *
                            (double)app->module.input_bytes_per_iq_sample;
    if (!utility_is_finite_f64(input_buffer_d) ||
        input_buffer_d < (double)INPUT_BUFFER_MIN_BYTES) {
      input_buffer_d = (double)INPUT_BUFFER_MIN_BYTES;
    } else if (input_buffer_d > (double)INPUT_BUFFER_MAX_BYTES) {
      input_buffer_d = (double)INPUT_BUFFER_MAX_BYTES;
    }
    size_t input_buffer_bytes = (size_t)input_buffer_d;

    app->process_chain.input_buffer_size = input_buffer_bytes;

    log_info(
        "Input Buffer: Allocating %zu bytes (%.2f sec capacity) at %.15g Hz.",
        input_buffer_bytes, INPUT_BUFFER_DURATION_SEC, input_rate);
  }

  return true;
}

bool process_chain_setup_buffers(ProcessChainContext *context) {
  AppConfig *config = context->config;
  AppContext *app = context->app;

  // --- Step 0: Resolve Config & Allocate Memory Pools ---
  if (!resolve_process_chain_config(config, app))
    return false;
  if (!allocate_processing_buffers(config, app))
    return false;

  return true;
}

bool process_chain_execute(ProcessChainContext *context) {
  AppConfig *config = context->config;
  AppContext *app = context->app;
  bool success = false;

  // --- Step 2: Verify memory pools (Allocated during initialization) ---
  if (!app->process_chain.chunk_data_pool) {
    log_fatal(
        "ProcessChain memory pool not allocated. Initialization order error.");
    process_chain_close_dsp_modules(context);
    return false;
  }

  // --- Step 3: Create and wire all communication channels ---
  if (!_init_queues_and_buffers(config, app)) {
    log_fatal("Failed to initialize process_chain queues and buffers.");
    _destroy_queues_and_buffers(app);
    process_chain_close_dsp_modules(context);
    return false;
  }

  // Publish fully-initialized context to signal handler only once all queues,
  // ring buffers, and events exist (eliminates startup data races).
  signal_handler_set_context(app);

  // Start watchdog and keyboard listener only AFTER shutdown_event exists.
  setup_input_watchdog(app);
  setup_keyboard_handler(app);

  // --- Step 4: Use the application thread manager ---
  ThreadManager *manager = &app->thread_manager;

  // --- Step 5: Spawn threads based on configuration (Direct Command Model) ---
  log_debug("Spawning process_chain threads...");
  bool threads_ok = true;

  // Start module background worker threads (e.g. network reception /
  // pre-buffering)
  ModuleContext mctx = {.config = config, .app = app};
  if (threads_ok && app->module.input_api &&
      app->module.input_api->start_background_threads) {
    if (!app->module.input_api->start_background_threads(&mctx, manager)) {
      threads_ok = false;
    }
  }
  if (threads_ok && app->module.output_api &&
      app->module.output_api->start_background_threads) {
    if (!app->module.output_api->start_background_threads(&mctx, manager)) {
      threads_ok = false;
    }
  }

  if (threads_ok &&
      app->process_chain_mode != PROCESS_CHAIN_MODE_SYNCHRONOUS_PULL) {
    if (!thread_manager_spawn(manager, "input", PRIORITY_REALTIME,
                              process_chain_thread_input, context))
      threads_ok = false;
  }
  if (threads_ok &&
      !thread_manager_spawn(manager, "chunker", PRIORITY_NORMAL,
                            process_chain_thread_chunker, context))
    threads_ok = false;

  // Start DSP chains
  if (threads_ok && !config->dsp.raw_passthrough) {
    const struct DspModuleInterface *dsp_modules[DSP_MAX_MODULES];
    void *dsp_states[DSP_MAX_MODULES];
    int num_dsp_modules = 0;
    for (int i = 0; i < DEFAULT_PROCESS_CHAIN_LENGTH; i++) {
      const struct DspModuleInterface *module =
          get_dsp_module(DEFAULT_PROCESS_CHAIN[i].module_name);
      if (module &&
          module->is_active(app, DEFAULT_PROCESS_CHAIN[i].stage_tag)) {
        dsp_modules[num_dsp_modules] = module;
        dsp_states[num_dsp_modules] = app->dsp.states[i];
        num_dsp_modules++;
      }
    }

    for (int i = 0; i < num_dsp_modules; i++) {
      if (dsp_modules[i]->start_background_threads) {
        if (!dsp_modules[i]->start_background_threads(dsp_states[i], manager)) {
          threads_ok = false;
          break;
        }
      }
    }

    for (int i = 0; i < num_dsp_modules; i++) {
      if (!process_chain_start_dsp_stage(
              manager, &app->process_chain.setup_arena, dsp_modules[i],
              dsp_states[i], app->process_chain.active_queues[i],
              app->process_chain.active_queues[i + 1],
              app->process_chain.free_sample_chunk_queue)) {
        threads_ok = false;
        break;
      }
    }
  }

  if (threads_ok && !thread_manager_spawn(manager, "output", PRIORITY_HIGHEST,
                                          process_chain_thread_output, context))
    threads_ok = false;

  if (!threads_ok) {
    request_forceful_shutdown(
        "Failed to spawn one or more process_chain threads. Initiating shutdown.",
        app);
  }

  // --- Step 6: Wait for all spawned threads to complete ---
  thread_manager_join_all(manager);
  signal_handler_clear_context();
  log_debug("All process_chain threads have completed.");
  success =
      (atomic_load_explicit(&app->stats.stream_state, memory_order_relaxed) !=
       STREAM_STATE_ERROR);

  // --- Step 7: Clean up all process_chain-specific app ---
  return success;
}

void process_chain_teardown_buffers(ProcessChainContext *context) {
  if (!context || !context->app)
    return;
  _destroy_queues_and_buffers(context->app);
}

void process_chain_get_summary_info(const AppContext *app, SummaryInfo *info) {
  for (int i = 0; i < DEFAULT_PROCESS_CHAIN_LENGTH; i++) {
    const struct DspModuleInterface *module =
        get_dsp_module(DEFAULT_PROCESS_CHAIN[i].module_name);
    if (module &&
        module->is_active((AppContext *)app,
                          DEFAULT_PROCESS_CHAIN[i].stage_tag) &&
        module->get_summary_info) {
      module->get_summary_info(app->dsp.states[i], info);
    }
  }
}

// --- Private Helper Function Implementations ---

bool process_chain_init_dsp_modules(ProcessChainContext *context) {
  AppConfig *config = context->config;
  AppContext *app = context->app;
  ModuleContext mctx = {.config = config, .app = app};

  if (config->dsp.raw_passthrough) {
    // In raw passthrough, do not initialize any DSP modules
    app->process_chain.shutdown_event =
        wait_event_create(&app->process_chain.setup_arena);
    return app->process_chain.shutdown_event != NULL;
  }

  double current_stream_rate = config->input_sample_rate_hz;
  for (int stage_index = 0; stage_index < DEFAULT_PROCESS_CHAIN_LENGTH;
       stage_index++) {
    app->dsp.states[stage_index] = NULL;
    const struct DspModuleInterface *module =
        get_dsp_module(DEFAULT_PROCESS_CHAIN[stage_index].module_name);
    if (module &&
        module->is_active(app, DEFAULT_PROCESS_CHAIN[stage_index].stage_tag)) {
      if (module->initialize) {
        app->dsp.states[stage_index] = module->initialize(
            &mctx, current_stream_rate, app->dsp.process_chain_sample_rate_hz,
            &current_stream_rate);
        if (!app->dsp.states[stage_index])
          return false;
      }
    }
  }

  // Initialize the main shutdown event
  app->process_chain.shutdown_event =
      wait_event_create(&app->process_chain.setup_arena);
  if (!app->process_chain.shutdown_event) {
    log_fatal("Failed to create shutdown event.");
    return false;
  }
  return true;
}

void process_chain_close_dsp_modules(ProcessChainContext *context) {
  AppContext *app = context->app;
  if (!app)
    return;
  for (int i = DEFAULT_PROCESS_CHAIN_LENGTH - 1; i >= 0; i--) {
    // Use states[i] != NULL as the canonical check — not is_active(), which
    // may return false after shutdown even if the module was initialized.
    if (!app->dsp.states[i])
      continue;
    const struct DspModuleInterface *module =
        get_dsp_module(DEFAULT_PROCESS_CHAIN[i].module_name);
    if (module && module->cleanup) {
      module->cleanup(app->dsp.states[i]);
      app->dsp.states[i] = NULL;
    }
  }
}

static bool _init_queues_and_buffers(AppConfig *config, AppContext *app) {
  MemoryArena *arena = &app->process_chain.setup_arena;
  size_t queue_capacity = app->process_chain.num_chunks;

  // Collect requested modules
  int num_dsp_modules = 0;

  if (!config->dsp.raw_passthrough) {
    for (int i = 0; i < DEFAULT_PROCESS_CHAIN_LENGTH; i++) {
      const struct DspModuleInterface *module =
          get_dsp_module(DEFAULT_PROCESS_CHAIN[i].module_name);
      if (module &&
          module->is_active(app, DEFAULT_PROCESS_CHAIN[i].stage_tag)) {
        num_dsp_modules++;
      }
    }
  }

  app->process_chain.num_active_queues =
      (num_dsp_modules > 0) ? num_dsp_modules + 1 : 1;
  app->process_chain.active_queues = (Queue **)mem_arena_alloc(
      arena, app->process_chain.num_active_queues * sizeof(Queue *), true);
  if (!app->process_chain.active_queues)
    return false;

  // active_queues[0] is chunker_output (publish pointer ONLY after queue_init)
  Queue *chunker_q = (Queue *)mem_arena_alloc(arena, sizeof(Queue), true);
  if (!chunker_q || !queue_init(chunker_q, queue_capacity, arena))
    return false;
  app->process_chain.chunker_output_queue = chunker_q;
  app->process_chain.active_queues[0] = chunker_q;

  // allocate intermediate queues
  for (int i = 1; i < app->process_chain.num_active_queues - 1; i++) {
    Queue *stage_q = (Queue *)mem_arena_alloc(arena, sizeof(Queue), true);
    if (!stage_q || !queue_init(stage_q, queue_capacity, arena))
      return false;
    app->process_chain.active_queues[i] = stage_q;
  }

  // allocate output queue
  if (app->process_chain.num_active_queues > 1) {
    Queue *out_q = (Queue *)mem_arena_alloc(arena, sizeof(Queue), true);
    if (!out_q || !queue_init(out_q, queue_capacity, arena))
      return false;
    app->process_chain.output_queue = out_q;
    app->process_chain.active_queues[app->process_chain.num_active_queues - 1] =
        out_q;
  } else {
    app->process_chain.output_queue = app->process_chain.chunker_output_queue;
  }

  Queue *free_q = (Queue *)mem_arena_alloc(arena, sizeof(Queue), true);
  if (!free_q || !queue_init(free_q, queue_capacity, arena))
    return false;
  app->process_chain.free_sample_chunk_queue = free_q;

  for (size_t i = 0; i < app->process_chain.num_chunks; ++i) {
    if (!queue_enqueue(app->process_chain.free_sample_chunk_queue,
                       app->process_chain.sample_chunk_pool[i])) {
      log_fatal("Failed to initially populate free item queue.");
      return false;
    }
  }

  if (app->process_chain_mode != PROCESS_CHAIN_MODE_SYNCHRONOUS_PULL) {
    if (app->process_chain.input_ring_buffer == NULL) {
      app->process_chain.input_ring_buffer =
          ring_buffer_create(app->process_chain.input_buffer_size, arena);
      if (!app->process_chain.input_ring_buffer)
        return false;
    }
  }
  return true;
}

static void _destroy_queues_and_buffers(AppContext *app) {
  if (!app)
    return;

  if (app->process_chain.shutdown_event) {
    wait_event_destroy(app->process_chain.shutdown_event);
    app->process_chain.shutdown_event = NULL;
  }

  if (app->process_chain.input_ring_buffer) {
    ring_buffer_destroy(app->process_chain.input_ring_buffer);
    app->process_chain.input_ring_buffer = NULL;
  }

  if (app->process_chain.free_sample_chunk_queue) {
    queue_destroy(app->process_chain.free_sample_chunk_queue);
    app->process_chain.free_sample_chunk_queue = NULL;
  }

  if (app->process_chain.active_queues) {
    for (int i = 0; i < app->process_chain.num_active_queues; i++) {
      if (app->process_chain.active_queues[i]) {
        queue_destroy(app->process_chain.active_queues[i]);
        app->process_chain.active_queues[i] = NULL;
      }
    }
    app->process_chain.active_queues = NULL;
  }

  app->process_chain.output_queue = NULL;
  app->process_chain.chunker_output_queue = NULL;
  app->process_chain.chunk_data_pool = NULL;
  app->process_chain.num_active_queues = 0;
}
