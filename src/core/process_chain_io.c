/**
 * @file process_chain_io.c
 * @brief Implements the high-speed data processing stages for the DSP
 * process_chain.
 */

#include "thread_manager.h"

#include "app_context.h"
#include "config/constants.h"
#include "log.h"
#include "mem_arena.h"
#include "module_registry.h"
#include "packet_serializer.h"
#include "platform.h"
#include "process_chain_context.h"
#include "process_chain_io.h"
#include "queue.h"
#include "ring_buffer.h"
#include "sample_conversion_functions.h"
#include "signal_handler.h"
#include <stdatomic.h>
#include <string.h>

// --- ProcessChain Thread Function Implementations (Private to this module) ---
// Universal Ingest Callback
static bool process_chain_queue_samples(void *context, const void *data,
                                        size_t num_samples,
                                        SampleFormat format) {
  AppContext *app = (AppContext *)context;
  input_update_heartbeat(app);
  if (is_shutdown_requested() || input_has_error(app))
    return false;
  if (num_samples == 0)
    return true;
  if (num_samples > UINT32_MAX) {
    request_forceful_shutdown(
        "Input packet sample count exceeds 32-bit serializer limit.", app);
    return false;
  }

  PacketWriteResult write_result = packet_serializer_write_packet(
      app->process_chain.input_ring_buffer, (uint32_t)num_samples, data, format,
      app->config->input_sample_rate_hz);

  if (write_result == PACKET_WRITE_INACTIVE) {
    return false;
  } else if (write_result == PACKET_WRITE_DROPPED) {
    static _Atomic int64_t last_drop_log_ms = 0;
    static _Atomic size_t accumulated_drops = 0;

    atomic_fetch_add_explicit(&accumulated_drops, num_samples,
                              memory_order_relaxed);
    int64_t now_ms = (int64_t)(platform_get_time() * 1000.0);
    int64_t interval_ms = (int64_t)(CONSOLE_UPDATE_INTERVAL_SEC * 1000.0);
    int64_t prev_ms =
        atomic_load_explicit(&last_drop_log_ms, memory_order_relaxed);

    if (now_ms - prev_ms >= interval_ms &&
        atomic_compare_exchange_strong_explicit(
            &last_drop_log_ms, &prev_ms, now_ms, memory_order_acq_rel,
            memory_order_relaxed)) {
      size_t drops = atomic_exchange_explicit(&accumulated_drops, 0,
                                              memory_order_relaxed);
      if (drops > 0) {
        log_warn("Input buffer overrun! Dropped %zu samples.", drops);
      }
    }
    return false;
  }
  return true;
}

void *process_chain_thread_input(void *arg) {
  ProcessChainContext *args = (ProcessChainContext *)arg;
  AppContext *app = args->app;
  ModuleContext context = {.config = args->config, .app = app};

  app->module.input_api->push_samples_to_queue(
      &context, process_chain_queue_samples, app);

  if (app->process_chain.input_ring_buffer) {
    ring_buffer_drain(app->process_chain.input_ring_buffer);
  }

  log_debug("Input capture thread is exiting.");
  return NULL;
}

void *process_chain_thread_chunker(void *arg) {
  ProcessChainContext *args = (ProcessChainContext *)arg;
  AppContext *app = args->app;
  AppConfig *config = args->config;

  switch (app->process_chain_mode) {
  case PROCESS_CHAIN_MODE_ASYNCHRONOUS_PUSH: {
    log_debug("Chunker thread starting.");

    // --- STATEFUL SIPPING LOGIC ---
    // Initialize the serializer state for this thread.
    SerializerState state;
    memset(&state, 0, sizeof(state));

    while (!is_shutdown_requested() && !input_has_error(app)) {
      SampleChunk *item = (SampleChunk *)queue_dequeue(
          app->process_chain.free_sample_chunk_queue);
      if (!item)
        break;

      bool is_reset = false;

      // Call the serializer with the state and the calculated elastic request
      // size
      int64_t frames_read = packet_serializer_read_packet(
          app->process_chain.input_ring_buffer, item, &state, &is_reset,
          app->process_chain.read_chunk_size, config->dsp.raw_passthrough);

      if (frames_read < 0) {
        request_forceful_shutdown(
            "Chunker: Fatal error parsing input buffer stream.", app);
        item->state = CHUNK_STATE_EMPTY;
        queue_enqueue_forced(app->process_chain.free_sample_chunk_queue, item);
        break;
      }

      if (frames_read == 0 && !is_reset) {
        item->state = CHUNK_STATE_END_OF_STREAM;
        item->frames_read = 0;
        item->frames_to_write = 0;
        item->current_buffer = item->ping_buffer;
        if (!is_shutdown_requested()) {
          int expected_running = STREAM_STATE_RUNNING;
          atomic_compare_exchange_strong_explicit(
              &app->stats.stream_state, &expected_running,
              STREAM_STATE_END_OF_STREAM, memory_order_release,
              memory_order_relaxed);
        }
        if (!queue_enqueue(app->process_chain.chunker_output_queue, item)) {
          item->state = CHUNK_STATE_EMPTY;
          queue_enqueue_forced(app->process_chain.free_sample_chunk_queue,
                               item);
        }
        break;
      }

      item->frames_read = frames_read;
      item->frames_to_write = (unsigned int)frames_read;
      item->state = is_reset ? CHUNK_STATE_STREAM_RESET : CHUNK_STATE_DATA;

      item->current_buffer = item->ping_buffer;

      if (!config->dsp.raw_passthrough && item->frames_read > 0) {
        if (!sample_convert_block_to_cf32(
                item->raw_input_data, item->current_buffer,
                (size_t)item->frames_read, item->packet_sample_format,
                config->dsp.input_gain)) {
          request_forceful_shutdown(
              "Chunker: Fatal error converting input sample format.", app);
          item->state = CHUNK_STATE_EMPTY;
          queue_enqueue_forced(app->process_chain.free_sample_chunk_queue,
                               item);
          break;
        }
      }

      if (item->frames_read > 0) {
        atomic_fetch_add_explicit(&app->stats.total_frames_read,
                                  item->frames_read, memory_order_relaxed);
      }

      if (!queue_enqueue(app->process_chain.chunker_output_queue, item)) {
        // The process_chain is shutting down, so we can't send data forward.
        // We drop the data, but we MUST return the memory to the pool.
        // We use forced enqueue to guarantee the pool accepts it.
        item->state = CHUNK_STATE_EMPTY;
        queue_enqueue_forced(app->process_chain.free_sample_chunk_queue, item);
        break;
      }
    }
    break;
  }

  case PROCESS_CHAIN_MODE_SYNCHRONOUS_PULL: {
    ModuleContext context = {.config = config, .app = app};
    InputModuleInterface *in_api = app->module.input_api;

    if (!in_api->read_chunk || app->module.input_bytes_per_iq_sample == 0) {
      request_forceful_shutdown(
          "Chunker: File input module missing read_chunk or invalid sample "
          "size.",
          app);
    } else {
      while (!is_shutdown_requested() && !input_has_error(app)) {
        SampleChunk *item = (SampleChunk *)queue_dequeue(
            app->process_chain.free_sample_chunk_queue);
        if (!item)
          break;

        size_t bytes_requested = app->process_chain.read_chunk_size *
                                 app->module.input_bytes_per_iq_sample;
        size_t capacity_bytes = item->raw_input_capacity_bytes;
        if (bytes_requested > capacity_bytes)
          bytes_requested = capacity_bytes;

        void *target_buffer = config->dsp.raw_passthrough
                                  ? item->final_output_data
                                  : item->raw_input_data;
        size_t bytes_read =
            in_api->read_chunk(&context, target_buffer, bytes_requested);

        item->frames_read = bytes_read / app->module.input_bytes_per_iq_sample;
        item->frames_to_write = (unsigned int)item->frames_read;
        item->packet_sample_format = app->module.input_format;
        item->input_bytes_per_iq_sample = app->module.input_bytes_per_iq_sample;
        item->state = (bytes_read == 0) ? CHUNK_STATE_END_OF_STREAM
                                        : CHUNK_STATE_DATA; // EOF reached

        item->current_buffer = item->ping_buffer;

        if (!config->dsp.raw_passthrough && item->frames_read > 0) {
          if (!sample_convert_block_to_cf32(
                  item->raw_input_data, item->current_buffer,
                  (size_t)item->frames_read, item->packet_sample_format,
                  config->dsp.input_gain)) {
            request_forceful_shutdown(
                "Chunker: Fatal error converting input sample format.", app);
            item->state = CHUNK_STATE_EMPTY;
            queue_enqueue_forced(app->process_chain.free_sample_chunk_queue,
                                 item);
            break;
          }
        }

        if (item->frames_read > 0) {
          atomic_fetch_add_explicit(&app->stats.total_frames_read,
                                    item->frames_read, memory_order_relaxed);
        }

        bool is_end_of_stream = (item->state == CHUNK_STATE_END_OF_STREAM);
        if (is_end_of_stream && !is_shutdown_requested()) {
          int expected_running = STREAM_STATE_RUNNING;
          atomic_compare_exchange_strong_explicit(
              &app->stats.stream_state, &expected_running,
              STREAM_STATE_END_OF_STREAM, memory_order_release,
              memory_order_relaxed);
        }

        if (!queue_enqueue(app->process_chain.chunker_output_queue, item)) {
          item->state = CHUNK_STATE_EMPTY;
          queue_enqueue_forced(app->process_chain.free_sample_chunk_queue,
                               item);
          break;
        }
        if (is_end_of_stream)
          break;
      }
    }
    break;
  }
  }

  if (!is_shutdown_requested() && !input_has_error(app)) {
    log_debug("Chunker thread finished naturally. End of stream reached.");
    int expected_running = STREAM_STATE_RUNNING;
    atomic_compare_exchange_strong_explicit(
        &app->stats.stream_state, &expected_running, STREAM_STATE_END_OF_STREAM,
        memory_order_release, memory_order_relaxed);
  } else {
    SampleChunk *last_item = (SampleChunk *)queue_try_dequeue(
        app->process_chain.free_sample_chunk_queue);
    if (last_item) {
      last_item->state = CHUNK_STATE_END_OF_STREAM;
      last_item->frames_read = 0;
      last_item->frames_to_write = 0;
      last_item->current_buffer = last_item->ping_buffer;
      if (!queue_enqueue(app->process_chain.chunker_output_queue, last_item)) {
        last_item->state = CHUNK_STATE_EMPTY;
        queue_enqueue_forced(app->process_chain.free_sample_chunk_queue,
                             last_item);
      }
    }
  }

  log_debug("Chunker thread is exiting.");
  return NULL;
}

void *process_chain_thread_output(void *arg) {
  ProcessChainContext *args = (ProcessChainContext *)arg;
  AppContext *app = args->app;
  OutputModuleInterface *out_api = app->module.output_api;
  ModuleContext context = {.config = args->config, .app = app};

  if (!out_api || !out_api->write_chunk) {
    request_forceful_shutdown("Output module does not implement write_chunk.",
                              app);
    return NULL;
  }

  while (true) {
    SampleChunk *item =
        (SampleChunk *)queue_dequeue(app->process_chain.output_queue);
    if (!item)
      break; // Shutdown signaled

    // 1. Process payload FIRST if it exists
    // This ensures the partial "tail" of a file is written before we exit.
    if (item->frames_to_write > 0 && item->state != CHUNK_STATE_STREAM_RESET) {
      if (!args->config->dsp.raw_passthrough) {
        if (app->dsp.process_chain_gain != 1.0f) {
          float gain = app->dsp.process_chain_gain;
          for (unsigned int i = 0; i < item->frames_to_write; i++) {
            item->current_buffer[i] *= gain;
          }
        }
        if (!sample_convert_cf32_to_block(
                item->current_buffer, item->final_output_data,
                item->frames_to_write, app->dsp.process_chain_sample_format)) {
          request_forceful_shutdown(
              "Output: Fatal error converting output sample format.", app);
          item->state = CHUNK_STATE_EMPTY;
          queue_enqueue_forced(app->process_chain.free_sample_chunk_queue,
                               item);
          break;
        }
      }
      size_t bytes_to_write =
          item->frames_to_write * app->module.output_bytes_per_iq_sample;
      size_t written = out_api->write_chunk(&context, item->final_output_data,
                                            bytes_to_write);

      // Stats & Progress Reporting (Only for file outputs)
      if (args->config->output_module.path_arg != NULL &&
          app->stats.progress_callback && written > 0) {
        size_t frames_written =
            (app->module.output_bytes_per_iq_sample > 0)
                ? (written / app->module.output_bytes_per_iq_sample)
                : 0;
        if (frames_written > 0) {
          atomic_fetch_add_explicit(&app->stats.total_output_frames,
                                    (int64_t)frames_written,
                                    memory_order_relaxed);
        }
        // Correctly track bytes and signal progress
        int64_t total_bytes =
            atomic_fetch_add_explicit(&app->stats.final_output_size_bytes,
                                      (int64_t)written, memory_order_relaxed) +
            (int64_t)written;

        app->stats.progress_callback(
            atomic_load_explicit(&app->stats.total_output_frames,
                                 memory_order_relaxed),
            atomic_load_explicit(&app->stats.expected_total_output_frames,
                                 memory_order_relaxed),
            total_bytes, app->stats.progress_callback_udata);
      }

      if (written < bytes_to_write) {
        request_forceful_shutdown(
            "Fatal I/O Error: Output module failed to write the complete chunk "
            "(Disk full? Broken Pipe?). Initiating shutdown.",
            app);
        item->state = CHUNK_STATE_EMPTY;
        queue_enqueue_forced(app->process_chain.free_sample_chunk_queue, item);
        break;
      }
    }

    // 2. Handle Reset Event (Input Overrun)
    if (item->state == CHUNK_STATE_STREAM_RESET) {
      if (out_api->reset)
        out_api->reset(&context);
    }

    // 3. Handle End-of-Stream
    if (item->state == CHUNK_STATE_END_OF_STREAM) {
      if (out_api->flush)
        out_api->flush(&context);
      item->state = CHUNK_STATE_EMPTY;
      queue_enqueue_forced(app->process_chain.free_sample_chunk_queue, item);
      break; // Loop exit happens here, AFTER processing data/flush
    }

    // 4. Return regular chunks to the pool
    item->state = CHUNK_STATE_EMPTY;
    if (!queue_enqueue(app->process_chain.free_sample_chunk_queue, item))
      break;
  }

  // 5. Signal auxiliary threads to shutdown on normal exit
  request_shutdown();
  log_debug("Output thread is exiting.");
  return NULL;
}

// --- DSP Stage Thread Function ---

typedef struct {
  const struct DspModuleInterface *module;
  void *state;
  struct Queue *in_q;
  struct Queue *out_q;
  struct Queue *free_chunk_q;
} ProcessChainDspStageContext;

static void *process_chain_thread_dsp(void *arg) {
  ProcessChainDspStageContext *ctx = (ProcessChainDspStageContext *)arg;

  while (1) {
    SampleChunk *chunk = (SampleChunk *)queue_dequeue(ctx->in_q);
    if (!chunk) {
      break; // Input queue signaled shutdown
    }

    bool is_end_of_stream = (chunk->state == CHUNK_STATE_END_OF_STREAM);

    chunk = ctx->module->process(ctx->state, chunk);

    if (chunk) {
      if (!queue_enqueue(ctx->out_q, chunk)) {
        // Enqueue failed because pipeline is shutting down.
        // Return chunk to pool so we don't leak memory during shutdown.
        if (ctx->free_chunk_q) {
          chunk->state = CHUNK_STATE_EMPTY;
          queue_enqueue_forced(ctx->free_chunk_q, chunk);
        }
        break;
      }
    }

    if (is_end_of_stream) {
      break;
    }
  }

  return NULL;
}

bool process_chain_start_dsp_stage(struct ThreadManager *tm,
                                   struct MemoryArena *arena,
                                   const struct DspModuleInterface *module,
                                   void *state, struct Queue *in_q,
                                   struct Queue *out_q,
                                   struct Queue *free_chunk_q) {
  if (!tm || !arena || !module || !in_q || !out_q) {
    log_error("process_chain_start_dsp_stage called with NULL arguments.");
    return false;
  }

  ProcessChainDspStageContext *ctx =
      (ProcessChainDspStageContext *)mem_arena_alloc(
          arena, sizeof(ProcessChainDspStageContext), false);
  if (!ctx) {
    log_fatal("Failed to allocate context for DSP stage '%s'.", module->name);
    return false;
  }

  ctx->module = module;
  ctx->state = state;
  ctx->in_q = in_q;
  ctx->out_q = out_q;
  ctx->free_chunk_q = free_chunk_q;

  if (!thread_manager_spawn(tm, module->name, PRIORITY_HIGH,
                            process_chain_thread_dsp, ctx)) {
    return false;
  }

  return true;
}
