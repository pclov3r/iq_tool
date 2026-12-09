/**
 * @file audio_output_functions.c
 * @brief Implements the unified audio output using a lock-free RingBuffer.
 */

#include "audio_output_functions.h"
#include "log.h"
#include "mem_arena.h"
#include "miniaudio.h"
#include "ring_buffer.h"
#include "signal_handler.h"
#include "utilities.h"
#include "sndfile_win32_wrappers.h"
#include <string.h>

#include "platform.h"

struct AudioOutputContext {
  AppContext *app;
  ma_device audio_device;
  RingBuffer *audio_ring_buffer;
  bool audio_device_initialized;
  size_t buffer_size;
  int channels;
  SNDFILE *wav_writer;
};

// --- Miniaudio Callback ---
static void miniaudio_data_callback(ma_device *audio_device, void *output_buffer,
                                    const void *input_buffer,
                                    ma_uint32 frame_count) {
  (void)input_buffer;
  AudioOutputContext *context = (AudioOutputContext *)audio_device->pUserData;
  if (frame_count == 0 || !context || context->channels <= 0)
    return;

  size_t frame_bytes = (size_t)context->channels * sizeof(int16_t);
  size_t bytes_needed = (size_t)frame_count * frame_bytes;

  size_t bytes_read = ring_buffer_try_read(context->audio_ring_buffer,
                                           output_buffer, bytes_needed);
  size_t aligned_read_bytes = (bytes_read / frame_bytes) * frame_bytes;
  if (aligned_read_bytes < bytes_needed) {
    // Underrun or buffer empty: pad the remainder with silence
    memset((uint8_t *)output_buffer + aligned_read_bytes, 0,
           bytes_needed - aligned_read_bytes);
  }
}

// --- Public API ---

AudioOutputContext *audio_output_create(AppContext *app, int sample_rate,
                                        int channels,
                                        size_t buffer_size_bytes) {
  if (!app || !app->config || sample_rate <= 0 || channels <= 0) {
    log_fatal("Invalid audio output parameters (rate=%d, channels=%d).",
              sample_rate, channels);
    return NULL;
  }
  AppConfig *config = (AppConfig *)app->config;
  AudioOutputContext *context = (AudioOutputContext *)mem_arena_alloc(
      &app->process_chain.setup_arena, sizeof(AudioOutputContext), true);
  if (!context)
    return NULL;

  context->app = app;
  context->buffer_size = buffer_size_bytes;
  context->channels = channels;

  context->wav_writer = NULL;
  int format_flag = config->audio.writer_rf64 ? SF_FORMAT_RF64 : SF_FORMAT_WAV;
  SF_INFO sfinfo = {.samplerate = sample_rate,
                    .channels = channels,
                    .format = format_flag | SF_FORMAT_PCM_16};

  if (config->audio.resolved_path && config->audio.resolved_path[0] != '\0') {
    context->wav_writer =
        sf_open(config->audio.resolved_path, SFM_WRITE, &sfinfo);
    if (!context->wav_writer) {
      log_error("Failed to open audio writer file '%s': %s",
                config->audio.resolved_path, sf_strerror(NULL));
      return NULL;
    }
  }

  if (config->audio.mute) {
    log_info("Playback muted. Running at maximum speed.");
    context->audio_device_initialized = false;
    context->audio_ring_buffer = NULL;
    return context;
  }

  if (buffer_size_bytes == 0) {
    log_fatal("Invalid audio ring buffer size (0 bytes).");
    if (context->wav_writer) {
      sf_close(context->wav_writer);
      context->wav_writer = NULL;
    }
    return NULL;
  }

  // 1. Setup Audio Ring Buffer
  context->audio_ring_buffer =
      ring_buffer_create(buffer_size_bytes, &app->process_chain.setup_arena);
  if (!context->audio_ring_buffer) {
    log_fatal("Failed to create ring buffer.");
    if (context->wav_writer) {
      sf_close(context->wav_writer);
      context->wav_writer = NULL;
    }
    return NULL;
  }
  app->process_chain.audio_ring_buffer = context->audio_ring_buffer;

  double bytes_per_sec = (double)sample_rate * channels * sizeof(int16_t);
  double duration = (double)buffer_size_bytes / bytes_per_sec;
  log_info("Ring Buffer created: %zu bytes (%.2f seconds)", buffer_size_bytes,
           duration);

  // 2. Setup Miniaudio
  ma_device_config deviceConfig =
      ma_device_config_init(ma_device_type_playback);
  deviceConfig.playback.format = ma_format_s16; // Mandate 16-bit PCM
  deviceConfig.playback.channels = channels;
  deviceConfig.sampleRate = sample_rate;
  deviceConfig.dataCallback = miniaudio_data_callback;
  deviceConfig.pUserData = context;

  ma_result init_res =
      ma_device_init(NULL, &deviceConfig, &context->audio_device);
  if (init_res != MA_SUCCESS) {
    log_fatal("Failed to initialize audio device: %s",
              ma_result_description(init_res));
    app->process_chain.audio_ring_buffer = NULL;
    ring_buffer_destroy(context->audio_ring_buffer);
    context->audio_ring_buffer = NULL;
    if (context->wav_writer) {
      sf_close(context->wav_writer);
      context->wav_writer = NULL;
    }
    return NULL;
  }
  context->audio_device_initialized = true;

  // 3. Start Audio Hardware
  ma_result start_res = ma_device_start(&context->audio_device);
  if (start_res != MA_SUCCESS) {
    log_fatal("Failed to open audio device: %s",
              ma_result_description(start_res));
    ma_device_uninit(&context->audio_device);
    context->audio_device_initialized = false;
    app->process_chain.audio_ring_buffer = NULL;
    ring_buffer_destroy(context->audio_ring_buffer);
    context->audio_ring_buffer = NULL;
    if (context->wav_writer) {
      sf_close(context->wav_writer);
      context->wav_writer = NULL;
    }
    return NULL;
  }

  return context;
}

size_t audio_output_write(AudioOutputContext *context, const void *pcm_data,
                          size_t bytes, ProcessChainMode mode) {
  if (!context || !pcm_data || bytes == 0)
    return 0;

  if (context->wav_writer) {
    sf_count_t samples_to_write = (sf_count_t)(bytes / sizeof(int16_t));
    sf_count_t written_samples = sf_write_short(
        context->wav_writer, (const short *)pcm_data, samples_to_write);
    if (written_samples < samples_to_write) {
      log_error("Audio WAV writer short write (%lld / %lld samples): %s",
                (long long)written_samples, (long long)samples_to_write,
                sf_strerror(context->wav_writer));
      request_forceful_shutdown(
          "Audio writer failed to write to output WAV file.", context->app);
      return (size_t)(written_samples > 0 ? written_samples : 0) *
             sizeof(int16_t);
    }
  }

  if (!context->audio_device_initialized || !context->audio_ring_buffer) {
    return bytes;
  }

  const uint8_t *source_ptr = (const uint8_t *)pcm_data;
  size_t bytes_left = bytes;
  size_t frame_bytes = (context->channels > 0)
                           ? ((size_t)context->channels * sizeof(int16_t))
                           : sizeof(int16_t);
  size_t safe_capacity =
      (context->buffer_size > 0) ? context->buffer_size - 1 : 0;

  // Cap chunk size to 50% of buffer capacity, rounded down to whole PCM frames
  size_t max_chunk = safe_capacity / 2;
  if (max_chunk >= frame_bytes) {
    max_chunk = (max_chunk / frame_bytes) * frame_bytes;
  } else {
    max_chunk = frame_bytes;
  }

  while (bytes_left > 0) {
    if (is_shutdown_requested())
      break;

    size_t chunk_size = (bytes_left > max_chunk) ? max_chunk : bytes_left;

    // --- CONDITIONAL BACKPRESSURE ---
    if (mode == PROCESS_CHAIN_MODE_SYNCHRONOUS_PULL) {
      size_t target_size =
          (safe_capacity >= chunk_size) ? (safe_capacity - chunk_size) : 0;
      ring_buffer_wait_for_threshold(context->audio_ring_buffer, target_size);
      if (is_shutdown_requested())
        break;
    }

    size_t written =
        ring_buffer_write(context->audio_ring_buffer, source_ptr, chunk_size);
    if (written > 0) {
      source_ptr += written;
      bytes_left -= written;
    } else {
      // Write failed (buffer likely shutting down), break to prevent infinite
      // loop
      break;
    }
  }

  return bytes - bytes_left;
}

void audio_output_drain(AudioOutputContext *context) {
  if (!context || !context->audio_ring_buffer)
    return;

  // --- Audio Drain Parameters ---
  const int poll_interval_ms = 10;
  const int stall_timeout_ms = 200;
  const int hardware_padding_ms = 200;

  size_t last_size = (size_t)-1;
  int stall_count = 0;
  int max_stall_iterations = stall_timeout_ms / poll_interval_ms;
  if (max_stall_iterations < 1)
    max_stall_iterations = 1;

  while (!is_shutdown_requested()) {
    size_t curr_size = ring_buffer_get_size(context->audio_ring_buffer);
    if (curr_size == 0)
      break; // Success

    // Stall Detection
    if (curr_size == last_size) {
      stall_count++;
      if (stall_count > max_stall_iterations)
        break;
    } else {
      stall_count = 0;
      last_size = curr_size;
    }

    platform_sleep(poll_interval_ms);
  }

  if (!is_shutdown_requested()) {
    platform_sleep(hardware_padding_ms);
  }
}

void audio_output_clear(AudioOutputContext *context) {
  if (!context || !context->audio_ring_buffer)
    return;
  ring_buffer_clear(context->audio_ring_buffer);
}

void audio_output_destroy(AudioOutputContext *context) {
  if (!context)
    return;
  if (context->wav_writer) {
    sf_close(context->wav_writer);
    context->wav_writer = NULL;
  }
  if (context->audio_device_initialized) {
    ma_device_uninit(&context->audio_device);
    context->audio_device_initialized = false;
  }
  if (context->audio_ring_buffer) {
    if (context->app &&
        context->app->process_chain.audio_ring_buffer ==
            context->audio_ring_buffer) {
      context->app->process_chain.audio_ring_buffer = NULL;
    }
    ring_buffer_destroy(context->audio_ring_buffer);
    context->audio_ring_buffer = NULL;
  }
}
