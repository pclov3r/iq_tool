/**
 * @file app_context.h
 * @brief Defines the primary application state, broken down into logical
 * sub-contexts.
 */

#ifndef APP_CONTEXT_H_
#define APP_CONTEXT_H_

#include "common_types.h"
#include "config/constants.h"
#include "mem_arena.h"
#include "module.h"
#include "platform.h"
#include "presets_loader.h"
#include "process_chain_types.h"
#include "thread_manager.h"
#include "wait_event.h"
#include <stdatomic.h>

// --- Forward Declarations ---
struct RingBuffer;
struct AudioOutputContext;

// =========================================================
// == PART 1: CONFIGURATION (Static Settings)
// =========================================================

typedef struct {
  bool enable;
} IqCorrectionConfig;

typedef struct {
  bool enable;
} DcBlockConfig;

typedef struct OutputAgcConfig {
  bool enable;
  float target_level;
} OutputAgcConfig;

typedef struct {
  FilterType type;
  float freq1_hz;
  float freq2_hz;
} FilterRequest;

/**
 * @struct AppConfig
 * @brief Stores all user-defined configuration settings.
 */
typedef struct AppConfig {
  // --- Input Module Configuration ---
  struct {
    char *name;
    char *path_arg;
    char *resolved_path;
  } input_module;

  // --- Output Module Configuration ---
  struct {
    char *name;
    char *path_arg;
    char *resolved_path;
    OutputPayload payload;
  } output_module;

  // --- Output Sample Rate ---
  struct {
    double rate_hz;
    ConfigValueSource source;
  } output_sample_rate;

  // --- Baseband Sample Rate (for Demodulators) ---
  struct {
    double rate_hz;
    ConfigValueSource source;
  } baseband_sample_rate;

  // --- Output Sample Format ---
  struct {
    char *format_str;
    SampleFormat format;
    ConfigValueSource source;
  } output_sample_format;

  // --- Baseband Sample Format (for Demodulators) ---
  struct {
    char *format_str;
    SampleFormat format;
    ConfigValueSource source;
  } baseband_sample_format;

  // --- Audio Configuration ---
  struct {
    char *path_arg; // Raw command line argument
    char *resolved_path;
    bool writer_rf64;
    bool mute;
  } audio;

  // --- DSP Configuration ---
  struct {
    float input_gain;
    float output_gain;
    float baseband_gain;
    double frequency_shift_hz;
    bool shift_after_resample;
    bool raw_passthrough;

    IqCorrectionConfig iq_correction;
    DcBlockConfig dc_block;
    OutputAgcConfig output_agc;
    OutputAgcConfig baseband_agc;

    struct {
      FilterRequest requests[FILTER_MAX_CHAIN];
      int count;
      bool apply_post_resample;
      FilterTypeRequest type_req;
      struct {
        float lowpass[FILTER_MAX_CHAIN];
        float highpass[FILTER_MAX_CHAIN];
        const char *pass_range[FILTER_MAX_CHAIN];
        const char *stopband[FILTER_MAX_CHAIN];
        float transition_width;
        int taps;
        float attenuation;
        const char *type_str;
        int fft_size;
      } args;
    } filter;
  } dsp;

  // --- SDR General ---
  struct {
    double frequency_offset_hz;
    bool bias_t_enable;
  } sdr_general;

  // --- Global / Misc ---
  double rf_freq_hz;
  double input_sample_rate_hz;
  char *preset_name;
  PresetDefinition *presets;
  int num_presets;
} AppConfig;

// =========================================================
// == PART 2: RUNTIME CONTEXTS (Dynamic State)
// =========================================================

// --- 1. Infrastructure Context (The Plumbing) ---
typedef struct ProcessChainInfrastructure {
  MemoryArena setup_arena;
  void *chunk_data_pool;
  struct SampleChunk **sample_chunk_pool;

  size_t alloc_size_samples;
  size_t read_chunk_size;
  size_t num_chunks;

  size_t input_buffer_size;

  Queue *free_sample_chunk_queue;
  Queue *chunker_output_queue;
  Queue **active_queues;
  int num_active_queues;
  Queue *output_queue;

  struct RingBuffer *input_ring_buffer;
  struct RingBuffer *audio_ring_buffer;
  struct AudioOutputContext *audio_output; // NULL if no audio is played

  WaitEvent *shutdown_event;
} ProcessChainInfrastructure;

// --- 2. Module Context (Drivers & IO) ---
typedef struct ModuleState {
  InputModuleInterface *input_api;
  void *input_private_data;
  InputInfo input_info;
  SampleFormat input_format;
  size_t input_bytes_per_iq_sample;
  atomic_int requested_seek_seconds; // Jumps not yet carried out

  OutputModuleInterface *output_api;
  void *output_private_data;
  size_t output_bytes_per_iq_sample;
  QueueSamples queue_samples;
  void *process_chain_context;
} ModuleState;

// --- 3. DSP Context (Math & Signal Processing) ---

struct DspModuleInterface;

// One active stage of the DSP chain. The list is decided once per run by
// process_chain_setup_buffers() so every later step works on the same stages.
typedef struct DspStage {
  const struct DspModuleInterface *module;
  const char *stage_tag;
  void *state; // Set by the module's initialize(); NULL before that
} DspStage;

typedef struct DspContext {
  DspStage stages[DSP_MAX_MODULES]; // Active stages in chain order
  int num_stages;

  double nco_shift_hz;
  double process_chain_sample_rate_hz;
  SampleFormat process_chain_sample_format;
  float process_chain_gain;
  OutputAgcConfig process_chain_agc;
} DspContext;

// --- 4. Runtime Context (Metrics & Telemetry) ---
typedef void (*ProgressUpdateFn)(unsigned long long current_output_frames,
                                 long long total_output_frames,
                                 unsigned long long current_bytes_written,
                                 void *udata);

/**
 * @enum StreamState
 * @brief Represents the lifecycle execution state of the processing stream.
 */
typedef enum StreamState {
  STREAM_STATE_RUNNING = 0,   ///< Stream is active and processing chunks.
  STREAM_STATE_END_OF_STREAM, ///< Input stream completed naturally at EOF.
  STREAM_STATE_STOPPED,       ///< Processing stopped/cancelled by user request.
  STREAM_STATE_ERROR          ///< Processing terminated due to a fatal error.
} StreamState;

typedef struct RuntimeState {
  _Atomic double last_input_heartbeat_time;
  atomic_int stream_state;

  atomic_uint_least64_t total_frames_read;
  atomic_uint_least64_t total_output_frames;
  atomic_int_least64_t final_output_size_bytes;
  atomic_int_least64_t expected_total_output_frames;
  double start_time; // platform_get_time() seconds

  ProgressUpdateFn progress_callback;
  void *progress_callback_udata;
} RuntimeState;

// =========================================================
// == The Main Application State Container
// =========================================================
typedef struct AppContext {
  const struct AppConfig *config;

  ProcessChainInfrastructure process_chain;
  DspContext dsp;
  ModuleState module;
  RuntimeState stats;
  ThreadManager thread_manager;

  ProcessChainMode process_chain_mode;
  StreamSourceType stream_source_type;
} AppContext;

/**
 * @brief Updates the input heartbeat timestamp in a thread-safe manner.
 * @param app A pointer to the application context.
 */
static inline void input_update_heartbeat(AppContext *app) {
  if (app) {
    atomic_store_explicit(&app->stats.last_input_heartbeat_time,
                          platform_get_time(), memory_order_relaxed);
  }
}

/**
 * @brief Checks if a fatal stream error has occurred in a thread-safe manner.
 * @param app A pointer to the application context.
 * @return True if stream_state is STREAM_STATE_ERROR, false otherwise.
 */
static inline bool input_has_error(const AppContext *app) {
  return app &&
         (atomic_load_explicit(&app->stats.stream_state, memory_order_relaxed) ==
          STREAM_STATE_ERROR);
}

#endif // APP_CONTEXT_H_
