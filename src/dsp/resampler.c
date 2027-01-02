/**
 * @file resampler.c
 * @brief Rational sample rate conversion and interpolation/decimation module.
 */

#include "app_context.h"
#include "log.h"
#include "mem_arena.h"
#include "module.h"
#include "module_registry.h"
#include "process_chain_types.h"
#include <liquid.h>
#include <math.h>

// The share of the bandwidth that passes unchanged, the rest is the filter edge
#define RESAMPLER_USABLE_BANDWIDTH 0.8f

// The decimator leaves at least this many times the output rate
#define RESAMPLER_MIN_OVERSAMPLING 3

// More filters mean weaker spurious signals, but a longer start. liquid-dsp
// designs them on the stack, which is only 2 MB on Windows.
#define RESAMPLER_FILTER_BANK_SIZE 256

// liquid-dsp needs a cutoff below half the sample rate
#define RESAMPLER_MAX_CUTOFF 0.499f

// liquid-dsp cannot estimate a filter length much below this
#define RESAMPLER_MIN_ATTENUATION_DB 20.0f

// A decimator does most of the rate reduction, then an arbitrary resampler does
// the rest. msresamp_crcf works in a similar way, but the filter of its last
// stage is too short to keep adjacent channels from aliasing into the output.
typedef struct ResamplerState {
  firdecim_crcf decimator; // NULL if the arbitrary resampler does it alone
  resamp_crcf arbitrary_resampler;
  unsigned int decimation_factor;
  liquid_float_complex *pending_samples; // Input for the next decimated sample
  unsigned int pending_count;
  unsigned int delay_samples; // At the input rate
  unsigned int max_outputs_per_input;
  size_t max_output_samples;
} ResamplerState;

static void dsp_resampler_cleanup(void *state) {
  ResamplerState *resampler = (ResamplerState *)state;
  if (!resampler)
    return;
  if (resampler->decimator) {
    firdecim_crcf_destroy(resampler->decimator);
    resampler->decimator = NULL;
  }
  if (resampler->arbitrary_resampler) {
    resamp_crcf_destroy(resampler->arbitrary_resampler);
    resampler->arbitrary_resampler = NULL;
  }
}

static bool create_decimator(ResamplerState *resampler, MemoryArena *arena,
                             float remaining_ratio, float attenuation_db) {
  unsigned int factor = resampler->decimation_factor;
  float transition_width =
      (1.0f - RESAMPLER_USABLE_BANDWIDTH * remaining_ratio) / (float)factor;
  unsigned int filter_length =
      estimate_req_filter_len(transition_width, attenuation_db);

  float *filter_taps =
      (float *)mem_arena_alloc(arena, filter_length * sizeof(float), false);
  resampler->pending_samples = (liquid_float_complex *)mem_arena_alloc(
      arena, factor * sizeof(liquid_float_complex), false);
  if (!filter_taps || !resampler->pending_samples)
    return false;

  liquid_firdes_kaiser(filter_length, 0.5f / (float)factor, attenuation_db,
                       0.0f, filter_taps);
  resampler->decimator =
      firdecim_crcf_create(factor, filter_taps, filter_length);
  if (!resampler->decimator)
    return false;

  firdecim_crcf_set_scale(resampler->decimator, 1.0f / (float)factor);
  resampler->delay_samples += filter_length / 2;
  return true;
}

static bool create_arbitrary_resampler(ResamplerState *resampler, float ratio,
                                       float attenuation_db) {
  float bandwidth = fminf(ratio, 1.0f);
  float transition_width = (1.0f - RESAMPLER_USABLE_BANDWIDTH) * bandwidth;
  unsigned int filter_length =
      estimate_req_filter_len(transition_width, attenuation_db);
  unsigned int semi_length = filter_length / 2 + 1;

  resampler->arbitrary_resampler = resamp_crcf_create(
      ratio, semi_length, fminf(0.5f * bandwidth, RESAMPLER_MAX_CUTOFF),
      attenuation_db, RESAMPLER_FILTER_BANK_SIZE);
  resampler->delay_samples += semi_length * resampler->decimation_factor;
  resampler->max_outputs_per_input = (unsigned int)ceilf(ratio);
  return resampler->arbitrary_resampler != NULL;
}

// Decimates in place, the output never gets ahead of the input.
static unsigned int decimate(ResamplerState *resampler,
                             liquid_float_complex *samples,
                             unsigned int sample_count) {
  unsigned int decimated_count = 0;
  for (unsigned int i = 0; i < sample_count; i++) {
    resampler->pending_samples[resampler->pending_count++] = samples[i];
    if (resampler->pending_count == resampler->decimation_factor) {
      firdecim_crcf_execute(resampler->decimator, resampler->pending_samples,
                            &samples[decimated_count++]);
      resampler->pending_count = 0;
    }
  }
  return decimated_count;
}

// Overwrites the input if it has to be decimated.
static unsigned int resample(ResamplerState *resampler,
                             liquid_float_complex *input,
                             unsigned int input_count,
                             liquid_float_complex *output) {
  if (resampler->decimator)
    input_count = decimate(resampler, input, input_count);

  unsigned int output_count = 0;
  resamp_crcf_execute_block(resampler->arbitrary_resampler, input, input_count,
                            output, &output_count);
  return output_count;
}

// === DSP Module Interface Implementation ===

static void *dsp_resampler_init(ModuleContext *ctx, double input_rate,
                                double target_output_rate, double *out_rate) {
  double resample_ratio = target_output_rate / input_rate;
  *out_rate = target_output_rate;

  log_info("Resampling: %.15g Hz -> %.15g Hz (Ratio: %.15g)", input_rate,
           target_output_rate, resample_ratio);

  MemoryArena *arena = &ctx->app->process_chain.setup_arena;
  ResamplerState *resampler =
      (ResamplerState *)mem_arena_alloc(arena, sizeof(ResamplerState), true);
  if (!resampler) {
    log_fatal("Failed to allocate Resampler state.");
    return NULL;
  }
  resampler->max_output_samples = ctx->app->process_chain.alloc_size_samples;
  resampler->decimation_factor = (unsigned int)fmax(
      1.0, 1.0 / (RESAMPLER_MIN_OVERSAMPLING * resample_ratio));

  float attenuation_db = fmaxf(ctx->config->dsp.filter.args.attenuation,
                               RESAMPLER_MIN_ATTENUATION_DB);
  float remaining_ratio =
      (float)(resample_ratio * resampler->decimation_factor);
  bool created =
      create_arbitrary_resampler(resampler, remaining_ratio, attenuation_db);
  if (created && resampler->decimation_factor > 1) {
    created =
        create_decimator(resampler, arena, remaining_ratio, attenuation_db);
  }
  if (!created) {
    log_fatal("Failed to create liquid-dsp resampler objects.");
    dsp_resampler_cleanup(resampler);
    return NULL;
  }
  return resampler;
}

static SampleChunk *dsp_resampler_process(void *state, SampleChunk *chunk) {
  ResamplerState *resampler = (ResamplerState *)state;
  if (!resampler)
    return chunk;

  if (chunk->state == CHUNK_STATE_STREAM_RESET) {
    if (resampler->decimator)
      firdecim_crcf_reset(resampler->decimator);
    resamp_crcf_reset(resampler->arbitrary_resampler);
    resampler->pending_count = 0;
  }

  ComplexFloat *out_buffer = (chunk->current_buffer == chunk->ping_buffer)
                                 ? chunk->pong_buffer
                                 : chunk->ping_buffer;
  liquid_float_complex *output = (liquid_float_complex *)out_buffer;
  unsigned int out_frames = 0;
  if (chunk->frames_read > 0) {
    out_frames =
        resample(resampler, (liquid_float_complex *)chunk->current_buffer,
                 (unsigned int)chunk->frames_read, output);
  }

  if (chunk->state == CHUNK_STATE_END_OF_STREAM) {
    // Push the last samples out of the filters, as far as the chunk has room
    for (unsigned int i = 0; i < resampler->delay_samples &&
                             out_frames + resampler->max_outputs_per_input <=
                                 resampler->max_output_samples;
         i++) {
      liquid_float_complex silence = 0;
      out_frames += resample(resampler, &silence, 1, &output[out_frames]);
    }
  }

  chunk->frames_to_write = out_frames;
  chunk->current_buffer = out_buffer;

  return chunk;
}

static bool dsp_resampler_is_active(AppContext *app, const char *stage_tag) {
  (void)stage_tag;
  const AppConfig *config = app->config;
  float resample_ratio = (float)(app->dsp.process_chain_sample_rate_hz /
                                 config->input_sample_rate_hz);
  return !(fabs(resample_ratio - 1.0f) < 1e-6 || config->dsp.raw_passthrough);
}

static size_t dsp_resampler_get_max_output_size(struct AppContext *app,
                                                size_t input_size) {
  float resample_ratio = (float)(app->dsp.process_chain_sample_rate_hz /
                                 app->config->input_sample_rate_hz);
  if (fabs(resample_ratio - 1.0f) < 1e-6) {
    return input_size;
  }
  return (size_t)ceil((double)(input_size + 32) * resample_ratio) + 64;
}

static size_t dsp_resampler_get_ideal_input_size(struct AppContext *app,
                                                 size_t target_output_size) {
  float resample_ratio = (float)(app->dsp.process_chain_sample_rate_hz /
                                 app->config->input_sample_rate_hz);
  if (resample_ratio > 1.0f) {
    return (size_t)(target_output_size / resample_ratio);
  }
  return target_output_size;
}

static const DspModuleInterface dsp_resampler_api = {
    .get_ideal_input_size = dsp_resampler_get_ideal_input_size,
    .name = "resampler",
    .is_active = dsp_resampler_is_active,
    .get_max_output_size = dsp_resampler_get_max_output_size,
    .initialize = dsp_resampler_init,
    .process = dsp_resampler_process,
    .cleanup = dsp_resampler_cleanup,
};

// --- Auto-Registration ---
static void __attribute__((constructor)) register_module(void) {
  Module m = {
      .name = "resampler",
      .type = MODULE_TYPE_DSP,
      .api = (void *)&dsp_resampler_api,
  };
  module_registry_add(&m);
}
