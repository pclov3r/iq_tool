/**
 * @file resampler.c
 * @brief Arbitrary sample rate conversion with a decimator and an interpolator.
 */

#include "app_context.h"
#include "dsp/filter.h"
#include "log.h"
#include "mem_arena.h"
#include "module.h"
#include "module_registry.h"
#include "process_chain_types.h"
#include <liquid.h>
#include <math.h>

// The share of the bandwidth that passes unchanged, the rest is the filter edge
#define RESAMPLER_USABLE_BANDWIDTH 0.8f

// More filters mean weaker spurious signals, if the rates do not fit exactly
#define RESAMPLER_MAX_FILTERS 1024

// How far from a filter an output sample may be to count as an exact fit
#define RESAMPLER_EXACT_FIT 1e-9

// liquid-dsp cannot estimate a filter length much below this
#define RESAMPLER_MIN_ATTENUATION_DB 20.0f

// A decimator does most of the rate reduction, then an interpolator does the
// rest. msresamp_crcf works in a similar way, but the filter of its last stage
// is too short to keep adjacent channels from aliasing into the output.
typedef struct ResamplerState {
  firdecim_crcf decimator; // NULL if the interpolator does it alone
  unsigned int decimation_factor;
  liquid_float_complex *pending_samples; // Input for the next decimated sample
  unsigned int pending_count;
  firpfb_crcf interpolator; // One filter for each position between two samples
  unsigned int filter_count;
  double filters_per_output;  // Steps from one output sample to the next
  double filter_position;     // Where the next output sample falls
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
  if (resampler->interpolator) {
    firpfb_crcf_destroy(resampler->interpolator);
    resampler->interpolator = NULL;
  }
}

// The factor that needs the fewest filter taps in two stages: Lyons,
// "Understanding Digital Signal Processing", Eq. 10-2, rearranged so that it
// cannot divide by zero.
static unsigned int choose_decimation_factor(double resample_ratio) {
  double total_factor = 1.0 / resample_ratio;
  double passband_edge = RESAMPLER_USABLE_BANDWIDTH / 2.0;
  double stopband_edge = 1.0 - passband_edge;
  double relative_transition_width =
      (stopband_edge - passband_edge) / stopband_edge;
  double factor = 2.0 * total_factor /
                  (2.0 - relative_transition_width +
                   sqrt(total_factor * relative_transition_width *
                        (2.0 - relative_transition_width)));
  return (unsigned int)fmax(1.0, round(factor));
}

// Looks for a number of filters with which every output sample falls exactly on
// one of them. Not all pairs of rates have one.
static void choose_filter_count(ResamplerState *resampler,
                                double remaining_ratio) {
  for (unsigned int count = RESAMPLER_MAX_FILTERS;
       count > RESAMPLER_MAX_FILTERS / 2; count--) {
    double filters_per_output = round(count / remaining_ratio);
    if (fabs(count / remaining_ratio - filters_per_output) <
        RESAMPLER_EXACT_FIT) {
      resampler->filter_count = count;
      resampler->filters_per_output = filters_per_output;
      return;
    }
  }
  resampler->filter_count = RESAMPLER_MAX_FILTERS;
  resampler->filters_per_output = RESAMPLER_MAX_FILTERS / remaining_ratio;
}

static bool create_decimator(ResamplerState *resampler, MemoryArena *arena,
                             double remaining_ratio, float attenuation_db) {
  unsigned int factor = resampler->decimation_factor;
  float transition_width =
      (1.0f - RESAMPLER_USABLE_BANDWIDTH * (float)remaining_ratio) /
      (float)factor;
  unsigned int filter_length =
      estimate_req_filter_len(transition_width, attenuation_db);

  float *filter_taps = filter_design_lowpass(
      arena, filter_length, 0.5f / (float)factor, attenuation_db);
  resampler->pending_samples = (liquid_float_complex *)mem_arena_alloc(
      arena, factor * sizeof(liquid_float_complex), false);
  if (!filter_taps || !resampler->pending_samples)
    return false;

  resampler->decimator =
      firdecim_crcf_create(factor, filter_taps, filter_length);
  resampler->delay_samples += filter_length / 2;
  return resampler->decimator != NULL;
}

static bool create_interpolator(ResamplerState *resampler, MemoryArena *arena,
                                double remaining_ratio, float attenuation_db) {
  float bandwidth = fminf((float)remaining_ratio, 1.0f);
  float transition_width = (1.0f - RESAMPLER_USABLE_BANDWIDTH) * bandwidth;
  unsigned int semi_length =
      estimate_req_filter_len(transition_width, attenuation_db) / 2 + 1;
  choose_filter_count(resampler, remaining_ratio);
  unsigned int tap_count = 2 * semi_length * resampler->filter_count;

  // A symmetric filter has one more tap, which the interpolator leaves out
  float *filter_taps = filter_design_lowpass(
      arena, tap_count + 1, 0.5f * bandwidth / (float)resampler->filter_count,
      attenuation_db);
  if (!filter_taps)
    return false;

  resampler->interpolator =
      firpfb_crcf_create(resampler->filter_count, filter_taps, tap_count);
  if (!resampler->interpolator)
    return false;

  // Each filter has only its share of the taps, this makes up for the gain
  firpfb_crcf_set_scale(resampler->interpolator,
                        (float)resampler->filter_count);
  resampler->delay_samples += semi_length * resampler->decimation_factor;
  resampler->max_outputs_per_input = (unsigned int)remaining_ratio + 1;
  return true;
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

// Calculates the output samples at their positions between the input samples.
static unsigned int interpolate(ResamplerState *resampler,
                                const liquid_float_complex *input,
                                unsigned int input_count,
                                liquid_float_complex *output) {
  unsigned int output_count = 0;
  for (unsigned int i = 0; i < input_count; i++) {
    firpfb_crcf_push(resampler->interpolator, input[i]);
    while (resampler->filter_position < resampler->filter_count - 0.5) {
      unsigned int nearest_filter =
          (unsigned int)(resampler->filter_position + 0.5);
      firpfb_crcf_execute(resampler->interpolator, nearest_filter,
                          &output[output_count++]);
      resampler->filter_position += resampler->filters_per_output;
    }
    resampler->filter_position -= resampler->filter_count;
  }
  return output_count;
}

// Overwrites the input if it has to be decimated.
static unsigned int resample(ResamplerState *resampler,
                             liquid_float_complex *input,
                             unsigned int input_count,
                             liquid_float_complex *output) {
  if (resampler->decimator)
    input_count = decimate(resampler, input, input_count);
  return interpolate(resampler, input, input_count, output);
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
  resampler->decimation_factor = choose_decimation_factor(resample_ratio);

  float attenuation_db = fmaxf(ctx->config->dsp.filter.args.attenuation,
                               RESAMPLER_MIN_ATTENUATION_DB);
  double remaining_ratio = resample_ratio * resampler->decimation_factor;
  bool created =
      create_interpolator(resampler, arena, remaining_ratio, attenuation_db);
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
    firpfb_crcf_reset(resampler->interpolator);
    resampler->filter_position = 0.0;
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
