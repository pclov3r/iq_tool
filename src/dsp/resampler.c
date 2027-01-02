/**
 * @file resampler.c
 * @brief Arbitrary sample rate conversion with half-band filters and an
 * interpolator.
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
#include <string.h>

// The share of the bandwidth that passes unchanged, the rest is the filter edge
#define RESAMPLER_USABLE_BANDWIDTH 0.8f

// Enough for an exact fit at all common SDR rates, of which HD Radio needs the
// most, 11907. Without an exact fit, more filters mean weaker spurious signals.
#define RESAMPLER_MAX_FILTERS 16384

// How far from a filter an output sample may be to count as an exact fit
#define RESAMPLER_EXACT_FIT 1e-9

// liquid-dsp cannot estimate a filter length much below this
#define RESAMPLER_MIN_ATTENUATION_DB 20.0f

// Extra attenuation the half-band filters are designed for, as in
// msresamp2_crcf
#define RESAMPLER_HALFBAND_MARGIN_DB 5.0f

// The same for the interpolator. Halving the rate puts unwanted copies of the
// signal close to the edge of its filter, where that is at its weakest.
#define RESAMPLER_INTERPOLATOR_MARGIN_DB 10.0f

// How much longer than estimated a half-band filter may get. Above 150 dB, the
// precision of the taps is the limit, so more of them would not help.
#define RESAMPLER_MAX_LENGTH_FACTOR 2

// Points at which the response of a half-band filter is measured, enough for
// several on each of its ripples
#define RESAMPLER_RESPONSE_POINTS_PER_SEMI_LENGTH 8

// Samples that pass through all stages together, few enough for the CPU cache
#define RESAMPLER_BLOCK_SAMPLES 2048

// Halves the sample rate like resamp2_crcf, but for many samples at once, which
// the compiler can vectorize. In a half-band filter, every other tap is zero
// except for the one in the center: Lyons, "Understanding Digital Signal
// Processing", Sections 5.7 and 10.12.
typedef struct HalfbandStage {
  unsigned int semi_length;
  float *filter_taps; // 4 * semi_length - 1
  const float *center_tap;
  liquid_float_complex *filter_branch; // The first sample of each pair
  liquid_float_complex *delay_branch;  // The second one, for the center tap
  unsigned int filter_history; // Earlier samples at the start of the branch
  unsigned int delay_history;
  bool has_unpaired_sample; // The last one in the filter branch
} HalfbandStage;

// Half-band stages do most of the rate reduction, then an interpolator does the
// rest. msresamp_crcf works in the same way, but the filter of its last stage
// is too short to keep adjacent channels from aliasing into the output.
typedef struct ResamplerState {
  HalfbandStage *halfband_stages;
  unsigned int halfband_stage_count; // 0 if the interpolator does it alone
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
  if (resampler->interpolator) {
    firpfb_crcf_destroy(resampler->interpolator);
    resampler->interpolator = NULL;
  }
}

// Looks for the smallest number of filters with which every output sample falls
// exactly on one of them: Lyons, Section 10.11. Some pairs of rates have none.
static void choose_filter_count(ResamplerState *resampler,
                                double remaining_ratio) {
  for (unsigned int count = 1; count <= RESAMPLER_MAX_FILTERS; count++) {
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

// Halving the rate folds the upper half of the band onto the lower one. This
// measures what would land in the passband, as the length estimate can be far
// off for short filters. The response of a symmetric filter is a sum of
// cosines.
static bool halfband_filter_is_sufficient(const HalfbandStage *stage,
                                          double passband_edge,
                                          double attenuation_db) {
  double max_gain = pow(10.0, -attenuation_db / 20.0);
  unsigned int point_count =
      RESAMPLER_RESPONSE_POINTS_PER_SEMI_LENGTH * stage->semi_length;
  for (unsigned int point = 0; point <= point_count; point++) {
    double frequency = 0.5 - passband_edge * point / point_count;
    double gain = stage->center_tap[0];
    for (unsigned int i = 1; i < 2 * stage->semi_length; i += 2)
      gain += 2.0 * stage->center_tap[i] * cos(2.0 * M_PI * frequency * i);
    if (fabs(gain) > max_gain)
      return false;
  }
  return true;
}

static bool create_halfband_stage(HalfbandStage *stage, MemoryArena *arena,
                                  double passband_edge, float attenuation_db) {
  float transition_width = (float)(0.5 - 2.0 * passband_edge);
  float design_attenuation_db = attenuation_db + RESAMPLER_HALFBAND_MARGIN_DB;

  // The length plus one has to be a multiple of four: Lyons, Section 5.7
  unsigned int estimated_semi_length =
      estimate_req_filter_len(transition_width, design_attenuation_db) / 4 + 1;
  unsigned int max_semi_length =
      RESAMPLER_MAX_LENGTH_FACTOR * estimated_semi_length;
  for (unsigned int semi_length = estimated_semi_length;
       semi_length <= max_semi_length; semi_length++) {
    stage->semi_length = semi_length;
    stage->filter_taps = filter_design_lowpass(arena, 4 * semi_length - 1,
                                               0.25f, design_attenuation_db);
    if (!stage->filter_taps)
      return false;
    stage->center_tap = &stage->filter_taps[2 * semi_length - 1];
    if (halfband_filter_is_sufficient(stage, passband_edge, attenuation_db))
      break;
  }

  size_t max_pair_count = RESAMPLER_BLOCK_SAMPLES / 2 + 1;
  stage->filter_history = 2 * stage->semi_length - 1;
  stage->delay_history = stage->semi_length;
  stage->filter_branch = (liquid_float_complex *)mem_arena_alloc(
      arena,
      (stage->filter_history + max_pair_count) * sizeof(liquid_float_complex),
      true);
  stage->delay_branch = (liquid_float_complex *)mem_arena_alloc(
      arena,
      (stage->delay_history + max_pair_count) * sizeof(liquid_float_complex),
      true);
  return stage->filter_branch && stage->delay_branch;
}

static bool create_halfband_stages(ResamplerState *resampler,
                                   MemoryArena *arena, double resample_ratio,
                                   float attenuation_db) {
  if (resampler->halfband_stage_count == 0)
    return true;
  resampler->halfband_stages = (HalfbandStage *)mem_arena_alloc(
      arena, resampler->halfband_stage_count * sizeof(HalfbandStage), true);
  if (!resampler->halfband_stages)
    return false;

  // Only the usable bandwidth has to stay clean, so the first stages, where
  // that is a small part of the band, get by with short filters
  double passband_edge = 0.5 * RESAMPLER_USABLE_BANDWIDTH * resample_ratio;
  for (unsigned int i = 0; i < resampler->halfband_stage_count; i++) {
    HalfbandStage *stage = &resampler->halfband_stages[i];
    if (!create_halfband_stage(stage, arena, passband_edge, attenuation_db))
      return false;
    resampler->delay_samples += (2 * stage->semi_length) << i;
    passband_edge *= 2.0;
  }
  return true;
}

static bool create_interpolator(ResamplerState *resampler, MemoryArena *arena,
                                double remaining_ratio, float attenuation_db) {
  float bandwidth = fminf((float)remaining_ratio, 1.0f);
  float transition_width = (1.0f - RESAMPLER_USABLE_BANDWIDTH) * bandwidth;
  float design_attenuation_db =
      attenuation_db + RESAMPLER_INTERPOLATOR_MARGIN_DB;
  unsigned int semi_length =
      estimate_req_filter_len(transition_width, design_attenuation_db) / 2 + 1;
  choose_filter_count(resampler, remaining_ratio);
  unsigned int tap_count = 2 * semi_length * resampler->filter_count;

  // A symmetric filter has one more tap, which the interpolator leaves out
  float *filter_taps = filter_design_lowpass(
      arena, tap_count + 1, 0.5f * bandwidth / (float)resampler->filter_count,
      design_attenuation_db);
  if (!filter_taps)
    return false;

  resampler->interpolator =
      firpfb_crcf_create(resampler->filter_count, filter_taps, tap_count);
  if (!resampler->interpolator)
    return false;

  // Each filter has only its share of the taps, this makes up for the gain
  firpfb_crcf_set_scale(resampler->interpolator,
                        (float)resampler->filter_count);
  resampler->delay_samples += semi_length << resampler->halfband_stage_count;
  resampler->max_outputs_per_input = (unsigned int)remaining_ratio + 1;
  return true;
}

// Puts the first sample of each pair into the filter branch and the second one
// into the delay branch. The compiler can vectorize this, as there is a single
// counter and the buffers do not overlap.
static void split_into_branches(const liquid_float_complex *restrict input,
                                liquid_float_complex *restrict filter_input,
                                liquid_float_complex *restrict delay_input,
                                size_t pair_count) {
  for (size_t i = 0; i < pair_count; i++) {
    filter_input[i] = input[2 * i];
    delay_input[i] = input[2 * i + 1];
  }
}

// Calculates an output sample from each pair. Two samples share each tap, as
// the filter is symmetric: Lyons, Section 13.7. I and Q are filtered alike, so
// they can be treated as twice as many floats.
static void filter_branches(const HalfbandStage *stage, float *restrict output,
                            size_t pair_count) {
  const float *delayed = (const float *)stage->delay_branch;
  for (size_t i = 0; i < 2 * pair_count; i++)
    output[i] = stage->center_tap[0] * delayed[i];
  for (unsigned int tap = 0; tap < stage->semi_length; tap++) {
    const float *older = (const float *)&stage->filter_branch[tap];
    const float *newer =
        (const float *)&stage->filter_branch[stage->filter_history - tap];
    float filter_tap = stage->filter_taps[2 * tap];
    for (size_t i = 0; i < 2 * pair_count; i++)
      output[i] += filter_tap * (older[i] + newer[i]);
  }
}

// Halves the sample rate in place.
static unsigned int halve_sample_rate(HalfbandStage *stage,
                                      liquid_float_complex *samples,
                                      unsigned int sample_count) {
  if (sample_count == 0)
    return 0;

  liquid_float_complex *filter_input =
      &stage->filter_branch[stage->filter_history];
  liquid_float_complex *delay_input =
      &stage->delay_branch[stage->delay_history];

  // The first sample completes the pair that the last block has left open
  const liquid_float_complex *input = samples;
  unsigned int pair_count = 0;
  if (stage->has_unpaired_sample) {
    delay_input[pair_count++] = *input++;
    sample_count--;
  }
  unsigned int new_pair_count = sample_count / 2;
  split_into_branches(input, &filter_input[pair_count],
                      &delay_input[pair_count], new_pair_count);
  pair_count += new_pair_count;
  stage->has_unpaired_sample = sample_count % 2 != 0;
  if (stage->has_unpaired_sample)
    filter_input[pair_count] = input[sample_count - 1];

  filter_branches(stage, (float *)samples, pair_count);

  // Keep the samples that the next block still needs
  memmove(stage->filter_branch, &stage->filter_branch[pair_count],
          (stage->filter_history + stage->has_unpaired_sample) *
              sizeof(liquid_float_complex));
  memmove(stage->delay_branch, &stage->delay_branch[pair_count],
          stage->delay_history * sizeof(liquid_float_complex));
  return pair_count;
}

static void reset_halfband_stage(HalfbandStage *stage) {
  memset(stage->filter_branch, 0,
         stage->filter_history * sizeof(liquid_float_complex));
  memset(stage->delay_branch, 0,
         stage->delay_history * sizeof(liquid_float_complex));
  stage->has_unpaired_sample = false;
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

// Overwrites the input if its rate has to be halved.
static unsigned int resample(ResamplerState *resampler,
                             liquid_float_complex *input,
                             unsigned int input_count,
                             liquid_float_complex *output) {
  unsigned int output_count = 0;
  while (input_count > 0) {
    unsigned int block_count = input_count < RESAMPLER_BLOCK_SAMPLES
                                   ? input_count
                                   : RESAMPLER_BLOCK_SAMPLES;
    unsigned int sample_count = block_count;
    for (unsigned int i = 0; i < resampler->halfband_stage_count; i++)
      sample_count = halve_sample_rate(&resampler->halfband_stages[i], input,
                                       sample_count);
    output_count +=
        interpolate(resampler, input, sample_count, &output[output_count]);
    input += block_count;
    input_count -= block_count;
  }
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

  // Halve the rate until it is at most twice the output rate, as msresamp_crcf
  double remaining_ratio = resample_ratio;
  while (remaining_ratio < 0.5) {
    remaining_ratio *= 2.0;
    resampler->halfband_stage_count++;
  }

  float attenuation_db = fmaxf(ctx->config->dsp.filter.args.attenuation,
                               RESAMPLER_MIN_ATTENUATION_DB);
  if (!create_halfband_stages(resampler, arena, resample_ratio,
                              attenuation_db) ||
      !create_interpolator(resampler, arena, remaining_ratio, attenuation_db)) {
    log_fatal("Failed to create the filters of the resampler.");
    dsp_resampler_cleanup(resampler);
    return NULL;
  }
  log_info("Half-band stages: %u, interpolator filters: %u",
           resampler->halfband_stage_count, resampler->filter_count);
  return resampler;
}

static SampleChunk *dsp_resampler_process(void *state, SampleChunk *chunk) {
  ResamplerState *resampler = (ResamplerState *)state;
  if (!resampler)
    return chunk;

  if (chunk->state == CHUNK_STATE_STREAM_RESET) {
    for (unsigned int i = 0; i < resampler->halfband_stage_count; i++)
      reset_halfband_stage(&resampler->halfband_stages[i]);
    firpfb_crcf_reset(resampler->interpolator);
    resampler->filter_position = 0.0;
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
