/**
 * @file agc.c
 * @brief Implements the baseband/output Automatic Gain Control module.
 *
 * Implements a logarithmic AGC directly following:
 *
 *   Richard G. Lyons, "Understanding Digital Signal Processing", 3rd ed.,
 *   Section 13.30, Figure 13-77(a) (Logarithmic AGC circuit).
 *
 * Based on the foundational work of:
 *   Fred Harris & Gregory Smith, "On the Design, Implementation, and
 *   Performance of a Microprocessor-Controlled AGC System for a Digital
 *   Receiver", IEEE MILCOM, 1988.
 *
 * Deadband and block-level adaptation informed by Chris Gianakopoulos:
 *   https://github.com/wizardyesterday/AutomaticGainControl
 *
 * Lyons Fig. 13-77(a) Logarithmic AGC Block Diagram:
 *
 *   x(n) ───────>[ x ]──────────────────────────────────────┬────────> y(n)
 *                 ▲                                         │
 *          Gain   │                                         ▼
 *             ┌───────┐                                 ┌───────┐
 *             │Antilog│                                 │   x   │ (|y(n)|²)
 *             └───────┘                                 └───────┘
 *                 ▲                                         │
 *                 │                                         ▼
 *               ┌───┐                                   ┌───────┐
 *          ┌───>│z⁻¹├───┐                               │  LPF  │ (mean power)
 *          │    └───┘   │                               └───────┘
 *          │            │                                   │
 *          │            ▼                                   ▼
 *          │          ┌───┐        ┌───┐        ┌───┐   ┌───────┐
 *          └──────────┤ + │<───────┤ x │<───────┤ + │<──┤  Log  │
 *                     └───┘        └───┘        └───┘(-)└───────┘
 *                                    ▲            ▲ (+)
 *                                    │ α          │ 2 log(R)
 *
 * Per sub-block of N samples (duration dt = N / fs, capped at <= 50 ms):
 *   1. Mean power LPF:  mean_square = (1/N) * sum(|x[i]|²)
 *      Non-finite blocks or digital silence (< -100 dBFS) hold current gain.
 *   2. Log error & deadband:
 *      error = target_db - (10*log10(mean_square) + gain_db)
 *      If |error| <= deadband_db, gain is held constant.
 *   3. Time-invariant symmetric integrator & rails:
 *      alpha = 1 - exp(-dt / tau)
 *      gain_db = clamp(gain_db + alpha * error, gain_min_db, gain_max_db)
 *   4. Continuous exponential (linear-in-dB) slew ramp across the sub-block:
 *      Ramps gain_linear_previous -> 10^(gain_db / 20) sample-by-sample,
 *      skipping the multiply loop completely at steady unity gain (0 dB).
 */

#include "app_context.h"
#include "log.h"
#include "mem_arena.h"
#include "module.h"
#include "module_registry.h"
#include "process_chain_types.h"
#include "utilities.h"
#include <math.h>

// --- Default Configuration ---

// -18 dBFS leaves 18 dB linear headroom for high-PAPR signals (OFDM / HD Radio).
#define AGC_TARGET_DBFS          -18.0f
#define AGC_DEADBAND_DB           1.0f
// Symmetric 200 ms time constant (~0.8 Hz corner, safe for OFDM symbols & AM).
#define AGC_TIME_CONSTANT_SEC     0.200
#define AGC_MAX_SUBBLOCK_SEC      0.050
#define AGC_MIN_SUBBLOCK_SAMPLES  64U
// -100 dBFS (below 16-bit noise floor): hold gain during digital silence.
#define AGC_SILENCE_FLOOR_PWR     1e-10
#define AGC_GAIN_MIN_DB          -20.0f
#define AGC_GAIN_MAX_DB           40.0f
#define AGC_LOG_INTERVAL_SEC      5.0

typedef struct {
  float gain_db;
  float gain_linear;
  float gain_linear_previous;
  float target_db;
  float deadband_db;
  float gain_min_db;
  float gain_max_db;
  double time_constant_sec;
  double sample_rate_hz;
  unsigned int max_subblock_samples;
  uint64_t samples_seen;
} AgcState;

static void agc_process_subblock(AgcState *agc, ComplexFloat *samples,
                                 unsigned int num_samples) {
  // 8-lane accumulator breaks the IEEE-754 serial FP reduction chain so -O3
  // auto-vectorizes across SIMD pipes while preserving strict NaN/Inf checks.
  double acc[8] = {0};
  unsigned int i = 0;
  for (; i + 3U < num_samples; i += 4U) {
    for (unsigned int k = 0; k < 4U; k++) {
      double re = (double)crealf(samples[i + k]);
      double im = (double)cimagf(samples[i + k]);
      acc[k * 2U] += re * re;
      acc[k * 2U + 1U] += im * im;
    }
  }
  double sum_squared = ((acc[0] + acc[1]) + (acc[2] + acc[3])) +
                       ((acc[4] + acc[5]) + (acc[6] + acc[7]));
  for (; i < num_samples; i++) {
    double re = (double)crealf(samples[i]);
    double im = (double)cimagf(samples[i]);
    sum_squared += re * re + im * im;
  }

  double mean_square = sum_squared / (double)num_samples;

  // Guard against NaN/Inf poisoning and prevent digital silence from pumping
  // gain to the +40 dB rail.
  if (isfinite(mean_square) && mean_square >= AGC_SILENCE_FLOOR_PWR) {
    float rms_db = (float)(10.0 * log10(mean_square));
    float error = agc->target_db - (rms_db + agc->gain_db);

    if (fabsf(error) > agc->deadband_db) {
      double dt_sec = (double)num_samples / agc->sample_rate_hz;
      float alpha = (float)(-expm1(-dt_sec / agc->time_constant_sec));
      float next_gain_db = agc->gain_db + alpha * error;

      if (next_gain_db > agc->gain_max_db) {
        next_gain_db = agc->gain_max_db;
      } else if (next_gain_db < agc->gain_min_db) {
        next_gain_db = agc->gain_min_db;
      }

      if (next_gain_db != agc->gain_db) {
        agc->gain_db = next_gain_db;
        agc->gain_linear = powf(10.0f, agc->gain_db / 20.0f);
      }
    }
  }

  float gain_start = agc->gain_linear_previous;
  float gain_end = agc->gain_linear;

  if (gain_start == gain_end) {
    if (gain_end != 1.0f) {
      for (unsigned int j = 0; j < num_samples; j++) {
        samples[j] *= gain_end;
      }
    }
  } else {
    // Exponential (linear-in-dB) slew ramp in double precision to avoid drift.
    double current_gain = (double)gain_start;
    double gain_mult =
        pow((double)gain_end / (double)gain_start, 1.0 / (double)num_samples);
    for (unsigned int j = 0; j < num_samples; j++) {
      current_gain *= gain_mult;
      samples[j] *= (float)current_gain;
    }
  }

  agc->gain_linear_previous = gain_end;
}

// === DSP Module Interface Implementation ===

static void dsp_agc_reset(void *state) {
  AgcState *agc = (AgcState *)state;
  if (agc) {
    agc->gain_db = 0.0f;
    agc->gain_linear = 1.0f;
    agc->gain_linear_previous = 1.0f;
    agc->samples_seen = 0;
  }
}

static void *dsp_agc_init(ModuleContext *context, double input_rate,
                          double target_output_rate, double *out_rate) {
  (void)target_output_rate;
  *out_rate = input_rate;

  AppContext *app = context->app;
  if (!app->dsp.process_chain_agc.enable) {
    return NULL;
  }

  double sample_rate_hz = app->dsp.process_chain_sample_rate_hz;
  if (!isfinite(sample_rate_hz) || sample_rate_hz <= 0.0) {
    log_error("AGC: Invalid sample rate (%.15g Hz).", sample_rate_hz);
    return NULL;
  }

  AgcState *agc = (AgcState *)mem_arena_alloc(&app->process_chain.setup_arena,
                                              sizeof(AgcState), true);
  if (!agc) {
    log_fatal("AGC: Failed to allocate state.");
    return NULL;
  }

  agc->gain_db = 0.0f;
  agc->gain_linear = 1.0f;
  agc->gain_linear_previous = 1.0f;
  agc->target_db = (app->dsp.process_chain_agc.target_level > 0.0f)
                       ? 20.0f * log10f(app->dsp.process_chain_agc.target_level)
                       : AGC_TARGET_DBFS;
  agc->deadband_db = AGC_DEADBAND_DB;
  agc->gain_min_db = AGC_GAIN_MIN_DB;
  agc->gain_max_db = AGC_GAIN_MAX_DB;
  agc->time_constant_sec = AGC_TIME_CONSTANT_SEC;
  agc->sample_rate_hz = sample_rate_hz;

  double subblock_samples = sample_rate_hz * AGC_MAX_SUBBLOCK_SEC;
  agc->max_subblock_samples =
      (subblock_samples < (double)AGC_MIN_SUBBLOCK_SAMPLES)
          ? AGC_MIN_SUBBLOCK_SAMPLES
          : (unsigned int)subblock_samples;

  log_info("Enabled (Lyons/Harris Logarithmic AGC).");
  log_info("  Target:     %.1f dBFS (deadband ±%.1f dB)", agc->target_db,
           agc->deadband_db);
  log_info("  Time const: %.0f ms (max sub-block %u samples)",
           agc->time_constant_sec * 1000.0, agc->max_subblock_samples);
  log_info("  Gain range: [%.1f dB .. %.1f dB]", agc->gain_min_db,
           agc->gain_max_db);

  return agc;
}

static SampleChunk *dsp_agc_process(void *state, SampleChunk *chunk) {
  AgcState *agc = (AgcState *)state;
  if (!agc) {
    return chunk;
  }

  if (chunk->state == CHUNK_STATE_STREAM_RESET) {
    dsp_agc_reset(agc);
  }

  unsigned int total_samples = chunk->frames_to_write;
  if (total_samples == 0) {
    return chunk;
  }

  float gain_db_before = agc->gain_db;
  uint64_t previous_samples_seen = agc->samples_seen;

  // Split oversized chunks evenly so every rate/FFT size updates at <= 50 ms
  // without leaving tiny remainder slivers.
  unsigned int num_subblocks =
      (total_samples - 1U) / agc->max_subblock_samples + 1U;
  unsigned int base_len = total_samples / num_subblocks;
  unsigned int extra = total_samples % num_subblocks;

  unsigned int offset = 0;
  for (unsigned int b = 0; b < num_subblocks; b++) {
    unsigned int sub_len = base_len + (b < extra ? 1U : 0U);
    agc_process_subblock(agc, chunk->current_buffer + offset, sub_len);
    offset += sub_len;
  }

  agc->samples_seen += total_samples;

  if (previous_samples_seen == 0) {
    log_info("First block - gain: %.2f dB (%.4fx).", agc->gain_db,
             agc->gain_linear);
  }

  uint64_t period = (uint64_t)(agc->sample_rate_hz * AGC_LOG_INTERVAL_SEC);
  if (period > 0 &&
      (previous_samples_seen / period) != (agc->samples_seen / period)) {
    const char *status;
    if (fabsf(agc->gain_db - gain_db_before) >= 1e-6f) {
      status = "(adjusting)";
    } else if (agc->gain_db >= agc->gain_max_db) {
      status = "(clamped at max rail)";
    } else if (agc->gain_db <= agc->gain_min_db) {
      status = "(clamped at min rail)";
    } else {
      status = "(deadband/idle — holding gain)";
    }
    log_debug("Gain=%.2f dB  %s", agc->gain_db, status);
  }

  return chunk;
}

static bool s_baseband_agc = false;
static float s_baseband_agc_target = 0.0f;
static bool s_output_agc = false;
static float s_output_agc_target = 0.0f;

// clang-format off
static const struct argparse_option cli_options[] = {
        OPT_GROUP("AGC Options"),
        OPT_BOOLEAN(0, "baseband-agc", &s_baseband_agc, "Enable automatic gain control on the baseband signal before " "demodulation.", NULL, 0, 0),
        OPT_FLOAT(0, "baseband-agc-target", &s_baseband_agc_target, "AGC target magnitude (0.0 - 1.0). (Default: 0.12)", NULL, 0, 0),
        OPT_BOOLEAN( 0, "output-agc", &s_output_agc, "Enable automatic gain control on the output signal before saving.", NULL, 0, 0),
        OPT_FLOAT(0, "output-agc-target", &s_output_agc_target, "AGC target magnitude (0.0 - 1.0). (Default: 0.12)", NULL, 0, 0),
};
// clang-format on

static const struct argparse_option *dsp_agc_get_cli_options(int *count) {
  *count = sizeof(cli_options) / sizeof(cli_options[0]);
  return cli_options;
}

static bool dsp_agc_validate_options(struct AppContext *app) {
  if (!utility_is_finite_f32(s_baseband_agc_target) ||
      !utility_is_finite_f32(s_output_agc_target)) {
    log_error("Invalid non-finite AGC target level.");
    return false;
  }
  if (app && app->config) {
    AppConfig *config = (AppConfig *)app->config;
    if (s_baseband_agc) {
      config->dsp.baseband_agc.enable = true;
    }
    if (s_baseband_agc_target != 0.0f) {
      config->dsp.baseband_agc.target_level = s_baseband_agc_target;
    }
    if (s_output_agc) {
      config->dsp.output_agc.enable = true;
    }
    if (s_output_agc_target != 0.0f) {
      config->dsp.output_agc.target_level = s_output_agc_target;
    }
  }
  return true;
}

static bool dsp_agc_is_active(AppContext *app, const char *stage_tag) {
  (void)stage_tag;
  return app->dsp.process_chain_agc.enable;
}

static const DspModuleInterface dsp_agc_api = {
    .name = "agc",
    .is_active = dsp_agc_is_active,
    .initialize = dsp_agc_init,
    .process = dsp_agc_process,
    .reset = dsp_agc_reset,
    .cleanup = NULL,
    .validate_options = dsp_agc_validate_options,
};

// --- Auto-Registration ---
static void __attribute__((constructor)) register_module(void) {
  Module agc_module = {
      .name = "agc",
      .type = MODULE_TYPE_DSP,
      .api = (void *)&dsp_agc_api,
      .get_cli_options = dsp_agc_get_cli_options,
  };
  module_registry_add(&agc_module);
}
