/**
 * @file nco.c
 * @brief Implements Numerically Controlled Oscillator (NCO) frequency shifting
 * for I/Q signals.
 */

#include "app_context.h"
#include "log.h"
#include "module.h"
#include "module_registry.h"
#include "process_chain_types.h"
#include "utilities.h"
#include <liquid.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct NcoState {
  nco_crcf nco;
  double nco_shift_hz;
  bool shift_after_resample;
} NcoState;

/**
 * @brief Creates and configures the NCO based on user arguments.
 */
static void *nco_create(AppConfig *config, AppContext *app) {
  if (!config || !app)
    return NULL;

  NcoState *state = (NcoState *)mem_arena_alloc(&app->process_chain.setup_arena,
                                                sizeof(NcoState), true);
  if (!state)
    return NULL;

  state->nco_shift_hz = app->dsp.nco_shift_hz;
  if (state->nco_shift_hz == 0.0 && config->dsp.frequency_shift_hz != 0.0) {
    state->nco_shift_hz = config->dsp.frequency_shift_hz;
  }

  if (!utility_is_finite_f64(state->nco_shift_hz)) {
    log_error("Invalid non-finite frequency shift value.");
    return NULL;
  }

  // Now that the final shift value is resolved, validate dependent options.
  if (config->dsp.shift_after_resample && fabs(state->nco_shift_hz) < 1e-9) {
    log_error("Option --shift-after-resample was used, but no effective "
              "frequency shift was requested or calculated.");
    return NULL;
  }

  // If no shift is needed, we're done.
  if (fabs(state->nco_shift_hz) < 1e-9) {
    return NULL;
  }

  state->shift_after_resample = config->dsp.shift_after_resample;
  double rate_for_nco = state->shift_after_resample
                            ? app->dsp.process_chain_sample_rate_hz
                            : config->input_sample_rate_hz;
  double nyquist_limit = rate_for_nco / 2.0;
  if (fabs(state->nco_shift_hz) > nyquist_limit) {
    log_error("Requested frequency shift %.1f Hz exceeds the Nyquist limit "
              "of %.1f Hz for the %s of %.1f Hz.",
              state->nco_shift_hz, nyquist_limit,
              state->shift_after_resample ? "post-resample rate"
                                          : "input sample rate",
              rate_for_nco);
    log_error("This will cause aliasing and images.");
    return NULL;
  }
  state->nco = nco_crcf_create(LIQUID_VCO);
  if (!state->nco) {
    log_error("Failed to create NCO.");
    return NULL;
  }
  float nco_freq_rad_per_sample =
      (float)(2.0 * M_PI * fabs(state->nco_shift_hz) / rate_for_nco);
  nco_crcf_set_frequency(state->nco, nco_freq_rad_per_sample);

  app->dsp.nco_shift_hz = state->nco_shift_hz;
  return state;
}

/**
 * @brief Applies the frequency shift to a block of complex samples in place.
 */
static void nco_apply(NcoState *state, ComplexFloat *samples,
                      unsigned int num_samples) {
  if (num_samples == 0) {
    return;
  }

  if (state->nco_shift_hz >= 0) {
    nco_crcf_mix_block_up(state->nco, (liquid_float_complex *)samples,
                          (liquid_float_complex *)samples, num_samples);
  } else {
    nco_crcf_mix_block_down(state->nco, (liquid_float_complex *)samples,
                            (liquid_float_complex *)samples, num_samples);
  }
}

// === DSP Module Interface Implementation ===

static void *dsp_nco_init(ModuleContext *ctx, double input_rate,
                          double target_output_rate, double *out_rate) {
  (void)target_output_rate;
  *out_rate = input_rate;
  AppConfig *config = (AppConfig *)ctx->config;
  void *state = nco_create(config, ctx->app);
  if (state) {
    log_info("Enabled (Shift: %.0f Hz, NCO: %.0f Hz)",
             config->dsp.frequency_shift_hz, ctx->app->dsp.nco_shift_hz);
  }
  return state;
}

static SampleChunk *dsp_nco_process(void *state, SampleChunk *chunk) {
  NcoState *nco_state = (NcoState *)state;
  if (!nco_state)
    return chunk;

  // After a gap in the stream only the phase starts again, not the frequency
  if (chunk->state == CHUNK_STATE_STREAM_RESET) {
    nco_crcf_set_phase(nco_state->nco, 0.0f);
  }

  nco_apply(nco_state, chunk->current_buffer,
            nco_state->shift_after_resample ? chunk->frames_to_write
                                            : chunk->frames_read);
  return chunk;
}

static void dsp_nco_cleanup(void *state) {
  NcoState *nco_state = (NcoState *)state;
  if (nco_state && nco_state->nco) {
    nco_crcf_destroy(nco_state->nco);
    nco_state->nco = NULL;
  }
}

static double s_frequency_shift_hz = 0.0;
static bool s_shift_after_resample = false;

// clang-format off
static const struct argparse_option cli_options[] = {
        OPT_GROUP("Frequency Shift Options"),
        OPT_DOUBLE(0, "freq-shift", &s_frequency_shift_hz, "Apply a direct frequency shift in Hz (e.g., -100e3)", NULL, 0, 0),
        OPT_BOOLEAN(0, "shift-after-resample", &s_shift_after_resample, "Apply frequency shift AFTER resampling (default is before)", NULL, 0, 0),
};
// clang-format on

static const struct argparse_option *dsp_nco_get_cli_options(int *count) {
  *count = sizeof(cli_options) / sizeof(cli_options[0]);
  return cli_options;
}

static bool dsp_nco_validate_options(struct AppContext *app) {
  if (!utility_is_finite_f64(s_frequency_shift_hz)) {
    log_error("Invalid non-finite value for --freq-shift.");
    return false;
  }
  if (app && app->config) {
    AppConfig *config = (AppConfig *)app->config;
    if (s_frequency_shift_hz != 0.0) {
      config->dsp.frequency_shift_hz = s_frequency_shift_hz;
    }
    if (!utility_is_finite_f64(config->dsp.frequency_shift_hz)) {
      log_error("Invalid non-finite frequency shift in configuration.");
      return false;
    }
    if (s_shift_after_resample) {
      config->dsp.shift_after_resample = true;
    }
  }
  return true;
}

static bool dsp_nco_is_active(AppContext *app, const char *stage_tag) {
  AppConfig *config = (AppConfig *)app->config;
  if (config->dsp.frequency_shift_hz == 0.0f && app->dsp.nco_shift_hz == 0.0) {
    return false;
  }
  if (stage_tag && strcmp(stage_tag, "pre") == 0) {
    return !config->dsp.shift_after_resample;
  }
  if (stage_tag && strcmp(stage_tag, "post") == 0) {
    return config->dsp.shift_after_resample;
  }
  return true; // Default fallback if no tag
}

static const DspModuleInterface dsp_nco_api = {
    .name = "nco",
    .is_active = dsp_nco_is_active,
    .initialize = dsp_nco_init,
    .process = dsp_nco_process,
    .cleanup = dsp_nco_cleanup,
    .validate_options = dsp_nco_validate_options,
};

// --- Auto-Registration ---
static void __attribute__((constructor)) register_module(void) {
  Module m = {
      .name = "nco",
      .type = MODULE_TYPE_DSP,
      .api = (void *)&dsp_nco_api,
      .get_cli_options = dsp_nco_get_cli_options,
  };
  module_registry_add(&m);
}
