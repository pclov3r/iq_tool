/**
 * @file dsp/dc_block.c
 * @brief DC offset blocking filter module.
 */

#include "app_context.h"
#include "config/constants.h"
#include "log.h"
#include "module.h"
#include "module_registry.h"
#include "process_chain_types.h"
#include "utilities.h"
#include <liquid.h>
#include <math.h>
#include <stdlib.h>

// --- Default Configuration ---
// The cutoff frequency for the DC blocking high-pass filter.
#define DC_BLOCK_CUTOFF_HZ 50.0f

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// === DSP Module Interface Implementation ===

static void *dc_block_initialize(ModuleContext *context, double input_rate,
                                 double target_output_rate, double *out_rate) {
  (void)target_output_rate;
  *out_rate = input_rate;

  AppConfig *config = (AppConfig *)context->config;
  if (!config->dsp.dc_block.enable) {
    return NULL;
  }

  if (!utility_is_finite_f64(input_rate) || input_rate <= 0.0) {
    log_error("Cannot initialize DC block with invalid sample rate (%.15g Hz).",
              input_rate);
    return NULL;
  }

  double alpha_d = (2.0 * M_PI * (double)DC_BLOCK_CUTOFF_HZ) / input_rate;
  if (!utility_is_finite_f64(alpha_d) || alpha_d <= 0.0) {
    log_error("Calculated DC block normalized alpha (%.6f) is invalid.",
              alpha_d);
    return NULL;
  }
  // liquid-dsp iirfilt_crcf_create_dc_blocker computes gain = sqrtf(1 - alpha):
  // alpha >= 1.0 produces digital silence or NaN. Clamp safely below 1.0.
  if (alpha_d >= 0.5) {
    log_warn("DC block alpha (%.6f) is too high for %.15g Hz sample rate; "
             "clamping to 0.5.",
             alpha_d, input_rate);
    alpha_d = 0.5;
  }
  float normalized_alpha = (float)alpha_d;

  iirfilt_crcf filter = iirfilt_crcf_create_dc_blocker(normalized_alpha);
  if (!filter) {
    log_fatal("Failed to create liquid-dsp DC block filter.");
    return NULL;
  }

  log_info("Enabled (High-pass 1st order)");
  return filter;
}

static SampleChunk *dc_block_process(void *state, SampleChunk *chunk) {
  iirfilt_crcf filter = (iirfilt_crcf)state;
  if (!filter)
    return chunk;

  if (chunk->state == CHUNK_STATE_STREAM_RESET) {
    log_debug("DC block filter reset due to stream discontinuity.");
    iirfilt_crcf_reset(filter);
  }

  iirfilt_crcf_execute_block(
      filter, (liquid_float_complex *)chunk->current_buffer, chunk->frames_read,
      (liquid_float_complex *)chunk->current_buffer);
  return chunk;
}

static void dc_block_cleanup(void *state) {
  if (state) {
    iirfilt_crcf_destroy((iirfilt_crcf)state);
  }
}

static void dc_block_reset_api(void *state) {
  if (state) {
    log_debug("DC block filter reset due to stream discontinuity.");
    iirfilt_crcf_reset((iirfilt_crcf)state);
  }
}

static bool s_enable_dc_block = false;

// clang-format off
static const struct argparse_option cli_options[] = {
        OPT_GROUP("DC Block Options"),
        OPT_BOOLEAN(0, "dc-block", &s_enable_dc_block, "(Optional) Enable DC offset removal (high-pass filter).", NULL, 0, 0),
};
// clang-format on

static const struct argparse_option *dsp_dc_block_get_cli_options(int *count) {
  *count = sizeof(cli_options) / sizeof(cli_options[0]);
  return cli_options;
}

static bool dsp_dc_block_validate_options(struct AppContext *app) {
  if (app && app->config && s_enable_dc_block) {
    ((AppConfig *)app->config)->dsp.dc_block.enable = true;
  }
  return true;
}

static bool dc_block_is_active(AppContext *app, const char *stage_tag) {
  (void)stage_tag;
  return ((AppConfig *)app->config)->dsp.dc_block.enable;
}

static const DspModuleInterface dsp_dc_block_api = {
    .name = "dc_block",
    .is_active = dc_block_is_active,
    .initialize = dc_block_initialize,
    .process = dc_block_process,
    .reset = dc_block_reset_api,
    .validate_options = dsp_dc_block_validate_options,
    .cleanup = dc_block_cleanup,
};

// --- Auto-Registration ---
static void __attribute__((constructor)) register_module(void) {
  Module m = {
      .name = "dc_block",
      .type = MODULE_TYPE_DSP,
      .api = (void *)&dsp_dc_block_api,
      .get_cli_options = dsp_dc_block_get_cli_options,
  };
  module_registry_add(&m);
}
