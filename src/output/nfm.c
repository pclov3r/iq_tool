/**
 * @file output/nfm.c
 * @brief Narrowband FM demodulator output module.
 */

#include "app_context.h"
#include "audio_output_functions.h"
#include "config/constants.h"
#include "interleave_functions.h"
#include "log.h"
#include "module.h"
#include "module_registry.h"
#include "signal_handler.h"
#include "utilities.h"
#include <complex.h>
#include <liquid.h>
#include <math.h>
#include <stdio.h>

// --- Constants ---
#define NFM_AUDIO_RATE 48000
#define NFM_AUDIO_CHANNELS 2 // Output is Stereo (Mono duplicated)

// Rate Constraints
#define NFM_MIN_INPUT_RATE 16000.0
#define NFM_MAX_INPUT_RATE 192000.0
#define NFM_DEFAULT_INPUT_RATE 48000.0

// Standard FM (Ham/Marine/NOAA) = 5kHz deviation
#define DEV_STANDARD 5000.0f
// Narrow FM (FRS/GMRS/Business) = 2.5kHz deviation
#define DEV_NARROW 2500.0f

// De-emphasis Time Constant (75us)
#define NFM_DEEMPH_FREQ 2122.0f

// Brickwall Audio LPF (Voice Band cutoff)
#define NFM_AUDIO_CUTOFF 4000.0f

// Squelch Settings
#define SQ_HYSTERESIS_DB 2.0f
#define SQ_HANG_TIME_MS 250
#define SQUELCH_SETTING_MAX_LENGTH 32 // As text for the console

// --- Context ---
typedef struct {
  // ProcessChain
  AudioOutputContext *audio_out;

  // DSP
  freqdem fm_demod;           // Liquid FM Demodulator
  iirfilt_rrrf deemph_filter; // De-emphasis (The "Voice Filter")
  iirfilt_rrrf audio_lpf;     // Brickwall Audio LPF (4th Order)
  msresamp_rrrf resampler;    // Resampler (Input Rate -> 48kHz)

  // State
  float input_samplerate;
  float output_ratio;

  // Squelch State
  bool squelch_open;
  int squelch_hang_counter;
  int squelch_hang_max;

  // Buffers
  float *mono_buffer;   // Temp buffer for demodulated audio
  float *resamp_buffer; // Temp buffer for resampled audio
  int16_t *pcm_out;     // Final Interleaved PCM

  // Statistics & Metrics
  size_t stat_counter;
  double accum_mag_sum;
  double accum_mag_sq_sum;
  size_t stat_rate_threshold;
} NfmContext;

// --- Config ---
static struct {
  float gain;
  float squelch_snr;     // Squelch SNR threshold in dB
  bool squelch_disabled; // 1 = disabled (Audio always open)

  bool is_narrow;                    // 1 = Use 2.5kHz deviation (True NFM)
  bool disable_discriminator_filter; // 1 = Disable De-emphasis & LPF (Raw/Data
                                     // Mode)
} s_nfm_config = {
    .gain = 1.0f,
    .squelch_snr = 10.0f, // default: opens at 10.0 dB SNR (closes at 8.0 dB due
                          // to hysteresis)
    .squelch_disabled = 0,            // Default: Squelch is ENABLED (0)
    .is_narrow = 0,                   // Default to Standard (5kHz dev)
    .disable_discriminator_filter = 0 // Default to Filter Enabled (Voice mode)
};

// --- Module Interface ---

static bool output_nfm_validate_options(AppContext *app) {
  AppConfig *config = app ? (AppConfig *)app->config : NULL;
  config->baseband_sample_format.format = CF32;

  // 1. Default to NFM_DEFAULT_INPUT_RATE (48k) if not specified
  if (config->baseband_sample_rate.rate_hz == 0.0) {
    config->baseband_sample_rate.rate_hz = NFM_DEFAULT_INPUT_RATE;
    config->baseband_sample_rate.source = CONFIG_SOURCE_MODULE_DEFAULT;
  }

  // 2. Enforce Bounds
  double rate = config->baseband_sample_rate.rate_hz;
  if (rate < NFM_MIN_INPUT_RATE || rate > NFM_MAX_INPUT_RATE) {
    log_error("NFM: Invalid input rate %.15g Hz.", rate);
    log_error("Valid range is %.15g Hz to %.15g Hz.", NFM_MIN_INPUT_RATE,
              NFM_MAX_INPUT_RATE);
    return false;
  }

  return true;
}

static void format_squelch_setting(char *buffer, size_t buffer_size) {
  if (s_nfm_config.squelch_disabled)
    snprintf(buffer, buffer_size, "Disabled");
  else
    snprintf(buffer, buffer_size, "%.15g dB", s_nfm_config.squelch_snr);
}

static bool output_nfm_initialize(ModuleContext *context) {
  AppContext *app = context->app;
  NfmContext *nfm_decoder = (NfmContext *)mem_arena_alloc(
      &app->process_chain.setup_arena, sizeof(NfmContext), true);
  if (!nfm_decoder)
    return false;
  app->module.output_private_data = nfm_decoder;

  nfm_decoder->audio_out =
      audio_output_create(app, NFM_AUDIO_RATE, NFM_AUDIO_CHANNELS,
                          app->module.input_info.demod_audio_buffer_size);
  if (!nfm_decoder->audio_out)
    return false;

  // 1. DSP Setup
  nfm_decoder->input_samplerate =
      (float)context->config->baseband_sample_rate.rate_hz;
  nfm_decoder->output_ratio =
      (float)NFM_AUDIO_RATE / nfm_decoder->input_samplerate;

  // A. Determine Deviation (Modulation Index)
  float selected_dev = s_nfm_config.is_narrow ? DEV_NARROW : DEV_STANDARD;
  float kf = selected_dev / nfm_decoder->input_samplerate;
  nfm_decoder->fm_demod = freqdem_create(kf);

  // B. De-emphasis Filter (75us)
  nfm_decoder->deemph_filter = iirfilt_rrrf_create_lowpass(
      1, NFM_DEEMPH_FREQ / nfm_decoder->input_samplerate);

  // C. Audio Cleanup Filter (4kHz)
  nfm_decoder->audio_lpf = iirfilt_rrrf_create_lowpass(
      4, NFM_AUDIO_CUTOFF / nfm_decoder->input_samplerate);

  // D. Output Resampler
  nfm_decoder->resampler = msresamp_rrrf_create(
      nfm_decoder->output_ratio, context->config->dsp.filter.args.attenuation);

  // Squelch state
  nfm_decoder->squelch_open = false;
  nfm_decoder->squelch_hang_counter = 0;
  nfm_decoder->squelch_hang_max =
      (int)(nfm_decoder->input_samplerate * (SQ_HANG_TIME_MS / 1000.0f));

  char squelch_setting[SQUELCH_SETTING_MAX_LENGTH];
  format_squelch_setting(squelch_setting, sizeof(squelch_setting));
  log_info("NFM: Baseband %.15g Hz | Mode: %s | Squelch: %s | "
           "Discriminator Filter: %s",
           nfm_decoder->input_samplerate,
           s_nfm_config.is_narrow ? "Narrow (2.5k)" : "Standard (5k)",
           squelch_setting,
           s_nfm_config.disable_discriminator_filter ? "Disabled" : "Enabled");

  // 2. Buffers
  size_t in_samples = app->process_chain.alloc_size_samples;
  size_t out_samples =
      (size_t)ceil(in_samples * nfm_decoder->output_ratio) + 64;

  nfm_decoder->mono_buffer = mem_arena_alloc(&app->process_chain.setup_arena,
                                             in_samples * sizeof(float), false);
  nfm_decoder->resamp_buffer = mem_arena_alloc(
      &app->process_chain.setup_arena, out_samples * sizeof(float), false);
  nfm_decoder->pcm_out =
      mem_arena_alloc(&app->process_chain.setup_arena,
                      out_samples * 2 * sizeof(int16_t), false);
  if (!nfm_decoder->mono_buffer || !nfm_decoder->resamp_buffer ||
      !nfm_decoder->pcm_out) {
    return false;
  }

  nfm_decoder->stat_rate_threshold =
      (size_t)(nfm_decoder->input_samplerate * CONSOLE_UPDATE_INTERVAL_SEC);
  return true;
}

// Runs after an input discontinuity (e.g. an overrun)
static void output_nfm_reset(ModuleContext *context) {
  NfmContext *nfm_decoder =
      (NfmContext *)context->app->module.output_private_data;
  if (!nfm_decoder)
    return;

  if (nfm_decoder->fm_demod)
    freqdem_reset(nfm_decoder->fm_demod);
  if (nfm_decoder->deemph_filter)
    iirfilt_rrrf_reset(nfm_decoder->deemph_filter);
  if (nfm_decoder->audio_lpf)
    iirfilt_rrrf_reset(nfm_decoder->audio_lpf);
  if (nfm_decoder->resampler)
    msresamp_rrrf_reset(nfm_decoder->resampler);

  nfm_decoder->squelch_open = false;
  nfm_decoder->squelch_hang_counter = 0;
}

static void output_nfm_flush(ModuleContext *context) {
  NfmContext *nfm_decoder =
      (NfmContext *)context->app->module.output_private_data;
  if (is_shutdown_requested()) {
    audio_output_clear(nfm_decoder->audio_out);
  } else {
    audio_output_drain(nfm_decoder->audio_out);
  }
}
static size_t output_nfm_write_chunk(ModuleContext *context, const void *buffer,
                                     size_t input_bytes) {
  AppContext *app = context->app;
  NfmContext *nfm_decoder = (NfmContext *)app->module.output_private_data;

  if (input_bytes == 0)
    return 0;

  unsigned int frame_count =
      input_bytes / app->module.output_bytes_per_iq_sample;
  if (frame_count == 0) {
    return input_bytes;
  }
  liquid_float_complex *iq = (liquid_float_complex *)buffer;

  // 1. Calculate block-level sum of magnitudes and sum of squares in double
  // precision to prevent catastrophic cancellation in variance.
  double block_mag_sum = 0.0;
  double block_mag_sq_sum = 0.0;
  for (unsigned int i = 0; i < frame_count; i++) {
    double re = (double)crealf(iq[i]);
    double im = (double)cimagf(iq[i]);
    double mag2 = re * re + im * im;
    block_mag_sq_sum += mag2;
    block_mag_sum += sqrt(mag2);
  }

  // Accumulate for periodic status logging
  nfm_decoder->accum_mag_sum += block_mag_sum;
  nfm_decoder->accum_mag_sq_sum += block_mag_sq_sum;
  nfm_decoder->stat_counter += frame_count;

  // 2. Calculate exact block-level SNR (silence -> -100 dB, never +100 dB)
  double block_mean_mag = block_mag_sum / (double)frame_count;
  double block_avg_power = block_mag_sq_sum / (double)frame_count;
  float block_snr_db =
      utility_calculate_envelope_snr_db(block_avg_power, block_mean_mag);

  // 3. SNR-based Squelch Logic (Using Hysteresis and Hang-time)
  if (!s_nfm_config.squelch_disabled) {
    // Open squelch immediately if block SNR rises above threshold (e.g., 10.0
    // dB)
    if (block_snr_db > s_nfm_config.squelch_snr) {
      nfm_decoder->squelch_open = true;
      nfm_decoder->squelch_hang_counter = nfm_decoder->squelch_hang_max;
    } else if (nfm_decoder->squelch_open) {
      if (block_snr_db >= (s_nfm_config.squelch_snr - SQ_HYSTERESIS_DB)) {
        // Inside hysteresis band while open: preserve full hang-time.
        nfm_decoder->squelch_hang_counter = nfm_decoder->squelch_hang_max;
      } else if (nfm_decoder->squelch_hang_counter > (int)frame_count) {
        // Below close threshold: count down the squelch tail (hang-time).
        nfm_decoder->squelch_hang_counter -= (int)frame_count;
      } else {
        nfm_decoder->squelch_hang_counter = 0;
        nfm_decoder->squelch_open = false;
      }
    }
  } else {
    nfm_decoder->squelch_open = true;
  }

  // 4. Periodic console logging, once per CONSOLE_UPDATE_INTERVAL_SEC
  if (nfm_decoder->stat_counter >= nfm_decoder->stat_rate_threshold) {
    double avg_power =
        nfm_decoder->accum_mag_sq_sum / (double)nfm_decoder->stat_counter;
    float dbfs = utility_calculate_dbfs((float)avg_power);

    if (nfm_decoder->squelch_open) {
      double mean_mag =
          nfm_decoder->accum_mag_sum / (double)nfm_decoder->stat_counter;
      float snr_db = utility_calculate_envelope_snr_db(avg_power, mean_mag);
      log_info("dBFS: %.1f | SNR: %.1f dB | Squelch: OPEN", dbfs, snr_db);
    } else {
      log_info("dBFS: %5.1f | Squelch: CLOSED", dbfs);
    }
    nfm_decoder->stat_counter = 0;
    nfm_decoder->accum_mag_sum = 0.0;
    nfm_decoder->accum_mag_sq_sum = 0.0;
  }

  // 5. Demodulate and apply DSP filters
  freqdem_demodulate_block(nfm_decoder->fm_demod, iq, frame_count,
                           nfm_decoder->mono_buffer);
  for (unsigned int i = 0; i < frame_count; i++) {
    float sample = nfm_decoder->mono_buffer[i];
    if (!s_nfm_config.disable_discriminator_filter) {
      iirfilt_rrrf_execute(nfm_decoder->deemph_filter, sample, &sample);
      iirfilt_rrrf_execute(nfm_decoder->audio_lpf, sample, &sample);
    }
    sample *= s_nfm_config.gain;
    if (!nfm_decoder->squelch_open)
      sample = 0.0f; // Mute silent buffers cleanly
    nfm_decoder->mono_buffer[i] = sample;
  }

  // 6. Resample to 48kHz audio and output
  unsigned int num_resampled;
  msresamp_rrrf_execute(nfm_decoder->resampler, nfm_decoder->mono_buffer,
                        frame_count, nfm_decoder->resamp_buffer,
                        &num_resampled);
  interleave_f32_to_s16(nfm_decoder->resamp_buffer, nfm_decoder->resamp_buffer,
                        nfm_decoder->pcm_out, num_resampled);
  audio_output_write(nfm_decoder->audio_out, nfm_decoder->pcm_out,
                     num_resampled * 2 * sizeof(int16_t),
                     app->process_chain_mode);

  return input_bytes;
}

static void output_nfm_cleanup(ModuleContext *context) {
  AppContext *app = context->app;
  if (!app->module.output_private_data)
    return;
  NfmContext *nfm_decoder = (NfmContext *)app->module.output_private_data;

  audio_output_destroy(nfm_decoder->audio_out);
  if (nfm_decoder->fm_demod)
    freqdem_destroy(nfm_decoder->fm_demod);
  if (nfm_decoder->deemph_filter)
    iirfilt_rrrf_destroy(nfm_decoder->deemph_filter);
  if (nfm_decoder->audio_lpf)
    iirfilt_rrrf_destroy(nfm_decoder->audio_lpf);
  if (nfm_decoder->resampler)
    msresamp_rrrf_destroy(nfm_decoder->resampler);
}

static void output_nfm_get_summary_info(const ModuleContext *context,
                                        SummaryInfo *info) {
  (void)context;
  const char *mode =
      s_nfm_config.is_narrow ? "Narrow (2.5k Dev)" : "Standard (5k Dev)";
  const char *type = s_nfm_config.disable_discriminator_filter
                         ? "Discriminator Filter Disabled"
                         : "Discriminator Filter Enabled";

  utility_add_summary_item(info, "Output Type", "NFM");
  utility_add_summary_item(info, "Mode", "%s", mode);
  utility_add_summary_item(info, "Audio", "%s", type);
  char squelch_setting[SQUELCH_SETTING_MAX_LENGTH];
  format_squelch_setting(squelch_setting, sizeof(squelch_setting));
  utility_add_summary_item(info, "Squelch", "%s", squelch_setting);
}

// clang-format off
static const struct argparse_option output_nfm_cli_options[] = {
        OPT_GROUP("NFM Output (nfm)"),
        OPT_FLOAT(0, "nfm-gain", &s_nfm_config.gain, "Audio gain (default: 1.0)", NULL, 0, 0),
        OPT_FLOAT(0, "nfm-squelch", &s_nfm_config.squelch_snr, "Squelch SNR threshold in dB (default: 10.0)", NULL, 0, 0),
        OPT_BOOLEAN( 0, "nfm-narrow", &s_nfm_config.is_narrow, "Enable Narrow mode (2.5kHz dev). Default is Standard (5kHz dev).", NULL, 0, 0),
        OPT_BOOLEAN(0, "nfm-no-squelch", &s_nfm_config.squelch_disabled, "Disable squelch (force open audio)", NULL, 0, 0),
        OPT_BOOLEAN(0, "nfm-no-discriminator-filter", &s_nfm_config.disable_discriminator_filter, "Disable the discriminator filter.", NULL, 0, 0),
};
// clang-format on

static const struct argparse_option *output_nfm_get_cli_options(int *count) {
  *count = sizeof(output_nfm_cli_options) / sizeof(output_nfm_cli_options[0]);
  return output_nfm_cli_options;
}

static void output_nfm_get_pipeline_requirements(const struct AppConfig *config,
                                                 double *rate,
                                                 SampleFormat *format,
                                                 float *gain,
                                                 struct OutputAgcConfig *agc) {
  *rate = config->baseband_sample_rate.rate_hz;
  *format = config->baseband_sample_format.format;
  *gain = config->dsp.baseband_gain;
  *agc = config->dsp.baseband_agc;
}

static OutputModuleInterface s_output_nfm_api = {
    .get_pipeline_requirements = output_nfm_get_pipeline_requirements,
    .initialize = output_nfm_initialize,
    .write_chunk = output_nfm_write_chunk,
    .reset = output_nfm_reset,
    .flush = output_nfm_flush,
    .cleanup = output_nfm_cleanup,
    .get_summary_info = output_nfm_get_summary_info,
    .validate_options = output_nfm_validate_options,
};

// --- Auto-Registration ---
static void __attribute__((constructor)) register_module(void) {
  Module m = {
      .name = "nfm",
      .type = MODULE_TYPE_OUTPUT,
      .payload = PAYLOAD_AUDIO,
      .api = (void *)&s_output_nfm_api,
      .set_default_config = NULL,
      .get_cli_options = output_nfm_get_cli_options,
      .requires_input_path = false,
      .requires_output_path = false,
      .module_defines_format = true,
  };
  module_registry_add(&m);
}
