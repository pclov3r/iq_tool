/**
 * @file input/sdrplay.c
 * @brief Input source module for SDRplay RSP devices.
 */

#include "app_context.h"
#include "argparse.h"
#include "config/constants.h"

#include "driver_state.h"
#include "interleave_functions.h"
#include "log.h"
#include "mem_arena.h"
#include "module.h"
#include "module_registry.h"
#include "packet_serializer.h"
#include "platform.h"
#include "queue.h"
#include "ring_buffer.h"
#include "sample_format_table.h"
#include "signal_handler.h"
#include "utilities.h"
#include "wait_event.h"
#include <errno.h>
#include <math.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Module-specific includes
#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"
#endif

#include "sdrplay_api.h"

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic pop
#endif

// --- Default Configuration ---
#define SDRPLAY_TARGET_VERSION 3.15f

// The SDRplay headers have no constant for the RSP1.
#define RSP1_NUM_LNA_STATES 4

#if defined(_WIN32)
#include <shlwapi.h> // For PathAppendW
#endif

// --- Default Configuration ---
#define SDRPLAY_DEFAULT_FILTER_ATTENUATION_DB 80.0f
#define SDRPLAY_DEFAULT_SAMPLE_RATE_HZ 2000000.0
#define SDRPLAY_DEFAULT_BANDWIDTH_HZ 1536000.0
#define SDRPLAY_DEFAULT_IF_GAIN_DB -50
#define MAX_SDRPLAY_CONVERSION_SAMPLES 16384
#define SDRPLAY_DEMOD_AUDIO_BUFFER_SIZE (128 * 1024)

#if defined(_WIN32) && defined(WITH_SDRPLAY)
// --- Private Windows Dynamic API Loading ---
typedef struct {
  void *dll_handle;
  sdrplay_api_ErrT (*Open)(void);
  sdrplay_api_ErrT (*Close)(void);
  sdrplay_api_ErrT (*ApiVersion)(float *apiVer); // Added Version Check
  sdrplay_api_ErrT (*GetDevices)(sdrplay_api_DeviceT *, unsigned int *,
                                 unsigned int);
  sdrplay_api_ErrT (*SelectDevice)(sdrplay_api_DeviceT *);
  sdrplay_api_ErrT (*ReleaseDevice)(sdrplay_api_DeviceT *);
  sdrplay_api_ErrT (*GetDeviceParams)(HANDLE, sdrplay_api_DeviceParamsT **);
  const char *(*GetErrorString)(sdrplay_api_ErrT);
  sdrplay_api_ErrorInfoT *(*GetLastError)(sdrplay_api_DeviceT *);
  sdrplay_api_ErrT (*Update)(HANDLE, sdrplay_api_TunerSelectT,
                             sdrplay_api_ReasonForUpdateT,
                             sdrplay_api_ReasonForUpdateExtension1T);
  sdrplay_api_ErrT (*Init)(HANDLE, sdrplay_api_CallbackFnsT *, void *);
  sdrplay_api_ErrT (*Uninit)(HANDLE);
  sdrplay_api_ErrT (*LockDeviceApi)(void);
  sdrplay_api_ErrT (*UnlockDeviceApi)(void);
} SdrplayApiFunctionPointers;

static SdrplayApiFunctionPointers sdrplay_api;

#define sdrplay_api_Open sdrplay_api.Open
#define sdrplay_api_Close sdrplay_api.Close
#define sdrplay_api_ApiVersion sdrplay_api.ApiVersion
#define sdrplay_api_GetDevices sdrplay_api.GetDevices
#define sdrplay_api_SelectDevice sdrplay_api.SelectDevice
#define sdrplay_api_ReleaseDevice sdrplay_api.ReleaseDevice
#define sdrplay_api_GetDeviceParams sdrplay_api.GetDeviceParams
#define sdrplay_api_GetErrorString sdrplay_api.GetErrorString
#define sdrplay_api_GetLastError sdrplay_api.GetLastError
#define sdrplay_api_Update sdrplay_api.Update
#define sdrplay_api_Init sdrplay_api.Init
#define sdrplay_api_Uninit sdrplay_api.Uninit
#define sdrplay_api_LockDeviceApi sdrplay_api.LockDeviceApi
#define sdrplay_api_UnlockDeviceApi sdrplay_api.UnlockDeviceApi

static wchar_t *get_sdrplay_dll_path(void) {
  HKEY hKey;
  LONG reg_status;
  wchar_t api_path_buffer[APP_MAX_PATH_BUFFER] = {0};
  DWORD buffer_size = sizeof(api_path_buffer);
  bool path_found = false;

  reg_status =
      RegOpenKeyExW(HKEY_LOCAL_MACHINE, L"SOFTWARE\\SDRplay\\Service\\API", 0,
                    KEY_READ | KEY_WOW64_64KEY, &hKey);
  if (reg_status == ERROR_SUCCESS) {
    if (RegQueryValueExW(hKey, L"Install_Dir", NULL, NULL,
                         (LPBYTE)api_path_buffer,
                         &buffer_size) == ERROR_SUCCESS) {
      path_found = true;
    }
    RegCloseKey(hKey);
  }

  if (!path_found) {
    reg_status = RegOpenKeyExW(HKEY_LOCAL_MACHINE,
                               L"SOFTWARE\\WOW6432Node\\SDRplay\\Service\\API",
                               0, KEY_READ, &hKey);
    if (reg_status == ERROR_SUCCESS) {
      buffer_size = sizeof(api_path_buffer);
      if (RegQueryValueExW(hKey, L"Install_Dir", NULL, NULL,
                           (LPBYTE)api_path_buffer,
                           &buffer_size) == ERROR_SUCCESS) {
        path_found = true;
      }
      RegCloseKey(hKey);
    }
  }

  if (!path_found) {
    log_error("Could not find SDRplay API installation path in the registry.");
    log_error("Please ensure the SDRplay API service is installed correctly.");
    return NULL;
  }

  api_path_buffer[APP_MAX_PATH_BUFFER - 1] = L'\0';

#ifdef _WIN64
  PathAppendW(api_path_buffer, L"x64");
#else
  PathAppendW(api_path_buffer, L"x86");
#endif
  PathAppendW(api_path_buffer, L"sdrplay_api.dll");

  return _wcsdup(api_path_buffer);
}

static bool sdrplay_load_api(void) {
  if (sdrplay_api.dll_handle) {
    return true;
  }
  wchar_t *dll_path = get_sdrplay_dll_path();
  if (!dll_path) {
    log_fatal("Could not determine SDRplay API DLL path.");
    return false;
  }
  static const WinDllSymbol symbols[] = {
      {"sdrplay_api_Open", (void **)&sdrplay_api.Open},
      {"sdrplay_api_Close", (void **)&sdrplay_api.Close},
      {"sdrplay_api_ApiVersion", (void **)&sdrplay_api.ApiVersion},
      {"sdrplay_api_GetDevices", (void **)&sdrplay_api.GetDevices},
      {"sdrplay_api_SelectDevice", (void **)&sdrplay_api.SelectDevice},
      {"sdrplay_api_ReleaseDevice", (void **)&sdrplay_api.ReleaseDevice},
      {"sdrplay_api_GetDeviceParams", (void **)&sdrplay_api.GetDeviceParams},
      {"sdrplay_api_GetErrorString", (void **)&sdrplay_api.GetErrorString},
      {"sdrplay_api_GetLastError", (void **)&sdrplay_api.GetLastError},
      {"sdrplay_api_Update", (void **)&sdrplay_api.Update},
      {"sdrplay_api_Init", (void **)&sdrplay_api.Init},
      {"sdrplay_api_Uninit", (void **)&sdrplay_api.Uninit},
      {"sdrplay_api_LockDeviceApi", (void **)&sdrplay_api.LockDeviceApi},
      {"sdrplay_api_UnlockDeviceApi", (void **)&sdrplay_api.UnlockDeviceApi},
  };

  sdrplay_api.dll_handle = platform_win_load_dll_wide(
      dll_path, symbols, sizeof(symbols) / sizeof(symbols[0]));
  free(dll_path);
  if (!sdrplay_api.dll_handle) {
    return false;
  }

  return true;
}

static void sdrplay_unload_api(void) {
  if (sdrplay_api.dll_handle) {
    platform_dll_unload(sdrplay_api.dll_handle);
    sdrplay_api.dll_handle = NULL;
    log_debug("SDRplay API DLL unloaded.");
  }
}
#endif

#define LINE_CLEAR_SEQUENCE "\r \r"

// --- Private Module Configuration ---
static struct {
  int device_index;
  int lna_state;
  bool lna_state_provided;
  int if_gain_db;
  bool if_gain_db_provided;
  float lna_state_target;
  bool lna_state_target_provided;
  bool lna_round_up;
  char *antenna_port_name;
  double bandwidth_hz;
  float sdrplay_bandwidth_hz_arg;
  bool bandwidth_provided;
  // Notch filters
  bool notch_fm;
  bool notch_dab;
  bool notch_am;
} s_sdrplay_config;

// --- Private Module State ---
typedef struct {
  sdrplay_api_DeviceT *sdr_device;
  sdrplay_api_DeviceParamsT *sdr_device_params;
  bool sdr_api_is_open;
  bool device_selected; // Tracks if SelectDevice was successful
  bool hiz_port_selected;
  int16_t *interleave_buffer;
  atomic_int state;
  const char *bias_t_status; // Summary text; NULL when Bias-T wasn't requested
} SdrplayContext;

static void input_sdrplay_set_default_config(AppConfig *config) {
  config->input_sample_rate_hz = SDRPLAY_DEFAULT_SAMPLE_RATE_HZ;
  s_sdrplay_config.bandwidth_hz = SDRPLAY_DEFAULT_BANDWIDTH_HZ;
  s_sdrplay_config.sdrplay_bandwidth_hz_arg = 0.0f;
  s_sdrplay_config.lna_state = 0;
  s_sdrplay_config.if_gain_db = SDRPLAY_DEFAULT_IF_GAIN_DB;
  s_sdrplay_config.lna_state_target = -1.0f; // < 0: no target requested
  s_sdrplay_config.lna_round_up = false;
  s_sdrplay_config.notch_fm = false;
  s_sdrplay_config.notch_dab = false;
  s_sdrplay_config.notch_am = false;
}

// clang-format off
static const struct argparse_option input_sdrplay_cli_options[] = {
        OPT_GROUP("SDRplay Input (sdrplay)"),
        OPT_FLOAT( 0, "sdrplay-bandwidth", &s_sdrplay_config.sdrplay_bandwidth_hz_arg, "Set analog bandwidth in Hz. (Optional, Default: 1.536e6)", NULL, 0, 0),
        OPT_INTEGER( 0, "sdrplay-device-index", &s_sdrplay_config.device_index, "Select specific SDRplay device by index (0-indexed). (Default: 0)", NULL, 0, 0),
        OPT_INTEGER(0, "sdrplay-lna-state", &s_sdrplay_config.lna_state, "Set LNA state (0=min gain). Disables AGC.", utility_mark_option_provided, (intptr_t)&s_sdrplay_config.lna_state_provided, 0),
        OPT_INTEGER(0, "sdrplay-if-gain", &s_sdrplay_config.if_gain_db, "Set IF gain in dB (fine gain, e.g., -20, -35, -59). (Default: " "-50 if a manual LNA state is specified.) Disables AGC.", utility_mark_option_provided, (intptr_t)&s_sdrplay_config.if_gain_db_provided, 0),
        OPT_FLOAT(0, "sdrplay-lna-state-target", &s_sdrplay_config.lna_state_target, "Target a percentage (0-100) of the maximum LNA state. " "Automatically rounds down to the nearest LNA state.", utility_mark_option_provided, (intptr_t)&s_sdrplay_config.lna_state_target_provided, 0),
        OPT_BOOLEAN(0, "sdrplay-lna-round-up", &s_sdrplay_config.lna_round_up, "Force LNA state target to round UP instead of down.", NULL, 0, 0),
        OPT_STRING(0, "sdrplay-antenna", &s_sdrplay_config.antenna_port_name, "Select antenna port (device-specific).", NULL, 0, 0),
    // Notch Filter Options
        OPT_BOOLEAN(0, "sdrplay-notch-fm", &s_sdrplay_config.notch_fm, "Enable FM Broadcast Notch Filter.", NULL, 0, 0),
        OPT_BOOLEAN(0, "sdrplay-notch-dab", &s_sdrplay_config.notch_dab, "Enable DAB Broadcast Notch Filter.", NULL, 0, 0),
        OPT_BOOLEAN(0, "sdrplay-notch-am", &s_sdrplay_config.notch_am, "Enable MW/AM Notch Filter (RSPduo Tuner A only).", NULL, 0, 0),
};
// clang-format on

static const struct argparse_option *input_sdrplay_get_cli_options(int *count) {
  *count =
      sizeof(input_sdrplay_cli_options) / sizeof(input_sdrplay_cli_options[0]);
  return input_sdrplay_cli_options;
}

static void input_sdrplay_get_summary_info(const ModuleContext *context,
                                           SummaryInfo *info);
static bool input_sdrplay_validate_options(AppContext *app);
static bool input_sdrplay_validate_generic_options(const AppConfig *config);

static sdrplay_api_Bw_MHzT map_bw_hz_to_enum(double bw_hz);

static bool input_sdrplay_validate_generic_options(const AppConfig *config) {
  if (config->rf_freq_hz <= 0.0) {
    log_error("SDRplay input requires the --sdr-rf-freq option.");
    return false;
  }
  return true;
}

static bool input_sdrplay_validate_options(AppContext *app) {
  AppConfig *config = app ? (AppConfig *)app->config : NULL;
  if (s_sdrplay_config.lna_state_target_provided &&
      s_sdrplay_config.lna_state_provided) {
    log_error("Cannot specify both --sdrplay-lna-state and "
              "--sdrplay-lna-state-target.");
    return false;
  }
  if (s_sdrplay_config.lna_state_target_provided) {
    if (!(s_sdrplay_config.lna_state_target >= 0.0f &&
          s_sdrplay_config.lna_state_target <= 100.0f)) {
      log_error("Invalid value for --sdrplay-lna-state-target. Must be between "
                "0 and 100.");
      return false;
    }
    // Manual LNA; the state is resolved from the target in initialize()
    s_sdrplay_config.lna_state_provided = true;
  } else if (s_sdrplay_config.lna_state_provided &&
             s_sdrplay_config.lna_state < 0) {
    log_error("Invalid value for --sdrplay-lna-state. Must be >= 0.");
    return false;
  }

  if (s_sdrplay_config.if_gain_db_provided &&
      (s_sdrplay_config.if_gain_db > 0 || s_sdrplay_config.if_gain_db < -59)) {
    log_error("Invalid value for --sdrplay-if-gain. Must be between -59 and 0.");
    return false;
  }

  if (s_sdrplay_config.sdrplay_bandwidth_hz_arg != 0.0f) {
    s_sdrplay_config.bandwidth_hz =
        (double)s_sdrplay_config.sdrplay_bandwidth_hz_arg;
    s_sdrplay_config.bandwidth_provided = true;
  }

  double sample_rate_hz = config->input_sample_rate_hz;
  // We strictly enforce 2M, 6M, 8M, or 10M to ensure hardware-native integer
  // decimation. This prevents the proprietary SDRplay API from silently
  // invoking its internal software resampler for arbitrary rates, forcing
  // iq_tool to handle any necessary resampling.
  if (sample_rate_hz != 2000000.0 && sample_rate_hz != 6000000.0 &&
      sample_rate_hz != 8000000.0 && sample_rate_hz != 10000000.0) {
    log_error("Invalid SDRplay sample rate %.0f Hz. Must be exactly 2000000, "
              "6000000, 8000000, or 10000000.",
              sample_rate_hz);
    return false;
  }

  if (map_bw_hz_to_enum(s_sdrplay_config.bandwidth_hz) ==
      sdrplay_api_BW_Undefined) {
    log_error(
        "Invalid SDRplay bandwidth %.15g Hz. See --help for valid values.",
        s_sdrplay_config.bandwidth_hz);
    return false;
  }
  if (s_sdrplay_config.bandwidth_hz > config->input_sample_rate_hz) {
    log_error("Bandwidth (%.15g Hz) cannot be greater than the sample rate "
              "(%.15g Hz).",
              s_sdrplay_config.bandwidth_hz, config->input_sample_rate_hz);
    return false;
  }

  return true;
}

static const char *get_sdrplay_device_name(uint8_t hwVer) {
  switch (hwVer) {
  case SDRPLAY_RSP1_ID:
    return "SDRplay RSP1";
  case SDRPLAY_RSP1A_ID:
    return "SDRplay RSP1A";
  case SDRPLAY_RSP1B_ID:
    return "SDRplay RSP1B";
  case SDRPLAY_RSP2_ID:
    return "SDRplay RSP2";
  case SDRPLAY_RSPduo_ID:
    return "SDRplay RSPduo";
  case SDRPLAY_RSPdx_ID:
    return "SDRplay RSPdx";
  case SDRPLAY_RSPdxR2_ID:
    return "SDRplay RSPdx-R2";
  default:
    return "Unknown SDRplay Device";
  }
}

static int get_num_lna_states(uint8_t hwVer, double rfFreqHz,
                              bool isHizPortActive) {
  double rfFreqMHz = rfFreqHz / 1e6;
  // The counts are from the SDRplay headers, the frequency bands from the gain
  // reduction tables in chapter 5 of the SDRplay API specification. A frequency
  // on a band edge belongs to the upper band.
  switch (hwVer) {
  case SDRPLAY_RSP1_ID:
    return RSP1_NUM_LNA_STATES;
  case SDRPLAY_RSP1A_ID:
    if (rfFreqMHz < 60.0)
      return RSPIA_NUM_LNA_STATES_AM;
    if (rfFreqMHz < 1000.0)
      return RSPIA_NUM_LNA_STATES;
    return RSPIA_NUM_LNA_STATES_LBAND;
  case SDRPLAY_RSP1B_ID: // As the RSP1A, but its AM band ends at 50 MHz
    if (rfFreqMHz < 50.0)
      return RSPIA_NUM_LNA_STATES_AM;
    if (rfFreqMHz < 1000.0)
      return RSPIA_NUM_LNA_STATES;
    return RSPIA_NUM_LNA_STATES_LBAND;
  case SDRPLAY_RSP2_ID:
    if (isHizPortActive && rfFreqMHz < 60.0)
      return RSPII_NUM_LNA_STATES_AMPORT;
    if (rfFreqMHz < 420.0)
      return RSPII_NUM_LNA_STATES;
    return RSPII_NUM_LNA_STATES_420MHZ;
  case SDRPLAY_RSPduo_ID:
    if (isHizPortActive && rfFreqMHz < 60.0)
      return RSPDUO_NUM_LNA_STATES_AMPORT;
    if (rfFreqMHz < 60.0)
      return RSPDUO_NUM_LNA_STATES_AM;
    if (rfFreqMHz < 1000.0)
      return RSPDUO_NUM_LNA_STATES;
    return RSPDUO_NUM_LNA_STATES_LBAND;
  case SDRPLAY_RSPdx_ID:
  case SDRPLAY_RSPdxR2_ID:
    if (rfFreqMHz < 12.0)
      return RSPDX_NUM_LNA_STATES_AMPORT2_0_12;
    if (rfFreqMHz < 50.0)
      return RSPDX_NUM_LNA_STATES_AMPORT2_12_50;
    if (rfFreqMHz < 60.0)
      return RSPDX_NUM_LNA_STATES_AMPORT2_50_60;
    if (rfFreqMHz < 250.0)
      return RSPDX_NUM_LNA_STATES_VHF_BAND3;
    if (rfFreqMHz < 420.0)
      return RSPDX_NUM_LNA_STATES;
    if (rfFreqMHz < 1000.0)
      return RSPDX_NUM_LNA_STATES_420MHZ;
    return RSPDX_NUM_LNA_STATES_LBAND;
  default:
    log_warn("get_num_lna_states: Unknown device hwVer %d. Returning a default "
             "safe value.",
             hwVer);
    return 10;
  }
}

static sdrplay_api_Bw_MHzT map_bw_hz_to_enum(double bw_hz) {
  if (fabs(bw_hz - 200000.0) < 1.0)
    return sdrplay_api_BW_0_200;
  if (fabs(bw_hz - 300000.0) < 1.0)
    return sdrplay_api_BW_0_300;
  if (fabs(bw_hz - 600000.0) < 1.0)
    return sdrplay_api_BW_0_600;
  if (fabs(bw_hz - 1536000.0) < 1.0)
    return sdrplay_api_BW_1_536;
  if (fabs(bw_hz - 5000000.0) < 1.0)
    return sdrplay_api_BW_5_000;
  if (fabs(bw_hz - 6000000.0) < 1.0)
    return sdrplay_api_BW_6_000;
  if (fabs(bw_hz - 7000000.0) < 1.0)
    return sdrplay_api_BW_7_000;
  if (fabs(bw_hz - 8000000.0) < 1.0)
    return sdrplay_api_BW_8_000;
  return sdrplay_api_BW_Undefined;
}

static void input_sdrplay_buffered_stream_callback(
    short *xi, short *xq, sdrplay_api_StreamCbParamsT *params,
    unsigned int numSamples, unsigned int reset, void *cbContext) {
  (void)params;
  AppContext *app = (AppContext *)cbContext;
  SdrplayContext *private_data =
      (SdrplayContext *)app->module.input_private_data;

  if (is_shutdown_requested() || input_has_error(app)) {
    return;
  }

  if (reset) {
    log_info("SDRplay stream reset detected, sending event.");
    packet_serializer_write_reset_event(app->process_chain.input_ring_buffer);
  }

  if (numSamples > 0) {
    if (numSamples > MAX_SDRPLAY_CONVERSION_SAMPLES) {
      log_warn("SDRplay callback chunk too large (%u samples). Dropping.",
               numSamples);
      return;
    }

    int16_t *interleaved_data = private_data->interleave_buffer;

    // 1. Interleave using helper
    interleave_s16(xi, xq, interleaved_data, numSamples);

    // 2. Write single Interleaved block to RingBuffer
    if (!app->module.queue_samples(app->module.process_chain_context,
                                   interleaved_data, numSamples, CS16)) {
      /* Warning handled internally by process_chain */
    }
  }
}

static void input_sdrplay_event_callback(sdrplay_api_EventT eventId,
                                         sdrplay_api_TunerSelectT tuner,
                                         sdrplay_api_EventParamsT *params,
                                         void *cbContext) {
  AppContext *app = (AppContext *)cbContext;
  SdrplayContext *private_data =
      (SdrplayContext *)app->module.input_private_data;

  if (is_shutdown_requested() || input_has_error(app)) {
    return;
  }

  switch (eventId) {
  case sdrplay_api_DeviceRemoved:
    request_forceful_shutdown("SDRplay device has been removed.", app);
    break;
  case sdrplay_api_DeviceFailure:
    request_forceful_shutdown("A generic SDRplay device failure has occurred.",
                              app);
    break;
  case sdrplay_api_PowerOverloadChange: {
    sdrplay_api_PowerOverloadCbEventIdT overload_state =
        params->powerOverloadParams.powerOverloadChangeType;
    bool locked = false;
    if (atomic_load(&g_console_mutex_initialized)) {
      pthread_mutex_lock(&g_console_mutex);
      locked = true;
    }
#ifdef _WIN32
    const int stderr_is_tty = _isatty(_fileno(stderr));
#else
    const int stderr_is_tty = isatty(fileno(stderr));
#endif
    if (overload_state == sdrplay_api_Overload_Detected) {
      if (stderr_is_tty)
        fprintf(stderr, LINE_CLEAR_SEQUENCE);
      log_warn("Overload Detected! Reduce gain or RF input level.");
    } else {
      if (stderr_is_tty)
        fprintf(stderr, LINE_CLEAR_SEQUENCE);
      log_info("Overload condition corrected.");
    }
    if (locked) {
      pthread_mutex_unlock(&g_console_mutex);
    }

    // --- Overload ACK Logic ---
    // The SDRplay API requires an ACK for BOTH overload states
    sdrplay_api_Update(private_data->sdr_device->dev, tuner,
                       sdrplay_api_Update_Ctrl_OverloadMsgAck,
                       sdrplay_api_Update_Ext1_None);

    break;
  }
  case sdrplay_api_GainChange:
  case sdrplay_api_RspDuoModeChange:
    break;
  default:
    log_info("Received unknown SDRplay event (ID: %d)", eventId);
    break;
  }
}

static void input_sdrplay_get_summary_info(const ModuleContext *context,
                                           SummaryInfo *info) {
  const AppConfig *config = context->config;
  AppContext *app = context->app;
  SdrplayContext *private_data =
      (SdrplayContext *)app->module.input_private_data;
  if (!private_data || !private_data->sdr_device)
    return;

  char source_name_buffer[128];
  snprintf(source_name_buffer, sizeof(source_name_buffer), "%s (S/N: %s)",
           get_sdrplay_device_name(private_data->sdr_device->hwVer),
           private_data->sdr_device->SerNo);
  utility_add_summary_item(info, "Input Source", "%s", source_name_buffer);
  utility_add_summary_item(info, "Input Format",
                           "16-bit Signed Complex (cs16)");
  utility_add_summary_item(info, "Input Sample Rate", "%.15g Hz",
                           config->input_sample_rate_hz);

  utility_add_summary_item(info, "Bandwidth", "%.15g Hz",
                           s_sdrplay_config.bandwidth_hz);

  if (s_sdrplay_config.lna_state_provided ||
      s_sdrplay_config.if_gain_db_provided) {
    // Manual gain mode is active. Show the status of both components.
    // The values in s_sdrplay_config will be either user-provided or the
    // manual-mode defaults.
    if (s_sdrplay_config.lna_state_target >= 0.0f) {
      utility_add_summary_item(info, "LNA State", "%d (Targeted %.1f%%)",
                               s_sdrplay_config.lna_state,
                               s_sdrplay_config.lna_state_target);
    } else {
      utility_add_summary_item(info, "LNA State", "%d",
                               s_sdrplay_config.lna_state);
    }
    utility_add_summary_item(info, "IF Gain", "%d dB",
                             s_sdrplay_config.if_gain_db);
  } else {
    // AGC is active.
    utility_add_summary_item(info, "Gain", "Automatic (AGC)");
  }

  if (s_sdrplay_config.antenna_port_name)
    utility_add_summary_item(info, "Antenna Port", "%s",
                             s_sdrplay_config.antenna_port_name);

  // Notch Filter Summary
  if (s_sdrplay_config.notch_fm)
    utility_add_summary_item(info, "FM Notch", "Enabled");
  if (s_sdrplay_config.notch_dab)
    utility_add_summary_item(info, "DAB Notch", "Enabled");
  if (s_sdrplay_config.notch_am)
    utility_add_summary_item(info, "AM Notch", "Enabled");

  utility_add_summary_item(info, "Bias-T", "%s",
                           private_data->bias_t_status
                               ? private_data->bias_t_status
                               : "Disabled");
}

// Notches the hardware lacks are dropped with a warning so the log and the
// summary only report what was actually enabled.
static void configure_notch_filters(SdrplayContext *private_data) {
  sdrplay_api_RxChannelParamsT *chParams =
      private_data->sdr_device_params->rxChannelA;
  sdrplay_api_DevParamsT *devParams =
      private_data->sdr_device_params->devParams;
  unsigned char hwVer = private_data->sdr_device->hwVer;
  bool fm_notch_supported = false;
  bool dab_notch_supported = false;
  bool am_notch_supported = false;

  if (hwVer == SDRPLAY_RSP1A_ID || hwVer == SDRPLAY_RSP1B_ID) {
    fm_notch_supported = dab_notch_supported = true;
    if (s_sdrplay_config.notch_fm)
      devParams->rsp1aParams.rfNotchEnable = 1;
    if (s_sdrplay_config.notch_dab)
      devParams->rsp1aParams.rfDabNotchEnable = 1;
  } else if (hwVer == SDRPLAY_RSPdx_ID || hwVer == SDRPLAY_RSPdxR2_ID) {
    fm_notch_supported = dab_notch_supported = true;
    if (s_sdrplay_config.notch_fm)
      devParams->rspDxParams.rfNotchEnable = 1;
    if (s_sdrplay_config.notch_dab)
      devParams->rspDxParams.rfDabNotchEnable = 1;
  } else if (hwVer == SDRPLAY_RSPduo_ID) {
    fm_notch_supported = dab_notch_supported = true;
    // The AM notch sits on Tuner A's Hi-Z path
    am_notch_supported = (private_data->sdr_device->tuner == sdrplay_api_Tuner_A);
    if (s_sdrplay_config.notch_fm)
      chParams->rspDuoTunerParams.rfNotchEnable = 1;
    if (s_sdrplay_config.notch_dab)
      chParams->rspDuoTunerParams.rfDabNotchEnable = 1;
    if (s_sdrplay_config.notch_am && am_notch_supported)
      chParams->rspDuoTunerParams.tuner1AmNotchEnable = 1;
  } else if (hwVer == SDRPLAY_RSP2_ID) {
    fm_notch_supported = true; // The RSP2 has a single broadband RF notch
    if (s_sdrplay_config.notch_fm)
      chParams->rsp2TunerParams.rfNotchEnable = 1;
  }

  if (s_sdrplay_config.notch_fm && !fm_notch_supported) {
    log_warn("SDRplay: FM notch not supported on this device.");
    s_sdrplay_config.notch_fm = false;
  }
  if (s_sdrplay_config.notch_dab && !dab_notch_supported) {
    log_warn("SDRplay: DAB notch not supported on this device.");
    s_sdrplay_config.notch_dab = false;
  }
  if (s_sdrplay_config.notch_am && !am_notch_supported) {
    log_warn("SDRplay: AM notch is only available on RSPduo Tuner A.");
    s_sdrplay_config.notch_am = false;
  }
  if (s_sdrplay_config.notch_fm)
    log_info("SDRplay: FM Notch Enabled.");
  if (s_sdrplay_config.notch_dab)
    log_info("SDRplay: DAB Notch Enabled.");
  if (s_sdrplay_config.notch_am)
    log_info("SDRplay: AM Notch Enabled.");
}

static bool configure_antenna_and_bias_t(SdrplayContext *private_data,
                                         const AppConfig *config) {
  sdrplay_api_RxChannelParamsT *chParams =
      private_data->sdr_device_params->rxChannelA;
  sdrplay_api_DevParamsT *devParams =
      private_data->sdr_device_params->devParams;
  unsigned char hwVer = private_data->sdr_device->hwVer;
  bool antenna_request_handled = false;
  bool biast_request_handled = false;

  if (s_sdrplay_config.antenna_port_name || config->sdr_general.bias_t_enable) {
    switch (private_data->sdr_device->hwVer) {
    case SDRPLAY_RSP1A_ID:
    case SDRPLAY_RSP1B_ID:
      if (config->sdr_general.bias_t_enable) {
        chParams->rsp1aTunerParams.biasTEnable = 1;
        biast_request_handled = true;
      }
      break;
    case SDRPLAY_RSP2_ID:
      if (config->sdr_general.bias_t_enable) {
        chParams->rsp2TunerParams.biasTEnable = 1;
        biast_request_handled = true;
      }
      if (s_sdrplay_config.antenna_port_name) {
        if (strcasecmp(s_sdrplay_config.antenna_port_name, "A") == 0) {
          chParams->rsp2TunerParams.antennaSel = sdrplay_api_Rsp2_ANTENNA_A;
        } else if (strcasecmp(s_sdrplay_config.antenna_port_name, "B") == 0) {
          chParams->rsp2TunerParams.antennaSel = sdrplay_api_Rsp2_ANTENNA_B;
        } else if (strcasecmp(s_sdrplay_config.antenna_port_name, "HIZ") == 0) {
          chParams->rsp2TunerParams.amPortSel = sdrplay_api_Rsp2_AMPORT_1;
          private_data->hiz_port_selected = true;
        } else {
          log_error("Invalid antenna port '%s' for RSP2. Use A, B, or HIZ.",
                    s_sdrplay_config.antenna_port_name);
          return false;
        }
        antenna_request_handled = true;
      }
      break;
    case SDRPLAY_RSPduo_ID:
      if (config->sdr_general.bias_t_enable) {
        chParams->rspDuoTunerParams.biasTEnable = 1;
        biast_request_handled = true;
      }
      if (s_sdrplay_config.antenna_port_name) {
        if (strcasecmp(s_sdrplay_config.antenna_port_name, "A") == 0) {
          // Port A is default, no change needed.
        } else if (strcasecmp(s_sdrplay_config.antenna_port_name, "HIZ") == 0) {
          chParams->rspDuoTunerParams.tuner1AmPortSel =
              sdrplay_api_RspDuo_AMPORT_1;
          private_data->hiz_port_selected = true;
        } else {
          log_error("Invalid antenna port '%s' for RSPduo. Use A or HIZ.",
                    s_sdrplay_config.antenna_port_name);
          return false;
        }
        antenna_request_handled = true;
      }
      break;
    case SDRPLAY_RSPdx_ID:
    case SDRPLAY_RSPdxR2_ID:
      if (config->sdr_general.bias_t_enable) {
        devParams->rspDxParams.biasTEnable = 1;
        biast_request_handled = true;
      }
      if (s_sdrplay_config.antenna_port_name) {
        if (strcasecmp(s_sdrplay_config.antenna_port_name, "A") == 0) {
          devParams->rspDxParams.antennaSel = sdrplay_api_RspDx_ANTENNA_A;
        } else if (strcasecmp(s_sdrplay_config.antenna_port_name, "B") == 0) {
          devParams->rspDxParams.antennaSel = sdrplay_api_RspDx_ANTENNA_B;
        } else if (strcasecmp(s_sdrplay_config.antenna_port_name, "C") == 0) {
          devParams->rspDxParams.antennaSel = sdrplay_api_RspDx_ANTENNA_C;
        } else {
          log_error(
              "Invalid antenna port '%s' for RSPdx/RSPdx-R2. Use A, B, or C.",
              s_sdrplay_config.antenna_port_name);
          return false;
        }
        antenna_request_handled = true;
      }
      break;
    }
  }

  if (s_sdrplay_config.antenna_port_name && !antenna_request_handled) {
    log_warn("Antenna selection not applicable for the detected device.");
  }
  if (config->sdr_general.bias_t_enable && !biast_request_handled) {
    log_warn("Bias-T is not supported on the detected device.");
    private_data->bias_t_status = "Not supported";
  } else if (config->sdr_general.bias_t_enable) {
    // The Bias-T only powers one connector: antenna port B on the RSP2 and
    // RSPdx, the Tuner 2 port on the RSPduo. It stays enabled as requested;
    // the warning explains why an active antenna elsewhere gets no power.
    private_data->bias_t_status = "Enabled";
    const char *receive_port = NULL;
    if (hwVer == SDRPLAY_RSP2_ID) {
      if (private_data->hiz_port_selected)
        receive_port = "the Hi-Z port";
      else if (chParams->rsp2TunerParams.antennaSel !=
               sdrplay_api_Rsp2_ANTENNA_B)
        receive_port = "port A";
    } else if (hwVer == SDRPLAY_RSPdx_ID || hwVer == SDRPLAY_RSPdxR2_ID) {
      if (devParams->rspDxParams.antennaSel == sdrplay_api_RspDx_ANTENNA_A)
        receive_port = "port A";
      else if (devParams->rspDxParams.antennaSel == sdrplay_api_RspDx_ANTENNA_C)
        receive_port = "port C";
    }
    if (receive_port) {
      log_warn("SDRplay: Bias-T only powers antenna port B, but this run "
               "receives on %s. Use --sdrplay-antenna B for an active antenna.",
               receive_port);
      private_data->bias_t_status = "Enabled (port B, not the port in use)";
    } else if (hwVer == SDRPLAY_RSPduo_ID &&
               private_data->sdr_device->tuner != sdrplay_api_Tuner_B) {
      log_warn("SDRplay: RSPduo Bias-T only powers the Tuner 2 port, but this "
               "tool receives on Tuner 1.");
      private_data->bias_t_status = "Enabled (Tuner 2, not the tuner in use)";
    }
  }

  return true;
}

static bool configure_gain(SdrplayContext *private_data,
                           const AppConfig *config) {
  sdrplay_api_RxChannelParamsT *chParams =
      private_data->sdr_device_params->rxChannelA;

  if (s_sdrplay_config.lna_state_provided ||
      s_sdrplay_config.if_gain_db_provided) {
    chParams->ctrlParams.agc.enable = sdrplay_api_AGC_DISABLE;
    log_info("SDRplay: AGC disabled due to manual gain setting.");
  }

  if (s_sdrplay_config.if_gain_db_provided) {
    chParams->tunerParams.gain.minGr = sdrplay_api_EXTENDED_MIN_GR;
    chParams->tunerParams.gain.gRdB = -s_sdrplay_config.if_gain_db;
  }

  if (s_sdrplay_config.lna_state_provided) {
    int num_lna_states = get_num_lna_states(
        private_data->sdr_device->hwVer, config->rf_freq_hz,
        private_data->hiz_port_selected);
    if (s_sdrplay_config.lna_state_target >= 0.0f) {
      float target = s_sdrplay_config.lna_state_target;
      if (target > 100.0f)
        target = 100.0f;
      // In our CLI mapping, State 0 is minimum gain, and higher states provide
      // more gain. By default, we use floor() to round down, inherently
      // favoring slightly LESS gain on ties to protect the SDRplay's ADC from
      // clipping. If the user explicitly asks to round up, we use ceil().
      if (s_sdrplay_config.lna_round_up) {
        s_sdrplay_config.lna_state =
            (int)ceil((target / 100.0f) * (num_lna_states - 1));
      } else {
        s_sdrplay_config.lna_state =
            (int)floor((target / 100.0f) * (num_lna_states - 1));
      }
      log_info("SDRplay: LNA target %.1f%% mapped to LNA state %d (%d states "
               "available).",
               target, s_sdrplay_config.lna_state, num_lna_states);
    }
    if (s_sdrplay_config.lna_state < 0 ||
        s_sdrplay_config.lna_state >= num_lna_states) {
      log_error("Invalid LNA state '%d'. Valid range for this device/frequency "
                "is 0 (min gain) to %d (max gain).",
                s_sdrplay_config.lna_state, num_lna_states - 1);
      return false;
    }
    // Invert the user's gain level to map to the API's LNAstate.
    // The user provides a level where 0 = min gain and (num_lna_states - 1) =
    // max gain. The API expects an LNAstate where 0 = max gain (min reduction)
    // and (num_lna_states - 1) = min gain (max reduction). Therefore, we apply
    // the formula: LNAstate = (Total States - 1) - User Level.
    int lna_state_for_api = (num_lna_states - 1) - s_sdrplay_config.lna_state;
    chParams->tunerParams.gain.LNAstate = lna_state_for_api;
  }

  return true;
}

static bool input_sdrplay_initialize(ModuleContext *context) {
  const AppConfig *config = context->config;
  AppContext *app = context->app;
  sdrplay_api_ErrT api_error;
  bool success = false;

  SdrplayContext *private_data = (SdrplayContext *)mem_arena_alloc(
      &app->process_chain.setup_arena, sizeof(SdrplayContext), true);
  if (!private_data)
    return false;

  // Allocate persistent scratch buffer for interleaving (64KB)
  size_t conversion_buf_size =
      MAX_SDRPLAY_CONVERSION_SAMPLES * 2 * sizeof(int16_t);

  driver_state_init(&private_data->state);
  private_data->interleave_buffer = (int16_t *)mem_arena_alloc(
      &app->process_chain.setup_arena, conversion_buf_size, false);
  if (!private_data->interleave_buffer)
    return false;

  private_data->sdr_device = NULL;
  private_data->sdr_api_is_open = false;
  private_data->device_selected = false;
  app->module.input_private_data = private_data;

#if defined(_WIN32)
  if (!sdrplay_load_api())
    goto cleanup;
#endif

  api_error = sdrplay_api_Open();
  if (api_error != sdrplay_api_Success) {
    log_error("Failed to open SDRplay API: %s",
              sdrplay_api_GetErrorString(api_error));
    goto cleanup;
  }
  private_data->sdr_api_is_open = true;

  // --- Version Check ---
  float current_version = 0.0f;
  if (sdrplay_api_ApiVersion(&current_version) != sdrplay_api_Success) {
    log_error("Could not determine SDRplay API version.");
    goto cleanup;
  }

  if (current_version < SDRPLAY_TARGET_VERSION) {
    log_error("SDRplay API version %.2f installed.", current_version);
    log_error("Please upgrade to %.2f or newer.", SDRPLAY_TARGET_VERSION);
    goto cleanup;
  }

  // --- LOCK API ---
  sdrplay_api_LockDeviceApi();

  sdrplay_api_DeviceT devs[SDRPLAY_MAX_DEVICES];
  unsigned int numDevs = 0;
  api_error = sdrplay_api_GetDevices(devs, &numDevs, SDRPLAY_MAX_DEVICES);
  if (api_error != sdrplay_api_Success) {
    log_error("Failed to list SDRplay devices: %s",
              sdrplay_api_GetErrorString(api_error));
    sdrplay_api_UnlockDeviceApi(); // Early unlock
    goto cleanup;
  }
  if (numDevs == 0) {
    log_error("No SDRplay devices found.");
    sdrplay_api_UnlockDeviceApi(); // Early unlock
    goto cleanup;
  }
  if ((unsigned int)s_sdrplay_config.device_index >= numDevs) {
    log_error("Device index %d is out of range. Found %u devices (0 to %u).",
              s_sdrplay_config.device_index, numDevs, numDevs - 1);
    sdrplay_api_UnlockDeviceApi(); // Early unlock
    goto cleanup;
  }

  private_data->sdr_device = (sdrplay_api_DeviceT *)mem_arena_alloc(
      &app->process_chain.setup_arena, sizeof(sdrplay_api_DeviceT), true);
  if (!private_data->sdr_device) {
    sdrplay_api_UnlockDeviceApi(); // Early unlock
    goto cleanup;
  }
  memcpy(private_data->sdr_device, &devs[s_sdrplay_config.device_index],
         sizeof(sdrplay_api_DeviceT));

  // The RSPduo tuner mode has to be chosen before the device is selected.
  if (private_data->sdr_device->hwVer == SDRPLAY_RSPduo_ID) {
    private_data->sdr_device->rspDuoMode = sdrplay_api_RspDuoMode_Single_Tuner;
    private_data->sdr_device->tuner = sdrplay_api_Tuner_A;
  }

  api_error = sdrplay_api_SelectDevice(private_data->sdr_device);

  // --- UNLOCK API ---
  sdrplay_api_UnlockDeviceApi();

  if (api_error != sdrplay_api_Success) {
    log_fatal("Failed to select SDRplay device %d: %s",
              s_sdrplay_config.device_index,
              sdrplay_api_GetErrorString(api_error));
    if (!private_data->sdr_device->valid)
      log_error("The device is not ready to use yet. Wait a few seconds and try "
                "again, or reconnect it.");
    private_data->sdr_device = NULL;
    goto cleanup;
  }
  private_data->device_selected = true; // Mark as successfully selected

  log_info("Using SDRplay device: %s (S/N: %s)",
           get_sdrplay_device_name(private_data->sdr_device->hwVer),
           private_data->sdr_device->SerNo);

  api_error = sdrplay_api_GetDeviceParams(private_data->sdr_device->dev,
                                          &private_data->sdr_device_params);
  if (api_error != sdrplay_api_Success) {
    log_fatal("Failed to get device parameters: %s",
              sdrplay_api_GetErrorString(api_error));
    goto cleanup;
  }

  sdrplay_api_RxChannelParamsT *chParams =
      private_data->sdr_device_params->rxChannelA;
  sdrplay_api_DevParamsT *devParams =
      private_data->sdr_device_params->devParams;
  sdrplay_api_Bw_MHzT bw_enum =
      map_bw_hz_to_enum(s_sdrplay_config.bandwidth_hz);

  // --- BULK MODE ENFORCEMENT ---
  if (devParams) {
    devParams->mode = sdrplay_api_BULK;
  }

  // --- DSP HARDWARE ENFORCEMENT ---
  // Always enable hardware DC/IQ correction as it is tuned for the tuner
  // physics.
  chParams->ctrlParams.dcOffset.DCenable = 1;
  chParams->ctrlParams.dcOffset.IQenable = 1;

  devParams->fsFreq.fsHz = config->input_sample_rate_hz;
  chParams->tunerParams.bwType = bw_enum;
  chParams->tunerParams.ifType = sdrplay_api_IF_Zero;
  chParams->tunerParams.rfFreq.rfHz = config->rf_freq_hz;
  log_debug("SDRplay: API accepting sample rate %.15g Hz.",
            devParams->fsFreq.fsHz);
  log_debug("SDRplay: API accepting bandwidth %.15g Hz.",
            s_sdrplay_config.bandwidth_hz);

  // TODO: Implement HDR mode for RSPdx devices
  // The SDRplay API's implementation of this feature relies on highly
  // undocumented and extremely brittle LO-to-filter mappings that crash the
  // process_chain without warning. It is currently disabled. Good luck!

  configure_notch_filters(private_data);
  if (!configure_antenna_and_bias_t(private_data, config))
    goto cleanup;
  if (!configure_gain(private_data, config))
    goto cleanup;

  app->module.input_format = CS16;
  app->module.input_bytes_per_iq_sample =
      (get_bytes_per_iq_sample(app->module.input_format));
  app->module.input_info.frames = -1;

  success = true;

cleanup:
  if (!success) {
    if (private_data && private_data->sdr_device &&
        private_data->device_selected) {
      sdrplay_api_ReleaseDevice(private_data->sdr_device);
      private_data->device_selected = false;
      private_data->sdr_device = NULL;
    }
    if (private_data && private_data->sdr_api_is_open) {
      sdrplay_api_Close();
      private_data->sdr_api_is_open =
          false; // Prevent double close in input_sdrplay_cleanup
    }
#if defined(_WIN32)
    sdrplay_unload_api();
#endif
  }
  return success;
}

static void input_sdrplay_stop_sample_queue_push(ModuleContext *context);

// initialize() sets biasTEnable before sdrplay_api_Init(), which the API spec
// says is all that's needed. On real hardware the port stayed unpowered until
// the value was sent again with sdrplay_api_Update() after Init, so it is
// re-sent here; the spec allows Update() with an unchanged value.
static void input_sdrplay_reapply_bias_t(SdrplayContext *private_data) {
  sdrplay_api_ReasonForUpdateT reason = sdrplay_api_Update_None;
  sdrplay_api_ReasonForUpdateExtension1T reason_ext1 =
      sdrplay_api_Update_Ext1_None;
  switch (private_data->sdr_device->hwVer) {
  case SDRPLAY_RSP1A_ID:
  case SDRPLAY_RSP1B_ID:
    reason = sdrplay_api_Update_Rsp1a_BiasTControl;
    break;
  case SDRPLAY_RSP2_ID:
    reason = sdrplay_api_Update_Rsp2_BiasTControl;
    break;
  case SDRPLAY_RSPduo_ID:
    reason = sdrplay_api_Update_RspDuo_BiasTControl;
    break;
  case SDRPLAY_RSPdx_ID:
  case SDRPLAY_RSPdxR2_ID:
    reason_ext1 = sdrplay_api_Update_RspDx_BiasTControl;
    break;
  default:
    return; // Not supported; initialize() already warned
  }

  log_info("Enabling Bias-T");
  sdrplay_api_ErrT api_error =
      sdrplay_api_Update(private_data->sdr_device->dev,
                         private_data->sdr_device->tuner, reason, reason_ext1);
  // Reception still works without it, so the stream keeps running
  if (api_error != sdrplay_api_Success)
    log_error("Failed to enable Bias-T: %s",
              sdrplay_api_GetErrorString(api_error));
}

static void *input_sdrplay_push_samples_to_queue(ModuleContext *context,
                                                 QueueSamples queue_samples,
                                                 void *process_chain_context) {
  context->app->module.queue_samples = queue_samples;
  context->app->module.process_chain_context = process_chain_context;
  AppContext *app = context->app;
  SdrplayContext *private_data =
      (SdrplayContext *)app->module.input_private_data;
  sdrplay_api_CallbackFnsT cbFns;
  cbFns.StreamBCbFn = NULL;
  cbFns.EventCbFn = input_sdrplay_event_callback;
  cbFns.StreamACbFn = input_sdrplay_buffered_stream_callback;

  if (!driver_start_streaming(&private_data->state)) {
    return NULL;
  }

  sdrplay_api_ErrT api_error =
      sdrplay_api_Init(private_data->sdr_device->dev, &cbFns, app);
  if (api_error != sdrplay_api_Success &&
      api_error != sdrplay_api_StopPending) {
    driver_finish_streaming(&private_data->state);
    sdrplay_api_ErrorInfoT *errorInfo =
        sdrplay_api_GetLastError(private_data->sdr_device);
    char error_buffer[1536];
    snprintf(error_buffer, sizeof(error_buffer),
             "sdrplay_api_Init() failed: %s",
             sdrplay_api_GetErrorString(api_error));
    if (errorInfo && strlen(errorInfo->message) > 0) {
      snprintf(error_buffer + strlen(error_buffer),
               sizeof(error_buffer) - strlen(error_buffer),
               " - API Message: %s", errorInfo->message);
    }
    request_forceful_shutdown(error_buffer, app);
    return NULL;
  }

  if (app->config->sdr_general.bias_t_enable)
    input_sdrplay_reapply_bias_t(private_data);

  // Wait for the shutdown signal (Event-driven)
  if (app->process_chain.shutdown_event) {
    wait_event_wait(app->process_chain.shutdown_event);
  }

  // Stop here rather than in a callback: sdrplay_api_Uninit() shuts down the
  // API threads that run our callbacks, and device errors request shutdown
  // from those callbacks. The API's sample app stops the same way.
  driver_stop_streaming(&private_data->state);
  log_debug("Stopping SDRplay stream...");
  api_error = sdrplay_api_Uninit(private_data->sdr_device->dev);
  if (api_error != sdrplay_api_Success &&
      api_error != sdrplay_api_StopPending &&
      api_error != sdrplay_api_NotInitialised) {
    log_error("Failed to uninitialize SDRplay device: %s",
              sdrplay_api_GetErrorString(api_error));
  }
  return NULL;
}

// May run on an API callback thread, so it only flags the stream; the
// streaming thread calls sdrplay_api_Uninit() once shutdown_event wakes it.
static void input_sdrplay_stop_sample_queue_push(ModuleContext *context) {
  AppContext *app = context ? context->app : NULL;
  if (app && app->module.input_private_data) {
    driver_stop_streaming(
        &((SdrplayContext *)app->module.input_private_data)->state);
  }
}

static void input_sdrplay_cleanup(ModuleContext *context) {
  AppContext *app = context ? context->app : NULL;
  if (app && app->module.input_private_data) {
    SdrplayContext *private_data =
        (SdrplayContext *)app->module.input_private_data;
    if (driver_close(&private_data->state)) {
      if (private_data->sdr_device) {
        sdrplay_api_Uninit(private_data->sdr_device->dev);
      }
    }
    if (private_data->sdr_device && private_data->device_selected) {
      sdrplay_api_ReleaseDevice(private_data->sdr_device);
#ifndef _WIN32
      log_debug("Waiting for SDRplay daemon to release device...");
      platform_sleep(1000);
#endif
      // No free() needed, memory is in the arena
      private_data->sdr_device = NULL;
      private_data->device_selected = false;
    }
    if (private_data->sdr_api_is_open) {
      log_debug("Closing SDRplay API...");
      sdrplay_api_Close();
      private_data->sdr_api_is_open = false;
    }
    app->module.input_private_data = NULL;
  }
#if defined(_WIN32)
  sdrplay_unload_api();
#endif
}

// --- The InputModuleInterface V-Table ---
static InputModuleInterface s_input_sdrplay_api = {
    .initialize = input_sdrplay_initialize,
    .push_samples_to_queue = input_sdrplay_push_samples_to_queue,
    .stop_sample_queue_push = input_sdrplay_stop_sample_queue_push,
    .cleanup = input_sdrplay_cleanup,
    .get_summary_info = input_sdrplay_get_summary_info,
    .validate_options = input_sdrplay_validate_options,
    .validate_generic_options = input_sdrplay_validate_generic_options,
    .pre_stream_iq_correction = NULL,
};

// --- Auto-Registration ---
static void __attribute__((constructor)) register_module(void) {
  Module m = {
      .name = "sdrplay",
      .type = MODULE_TYPE_INPUT,
      .default_filter_attenuation_db = SDRPLAY_DEFAULT_FILTER_ATTENUATION_DB,
      .api = (void *)&s_input_sdrplay_api,
      .process_chain_mode = PROCESS_CHAIN_MODE_ASYNCHRONOUS_PUSH,
      .set_default_config = input_sdrplay_set_default_config,
      .get_cli_options = input_sdrplay_get_cli_options,
      .requires_input_path = false,
      .requires_output_path = false,
      .default_demod_audio_buffer_size = SDRPLAY_DEMOD_AUDIO_BUFFER_SIZE,
  };
  module_registry_add(&m);
}
