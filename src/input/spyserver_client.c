/**
 * @file input/spyserver_client.c
 * @brief Implements the input source for connecting to a SpyServer over the
 * network.
 *
 * This module acts as a network client for the spyserver protocol. It handles
 * TCP connection, handshaking, device configuration, and parsing of the I/Q
 * data stream. The logic is heavily based on the reference implementation
 * found in the SDR++ project.
 */

/*  input_spyserver_client - SpyServer network client for iq_tool
 *
 *  This file is part of iq_tool.
 *
 *  The network protocol and data handling logic in this file is heavily based
 *  on the SpyServer source module from the SDR++ project.
 *  SDR++ is Copyright (C) 2020-2023 Alexandre Rouma <alexandre.rouma@gmail.com>
 *  and is licensed under the GPLv2.0-or-later.
 *
 *  Copyright (C) 2025 iq_tool
 *
 *  This program is free software: you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation, either version 3 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program. If not, see <https://www.gnu.org/licenses/>.
 */

#include "app_context.h"
#include "argparse.h"
#include "config/constants.h"

#include "log.h"
#include "mem_arena.h"
#include "module.h"
#include "module_registry.h"
#include "networking.h"
#include "packet_serializer.h"
#include "platform.h"
#include "ring_buffer.h"
#include "sample_format_table.h"
#include "signal_handler.h"
#include "thread_manager.h"
#include "utilities.h"
#include "wait_event.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// --- Default Configuration ---
#define SPYSERVER_DEFAULT_SAMPLE_RATE_HZ 600000.0
#define SPYSERVER_MAX_BUFFER_BYTES (256 * 1024 * 1024)
#define SPYSERVER_PREBUFFER_TARGET_SECONDS 5.0f
#define SPYSERVER_PREBUFFER_MIN_BYTES 65536
#define SPYSERVER_BUFFER_HEADROOM_FACTOR 4.0f
#define SPYSERVER_RING_BUFFER_MIN_BYTES (1024 * 1024)
#define SPYSERVER_PREBUFFER_MAX_FILL_RATIO 0.8f
#define SPYSERVER_DEMOD_AUDIO_BUFFER_SIZE (1536 * 1024)

// =============================================================================
// == START: Encapsulated SpyServer Protocol Definitions
// =============================================================================

#define SPYSERVER_PROTOCOL_VERSION                                             \
  (((uint32_t)2 << 24) | ((uint32_t)0 << 16) | (1700))

#pragma pack(push, 1)

typedef enum {
  SPYSERVER_CMD_HELLO = 0,
  SPYSERVER_CMD_SET_SETTING = 2,
} SpyServerCommandType;

typedef enum {
  SPYSERVER_SETTING_STREAMING_MODE = 0,
  SPYSERVER_SETTING_STREAMING_ENABLED = 1,
  SPYSERVER_SETTING_GAIN = 2,
  SPYSERVER_SETTING_IQ_FORMAT = 100,
  SPYSERVER_SETTING_IQ_FREQUENCY = 101,
  SPYSERVER_SETTING_IQ_DECIMATION = 102,
  SPYSERVER_SETTING_IQ_DIGITAL_GAIN = 103,
} SpyServerSettingType;

typedef enum {
  SPYSERVER_STREAM_MODE_IQ_ONLY = 1,
} SpyServerStreamingMode;

typedef enum {
  SPYSERVER_STREAM_FORMAT_INVALID = 0,
  SPYSERVER_STREAM_FORMAT_UINT8 = 1,
  SPYSERVER_STREAM_FORMAT_INT16 = 2,
  SPYSERVER_STREAM_FORMAT_INT24 = 3,
  SPYSERVER_STREAM_FORMAT_FLOAT = 4,
} SpyServerStreamFormat;

typedef enum {
  SPYSERVER_DEV_INVALID = 0,
  SPYSERVER_DEV_AIRSPY_ONE = 1,
  SPYSERVER_DEV_AIRSPY_HF = 2,
  SPYSERVER_DEV_RTLSDR = 3,
} SpyServerDeviceType;

typedef enum {
  SPYSERVER_MSG_TYPE_DEVICE_INFO = 0,
  SPYSERVER_MSG_TYPE_CLIENT_SYNC = 1,
  SPYSERVER_MSG_TYPE_UINT8_IQ = 100,
  SPYSERVER_MSG_TYPE_INT16_IQ = 101,
  SPYSERVER_MSG_TYPE_INT24_IQ = 102,
  SPYSERVER_MSG_TYPE_FLOAT_IQ = 103,
} SpyServerMessageType;

typedef struct {
  uint32_t CommandType;
  uint32_t BodySize;
} SpyServerCommandHeader;

typedef struct {
  uint32_t ProtocolVersion;
  char ClientName[16];
} SpyServerClientHandshake;

typedef struct {
  uint32_t Setting;
  uint32_t Value;
} SpyServerSettingTarget;

typedef struct {
  uint32_t ProtocolID;
  uint32_t MessageType;
  uint32_t StreamType;
  uint32_t SequenceNumber;
  uint32_t BodySize;
} SpyServerMessageHeader;

typedef struct {
  uint32_t DeviceType;
  uint32_t DeviceSerial;
  uint32_t MaximumSampleRate;
  uint32_t MaximumBandwidth;
  uint32_t DecimationStageCount;
  uint32_t GainStageCount;
  uint32_t MaximumGainIndex;
  uint32_t MinimumFrequency;
  uint32_t MaximumFrequency;
  uint32_t Resolution;
  uint32_t MinimumIQDecimation;
  uint32_t ForcedIQFormat;
} SpyServerDeviceInfo;

typedef struct {
  uint32_t CanControl;
  uint32_t Gain;
  uint32_t DeviceCenterFrequency;
  uint32_t IQCenterFrequency;
  uint32_t FFTCenterFrequency;
  uint32_t MinimumIQCenterFrequency;
  uint32_t MaximumIQCenterFrequency;
  uint32_t MinimumFFTCenterFrequency;
  uint32_t MaximumFFTCenterFrequency;
} SpyServerClientSync;

#pragma pack(pop)

// =============================================================================
// == END: Encapsulated SpyServer Protocol Definitions
// =============================================================================

// --- Private Module Configuration ---
static struct {
  const char *hostname;
  int port;
  int gain;
  bool gain_provided;
  const char *sample_format_str;
} s_spyserver_client_config;

// --- Private Module State ---
typedef struct {
  NetworkingContext *net_context;
  SpyServerDeviceInfo device_info;
  bool device_info_ok;
  uint32_t gain_index; // In use on the server, 0 if it has no gain control
  SampleFormat active_format;
  RingBuffer *stream_buffer;

  // Scratch buffer for reading network payloads before stripping headers
  unsigned char *rx_buffer;
  size_t rx_buffer_size;
} SpyServerClientContext;

// --- CLI Options ---
// clang-format off
static const struct argparse_option input_spyserver_client_cli_options[] = {
        OPT_GROUP("SpyServer Client Input (spyserver-client)"),
        OPT_STRING(0, "spyserver-client-host", &s_spyserver_client_config.hostname, "Hostname or IP of the spyserver instance (Required).", NULL, 0, 0),
        OPT_INTEGER(0, "spyserver-client-port", &s_spyserver_client_config.port, "Port number of the spyserver instance (Required).", NULL, 0, 0),
        OPT_INTEGER(0, "spyserver-client-gain", &s_spyserver_client_config.gain, "Set manual gain. (Default: the gain set on the server. Ignored on " "servers without gain control)", NULL, 0, 0),
        OPT_STRING(0, "spyserver-client-sample-format", &s_spyserver_client_config.sample_format_str, "Select sample format {cu8|cs16|cs24|cf32}. Default is cu8.", NULL, 0, 0),
};
// clang-format on

static const struct argparse_option *
input_spyserver_client_get_cli_options(int *count) {
  *count = sizeof(input_spyserver_client_cli_options) /
           sizeof(input_spyserver_client_cli_options[0]);
  return input_spyserver_client_cli_options;
}

// --- Default Configuration ---
static void
input_spyserver_client_set_default_config(struct AppConfig *config) {
  config->input_sample_rate_hz = SPYSERVER_DEFAULT_SAMPLE_RATE_HZ;
  s_spyserver_client_config.hostname = NULL;
  s_spyserver_client_config.port = 0;
  s_spyserver_client_config.gain = -1;
  s_spyserver_client_config.gain_provided = false;
  s_spyserver_client_config.sample_format_str = "cu8";
}

// --- Function Prototypes ---
static void *input_spyserver_client_producer_thread(void *arg);
static void
input_spyserver_client_get_summary_info(const ModuleContext *context,
                                        SummaryInfo *info);
static bool input_spyserver_client_validate_options(AppContext *app);
static bool
input_spyserver_client_validate_generic_options(const AppConfig *config);

// --- Helper Functions for Protocol and Logic ---

typedef struct {
  SampleFormat internal_fmt;
  int spyserver_fmt;
} FormatMap;

static const FormatMap format_map[] = {
    {CU8, SPYSERVER_STREAM_FORMAT_UINT8},
    {CS16, SPYSERVER_STREAM_FORMAT_INT16},
    {CS24, SPYSERVER_STREAM_FORMAT_INT24},
    {CF32, SPYSERVER_STREAM_FORMAT_FLOAT},
};

static int get_spyserver_enum_from_internal_format(SampleFormat fmt) {
  for (size_t i = 0; i < sizeof(format_map) / sizeof(format_map[0]); i++) {
    if (format_map[i].internal_fmt == fmt) {
      return format_map[i].spyserver_fmt;
    }
  }
  return SPYSERVER_STREAM_FORMAT_INVALID;
}

static SampleFormat
get_internal_format_from_spyserver_enum(int spyserver_format) {
  for (size_t i = 0; i < sizeof(format_map) / sizeof(format_map[0]); i++) {
    if (format_map[i].spyserver_fmt == spyserver_format) {
      return format_map[i].internal_fmt;
    }
  }
  return FORMAT_UNKNOWN;
}

static bool send_setting(SpyServerClientContext *client, uint32_t setting,
                         uint32_t value) {
  unsigned char command_buffer[sizeof(SpyServerCommandHeader) +
                               sizeof(SpyServerSettingTarget)];

  SpyServerCommandHeader *header = (SpyServerCommandHeader *)command_buffer;
  header->CommandType = SPYSERVER_CMD_SET_SETTING;
  header->BodySize = sizeof(SpyServerSettingTarget);

  SpyServerSettingTarget *payload =
      (SpyServerSettingTarget *)(command_buffer +
                                 sizeof(SpyServerCommandHeader));
  payload->Setting = setting;
  payload->Value = value;

  return networking_send_all(client->net_context, command_buffer,
                             sizeof(command_buffer));
}

// --- Validation Function ---
static bool
input_spyserver_client_validate_generic_options(const AppConfig *config) {
  if (config->rf_freq_hz <= 0.0) {
    log_error("SpyServer Client input requires the --sdr-rf-freq option.");
    return false;
  }
  return true;
}

static bool input_spyserver_client_validate_options(AppContext *app) {
  AppConfig *config = app ? (AppConfig *)app->config : NULL;
  (void)config;
  if (s_spyserver_client_config.hostname == NULL) {
    log_error("Missing required argument: --spyserver-client-host <address>");
    return false;
  }
  if (s_spyserver_client_config.port == 0) {
    log_error("Missing required argument: --spyserver-client-port <number>");
    return false;
  }

  if (s_spyserver_client_config.gain != -1) {
    s_spyserver_client_config.gain_provided = true;
  }

  if (s_spyserver_client_config.sample_format_str != NULL) {
    if (strcasecmp(s_spyserver_client_config.sample_format_str, "cu8") != 0 &&
        strcasecmp(s_spyserver_client_config.sample_format_str, "cs16") != 0 &&
        strcasecmp(s_spyserver_client_config.sample_format_str, "cs24") != 0 &&
        strcasecmp(s_spyserver_client_config.sample_format_str, "cf32") != 0) {
      log_error("Invalid value for --spyserver-client-sample-format: '%s'. "
                "Must be one of {cu8|cs16|cs24|cf32}.",
                s_spyserver_client_config.sample_format_str);
      return false;
    }
  }
  return true;
}

static bool discard_network_bytes(NetworkingContext *net_context,
                                  size_t bytes_to_discard) {
  char discard_buffer[1024];
  while (bytes_to_discard > 0) {
    size_t to_read = (bytes_to_discard > sizeof(discard_buffer))
                         ? sizeof(discard_buffer)
                         : bytes_to_discard;
    if (!networking_recv_all(net_context, discard_buffer, to_read)) {
      return false;
    }
    bytes_to_discard -= to_read;
  }
  return true;
}

static bool input_spyserver_client_initialize(ModuleContext *context) {
  AppConfig *config = (AppConfig *)context->config;
  AppContext *app = context->app;

  SpyServerClientContext *client = (SpyServerClientContext *)mem_arena_alloc(
      &app->process_chain.setup_arena, sizeof(SpyServerClientContext), true);
  if (!client)
    return false;
  app->module.input_private_data = client;
  client->net_context = NULL;

  // Allocate receive scratch buffer
  client->rx_buffer_size = 16384; // 16KB sweet-spot for low-latency flow
  client->rx_buffer = (unsigned char *)mem_arena_alloc(
      &app->process_chain.setup_arena, client->rx_buffer_size, false);
  if (!client->rx_buffer)
    return false;

  client->net_context = networking_connect(s_spyserver_client_config.hostname,
                                           s_spyserver_client_config.port,
                                           &app->process_chain.setup_arena);
  if (!client->net_context) {
    return false;
  }

  log_info("Performing SpyServer protocol handshake...");

  char user_agent[128];
  snprintf(user_agent, sizeof(user_agent), "%s version %s", APP_NAME, GIT_HASH);

  size_t user_agent_length = strlen(user_agent);
  size_t payload_size = sizeof(uint32_t) + user_agent_length;

  unsigned char *payload_buffer = (unsigned char *)mem_arena_alloc(
      &app->process_chain.setup_arena, payload_size, false);
  if (!payload_buffer) {
    goto error_cleanup;
  }

  uint32_t protocol_version = SPYSERVER_PROTOCOL_VERSION;
  memcpy(payload_buffer, &protocol_version, sizeof(uint32_t));
  memcpy(payload_buffer + sizeof(uint32_t), user_agent, user_agent_length);

  SpyServerCommandHeader hello_header;
  hello_header.CommandType = SPYSERVER_CMD_HELLO;
  hello_header.BodySize = payload_size;

  bool send_ok =
      networking_send_all(client->net_context, &hello_header,
                          sizeof(hello_header)) &&
      networking_send_all(client->net_context, payload_buffer, payload_size);

  if (!send_ok) {
    goto error_cleanup;
  }

  SpyServerMessageHeader response_header;
  if (!networking_recv_all(client->net_context, &response_header,
                           sizeof(response_header))) {
    goto error_cleanup;
  }

  if (response_header.MessageType != SPYSERVER_MSG_TYPE_DEVICE_INFO) {
    log_error("Did not receive DeviceInfo after handshake. Server may have "
              "rejected the connection (MessageType=%u).",
              response_header.MessageType);
    goto error_cleanup;
  }
  if (response_header.BodySize < sizeof(SpyServerDeviceInfo)) {
    log_error("Received DeviceInfo with unexpected size (%u vs %zu).",
              response_header.BodySize, sizeof(SpyServerDeviceInfo));
    goto error_cleanup;
  }
  if (!networking_recv_all(client->net_context, &client->device_info,
                           sizeof(SpyServerDeviceInfo))) {
    goto error_cleanup;
  }
  size_t dev_extra_bytes =
      response_header.BodySize - sizeof(SpyServerDeviceInfo);
  if (dev_extra_bytes > 0) {
    if (!discard_network_bytes(client->net_context, dev_extra_bytes)) {
      goto error_cleanup;
    }
  }
  client->device_info_ok = true;

  log_info("Handshake complete. Waiting for client sync message...");
  bool got_sync = false;
  int max_ignored = 5;
  int ignored = 0;
  SpyServerClientSync sync_info;
  while (!got_sync && ignored < max_ignored) {
    if (!networking_recv_all(client->net_context, &response_header,
                             sizeof(response_header))) {
      goto error_cleanup;
    }
    if (response_header.MessageType == SPYSERVER_MSG_TYPE_CLIENT_SYNC) {
      if (response_header.BodySize < sizeof(SpyServerClientSync)) {
        log_error("Received ClientSync with unexpected size (%u vs %zu). "
                  "Protocol mismatch.",
                  response_header.BodySize, sizeof(SpyServerClientSync));
        goto error_cleanup;
      }
      if (!networking_recv_all(client->net_context, &sync_info,
                               sizeof(SpyServerClientSync))) {
        goto error_cleanup;
      }
      size_t sync_extra =
          response_header.BodySize - sizeof(SpyServerClientSync);
      if (sync_extra > 0) {
        if (!discard_network_bytes(client->net_context, sync_extra)) {
          goto error_cleanup;
        }
      }
      got_sync = true;
    } else {
      size_t extra = response_header.BodySize;
      if (extra > 0) {
        if (!discard_network_bytes(client->net_context, extra)) {
          goto error_cleanup;
        }
      }
      ignored++;
    }
  }
  if (!got_sync) {
    log_error("Did not receive ClientSync message.");
    goto error_cleanup;
  }

  if (sync_info.CanControl == 0) {
    log_error("Cannot control the remote device. Another client has control.");
    goto error_cleanup;
  }

  log_info("Client has control of the remote device. Negotiating stream "
           "parameters...");

  // Determine the format our client wants to request based on user args or
  // defaults.
  const SampleFormatInfo *req_fmt_info =
      get_format_info_by_name(s_spyserver_client_config.sample_format_str);
  SampleFormat requested_format =
      req_fmt_info ? req_fmt_info->format_enum : FORMAT_UNKNOWN;
  log_info("Client requesting sample format: %s",
           req_fmt_info ? req_fmt_info->description_str : "Unknown");

  // Assume our request will be honored unless the server says otherwise.
  SampleFormat final_format = requested_format;

  // Check if the server is forcing a specific format.
  uint32_t forced_format_enum = client->device_info.ForcedIQFormat;
  if (forced_format_enum != 0) {
    SampleFormat server_forced_format =
        get_internal_format_from_spyserver_enum(forced_format_enum);

    // Only warn and switch if the server's required format is valid and
    // DIFFERENT from what we were going to request.
    if (server_forced_format != FORMAT_UNKNOWN &&
        server_forced_format != requested_format) {
      log_warn(
          "Server requires the %s sample format. Switching...",
          get_format_info_by_enum(server_forced_format)
              ? get_format_info_by_enum(server_forced_format)->description_str
              : "Unknown");
      // Override our choice with the server's required format.
      final_format = server_forced_format;
    }
  }

  // Set the final, negotiated format for use by the rest of the application.
  client->active_format = final_format;
  app->module.input_format = final_format;
  app->module.input_bytes_per_iq_sample = get_bytes_per_iq_sample(final_format);

  uint32_t maximum_sample_rate = client->device_info.MaximumSampleRate;
  uint32_t minimum_decimation = client->device_info.MinimumIQDecimation;
  uint32_t decimation_stage_count = client->device_info.DecimationStageCount;
  if (maximum_sample_rate == 0 || decimation_stage_count >= 32 ||
      minimum_decimation > decimation_stage_count) {
    log_error("SpyServer reported invalid stream limits (max rate %u Hz, "
              "decimation %u..%u).",
              maximum_sample_rate, minimum_decimation, decimation_stage_count);
    goto error_cleanup;
  }
  double supported_rates[32];
  int num_supported_rates = 0;
  for (uint32_t decimation_stage = minimum_decimation;
       decimation_stage <= decimation_stage_count; decimation_stage++) {
    supported_rates[num_supported_rates++] =
        (double)maximum_sample_rate / (double)(1U << decimation_stage);
  }

  double user_rate = config->input_sample_rate_hz > 0
                         ? config->input_sample_rate_hz
                         : supported_rates[0];
  int best_rate_index = 0;
  double min_diff = fabs(supported_rates[0] - user_rate);
  for (int rate_index = 1; rate_index < num_supported_rates; rate_index++) {
    double diff = fabs(supported_rates[rate_index] - user_rate);
    if (diff < min_diff) {
      min_diff = diff;
      best_rate_index = rate_index;
    }
  }

  double actual_rate = supported_rates[best_rate_index];
  uint32_t dec_index_to_send = minimum_decimation + best_rate_index;
  if (min_diff < 1.0) {
    log_info("Using requested sample rate: %.15g Hz.", actual_rate);
  } else {
    log_info("Requested sample rate %.15g Hz. Using closest available rate: "
             "%.15g Hz.",
             user_rate, actual_rate);
  }

  config->input_sample_rate_hz = actual_rate;

  int format_to_request_int =
      get_spyserver_enum_from_internal_format(final_format);

  log_info("Configuring remote device...");
  if (!send_setting(client, SPYSERVER_SETTING_IQ_FREQUENCY,
                    (uint32_t)config->rf_freq_hz))
    goto error_cleanup;
  if (!send_setting(client, SPYSERVER_SETTING_IQ_DECIMATION, dec_index_to_send))
    goto error_cleanup;
  if (!send_setting(client, SPYSERVER_SETTING_IQ_FORMAT, format_to_request_int))
    goto error_cleanup;

  // Without --gain the server keeps its current gain, which the digital gain
  // below has to match.
  client->gain_index =
      (sync_info.Gain <= client->device_info.MaximumGainIndex) ? sync_info.Gain
                                                               : 0;

  if (s_spyserver_client_config.gain_provided) {
    // Strictly check the protocol: Does the device support a gain index range?
    if (client->device_info.MaximumGainIndex > 0) {
      uint32_t requested_gain = (uint32_t)s_spyserver_client_config.gain;

      // Fail outright if the user requests a gain value that does not exist
      if (requested_gain > client->device_info.MaximumGainIndex) {
        log_error("Requested gain value %u is out of range.", requested_gain);
        log_error("Valid gain range for this server is 0 to %u.",
                  client->device_info.MaximumGainIndex);

        goto error_cleanup;
      }

      if (!send_setting(client, SPYSERVER_SETTING_GAIN, requested_gain)) {
        goto error_cleanup;
      }

      // Store the successfully applied gain for the digital gain calculation
      // below
      client->gain_index = requested_gain;

    } else {
      // If the server simply doesn't support gain (e.g. Airspy HF+ or fixed
      // config), warn but proceed.
      log_warn(
          "Manual gain requested, but not supported by this server. Ignoring.");
      // gain_index remains 0
    }
  }

  float digital_gain_float = 0.0f;
  uint32_t device_type = client->device_info.DeviceType;

  if (device_type == SPYSERVER_DEV_AIRSPY_ONE) {
    // Airspy One specific formula requires the Gain Index we just
    // determined/validated
    digital_gain_float =
        (float)(client->device_info.MaximumGainIndex - client->gain_index) +
        ((float)dec_index_to_send * 3.01f);
  } else {
    // Airspy HF+, RTL-SDR, and others do NOT use the Gain Index in this
    // calculation
    digital_gain_float = (float)dec_index_to_send * 3.01f;
  }

  if (!send_setting(client, SPYSERVER_SETTING_IQ_DIGITAL_GAIN,
                    (uint32_t)digital_gain_float))
    goto error_cleanup;

  if (!send_setting(client, SPYSERVER_SETTING_STREAMING_MODE,
                    SPYSERVER_STREAM_MODE_IQ_ONLY))
    goto error_cleanup;

  // Dynamic Ring Buffer Sizing
  double bytes_per_sec =
      (double)actual_rate * (double)app->module.input_bytes_per_iq_sample;

  // Calculate total capacity based on the pre-buffer target and the headroom
  // factor. e.g. 2.5s * 4.0 = 10.0s of total capacity.
  size_t desired_buffer_size =
      (size_t)(bytes_per_sec * SPYSERVER_PREBUFFER_TARGET_SECONDS *
               SPYSERVER_BUFFER_HEADROOM_FACTOR);

  // Sanity Clamp: Minimum 1MB
  if (desired_buffer_size < SPYSERVER_RING_BUFFER_MIN_BYTES)
    desired_buffer_size = SPYSERVER_RING_BUFFER_MIN_BYTES;

  // Hard Ceiling: Never exceed the absolute max defined in constants.h
  if (desired_buffer_size > SPYSERVER_MAX_BUFFER_BYTES)
    desired_buffer_size = SPYSERVER_MAX_BUFFER_BYTES;

  log_info("SpyServer Ring Buffer: Allocating %zu bytes (%.2f sec capacity) "
           "for %.2f sec pre-buffer target.",
           desired_buffer_size, (double)desired_buffer_size / bytes_per_sec,
           SPYSERVER_PREBUFFER_TARGET_SECONDS);

  client->stream_buffer =
      ring_buffer_create(desired_buffer_size, &app->process_chain.setup_arena);
  if (!client->stream_buffer) {
    goto error_cleanup;
  }

  // Expose the internal network buffer to the process_chain so that the
  // centralized process_chain_thread_chunker can dequeue from it and perform
  // the CF32 conversion.
  app->process_chain.input_ring_buffer = client->stream_buffer;

  return true;

error_cleanup:
  if (client && client->net_context) {
    networking_disconnect(client->net_context);
    client->net_context = NULL;
  }
  return false;
}

static inline bool
spyserver_should_report_error(const NetworkingContext *net_ctx) {
  if (is_shutdown_requested())
    return false;
  NetworkingState state = networking_get_state(net_ctx);
  return (state != NETWORKING_STATE_CLOSING &&
          state != NETWORKING_STATE_CLOSED);
}

static void *input_spyserver_client_producer_thread(void *arg) {
  ModuleContext *context = (ModuleContext *)arg;
  AppContext *app = context->app;
  SpyServerClientContext *client =
      (SpyServerClientContext *)app->module.input_private_data;

  while (!is_shutdown_requested()) {
    SpyServerMessageHeader header;

    // Block waiting for a protocol header
    if (!networking_recv_all(client->net_context, &header, sizeof(header))) {
      if (spyserver_should_report_error(client->net_context)) {
        request_forceful_shutdown(
            "Connection to spyserver lost (header recv failed).", app);
      }
      break;
    }

    input_update_heartbeat(app);

    uint32_t msg_type = header.MessageType & 0xFFFF;
    uint32_t body_size = header.BodySize;

    // Is this an I/Q data packet?
    bool is_iq_data = (msg_type >= SPYSERVER_MSG_TYPE_UINT8_IQ &&
                       msg_type <= SPYSERVER_MSG_TYPE_FLOAT_IQ);

    if (is_iq_data && body_size > 0) {
      size_t bytes_remaining = body_size;
      size_t bpp = get_bytes_per_iq_sample(client->active_format);
      if (bpp == 0)
        bpp = 1;

      while (bytes_remaining > 0 && !is_shutdown_requested()) {
        // Determine how much to read in this chunk (limited by scratch buffer
        // size)
        size_t chunk_size = (bytes_remaining > client->rx_buffer_size)
                                ? client->rx_buffer_size
                                : bytes_remaining;

        // Align read size to sample boundary
        size_t aligned_read = (chunk_size / bpp) * bpp;

        if (aligned_read == 0) {
          // We have fewer bytes left than a single sample requires (e.g. 1 byte
          // left for 2-byte format). We MUST consume these from the socket or
          // the next header read will be desynchronized. We use bytes_remaining
          // here because aligned_read is 0.
          if (!networking_recv_all(client->net_context, client->rx_buffer,
                                   bytes_remaining)) {
            if (spyserver_should_report_error(client->net_context))
              request_forceful_shutdown("Connection lost draining leftovers.",
                                        app);
            goto end_loop;
          }
          input_update_heartbeat(app);
          // Discard them (do nothing with rx_buffer) and exit inner loop
          bytes_remaining = 0;
          break;
        }

        // 1. Read Payload Chunk from Network
        if (!networking_recv_all(client->net_context, client->rx_buffer,
                                 aligned_read)) {
          if (spyserver_should_report_error(client->net_context))
            request_forceful_shutdown("Connection lost reading payload.", app);
          goto end_loop;
        }

        input_update_heartbeat(app);

        // 2. Wrap and Write to Ring Buffer
        uint32_t samples_in_chunk = (uint32_t)(aligned_read / bpp);
        PacketWriteResult write_res = packet_serializer_write_packet(
            client->stream_buffer, samples_in_chunk, client->rx_buffer,
            client->active_format, context->config->input_sample_rate_hz);

        if (write_res == PACKET_WRITE_INACTIVE) {
          goto end_loop;
        } else if (write_res == PACKET_WRITE_DROPPED) {
          static double last_drop_log_time = 0.0;
          static size_t accumulated_drops = 0;

          accumulated_drops += samples_in_chunk;
          double current_time = platform_get_time();

          if (current_time - last_drop_log_time >=
              CONSOLE_UPDATE_INTERVAL_SEC) {
            log_warn("SpyServer: Ring buffer full! Dropped %zu samples.",
                     accumulated_drops);
            accumulated_drops = 0;
            last_drop_log_time = current_time;
          }
        }

        bytes_remaining -= aligned_read;
      }
    } else {
      // --- METADATA / INFO / SYNC ---
      // We discard these packets to prevent them from entering the processing
      // process_chain.
      if (body_size > 0) {
        if (!discard_network_bytes(client->net_context, body_size)) {
          if (spyserver_should_report_error(client->net_context))
            request_forceful_shutdown("Connection lost discarding packet.",
                                      app);
          goto end_loop;
        }
        input_update_heartbeat(app);
      }
    }
  }

end_loop:;
  if (client->net_context &&
      networking_get_state(client->net_context) == NETWORKING_STATE_CONNECTED) {
    send_setting(client, SPYSERVER_SETTING_STREAMING_ENABLED, 0);
  }
  ring_buffer_drain(client->stream_buffer);
  log_debug("SpyServer producer thread is exiting.");
  return NULL;
}

static bool
input_spyserver_client_start_background_threads(ModuleContext *context,
                                                ThreadManager *manager) {
  AppContext *app = context->app;
  SpyServerClientContext *client =
      (SpyServerClientContext *)app->module.input_private_data;
  if (!client || !client->stream_buffer) {
    return false;
  }

  // Start stream!
  if (!send_setting(client, SPYSERVER_SETTING_STREAMING_ENABLED, 1)) {
    return false;
  }

  if (!thread_manager_spawn(manager, "spyserver_rx", PRIORITY_REALTIME,
                            input_spyserver_client_producer_thread, context)) {
    return false;
  }

  size_t bytes_per_sec = (size_t)context->config->input_sample_rate_hz *
                         get_bytes_per_iq_sample(client->active_format);
  size_t desired_buffer_size = ring_buffer_get_capacity(client->stream_buffer);
  size_t high_water_mark =
      (size_t)(bytes_per_sec * SPYSERVER_PREBUFFER_TARGET_SECONDS);
  size_t max_safe_mark =
      (size_t)(desired_buffer_size * SPYSERVER_PREBUFFER_MAX_FILL_RATIO);
  if (high_water_mark > max_safe_mark)
    high_water_mark = max_safe_mark;
  if (high_water_mark < SPYSERVER_PREBUFFER_MIN_BYTES)
    high_water_mark = SPYSERVER_PREBUFFER_MIN_BYTES;

  log_info("Pre-buffering SpyServer data...");
  while (!is_shutdown_requested() &&
         ring_buffer_get_size(client->stream_buffer) < high_water_mark) {
    if (input_has_error(app))
      break;
    if (wait_event_wait_timeout(app->process_chain.shutdown_event, 100) !=
        WAIT_EVENT_RESULT_TIMEOUT) {
      break;
    }
  }

  if (is_shutdown_requested() || input_has_error(app)) {
    log_warn("Shutdown requested during pre-buffering phase.");
  } else {
    log_info("Pre-buffering complete.");
  }

  return true;
}

static void *
input_spyserver_client_push_samples_to_queue(ModuleContext *context,
                                             QueueSamples queue_samples,
                                             void *process_chain_context) {
  (void)queue_samples;
  (void)process_chain_context;
  AppContext *app = context->app;

  // The process_chain_thread_chunker in process_chain_io.c handles pulling
  // chunks from input_ring_buffer and performing the CF32 conversion. The
  // producer thread writes directly to input_ring_buffer in the background.
  // This function waits on shutdown_event to keep the input module running
  // until shutdown.
  if (app->process_chain.shutdown_event) {
    wait_event_wait(app->process_chain.shutdown_event);
  }

  if (!is_shutdown_requested()) {
    request_shutdown();
  }

  log_debug("SpyServer Client stream thread is exiting.");
  return NULL;
}

static void
input_spyserver_client_stop_sample_queue_push(ModuleContext *context) {
  AppContext *app = context->app;
  if (app->module.input_private_data) {
    SpyServerClientContext *client =
        (SpyServerClientContext *)app->module.input_private_data;
    if (client->stream_buffer) {
      ring_buffer_shutdown(client->stream_buffer);
    }
    // Wake the receive thread if it is blocked waiting for the server
    networking_shutdown(client->net_context);
  }
}

static void input_spyserver_client_cleanup(ModuleContext *context) {
  AppContext *app = context->app;
  if (app->module.input_private_data) {
    SpyServerClientContext *client =
        (SpyServerClientContext *)app->module.input_private_data;
    if (app->process_chain.input_ring_buffer) {
      ring_buffer_destroy(app->process_chain.input_ring_buffer);
      app->process_chain.input_ring_buffer = NULL;
    }
    client->stream_buffer = NULL;
    if (client->net_context) {
      networking_disconnect(client->net_context);
      client->net_context = NULL;
    }
    // rx_buffer is in arena, no free needed
  }
}

static void
input_spyserver_client_get_summary_info(const ModuleContext *context,
                                        SummaryInfo *info) {
  const SpyServerClientContext *client =
      (const SpyServerClientContext *)context->app->module.input_private_data;
  const AppConfig *config = context->config;
  const AppContext *app = context->app;
  char server_addr[256];
  snprintf(server_addr, sizeof(server_addr), "%s:%d",
           s_spyserver_client_config.hostname, s_spyserver_client_config.port);
  utility_add_summary_item(info, "Input Source", "SpyServer Client");
  utility_add_summary_item(info, "Server Address", "%s", server_addr);

  if (client && client->device_info_ok) {
    const char *dev_type_str = "Unknown";
    switch (client->device_info.DeviceType) {
    case SPYSERVER_DEV_AIRSPY_ONE:
      dev_type_str = "Airspy One";
      break;
    case SPYSERVER_DEV_AIRSPY_HF:
      dev_type_str = "Airspy HF+";
      break;
    case SPYSERVER_DEV_RTLSDR:
      dev_type_str = "RTL-SDR";
      break;
    }
    char dev_info_str[128];
    snprintf(dev_info_str, sizeof(dev_info_str), "%s (S/N: %08X)", dev_type_str,
             client->device_info.DeviceSerial);
    utility_add_summary_item(info, "Remote Device", "%s", dev_info_str);
    utility_add_summary_item(
        info, "Input Format", "%s",
        get_format_info_by_enum(app->module.input_format)
            ? get_format_info_by_enum(app->module.input_format)->description_str
            : "Unknown");
    utility_add_summary_item(info, "Input Sample Rate", "%.15g Hz",
                             config->input_sample_rate_hz);

    if (client->device_info.MaximumGainIndex == 0) {
      utility_add_summary_item(info, "Gain", "Not Adjustable");
    } else {
      utility_add_summary_item(
          info, "Gain", "%u (%s)", client->gain_index,
          s_spyserver_client_config.gain_provided ? "Manual" : "Set on Server");
    }
  }
}

// --- The InputModuleInterface V-Table ---
static InputModuleInterface s_input_spyserver_client_api = {
    .initialize = input_spyserver_client_initialize,
    .start_background_threads = input_spyserver_client_start_background_threads,
    .push_samples_to_queue = input_spyserver_client_push_samples_to_queue,
    .stop_sample_queue_push = input_spyserver_client_stop_sample_queue_push,
    .cleanup = input_spyserver_client_cleanup,
    .get_summary_info = input_spyserver_client_get_summary_info,
    .validate_options = input_spyserver_client_validate_options,
    .validate_generic_options = input_spyserver_client_validate_generic_options,
    .pre_stream_iq_correction = NULL,
};

// --- Auto-Registration ---
static void __attribute__((constructor)) register_module(void) {
  Module m = {
      .name = "spyserver-client",
      .type = MODULE_TYPE_INPUT,
      .default_filter_attenuation_db = 0.0f,
      .api = (void *)&s_input_spyserver_client_api,
      .process_chain_mode = PROCESS_CHAIN_MODE_ASYNCHRONOUS_PUSH,
      .set_default_config = input_spyserver_client_set_default_config,
      .get_cli_options = input_spyserver_client_get_cli_options,
      .requires_input_path = false,
      .requires_output_path = false,
      .default_demod_audio_buffer_size = SPYSERVER_DEMOD_AUDIO_BUFFER_SIZE,
  };
  module_registry_add(&m);
}
