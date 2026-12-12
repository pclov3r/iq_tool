/**
 * @file input/wav.c
 * @brief Input source module for WAV and RF64 audio/recording files.
 */

#include "app_context.h"
#include "argparse.h"
#include "config/constants.h"

#include "log.h"
#include "mem_arena.h"
#include "module_registry.h"
#include "platform.h"
#include "queue.h"
#include "ring_buffer.h"
#include "sample_format_table.h"
#include "signal_handler.h"
#include "utilities.h"
#include <ctype.h>
#include <errno.h>
#include <expat.h>
#include <limits.h>
#include <math.h>
#include <pthread.h>
#include "sndfile_win32_wrappers.h"
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "dsp/iq_correction.h"

// --- Default Configuration ---
#define WAV_DEMOD_AUDIO_BUFFER_SIZE (128 * 1024)

#define SDRC_AUXI_CHUNK_ID_STR "auxi"
#define MAX_METADATA_CHUNK_SIZE (1024 * 1024)

// --- Struct to Define Split File Naming Suffixes ---
typedef struct {
  const char *detect_suffix; // Suffix pattern to detect (e.g., "_001.wav")
  const char *
      format_template; // Template to reconstruct the name (e.g., "%s_%0*d.wav")
  char separator;      // Separator character ('_', '.', etc.)
  int default_width;   // Hardcoded digit padding width (e.g., 3)
} SplitPattern;

static const SplitPattern g_split_patterns[] = {
    {"_%d.wav", "%s_%0*d.wav", '_',
     3}, // capture_001.wav   (SDR Console, SDRuno, HDSDR, SDR#)
    {" %d.wav", "%s %0*d.wav", ' ',
     3}, // "capture 001.wav" (SDR Console space-separated)
    {".%d.wav", "%s.%0*d.wav", '.',
     3}, // capture.001.wav   (Alternative SDR# / Linux scripts)
    {"-%d.wav", "%s-%0*d.wav", '-', 3}, // capture-001.wav   (HDSDR / Winrad)
};
static const int g_num_patterns =
    sizeof(g_split_patterns) / sizeof(g_split_patterns[0]);

#pragma pack(push, 1)
typedef struct {
  uint16_t wYear;
  uint16_t wMonth;
  uint16_t wDayOfWeek;
  uint16_t wDay;
  uint16_t wHour;
  uint16_t wMinute;
  uint16_t wSecond;
  uint16_t wMilliseconds;
} SdrUnoSystemTime;
#pragma pack(pop)

typedef enum {
  SDR_SOFTWARE_UNKNOWN,
  SDR_CONSOLE,
  SDR_SHARP,
  SDR_UNO,
  SDR_CONNECT,
} SdrSoftwareType;

typedef struct SdrMetadata {
  SdrSoftwareType source_software;
  char software_name[64];
  char software_version[64];
  char radio_model[128];
  bool software_name_present;
  bool software_version_present;
  bool radio_model_present;
  double center_freq_hz;
  bool center_freq_hz_present;
  time_t timestamp_unix;
  char timestamp_str[64];
  bool timestamp_unix_present;
  bool timestamp_str_present;
} SdrMetadata;

typedef enum {
  ATTR_TYPE_STRING,
  ATTR_TYPE_DOUBLE,
  ATTR_TYPE_TIME_T_SECONDS,
  ATTR_TYPE_TIME_T_STRING
} AttrType;

typedef struct {
  const char *name;
  AttrType type;
  size_t offset;
  size_t present_flag_offset;
  size_t buffer_size;
} AttributeParser;

// Private data structure for the WAV input module
typedef struct {
  SNDFILE *infile;
  SF_INFO sfinfo;
  SdrMetadata sdr_metadata;
  bool sdr_metadata_present;

  // --- Split-File State ---
  bool split_enabled;
  char **file_list;       // Array of file path strings allocated from Arena
  int total_files;        // Total number of files found in sequence
  int current_file_index; // Index of the currently open file in file_list
  bool repeat_enabled;    // Loop state
} WavInputContext;

// --- Expat XML Metadata Handlers (Unmodified) ---

static void XMLCALL expat_start_element_handler(void *userData,
                                                const XML_Char *name,
                                                const XML_Char **atts);
static bool _parse_auxi_xml_expat(const unsigned char *chunk_data,
                                  sf_count_t chunk_size, SdrMetadata *metadata);
static bool _parse_binary_auxi_data(const unsigned char *chunk_data,
                                    sf_count_t chunk_size,
                                    SdrMetadata *metadata);
static void init_sdr_metadata(SdrMetadata *metadata);
static bool parse_sdr_metadata_chunks(SNDFILE *infile, const SF_INFO *sfinfo,
                                      SdrMetadata *metadata,
                                      MemoryArena *arena);
static bool parse_sdr_metadata_from_filename(const char *base_filename,
                                             SdrMetadata *metadata);

static bool is_supported_wav_container(int sf_format) {
  int major_type = sf_format & SF_FORMAT_TYPEMASK;
  int endianness = sf_format & SF_FORMAT_ENDMASK;

  if (major_type != SF_FORMAT_WAV && major_type != SF_FORMAT_WAVEX &&
      major_type != SF_FORMAT_RF64) {
    return false;
  }

  // input_wav_read_chunk() uses sf_read_raw() and expects little-endian PCM
  // data, so reject big-endian RIFX WAV files.
  if (endianness == SF_ENDIAN_BIG) {
    return false;
  }

  return true;
}

static const char *get_sf_major_format_name(int sf_format) {
  SF_FORMAT_INFO format_info;
  memset(&format_info, 0, sizeof(format_info));
  format_info.format = sf_format & SF_FORMAT_TYPEMASK;
  if (sf_command(NULL, SFC_GET_FORMAT_INFO, &format_info,
                 sizeof(format_info)) == 0 &&
      format_info.name) {
    return format_info.name;
  }
  return "Unknown";
}

static const char *sdr_software_type_to_string(SdrSoftwareType type) {
  switch (type) {
  case SDR_SOFTWARE_UNKNOWN:
    return "Unknown";
  case SDR_CONSOLE:
    return "SDR Console";
  case SDR_SHARP:
    return "SDR#";
  case SDR_UNO:
    return "SDRuno";
  case SDR_CONNECT:
    return "SDRconnect";
  default:
    return "Invalid Type";
  }
}

#ifndef HAVE_STRCASESTR
static char *strcasestr(const char *haystack, const char *needle) {
  if (!needle || !*needle)
    return (char *)haystack;
  while (*haystack) {
    const char *h = haystack;
    const char *n = needle;
    while (*h && *n &&
           (tolower((unsigned char)*h) == tolower((unsigned char)*n))) {
      h++;
      n++;
    }
    if (!*n)
      return (char *)haystack;
    haystack++;
  }
  return NULL;
}
#endif

static void init_sdr_metadata(SdrMetadata *metadata) {
  if (!metadata)
    return;
  memset(metadata, 0, sizeof(SdrMetadata));
  metadata->source_software = SDR_SOFTWARE_UNKNOWN;
}

static bool process_specific_chunk(SNDFILE *infile, SdrMetadata *metadata,
                                   const char *chunk_id_str,
                                   MemoryArena *arena) {
  SF_CHUNK_ITERATOR *iterator = NULL;
  SF_CHUNK_INFO chunk_info_filter, chunk_info_query;
  unsigned char *chunk_data_buffer = NULL;
  bool parsed_successfully = false;

  memset(&chunk_info_filter, 0, sizeof(SF_CHUNK_INFO));
  strncpy(chunk_info_filter.id, chunk_id_str, sizeof(chunk_info_filter.id) - 1);
  chunk_info_filter.id[sizeof(chunk_info_filter.id) - 1] = '\0';

  iterator = sf_get_chunk_iterator(infile, &chunk_info_filter);
  if (!iterator)
    return false;

  memset(&chunk_info_query, 0, sizeof(SF_CHUNK_INFO));
  if (sf_get_chunk_size(iterator, &chunk_info_query) != SF_ERR_NO_ERROR)
    return false;
  if (chunk_info_query.datalen == 0 ||
      chunk_info_query.datalen > MAX_METADATA_CHUNK_SIZE)
    return false;

  chunk_data_buffer =
      (unsigned char *)mem_arena_alloc(arena, chunk_info_query.datalen, false);
  if (!chunk_data_buffer) {
    return false;
  }

  chunk_info_query.data = chunk_data_buffer;
  if (sf_get_chunk_data(iterator, &chunk_info_query) != SF_ERR_NO_ERROR) {
    return false;
  }

  if (strcmp(chunk_id_str, SDRC_AUXI_CHUNK_ID_STR) == 0) {
    if (!_parse_auxi_xml_expat(chunk_data_buffer, chunk_info_query.datalen,
                               metadata)) {
      parsed_successfully = _parse_binary_auxi_data(
          chunk_data_buffer, chunk_info_query.datalen, metadata);
    } else {
      parsed_successfully = true;
    }
  }

  return parsed_successfully;
}

static bool parse_sdr_metadata_chunks(SNDFILE *infile, const SF_INFO *sfinfo,
                                      SdrMetadata *metadata,
                                      MemoryArena *arena) {
  if (!infile || !sfinfo || !metadata)
    return false;
  (void)sfinfo;
  return process_specific_chunk(infile, metadata, SDRC_AUXI_CHUNK_ID_STR,
                                arena);
}

static bool parse_sdr_metadata_from_filename(const char *base_filename,
                                             SdrMetadata *metadata) {
  if (!base_filename || !metadata)
    return false;
  bool parsed_something_new = false;
  bool inferred_sdrsharp = false;

  if (!metadata->center_freq_hz_present) {
    const char *hz_ptr = strcasestr(base_filename, "Hz");
    if (hz_ptr) {
      const char *start_ptr = base_filename;
      const char *underscore_ptr = NULL;
      const char *temp_ptr = start_ptr;
      while ((temp_ptr = strchr(temp_ptr, '_')) != NULL && temp_ptr < hz_ptr) {
        underscore_ptr = temp_ptr;
        temp_ptr++;
      }
      if (underscore_ptr && underscore_ptr + 1 < hz_ptr) {
        char freq_str[32];
        size_t num_length = hz_ptr - (underscore_ptr + 1);
        if (num_length < sizeof(freq_str) && num_length > 0) {
          strncpy(freq_str, underscore_ptr + 1, num_length);
          freq_str[num_length] = '\0';
          char *endptr;
          double freq_hz = strtod(freq_str, &endptr);
          if (*endptr == '\0' && isfinite(freq_hz) && freq_hz > 0) {
            metadata->center_freq_hz = freq_hz;
            metadata->center_freq_hz_present = true;
            parsed_something_new = true;
            inferred_sdrsharp = true;
          }
        }
      }
    }
  }

  if (!metadata->timestamp_unix_present) {
    const char *match_start = strstr(base_filename, "_");
    while (match_start) {
      int year, month, day, hour, min, sec;
      if (strlen(match_start) >= 17 && match_start[9] == '_' &&
          match_start[16] == 'Z' &&
          sscanf(match_start, "_%4d%2d%2d_%2d%2d%2dZ", &year, &month, &day,
                 &hour, &min, &sec) == 6) {
        struct tm t = {0};
        t.tm_year = year - 1900;
        t.tm_mon = month - 1;
        t.tm_mday = day;
        t.tm_hour = hour;
        t.tm_min = min;
        t.tm_sec = sec;
        time_t timestamp = platform_timegm(&t);
        if (timestamp != (time_t)-1) {
          metadata->timestamp_unix = timestamp;
          metadata->timestamp_unix_present = true;
          if (!metadata->timestamp_str_present) {
            snprintf(metadata->timestamp_str, sizeof(metadata->timestamp_str),
                     "%04d-%02d-%02d %02d:%02d:%02d UTC", year, month, day,
                     hour, min, sec);
            metadata->timestamp_str_present = true;
          }
          parsed_something_new = true;
          inferred_sdrsharp = true;
          break;
        }
      }
      match_start = strstr(match_start + 1, "_");
    }
  }

  if (metadata->source_software == SDR_SOFTWARE_UNKNOWN) {
    if (inferred_sdrsharp) {
      metadata->source_software = SDR_SHARP;
    } else if (strncmp(base_filename, "SDRuno_", 7) == 0) {
      metadata->source_software = SDR_UNO;
    } else if (strncmp(base_filename, "SDRconnect_", 11) == 0) {
      metadata->source_software = SDR_CONNECT;
    }
    if (metadata->source_software != SDR_SOFTWARE_UNKNOWN &&
        !metadata->software_name_present) {
      snprintf(metadata->software_name, sizeof(metadata->software_name), "%s",
               sdr_software_type_to_string(metadata->source_software));
      metadata->software_name_present = true;
      parsed_something_new = true;
    }
  }

  return parsed_something_new;
}

static bool _parse_binary_auxi_data(const unsigned char *chunk_data,
                                    sf_count_t chunk_size,
                                    SdrMetadata *metadata) {
  const size_t min_req_size = sizeof(SdrUnoSystemTime) + 16 + 4;
  if (!chunk_data || !metadata || chunk_size < (sf_count_t)min_req_size) {
    return false;
  }
  bool time_parsed = false;
  bool freq_parsed = false;

  SdrUnoSystemTime st;
  memcpy(&st, chunk_data, sizeof(SdrUnoSystemTime));
  struct tm t = {0};
  t.tm_year = st.wYear - 1900;
  t.tm_mon = st.wMonth - 1;
  t.tm_mday = st.wDay;
  t.tm_hour = st.wHour;
  t.tm_min = st.wMinute;
  t.tm_sec = st.wSecond;
  time_t timestamp = platform_timegm(&t);
  if (timestamp != (time_t)-1 && !metadata->timestamp_unix_present) {
    metadata->timestamp_unix = timestamp;
    metadata->timestamp_unix_present = true;
    time_parsed = true;
    if (!metadata->timestamp_str_present) {
      snprintf(metadata->timestamp_str, sizeof(metadata->timestamp_str),
               "%04u-%02u-%02u %02u:%02u:%02u UTC", st.wYear, st.wMonth,
               st.wDay, st.wHour, st.wMinute, st.wSecond);
      metadata->timestamp_str_present = true;
    }
  }

  uint32_t freq_hz_int;
  memcpy(&freq_hz_int, chunk_data + 32, sizeof(uint32_t));
  if (freq_hz_int > 0 && !metadata->center_freq_hz_present) {
    metadata->center_freq_hz = (double)freq_hz_int;
    metadata->center_freq_hz_present = true;
    freq_parsed = true;
  }

  return time_parsed || freq_parsed;
}

static const AttributeParser attribute_parsers[] = {
    {"SoftwareName", ATTR_TYPE_STRING, offsetof(SdrMetadata, software_name),
     offsetof(SdrMetadata, software_name_present),
     sizeof(((SdrMetadata *)0)->software_name)},
    {"SoftwareVersion", ATTR_TYPE_STRING,
     offsetof(SdrMetadata, software_version),
     offsetof(SdrMetadata, software_version_present),
     sizeof(((SdrMetadata *)0)->software_version)},
    {"RadioModel", ATTR_TYPE_STRING, offsetof(SdrMetadata, radio_model),
     offsetof(SdrMetadata, radio_model_present),
     sizeof(((SdrMetadata *)0)->radio_model)},
    {"RadioCenterFreq", ATTR_TYPE_DOUBLE, offsetof(SdrMetadata, center_freq_hz),
     offsetof(SdrMetadata, center_freq_hz_present), 0},
    {"UTCSeconds", ATTR_TYPE_TIME_T_SECONDS,
     offsetof(SdrMetadata, timestamp_unix),
     offsetof(SdrMetadata, timestamp_unix_present), 0},
    {"CurrentTimeUTC", ATTR_TYPE_TIME_T_STRING,
     offsetof(SdrMetadata, timestamp_str),
     offsetof(SdrMetadata, timestamp_str_present),
     sizeof(((SdrMetadata *)0)->timestamp_str)}};
static const size_t num_attribute_parsers =
    sizeof(attribute_parsers) / sizeof(attribute_parsers[0]);

static void XMLCALL expat_start_element_handler(void *userData,
                                                const XML_Char *name,
                                                const XML_Char **atts) {
  SdrMetadata *metadata = (SdrMetadata *)userData;
  if (strcmp(name, "Definition") != 0)
    return;

  for (int i = 0; atts[i] != NULL; i += 2) {
    const char *attr_name = atts[i];
    const char *attr_value = atts[i + 1];
    for (size_t j = 0; j < num_attribute_parsers; ++j) {
      if (strcmp(attr_name, attribute_parsers[j].name) == 0) {
        const AttributeParser *parser = &attribute_parsers[j];
        char *data_ptr = (char *)metadata + parser->offset;
        bool *present_flag_ptr =
            (bool *)((char *)metadata + parser->present_flag_offset);
        errno = 0;
        switch (parser->type) {
        case ATTR_TYPE_STRING:
          if (strlen(attr_value) >= parser->buffer_size) {
            log_warn("Metadata contains overly long string for attribute '%s'. "
                     "Truncating.",
                     attr_name);
          }
          snprintf(data_ptr, parser->buffer_size, "%s", attr_value);
          *present_flag_ptr = true;
          break;
        case ATTR_TYPE_DOUBLE: {
          char *endptr;
          double d = strtod(attr_value, &endptr);
          if (errno == 0 && *endptr == '\0' && isfinite(d)) {
            *(double *)data_ptr = d;
            *present_flag_ptr = true;
          }
        } break;
        case ATTR_TYPE_TIME_T_SECONDS:
          if (!metadata->timestamp_unix_present) {
            char *endptr;
            long long ts_ll = strtoll(attr_value, &endptr, 10);
            if (errno == 0 && *endptr == '\0') {
              *(time_t *)data_ptr = (time_t)ts_ll;
              *present_flag_ptr = true;
            }
          }
          break;
        case ATTR_TYPE_TIME_T_STRING:
          snprintf(data_ptr, parser->buffer_size, "%s", attr_value);
          *present_flag_ptr = true;
          struct tm t = {0};
          int year, month, day, hour, min, sec;
          if (sscanf(attr_value, "%d-%d-%d %d:%d:%d", &day, &month, &year,
                     &hour, &min, &sec) == 6) {
            t.tm_year = year - 1900;
            t.tm_mon = month - 1;
            t.tm_mday = day;
            t.tm_hour = hour;
            t.tm_min = min;
            t.tm_sec = sec;
            time_t timestamp = platform_timegm(&t);
            if (timestamp != (time_t)-1) {
              metadata->timestamp_unix = timestamp;
              metadata->timestamp_unix_present = true;
            }
          }
          break;
        }
        break;
      }
    }
  }
}

static bool _parse_auxi_xml_expat(const unsigned char *chunk_data,
                                  sf_count_t chunk_size,
                                  SdrMetadata *metadata) {
  if (!chunk_data || chunk_size <= 0 || !metadata)
    return false;
  XML_Parser parser = XML_ParserCreate(NULL);
  if (!parser)
    return false;

  XML_SetUserData(parser, metadata);
  XML_SetElementHandler(parser, expat_start_element_handler, NULL);
  XML_Parse(parser, (const char *)chunk_data, chunk_size, 1);

  bool any_data_parsed =
      metadata->software_name_present || metadata->radio_model_present ||
      metadata->center_freq_hz_present || metadata->timestamp_unix_present;

  XML_ParserFree(parser);

  if (any_data_parsed && metadata->software_name_present) {
    if (strstr(metadata->software_name, "SDR Console") != NULL) {
      metadata->source_software = SDR_CONSOLE;
    }
  }
  return any_data_parsed;
}

static struct {
  double center_target_hz_arg;
  bool wav_read_split; // Locally scoped boolean, bypassing any global
                       // app_context edits
  bool wav_repeat;     // Locally scoped boolean
} s_wav_config = {
    .center_target_hz_arg = 0.0, .wav_read_split = false, .wav_repeat = false};

static bool _probe_split_sequence(WavInputContext *wav_input,
                                  const AppConfig *config, AppContext *app,
                                  MemoryArena *arena) {
  const char *filename = config->input_module.resolved_path;
  if (!filename) {
    return true;
  }

  const SplitPattern *matched_pattern = NULL;
  int starting_index = -1;
  size_t suffix_start_position = 0;
  int digit_width = 3; // Fallback default

  // Locate the extension dot (.wav) and ensure at least 1 character precedes it
  const char *extension_dot = strrchr(filename, '.');
  if (!extension_dot || extension_dot == filename ||
      strcasecmp(extension_dot, ".wav") != 0) {
    return true;
  }

  // Walk backward from the dot to count consecutive digits
  const char *digit_cursor = extension_dot - 1;
  while (digit_cursor > filename && isdigit((unsigned char)*digit_cursor)) {
    digit_cursor--;
  }

  // digit_cursor now points to the separator character (e.g. '_', '-', '.', or
  // ' ')
  char separator_char = *digit_cursor;
  digit_width = (int)(extension_dot - (digit_cursor + 1));

  // Verify if we found a valid separator and at least 1 digit
  if (digit_width > 0 && digit_width <= 9 &&
      (separator_char == '_' || separator_char == '-' ||
       separator_char == '.' || separator_char == ' ')) {
    // Parse starting index directly from the isolated digits
    starting_index = atoi(digit_cursor + 1);
    suffix_start_position = (size_t)(digit_cursor - filename);

    // Match against our pattern table
    for (int pattern_index = 0; pattern_index < g_num_patterns;
         pattern_index++) {
      if (g_split_patterns[pattern_index].separator == separator_char) {
        matched_pattern = &g_split_patterns[pattern_index];
        break;
      }
    }
  }

  if (!matched_pattern) {
    log_warn("No split-WAV pattern matched or files found. Running in "
             "single-file mode.");
    wav_input->split_enabled = false;
    return true;
  }

  // Isolate the base path directly in the arena up to the separator position
  char *base_path_no_suffix =
      mem_arena_strndup(arena, filename, suffix_start_position);
  if (!base_path_no_suffix) {
    log_fatal("Failed to allocate memory for split WAV base path in arena.");
    return false;
  }

  // Pass 1: Probe the directory to count existing sequential files
  int file_count = 0;
  int current_sequence_index = starting_index;
  while (true) {
    char test_path[APP_MAX_PATH_BUFFER];

    // Use the dynamically measured digit_width (e.g. 3 for "000")
    int formatted_length =
        snprintf(test_path, sizeof(test_path), matched_pattern->format_template,
                 base_path_no_suffix, digit_width, current_sequence_index);
    if (formatted_length < 0 || (size_t)formatted_length >= sizeof(test_path)) {
      break;
    }

    if (!platform_is_file(test_path)) {
      break; // No more files in sequence
    }
    file_count++;
    current_sequence_index++;
  }

  if (file_count <= 1) {
    log_warn("Only 1 WAV file found in split sequence. Running in single-file "
             "mode.");
    wav_input->split_enabled = false;
    return true;
  }

  wav_input->total_files = file_count;

  // Pass 2: Allocate the file list array and gather cumulative metadata
  wav_input->file_list =
      (char **)mem_arena_alloc(arena, sizeof(char *) * file_count, true);
  if (!wav_input->file_list) {
    log_fatal("Failed to allocate memory for split WAV file list in arena.");
    return false;
  }
  sf_count_t cumulative_frames = 0;

  for (int file_index = 0; file_index < file_count; file_index++) {
    char resolved_path[APP_MAX_PATH_BUFFER];
    int formatted_length = snprintf(
        resolved_path, sizeof(resolved_path), matched_pattern->format_template,
        base_path_no_suffix, digit_width, starting_index + file_index);
    if (formatted_length < 0 ||
        (size_t)formatted_length >= sizeof(resolved_path)) {
      log_fatal("Split WAV file path exceeds maximum path buffer length.");
      return false;
    }

    wav_input->file_list[file_index] = mem_arena_strdup(arena, resolved_path);

    if (!wav_input->file_list[file_index]) {
      log_fatal("Failed to allocate memory for split file names in arena.");
      return false;
    }

    // Open briefly to sum up the frames
    SF_INFO temp_file_info;
    memset(&temp_file_info, 0, sizeof(SF_INFO));
    SNDFILE *temp_file =
        sf_open(wav_input->file_list[file_index], SFM_READ, &temp_file_info);
    if (temp_file) {
      if (!is_supported_wav_container(temp_file_info.format)) {
        log_fatal("Unsupported container format '%s' in split WAV sequence: %s",
                  get_sf_major_format_name(temp_file_info.format),
                  wav_input->file_list[file_index]);
        sf_close(temp_file);
        return false;
      }
      cumulative_frames += temp_file_info.frames;
      sf_close(temp_file);
    } else {
      log_fatal("Failed to probe WAV file in sequence: %s",
                wav_input->file_list[file_index]);
      return false;
    }
  }

  // Overwrite global frames with the true, cumulative sequence total
  app->module.input_info.frames = cumulative_frames;

  log_info("Found %d split WAV files.", wav_input->total_files);
  log_debug("Cumulative frames: %lld", (long long)cumulative_frames);

  return true;
}

// clang-format off
static const struct argparse_option wav_cli_options[] = {
        OPT_GROUP("WAV Input (wav)"),
        OPT_DOUBLE(0, "wav-center-target-freq", &s_wav_config.center_target_hz_arg, "Shift signal to a new target center frequency (e.g., 97.3e6)", NULL, 0, 0),
        OPT_BOOLEAN(0, "wav-read-split-files", &s_wav_config.wav_read_split, "Enable sequential reading of split WAV files.", NULL, 0, 0),
        OPT_BOOLEAN(0, "wav-repeat", &s_wav_config.wav_repeat, "Loop the WAV input file or sequence.", NULL, 0, 0),
};
// clang-format on

static const struct argparse_option *input_wav_get_cli_options(int *count) {
  *count = sizeof(wav_cli_options) / sizeof(wav_cli_options[0]);
  return wav_cli_options;
}

static bool input_wav_validate_options(AppContext *app) {
  AppConfig *config = app ? (AppConfig *)app->config : NULL;
  if (!config)
    return true;

  const char *input_path = config->input_module.resolved_path;

  if (!input_path || input_path[0] == '\0')
    return true;

  WavInputContext *private_data = (WavInputContext *)mem_arena_alloc(
      &app->process_chain.setup_arena, sizeof(WavInputContext), true);
  if (!private_data)
    return false;
  app->module.input_private_data = private_data;

  // Set up default file list
  private_data->split_enabled = s_wav_config.wav_read_split;
  private_data->repeat_enabled = s_wav_config.wav_repeat;
  private_data->current_file_index = 0;
  private_data->total_files = 1;
  private_data->file_list = (char **)mem_arena_alloc(
      &app->process_chain.setup_arena, sizeof(char *) * 1, true);
  if (!private_data->file_list)
    return false;
  private_data->file_list[0] =
      mem_arena_strdup(&app->process_chain.setup_arena, input_path);
  if (!private_data->file_list[0])
    return false;

  // Run directory prober if requested
  if (private_data->split_enabled) {
    if (!_probe_split_sequence(private_data, config, app,
                               &app->process_chain.setup_arena)) {
      return false;
    }
  }

  // Open file
  log_info("Opening WAV input file: %s", private_data->file_list[0]);
  memset(&private_data->sfinfo, 0, sizeof(SF_INFO));
  private_data->infile =
      sf_open(private_data->file_list[0], SFM_READ, &private_data->sfinfo);

  if (!private_data->infile) {
    log_error("Error opening input file: %s",
              sf_strerror(private_data->infile));
    return false;
  }

  if (!is_supported_wav_container(private_data->sfinfo.format)) {
    int major_type = private_data->sfinfo.format & SF_FORMAT_TYPEMASK;
    if ((major_type == SF_FORMAT_WAV || major_type == SF_FORMAT_WAVEX ||
         major_type == SF_FORMAT_RF64) &&
        (private_data->sfinfo.format & SF_FORMAT_ENDMASK) == SF_ENDIAN_BIG) {
      log_error("Error: Big-endian WAV (RIFX) files are not supported by the "
                "WAV input module.");
    } else {
      log_error("Error: Unsupported container format '%s' (0x%06X). The WAV "
                "input module only supports WAV, WAVEX, and RF64 files.",
                get_sf_major_format_name(private_data->sfinfo.format),
                major_type);
    }
    sf_close(private_data->infile);
    private_data->infile = NULL;
    return false;
  }

  if (private_data->sfinfo.channels != 1 &&
      private_data->sfinfo.channels != 2) {
    log_error("Error: Input file must have 1 (Mono) or 2 (I/Q) channels, but "
              "found %d.",
              private_data->sfinfo.channels);
    sf_close(private_data->infile);
    private_data->infile = NULL;
    return false;
  }

  init_sdr_metadata(&private_data->sdr_metadata);
  private_data->sdr_metadata_present = parse_sdr_metadata_chunks(
      private_data->infile, &private_data->sfinfo, &private_data->sdr_metadata,
      &app->process_chain.setup_arena);

  char basename_buffer[APP_MAX_PATH_BUFFER];
  const char *base_filename = utility_get_basename_for_parsing(
      config, basename_buffer, sizeof(basename_buffer),
      &app->process_chain.setup_arena);
  if (base_filename) {
    bool filename_parsed = parse_sdr_metadata_from_filename(
        base_filename, &private_data->sdr_metadata);
    private_data->sdr_metadata_present =
        private_data->sdr_metadata_present || filename_parsed;
  }

  if (private_data->sdr_metadata.center_freq_hz_present) {
    double resolved_center_freq_hz = private_data->sdr_metadata.center_freq_hz;
    if (s_wav_config.center_target_hz_arg != 0.0) {
      resolved_center_freq_hz = s_wav_config.center_target_hz_arg;
    }
    config->rf_freq_hz = resolved_center_freq_hz;
  }

  return true;
}

static bool input_wav_initialize(ModuleContext *context) {
  const AppConfig *config = context->config;
  AppContext *app = context->app;

  WavInputContext *private_data =
      (WavInputContext *)app->module.input_private_data;
  if (!private_data || !private_data->infile) {
    // If validate_options failed or didn't run, we can't initialize
    return false;
  }

  int sf_subtype = (private_data->sfinfo.format & SF_FORMAT_SUBMASK);
  app->module.input_format =
      format_from_pcm_subtype(sf_subtype, private_data->sfinfo.channels);
  if (app->module.input_format == FORMAT_UNKNOWN) {
    log_error("Error: Input WAV file uses an unsupported PCM subtype (0x%04X).",
              sf_subtype);
    sf_close(private_data->infile);
    private_data->infile = NULL;
    return false;
  }

  app->module.input_bytes_per_iq_sample =
      get_bytes_per_iq_sample(app->module.input_format);

  if (private_data->sfinfo.samplerate <= 0) {
    log_error("Error: Invalid input sample rate (%d Hz).",
              private_data->sfinfo.samplerate);
    sf_close(private_data->infile);
    private_data->infile = NULL;
    return false;
  }

  ((AppConfig *)config)->input_sample_rate_hz =
      (double)private_data->sfinfo.samplerate;

  if (!private_data->split_enabled) {
    app->module.input_info.frames = private_data->sfinfo.frames;
  }
  if (private_data->repeat_enabled && app->module.input_info.frames <= 0) {
    log_error("--wav-repeat: the input contains no samples to repeat.");
    return false;
  }

  if (s_wav_config.center_target_hz_arg != 0.0) {
    if (private_data->sfinfo.channels == 1) {
      log_error("--wav-center-target-freq can only be used with I/Q (complex) "
                "WAV files.");
      sf_close(private_data->infile);
      private_data->infile = NULL;
      return false;
    }

    if (config->dsp.frequency_shift_hz != 0.0f) {
      log_error("Conflicting frequency shift options provided. Cannot use "
                "--freq-shift and --wav-center-target-freq at the same time.");
      sf_close(private_data->infile);
      private_data->infile = NULL;
      return false;
    }

    if (!private_data->sdr_metadata.center_freq_hz_present) {
      log_error(
          "Option --wav-center-target-freq was used, but the input WAV file "
          "does not contain the required center frequency metadata.");
      sf_close(private_data->infile);
      private_data->infile = NULL;
      return false;
    }

    double target_frequency_hz = s_wav_config.center_target_hz_arg;
    app->dsp.nco_shift_hz =
        private_data->sdr_metadata.center_freq_hz - target_frequency_hz;
    ((AppConfig *)config)->rf_freq_hz = target_frequency_hz;
  } else if (private_data->sdr_metadata.center_freq_hz_present) {
    ((AppConfig *)config)->rf_freq_hz =
        private_data->sdr_metadata.center_freq_hz;
  }

  return true;
}

static size_t input_wav_read_chunk(ModuleContext *context, void *buffer,
                                   size_t bytes_to_read) {
  AppContext *app = context->app;
  WavInputContext *wav_input =
      (WavInputContext *)app->module.input_private_data;
  if (!wav_input || !wav_input->infile || bytes_to_read == 0)
    return 0;

  size_t bytes_read_total = 0;
  size_t bytes_left = bytes_to_read;

  while (bytes_left > 0 && !is_shutdown_requested()) {
    // Read directly into the offset buffer
    sf_count_t read_this_pass = sf_read_raw(
        wav_input->infile, (char *)buffer + bytes_read_total, bytes_left);

    if (read_this_pass < 0) {
      log_error("libsndfile read error: %s", sf_strerror(wav_input->infile));
      request_forceful_shutdown("File read error.", app);
      return 0;
    }

    if (read_this_pass > 0) {
      bytes_read_total += (size_t)read_this_pass;
      bytes_left -= (size_t)read_this_pass;
    } else {
      // EOF reached for the current file handle
      // If split mode is enabled, attempt to roll over to the next file in the
      // list
      if (wav_input->split_enabled &&
          (wav_input->current_file_index < wav_input->total_files - 1)) {
        sf_close(wav_input->infile);
        wav_input->current_file_index++;

        log_info("Transitioning to split file: %s",
                 wav_input->file_list[wav_input->current_file_index]);

        SF_INFO new_sfinfo;
        memset(&new_sfinfo, 0, sizeof(SF_INFO));
        wav_input->infile =
            sf_open(wav_input->file_list[wav_input->current_file_index],
                    SFM_READ, &new_sfinfo);

        if (!wav_input->infile) {
          log_fatal("Failed to open next split file: %s",
                    wav_input->file_list[wav_input->current_file_index]);
          request_forceful_shutdown("Next split file failed to open.", app);
          return 0;
        }

        // Strict format validation across boundaries
        if (!is_supported_wav_container(new_sfinfo.format) ||
            (new_sfinfo.format & SF_FORMAT_SUBMASK) !=
                (wav_input->sfinfo.format & SF_FORMAT_SUBMASK) ||
            (double)new_sfinfo.samplerate !=
                context->config->input_sample_rate_hz ||
            new_sfinfo.channels != wav_input->sfinfo.channels) {
          log_fatal("Next split file format mismatch! (Expected Rate: %.15g, "
                    "Chans: %d, Subtype: 0x%04X)",
                    context->config->input_sample_rate_hz,
                    wav_input->sfinfo.channels,
                    wav_input->sfinfo.format & SF_FORMAT_SUBMASK);
          sf_close(wav_input->infile);
          wav_input->infile = NULL;
          request_forceful_shutdown("Format mismatch during rollover.", app);
          return 0;
        }
      } else if (wav_input->repeat_enabled) {
        // Loop back to the very first file in the list (works for both single
        // and split-WAV!)
        sf_close(wav_input->infile);
        wav_input->current_file_index = 0;

        log_info("Looping WAV input back to start.");

        SF_INFO new_sfinfo;
        memset(&new_sfinfo, 0, sizeof(SF_INFO));
        wav_input->infile =
            sf_open(wav_input->file_list[0], SFM_READ, &new_sfinfo);

        if (!wav_input->infile) {
          log_fatal("Failed to reopen first WAV file during loop.");
          request_forceful_shutdown("WAV loop reopen failed.", app);
          return 0;
        }

        // Strict format validation across boundaries
        if (!is_supported_wav_container(new_sfinfo.format) ||
            (new_sfinfo.format & SF_FORMAT_SUBMASK) !=
                (wav_input->sfinfo.format & SF_FORMAT_SUBMASK) ||
            (double)new_sfinfo.samplerate !=
                context->config->input_sample_rate_hz ||
            new_sfinfo.channels != wav_input->sfinfo.channels) {
          log_fatal("Format mismatch on loop reopen! (Expected Rate: %.15g, "
                    "Chans: %d, Subtype: 0x%04X)",
                    context->config->input_sample_rate_hz,
                    wav_input->sfinfo.channels,
                    wav_input->sfinfo.format & SF_FORMAT_SUBMASK);
          sf_close(wav_input->infile);
          wav_input->infile = NULL;
          request_forceful_shutdown("Format mismatch during loop.", app);
          return 0;
        }
      } else {
        // True EOF reached (no more files left in sequence)
        break;
      }
    }
  }

  return bytes_read_total;
}

static void *input_wav_push_samples_to_queue(ModuleContext *context,
                                             QueueSamples queue_samples,
                                             void *process_chain_context) {
  (void)context;
  (void)queue_samples;
  (void)process_chain_context;
  return NULL; // Not used for synchronous file readers
}

static void input_wav_stop_sample_queue_push(ModuleContext *context) {
  (void)context;
}

static void input_wav_cleanup(ModuleContext *context) {
  AppContext *app = context->app;
  if (app->module.input_private_data) {
    WavInputContext *private_data =
        (WavInputContext *)app->module.input_private_data;
    if (private_data->infile) {
      sf_close(private_data->infile);
      private_data->infile = NULL;
    }
    app->module.input_private_data = NULL;
  }
}

static size_t wav_iq_cal_read_cb(void *user_data, void *buffer, size_t bytes) {
  SNDFILE *infile = (SNDFILE *)user_data;
  return (size_t)sf_read_raw(infile, buffer, bytes);
}

static bool input_wav_pre_stream_iq_correction(ModuleContext *context) {
  AppConfig *config = (AppConfig *)context->config;
  WavInputContext *private_data =
      (WavInputContext *)context->app->module.input_private_data;

  // This routine is only necessary if I/Q correction is enabled.
  if (!config->dsp.iq_correction.enable) {
    return true;
  }

  // The module's only job is to call the calibration service with its private
  // file handle.
  bool result = iq_correction_run_initial_calibration(
      context, wav_iq_cal_read_cb, private_data->infile);

  if (sf_seek(private_data->infile, 0, SEEK_SET) < 0) {
    log_fatal("Failed to rewind file after calibration.");
    return false;
  }
  return result;
}

static void input_wav_get_summary_info(const ModuleContext *context,
                                       SummaryInfo *info) {
  const AppConfig *config = context->config;
  const AppContext *app = context->app;
  WavInputContext *private_data =
      (WavInputContext *)app->module.input_private_data;

  const char *display_path = config->input_module.resolved_path
                                 ? config->input_module.resolved_path
                                 : config->input_module.path_arg;

  // Dynamic key output depending on split configuration status
  if (private_data && private_data->split_enabled &&
      private_data->total_files > 1) {
    // Expose the sequential range using ASCII tilde (~), ensuring 100% terminal
    // safety
    const char *first_file = private_data->file_list[0];
    const char *last_file =
        private_data->file_list[private_data->total_files - 1];

    const char *first_base = platform_get_basename(first_file);
    const char *last_base = platform_get_basename(last_file);

    utility_add_summary_item(info, "Input Files", "%s ~ %s", first_base,
                             last_base);
    utility_add_summary_item(info, "Total Files", "%d",
                             private_data->total_files);

    // Exact mathematical calculation of the total cumulative file sizes
    // combined
    long long combined_bytes = (long long)app->module.input_info.frames *
                               app->module.input_bytes_per_iq_sample;
    char size_buffer[40];
    utility_add_summary_item(
        info, "Total Size", "%s",
        utility_format_size(combined_bytes, size_buffer, sizeof(size_buffer)));

    // Reuse existing utilities.c duration parser for combined HH:MM:SS
    // formatting
    double total_seconds = (double)app->module.input_info.frames /
                           config->input_sample_rate_hz;
    char duration_buffer[40];
    utility_format_duration(total_seconds, duration_buffer,
                            sizeof(duration_buffer));
    utility_add_summary_item(info, "Total Duration", "%s", duration_buffer);
  } else {
    // Standard single file fallback
    utility_add_summary_item(info, "Input File", "%s", display_path);

    long long input_file_size = (long long)platform_file_size(display_path);
    char size_buffer[40];
    utility_add_summary_item(
        info, "Input File Size", "%s",
        utility_format_size(input_file_size, size_buffer, sizeof(size_buffer)));
  }

  const SampleFormatInfo *format_info =
      get_format_info_by_enum(app->module.input_format);
  utility_add_summary_item(info, "Input Format", "%s",
                           format_info ? format_info->description_str
                                       : "Unknown");
  utility_add_summary_item(info, "Input Sample Rate", "%.15g Hz",
                           config->input_sample_rate_hz);

  if (private_data->sdr_metadata_present) {
    if (private_data->sdr_metadata.timestamp_unix_present) {
      char time_buffer[64];
      struct tm time_info;
      if (platform_gmtime_r(&private_data->sdr_metadata.timestamp_unix,
                            &time_info)) {
        strftime(time_buffer, sizeof(time_buffer), "%Y-%m-%d %H:%M:%S UTC",
                 &time_info);
        utility_add_summary_item(info, "Timestamp", "%s", time_buffer);
      }
    } else if (private_data->sdr_metadata.timestamp_str_present) {
      utility_add_summary_item(info, "Timestamp", "%s",
                               private_data->sdr_metadata.timestamp_str);
    }
    if (private_data->sdr_metadata.center_freq_hz_present) {
      utility_add_summary_item(info, "Center Frequency", "%.15g Hz",
                               private_data->sdr_metadata.center_freq_hz);
    }
    if (private_data->sdr_metadata.software_name_present) {
      char sw_buffer[128];
      snprintf(sw_buffer, sizeof(sw_buffer), "%s %s",
               private_data->sdr_metadata.software_name,
               private_data->sdr_metadata.software_version_present
                   ? private_data->sdr_metadata.software_version
                   : "");
      utility_add_summary_item(info, "SDR Software", "%s", sw_buffer);
    }
    if (private_data->sdr_metadata.radio_model_present) {
      utility_add_summary_item(info, "Radio Model", "%s",
                               private_data->sdr_metadata.radio_model);
    }
  }
}

static InputModuleInterface s_input_wav_api = {
    .initialize = input_wav_initialize,
    .push_samples_to_queue = input_wav_push_samples_to_queue,
    .read_chunk = input_wav_read_chunk,
    .stop_sample_queue_push = input_wav_stop_sample_queue_push,
    .cleanup = input_wav_cleanup,
    .get_summary_info = input_wav_get_summary_info,
    .validate_options = input_wav_validate_options,
    .validate_generic_options = NULL,
    .pre_stream_iq_correction = input_wav_pre_stream_iq_correction,
};

// --- Auto-Registration ---
static void __attribute__((constructor)) register_module(void) {
  Module m = {
      .name = "wav",
      .type = MODULE_TYPE_INPUT,
      .default_filter_attenuation_db = 0.0f,
      .api = (void *)&s_input_wav_api,
      .process_chain_mode = PROCESS_CHAIN_MODE_SYNCHRONOUS_PULL,
      .set_default_config = NULL,
      .get_cli_options = input_wav_get_cli_options,
      .requires_input_path = true,
      .requires_output_path = false,
      .default_demod_audio_buffer_size = WAV_DEMOD_AUDIO_BUFFER_SIZE,
  };
  module_registry_add(&m);
}
