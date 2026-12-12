/**
 * @file utilities.h
 * @brief Defines the interface for general-purpose utility and helper
 * functions.
 *
 * This module contains a collection of miscellaneous helper functions that are
 * used across various parts of the application. This includes functions for
 * timekeeping, string manipulation, file size formatting, and sample format
 * conversions.
 */

#ifndef UTILITIES_H_
#define UTILITIES_H_

#include "app_context.h"
#include "mem_arena.h"
#include "module.h"
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "config/constants.h" // For APP_MAX_SUMMARY_ITEMS

/**
 * @struct SummaryItem
 * @brief A single key-value pair for displaying in the configuration summary.
 */
typedef struct SummaryItem {
  char label[64];
  char value[128];
} SummaryItem;

/**
 * @struct SummaryInfo
 * @brief A collection of SummaryItem objects to be displayed.
 */
typedef struct SummaryInfo {
  SummaryItem items[APP_MAX_SUMMARY_ITEMS];
  int count;
} SummaryInfo;

// --- Function Declarations ---

/**
 * @brief Formats a file size in bytes into a human-readable string (B, KB, MB,
 * GB).
 * @param size_bytes The size in bytes.
 * @param buffer A character buffer to store the formatted string.
 * @param buffer_size The size of the character buffer.
 * @return A pointer to the provided buffer containing the formatted string.
 */
const char *utility_format_size(long long size_bytes, char *buffer,
                                size_t buffer_size);

/**
 * @brief Platform-independent helper to get the base filename from a full path.
 * @param config The application configuration, containing the effective path.
 * @param buffer A character buffer to store the resulting basename.
 * @param buffer_size The size of the character buffer.
 * @param arena The memory arena, needed for temporary allocations on POSIX.
 * @return A pointer to the provided buffer containing the basename.
 */
const char *utility_get_basename_for_parsing(const AppConfig *config,
                                             char *buffer, size_t buffer_size,
                                             MemoryArena *arena);

/**
 * @brief A helper to safely add a new key-value pair to the summary info
 * struct.
 * @param info Pointer to the SummaryInfo struct to modify.
 * @param label The label or key for the summary item.
 * @param value_fmt A printf-style format string for the value.
 * @param ... Variable arguments corresponding to the format string.
 */
void utility_add_summary_item(SummaryInfo *info, const char *label,
                              const char *value_fmt, ...)
    __attribute__((format(printf, 3, 4)));

/**
 * @brief Helper function to trim leading/trailing whitespace from a string
 * in-place.
 * @param input_string The string to trim.
 * @return A pointer to the beginning of the trimmed content within the original
 * string.
 */
char *utility_trim_whitespace(char *input_string);

/**
 * @brief Formats a duration in seconds into a human-readable HH:MM:SS string.
 * @param total_seconds The duration in seconds.
 * @param buffer A character buffer to store the formatted string.
 * @param buffer_size The size of the character buffer.
 */
void utility_format_duration(double total_seconds, char *buffer,
                             size_t buffer_size);

/**
 * @brief Bit-level IEEE-754 finiteness check for 32-bit float.
 * Remains valid even in translation units compiled with -ffast-math / LTO.
 */
static inline bool utility_is_finite_f32(float value) {
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  return (bits & 0x7F800000U) != 0x7F800000U;
}

/**
 * @brief Bit-level IEEE-754 finiteness check for 64-bit double.
 * Remains valid even in translation units compiled with -ffast-math / LTO.
 */
static inline bool utility_is_finite_f64(double value) {
  uint64_t bits;
  memcpy(&bits, &value, sizeof(bits));
  return (bits & 0x7FF0000000000000ULL) != 0x7FF0000000000000ULL;
}

/**
 * @brief Calculates Decibels relative to Full Scale (dBFS) from a power value.
 * Uses a strict threshold clamp to preserve signal purity while preventing
 * log10(0).
 * @param power The input power value.
 * @return The calculated dBFS value.
 */
static inline float utility_calculate_dbfs(float power) {
  if (!utility_is_finite_f32(power) || power <= 1e-12f) {
    return -120.0f;
  }
  return 10.0f * log10f(power);
}

/**
 * @brief Estimates constant-envelope FM SNR (dB) from mean power and mean
 * magnitude. Safely handles digital silence (returns -100 dB) and noiseless
 * non-zero carriers (returns +100 dB) without NaN or -inf.
 */
static inline float utility_calculate_envelope_snr_db(double avg_power,
                                                    double mean_mag) {
  if (!utility_is_finite_f64(avg_power) || !utility_is_finite_f64(mean_mag) ||
      avg_power < 1e-12) {
    return -100.0f;
  }
  double signal_power = mean_mag * mean_mag;
  double noise_power = avg_power - signal_power;
  if (noise_power <= 1e-12) {
    return 100.0f;
  }
  double ratio = signal_power / noise_power;
  if (ratio <= 1e-10) {
    return -100.0f;
  }
  double snr_db = 10.0 * log10(ratio);
  if (snr_db > 100.0) {
    return 100.0f;
  }
  if (snr_db < -100.0) {
    return -100.0f;
  }
  return (float)snr_db;
}

/**
 * @brief Prompts the user for permission to overwrite a file.
 */
bool utility_prompt_for_overwrite(const char *path_for_messages);
bool utility_verify_output_path(const struct AppConfig *config,
                                const char *out_path_utf8);

struct argparse;
struct argparse_option;

/**
 * @brief argparse callback recording that an option appeared on the command
 * line, so 0 or the default value can be requested explicitly. The option's
 * `data` must point to a bool.
 */
int utility_mark_option_provided(struct argparse *self,
                                 const struct argparse_option *option);

#endif // UTILITIES_H_
