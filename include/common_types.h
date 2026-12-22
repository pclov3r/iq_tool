/**
 * @file common_types.h
 * @brief Defines fundamental, low-level data types and enums for the
 * application.
 */

#ifndef COMMON_TYPES_H_
#define COMMON_TYPES_H_

#include <complex.h>
#include <stdbool.h>
#include <stdint.h>

// --- Core Data Types ---
typedef float complex ComplexFloat;

// Enforce 8-byte sizing for binary compatibility with Liquid-DSP
_Static_assert(sizeof(ComplexFloat) == 8,
               "ComplexFloat must be exactly 8 bytes (2x 32-bit floats)");

// --- Enumerations ---

typedef enum {
  FORMAT_UNKNOWN,
  U8,
  S8,
  U16,
  S16,
  U24,
  S24,
  U32,
  S32,
  F32,
  CU8,
  CS8,
  CU16,
  CS16,
  CS24,
  CU32,
  CS32,
  CF32,
  SC16Q11
} SampleFormat;

/**
 * @brief What an output module puts out. Everything but I/Q comes from a
 * demodulator, which takes the --baseband-* options instead of --output-*.
 */
typedef enum {
  PAYLOAD_IQ,
  PAYLOAD_AUDIO,
  PAYLOAD_TRANSPORT_STREAM ///< MPEG transport stream of digital television
} OutputPayload;

typedef enum {
  FILTER_TYPE_NONE,
  FILTER_TYPE_LOWPASS,
  FILTER_TYPE_HIGHPASS,
  FILTER_TYPE_PASSBAND,
  FILTER_TYPE_STOPBAND
} FilterType;

typedef enum {
  FILTER_IMPL_NONE,
  FILTER_IMPL_FIR_SYMMETRIC,
  FILTER_IMPL_FIR_ASYMMETRIC,
  FILTER_IMPL_FFT_SYMMETRIC,
  FILTER_IMPL_FFT_ASYMMETRIC
} FilterImplementationType;

typedef enum {
  FILTER_TYPE_FFT, // Default (zero value): cheaper than FIR at every length
  FILTER_TYPE_FIR
} FilterTypeRequest;

typedef enum {
  PROCESS_CHAIN_MODE_ASYNCHRONOUS_PUSH,
  PROCESS_CHAIN_MODE_SYNCHRONOUS_PULL
} ProcessChainMode;

/**
 * @enum StreamSourceType
 * @brief Classifies the nature of the input stream.
 */
typedef enum {
  STREAM_SOURCE_FILE = 0,   ///< Finite file on disk with known length.
  STREAM_SOURCE_LIVE_STREAM ///< Unbounded real-time stream (SDR, network, pipe).
} StreamSourceType;

/**
 * @enum ConfigValueSource
 * @brief Tracks which configuration stage populated a setting, ordered by
 * increasing precedence.
 */
typedef enum {
  CONFIG_SOURCE_UNSET = 0,
  CONFIG_SOURCE_MODULE_DEFAULT,
  CONFIG_SOURCE_PRESET,
  CONFIG_SOURCE_USER
} ConfigValueSource;

#endif // COMMON_TYPES_H_
