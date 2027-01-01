/**
 * @file libatsc.h
 * @brief ATSC 1.0 (8-VSB) television receiver: complex baseband in, MPEG
 * transport stream out.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef LIBATSC_H
#define LIBATSC_H

#include <complex.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ATSC_TS_PACKET_BYTES 188
#define ATSC_MAX_CHANNELS 32
#define ATSC_NAME_CHARS 7
#define ATSC_LONG_NAME_CHARS 63
#define ATSC_MAX_UTF8_BYTES 3 // of one character
#define ATSC_AUDIO_SERVICE 3  // type of a channel without a picture

typedef struct AtscReceiver AtscReceiver;

/**
 * @brief Receives whole transport stream packets, on a receiver thread.
 * @return false to stop: no more packets are delivered and atsc_push() fails.
 */
typedef bool (*AtscOutputFn)(const uint8_t *packets, size_t bytes, void *user);

typedef enum {
  /// Looking for the pilot and segment sync
  ATSC_STATE_SEARCHING,
  /// Segment sync found, waiting for field sync
  ATSC_STATE_SEGMENT,
  /// In sync, but hardly any good packets
  ATSC_STATE_BELOW_VIDEO_THRESHOLD,
  /// Decoding
  ATSC_STATE_LOCKED
} AtscState;

/// A channel as the viewer knows it, such as 8.1 KSBW. The names are in UTF-8.
typedef struct {
  uint16_t major, minor;
  uint8_t service_type; ///< Such as ATSC_AUDIO_SERVICE
  bool hidden;          ///< Not meant for viewers, such as a test signal
  char name[ATSC_NAME_CHARS * ATSC_MAX_UTF8_BYTES + 1];
  /// Empty if the station sends none
  char long_name[ATSC_LONG_NAME_CHARS * ATSC_MAX_UTF8_BYTES + 1];
} AtscChannel;

/// What the station says about itself. All zeros at first; on a weak signal the
/// channels come in one group after another. Stays until something else is
/// decoded.
typedef struct {
  bool id_known; ///< On a weak signal, long before any channel
  /// Tells stations apart, though small ones may leave it at 0 or 1.
  uint16_t transport_stream_id;
  int channel_count;    ///< Decoded so far
  int missing_channels; ///< Known to exist, but still to be decoded
  AtscChannel channels[ATSC_MAX_CHANNELS];
} AtscStation;

typedef struct {
  AtscState state;
  float mer_db;     ///< Modulation error ratio, at the equalizer output
  float carrier_hz; ///< Pilot offset from its nominal frequency
  float clock_ppm;  ///< Transmitter symbol clock relative to the input's
  // Totals since creation; every packet is counted as one of these
  uint64_t good_packets;      ///< Arrived without errors
  uint64_t corrected_packets; ///< Had errors, all of them corrected
  uint64_t bad_packets;       ///< Had more errors than can be corrected
  uint64_t decoded_bits;      ///< In packets that came out right
  uint64_t corrected_bits;    ///< Of those, wrong before error correction
  uint64_t lock_losses;       ///< Times the lock was lost
  // On a weak signal; the search starts over when all channels are decoded
  int psip_decodes;      ///< Times that all of them have been
  int psip_copies;       ///< Damaged copies of their data, found since then
  float psip_confidence; ///< How much of that data is known, from 0 to 1
  AtscStation station;
} AtscStatus;

/// Returns NULL if the rate is usable, else a sentence saying what is wrong.
const char *atsc_rate_error(double sample_rate);

/**
 * @brief Starts the receiver threads.
 * @param sample_rate Input rate in Hz; no need to resample beforehand.
 * @param output Receives the transport stream. Packets that could not be
 * corrected are included, with their transport_error_indicator set, except
 * while the signal is too weak (ATSC_STATE_BELOW_VIDEO_THRESHOLD).
 * @param user Passed to output.
 * @return NULL on an unusable rate or lack of memory.
 */
AtscReceiver *atsc_create(double sample_rate, AtscOutputFn output, void *user);

/**
 * @brief Feeds samples centred on the channel; blocks while the receiver is
 * behind. atsc_push(), atsc_reset() and atsc_finish() must share one thread.
 * @return false after atsc_finish(), or once the output callback has asked to
 * stop.
 */
bool atsc_push(AtscReceiver *receiver, const float complex *samples,
               size_t count);

/// Marks a gap in the input: the receiver drops lock and searches again.
void atsc_reset(AtscReceiver *receiver);

/**
 * @brief Ends the input and waits until everything decodable has been output.
 * @return false if the output callback asked to stop.
 */
bool atsc_finish(AtscReceiver *receiver);

/// Safe to call from any thread.
void atsc_get_status(AtscReceiver *receiver, AtscStatus *status);

/// Describes a state for display, such as "Searching for signal".
const char *atsc_state_text(AtscState state);

/// Stops the receiver, discarding anything still queued, and frees it.
void atsc_destroy(AtscReceiver *receiver);

#endif // LIBATSC_H
