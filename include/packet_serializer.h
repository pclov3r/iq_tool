/**
 * @file packet_serializer.h
 * @brief Defines the data protocol for the ring buffer between Input and
 * Chunker threads.
 *
 * This module provides a standardized binary protocol for transmitting I/Q data
 * from hardware drivers (Producers) to the DSP process chain (Consumer)
 * via a lock-free Ring Buffer.
 *
 * Key Features:
 * 1. **Atomic Writes:** Packets are either written entirely or dropped to
 * preserve stream integrity.
 * 2. **Fixed Header:** Every payload is preceded by a 32-byte header.
 * 3. **Stateful Reading:** The chunker can "sip" small chunks of data from a
 * large packet in the buffer, or fill one chunk from several small packets,
 * decoupling the hardware transfer size from the DSP block size.
 * 4. **Corruption Check:** Each header carries a magic number; a mismatch
 * stops the stream with an error instead of decoding garbage.
 *
 * Data Invariant:
 * All data payloads written to this stream MUST be Interleaved (I, Q, I, Q...).
 * Any de-interleaving required by hardware (e.g. SDRplay) must occur before
 * writing to this buffer.
 */

#ifndef PACKET_SERIALIZER_H_
#define PACKET_SERIALIZER_H_

#include "common_types.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// --- Forward Declarations ---
struct RingBuffer;
struct SampleChunk;

// --- Protocol Constants ---

/**
 * @brief The synchronization marker ("IQPK") used to identify the start of a
 * packet.
 */
#define IQPK_MAGIC 0x4B505149

/**
 * @brief Flag indicating a stream discontinuity (e.g., buffer overrun).
 *        Payload length is usually 0 when this is set.
 */
#define PACKET_FLAG_STREAM_RESET (1 << 0)

// --- Data Structures ---

/**
 * @brief The packet header placed before every data payload in the ring buffer.
 *
 * Explicit padding keeps the header at exactly 32 bytes on every platform.
 */
#include <assert.h>

#pragma pack(push, 1)
typedef struct {
  uint32_t magic;       ///< Synchronization marker (IQPK_MAGIC).
  uint16_t flags;       ///< Bitmask of stream status flags (e.g. RESET).
  uint16_t format_id;   ///< The SampleFormat enum value of the sample data.
  double sample_rate;   ///< The sample rate of the stream in Hz.
  uint32_t num_samples; ///< The number of I/Q pairs in the following payload.
  uint8_t reserved[12];
} PacketHeader;
#pragma pack(pop)

static_assert(sizeof(PacketHeader) == 32,
              "PacketHeader must be exactly 32 bytes");

/**
 * @brief Tracks the state of the current packet being read by the consumer.
 *
 * Since the Chunker thread may request data in smaller chunks than the hardware
 * provides, this struct tracks how much of the current packet in the ring
 * buffer remains to be read.
 */
typedef struct {
  uint32_t samples_remaining_in_packet; ///< How many samples are left in the
                                        ///< current ring buffer packet.
  SampleFormat
      current_packet_format; ///< The sample format of the current packet.
  bool reset_pending; ///< A reset was read, but samples from before it came
                      ///< first.
} SerializerState;

/**
 * @enum PacketWriteResult
 * @brief Result status of packet serialization into the ring buffer.
 */
typedef enum PacketWriteResult {
  PACKET_WRITE_SUCCESS = 0,
  PACKET_WRITE_DROPPED, ///< Buffer is active, but packet was dropped.
  PACKET_WRITE_INACTIVE ///< Buffer is DRAINING, SHUTDOWN, or DESTROYED.
} PacketWriteResult;

// --- Serialization Functions (Writing to the Stream) ---

/**
 * @brief Writes a packet of INTERLEAVED samples to the ring buffer.
 *
 * This function creates the header and writes it, followed immediately
 * by the raw sample data. The operation is atomic: if the buffer cannot hold
 * both the header and the full payload, nothing is written, and false is
 * returned.
 *
 * @param buffer The target ring buffer.
 * @param num_samples The number of I/Q pairs to write.
 * @param sample_data Pointer to the interleaved data ([I, Q, I, Q...]).
 * @param format The format of the samples (e.g., CU8, CS16).
 * @param sample_rate The sampling rate of the packet in Hz.
 * @return PacketWriteResult status (SUCCESS, DROPPED, or INACTIVE).
 */
PacketWriteResult packet_serializer_write_packet(struct RingBuffer *buffer,
                                                 uint32_t num_samples,
                                                 const void *sample_data,
                                                 SampleFormat format,
                                                 double sample_rate);

/**
 * @brief Writes a "Stream Reset" event packet to the buffer.
 *
 * This packet has 0 payload bytes and the PACKET_FLAG_STREAM_RESET flag set.
 * It tells the downstream process_chain to clear filters/buffers to avoid
 * smearing glitches.
 *
 * @param buffer The target ring buffer.
 * @return PacketWriteResult status (SUCCESS, DROPPED, or INACTIVE).
 */
PacketWriteResult
packet_serializer_write_reset_event(struct RingBuffer *buffer);

// --- Deserialization Function (Reading from the Stream) ---

/**
 * @brief Reads data from the ring buffer into a SampleChunk.
 *
 * This function acts as a state machine. It handles reading the Packet Headers
 * and sipping the Payloads, waiting for more packets until the chunk is full. A
 * reset, a change of sample format or the end of the stream ends a chunk early.
 *
 * @param buffer The source ring buffer.
 * @param target_chunk The SampleChunk to fill with data. The
 * `packet_sample_format` field will be updated.
 * @param state Pointer to the persistent state tracker for this stream.
 * @param[out] is_reset_event Set to true if a Reset Event packet was
 * encountered.
 * @param request_size_samples The maximum number of samples to read into the
 * chunk.
 * @param raw_passthrough If true, read payload directly into final_output_data.
 *
 * @return The actual number of samples read (less than requested if the chunk
 *         ended early), 0 if end-of-stream or reset event, or -1 on fatal
 * error.
 */
int64_t packet_serializer_read_chunk(struct RingBuffer *buffer,
                                     struct SampleChunk *target_chunk,
                                     SerializerState *state,
                                     bool *is_reset_event,
                                     size_t request_size_samples,
                                     bool raw_passthrough);

#endif // PACKET_SERIALIZER_H_
