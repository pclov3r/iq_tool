/**
 * @file packet_serializer.c
 * @brief Ring buffer packet header serializer and streaming deserializer.
 */

#include "packet_serializer.h"
#include "log.h"
#include "process_chain_types.h"
#include "ring_buffer.h"
#include "sample_format_table.h"
#include <string.h>

// --- INTERNAL HELPER ---
static bool _has_space_for(RingBuffer *buffer, size_t bytes_needed) {
  size_t cap = ring_buffer_get_capacity(buffer);
  size_t size = ring_buffer_get_size(buffer);
  // Ring buffer implementation typically reserves 1 byte to distinguish full
  // from empty
  size_t free_space = (cap > size) ? (cap - size - 1) : 0;
  return (free_space >= bytes_needed);
}

static bool _is_buffer_writable(const RingBuffer *buffer) {
  RingBufferState state = ring_buffer_get_state(buffer);
  return state == RING_BUFFER_STATE_ACTIVE ||
         state == RING_BUFFER_STATE_CONSUMER_WAITING ||
         state == RING_BUFFER_STATE_PRODUCER_WAITING;
}

// --- WRITE IMPLEMENTATION ---

PacketWriteResult packet_serializer_write_packet(RingBuffer *buffer,
                                                 uint32_t num_samples,
                                                 const void *sample_data,
                                                 SampleFormat format,
                                                 double sample_rate) {
  if (!buffer)
    return PACKET_WRITE_INACTIVE;

  if (!_is_buffer_writable(buffer)) {
    return PACKET_WRITE_INACTIVE;
  }

  // Never emit a 0-sample data packet (chunker treats 0 frames as EOF).
  if (num_samples == 0) {
    return PACKET_WRITE_SUCCESS;
  }
  if (!sample_data) {
    return PACKET_WRITE_INACTIVE;
  }

  const SampleFormatInfo *fmt_info = get_format_info_by_enum(format);
  size_t bytes_per_sample = fmt_info ? fmt_info->bytes_per_iq_sample : 0;
  if (bytes_per_sample == 0 ||
      (size_t)num_samples >
          (SIZE_MAX - sizeof(PacketHeader)) / bytes_per_sample) {
    return PACKET_WRITE_INACTIVE;
  }
  size_t data_size = (size_t)num_samples * bytes_per_sample;
  size_t total_needed = sizeof(PacketHeader) + data_size;

  // Atomic Check: If we cannot write the entire packet, we write nothing to
  // maintain stream integrity.
  if (!_has_space_for(buffer, total_needed)) {
    return PACKET_WRITE_DROPPED;
  }

  PacketHeader header;
  memset(&header, 0, sizeof(header));
  header.magic = IQPK_MAGIC;
  header.flags = 0;
  header.format_id = (uint16_t)format;
  header.sample_rate = sample_rate;
  header.num_samples = num_samples;

  size_t written = ring_buffer_write_packet(buffer, &header, sizeof(header),
                                            sample_data, data_size);
  if (written == 0) {
    if (!_is_buffer_writable(buffer)) {
      return PACKET_WRITE_INACTIVE;
    }
    return PACKET_WRITE_DROPPED;
  }

  return PACKET_WRITE_SUCCESS;
}

PacketWriteResult packet_serializer_write_reset_event(RingBuffer *buffer) {
  if (!buffer)
    return PACKET_WRITE_INACTIVE;

  if (!_is_buffer_writable(buffer)) {
    return PACKET_WRITE_INACTIVE;
  }

  if (!_has_space_for(buffer, sizeof(PacketHeader)))
    return PACKET_WRITE_DROPPED;

  PacketHeader header;
  memset(&header, 0, sizeof(header));
  header.magic = IQPK_MAGIC;
  header.flags = PACKET_FLAG_STREAM_RESET;
  header.format_id = (uint16_t)FORMAT_UNKNOWN;
  header.sample_rate = 0.0;
  header.num_samples = 0;

  size_t written =
      ring_buffer_write_packet(buffer, &header, sizeof(header), NULL, 0);
  if (written == 0) {
    if (!_is_buffer_writable(buffer)) {
      return PACKET_WRITE_INACTIVE;
    }
    return PACKET_WRITE_DROPPED;
  }

  return PACKET_WRITE_SUCCESS;
}

// --- READ IMPLEMENTATION ---

static size_t _ring_buffer_read_exact(RingBuffer *buffer, void *dst,
                                      size_t total_bytes) {
  size_t total_read = 0;
  unsigned char *out = (unsigned char *)dst;
  while (total_read < total_bytes) {
    size_t n = ring_buffer_read(buffer, out + total_read,
                                total_bytes - total_read);
    if (n == 0) {
      break;
    }
    total_read += n;
  }
  return total_read;
}

typedef enum {
  HEADER_DATA,
  HEADER_RESET,
  HEADER_END_OF_STREAM,
  HEADER_INVALID
} HeaderResult;

// Reads the next packet header and, for data, prepares `state` for its payload.
static HeaderResult _read_header(RingBuffer *buffer, SerializerState *state) {
  PacketHeader header;
  memset(&header, 0, sizeof(header));

  size_t bytes_read = _ring_buffer_read_exact(buffer, &header, sizeof(header));
  if (bytes_read == 0)
    return HEADER_END_OF_STREAM;

  if (bytes_read < sizeof(header) || header.magic != IQPK_MAGIC) {
    log_error("Stream Sync Error: Magic number mismatch or truncated header "
              "(read %zu/%zu, expected 0x%08X, got 0x%08X).",
              bytes_read, sizeof(header), IQPK_MAGIC, header.magic);
    return HEADER_INVALID;
  }

  if (header.flags & PACKET_FLAG_STREAM_RESET)
    return HEADER_RESET;

  if (header.num_samples == 0) {
    log_error("Stream Error: Received zero-length non-reset data packet.");
    return HEADER_INVALID;
  }

  state->samples_remaining_in_packet = header.num_samples;
  state->current_packet_format = (SampleFormat)header.format_id;
  return HEADER_DATA;
}

int64_t packet_serializer_read_chunk(
    RingBuffer *buffer, SampleChunk *target_chunk, SerializerState *state,
    bool *is_reset_event, size_t request_size_samples, bool raw_passthrough) {
  *is_reset_event = state->reset_pending;
  state->reset_pending = false;
  if (*is_reset_event)
    return 0;

  unsigned char *target_buffer = raw_passthrough
                                     ? target_chunk->final_output_data
                                     : target_chunk->raw_input_data;
  size_t capacity_bytes = raw_passthrough
                              ? target_chunk->final_output_capacity_bytes
                              : target_chunk->raw_input_capacity_bytes;
  size_t samples_read = 0;

  while (samples_read < request_size_samples) {
    if (state->samples_remaining_in_packet == 0) {
      HeaderResult result = _read_header(buffer, state);
      if (result == HEADER_INVALID)
        return -1;
      if (result == HEADER_END_OF_STREAM)
        break;
      if (result == HEADER_RESET) {
        // Samples from before the reset go out first, in a chunk of their own.
        if (samples_read > 0)
          state->reset_pending = true;
        else
          *is_reset_event = true;
        break;
      }
    }

    // A chunk holds one format only.
    if (samples_read > 0 &&
        state->current_packet_format != target_chunk->packet_sample_format)
      break;
    target_chunk->packet_sample_format = state->current_packet_format;

    size_t bytes_per_sample =
        get_bytes_per_iq_sample(state->current_packet_format);
    if (bytes_per_sample == 0)
      return -1;

    size_t samples_to_read = request_size_samples - samples_read;
    if (samples_to_read > state->samples_remaining_in_packet)
      samples_to_read = state->samples_remaining_in_packet;
    size_t capacity_samples = capacity_bytes / bytes_per_sample;
    if (samples_to_read > capacity_samples - samples_read)
      samples_to_read = capacity_samples - samples_read;
    if (samples_to_read == 0) {
      if (samples_read > 0)
        break;
      log_error("Stream Error: Target chunk buffer capacity (%zu B) too small "
                "for sample size (%zu B).",
                capacity_bytes, bytes_per_sample);
      return -1;
    }

    // Read exact payload bytes across partial ring buffer reads
    size_t bytes_to_read = samples_to_read * bytes_per_sample;
    if (_ring_buffer_read_exact(buffer,
                                target_buffer + samples_read * bytes_per_sample,
                                bytes_to_read) < bytes_to_read) {
      log_error(
          "Stream Error: Unexpected end of buffer while reading payload.");
      return -1;
    }

    state->samples_remaining_in_packet -= (uint32_t)samples_to_read;
    samples_read += samples_to_read;
  }

  return (int64_t)samples_read;
}
