/**
 * @file block_sync.c
 */

/*
 * Original Work Copyright (c) 2007-2016 Oona Räisänen OH2EIQ
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy of
 * this software and associated documentation files (the "Software"), to deal in
 * the Software without restriction, including without limitation the rights to
 * use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of
 * the Software, and to permit persons to whom the Software is furnished to do so,
 * subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS
 * FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR
 * COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
 * IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
 * CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 *
 * -----------------------------------------------------------------------------
 *
 * Modifications Copyright (C) 2026 iq_tool
 *
 * The modifications to this file are licensed under the GNU General Public License v3.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include "block_sync.h"
#include <string.h>

#define MAX_TOLERABLE_BLER 85
#define MAX_ERRORS_TOLERATED_OVER_50_BLOCKS (MAX_TOLERABLE_BLER / 2)
#define BLOCK_LENGTH 26
#define BLOCK_BITMASK ((1U << BLOCK_LENGTH) - 1U)
#define CHECKWORD_LENGTH 10
#define RDS_NUM_OFFSETS 5
#define RDS_MAX_FEC_BURST_LENGTH 5

_Static_assert(RDS_OFFSET_A == 0 && RDS_OFFSET_B == 1 && RDS_OFFSET_C == 2 &&
                   RDS_OFFSET_CPRIME == 3 && RDS_OFFSET_D == 4 && RDS_OFFSET_INVALID == RDS_NUM_OFFSETS,
               "RdsOffset enum order must match k_offset_syndromes");

// Expected 10-bit syndromes for error-free blocks (calculate_syndrome() of IEC 62106
// offset words A=0x0FC, B=0x198, C=0x168, C'=0x350, D=0x1B4).
static const uint32_t k_offset_syndromes[RDS_NUM_OFFSETS] = {
    0x3D8, // RDS_OFFSET_A
    0x3D4, // RDS_OFFSET_B
    0x25C, // RDS_OFFSET_C
    0x3CC, // RDS_OFFSET_CPRIME
    0x258  // RDS_OFFSET_D
};

static RdsOffset get_offset_for_syndrome(uint32_t syndrome) {
    switch (syndrome) {
    case 0x3D8:
        return RDS_OFFSET_A;
    case 0x3D4:
        return RDS_OFFSET_B;
    case 0x25C:
        return RDS_OFFSET_C;
    case 0x3CC:
        return RDS_OFFSET_CPRIME;
    case 0x258:
        return RDS_OFFSET_D;
    default:
        return RDS_OFFSET_INVALID;
    }
}

static uint32_t calculate_syndrome(uint32_t input_vector) {
    // Bottom 16 rows of the IEC 62106 parity-check matrix, reversed for k = 0..15.
    static const uint32_t parity_matrix_low[16] = {
        0x31B, 0x38F, 0x2A7, 0x0F7,
        0x1EE, 0x3DC, 0x201, 0x1BB,
        0x376, 0x355, 0x313, 0x39F,
        0x287, 0x0B7, 0x16E, 0x2DC
    };

    // The upper 10 rows (bits 16..25) are the 10x10 identity matrix (0x001..0x200).
    uint32_t result = (input_vector >> 16) & 0x3FFU;

    for (int k = 0; k < 16; k++) {
        if ((input_vector >> k) & 1U) {
            result ^= parity_matrix_low[k];
        }
    }

    return result;
}

static void init_fec_lookup_table(uint32_t fec_lut[RDS_FEC_SYNDROME_TABLE_SIZE]) {
    memset(fec_lut, 0, RDS_FEC_SYNDROME_TABLE_SIZE * sizeof(uint32_t));

    // Precompute error vectors for all burst lengths 1..5 across the 26-bit block.
    // All 367 patterns map to unique non-zero 10-bit syndromes; shorter bursts are
    // inserted first so they always take precedence if max burst length is ever raised.
    for (unsigned int length = 1; length <= RDS_MAX_FEC_BURST_LENGTH; length++) {
        unsigned int internal_bits = (length > 2U) ? (length - 2U) : 0U;
        unsigned int num_patterns = 1U << internal_bits;

        for (unsigned int shift = 0; shift <= BLOCK_LENGTH - length; shift++) {
            for (unsigned int p = 0; p < num_patterns; p++) {
                uint32_t pattern = 1U;
                if (length > 1U) {
                    pattern |= (p << 1U);
                    pattern |= (1U << (length - 1U));
                }

                uint32_t error_vector = pattern << shift;
                uint32_t syndrome = calculate_syndrome(error_vector);

                if (fec_lut[syndrome] == 0U) {
                    fec_lut[syndrome] = error_vector;
                }
            }
        }
    }
}

static bool correct_burst_errors(const RdsBlockStream *stream, uint32_t raw, uint32_t syndrome,
                                 RdsOffset expected_offset, uint32_t *corrected_bits) {
    if ((unsigned int)expected_offset >= RDS_NUM_OFFSETS) {
        *corrected_bits = raw;
        return false;
    }

    uint32_t error_syndrome = syndrome ^ k_offset_syndromes[expected_offset];
    uint32_t error_vector = stream->fec_lut[error_syndrome];
    if (error_vector != 0U) {
        *corrected_bits = raw ^ error_vector;
        return true;
    }

    *corrected_bits = raw;
    return false;
}

static bool sync_pulse_could_follow(const RdsSyncPulse *a, const RdsSyncPulse *b) {
    uint32_t sync_distance = a->bit_position - b->bit_position;
    return (sync_distance % BLOCK_LENGTH == 0) && (sync_distance / BLOCK_LENGTH <= 6) &&
           (a->offset != RDS_OFFSET_INVALID) && (b->offset != RDS_OFFSET_INVALID) &&
           ((rds_get_block_number_for_offset(b->offset) + sync_distance / BLOCK_LENGTH) % 4 ==
            rds_get_block_number_for_offset(a->offset));
}

static void sync_pulse_buffer_push(RdsSyncPulseBuffer *buffer, RdsOffset offset, uint32_t bitcount) {
    for (int i = 0; i < 3; i++) {
        buffer->pulses[i] = buffer->pulses[i + 1];
    }
    buffer->pulses[3].offset = offset;
    buffer->pulses[3].bit_position = bitcount;
}

static bool sync_pulse_buffer_is_sequence_found(const RdsSyncPulseBuffer *buffer) {
    const RdsSyncPulse *third = &buffer->pulses[3];
    for (int i = 0; i < 2; i++) {
        for (int j = i + 1; j < 3; j++) {
            if (sync_pulse_could_follow(third, &buffer->pulses[j]) &&
                sync_pulse_could_follow(&buffer->pulses[j], &buffer->pulses[i])) {
                return true;
            }
        }
    }
    return false;
}

void rds_block_stream_init(RdsBlockStream *stream) {
    memset(stream, 0, sizeof(RdsBlockStream));
    stream->num_bits_until_next_block = 1;
    stream->expected_offset = RDS_OFFSET_A;
    init_fec_lookup_table(stream->fec_lut);
}

static void acquire_sync(RdsBlockStream *stream, RdsOffset offset) {
    if (stream->is_in_sync)
        return;
    stream->num_bits_since_sync_lost++;

    if (offset != RDS_OFFSET_INVALID) {
        sync_pulse_buffer_push(&stream->sync_buffer, offset, stream->bitcount);
        if (sync_pulse_buffer_is_sequence_found(&stream->sync_buffer)) {
            stream->is_in_sync = true;
            stream->expected_offset = offset;
            memset(&stream->current_group, 0, sizeof(RdsGroup));
            stream->num_bits_since_sync_lost = 0;
        }
    }
}

static void find_block_in_input_register(RdsBlockStream *stream) {
    uint32_t raw = stream->input_register & BLOCK_BITMASK;
    uint32_t syndrome = calculate_syndrome(raw);
    RdsOffset offset = get_offset_for_syndrome(syndrome);

    acquire_sync(stream, offset);

    if (stream->is_in_sync) {
        if (!stream->current_group.blocks[RDS_BLOCK_2].is_received &&
            stream->expected_offset == RDS_OFFSET_C && offset == RDS_OFFSET_CPRIME) {
            stream->expected_offset = RDS_OFFSET_CPRIME;
        }

        bool had_errors = (offset != stream->expected_offset);

        if (had_errors) {
            uint32_t corrected_bits;
            if (correct_burst_errors(stream, raw, syndrome, stream->expected_offset, &corrected_bits)) {
                raw = corrected_bits;
                offset = stream->expected_offset;
            }
        }

        stream->error_sum_total -= stream->error_sum_history[stream->error_sum_index];
        stream->error_sum_history[stream->error_sum_index] = had_errors ? 1 : 0;
        stream->error_sum_total += stream->error_sum_history[stream->error_sum_index];
        stream->error_sum_index = (stream->error_sum_index + 1) % 50;

        if (stream->error_sum_total > MAX_ERRORS_TOLERATED_OVER_50_BLOCKS) {
            stream->is_in_sync = false;
            stream->error_sum_total = 0;
            memset(stream->error_sum_history, 0, sizeof(stream->error_sum_history));
            return;
        }

        RdsBlock block = {0};
        block.data_raw = raw;
        block.data = (uint16_t)(raw >> CHECKWORD_LENGTH);
        block.bitcount = stream->bitcount;
        block.had_errors = had_errors;
        block.is_received = false;

        if (offset == stream->expected_offset) {
            block.is_received = true;
            stream->current_group.blocks[rds_get_block_number_for_offset(stream->expected_offset)] = block;
        }

        RdsOffset next_offset = rds_get_next_offset(stream->expected_offset);
        if (stream->expected_offset == RDS_OFFSET_B && block.is_received) {
            next_offset = rds_get_c_offset(((block.data >> 11) & 1U) != 0);
        }
        if (next_offset == RDS_OFFSET_A) {
            stream->ready_group = stream->current_group;
            stream->has_group_ready = true;
            memset(&stream->current_group, 0, sizeof(RdsGroup));
        }

        stream->expected_offset = next_offset;
    }
}

void rds_block_stream_push_bit(RdsBlockStream *stream, bool bit) {
    stream->input_register = (stream->input_register << 1U) | (bit ? 1 : 0);
    stream->num_bits_until_next_block--;
    stream->bitcount++;

    if (stream->num_bits_until_next_block == 0) {
        find_block_in_input_register(stream);
        stream->num_bits_until_next_block = stream->is_in_sync ? BLOCK_LENGTH : 1;
    }
}

RdsGroup rds_block_stream_pop_group(RdsBlockStream *stream) {
    stream->has_group_ready = false;
    return stream->ready_group;
}
