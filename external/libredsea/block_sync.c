/**
 * @file block_sync.c
 * @brief IEC 62106 block synchronization and burst error correction: data bits -> groups.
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

#include "libredsea_internal.h"
#include <string.h>

#define BLOCK_LENGTH 26U
#define BLOCK_BITMASK ((1U << BLOCK_LENGTH) - 1U)
#define CHECKWORD_LENGTH 10U
#define OFFSET_COUNT 5
#define MAX_FEC_BURST_LENGTH 5U
#define MAX_SYNC_PULSE_DISTANCE_BLOCKS 6U
#define MAX_TOLERABLE_BLOCK_ERROR_PERCENT 85U
#define MAX_BLOCK_ERRORS_IN_WINDOW (MAX_TOLERABLE_BLOCK_ERROR_PERCENT / 2U) // 42 of 50 blocks

_Static_assert(RDS_OFFSET_A == 0 && RDS_OFFSET_B == 1 && RDS_OFFSET_C == 2 && RDS_OFFSET_CPRIME == 3 &&
                   RDS_OFFSET_D == 4 && RDS_OFFSET_INVALID == OFFSET_COUNT,
               "RdsOffset enum order must match offset_syndromes");

// Syndromes of the error-free IEC 62106 offset words A=0x0FC, B=0x198, C=0x168, C'=0x350, D=0x1B4.
static const uint32_t offset_syndromes[OFFSET_COUNT] = {0x3D8, 0x3D4, 0x25C, 0x3CC, 0x258};

static RdsOffset offset_for_syndrome(uint32_t syndrome) {
    for (int offset = 0; offset < OFFSET_COUNT; offset++) {
        if (offset_syndromes[offset] == syndrome)
            return (RdsOffset)offset;
    }
    return RDS_OFFSET_INVALID;
}

static RdsBlockNumber block_number_for_offset(RdsOffset offset) {
    switch (offset) {
    case RDS_OFFSET_B:
        return RDS_BLOCK_2;
    case RDS_OFFSET_C:
    case RDS_OFFSET_CPRIME:
        return RDS_BLOCK_3;
    case RDS_OFFSET_D:
        return RDS_BLOCK_4;
    default:
        return RDS_BLOCK_1;
    }
}

static RdsOffset next_offset(RdsOffset offset) {
    switch (offset) {
    case RDS_OFFSET_A:
        return RDS_OFFSET_B;
    case RDS_OFFSET_B:
        return RDS_OFFSET_C;
    case RDS_OFFSET_C:
    case RDS_OFFSET_CPRIME:
        return RDS_OFFSET_D;
    default:
        return RDS_OFFSET_A;
    }
}

static uint32_t calculate_syndrome(uint32_t block) {
    // Bottom 16 rows of the IEC 62106 parity-check matrix, reversed for k = 0..15.
    static const uint32_t parity_matrix_low[16] = {0x31B, 0x38F, 0x2A7, 0x0F7, 0x1EE, 0x3DC, 0x201, 0x1BB,
                                                   0x376, 0x355, 0x313, 0x39F, 0x287, 0x0B7, 0x16E, 0x2DC};

    // The upper 10 rows (bits 16..25) are the 10x10 identity matrix.
    uint32_t syndrome = (block >> 16) & 0x3FFU;
    for (unsigned int k = 0; k < 16; k++) {
        if ((block >> k) & 1U)
            syndrome ^= parity_matrix_low[k];
    }
    return syndrome;
}

// Precompute the error vector for every burst of length 1..5 across the 26-bit block. All 367
// patterns map to unique non-zero syndromes; shorter bursts are inserted first and take precedence.
static void build_fec_lookup(uint32_t fec_lookup[RDS_FEC_SYNDROME_COUNT]) {
    memset(fec_lookup, 0, RDS_FEC_SYNDROME_COUNT * sizeof(uint32_t));
    for (unsigned int length = 1; length <= MAX_FEC_BURST_LENGTH; length++) {
        unsigned int inner_bits = (length > 2U) ? (length - 2U) : 0U;
        for (unsigned int shift = 0; shift <= BLOCK_LENGTH - length; shift++) {
            for (unsigned int inner = 0; inner < (1U << inner_bits); inner++) {
                uint32_t pattern = 1U;
                if (length > 1U)
                    pattern |= (inner << 1U) | (1U << (length - 1U));

                uint32_t error_vector = pattern << shift;
                uint32_t syndrome = calculate_syndrome(error_vector);
                if (fec_lookup[syndrome] == 0U)
                    fec_lookup[syndrome] = error_vector;
            }
        }
    }
}

static void clear_sync_pulses(RdsBlockSync *sync) {
    for (int i = 0; i < 4; i++) {
        sync->sync_pulses[i].offset = RDS_OFFSET_INVALID;
        sync->sync_pulses[i].bit_position = 0;
    }
}

// True if `later` is a whole number of blocks (at most 6) after `earlier` with matching block order.
static bool sync_pulse_could_follow(const RdsSyncPulse *later, const RdsSyncPulse *earlier) {
    if (later->offset == RDS_OFFSET_INVALID || earlier->offset == RDS_OFFSET_INVALID)
        return false;
    uint32_t distance = later->bit_position - earlier->bit_position;
    uint32_t distance_blocks = distance / BLOCK_LENGTH;
    return distance > 0 && distance % BLOCK_LENGTH == 0 && distance_blocks <= MAX_SYNC_PULSE_DISTANCE_BLOCKS &&
           (block_number_for_offset(earlier->offset) + distance_blocks) % 4U == block_number_for_offset(later->offset);
}

// Lock on once three offset-word hits line up in the expected block sequence.
static void search_for_sync(RdsBlockSync *sync, RdsOffset offset) {
    if (offset == RDS_OFFSET_INVALID)
        return;

    memmove(&sync->sync_pulses[0], &sync->sync_pulses[1], 3 * sizeof(RdsSyncPulse));
    sync->sync_pulses[3].offset = offset;
    sync->sync_pulses[3].bit_position = sync->bit_count;

    const RdsSyncPulse *newest = &sync->sync_pulses[3];
    for (int i = 0; i < 2; i++) {
        for (int j = i + 1; j < 3; j++) {
            if (sync_pulse_could_follow(newest, &sync->sync_pulses[j]) &&
                sync_pulse_could_follow(&sync->sync_pulses[j], &sync->sync_pulses[i])) {
                sync->is_in_sync = true;
                sync->expected_offset = offset;
                memset(&sync->current_group, 0, sizeof(sync->current_group));
                return;
            }
        }
    }
}

static void lose_sync(RdsBlockSync *sync) {
    sync->is_in_sync = false;
    memset(sync->block_errors, 0, sizeof(sync->block_errors));
    sync->block_error_index = 0;
    sync->block_error_count = 0;
    sync->blocks_in_window = 0;
    clear_sync_pulses(sync);
}

static void record_block_error(RdsBlockSync *sync, bool had_errors) {
    sync->block_error_count -= sync->block_errors[sync->block_error_index];
    sync->block_errors[sync->block_error_index] = had_errors ? 1U : 0U;
    sync->block_error_count += sync->block_errors[sync->block_error_index];
    sync->block_error_index = (sync->block_error_index + 1U) % RDS_BLOCK_ERROR_WINDOW;
    if (sync->blocks_in_window < RDS_BLOCK_ERROR_WINDOW)
        sync->blocks_in_window++;
}

static void parse_group_header(RdsGroup *group) {
    group->has_pi = group->blocks[RDS_BLOCK_1].is_received;
    group->pi = group->blocks[RDS_BLOCK_1].data;
    if (group->blocks[RDS_BLOCK_2].is_received) {
        uint16_t block2 = group->blocks[RDS_BLOCK_2].data;
        group->type = (uint8_t)((block2 >> 12) & 0x0FU);
        group->is_version_b = ((block2 >> 11) & 0x01U) != 0;
    }
}

// Returns true when this block completes a group.
static bool process_block(RdsBlockSync *sync, RdsGroup *completed_group) {
    uint32_t block = sync->input_register & BLOCK_BITMASK;
    uint32_t syndrome = calculate_syndrome(block);
    RdsOffset offset = offset_for_syndrome(syndrome);

    if (!sync->is_in_sync) {
        search_for_sync(sync, offset);
        if (!sync->is_in_sync)
            return false;
    }

    // Without block 2 the group version is unknown, so accept C' in place of C.
    if (!sync->current_group.blocks[RDS_BLOCK_2].is_received && sync->expected_offset == RDS_OFFSET_C &&
        offset == RDS_OFFSET_CPRIME)
        sync->expected_offset = RDS_OFFSET_CPRIME;

    bool had_errors = (offset != sync->expected_offset);
    if (had_errors) {
        uint32_t error_vector = sync->fec_lookup[syndrome ^ offset_syndromes[sync->expected_offset]];
        if (error_vector != 0U) {
            block ^= error_vector;
            offset = sync->expected_offset;
        }
    }

    record_block_error(sync, had_errors);
    if (sync->block_error_count > MAX_BLOCK_ERRORS_IN_WINDOW) {
        lose_sync(sync);
        return false;
    }

    RdsBlock *slot = &sync->current_group.blocks[block_number_for_offset(sync->expected_offset)];
    bool is_received = (offset == sync->expected_offset);
    if (is_received) {
        slot->data = (uint16_t)(block >> CHECKWORD_LENGTH);
        slot->is_received = true;
    }

    RdsOffset following = next_offset(sync->expected_offset);
    if (sync->expected_offset == RDS_OFFSET_B && is_received) {
        bool is_version_b = ((slot->data >> 11) & 1U) != 0;
        following = is_version_b ? RDS_OFFSET_CPRIME : RDS_OFFSET_C;
    }
    sync->expected_offset = following;

    if (following != RDS_OFFSET_A)
        return false;

    *completed_group = sync->current_group;
    parse_group_header(completed_group);
    memset(&sync->current_group, 0, sizeof(sync->current_group));
    return true;
}

void rds_block_sync_init(RdsBlockSync *sync) {
    memset(sync, 0, sizeof(*sync));
    sync->bits_until_next_block = 1;
    sync->expected_offset = RDS_OFFSET_A;
    clear_sync_pulses(sync);
    build_fec_lookup(sync->fec_lookup);
}

bool rds_block_sync_push_bit(RdsBlockSync *sync, bool bit, RdsGroup *completed_group) {
    sync->input_register = (sync->input_register << 1U) | (bit ? 1U : 0U);
    sync->bit_count++;
    if (--sync->bits_until_next_block > 0)
        return false;

    // Search bit by bit until synchronized, then examine one whole block at a time.
    bool group_completed = process_block(sync, completed_group);
    sync->bits_until_next_block = sync->is_in_sync ? BLOCK_LENGTH : 1U;
    return group_completed;
}
