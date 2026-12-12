/**
 * @file block_sync.c
 * @brief IEC 62106 block synchronization and soft-decision error correction: data bits -> groups.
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
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define BLOCK_BITMASK ((1U << RDS_BLOCK_LENGTH) - 1U)
#define CHECKWORD_LENGTH 10U
#define OFFSET_COUNT 5
#define MAX_SYNC_PULSE_DISTANCE_BLOCKS 6U
#define MAX_TOLERABLE_BLOCK_ERROR_PERCENT 85U
#define MAX_BLOCK_ERRORS_IN_WINDOW (MAX_TOLERABLE_BLOCK_ERROR_PERCENT / 2U) // 42 of 50 blocks
// Where most blocks fail, one of them passing its checkword by chance (1 in 1024) becomes likely
// enough to put garbage on screen, so error-free blocks are only trusted below this error count.
#define MAX_LOW_BLOCK_ERRORS_IN_WINDOW 10U // of 50 blocks

// Error correction (see find_error_pattern)
#define MAX_FEC_BURST_LENGTH 5U
#define CHASE_BIT_COUNT 6U       // Least reliable bits tried in every combination
#define MAX_CORRECTION_COST 1.5f // In average bit reliabilities of the block

// PI recovery below the decoding threshold. The PI is block 1 of every group, so summing the soft
// bits modulo one group length makes its 26 positions grow steadily while changing data averages
// out. A window of the sums that reads as a valid offset A word is a PI candidate.
#define FOLDING_DECAY 0.98f           // Per group: the sums cover roughly the last 50 groups
#define FOLDED_PI_MINIMUM_MARGIN 1.0f // Weakest PI sum vs. the median of all sums
#define FOLDED_PI_CONFIRMATIONS 3U    // Identical finds in a row before the PI is trusted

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
        for (unsigned int shift = 0; shift <= RDS_BLOCK_LENGTH - length; shift++) {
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

// The cost of an error pattern is the summed reliability of the bits it flips
static float error_pattern_cost(uint32_t error_pattern, const float reliability[RDS_BLOCK_LENGTH]) {
    float cost = 0.0f;
    for (unsigned int bit = 0; bit < RDS_BLOCK_LENGTH; bit++) {
        if ((error_pattern >> bit) & 1U)
            cost += reliability[bit];
    }
    return cost;
}

static void find_least_reliable_bits(const float reliability[RDS_BLOCK_LENGTH],
                                     unsigned int positions[CHASE_BIT_COUNT]) {
    bool is_taken[RDS_BLOCK_LENGTH] = {false};
    for (unsigned int i = 0; i < CHASE_BIT_COUNT; i++) {
        int least_reliable = -1;
        for (unsigned int bit = 0; bit < RDS_BLOCK_LENGTH; bit++) {
            if (!is_taken[bit] && (least_reliable < 0 || reliability[bit] < reliability[least_reliable]))
                least_reliable = (int)bit;
        }
        is_taken[least_reliable] = true;
        positions[i] = (unsigned int)least_reliable;
    }
}

// Soft-decision correction of the block just received. The candidates are the burst error that
// matches the error syndrome and every combination of the least reliable bits that does (Chase
// decoding). The cheapest is used, but only if its cost is low: flipping bits the demodulator was
// sure of is how a miscorrection puts wrong data on screen. Returns 0 if uncorrectable.
static uint32_t find_error_pattern(const RdsBlockSync *sync, uint32_t error_syndrome) {
    float reliability[RDS_BLOCK_LENGTH]; // Index 0 is the block's last bit, like the block's bit 0
    float total_reliability = 0.0f;
    for (unsigned int bit = 0; bit < RDS_BLOCK_LENGTH; bit++) {
        // The ring's next write position holds the oldest bit, which is the block's bit 25
        unsigned int offset_from_oldest = RDS_BLOCK_LENGTH - 1U - bit;
        reliability[bit] = sync->bit_reliability[(sync->reliability_position + offset_from_oldest) % RDS_BLOCK_LENGTH];
        total_reliability += reliability[bit];
    }

    uint32_t best_pattern = sync->fec_lookup[error_syndrome];
    float best_cost = (best_pattern != 0U) ? error_pattern_cost(best_pattern, reliability) : INFINITY;

    unsigned int least_reliable[CHASE_BIT_COUNT];
    find_least_reliable_bits(reliability, least_reliable);
    for (uint32_t combination = 1; combination < (1U << CHASE_BIT_COUNT); combination++) {
        uint32_t pattern = 0;
        for (unsigned int i = 0; i < CHASE_BIT_COUNT; i++) {
            if ((combination >> i) & 1U)
                pattern |= 1U << least_reliable[i];
        }
        float cost = error_pattern_cost(pattern, reliability);
        if (cost < best_cost && calculate_syndrome(pattern) == error_syndrome) {
            best_pattern = pattern;
            best_cost = cost;
        }
    }

    float max_cost = MAX_CORRECTION_COST * total_reliability / RDS_BLOCK_LENGTH;
    return (best_cost <= max_cost) ? best_pattern : 0U;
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
    uint32_t distance_blocks = distance / RDS_BLOCK_LENGTH;
    return distance > 0 && distance % RDS_BLOCK_LENGTH == 0 && distance_blocks <= MAX_SYNC_PULSE_DISTANCE_BLOCKS &&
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

static bool is_block_error_rate_low(const RdsBlockSync *sync) {
    // Blocks not seen since sync was acquired count as errors
    unsigned int unseen_blocks = RDS_BLOCK_ERROR_WINDOW - sync->blocks_in_window;
    return sync->block_error_count + unseen_blocks <= MAX_LOW_BLOCK_ERRORS_IN_WINDOW;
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
        uint32_t error_pattern = find_error_pattern(sync, syndrome ^ offset_syndromes[sync->expected_offset]);
        if (error_pattern != 0U) {
            block ^= error_pattern;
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
        slot->is_corrected = had_errors;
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
    completed_group->has_low_error_rate = is_block_error_rate_low(sync);
    memset(&sync->current_group, 0, sizeof(sync->current_group));
    return true;
}

static int compare_floats(const void *first, const void *second) {
    float a = *(const float *)first;
    float b = *(const float *)second;
    return (a > b) - (a < b);
}

// Looks for the PI in the folded sums once per group. Each find must have every bit clearly above
// the noise and repeat at the same position several groups in a row before it is trusted.
static void search_folded_pi(RdsBlockSync *sync) {
    float magnitudes[RDS_GROUP_LENGTH];
    for (unsigned int position = 0; position < RDS_GROUP_LENGTH; position++)
        magnitudes[position] = fabsf(sync->folded_bits[position]);
    qsort(magnitudes, RDS_GROUP_LENGTH, sizeof(magnitudes[0]), compare_floats);

    float best_margin = FOLDED_PI_MINIMUM_MARGIN * magnitudes[RDS_GROUP_LENGTH / 2U];
    bool is_found = false;
    uint32_t found_block = 0;
    unsigned int found_position = 0;
    for (unsigned int position = 0; position < RDS_GROUP_LENGTH; position++) {
        uint32_t block = 0;
        float weakest = INFINITY;
        for (unsigned int bit = 0; bit < RDS_BLOCK_LENGTH; bit++) {
            float sum = sync->folded_bits[(position + bit) % RDS_GROUP_LENGTH];
            block = (block << 1U) | (sum > 0.0f ? 1U : 0U);
            weakest = fminf(weakest, fabsf(sum));
        }
        if (weakest > best_margin && calculate_syndrome(block) == offset_syndromes[RDS_OFFSET_A]) {
            is_found = true;
            found_block = block;
            found_position = position;
            best_margin = weakest;
        }
    }

    if (!is_found) {
        sync->folded_pi_confirmations = 0;
        return;
    }
    uint16_t pi = (uint16_t)(found_block >> CHECKWORD_LENGTH);
    bool is_repeat = sync->folded_pi_confirmations > 0 && pi == sync->folded_pi_candidate &&
                     found_position == sync->folded_pi_candidate_position;
    sync->folded_pi_confirmations = is_repeat ? sync->folded_pi_confirmations + 1U : 1U;
    sync->folded_pi_candidate = pi;
    sync->folded_pi_candidate_position = found_position;
}

static void fold_bit(RdsBlockSync *sync, bool bit, float reliability) {
    float *sum = &sync->folded_bits[sync->folding_position];
    *sum = *sum * FOLDING_DECAY + (bit ? reliability : -reliability);
    if (++sync->folding_position == RDS_GROUP_LENGTH) {
        sync->folding_position = 0;
        search_folded_pi(sync);
    }
}

bool rds_block_sync_get_folded_pi(const RdsBlockSync *sync, uint16_t *pi) {
    if (sync->folded_pi_confirmations < FOLDED_PI_CONFIRMATIONS)
        return false;
    *pi = sync->folded_pi_candidate;
    return true;
}

void rds_block_sync_init(RdsBlockSync *sync) {
    memset(sync, 0, sizeof(*sync));
    sync->bits_until_next_block = 1;
    sync->expected_offset = RDS_OFFSET_A;
    clear_sync_pulses(sync);
    build_fec_lookup(sync->fec_lookup);
}

bool rds_block_sync_push_bit(RdsBlockSync *sync, bool bit, float reliability, RdsGroup *completed_group) {
    sync->input_register = (sync->input_register << 1U) | (bit ? 1U : 0U);
    sync->bit_reliability[sync->reliability_position] = reliability;
    sync->reliability_position = (sync->reliability_position + 1U) % RDS_BLOCK_LENGTH;
    fold_bit(sync, bit, reliability);
    sync->bit_count++;
    if (--sync->bits_until_next_block > 0)
        return false;

    // Search bit by bit until synchronized, then examine one whole block at a time.
    bool group_completed = process_block(sync, completed_group);
    sync->bits_until_next_block = sync->is_in_sync ? RDS_BLOCK_LENGTH : 1U;
    return group_completed;
}
