/**
 * @file libredsea.c
 * @brief Public decoder API: wires the demodulator, block sync and group decoder together.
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

struct RdsDecoder {
    RdsDemodulator demodulator;
    RdsBlockSync block_sync;
    RdsGroupDecoder group_decoder;
};

RdsDecoder *rds_decoder_create(float mpx_sample_rate, bool is_rbds) {
    if (!isfinite(mpx_sample_rate) || mpx_sample_rate < RDS_MIN_MPX_SAMPLE_RATE)
        return NULL;

    RdsDecoder *decoder = calloc(1, sizeof(*decoder));
    if (!decoder)
        return NULL;
    if (!rds_demodulator_init(&decoder->demodulator, mpx_sample_rate)) {
        rds_decoder_destroy(decoder);
        return NULL;
    }
    rds_block_sync_init(&decoder->block_sync);
    rds_group_decoder_init(&decoder->group_decoder, is_rbds);
    return decoder;
}

void rds_decoder_destroy(RdsDecoder *decoder) {
    if (!decoder)
        return;
    rds_demodulator_free(&decoder->demodulator);
    free(decoder);
}

static void handle_demodulated_bit(void *user_data, bool bit, float reliability) {
    RdsDecoder *decoder = user_data;
    RdsGroup group;
    if (rds_block_sync_push_bit(&decoder->block_sync, bit, reliability, &group))
        rds_group_decoder_process(&decoder->group_decoder, &group);

    // Until a PI is decoded from blocks, use one found by folding, which works deeper in the noise
    uint16_t folded_pi;
    if (!decoder->group_decoder.state.valid && rds_block_sync_get_folded_pi(&decoder->block_sync, &folded_pi))
        rds_group_decoder_set_pi(&decoder->group_decoder, folded_pi);
}

void rds_process_mpx(RdsDecoder *decoder, const float *mpx_samples, size_t sample_count) {
    if (!decoder || !mpx_samples)
        return;
    rds_demodulator_process(&decoder->demodulator, mpx_samples, sample_count, handle_demodulated_bit, decoder);
}

const RdsState *rds_get_state(const RdsDecoder *decoder) { return decoder ? &decoder->group_decoder.state : NULL; }

void rds_clear_events(RdsDecoder *decoder) {
    if (!decoder)
        return;
    RdsState *state = &decoder->group_decoder.state;
    state->tmc_event_count = 0;
    state->tdc_event_count = 0;
    state->iha_event_count = 0;
    state->rt_plus_event_count = 0;
}

bool rds_is_synchronized(const RdsDecoder *decoder) { return decoder && decoder->block_sync.is_in_sync; }

float rds_get_block_error_rate(const RdsDecoder *decoder) {
    if (!decoder || decoder->block_sync.blocks_in_window == 0)
        return 0.0f;
    return 100.0f * (float)decoder->block_sync.block_error_count / (float)decoder->block_sync.blocks_in_window;
}
