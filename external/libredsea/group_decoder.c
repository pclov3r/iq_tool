/**
 * @file group_decoder.c
 * @brief IEC 62106 / NRSC-4-B group decoding: error-corrected groups -> RdsState.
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
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define ODA_AID_RT_PLUS 0x4BD7

#define AF_CODE_FIRST_FREQUENCY 1
#define AF_CODE_LAST_FREQUENCY 204
#define AF_CODE_COUNT_BASE 224 // 225..249 announce 1..25 frequencies
#define AF_CODE_LAST_COUNT 249
#define AF_CODE_LF_MF_FOLLOWS 250

#define MJD_MIN_VALID 15079  // 1900-03-01, start of the IEC 62106 Annex G date conversion range
#define MJD_UNIX_EPOCH 40587 // 1970-01-01
#define MAX_LOCAL_OFFSET_HALF_HOURS 28

// --- Lookup tables ---

static const char *const rds_pty_names[32] = {
    "No PTY",          "News",           "Current affairs",       "Information",    "Sport",
    "Education",       "Drama",          "Culture",               "Science",        "Varied",
    "Pop music",       "Rock music",     "Easy listening",        "Light classical", "Serious classical",
    "Other music",     "Weather",        "Finance",               "Children's programmes", "Social affairs",
    "Religion",        "Phone-in",       "Travel",                "Leisure",        "Jazz music",
    "Country music",   "National music", "Oldies music",          "Folk music",     "Documentary",
    "Alarm test",      "Alarm"};

static const char *const rbds_pty_names[32] = {
    "No PTY",        "News",           "Information",      "Sports",         "Talk",
    "Rock",          "Classic rock",   "Adult hits",       "Soft rock",      "Top 40",
    "Country",       "Oldies",         "Soft",             "Nostalgia",      "Jazz",
    "Classical",     "Rhythm and blues", "Soft rhythm and blues", "Language", "Religious music",
    "Religious talk", "Personality",   "Public",           "College",        "Spanish talk",
    "Spanish music", "Hip hop",
    "", "", // PTY 27 and 28 are unassigned in NRSC-4-B
    "Weather",       "Emergency test", "Emergency"};

// RT+ content types (RT+ specification, Annex A)
static const char *const rt_plus_tag_names[RDS_RT_PLUS_TAG_COUNT] = {
    [0] = "Dummy",
    [1] = "Title",
    [2] = "Album",
    [3] = "Track Number",
    [4] = "Artist",
    [5] = "Composition",
    [6] = "Movement",
    [7] = "Conductor",
    [8] = "Composer",
    [9] = "Band",
    [10] = "Comment",
    [11] = "Genre",
    [12] = "News",
    [13] = "Local News",
    [14] = "Stock Market",
    [15] = "Sport",
    [16] = "Lottery",
    [17] = "Horoscope",
    [18] = "Daily Diversion",
    [19] = "Health",
    [20] = "Event",
    [21] = "Scene",
    [22] = "Cinema",
    [23] = "TV",
    [24] = "Date & Time",
    [25] = "Weather",
    [26] = "Traffic",
    [27] = "Alarm",
    [28] = "Advertisement",
    [29] = "URL",
    [30] = "Other Info",
    [31] = "Station Name (Short)",
    [32] = "Station Name (Long)",
    [33] = "Programme (Now)",
    [34] = "Programme (Next)",
    [35] = "Programme (Part)",
    [36] = "Programme (Host)",
    [37] = "Programme (Editorial Staff)",
    [38] = "Programme (Frequency)",
    [39] = "Programme (Homepage)",
    [40] = "Programme (Subchannel)",
    [41] = "Phone (Hotline)",
    [42] = "Phone (Studio)",
    [43] = "Phone (Other)",
    [44] = "SMS (Studio)",
    [45] = "SMS (Other)",
    [46] = "Email (Hotline)",
    [47] = "Email (Studio)",
    [48] = "Email (Other)",
    [49] = "MMS (Other)",
    [50] = "Chat",
    [51] = "Chat (Center)",
    [52] = "Vote (Question)",
    [53] = "Vote (Center)",
    [54] = "Unknown",
    [55] = "Unknown",
    [56] = "Private 1",
    [57] = "Private 2",
    [58] = "Private 3",
    [59] = "Place",
    [60] = "Appointment",
    [61] = "Identifier",
    [62] = "Purchase",
    [63] = "Get Data",
};

// ECC + PI country nibble (1-15) -> ISO 3166 country code
typedef struct {
    uint8_t ecc;
    const char *codes[15];
} CountryCodeEntry;

static const CountryCodeEntry country_codes[] = {
    {0xA0, {"us", "us", "us", "us", "us", "us", "us", "us", "us", "us", "us", "--", "us", "us", "--"}},
    {0xA1, {"--", "--", "--", "--", "--", "--", "--", "--", "--", "--", "ca", "ca", "ca", "ca", "gl"}},
    {0xA2, {"ai", "ag", "ec", "fk", "bb", "bz", "ky", "cr", "cu", "ar", "br", "bm", "an", "gp", "bs"}},
    {0xA3, {"bo", "co", "jm", "mq", "gf", "py", "ni", "--", "pa", "dm", "do", "cl", "gd", "tc", "gy"}},
    {0xA4, {"gt", "hn", "aw", "--", "ms", "tt", "pe", "sr", "uy", "kn", "lc", "sv", "ht", "ve", "--"}},
    {0xA5, {"--", "--", "--", "--", "--", "--", "--", "--", "--", "--", "mx", "vc", "mx", "mx", "mx"}},
    {0xA6, {"--", "--", "--", "--", "--", "--", "--", "--", "--", "--", "--", "--", "--", "--", "pm"}},
    {0xD0, {"cm", "cf", "dj", "mg", "ml", "ao", "gq", "ga", "gn", "za", "bf", "cg", "tg", "bj", "mw"}},
    {0xD1, {"na", "lr", "gh", "mr", "st", "cv", "sn", "gm", "bi", "--", "bw", "km", "tz", "et", "bg"}},
    {0xD2, {"sl", "zw", "mz", "ug", "sz", "ke", "so", "ne", "td", "gw", "zr", "ci", "tz", "zm", "--"}},
    {0xD3, {"--", "--", "eh", "--", "rw", "ls", "--", "sc", "--", "mu", "--", "sd", "--", "--", "--"}},
    {0xE0, {"de", "dz", "ad", "il", "it", "be", "ru", "ps", "al", "at", "hu", "mt", "de", "--", "eg"}},
    {0xE1, {"gr", "cy", "sm", "ch", "jo", "fi", "lu", "bg", "dk", "gi", "iq", "gb", "ly", "ro", "fr"}},
    {0xE2, {"ma", "cz", "pl", "va", "sk", "sy", "tn", "--", "li", "is", "mc", "lt", "rs", "es", "no"}},
    {0xE3, {"me", "ie", "tr", "mk", "--", "--", "--", "nl", "lv", "lb", "az", "hr", "kz", "se", "by"}},
    {0xE4, {"md", "ee", "kg", "--", "--", "ua", "ks", "pt", "si", "am", "--", "ge", "--", "--", "ba"}},
    {0xF0, {"au", "au", "au", "au", "au", "au", "au", "au", "sa", "af", "mm", "cn", "kp", "bh", "my"}},
    {0xF1, {"ki", "bt", "bd", "pk", "fj", "om", "nr", "ir", "nz", "sb", "bn", "lk", "tw", "kr", "hk"}},
    {0xF2, {"kw", "qa", "kh", "ws", "in", "mo", "vn", "ph", "jp", "sg", "mv", "id", "ae", "np", "vu"}},
    {0xF3, {"la", "th", "to", "--", "--", "--", "--", "--", "pg", "--", "ye", "--", "--", "fm", "mn"}}};

// NRSC-4-B three-letter call signs, encoded as PI 0x9950-0x9EFF
static const struct {
    uint16_t pi;
    const char *callsign;
} three_letter_callsigns[] = {
    {0x99A5, "KBW"}, {0x9992, "KOY"}, {0x9978, "WHO"}, {0x99A6, "KCY"}, {0x9993, "KPQ"}, {0x999C, "WHP"},
    {0x9990, "KDB"}, {0x9964, "KQV"}, {0x999D, "WIL"}, {0x99A7, "KDF"}, {0x9994, "KSD"}, {0x997A, "WIP"},
    {0x9950, "KEX"}, {0x9965, "KSL"}, {0x99B3, "WIS"}, {0x9951, "KFH"}, {0x9966, "KUJ"}, {0x997B, "WJR"},
    {0x9952, "KFI"}, {0x9995, "KUT"}, {0x99B4, "WJW"}, {0x9953, "KGA"}, {0x9967, "KVI"}, {0x99B5, "WJZ"},
    {0x9991, "KGB"}, {0x9968, "KWG"}, {0x997C, "WKY"}, {0x9954, "KGO"}, {0x9996, "KXL"}, {0x997D, "WLS"},
    {0x9955, "KGU"}, {0x9997, "KXO"}, {0x997E, "WLW"}, {0x9956, "KGW"}, {0x996B, "KYW"}, {0x999E, "WMC"},
    {0x9957, "KGY"}, {0x9999, "WBT"}, {0x999F, "WMT"}, {0x99AA, "KHQ"}, {0x996D, "WBZ"}, {0x9981, "WOC"},
    {0x9958, "KID"}, {0x996E, "WDZ"}, {0x99A0, "WOI"}, {0x9959, "KIT"}, {0x996F, "WEW"}, {0x9983, "WOL"},
    {0x995A, "KJR"}, {0x999A, "WGH"}, {0x9984, "WOR"}, {0x995B, "KLO"}, {0x9971, "WGL"}, {0x99A1, "WOW"},
    {0x995C, "KLZ"}, {0x9972, "WGN"}, {0x99B9, "WRC"}, {0x995D, "KMA"}, {0x9973, "WGR"}, {0x99A2, "WRR"},
    {0x995E, "KMJ"}, {0x999B, "WGY"}, {0x99A3, "WSB"}, {0x995F, "KNX"}, {0x9975, "WHA"}, {0x99A4, "WSM"},
    {0x9960, "KOA"}, {0x9976, "WHB"}, {0x9988, "WWJ"}, {0x99AB, "KOB"}, {0x9977, "WHK"}, {0x9989, "WWL"}};

// NRSC-4-B nationally/regionally linked networks: PI 0xB/D/E + area nibble + program reference byte
static const char *const linked_network_names[] = {
    [0x01] = "NPR-1",
    [0x02] = "CBC English - Radio One",
    [0x03] = "CBC English - Radio Two",
    [0x04] = "CBC French => Radio-Canada - Première Chaîne",
    [0x05] = "CBC French => Radio-Canada - Espace Musique",
    [0x06] = "CBC",
    [0x07] = "CBC",
    [0x08] = "CBC",
    [0x09] = "CBC",
    [0x0A] = "NPR-2",
    [0x0B] = "NPR-3",
    [0x0C] = "NPR-4",
    [0x0D] = "NPR-5",
    [0x0E] = "NPR-6",
};

const char *rds_get_rt_plus_tag_name(uint8_t content_type) {
    return content_type < RDS_RT_PLUS_TAG_COUNT ? rt_plus_tag_names[content_type] : "Unknown";
}

// --- Helpers ---

static bool is_tmc_application(uint16_t application_id) {
    return application_id == 0xCD46 || application_id == 0xCD47; // RDS-TMC (ALERT-C)
}

static void block_characters(uint16_t block, char characters[2]) {
    characters[0] = (char)(block >> 8);
    characters[1] = (char)(block & 0xFF);
}

// A text segment from corrected blocks, or received while many blocks fail, could be wrong, so it
// is only confirmed once the same segment arrives again with the same characters. Trusted ones are
// confirmed right away, which keeps fast-changing text such as dynamic PS working on good signals.
static bool is_segment_confirmed(RdsPendingSegment *pending, uint16_t characters, bool is_trusted) {
    bool is_confirmed = is_trusted || (pending->is_set && pending->characters == characters);
    pending->characters = characters;
    pending->is_set = true;
    return is_confirmed;
}

// Writes one segment of a text field. A changed first segment means new text, so the rest of
// the field is cleared to avoid leftover characters from the previous text. Segments that arrived
// before the first one ever did are kept.
static void update_text_segment(char *text, size_t text_size, unsigned int segment, const char *characters,
                                size_t segment_length) {
    bool has_first_segment = text[0] != '\0';
    if (segment == 0 && has_first_segment && memcmp(text, characters, segment_length) != 0)
        memset(text, 0, text_size);
    memcpy(text + segment * segment_length, characters, segment_length);
}

static void add_alternative_frequency(uint8_t code, int *frequencies, int *count, int *expected) {
    if (code > AF_CODE_COUNT_BASE && code <= AF_CODE_LAST_COUNT) {
        *expected = code - AF_CODE_COUNT_BASE;
        *count = 0;
    } else if (code >= AF_CODE_FIRST_FREQUENCY && code <= AF_CODE_LAST_FREQUENCY && *count < *expected) {
        frequencies[(*count)++] = 87500 + 100 * code;
    }
}

// AF method A pair. Code 250 means the other code is an LF/MF frequency, which is not tracked,
// so it is dropped from the expected count instead of being misread as a VHF frequency.
static void decode_alternative_frequency_pair(uint16_t block, int *frequencies, int *count, int *expected) {
    uint8_t first = (uint8_t)(block >> 8);
    uint8_t second = (uint8_t)(block & 0xFF);
    if (first == AF_CODE_LF_MF_FOLLOWS) {
        if (*expected > 0)
            (*expected)--;
        return;
    }
    add_alternative_frequency(first, frequencies, count, expected);
    add_alternative_frequency(second, frequencies, count, expected);
}

static void set_decoder_identification(RdsState *state, unsigned int segment, bool value) {
    switch (segment) {
    case 0:
        state->dynamic = value;
        break;
    case 1:
        state->compressed = value;
        break;
    case 2:
        state->binaural = value;
        break;
    default:
        state->stereo = value;
        break;
    }
}

static void set_program_type(RdsState *state, unsigned int pty) {
    const char *name = state->is_rbds ? rbds_pty_names[pty] : rds_pty_names[pty];
    snprintf(state->program_type, sizeof(state->program_type), "%s", name[0] != '\0' ? name : "Unknown");
}

static void set_country_code(RdsState *state, uint16_t pi, uint8_t ecc) {
    unsigned int country_nibble = (pi >> 12) & 0x0F;
    snprintf(state->country_code, sizeof(state->country_code), "--");
    if (country_nibble == 0)
        return;
    for (size_t i = 0; i < sizeof(country_codes) / sizeof(country_codes[0]); i++) {
        if (country_codes[i].ecc == ecc) {
            const char *code = country_codes[i].codes[country_nibble - 1];
            state->country_code[0] = (char)toupper((unsigned char)code[0]);
            state->country_code[1] = (char)toupper((unsigned char)code[1]);
            return;
        }
    }
}

static void set_rbds_callsign(RdsState *state, uint16_t pi) {
    state->callsign[0] = '\0';

    // A nibble of zero is transmitted as 0xA
    if ((pi & 0xFFF0) == 0xAFA0 && (pi & 0x000F) < 0x000A)
        pi = (uint16_t)(pi << 12);
    else if ((pi & 0xFF00) == 0xAF00)
        pi = (uint16_t)(pi << 8);
    else if ((pi & 0xF000) == 0xA000)
        pi = (uint16_t)(((pi & 0x0F00) << 4) | (pi & 0x00FF));

    unsigned int first_nibble = pi >> 12;
    if (pi >= 0x9950 && pi <= 0x9EFF) {
        for (size_t i = 0; i < sizeof(three_letter_callsigns) / sizeof(three_letter_callsigns[0]); i++) {
            if (three_letter_callsigns[i].pi == pi) {
                snprintf(state->callsign, sizeof(state->callsign), "%s", three_letter_callsigns[i].callsign);
                return;
            }
        }
    } else if (first_nibble == 0xB || first_nibble == 0xD || first_nibble == 0xE) {
        unsigned int program_reference = pi & 0x00FF;
        if (program_reference < sizeof(linked_network_names) / sizeof(linked_network_names[0]) &&
            linked_network_names[program_reference] != NULL)
            snprintf(state->callsign, sizeof(state->callsign), "%s", linked_network_names[program_reference]);
    } else if (pi >= 0x1000 && pi <= 0x994F) {
        bool is_west = pi <= 0x54A7;
        unsigned int letters = pi - (is_west ? 0x1000U : 0x54A8U); // Base-26 encoded letters
        snprintf(state->callsign, sizeof(state->callsign), "%c%c%c%c", is_west ? 'K' : 'W',
                 'A' + (letters / (26 * 26)) % 26, 'A' + (letters / 26) % 26, 'A' + letters % 26);
    }
}

// Groups 5 and 6 carry 4 payload bytes in version A (blocks 3-4) and 2 in version B (block 4).
// Returns the payload length, or 0 if a payload block is missing.
static int read_group_payload(const RdsGroup *group, uint8_t payload[4]) {
    const RdsBlock *block3 = &group->blocks[RDS_BLOCK_3];
    const RdsBlock *block4 = &group->blocks[RDS_BLOCK_4];
    if (!block4->is_received || (!group->is_version_b && !block3->is_received))
        return 0;

    int length = 0;
    if (!group->is_version_b) {
        payload[length++] = (uint8_t)(block3->data >> 8);
        payload[length++] = (uint8_t)(block3->data & 0xFF);
    }
    payload[length++] = (uint8_t)(block4->data >> 8);
    payload[length++] = (uint8_t)(block4->data & 0xFF);
    return length;
}

static bool has_blocks_3_and_4(const RdsGroup *group) {
    return group->blocks[RDS_BLOCK_3].is_received && group->blocks[RDS_BLOCK_4].is_received;
}

// --- Group decoders ---
// In version B groups block 3 repeats the PI code, so decoders that read block 3 as payload
// only accept version A.

// 0A/0B: basic tuning and switching information
static void decode_group_0_basic_tuning(RdsGroupDecoder *decoder, const RdsGroup *group) {
    RdsState *state = &decoder->state;
    uint16_t block2 = group->blocks[RDS_BLOCK_2].data;
    unsigned int segment = block2 & 0x03;

    set_decoder_identification(state, segment, (block2 >> 2) & 0x01);
    state->ta = (block2 >> 4) & 0x01;
    state->is_music = (block2 >> 3) & 0x01;

    if (!group->is_version_b && group->blocks[RDS_BLOCK_3].is_received)
        decode_alternative_frequency_pair(group->blocks[RDS_BLOCK_3].data, state->alt_freqs, &state->alt_freq_count,
                                          &decoder->alt_freq_expected);

    const RdsBlock *block4 = &group->blocks[RDS_BLOCK_4];
    bool is_trusted = group->has_low_error_rate && !group->blocks[RDS_BLOCK_2].is_corrected && !block4->is_corrected;
    if (block4->is_received &&
        is_segment_confirmed(&decoder->ps_pending_segments[segment], block4->data, is_trusted)) {
        char characters[2];
        block_characters(block4->data, characters);
        update_text_segment(state->ps_name, sizeof(state->ps_name), segment, characters, 2);
    }
}

// 1A: slow labelling codes. Only variant 0 (Extended Country Code) is decoded; 1B is radio paging.
static void decode_group_1a_slow_labelling(RdsGroupDecoder *decoder, const RdsGroup *group) {
    // The country comes from the confirmed PI, not this group's own copy of it
    RdsState *state = &decoder->state;
    if (group->is_version_b || !state->valid || !group->blocks[RDS_BLOCK_3].is_received)
        return;
    uint16_t block3 = group->blocks[RDS_BLOCK_3].data;
    unsigned int variant = (block3 >> 12) & 0x07;
    uint8_t ecc = (uint8_t)(block3 & 0xFF);
    if (variant == 0 && ecc != 0)
        set_country_code(state, state->pi_code, ecc);
}

// 2A/2B: RadioText (64 characters in version A, 32 in version B)
static void decode_group_2_radiotext(RdsGroupDecoder *decoder, const RdsGroup *group) {
    RdsState *state = &decoder->state;
    uint16_t block2 = group->blocks[RDS_BLOCK_2].data;
    unsigned int segment = block2 & 0x0F;
    int ab_flag = (block2 >> 4) & 0x01;

    if (decoder->radiotext_ab_flag != -1 && ab_flag != decoder->radiotext_ab_flag)
        memset(state->radiotext, 0, sizeof(state->radiotext));
    decoder->radiotext_ab_flag = ab_flag;

    char characters[4];
    if (!group->is_version_b) {
        if (!has_blocks_3_and_4(group))
            return;
        block_characters(group->blocks[RDS_BLOCK_3].data, &characters[0]);
        block_characters(group->blocks[RDS_BLOCK_4].data, &characters[2]);
        update_text_segment(state->radiotext, sizeof(state->radiotext), segment, characters, 4);
    } else if (group->blocks[RDS_BLOCK_4].is_received) {
        block_characters(group->blocks[RDS_BLOCK_4].data, characters);
        update_text_segment(state->radiotext, sizeof(state->radiotext), segment, characters, 2);
    }
}

// 3A: Open Data Application identification
static void decode_group_3a_oda_identification(RdsGroupDecoder *decoder, const RdsGroup *group) {
    if (group->is_version_b || !group->blocks[RDS_BLOCK_4].is_received)
        return;
    // Application group type 0 means the application is carried in 3A only. Registering it
    // would hijack group 0A (PS).
    unsigned int application_group = group->blocks[RDS_BLOCK_2].data & 0x1F;
    uint16_t application_id = group->blocks[RDS_BLOCK_4].data;
    if (application_group == 0)
        return;
    decoder->oda_application_for_group[application_group] = application_id;
    if (is_tmc_application(application_id))
        decoder->state.has_tmc = true;
}

// Modified Julian Date -> calendar date (IEC 62106 Annex G)
static void mjd_to_date(long mjd, int *year, int *month, int *day) {
    int year_offset = (int)((mjd - 15078.2) / 365.25);
    int month_offset = (int)((mjd - 14956.1 - (int)(year_offset * 365.25)) / 30.6001);
    int carry = (month_offset == 14 || month_offset == 15) ? 1 : 0;
    *day = (int)(mjd - 14956 - (int)(year_offset * 365.25) - (int)(month_offset * 30.6001));
    *year = year_offset + carry + 1900;
    *month = month_offset - 1 - carry * 12;
}

// 4A: clock time and date
static void decode_group_4a_clock_time(RdsGroupDecoder *decoder, const RdsGroup *group) {
    if (group->is_version_b || !has_blocks_3_and_4(group))
        return;
    RdsState *state = &decoder->state;
    uint16_t block2 = group->blocks[RDS_BLOCK_2].data;
    uint16_t block3 = group->blocks[RDS_BLOCK_3].data;
    uint16_t block4 = group->blocks[RDS_BLOCK_4].data;

    long mjd = ((long)(block2 & 0x03) << 15) | ((block3 >> 1) & 0x7FFF);
    int hour_utc = ((block3 & 0x01) << 4) | ((block4 >> 12) & 0x0F);
    int minute_utc = (block4 >> 6) & 0x3F;
    int offset_half_hours = block4 & 0x1F;
    int offset_sign = (block4 & 0x20) ? -1 : 1;
    if (mjd < MJD_MIN_VALID || hour_utc > 23 || minute_utc > 59 || offset_half_hours > MAX_LOCAL_OFFSET_HALF_HOURS)
        return;

    long long utc_minutes = (long long)mjd * 1440 + hour_utc * 60 + minute_utc;
    long long local_minutes = utc_minutes + offset_sign * offset_half_hours * 30;
    int year, month, day;
    mjd_to_date((long)(local_minutes / 1440), &year, &month, &day);
    int local_hour = (int)(local_minutes % 1440) / 60;
    int local_minute = (int)(local_minutes % 1440) % 60;
    int hour_12 = (local_hour % 12 == 0) ? 12 : local_hour % 12;
    const char *am_pm = local_hour >= 12 ? "PM" : "AM";

    long long utc_unix_seconds = ((long long)mjd - MJD_UNIX_EPOCH) * 86400 + utc_minutes % 1440 * 60;
    double diff_seconds = (double)(utc_unix_seconds - (long long)time(NULL));
    int diff_minutes = (int)(diff_seconds / 60.0);
    int diff_hours = diff_minutes / 60;
    diff_minutes = abs(diff_minutes % 60);

    char clock_difference[32];
    const char *sign = diff_seconds > 0 ? "+" : "-";
    if (diff_hours == 0 && diff_minutes == 0)
        snprintf(clock_difference, sizeof(clock_difference), "in sync");
    else if (diff_hours == 0)
        snprintf(clock_difference, sizeof(clock_difference), "%s%dm", sign, diff_minutes);
    else
        snprintf(clock_difference, sizeof(clock_difference), "%s%dh %02dm", sign, abs(diff_hours), diff_minutes);

    // RBDS (North America) shows month/day, RDS shows day/month
    int first = state->is_rbds ? month : day;
    int second = state->is_rbds ? day : month;
    snprintf(state->clock_time, sizeof(state->clock_time),
             "Date=%02d/%02d/%02d | Time=%02d:%02d %s | Offset=%+.1fh | SysClkDiff=%s", first, second, year % 100,
             hour_12, local_minute, am_pm, offset_sign * offset_half_hours / 2.0, clock_difference);
}

// 5A/5B: Transparent Data Channel
static void decode_group_5_transparent_data(RdsGroupDecoder *decoder, const RdsGroup *group) {
    RdsState *state = &decoder->state;
    if (state->tdc_event_count >= RDS_MAX_EVENTS)
        return;
    RdsTdcEvent *event = &state->tdc_events[state->tdc_event_count];
    event->data_length = read_group_payload(group, event->data);
    if (event->data_length == 0)
        return;
    event->channel = group->blocks[RDS_BLOCK_2].data & 0x1F;
    state->tdc_event_count++;
}

// 6A/6B: In-House Applications
static void decode_group_6_in_house_application(RdsGroupDecoder *decoder, const RdsGroup *group) {
    RdsState *state = &decoder->state;
    if (state->iha_event_count >= RDS_MAX_EVENTS)
        return;
    RdsIhaEvent *event = &state->iha_events[state->iha_event_count];
    event->data_length = read_group_payload(group, event->data);
    if (event->data_length == 0)
        return;
    event->address = group->blocks[RDS_BLOCK_2].data & 0x1F;
    state->iha_event_count++;
}

static RdsTmcEvent *add_tmc_event(RdsState *state, uint16_t first_block3, uint16_t location_id) {
    if (state->tmc_event_count >= RDS_MAX_EVENTS)
        return NULL;
    RdsTmcEvent *event = &state->tmc_events[state->tmc_event_count++];
    memset(event, 0, sizeof(*event));
    event->location_id = location_id;
    event->event_code = first_block3 & 0x07FF;
    event->extent = (first_block3 >> 11) & 0x07;
    event->direction = (first_block3 >> 14) & 0x01;
    event->event_description = rds_get_tmc_event_description(event->event_code);
    return event;
}

// Free-format fields of a multi-group message (ISO 14819-1): a 4-bit label followed by data
static void decode_tmc_free_format(const RdsGroupDecoder *decoder, RdsTmcEvent *event) {
    static const int field_sizes[16] = {3, 3, 5, 5, 5, 8, 8, 8, 8, 11, 16, 16, 16, 16, 0, 0};
    enum { LABEL_DURATION = 0, LABEL_CONTROL_CODE = 1, LABEL_SUPPLEMENTARY = 6 };
    enum { CONTROL_CODE_SET_DIVERSION = 5 };

    uint8_t bits[4 * 28];
    int bit_count = 0;
    for (int part = 1; part < 5; part++) {
        if (!decoder->tmc_message_part_received[part])
            continue;
        uint16_t block3 = decoder->tmc_message_parts[part][0];
        uint16_t block4 = decoder->tmc_message_parts[part][1];
        for (int bit = 11; bit >= 0; bit--)
            bits[bit_count++] = (block3 >> bit) & 1;
        for (int bit = 15; bit >= 0; bit--)
            bits[bit_count++] = (block4 >> bit) & 1;
    }

    int position = 0;
    while (position + 4 <= bit_count) {
        int label = (bits[position] << 3) | (bits[position + 1] << 2) | (bits[position + 2] << 1) | bits[position + 3];
        position += 4;
        int field_size = field_sizes[label];
        if (position + field_size > bit_count)
            break;

        uint16_t value = 0;
        for (int i = 0; i < field_size; i++)
            value = (uint16_t)((value << 1) | bits[position++]);

        if (label == LABEL_DURATION && value == 0)
            break; // Padding: end of free-format data
        if (label == LABEL_DURATION)
            event->duration = value;
        else if (label == LABEL_CONTROL_CODE && value == CONTROL_CODE_SET_DIVERSION)
            event->diversion_advised = true;
        else if (label == LABEL_SUPPLEMENTARY)
            event->supplementary_code = value;
    }
}

static void clear_tmc_message(RdsGroupDecoder *decoder) {
    memset(decoder->tmc_message_part_received, 0, sizeof(decoder->tmc_message_part_received));
}

static void decode_tmc_multi_group(RdsGroupDecoder *decoder, uint8_t continuity_index, uint16_t block3,
                                   uint16_t block4) {
    if (decoder->tmc_continuity_index != continuity_index && continuity_index != 0)
        clear_tmc_message(decoder);
    decoder->tmc_continuity_index = continuity_index;

    bool is_first_group = (block3 >> 15) & 0x01;
    bool is_second_group = (block3 >> 14) & 0x01;
    unsigned int groups_remaining = (block3 >> 12) & 0x03;
    unsigned int part = 0;
    bool is_last_group = false;
    if (!is_first_group) {
        part = is_second_group ? 1 : 4 - groups_remaining;
        is_last_group = (groups_remaining == 0);
    }
    decoder->tmc_message_parts[part][0] = block3;
    decoder->tmc_message_parts[part][1] = block4;
    decoder->tmc_message_part_received[part] = true;

    if (!is_last_group)
        return;
    if (decoder->tmc_message_part_received[0]) {
        RdsTmcEvent *event =
            add_tmc_event(&decoder->state, decoder->tmc_message_parts[0][0], decoder->tmc_message_parts[0][1]);
        if (event)
            decode_tmc_free_format(decoder, event);
    }
    clear_tmc_message(decoder);
}

// 8A: Traffic Message Channel. Only user messages are decoded, not tuning information.
static void decode_tmc(RdsGroupDecoder *decoder, const RdsGroup *group) {
    if (group->is_version_b || !has_blocks_3_and_4(group))
        return;
    uint16_t block2 = group->blocks[RDS_BLOCK_2].data;
    uint16_t block3 = group->blocks[RDS_BLOCK_3].data;
    uint16_t block4 = group->blocks[RDS_BLOCK_4].data;
    bool is_tuning_information = (block2 >> 4) & 0x01;
    bool is_single_group = (block2 >> 3) & 0x01;
    uint8_t low_bits = block2 & 0x07; // Duration and persistence (single group) or continuity index

    if (is_tuning_information)
        return;
    if (!is_single_group) {
        decode_tmc_multi_group(decoder, low_bits, block3, block4);
        return;
    }
    RdsTmcEvent *event = add_tmc_event(&decoder->state, block3, block4);
    if (event) {
        event->diversion_advised = (block3 >> 15) & 0x01;
        event->duration = low_bits;
    }
}

// 10A: Program Type Name
static void decode_group_10a_program_type_name(RdsGroupDecoder *decoder, const RdsGroup *group) {
    if (group->is_version_b)
        return;
    RdsState *state = &decoder->state;
    uint16_t block2 = group->blocks[RDS_BLOCK_2].data;
    unsigned int segment = block2 & 0x01;
    int ab_flag = (block2 >> 4) & 0x01;

    if (decoder->pty_name_ab_flag != -1 && ab_flag != decoder->pty_name_ab_flag)
        memset(state->pty_name, 0, sizeof(state->pty_name));
    decoder->pty_name_ab_flag = ab_flag;

    if (!has_blocks_3_and_4(group))
        return;
    char characters[4];
    block_characters(group->blocks[RDS_BLOCK_3].data, &characters[0]);
    block_characters(group->blocks[RDS_BLOCK_4].data, &characters[2]);
    update_text_segment(state->pty_name, sizeof(state->pty_name), segment, characters, 4);
}

// RT+ (ODA 0x4BD7): up to two tags marking substrings of the current RadioText
static void add_rt_plus_tag(RdsState *state, unsigned int content_type, unsigned int start, unsigned int length) {
    if (content_type == 0 || start + length > 64 || state->rt_plus_event_count >= RDS_MAX_EVENTS)
        return;
    RdsRtPlusEvent *event = &state->rt_plus_events[state->rt_plus_event_count++];
    event->content_type = (uint8_t)content_type;
    memcpy(event->text, state->radiotext + start, length);
    event->text[length] = '\0';
}

static void decode_rt_plus(RdsGroupDecoder *decoder, const RdsGroup *group) {
    if (group->is_version_b || !group->blocks[RDS_BLOCK_3].is_received)
        return;
    uint16_t block2 = group->blocks[RDS_BLOCK_2].data;
    uint16_t block3 = group->blocks[RDS_BLOCK_3].data;

    add_rt_plus_tag(&decoder->state, ((block2 & 0x07U) << 3) | ((block3 >> 13) & 0x07U), (block3 >> 7) & 0x3FU,
                    ((block3 >> 1) & 0x3FU) + 1U);

    if (group->blocks[RDS_BLOCK_4].is_received) {
        uint16_t block4 = group->blocks[RDS_BLOCK_4].data;
        add_rt_plus_tag(&decoder->state, ((block3 & 0x01U) << 5) | ((block4 >> 11) & 0x1FU), (block4 >> 5) & 0x3FU,
                        (block4 & 0x1FU) + 1U);
    }
}

static int find_or_add_eon_network(RdsGroupDecoder *decoder, uint16_t pi) {
    RdsEonNetwork *networks = decoder->state.eon_networks;
    int free_index = -1;
    for (int i = 0; i < RDS_MAX_EON_NETWORKS; i++) {
        if (networks[i].is_valid && networks[i].pi == pi)
            return i;
        if (!networks[i].is_valid && free_index < 0)
            free_index = i;
    }
    if (free_index >= 0) {
        RdsEonNetwork *network = &networks[free_index];
        memset(network, 0, sizeof(*network));
        network->is_valid = true;
        network->pi = pi;
        memset(network->ps, ' ', sizeof(network->ps) - 1);
        memset(&decoder->eon_assembly[free_index], 0, sizeof(decoder->eon_assembly[free_index]));
    }
    return free_index;
}

// 14A/14B: Enhanced Other Networks information
static void decode_group_14_enhanced_other_networks(RdsGroupDecoder *decoder, const RdsGroup *group) {
    if (!group->blocks[RDS_BLOCK_4].is_received)
        return;
    int network_index = find_or_add_eon_network(decoder, group->blocks[RDS_BLOCK_4].data);
    if (network_index < 0)
        return;
    RdsEonNetwork *network = &decoder->state.eon_networks[network_index];
    RdsEonAssembly *assembly = &decoder->eon_assembly[network_index];
    uint16_t block2 = group->blocks[RDS_BLOCK_2].data;

    network->tp = (block2 >> 4) & 0x01;
    if (group->is_version_b) {
        network->ta = (block2 >> 3) & 0x01;
        network->has_data = true;
        return;
    }
    if (!group->blocks[RDS_BLOCK_3].is_received)
        return;

    uint16_t block3 = group->blocks[RDS_BLOCK_3].data;
    unsigned int variant = block2 & 0x0F;
    switch (variant) {
    case 0:
    case 1:
    case 2:
    case 3: {
        uint8_t characters[2] = {(uint8_t)(block3 >> 8), (uint8_t)(block3 & 0xFF)};
        for (int i = 0; i < 2; i++)
            network->ps[2 * variant + i] = (characters[i] >= 0x20 && characters[i] <= 0x7E) ? (char)characters[i] : ' ';
        assembly->ps_segment_received[variant] = true;
        if (assembly->ps_segment_received[0] && assembly->ps_segment_received[1] &&
            assembly->ps_segment_received[2] && assembly->ps_segment_received[3])
            network->has_data = true;
        break;
    }
    case 4:
        decode_alternative_frequency_pair(block3, network->alt_freqs, &network->alt_freq_count,
                                          &assembly->alt_freq_expected);
        if (assembly->alt_freq_expected > 0 && network->alt_freq_count == assembly->alt_freq_expected)
            network->has_data = true;
        break;
    case 5:
    case 6:
    case 7:
    case 8:
    case 9: {
        uint8_t mapped_frequency = block3 & 0xFF;
        if (mapped_frequency >= AF_CODE_FIRST_FREQUENCY && mapped_frequency <= AF_CODE_LAST_FREQUENCY) {
            network->mapped_freq_khz = 87500 + 100 * mapped_frequency;
            network->has_data = true;
        }
        break;
    }
    case 13:
        network->pty = (block3 >> 11) & 0x1F;
        network->ta = block3 & 0x01;
        network->has_data = true;
        break;
    default:
        break;
    }
}

// 15B: fast basic tuning and switching information. 15A (RDS2 long PS) is not decoded.
static void decode_group_15b_fast_basic_tuning(RdsGroupDecoder *decoder, const RdsGroup *group) {
    if (!group->is_version_b)
        return;
    RdsState *state = &decoder->state;
    uint16_t block2 = group->blocks[RDS_BLOCK_2].data;
    set_decoder_identification(state, block2 & 0x03, (block2 >> 2) & 0x01);
    state->ta = (block2 >> 4) & 0x01;
    state->is_music = (block2 >> 3) & 0x01;
}

void rds_group_decoder_init(RdsGroupDecoder *decoder, bool is_rbds) {
    memset(decoder, 0, sizeof(*decoder));
    decoder->state.is_rbds = is_rbds;
    decoder->radiotext_ab_flag = -1;
    decoder->pty_name_ab_flag = -1;
}

void rds_group_decoder_set_pi(RdsGroupDecoder *decoder, uint16_t pi) {
    RdsState *state = &decoder->state;
    state->pi_code = pi;
    state->valid = true;
    if (state->is_rbds)
        set_rbds_callsign(state, pi);
}

void rds_group_decoder_process(RdsGroupDecoder *decoder, const RdsGroup *group) {
    RdsState *state = &decoder->state;
    // The PI repeats in every group, so it can afford to be strict: it is set once two error-free
    // receptions in a row agree. A garbage block passes its checkword about once in 1024 tries, and
    // after a bit slip corrected blocks can come out wrong the same way group after group.
    if (group->has_pi && !group->blocks[RDS_BLOCK_1].is_corrected) {
        if (decoder->has_previous_pi && decoder->previous_pi == group->pi)
            rds_group_decoder_set_pi(decoder, group->pi);
        decoder->previous_pi = group->pi;
        decoder->has_previous_pi = true;
    }
    if (!group->blocks[RDS_BLOCK_2].is_received)
        return;

    uint16_t block2 = group->blocks[RDS_BLOCK_2].data;
    state->tp = (block2 >> 10) & 0x01;
    set_program_type(state, (block2 >> 5) & 0x1F);

    // A group type registered to an Open Data Application carries that application's data instead
    uint16_t application_id = decoder->oda_application_for_group[(group->type << 1) | group->is_version_b];
    if (application_id != 0) {
        if (is_tmc_application(application_id))
            decode_tmc(decoder, group);
        else if (application_id == ODA_AID_RT_PLUS)
            decode_rt_plus(decoder, group);
        return;
    }

    switch (group->type) {
    case 0:
        decode_group_0_basic_tuning(decoder, group);
        break;
    case 1:
        decode_group_1a_slow_labelling(decoder, group);
        break;
    case 2:
        decode_group_2_radiotext(decoder, group);
        break;
    case 3:
        decode_group_3a_oda_identification(decoder, group);
        break;
    case 4:
        decode_group_4a_clock_time(decoder, group);
        break;
    case 5:
        decode_group_5_transparent_data(decoder, group);
        break;
    case 6:
        decode_group_6_in_house_application(decoder, group);
        break;
    case 8:
        decode_tmc(decoder, group);
        break;
    case 10:
        decode_group_10a_program_type_name(decoder, group);
        break;
    case 14:
        decode_group_14_enhanced_other_networks(decoder, group);
        break;
    case 15:
        decode_group_15b_fast_basic_tuning(decoder, group);
        break;
    default:
        break; // 7A paging, 9A emergency warning and unregistered ODA groups are not decoded
    }
}
