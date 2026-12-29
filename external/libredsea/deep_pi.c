/**
 * @file deep_pi.c
 * @brief Finds the PI code of stations far too weak for the normal decoder.
 *
 * The PI code comes with every group, 11.4 times a second, and never changes. So the received signal of the last
 * 20 minutes is kept, and the products of each bit with those shortly after it are added up over all groups. Unlike
 * the bits themselves, their products do not depend on the sign that a group happens to have after differential
 * coding. One transform then rates all 65536 PI codes together with their checkwords.
 *
 * Bit timing, carrier phase and frequency offset are worked out afterwards, from the whole recording, so nothing is
 * lost while they are not known yet. This also works for mono stations, which have no pilot, and for stations whose
 * RDS signal is not locked to it.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "libredsea_internal.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define SUBCARRIER_HZ (3.0 * RDS_PILOT_HZ)
#define BIT_RATE ((double)RDS_PILOT_HZ / SAMPLES_PER_BIT)

enum {
    SAMPLES_PER_BIT = 16, // One per pilot period
    MATCHED_FILTER_TAPS = 3 * SAMPLES_PER_BIT,

    // The recording is divided into segments of 0.1 s, short enough for any carrier offset
    BITS_PER_SEGMENT = 119,
    SAMPLES_PER_SEGMENT = BITS_PER_SEGMENT * SAMPLES_PER_BIT,
    SEGMENTS_PER_MINUTE = 599,
    PILOT_AVERAGING = 200, // Segments
    PILOT_SMOOTHING = 10,  // Segments before and after

    // Search windows, in segments
    LONGEST_WINDOW = 20 * SEGMENTS_PER_MINUTE,
    SHORTEST_WINDOW = 25,
    SEARCH_INTERVAL = 20,
    RECORDING_LENGTH = LONGEST_WINDOW + SEGMENTS_PER_MINUTE / 2, // A search takes seconds, and must not be overtaken

    // Work done for each received bit while searching, about 0.1 ms on a PC
    OFFSETS_PER_BIT = 8,
    SEGMENTS_PER_BIT = 16,

    // Products of the PI block's bits and the one before it, which differential coding needs
    MAX_LAG = RDS_BLOCK_LENGTH,
    PRODUCTS_PER_BLOCK = MAX_LAG * (MAX_LAG + 1) / 2,
    PI_COUNT = 65536
};

#define MIN_PILOT_SIGMAS 3.5f       // Pilot detection, in standard deviations of noise
#define PILOT_PHASE_GAIN 0.05       // Phase correction per segment
#define MAX_SAMPLE_LEVEL 2.0f       // Relative to the average, so that one click does not outweigh many seconds
#define SAMPLE_SCALE 60.0f          // Average level of the stored 8-bit samples
#define MAX_CARRIER_OFFSET_PPM 20.0 // From the pilot's third harmonic, or from 57 kHz without a pilot
#define MAX_CLOCK_ERROR_PPM 6.0     // The bit clock should follow the carrier, but not all encoders do that
#define CARRIER_STEP_CYCLES 0.1     // Over the whole window

// Scores, in standard deviations of noise. Over a few groups noise has more outliers, so the first two rise by an
// allowance divided by the square root of the number of groups.
#define NOISE_SCORE 5.5f // What the best of all PI codes reaches in noise alone
#define NOISE_SCORE_ALLOWANCE 10.0f
#define MIN_SCORE 8.0f
#define MIN_SCORE_ALLOWANCE 20.0f
#define MIN_SHARE_OF_EXPECTED 0.75f // Of the score that fits the strength of the RDS signal
#define MIN_LEAD 1.5f               // Over the second best PI

typedef struct {
    int longest_window; // Segments
    bool is_free_running;
} SearchPlan;

// Most stations derive carrier and bit clock from the pilot, so all of the recording can be added up, which reaches
// deepest. A free-running carrier gives noise more chances, and does not keep its offset for long. The short windows
// are for stations that have just come up.
static const SearchPlan search_plans[] = {
    {LONGEST_WINDOW, false},         {100, true},  {LONGEST_WINDOW, false},
    {2 * SEGMENTS_PER_MINUTE, true}, {300, false}, {5 * SEGMENTS_PER_MINUTE, true},
};
enum { SEARCH_PLAN_COUNT = sizeof(search_plans) / sizeof(search_plans[0]) };

typedef struct {
    int8_t i, q;
} Sample;

typedef struct {
    Sample samples[SAMPLES_PER_SEGMENT];    // After the matched filter
    float complex squares[SAMPLES_PER_BIT]; // Weighted sums of the squared samples, for each bit timing
    float weight;                           // The less noise, the higher
    float complex pilot;                    // Relative to the oscillator; 0 without a pilot
    float complex carrier;                  // Subcarrier phase relative to the oscillator, from the pilot
} Segment;

typedef struct {
    double carrier_offset_ppm;
    double clock_offset_ppm;
    int bit_timing; // Samples
    float carrier_phase;
    float correlation; // Sum of the squared samples that line up
} Synchronization;

typedef struct {
    uint16_t pi;
    float score; // In standard deviations of noise
    float second_best_score;
    float noise_score; // What noise alone reaches
    float required_score;
} Candidate;

typedef enum { SEARCH_IDLE, SEARCH_CARRIER, SEARCH_CLOCK, SEARCH_PRODUCTS, SEARCH_PI } SearchState;

struct RdsDeepPi {
    // 19 kHz oscillator, following the pilot if there is one. Phases in cycles.
    double oscillator_step; // Per MPX sample
    double oscillator_phase;
    double frequency_offset; // From 19 kHz, in cycles per cycle
    double phase_offset;
    float complex pilot_sum; // Over the current segment
    float complex previous_pilot;
    float complex pilot_correlation; // Of each segment with the one before
    float pilot_power;
    int averaged_pilots;

    // The subcarrier mixed down, one value per pilot period. The raised cosine window over two periods removes the
    // audio and the pilot.
    float complex window_sum, next_window_sum;
    float complex delay_line[MATCHED_FILTER_TAPS];
    float matched_filter[MATCHED_FILTER_TAPS];
    int delay_line_fill;
    float average_power;

    Segment recording[RECORDING_LENGTH]; // Ring buffer
    int64_t sample_count;
    int64_t oldest_segment; // What came before was cleared after a decode

    // Current search
    SearchState state;
    int step;
    int search_count;
    int64_t next_search;
    int64_t first_segment;
    int window; // Segments
    Synchronization sync;
    bool is_half_bit_later;
    float products[RDS_GROUP_LENGTH][MAX_LAG + 1];
    float recent_bits[MAX_LAG + 1];
    int bit_count;
    float product_noise_power; // Of one product, summed over the bits
    float scores[PI_COUNT];
    Candidate candidate;
    Candidate best_candidate;

    float confidence[SEARCH_PLAN_COUNT];
    bool is_found;
    uint16_t found_pi;

    // For each bit of the PI block after differential coding: the PI bits that invert it, and its sign for PI 0
    uint16_t pi_masks[MAX_LAG + 1];
    int signs[MAX_LAG + 1];
};

// --- Demodulator ---

// Biphase symbol after the cosine filters of transmitter and receiver, both down to 2400 Hz (IEC 62106)
static void init_matched_filter(RdsDeepPi *deep_pi) {
    enum { FREQUENCY_STEPS = 200 };
    double taps[MATCHED_FILTER_TAPS];
    double energy = 0;
    for (int tap = 0; tap < MATCHED_FILTER_TAPS; tap++) {
        double time = (tap + 0.5 - MATCHED_FILTER_TAPS / 2) / SAMPLES_PER_BIT; // Bits
        taps[tap] = 0;
        for (int step = 0; step < FREQUENCY_STEPS; step++) {
            double frequency = 2 * (step + 0.5) / FREQUENCY_STEPS; // Relative to the bit rate
            taps[tap] += cos(M_PI * frequency / 4) * sin(M_PI * frequency / 2) * sin(2 * M_PI * frequency * time);
        }
        energy += taps[tap] * taps[tap];
    }
    for (int tap = 0; tap < MATCHED_FILTER_TAPS; tap++)
        deep_pi->matched_filter[tap] = (float)(taps[tap] / sqrt(energy));
}

// FM keeps the level of the RDS signal the same while the station fades, only the noise on it grows. So the average
// power tells how much noise there is, and with it how much a segment is worth.
static void store_sample(RdsDeepPi *deep_pi, float complex sample) {
    float power = crealf(sample * conjf(sample));
    deep_pi->average_power +=
        (power - deep_pi->average_power) / fminf((float)(deep_pi->sample_count + 1), RDS_PILOT_HZ);
    float average_level = sqrtf(deep_pi->average_power) + 1e-10f;
    float level = sqrtf(power) / average_level;
    if (level > MAX_SAMPLE_LEVEL)
        sample *= MAX_SAMPLE_LEVEL / level;
    sample *= SAMPLE_SCALE / average_level;

    Segment *segment = &deep_pi->recording[deep_pi->sample_count / SAMPLES_PER_SEGMENT % RECORDING_LENGTH];
    int position = (int)(deep_pi->sample_count++ % SAMPLES_PER_SEGMENT);
    if (position == 0)
        memset(segment->squares, 0, sizeof(segment->squares));
    Sample stored = {(int8_t)lrintf(crealf(sample)), (int8_t)lrintf(cimagf(sample))};
    segment->samples[position] = stored;
    float complex value = (float)stored.i + I * (float)stored.q;
    segment->squares[position % SAMPLES_PER_BIT] += value * value;
    if (position == SAMPLES_PER_SEGMENT - 1) {
        segment->weight = 1.0f / average_level;
        for (int timing = 0; timing < SAMPLES_PER_BIT; timing++)
            segment->squares[timing] *= segment->weight * segment->weight;
    }
}

static void apply_matched_filter(RdsDeepPi *deep_pi, float complex input) {
    memmove(deep_pi->delay_line, deep_pi->delay_line + 1, (MATCHED_FILTER_TAPS - 1) * sizeof(deep_pi->delay_line[0]));
    deep_pi->delay_line[MATCHED_FILTER_TAPS - 1] = input;
    if (deep_pi->delay_line_fill < MATCHED_FILTER_TAPS) { // Half a pulse would start the average power far too low
        deep_pi->delay_line_fill++;
        return;
    }
    float complex output = 0;
    for (int tap = 0; tap < MATCHED_FILTER_TAPS; tap++)
        output += deep_pi->delay_line[tap] * deep_pi->matched_filter[tap];
    store_sample(deep_pi, output);
}

// Once per segment. The frequencies of pilot and receiver both come from crystals, so the phase advance from one
// segment to the next can be averaged over many seconds. In noise it is random, so its average also tells whether
// there is a pilot. Without one the oscillator is left alone.
static void track_pilot(RdsDeepPi *deep_pi, Segment *segment) {
    double phase = deep_pi->phase_offset - deep_pi->frequency_offset * SAMPLES_PER_SEGMENT / 2; // Mid-segment
    float complex pilot = deep_pi->pilot_sum * cexpf(2 * (float)M_PI * I * (float)(phase - floor(phase)));
    if (deep_pi->averaged_pilots < PILOT_AVERAGING)
        deep_pi->averaged_pilots++;
    float share = 1.0f / (float)deep_pi->averaged_pilots;
    deep_pi->pilot_correlation += share * (pilot * conjf(deep_pi->previous_pilot) - deep_pi->pilot_correlation);
    deep_pi->pilot_power += share * (crealf(pilot * conjf(pilot)) - deep_pi->pilot_power);
    deep_pi->previous_pilot = pilot;

    segment->pilot = 0;
    segment->carrier = 1;
    if (cabsf(deep_pi->pilot_correlation) > MIN_PILOT_SIGMAS * sqrtf(share) * deep_pi->pilot_power) {
        segment->pilot = deep_pi->pilot_sum;
        double correction = PILOT_PHASE_GAIN * cargf(deep_pi->pilot_sum) / (2 * M_PI);
        deep_pi->oscillator_phase += correction;
        deep_pi->phase_offset += correction;
        deep_pi->frequency_offset = cargf(deep_pi->pilot_correlation) / (2 * M_PI * SAMPLES_PER_SEGMENT);
    }
    deep_pi->pilot_sum = 0;
}

// Segments whose carrier phase is known
static int64_t finished_segments(const RdsDeepPi *deep_pi) {
    return deep_pi->sample_count / SAMPLES_PER_SEGMENT - PILOT_SMOOTHING;
}

// The pilots of some stations wander. The pilot just before and after a segment tells the phase in between much
// better than a phase-locked loop, which only has the past to go by.
static void smooth_carrier(RdsDeepPi *deep_pi) {
    int64_t middle = finished_segments(deep_pi) - 1;
    if (middle < PILOT_SMOOTHING)
        return;
    float complex pilot = 0;
    for (int64_t k = middle - PILOT_SMOOTHING; k <= middle + PILOT_SMOOTHING; k++)
        pilot += deep_pi->recording[k % RECORDING_LENGTH].pilot;
    if (cabsf(pilot) == 0.0f)
        return;
    pilot /= cabsf(pilot);

    Segment *segment = &deep_pi->recording[middle % RECORDING_LENGTH];
    segment->carrier = pilot * pilot * pilot; // Third harmonic
    for (int timing = 0; timing < SAMPLES_PER_BIT; timing++)
        segment->squares[timing] *= conjf(segment->carrier * segment->carrier);
}

static void demodulate(RdsDeepPi *deep_pi, float mpx_sample) {
    if (fabsf(mpx_sample) > RDS_SPIKE_THRESHOLD)
        mpx_sample = 0;
    float phase = (float)deep_pi->oscillator_phase;
    float complex oscillator = cexpf(-2 * (float)M_PI * I * phase);
    float complex subcarrier = mpx_sample * oscillator * oscillator * oscillator;
    float rise = sinf((float)M_PI / 2 * phase); // Of the raised cosine window
    rise *= rise;
    deep_pi->window_sum += (1 - rise) * subcarrier;
    deep_pi->next_window_sum += rise * subcarrier;
    deep_pi->pilot_sum += mpx_sample * oscillator;

    deep_pi->oscillator_phase += deep_pi->oscillator_step * (1 + deep_pi->frequency_offset);
    if (deep_pi->oscillator_phase < 1)
        return;
    deep_pi->oscillator_phase -= 1;
    deep_pi->phase_offset += deep_pi->frequency_offset;
    apply_matched_filter(deep_pi, deep_pi->window_sum);
    deep_pi->window_sum = deep_pi->next_window_sum;
    deep_pi->next_window_sum = 0;

    if (deep_pi->sample_count > 0 && deep_pi->sample_count % SAMPLES_PER_SEGMENT == 0) {
        int64_t last_segment = deep_pi->sample_count / SAMPLES_PER_SEGMENT - 1;
        track_pilot(deep_pi, &deep_pi->recording[last_segment % RECORDING_LENGTH]);
        smooth_carrier(deep_pi);
    }
}

// --- Synchronization ---

static double segment_time(double segments) { return segments * BITS_PER_SEGMENT / BIT_RATE; }

static double carrier_cycles(double offset_ppm, double seconds) { return SUBCARRIER_HZ * 1e-6 * offset_ppm * seconds; }

// Samples by which the bits have moved. A faster clock brings them earlier.
static long timing_shift(double offset_ppm, double seconds) {
    return lround(-RDS_PILOT_HZ * 1e-6 * offset_ppm * seconds);
}

// Squaring removes the data. With the right offsets the squares of the whole window add up.
static void try_offsets(RdsDeepPi *deep_pi, double carrier_offset_ppm, double clock_offset_ppm) {
    float complex sums[2 * SAMPLES_PER_BIT] = {0}; // Two bits long, so that shifting needs no wrap-around
    double cycles = carrier_cycles(carrier_offset_ppm, segment_time(0.5));
    double complex rotation = cexp(-4 * M_PI * I * cycles); // Mid-segment
    double complex rotation_step = rotation * rotation;
    for (int k = 0; k < deep_pi->window; k++) {
        const Segment *segment = &deep_pi->recording[(deep_pi->first_segment + k) % RECORDING_LENGTH];
        long shift = timing_shift(clock_offset_ppm, segment_time(k + 0.5)) & (SAMPLES_PER_BIT - 1);
        float complex *shifted_sums = &sums[SAMPLES_PER_BIT - shift];
        float complex segment_rotation = (float complex)rotation;
        for (int timing = 0; timing < SAMPLES_PER_BIT; timing++)
            shifted_sums[timing] += segment->squares[timing] * segment_rotation;
        rotation *= rotation_step;
    }
    for (int timing = 0; timing < SAMPLES_PER_BIT; timing++) {
        float complex sum = sums[timing] + sums[timing + SAMPLES_PER_BIT];
        if (cabsf(sum) > deep_pi->sync.correlation)
            deep_pi->sync = (Synchronization){carrier_offset_ppm, clock_offset_ppm, timing, cargf(sum) / 2, cabsf(sum)};
    }
}

// Tries all carrier offsets, with the bit clock following the carrier. Returns true when done.
static bool search_carrier(RdsDeepPi *deep_pi) {
    double offset_step = CARRIER_STEP_CYCLES / carrier_cycles(1, segment_time(deep_pi->window));
    int steps = (int)(2 * MAX_CARRIER_OFFSET_PPM / offset_step);
    for (int k = 0; k < OFFSETS_PER_BIT && deep_pi->step <= steps; k++) {
        double offset_ppm = deep_pi->step++ * offset_step - MAX_CARRIER_OFFSET_PPM;
        try_offsets(deep_pi, offset_ppm, offset_ppm);
    }
    return deep_pi->step > steps;
}

// Tries other bit clocks with the carrier that was found. Returns true when done.
static bool search_clock(RdsDeepPi *deep_pi) {
    double offset_step = 1 / (RDS_PILOT_HZ * 1e-6 * segment_time(deep_pi->window)); // One sample over the whole window
    int steps = (int)(2 * MAX_CLOCK_ERROR_PPM / offset_step);
    double carrier_offset_ppm = deep_pi->sync.carrier_offset_ppm;
    for (int k = 0; k < OFFSETS_PER_BIT && deep_pi->step <= steps; k++)
        try_offsets(deep_pi, carrier_offset_ppm,
                    carrier_offset_ppm + deep_pi->step++ * offset_step - MAX_CLOCK_ERROR_PPM);
    return deep_pi->step > steps;
}

// --- PI ---

static uint32_t encode_pi_block(uint16_t pi) {
    const uint32_t generator = 0x5B9, offset_word_a = 0x0FC; // IEC 62106
    uint32_t remainder = (uint32_t)pi << 10;
    for (int bit = 25; bit >= 10; bit--) {
        if ((remainder >> bit) & 1U)
            remainder ^= generator << (bit - 10);
    }
    return ((uint32_t)pi << 10) | (remainder ^ offset_word_a);
}

static void init_pi_masks(RdsDeepPi *deep_pi) {
    uint32_t block_of_pi_0 = encode_pi_block(0);
    deep_pi->signs[0] = 1;
    for (int bit = 1; bit <= MAX_LAG; bit++) {
        int position = MAX_LAG - bit;
        deep_pi->signs[bit] = ((block_of_pi_0 >> position) & 1U) ? -deep_pi->signs[bit - 1] : deep_pi->signs[bit - 1];
        uint32_t mask = 0;
        for (int pi_bit = 0; pi_bit < 16; pi_bit++) {
            uint32_t inverted = encode_pi_block((uint16_t)(1U << pi_bit)) ^ block_of_pi_0;
            mask |= ((inverted >> position) & 1U) << pi_bit;
        }
        deep_pi->pi_masks[bit] = (uint16_t)(deep_pi->pi_masks[bit - 1] ^ mask);
    }
}

static void clear_products(RdsDeepPi *deep_pi) {
    memset(deep_pi->products, 0, sizeof(deep_pi->products));
    memset(deep_pi->recent_bits, 0, sizeof(deep_pi->recent_bits));
    deep_pi->bit_count = 0;
    deep_pi->product_noise_power = 0;
}

// Adds the bits of one segment to products[position][lag]: each bit of the group times the one `lag` bits later.
static void add_products(RdsDeepPi *deep_pi, int segment_index) {
    float energy = 0;
    for (int k = 0; k < BITS_PER_SEGMENT; k++) {
        int bit = segment_index * BITS_PER_SEGMENT + k;
        double seconds = bit / BIT_RATE;
        int64_t position = (int64_t)bit * SAMPLES_PER_BIT + deep_pi->sync.bit_timing +
                           timing_shift(deep_pi->sync.clock_offset_ppm, seconds);
        if (position < 0 || position >= (int64_t)deep_pi->window * SAMPLES_PER_SEGMENT)
            continue;
        const Segment *segment =
            &deep_pi->recording[(deep_pi->first_segment + position / SAMPLES_PER_SEGMENT) % RECORDING_LENGTH];
        Sample sample = segment->samples[position % SAMPLES_PER_SEGMENT];
        double cycles = carrier_cycles(deep_pi->sync.carrier_offset_ppm, seconds);
        float phase = deep_pi->sync.carrier_phase + 2 * (float)M_PI * (float)(cycles - floor(cycles));
        float complex carrier = segment->carrier * cexpf(I * phase);
        float value = segment->weight * (sample.i * crealf(carrier) + sample.q * cimagf(carrier));

        memmove(deep_pi->recent_bits + 1, deep_pi->recent_bits, MAX_LAG * sizeof(deep_pi->recent_bits[0]));
        deep_pi->recent_bits[0] = value;
        for (int lag = 1; lag <= MAX_LAG && lag <= deep_pi->bit_count; lag++)
            deep_pi->products[(deep_pi->bit_count - lag) % (int)RDS_GROUP_LENGTH][lag] +=
                value * deep_pi->recent_bits[lag];
        energy += value * value;
        deep_pi->bit_count++;
    }
    deep_pi->product_noise_power += energy * energy / BITS_PER_SEGMENT;
}

// Fast Walsh-Hadamard transform: from the sum for each mask to the score of each PI
static void transform_scores(float scores[PI_COUNT]) {
    for (int half = 1; half < PI_COUNT; half *= 2) {
        for (int start = 0; start < PI_COUNT; start += 2 * half) {
            for (int k = start; k < start + half; k++) {
                float sum = scores[k] + scores[k + half];
                scores[k + half] = scores[k] - scores[k + half];
                scores[k] = sum;
            }
        }
    }
}

// Standard deviation of a PI's score before scaling, in noise alone
static float score_noise(const RdsDeepPi *deep_pi) {
    return sqrtf(deep_pi->product_noise_power * PRODUCTS_PER_BLOCK / RDS_GROUP_LENGTH) + 1e-20f;
}

// Rates all PI codes for one position of the PI block in the group.
static void score_position(RdsDeepPi *deep_pi, int position) {
    float noise = score_noise(deep_pi);
    memset(deep_pi->scores, 0, sizeof(deep_pi->scores));
    for (int first = 0; first < MAX_LAG; first++) {
        const float *products = deep_pi->products[(position + first) % (int)RDS_GROUP_LENGTH];
        for (int second = first + 1; second <= MAX_LAG; second++) {
            float sign = (float)(deep_pi->signs[first] * deep_pi->signs[second]);
            deep_pi->scores[deep_pi->pi_masks[first] ^ deep_pi->pi_masks[second]] +=
                sign * products[second - first] / noise;
        }
    }
    transform_scores(deep_pi->scores);

    Candidate *candidate = &deep_pi->candidate;
    for (int pi = 0; pi < PI_COUNT; pi++) {
        float score = deep_pi->scores[pi];
        if (score > candidate->score) {
            candidate->second_best_score = candidate->score;
            candidate->score = score;
            candidate->pi = (uint16_t)pi;
        } else if (score > candidate->second_best_score) {
            candidate->second_best_score = score;
        }
    }
}

static Candidate new_candidate(const RdsDeepPi *deep_pi) {
    float groups = (float)(deep_pi->window * BITS_PER_SEGMENT) / RDS_GROUP_LENGTH;
    float above_noise = MIN_SCORE + MIN_SCORE_ALLOWANCE / sqrtf(groups);
    // A wrong PI that happens to match part of the block stays far below the score that fits the signal strength
    float expected = deep_pi->sync.correlation * PRODUCTS_PER_BLOCK / RDS_GROUP_LENGTH / score_noise(deep_pi);
    return (Candidate){.noise_score = NOISE_SCORE + NOISE_SCORE_ALLOWANCE / sqrtf(groups),
                       .required_score = fmaxf(above_noise, MIN_SHARE_OF_EXPECTED * expected - 1.0f)};
}

// 0 for what noise alone reaches, 1 when the PI can be trusted
static float candidate_confidence(const Candidate *candidate) {
    float score_progress =
        (candidate->score - candidate->noise_score) / (candidate->required_score - candidate->noise_score);
    float lead_progress = (candidate->score - candidate->second_best_score) / MIN_LEAD;
    return fmaxf(0.0f, fminf(1.0f, fminf(score_progress, lead_progress)));
}

// --- Search ---

static void set_state(RdsDeepPi *deep_pi, SearchState state) {
    deep_pi->state = state;
    deep_pi->step = 0;
}

static void start_search(RdsDeepPi *deep_pi, int64_t segments) {
    const SearchPlan *plan = &search_plans[deep_pi->search_count % SEARCH_PLAN_COUNT];
    int64_t available = segments - deep_pi->oldest_segment;
    deep_pi->window = available < plan->longest_window ? (int)available : plan->longest_window;
    deep_pi->first_segment = segments - deep_pi->window;
    deep_pi->next_search = segments + SEARCH_INTERVAL;
    deep_pi->sync = (Synchronization){0};
    deep_pi->best_candidate = (Candidate){0};
    deep_pi->is_half_bit_later = false;
    clear_products(deep_pi);
    if (plan->is_free_running) {
        set_state(deep_pi, SEARCH_CARRIER);
    } else {
        try_offsets(deep_pi, 0, 0);
        set_state(deep_pi, SEARCH_PRODUCTS);
    }
}

static void finish_search(RdsDeepPi *deep_pi) {
    float confidence = candidate_confidence(&deep_pi->best_candidate);
    deep_pi->confidence[deep_pi->search_count++ % SEARCH_PLAN_COUNT] = confidence;
    if (confidence >= 1.0f) {
        deep_pi->is_found = true;
        deep_pi->found_pi = deep_pi->best_candidate.pi;
        // Start over, so that the next station does not have to stand out from the copies of this one
        deep_pi->oldest_segment = deep_pi->sample_count / SAMPLES_PER_SEGMENT;
        memset(deep_pi->confidence, 0, sizeof(deep_pi->confidence));
    }
    set_state(deep_pi, SEARCH_IDLE);
}

// The matched filter output looks much the same half a bit later, so both timings are searched.
static void finish_timing(RdsDeepPi *deep_pi) {
    if (deep_pi->candidate.score > deep_pi->best_candidate.score)
        deep_pi->best_candidate = deep_pi->candidate;
    if (deep_pi->is_half_bit_later) {
        finish_search(deep_pi);
        return;
    }
    deep_pi->is_half_bit_later = true;
    deep_pi->sync.bit_timing = (deep_pi->sync.bit_timing + SAMPLES_PER_BIT / 2) % SAMPLES_PER_BIT;
    clear_products(deep_pi);
    set_state(deep_pi, SEARCH_PRODUCTS);
}

// Does a small part of the search, so that the audio never has to wait for it.
static void advance_search(RdsDeepPi *deep_pi) {
    int64_t segments = finished_segments(deep_pi);
    switch (deep_pi->state) {
    case SEARCH_IDLE:
        if (segments >= deep_pi->oldest_segment + SHORTEST_WINDOW && segments >= deep_pi->next_search)
            start_search(deep_pi, segments);
        break;
    case SEARCH_CARRIER:
        if (search_carrier(deep_pi))
            set_state(deep_pi, SEARCH_CLOCK);
        break;
    case SEARCH_CLOCK:
        if (search_clock(deep_pi))
            set_state(deep_pi, SEARCH_PRODUCTS);
        break;
    case SEARCH_PRODUCTS:
        for (int k = 0; k < SEGMENTS_PER_BIT && deep_pi->step < deep_pi->window; k++)
            add_products(deep_pi, deep_pi->step++);
        if (deep_pi->step == deep_pi->window) {
            deep_pi->candidate = new_candidate(deep_pi);
            set_state(deep_pi, SEARCH_PI);
        }
        break;
    case SEARCH_PI:
        score_position(deep_pi, deep_pi->step++);
        if (deep_pi->step == (int)RDS_GROUP_LENGTH)
            finish_timing(deep_pi);
        break;
    }
}

RdsDeepPi *rds_deep_pi_create(float mpx_sample_rate) {
    RdsDeepPi *deep_pi = calloc(1, sizeof(*deep_pi));
    if (!deep_pi)
        return NULL;
    deep_pi->oscillator_step = (double)RDS_PILOT_HZ / mpx_sample_rate;
    init_matched_filter(deep_pi);
    init_pi_masks(deep_pi);
    return deep_pi;
}

void rds_deep_pi_destroy(RdsDeepPi *deep_pi) { free(deep_pi); }

void rds_deep_pi_process(RdsDeepPi *deep_pi, const float *mpx_samples, size_t sample_count) {
    for (size_t i = 0; i < sample_count; i++) {
        int64_t bits = deep_pi->sample_count / SAMPLES_PER_BIT;
        demodulate(deep_pi, mpx_samples[i]);
        if (deep_pi->sample_count / SAMPLES_PER_BIT != bits)
            advance_search(deep_pi);
    }
}

bool rds_deep_pi_get(const RdsDeepPi *deep_pi, uint16_t *pi) {
    *pi = deep_pi->found_pi;
    return deep_pi->is_found;
}

int rds_deep_pi_copies(const RdsDeepPi *deep_pi) {
    int64_t segments = deep_pi->sample_count / SAMPLES_PER_SEGMENT - deep_pi->oldest_segment;
    if (segments > LONGEST_WINDOW)
        segments = LONGEST_WINDOW;
    return (int)(segments * BITS_PER_SEGMENT / (int)RDS_GROUP_LENGTH);
}

float rds_deep_pi_confidence(const RdsDeepPi *deep_pi) {
    float highest = 0;
    for (int plan = 0; plan < SEARCH_PLAN_COUNT; plan++)
        highest = fmaxf(highest, deep_pi->confidence[plan]);
    return highest;
}
