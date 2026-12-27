/**
 * @file atsc_rs.c
 * @brief Decoder for ATSC's Reed-Solomon (207,187) code.
 *
 * This is the general purpose decoder of Phil Karn's libfec with the parameters
 * of this code filled in and the support for erasures left out, plus an encoder
 * and a decoder for soft bits.
 */

/*
 * Original Work:
 *
 * General purpose Reed-Solomon decoder for 8-bit symbols or less
 * Copyright 2002, 2003, 2004 Phil Karn, KA9Q
 * May be used under the terms of the GNU Lesser General Public License (LGPL)
 *
 * Taken from https://github.com/fblomqvi/libfec, commit c5d935f, which adds
 * fixes to the decoder. That is released under version 2.1 of the LGPL, whose
 * section 3 permits use under the GNU General Public License instead.
 *
 * -----------------------------------------------------------------------------
 *
 * Modifications Copyright (C) 2026 iq_tool
 *
 * This file as modified is licensed under the GNU General Public License v3.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include "atsc_internal.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

enum {
  FIELD_POLYNOMIAL = 0x11d, // field generator polynomial coefficients
  BLOCK_LENGTH = 255,       // symbols per block before shortening
  // Padding bytes at front of shortened block
  PADDING = BLOCK_LENGTH - SEGMENT_BYTES,
  INDEX_OF_ZERO = BLOCK_LENGTH // log(zero) = -inf
};

// Galois field lookup tables, from index (log) form to polynomial form and back
static uint8_t alpha_to[BLOCK_LENGTH + 1];
static uint8_t index_of[BLOCK_LENGTH + 1];
// Code generator in index form, highest power first, without the leading 1. Its
// roots are alpha**0 and up.
static uint8_t generator[PARITY_BYTES];

enum {
  CHECKS = PARITY_BYTES * 8, // one for each parity bit
  WORDS = (CODEWORD_BITS + 63) / 64
};
// In every codeword, each check has an even count of ones among its bits.
typedef uint64_t BitSet[WORDS];
static BitSet parity_checks[CHECKS];

static void init_parity_checks(void) {
  for (int bit = 0; bit < CODEWORD_BITS; bit++) {
    uint8_t codeword[SEGMENT_BYTES] = {0};
    codeword[bit / 8] = (uint8_t)(0x80 >> bit % 8);
    if (bit < PACKET_DATA * 8)
      atsc_rs_parity(codeword, codeword + PACKET_DATA);
    for (int check = 0; check < CHECKS; check++)
      if (bit_at(codeword, PACKET_DATA * 8 + check))
        parity_checks[check][bit / 64] |= UINT64_C(1) << bit % 64;
  }
}

void atsc_rs_init(void) {
  index_of[0] = INDEX_OF_ZERO;
  alpha_to[INDEX_OF_ZERO] = 0; // alpha**-inf = 0
  int shift_register = 1;
  for (int i = 0; i < BLOCK_LENGTH; i++) {
    index_of[shift_register] = (uint8_t)i;
    alpha_to[i] = (uint8_t)shift_register;
    shift_register <<= 1;
    if (shift_register & (BLOCK_LENGTH + 1))
      shift_register ^= FIELD_POLYNOMIAL;
  }

  uint8_t product[PARITY_BYTES + 1] = {1};
  for (int root = 0; root < PARITY_BYTES; root++)
    for (int k = root + 1; k > 0; k--)
      if (product[k - 1] != 0)
        product[k] ^=
            alpha_to[(index_of[product[k - 1]] + root) % BLOCK_LENGTH];
  for (int k = 0; k < PARITY_BYTES; k++)
    generator[k] = index_of[product[k + 1]];
  init_parity_checks();
}

// x modulo BLOCK_LENGTH, without a slow divide
static inline int modulo_block(int x) {
  while (x >= BLOCK_LENGTH) {
    x -= BLOCK_LENGTH;
    x = (x >> 8) + (x & BLOCK_LENGTH);
  }
  return x;
}

// Form the syndromes; i.e., evaluate data(x) at roots of g(x). Returns false if
// they are all zero: data[] is a codeword and there are no errors to correct.
static bool form_syndromes(const uint8_t *data,
                           uint8_t syndromes[PARITY_BYTES]) {
  for (int i = 0; i < PARITY_BYTES; i++)
    syndromes[i] = data[0];
  for (int j = 1; j < SEGMENT_BYTES; j++)
    for (int i = 0; i < PARITY_BYTES; i++)
      syndromes[i] =
          syndromes[i] == 0
              ? data[j]
              : data[j] ^ alpha_to[modulo_block(index_of[syndromes[i]] + i)];

  int any_error = 0;
  for (int i = 0; i < PARITY_BYTES; i++)
    any_error |= syndromes[i];
  return any_error != 0;
}

// Berlekamp-Massey algorithm to determine the error locator polynomial lambda,
// from the syndromes in index form. Leaves lambda in index form and returns its
// degree.
static int locate_errors(const uint8_t syndrome_index[PARITY_BYTES],
                         uint8_t lambda[PARITY_BYTES + 1]) {
  uint8_t previous[PARITY_BYTES + 1], updated[PARITY_BYTES + 1];
  memset(lambda, 0, PARITY_BYTES + 1);
  lambda[0] = 1;
  for (int i = 0; i <= PARITY_BYTES; i++)
    previous[i] = index_of[lambda[i]];

  int degree = 0;
  for (int step = 1; step <= PARITY_BYTES; step++) {
    // Compute discrepancy at this step in poly-form
    uint8_t discrepancy = 0;
    for (int i = 0; i < step; i++)
      if (lambda[i] != 0 && syndrome_index[step - i - 1] != INDEX_OF_ZERO)
        discrepancy ^= alpha_to[modulo_block(index_of[lambda[i]] +
                                             syndrome_index[step - i - 1])];
    discrepancy = index_of[discrepancy]; // index form
    if (discrepancy == INDEX_OF_ZERO) {
      // previous(x) <-- x * previous(x)
      memmove(&previous[1], previous, PARITY_BYTES);
      previous[0] = INDEX_OF_ZERO;
      continue;
    }
    // updated(x) <-- lambda(x) - discrepancy * x * previous(x)
    updated[0] = lambda[0];
    for (int i = 0; i < PARITY_BYTES; i++)
      updated[i + 1] =
          previous[i] == INDEX_OF_ZERO
              ? lambda[i + 1]
              : lambda[i + 1] ^
                    alpha_to[modulo_block(discrepancy + previous[i])];
    if (2 * degree <= step - 1) {
      degree = step - degree;
      // previous(x) <-- inv(discrepancy) * lambda(x)
      for (int i = 0; i <= PARITY_BYTES; i++)
        previous[i] = lambda[i] == 0
                          ? INDEX_OF_ZERO
                          : (uint8_t)modulo_block(index_of[lambda[i]] -
                                                  discrepancy + BLOCK_LENGTH);
    } else {
      // previous(x) <-- x * previous(x)
      memmove(&previous[1], previous, PARITY_BYTES);
      previous[0] = INDEX_OF_ZERO;
    }
    memcpy(lambda, updated, PARITY_BYTES + 1);
  }

  // Convert lambda to index form and compute deg(lambda(x))
  int lambda_degree = 0;
  for (int i = 0; i <= PARITY_BYTES; i++) {
    lambda[i] = index_of[lambda[i]];
    if (lambda[i] != INDEX_OF_ZERO)
      lambda_degree = i;
  }
  return lambda_degree;
}

// Find roots of the error locator polynomial by Chien search. Root i, in index
// form, stands for an error at position i - 1 of the block. Returns false if
// the errors are uncorrectable.
static bool find_roots(const uint8_t lambda[PARITY_BYTES + 1],
                       int lambda_degree, int roots[PARITY_BYTES]) {
  uint8_t terms[PARITY_BYTES + 1];
  memcpy(terms, lambda, sizeof terms);
  int count = 0; // number of roots of lambda(x)
  for (int i = 1; i <= BLOCK_LENGTH && count < lambda_degree; i++) {
    uint8_t sum = 1; // lambda[0] is always 0
    for (int j = lambda_degree; j > 0; j--)
      if (terms[j] != INDEX_OF_ZERO) {
        terms[j] = (uint8_t)modulo_block(terms[j] + j);
        sum ^= alpha_to[terms[j]];
      }
    if (sum != 0)
      continue; // not a root
    if (i - 1 < PADDING)
      return false; // impossible error location
    roots[count++] = i;
  }
  // deg(lambda) unequal to number of roots => uncorrectable error detected. So
  // is a degree of zero, as the syndrome is non-zero.
  return lambda_degree > 0 && count == lambda_degree;
}

// Compute the error values correction[] in poly-form.
static void evaluate_errors(const uint8_t syndrome_index[PARITY_BYTES],
                            const uint8_t lambda[PARITY_BYTES + 1],
                            int lambda_degree, const int roots[PARITY_BYTES],
                            uint8_t correction[PARITY_BYTES]) {
  // Compute error evaluator poly omega(x) = syndrome(x)*lambda(x) (modulo
  // x**PARITY_BYTES), in index form.
  uint8_t omega[PARITY_BYTES];
  for (int i = 0; i < lambda_degree; i++) {
    uint8_t sum = 0;
    for (int j = i; j >= 0; j--)
      if (syndrome_index[i - j] != INDEX_OF_ZERO && lambda[j] != INDEX_OF_ZERO)
        sum ^= alpha_to[modulo_block(syndrome_index[i - j] + lambda[j])];
    omega[i] = index_of[sum];
  }

  // With X the location of the error:
  // numerator1 = omega(inv(X)), numerator2 = inv(X)**-1 and
  // denominator = the derivative of lambda at inv(X), the first and last in
  // poly-form
  for (int error = 0; error < lambda_degree; error++) {
    uint8_t numerator1 = 0, denominator = 0;
    for (int i = 0; i < lambda_degree; i++)
      if (omega[i] != INDEX_OF_ZERO)
        numerator1 ^= alpha_to[modulo_block(omega[i] + i * roots[error])];
    int numerator2 = BLOCK_LENGTH - roots[error];
    // lambda[i+1] for i even is the formal derivative of lambda[i]
    for (int i = 0; i < PARITY_BYTES && i <= lambda_degree; i += 2)
      if (lambda[i + 1] != INDEX_OF_ZERO)
        denominator ^= alpha_to[modulo_block(lambda[i + 1] + i * roots[error])];
    correction[error] =
        numerator1 == 0
            ? 0
            : alpha_to[modulo_block(index_of[numerator1] + numerator2 +
                                    BLOCK_LENGTH - index_of[denominator])];
  }
}

// Whether the syndrome of the 'error' matches that of the received word.
static bool errors_match(const uint8_t syndromes[PARITY_BYTES], int count,
                         const int roots[PARITY_BYTES],
                         const uint8_t correction[PARITY_BYTES]) {
  for (int i = 0; i < PARITY_BYTES; i++) {
    uint8_t sum = 0;
    for (int j = 0; j < count; j++)
      if (correction[j])
        sum ^= alpha_to[modulo_block(index_of[correction[j]] +
                                     i * (BLOCK_LENGTH - roots[j]))];
    if (sum != syndromes[i])
      return false;
  }
  return true;
}

void atsc_rs_parity(const uint8_t data[PACKET_DATA],
                    uint8_t parity[PARITY_BYTES]) {
  memset(parity, 0, PARITY_BYTES);
  for (int k = 0; k < PACKET_DATA; k++) {
    int feedback = index_of[data[k] ^ parity[0]];
    memmove(parity, parity + 1, PARITY_BYTES - 1);
    parity[PARITY_BYTES - 1] = 0;
    for (int j = 0; feedback != INDEX_OF_ZERO && j < PARITY_BYTES; j++)
      parity[j] ^= alpha_to[modulo_block(feedback + generator[j])];
  }
}

int atsc_rs_decode(uint8_t codeword[SEGMENT_BYTES]) {
  // The syndromes in poly-form and index form
  uint8_t syndromes[PARITY_BYTES], syndrome_index[PARITY_BYTES];
  uint8_t lambda[PARITY_BYTES + 1], correction[PARITY_BYTES];
  int roots[PARITY_BYTES];

  if (!form_syndromes(codeword, syndromes))
    return 0;
  for (int i = 0; i < PARITY_BYTES; i++)
    syndrome_index[i] = index_of[syndromes[i]];
  int count = locate_errors(syndrome_index, lambda);
  if (!find_roots(lambda, count, roots))
    return -1;
  evaluate_errors(syndrome_index, lambda, count, roots, correction);
  if (!errors_match(syndromes, count, roots, correction))
    return -1;

  // Apply error to data
  int corrected_bits = 0;
  for (int j = 0; j < count; j++) {
    codeword[roots[j] - 1 - PADDING] ^= correction[j];
    corrected_bits += __builtin_popcount(correction[j]);
  }
  return corrected_bits;
}

// --- Soft bits ---

enum {
  FREE_BITS = CODEWORD_BITS - CHECKS,
  PAIRED_BITS = 160 // the least sure ones of the free bits
};
// The checks, solved for the least sure bits: each check has one of its own
// that is in no other check. The others are free: they decide those.
typedef struct {
  BitSet checks[CHECKS];
  int decided[CHECKS];
  int free_bits[FREE_BITS]; // the least sure first
} SolvedChecks;

typedef struct {
  float certainty;
  int bit;
} RankedBit;

static int compare_certainty(const void *a, const void *b) {
  float first = ((const RankedBit *)a)->certainty,
        second = ((const RankedBit *)b)->certainty;
  return (first > second) - (first < second);
}

static inline bool has_bit(const BitSet set, int bit) {
  return set[bit / 64] >> bit % 64 & 1;
}

static inline void flip(BitSet set, int bit) {
  set[bit / 64] ^= UINT64_C(1) << bit % 64;
}

static inline void add_set(BitSet set, const BitSet other) {
  for (int word = 0; word < WORDS; word++)
    set[word] ^= other[word];
}

static void solve_checks(const float evidence[CODEWORD_BITS],
                         SolvedChecks *solved) {
  RankedBit ranked[CODEWORD_BITS];
  for (int bit = 0; bit < CODEWORD_BITS; bit++)
    ranked[bit] = (RankedBit){fabsf(evidence[bit]), bit};
  qsort(ranked, CODEWORD_BITS, sizeof *ranked, compare_certainty);
  memcpy(solved->checks, parity_checks, sizeof solved->checks);
  int done = 0, free_count = 0;
  for (int rank = 0; rank < CODEWORD_BITS; rank++) {
    const int bit = ranked[rank].bit;
    int check = done;
    while (check < CHECKS && !has_bit(solved->checks[check], bit))
      check++;
    if (check == CHECKS) {
      solved->free_bits[free_count++] = bit;
      continue;
    }
    if (check != done) { // swaps them
      add_set(solved->checks[done], solved->checks[check]);
      add_set(solved->checks[check], solved->checks[done]);
      add_set(solved->checks[done], solved->checks[check]);
    }
    for (int other = 0; other < CHECKS; other++)
      if (other != done && has_bit(solved->checks[other], bit))
        add_set(solved->checks[other], solved->checks[done]);
    solved->decided[done++] = bit;
  }
}

// Ordered statistics decoding: takes the free bits as they are most likely, and
// the others as those decide. Then tries what is better with any one of the
// free bits flipped, or two, one of which is among the least sure.
void atsc_rs_decode_soft(const float evidence[CODEWORD_BITS],
                         uint8_t codeword[SEGMENT_BYTES]) {
  SolvedChecks solved;
  solve_checks(evidence, &solved);
  BitSet bits = {0};
  for (int bit = 0; bit < CODEWORD_BITS; bit++)
    if (evidence[bit] > 0)
      flip(bits, bit);
  // The evidence that speaks against flipping each decided bit
  float flip_costs[CHECKS];
  for (int check = 0; check < CHECKS; check++) {
    const int bit = solved.decided[check];
    int ones = 0;
    for (int word = 0; word < WORDS; word++)
      ones ^= __builtin_parityll(solved.checks[check][word] & bits[word]);
    flip_costs[check] = fabsf(evidence[bit]);
    if (ones) {
      flip(bits, bit);
      flip_costs[check] = -flip_costs[check];
    }
  }

  // Flipping a free bit also flips those that it decides.
  float paired[PAIRED_BITS][CHECKS], costs[FREE_BITS], best = 0;
  int flipped[2] = {-1, -1};
  for (int first = 0; first < FREE_BITS; first++) {
    float decided[CHECKS];
    costs[first] = fabsf(evidence[solved.free_bits[first]]);
    for (int check = 0; check < CHECKS; check++) {
      decided[check] = has_bit(solved.checks[check], solved.free_bits[first])
                           ? flip_costs[check]
                           : 0;
      costs[first] += decided[check];
    }
    if (costs[first] < best) {
      best = costs[first];
      flipped[0] = first;
      flipped[1] = -1;
    }
    for (int second = 0; second < first && second < PAIRED_BITS; second++) {
      // Bits that both decide stay as they are.
      float cost = costs[first] + costs[second];
      for (int check = 0; check < CHECKS; check++)
        cost -= decided[check] != 0 ? 2 * paired[second][check] : 0;
      if (cost < best) {
        best = cost;
        flipped[0] = first;
        flipped[1] = second;
      }
    }
    if (first < PAIRED_BITS)
      memcpy(paired[first], decided, sizeof decided);
  }
  for (int k = 0; k < 2 && flipped[k] >= 0; k++) {
    const int bit = solved.free_bits[flipped[k]];
    flip(bits, bit);
    for (int check = 0; check < CHECKS; check++)
      if (has_bit(solved.checks[check], bit))
        flip(bits, solved.decided[check]);
  }
  memset(codeword, 0, SEGMENT_BYTES);
  for (int bit = 0; bit < CODEWORD_BITS; bit++)
    if (has_bit(bits, bit))
      codeword[bit / 8] |= (uint8_t)(0x80 >> bit % 8);
}
