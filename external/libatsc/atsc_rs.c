/**
 * @file atsc_rs.c
 * @brief Decoder for ATSC's Reed-Solomon (207,187) code.
 *
 * This is the general purpose decoder of Phil Karn's libfec with the parameters
 * of this code filled in and the support for erasures left out, plus an
 * encoder.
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
