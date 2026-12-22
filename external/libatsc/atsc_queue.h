/**
 * @file atsc_queue.h
 * @brief Bounded single-producer/single-consumer queue of fixed-size slots.
 *
 * Slots are filled and read in place, so nothing is copied. A side that has to
 * sleep is woken only once `batch` slots are ready for it: waking per slot
 * costs more than the signal processing, especially in a virtual machine.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef ATSC_QUEUE_H
#define ATSC_QUEUE_H

#include <pthread.h>
#include <stdbool.h>
#include <stddef.h>

typedef struct {
  pthread_mutex_t lock;
  pthread_cond_t changed;
  unsigned char *slots;
  size_t slot_size;
  unsigned capacity, batch, head, count;
  bool closed;
} AtscQueue;

// Cache-line aligned memory; the C11 function is missing on Windows.
void *atsc_aligned_alloc(size_t size);
void atsc_aligned_free(void *memory);

bool atsc_queue_init(AtscQueue *queue, unsigned capacity, unsigned batch,
                     size_t slot_size);
void atsc_queue_free(AtscQueue *queue);

// Producer. begin_write blocks while the queue is full.
void *atsc_queue_begin_write(AtscQueue *queue);
void atsc_queue_end_write(AtscQueue *queue);
void atsc_queue_close(AtscQueue *queue); // after the last write

// Consumer. begin_read blocks while the queue is empty and returns NULL once it
// is closed and drained.
void *atsc_queue_begin_read(AtscQueue *queue);
void atsc_queue_end_read(AtscQueue *queue);

#endif
