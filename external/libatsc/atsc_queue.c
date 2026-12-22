/**
 * @file atsc_queue.c
 * @brief Bounded queue between two threads.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "atsc_queue.h"
#include <stdlib.h>
#ifdef _WIN32
#include <malloc.h>
#endif

enum { CACHE_LINE = 64 };

static size_t round_up(size_t size) {
  return (size + CACHE_LINE - 1) / CACHE_LINE * CACHE_LINE;
}

void *atsc_aligned_alloc(size_t size) {
#ifdef _WIN32
  return _aligned_malloc(size, CACHE_LINE);
#else
  return aligned_alloc(CACHE_LINE, round_up(size));
#endif
}

void atsc_aligned_free(void *memory) {
#ifdef _WIN32
  _aligned_free(memory);
#else
  free(memory);
#endif
}

bool atsc_queue_init(AtscQueue *queue, unsigned capacity, unsigned batch,
                     size_t slot_size) {
  slot_size = round_up(slot_size);
  *queue =
      (AtscQueue){.slot_size = slot_size, .capacity = capacity, .batch = batch};
  queue->slots = atsc_aligned_alloc(capacity * slot_size);
  if (!queue->slots)
    return false;
  pthread_mutex_init(&queue->lock, NULL);
  pthread_cond_init(&queue->changed, NULL);
  return true;
}

void atsc_queue_free(AtscQueue *queue) {
  if (!queue->slots)
    return;
  pthread_mutex_destroy(&queue->lock);
  pthread_cond_destroy(&queue->changed);
  atsc_aligned_free(queue->slots);
}

void *atsc_queue_begin_write(AtscQueue *queue) {
  pthread_mutex_lock(&queue->lock);
  if (queue->count == queue->capacity)
    while (queue->capacity - queue->count < queue->batch)
      pthread_cond_wait(&queue->changed, &queue->lock);
  unsigned index = (queue->head + queue->count) % queue->capacity;
  pthread_mutex_unlock(&queue->lock);
  return queue->slots + index * queue->slot_size;
}

void atsc_queue_end_write(AtscQueue *queue) {
  pthread_mutex_lock(&queue->lock);
  if (++queue->count == queue->batch)
    pthread_cond_signal(&queue->changed);
  pthread_mutex_unlock(&queue->lock);
}

void *atsc_queue_begin_read(AtscQueue *queue) {
  pthread_mutex_lock(&queue->lock);
  if (queue->count == 0)
    while (queue->count < queue->batch && !queue->closed)
      pthread_cond_wait(&queue->changed, &queue->lock);
  void *slot =
      queue->count ? queue->slots + queue->head * queue->slot_size : NULL;
  pthread_mutex_unlock(&queue->lock);
  return slot;
}

void atsc_queue_end_read(AtscQueue *queue) {
  pthread_mutex_lock(&queue->lock);
  queue->head = (queue->head + 1) % queue->capacity;
  if (queue->capacity - --queue->count == queue->batch)
    pthread_cond_signal(&queue->changed);
  pthread_mutex_unlock(&queue->lock);
}

void atsc_queue_close(AtscQueue *queue) {
  pthread_mutex_lock(&queue->lock);
  queue->closed = true;
  pthread_cond_signal(&queue->changed);
  pthread_mutex_unlock(&queue->lock);
}
