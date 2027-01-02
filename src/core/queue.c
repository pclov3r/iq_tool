/**
 * @file queue.c
 * @brief Bounded, blocking, thread-safe queue implementation.
 */

#include "queue.h"
#include "log.h"
#include "mem_arena.h" // For mem_arena_alloc
#include <stdatomic.h>
#include <string.h>

static inline bool queue_state_is_live(int state) {
  return state == QUEUE_STATE_ACTIVE || state == QUEUE_STATE_DRAINING;
}

bool queue_init(Queue *queue, size_t capacity, MemoryArena *arena) {
  if (!queue || !arena) {
    log_error("queue_init received NULL pointer.");
    return false;
  }
  if (capacity == 0) {
    log_error("Queue capacity cannot be zero.");
    return false;
  }

  // Allocate the internal buffer from the memory arena
  queue->buffer =
      (void **)mem_arena_alloc(arena, capacity * sizeof(void *), false);
  if (!queue->buffer) {
    // mem_arena_alloc will have already logged the fatal error
    return false;
  }

  queue->capacity = capacity;
  queue->count = 0;
  queue->head = 0;
  queue->tail = 0;
  atomic_store_explicit(&queue->state, QUEUE_STATE_UNINITIALIZED,
                        memory_order_relaxed);

  int return_code;
  if ((return_code = pthread_mutex_init(&queue->mutex, NULL)) != 0) {
    log_fatal("pthread_mutex_init failed: %s", strerror(return_code));
    return false;
  }
  if ((return_code = pthread_cond_init(&queue->not_empty_cond, NULL)) != 0) {
    log_fatal("pthread_cond_init (not_empty) failed: %s",
              strerror(return_code));
    pthread_mutex_destroy(&queue->mutex);
    return false;
  }
  if ((return_code = pthread_cond_init(&queue->not_full_cond, NULL)) != 0) {
    log_fatal("pthread_cond_init (not_full) failed: %s", strerror(return_code));
    pthread_cond_destroy(&queue->not_empty_cond);
    pthread_mutex_destroy(&queue->mutex);
    return false;
  }

  atomic_store_explicit(&queue->state, QUEUE_STATE_ACTIVE,
                        memory_order_release);
  return true;
}

void queue_destroy(Queue *queue) {
  if (!queue ||
      !queue_state_is_live(
          atomic_load_explicit(&queue->state, memory_order_acquire))) {
    return;
  }

  pthread_mutex_lock(&queue->mutex);
  if (!queue_state_is_live(
          atomic_load_explicit(&queue->state, memory_order_acquire))) {
    pthread_mutex_unlock(&queue->mutex);
    return;
  }

  atomic_store_explicit(&queue->state, QUEUE_STATE_DESTROYED,
                        memory_order_release);
  pthread_cond_broadcast(&queue->not_empty_cond);
  pthread_cond_broadcast(&queue->not_full_cond);
  pthread_mutex_unlock(&queue->mutex);

  pthread_mutex_destroy(&queue->mutex);
  pthread_cond_destroy(&queue->not_empty_cond);
  pthread_cond_destroy(&queue->not_full_cond);
}

bool queue_enqueue(Queue *queue, void *item) {
  if (!queue || atomic_load_explicit(&queue->state, memory_order_acquire) !=
                    QUEUE_STATE_ACTIVE) {
    return false;
  }

  pthread_mutex_lock(&queue->mutex);
  if (atomic_load_explicit(&queue->state, memory_order_acquire) !=
      QUEUE_STATE_ACTIVE) {
    pthread_mutex_unlock(&queue->mutex);
    return false;
  }

  while (queue->count == queue->capacity &&
         atomic_load_explicit(&queue->state, memory_order_acquire) ==
             QUEUE_STATE_ACTIVE) {
    pthread_cond_wait(&queue->not_full_cond, &queue->mutex);
  }

  if (atomic_load_explicit(&queue->state, memory_order_acquire) !=
      QUEUE_STATE_ACTIVE) {
    pthread_mutex_unlock(&queue->mutex);
    return false;
  }

  queue->buffer[queue->tail] = item;
  queue->tail = (queue->tail + 1) % queue->capacity;
  queue->count++;

  pthread_mutex_unlock(&queue->mutex);
  pthread_cond_signal(&queue->not_empty_cond);

  return true;
}

bool queue_enqueue_forced(Queue *queue, void *item) {
  if (!queue ||
      !queue_state_is_live(
          atomic_load_explicit(&queue->state, memory_order_acquire))) {
    return false;
  }
  pthread_mutex_lock(&queue->mutex);
  if (!queue_state_is_live(
          atomic_load_explicit(&queue->state, memory_order_acquire))) {
    pthread_mutex_unlock(&queue->mutex);
    return false;
  }

  // Wait for space (sanity check), but IGNORE draining state
  if (queue->count == queue->capacity) {
    pthread_mutex_unlock(&queue->mutex);
    return false;
  }

  queue->buffer[queue->tail] = item;
  queue->tail = (queue->tail + 1) % queue->capacity;
  queue->count++;

  pthread_mutex_unlock(&queue->mutex);
  pthread_cond_signal(&queue->not_empty_cond);
  return true;
}

void *queue_dequeue(Queue *queue) {
  if (!queue ||
      !queue_state_is_live(
          atomic_load_explicit(&queue->state, memory_order_acquire))) {
    return NULL;
  }

  pthread_mutex_lock(&queue->mutex);
  if (!queue_state_is_live(
          atomic_load_explicit(&queue->state, memory_order_acquire))) {
    pthread_mutex_unlock(&queue->mutex);
    return NULL;
  }

  while (queue->count == 0 &&
         atomic_load_explicit(&queue->state, memory_order_acquire) ==
             QUEUE_STATE_ACTIVE) {
    pthread_cond_wait(&queue->not_empty_cond, &queue->mutex);
  }

  if (atomic_load_explicit(&queue->state, memory_order_acquire) !=
          QUEUE_STATE_ACTIVE &&
      queue->count == 0) {
    pthread_mutex_unlock(&queue->mutex);
    return NULL;
  }

  void *item = queue->buffer[queue->head];
  queue->head = (queue->head + 1) % queue->capacity;
  queue->count--;

  pthread_mutex_unlock(&queue->mutex);
  pthread_cond_signal(&queue->not_full_cond);

  return item;
}

void *queue_try_dequeue(Queue *queue) {
  if (!queue ||
      !queue_state_is_live(
          atomic_load_explicit(&queue->state, memory_order_acquire))) {
    return NULL;
  }

  pthread_mutex_lock(&queue->mutex);
  if (!queue_state_is_live(
          atomic_load_explicit(&queue->state, memory_order_acquire))) {
    pthread_mutex_unlock(&queue->mutex);
    return NULL;
  }

  if (queue->count == 0) {
    pthread_mutex_unlock(&queue->mutex);
    return NULL;
  }

  void *item = queue->buffer[queue->head];
  queue->head = (queue->head + 1) % queue->capacity;
  queue->count--;

  pthread_mutex_unlock(&queue->mutex);
  pthread_cond_signal(&queue->not_full_cond);

  return item;
}

size_t queue_get_count(Queue *queue) {
  pthread_mutex_lock(&queue->mutex);
  size_t count = queue->count;
  pthread_mutex_unlock(&queue->mutex);
  return count;
}

void queue_drain(Queue *queue) {
  if (!queue ||
      !queue_state_is_live(
          atomic_load_explicit(&queue->state, memory_order_acquire))) {
    return;
  }

  pthread_mutex_lock(&queue->mutex);
  if (!queue_state_is_live(
          atomic_load_explicit(&queue->state, memory_order_acquire))) {
    pthread_mutex_unlock(&queue->mutex);
    return;
  }

  atomic_store_explicit(&queue->state, QUEUE_STATE_DRAINING,
                        memory_order_release);

  pthread_mutex_unlock(&queue->mutex);
  pthread_cond_broadcast(&queue->not_empty_cond);
  pthread_cond_broadcast(&queue->not_full_cond);
}
