/**
 * @file libatsc.c
 * @brief Receiver lifecycle: input blocking, threads and status.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "atsc_internal.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define MIN_RATE_MHZ 6

#define STRINGIFY_TOKEN(x) #x
#define STRINGIFY(x) STRINGIFY_TOKEN(x)

// Written so that NaN is refused too.
const char *atsc_rate_error(double sample_rate) {
  if (!(sample_rate >= MIN_RATE_MHZ * 1e6 && isfinite(sample_rate)))
    return "The sample rate must be " STRINGIFY(
        MIN_RATE_MHZ) " MHz or higher to receive a 6 MHz channel.";
  return NULL;
}

static bool start_threads(AtscReceiver *receiver) {
  void *(*const stages[ATSC_STAGES])(void *) = {atsc_frontend_run,
                                                atsc_equalizer_run_first,
                                                atsc_equalizer_run_second,
                                                atsc_equalizer_run_third,
                                                atsc_fec_run,
                                                atsc_psip_run};
  for (int i = 0; i < ATSC_STAGES; i++) {
    if (pthread_create(&receiver->threads[i], NULL, stages[i], receiver) != 0)
      return false;
    receiver->threads_started++;
  }
  return true;
}

AtscReceiver *atsc_create(double sample_rate, AtscOutputFn output, void *user) {
  if (atsc_rate_error(sample_rate) || !output)
    return NULL;

  static pthread_once_t tables_once = PTHREAD_ONCE_INIT;
  pthread_once(&tables_once, atsc_tables_init);

  AtscReceiver *receiver = calloc(1, sizeof *receiver);
  if (!receiver)
    return NULL;
  receiver->sample_rate = sample_rate;
  receiver->output = output;
  receiver->user = user;
  pthread_mutex_init(&receiver->station_lock, NULL);
  // Capacity covers scheduling delays: 0.03 to 0.2 s per queue.
  if (!atsc_queue_init(&receiver->iq, 64, 1, sizeof(IqBlock)) ||
      !atsc_queue_init(&receiver->symbols, 512, 16, sizeof(SymbolSegment)) ||
      !atsc_queue_init(&receiver->soft_segments, 512, 32,
                       sizeof(SoftSegment)) ||
      !atsc_queue_init(&receiver->packets, 1024, 1, sizeof(PsipPacket)) ||
      !(receiver->front_end = atsc_frontend_create(receiver)) ||
      !(receiver->equalizer = atsc_equalizer_create(receiver)) ||
      !(receiver->fec = atsc_fec_create()) ||
      !(receiver->psip = atsc_psip_create()) || !start_threads(receiver)) {
    atsc_destroy(receiver);
    return NULL;
  }
  return receiver;
}

static void submit_block(AtscReceiver *receiver) {
  if (receiver->current_block && receiver->current_block->count > 0)
    atsc_queue_end_write(&receiver->iq);
  receiver->current_block = NULL;
}

bool atsc_push(AtscReceiver *receiver, const float complex *samples,
               size_t count) {
  while (count > 0) {
    if (receiver->finished || atomic_load(&receiver->stop))
      return false;
    if (!receiver->current_block) {
      receiver->current_block = atsc_queue_begin_write(&receiver->iq);
      receiver->current_block->count = 0;
      receiver->current_block->restart = receiver->gap;
      receiver->gap = false;
    }
    size_t part = (size_t)(IQ_BLOCK - receiver->current_block->count);
    if (part > count)
      part = count;
    memcpy(receiver->current_block->iq + receiver->current_block->count,
           samples, part * sizeof *samples);
    receiver->current_block->count += (int)part;
    samples += part;
    count -= part;
    if (receiver->current_block->count == IQ_BLOCK)
      submit_block(receiver);
  }
  return !atomic_load(&receiver->stop);
}

void atsc_reset(AtscReceiver *receiver) {
  submit_block(receiver);
  receiver->gap = true;
}

bool atsc_finish(AtscReceiver *receiver) {
  if (receiver->finished)
    return !atomic_load(&receiver->stop);
  receiver->finished = true;
  submit_block(receiver);
  // Each stage drains its input, then closes the queue to the next one.
  if (receiver->threads_started > 0)
    atsc_queue_close(&receiver->iq);
  for (int i = 0; i < receiver->threads_started; i++)
    pthread_join(receiver->threads[i], NULL);
  return !atomic_load(&receiver->stop);
}

void atsc_get_status(AtscReceiver *receiver, AtscStatus *status) {
  AtscStats *stats = &receiver->stats;
  *status = (AtscStatus){
      .state = !atomic_load(&stats->segment_locked) ? ATSC_STATE_SEARCHING
               : !atomic_load(&stats->field_locked) ? ATSC_STATE_SEGMENT
               : atomic_load(&stats->below_video_threshold)
                   ? ATSC_STATE_BELOW_VIDEO_THRESHOLD
                   : ATSC_STATE_LOCKED,
      .mer_db = atomic_load(&stats->mer_db),
      .carrier_hz = atomic_load(&stats->carrier_hz),
      .clock_ppm = atomic_load(&stats->clock_ppm),
      .good_packets = atomic_load(&stats->good_packets),
      .corrected_packets = atomic_load(&stats->corrected_packets),
      .bad_packets = atomic_load(&stats->bad_packets),
      .decoded_bits = atomic_load(&stats->decoded_bits),
      .corrected_bits = atomic_load(&stats->corrected_bits),
      .lock_losses = atomic_load(&stats->lock_losses),
      .psip_decodes = atomic_load(&stats->psip_decodes),
      .psip_copies = atomic_load(&stats->psip_copies),
      .psip_confidence = atomic_load(&stats->psip_confidence),
  };
  pthread_mutex_lock(&receiver->station_lock);
  status->station = receiver->station;
  pthread_mutex_unlock(&receiver->station_lock);
}

const char *atsc_state_text(AtscState state) {
  switch (state) {
  case ATSC_STATE_SEARCHING:
    return "Searching for signal";
  case ATSC_STATE_SEGMENT:
    return "Segment sync found, waiting for field sync";
  case ATSC_STATE_BELOW_VIDEO_THRESHOLD:
    return "Signal is below the video decode threshold, switching to weak "
           "signal PSIP recovery";
  case ATSC_STATE_LOCKED:
    return "Locked";
  }
  return "Unknown";
}

void atsc_destroy(AtscReceiver *receiver) {
  if (!receiver)
    return;
  if (!receiver->finished) {
    atomic_store(&receiver->stop, true);
    atsc_finish(receiver);
  }
  atsc_frontend_destroy(receiver->front_end);
  atsc_equalizer_destroy(receiver->equalizer);
  atsc_fec_destroy(receiver->fec);
  atsc_psip_destroy(receiver->psip);
  pthread_mutex_destroy(&receiver->station_lock);
  atsc_queue_free(&receiver->iq);
  atsc_queue_free(&receiver->symbols);
  atsc_queue_free(&receiver->soft_segments);
  atsc_queue_free(&receiver->packets);
  free(receiver);
}
