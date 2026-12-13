// The local packet ring between the read and send threads (see ring.c).
#pragma once
#include <stdint.h>
#include "video/qreorder.h"

int      ring_init(void);                                   // 0 ok, -1 out of memory
int      ring_count(void);                                  // packets queued
int      ring_head_t_got(uint64_t *t_got);                  // the oldest packet's t_got, unconsumed; 0 if empty
uint8_t *ring_reserve(uint32_t n);                          // room for n bytes, contiguous; NULL if none
// Queue what was reserved. pic/strip/type are the packet's identity
// (strip -1: whole picture), recorded for the Queue Reorder shadow
// snapshot; opp_us/chip_bytes are that snapshot's opportunity bound
// and chip sample at put time (0/-1 where shadow is off or took no
// snapshot), carried to the sender so it can accumulate the strip's
// measured queue time beside the bound. Identity changes no order:
// the ring is FIFO exactly as before.
void     ring_put(uint8_t *p, uint32_t len, uint64_t t_got, uint16_t pic,
                  int strip, int type, uint64_t opp_us, int chip_bytes);
// The Queue Reorder shadow snapshot (video/qreorder.h): the
// composition ahead of a strip packet of picture `pic` about to be
// queued, walked under the ring lock (cap QREORDER_WALK_MAX,
// truncations flagged). Log-only; called SHADOW only.
qreorder_snap ring_snapshot_ahead(uint16_t pic);
uint8_t *ring_get(uint32_t *len, uint64_t *t_got, uint64_t *opp_us,
                  int *chip_bytes, int timeout_ms);   // the oldest; NULL on timeout
void     ring_release(void);                                // done with what ring_get gave
void     ring_flush(int ms);                                // wait for the sender, then drop all
