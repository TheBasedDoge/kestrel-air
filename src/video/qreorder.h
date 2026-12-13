// Queue Reorder shadow (VIDEO > Queue Reorder, KA_CMD_QUEUE_REORDER,
// run 66): log-only measurement of the cross-picture reorder
// opportunity (round12/queue-predictive.md stage Q0). Pure logic the
// host tests can drive; video.c/ring.c/stats.c own the threads and
// counters. SHADOW changes no send order, no header byte and no
// counter any controller reads - the FIFO is untouched, and profiles
// above SHADOW do not exist in this build (the air clamps them to
// SHADOW, so a ground that offers actuation early cannot actuate).
//
// The question composition answers: when strip 0 of picture N+1 is
// queued, how many bytes of picture N's bottom strips (strip >= 2)
// are still queued ahead of it in the local ring - the bytes a
// reorder could overtake - split from the sender-owned head (already
// being written, not overtakeable) and from the chip queue (already
// written to the radio, not reorderable at all). Depth alone cannot
// say this: same-picture strips ahead of strip 0 are not opportunity.
#pragma once
#include <stdint.h>

#define QREORDER_OFF    0
#define QREORDER_SHADOW 1
#define QREORDER_WALK_MAX 64   // snapshot walk cap; truncations counted

// Any profile above SHADOW reads as SHADOW in this build: actuation
// profiles (STRIP0 / STRIP0+1 in the plan) are a later, gated build.
static inline int qreorder_clamp(int profile) {
    return profile <= 0 ? QREORDER_OFF : QREORDER_SHADOW;
}

// One queued packet's identity, as the ring records it. strip is the
// strip index, or -1 for a whole-picture/slice packet; type is the
// header's picture type (1: keyframe). sender_owned: the send thread
// has taken it (ring_get) and not yet released it.
typedef struct {
    uint16_t pic;
    int strip;
    int type;
    uint32_t len;
    uint64_t t_got;
    int sender_owned;
} qreorder_desc;

// The composition ahead of a strip-0 (or strip-1) packet of picture
// `pic` about to be queued: picture pic-1's bottom strips still in
// the ring, queued vs in flight, plus the ring's whole depth/bytes.
typedef struct {
    unsigned prev_bottom_n;          // pic-1 strips >= 2 found
    uint32_t queued_bytes;           // ... of them not sender-owned (overtakeable)
    uint32_t inflight_bytes;         // ... of them sender-owned (not overtakeable)
    uint64_t oldest_t_got;           // oldest prev-bottom t_got (0: none)
    unsigned depth;                  // descriptors walked
    uint32_t total_bytes;            // their bytes
    int trunc;                       // the walk hit QREORDER_WALK_MAX
} qreorder_snap;

// Walk `d[0..n)` oldest first. Only the immediately previous picture
// counts (one picture back maximum, as the actuation policy would
// allow), only strips >= 2 (strip 1 of N ahead of strip 0 of N+1 is
// not jumped by profile STRIP0, and a keyframe strip is never
// jumped), and a whole-picture packet (strip < 0) never counts.
// Picture numbers wrap at 65536.
static inline qreorder_snap qreorder_snapshot(const qreorder_desc *d, int n,
                                              uint16_t pic) {
    qreorder_snap s = {0};
    const uint16_t prev = (uint16_t)(pic - 1);
    if (n > QREORDER_WALK_MAX) { s.trunc = 1; n = QREORDER_WALK_MAX; }
    if (n < 0) n = 0;
    for (int i = 0; i < n; i++) {
        s.depth++;
        s.total_bytes += d[i].len;
        if (d[i].pic != prev || d[i].strip < 2 || d[i].type == 1) continue;
        s.prev_bottom_n++;
        if (d[i].sender_owned) s.inflight_bytes += d[i].len;
        else s.queued_bytes += d[i].len;
        if (!s.oldest_t_got || d[i].t_got < s.oldest_t_got)
            s.oldest_t_got = d[i].t_got;
    }
    return s;
}

// The opportunity bound: the queued prev-bottom bytes at the target
// rate, us. Realised saving can exceed neither this nor the strip's
// own measured queue time; the 5 s line prints both. 0 where there
// is no target to price bytes at.
static inline uint64_t qreorder_opp_us(uint32_t queued_bytes, int tgt_kbps) {
    if (!queued_bytes || tgt_kbps <= 0) return 0;
    return (uint64_t)queued_bytes * 8000 / (uint64_t)tgt_kbps;
}

// Chip-ok: a fresh chip sample at or under the one-picture allowance
// (ringcap_allowance_bytes). Opportunity behind a fat chip queue is
// not local-ring opportunity - those bytes cannot be reordered - so
// the gate counts only chip-ok pictures. No sample (-1) or no
// allowance (0) is not chip-ok: unknown must not pass a gate.
static inline int qreorder_chip_ok(int chip_bytes, int allowance_bytes) {
    return chip_bytes >= 0 && allowance_bytes > 0 &&
           chip_bytes <= allowance_bytes;
}
