// The air log stream (KA_MSG_LOG, KA_CMD_LOGS): the pure decisions,
// host-tested (tests/test_logstream.c) like ground/reserved.h and
// video/link_fallback.h. ground/logstream.c owns the thread, the
// files and the sending; everything here is arithmetic on values it
// is handed, so the wire format, the rate, the catch-up mapping and
// the backlog skip can be driven without a radio or a log file.
//
// The stream is previous.log then current.log as one virtual
// sequence (protocol/kestrel_air.h). A resync anchors it: the tail
// at the snapshot is previous+current size, catch-up starts at most
// LOGSTREAM_CATCHUP_BYTES before that, and the offset only grows
// from there across rotation and truncation until the next resync
// re-anchors it.
#pragma once
#include <stdint.h>
#include <string.h>

#include "kestrel_air.h"

#define LOGSTREAM_CATCHUP_BYTES (128u * 1024u)   // a resync sends at most this much history
#define LOGSTREAM_BACKLOG_MAX   (256u * 1024u)   // tail-cursor past this: skip (below)
#define LOGSTREAM_BURST_BYTES   1024             // token bucket capacity, frame bytes
#define LOGSTREAM_DEBOUNCE_MS   5000             // re-enable-while-on resyncs at most this often
#define LOGSTREAM_POLL_MS       100              // the thread's wake while on and idle
#define LOGSTREAM_FRAME_BYTES   (KA_LOG_HDR_LEN + 11)   // header + frame overhead (frame.h):
                                                        // what a chunk costs past its text,
                                                        // and what the bucket charges for it
#define LOGSTREAM_SEND_BOUND_MS 25               // ground_send_log's whole-frame bound
#define LOGSTREAM_CHUNK_GAP_MS  10               // mutex-free window after every chunk
                                                 // attempt, before the next (below)
#define LOGSTREAM_PROOF_MIN_MS  1000             // debounced-enable proofs at most this
                                                 // often; a queued proof waits, below

// ---- the wire ---------------------------------------------------------------

// One byte of log text as it goes out: printable ASCII and '\n'
// kept, tab as space, everything else (control bytes, DEL, UTF-8
// lead and continuation bytes) as '?', so the ground can print the
// stream as it arrives.
static inline uint8_t logstream_sanitize_byte(uint8_t c) {
    if (c == '\n') return c;
    if (c == '\t') return ' ';
    return c >= 0x20 && c <= 0x7e ? c : '?';
}

static inline void logstream_sanitize(uint8_t *b, int n) {
    for (int i = 0; i < n; i++) b[i] = logstream_sanitize_byte(b[i]);
}

// dropped_before is a u32 on the wire; losses saturate it rather
// than wrap to a small, believable number.
static inline uint32_t logstream_sat_add32(uint32_t a, uint64_t b) {
    uint64_t s = (uint64_t)a + b;
    return s > 0xffffffffu ? 0xffffffffu : (uint32_t)s;
}

// The 20-byte chunk header (protocol/kestrel_air.h). The text, at
// most KA_LOG_TEXT_MAX bytes, follows at out + KA_LOG_HDR_LEN.
static inline void logstream_encode_header(uint8_t *out, uint8_t flags, uint32_t run_id,
                                           uint64_t offset, uint32_t dropped_before) {
    out[0] = KA_MSG_LOG;
    out[1] = KA_LOG_VERSION;
    out[2] = flags;
    out[3] = 0;
    for (int i = 0; i < 4; i++) out[4 + i] = (uint8_t)(run_id >> (8 * i));
    for (int i = 0; i < 8; i++) out[8 + i] = (uint8_t)(offset >> (8 * i));
    for (int i = 0; i < 4; i++) out[16 + i] = (uint8_t)(dropped_before >> (8 * i));
}

// ---- the command --------------------------------------------------------------

// KA_CMD_LOGS takes exactly two bytes, 0 or 1. Anything else - a
// longer stock-shaped send, a value past 1, a truncated one - is
// garbage: refused, state unchanged. In particular a u32-shaped
// send whose first byte is 1 must never switch the stream on.
enum { LOGSTREAM_CMD_GARBAGE = 0, LOGSTREAM_CMD_DISABLE, LOGSTREAM_CMD_ENABLE };
static inline int logstream_cmd_classify(int len, const uint8_t *p) {
    if (len != 2) return LOGSTREAM_CMD_GARBAGE;
    if (p[1] == 0) return LOGSTREAM_CMD_DISABLE;
    if (p[1] == 1) return LOGSTREAM_CMD_ENABLE;
    return LOGSTREAM_CMD_GARBAGE;
}

// A garbage command is refused loudly once per value and state: a
// ground repeating the same bad send every link-up gets one line in
// the log (which the stream itself may be carrying), and a new bad
// value, or the same one after the stream changed state, is news
// again. Keyed by the value byte, or 256 when there is none.
typedef struct {
    uint8_t seen[64];   // 512 bits: values 0..255 and 256, room to spare
    int state;          // the enabled state the bits belong to, -1 none yet
} logstream_refusals;

static inline int logstream_refusal_should_log(logstream_refusals *r, int enabled,
                                               int len, const uint8_t *p) {
    if (r->state != enabled) {
        memset(r->seen, 0, sizeof(r->seen));
        r->state = enabled;
    }
    const int key = len >= 2 ? p[1] : 256;
    const uint8_t bit = (uint8_t)(1u << (key & 7));
    if (r->seen[key >> 3] & bit) return 0;
    r->seen[key >> 3] |= bit;
    return 1;
}

// An enable command: from off it always resyncs; while on it
// resyncs again (the ground's link-up recovery) but at most once
// per LOGSTREAM_DEBOUNCE_MS, so a flapping ground cannot keep the
// stream re-sending catch-up instead of making progress. A
// debounced enable does not restart catch-up, but it is still
// answered: a zero-text proof chunk (RESYNC flag) at the cursor,
// bypassing the bucket like the resync chunk, so a ground that
// resent the enable after a link flap - and hears nothing else
// from a quiet log - has proof the stream is running instead of
// louding commanded != running. The cursor and progress are
// untouched; the next data chunk chains from the proof's offset.
enum { LOGSTREAM_ENABLE_DEBOUNCED = 0, LOGSTREAM_ENABLE_RESYNC };
static inline int logstream_enable_decision(int enabled, uint64_t last_resync_ms,
                                            uint64_t now_ms) {
    if (!enabled) return LOGSTREAM_ENABLE_RESYNC;
    return now_ms - last_resync_ms >= LOGSTREAM_DEBOUNCE_MS
               ? LOGSTREAM_ENABLE_RESYNC
               : LOGSTREAM_ENABLE_DEBOUNCED;
}

// Proof chunks are bounded too: at most one per
// LOGSTREAM_PROOF_MIN_MS. A debounced enable inside that window
// queues its proof (coalesced with any already queued) rather
// than dropping it - the earlier proof may be the one the flap
// ate - and the queued proof goes when the window opens, well
// inside the ground's commanded != running window. Data chunks
// are not held behind a queued proof; they are proof themselves.
static inline int logstream_proof_due(int have_last_proof, uint64_t last_proof_ms,
                                      uint64_t now_ms) {
    return !have_last_proof || now_ms - last_proof_ms >= LOGSTREAM_PROOF_MIN_MS;
}

// The proof chunk's flags: RESYNC at the cursor, plus GAP when
// bytes were dropped before the cursor - the proof then carries
// dropped_before exactly (the caller clears the latch once the
// proof is sent, so the next data chunk does not report the same
// loss twice). The end chunk likewise: END, plus GAP when the
// latch is set, so a disable after a dropped chunk still tells
// the ground its expected offset is behind the cursor, and by
// how much (dropped_before; 0 when the loss was uncounted, as in
// a double rotation or a copytruncate).
static inline uint8_t logstream_proof_flags(int latch_gap) {
    return (uint8_t)(KA_LOG_F_RESYNC | (latch_gap ? KA_LOG_F_GAP : 0));
}
static inline uint8_t logstream_end_flags(int latch_gap) {
    return (uint8_t)(KA_LOG_F_END | (latch_gap ? KA_LOG_F_GAP : 0));
}

// ---- the rate -----------------------------------------------------------------

// Frame bytes a second by Link Fallback rung: R0, or Link Fallback
// off (-1), the full rate; the weak rungs shed the log first.
static inline int logstream_rate_bps(int rung) {
    return rung >= 2 ? 2048 : rung == 1 ? 6144 : 12288;
}

// Token bucket, milli-bytes so the refill at a 100 ms poll is exact
// at every rung (2048 B/s is 204.8 bytes a poll). Capacity is the
// burst bound; it starts full, so a resync's first chunks go at
// once and the sustained rate is the rung's from there.
typedef struct {
    int64_t tokens_milli;
    uint64_t last_ms;
} logstream_bucket;

static inline void logstream_bucket_init(logstream_bucket *b, uint64_t now_ms) {
    b->tokens_milli = (int64_t)LOGSTREAM_BURST_BYTES * 1000;
    b->last_ms = now_ms;
}

// Refill to now_ms at the rung's rate; returns whole bytes the
// stream may spend. A rung change needs no reset: the bucket is
// capped either way, and the new rate applies from this refill.
static inline int logstream_bucket_available(logstream_bucket *b, int rung, uint64_t now_ms) {
    if (now_ms > b->last_ms) {
        b->tokens_milli += (int64_t)logstream_rate_bps(rung) * (int64_t)(now_ms - b->last_ms);
        const int64_t cap = (int64_t)LOGSTREAM_BURST_BYTES * 1000;
        if (b->tokens_milli > cap) b->tokens_milli = cap;
        b->last_ms = now_ms;
    }
    return b->tokens_milli > 0 ? (int)(b->tokens_milli / 1000) : 0;
}

static inline void logstream_bucket_spend(logstream_bucket *b, int bytes) {
    b->tokens_milli -= (int64_t)bytes * 1000;
}

// How long until want frame bytes are spendable at this rung, from
// the bucket as it stands (call available first to refill to now).
static inline uint32_t logstream_bucket_wait_ms(const logstream_bucket *b, int rung, int want) {
    const int64_t need = (int64_t)want * 1000 - b->tokens_milli;
    if (need <= 0) return 0;
    const int64_t rate = logstream_rate_bps(rung);
    return (uint32_t)((need + rate - 1) / rate);
}

// The text length of the next chunk: pending bytes wait in the
// segment, available is the bucket's whole bytes. A chunk goes
// whole (all pending, capped at KA_LOG_TEXT_MAX) when the bucket
// covers it; a partial chunk goes only at 256 bytes of text or
// more, so a weak rung sends fewer, fuller frames instead of a
// header every poll. 0: wait for tokens. The bucket is charged
// text + LOGSTREAM_FRAME_BYTES, so the return never spends past
// available.
static inline int logstream_chunk_len(uint64_t pending, int available) {
    if (!pending) return 0;
    const int whole = pending > KA_LOG_TEXT_MAX ? KA_LOG_TEXT_MAX : (int)pending;
    if (available >= whole + LOGSTREAM_FRAME_BYTES) return whole;
    const int part = available - LOGSTREAM_FRAME_BYTES;
    return part >= 256 ? part : 0;
}

// One chunk per wake, then sleep: how long after a sent data chunk
// before the next wake. The floor is LOGSTREAM_CHUNK_GAP_MS, the
// mutex-free window below; past that, the bucket wait for the
// next chunk worth sending (a whole small pending, else 256 bytes
// of text), capped at the poll. The sustained rate is unchanged:
// the bucket caps the average either way, tokens refill through
// the sleep, and the gap only binds while burst tokens remain -
// at the sustained rate the token wait for the next chunk is
// already longer than the gap at every rung. pending is what
// remains in the segment after the chunk just sent.
static inline int logstream_after_send_sleep_ms(const logstream_bucket *b, int rung,
                                                uint64_t pending) {
    const int want = (pending > 256 ? 256 : (int)pending) + LOGSTREAM_FRAME_BYTES;
    uint32_t wait = logstream_bucket_wait_ms(b, rung, want);
    if (wait < LOGSTREAM_CHUNK_GAP_MS) wait = LOGSTREAM_CHUNK_GAP_MS;
    if (wait > LOGSTREAM_POLL_MS) wait = LOGSTREAM_POLL_MS;
    return (int)wait;
}

// ---- catch-up and backlog -------------------------------------------------------

// A resync snapshot: previous and current as one sequence of total
// bytes, catch-up from start_v (at most LOGSTREAM_CATCHUP_BYTES
// before the tail) in segment start_seg (0 previous, 1 current,
// -1: nothing to send, both absent or empty) at start_off in it.
// An absent file counts as size 0. tail_v is the snapshot's tail:
// bytes before it are catchup-flagged, bytes from it are live.
typedef struct {
    uint64_t total, start_v, tail_v, start_off;
    uint64_t prev_size, curr_size;
    int start_seg;
} logstream_catchup;

static inline logstream_catchup logstream_plan_catchup(int prev_present, uint64_t prev_size,
                                                       int curr_present, uint64_t curr_size) {
    logstream_catchup c;
    c.prev_size = prev_present ? prev_size : 0;
    c.curr_size = curr_present ? curr_size : 0;
    c.total = c.prev_size + c.curr_size;
    c.tail_v = c.total;
    c.start_v = c.total > LOGSTREAM_CATCHUP_BYTES ? c.total - LOGSTREAM_CATCHUP_BYTES : 0;
    if (!c.total) {
        c.start_seg = -1;
        c.start_off = 0;
    } else if (c.start_v < c.prev_size) {
        c.start_seg = 0;
        c.start_off = c.start_v;
    } else {
        c.start_seg = 1;
        c.start_off = c.start_v - c.prev_size;
    }
    return c;
}

// One run of the virtual stream the cursor can be in or skip to:
// id is the caller's (which file, or the open segment), vstart the
// virtual offset of its first byte, size its length now.
typedef struct {
    uint64_t vstart, size;
    int id;
} logstream_seg;

// Backlog shed: the tail more than LOGSTREAM_BACKLOG_MAX past the
// cursor skips the cursor to LOGSTREAM_CATCHUP_BYTES before the
// tail - the file is the queue, and past that bound the stream
// sheds rather than queue. Returns 1 and where to land: segment
// *seg_idx at *seg_off, virtual *target_v, *dropped bytes passed
// over (the gap the next chunk reports). A target inside a hole
// between segments (a generation lost to a double rotation) lands
// at the next segment's start, and the dropped count grows to
// cover the hole. 0: no skip; the cursor is within bounds.
static inline int logstream_backlog_skip(const logstream_seg *segs, int n, uint64_t cursor_v,
                                         uint64_t tail_v, uint64_t *target_v, int *seg_idx,
                                         uint64_t *seg_off, uint64_t *dropped) {
    if (tail_v <= cursor_v || tail_v - cursor_v <= LOGSTREAM_BACKLOG_MAX) return 0;
    uint64_t target = tail_v - LOGSTREAM_CATCHUP_BYTES;
    for (int i = 0; i < n; i++) {
        if (target < segs[i].vstart) target = segs[i].vstart;   // in a hole: next segment
        if (target < segs[i].vstart + segs[i].size) {
            *target_v = target;
            *seg_idx = i;
            *seg_off = target - segs[i].vstart;
            *dropped = target - cursor_v;
            return 1;
        }
    }
    return 0;   // no segment holds the target: the caller's tail outran its segments
}

// ---- the send bound ---------------------------------------------------------------

// ground_send_log writes one frame under write_mtx with a deadline
// LOGSTREAM_SEND_BOUND_MS out; each partial write gets this timeout:
// the whole milliseconds left, floored, so a write that honours its
// timeout cannot carry the frame past the bound. 0: no time left,
// drop the remainder. This is the worst delay a log chunk can add
// to an acknowledgement, report or FC relay queued behind it - and
// only when the log won the trylock first; queued behind them, the
// chunk is dropped instead of waiting.
static inline int logstream_write_timeout_ms(uint64_t deadline_us, uint64_t now_us) {
    if (now_us >= deadline_us) return 0;
    return (int)((deadline_us - now_us) / 1000);
}

// The aggregate bound behind that per-chunk one: write_mtx is not
// FIFO, so chunks sent back to back (a burst is two) could each
// re-win the trylock ahead of a queued acknowledgement and hold
// it ~50 ms in aggregate. So one chunk per wake, and after every
// send attempt - data, resync, proof or end, sent or dropped,
// since a partial-write drop held the mutex too and the caller
// cannot tell it from a trylock drop - the next attempt waits out
// a LOGSTREAM_CHUNK_GAP_MS mutex-free window in which the queued
// sender wins. This is the window still to wait, whole
// milliseconds rounded up so the window is never short, from the
// last attempt's return (mutex released) to now; 0: clear to send.
static inline int logstream_gap_wait_ms(uint64_t last_attempt_us, uint64_t now_us) {
    const uint64_t gap_us = (uint64_t)LOGSTREAM_CHUNK_GAP_MS * 1000;
    if (now_us < last_attempt_us) return LOGSTREAM_CHUNK_GAP_MS;
    const uint64_t elapsed = now_us - last_attempt_us;
    if (elapsed >= gap_us) return 0;
    return (int)((gap_us - elapsed + 999) / 1000);
}

// ---- logstream.c ------------------------------------------------------------------

// Starts the stream thread, off. Called once from ground_start.
int logstream_start(void);
// One KA_CMD_LOGS payload from the ground (commands.c dispatch).
// Never blocks the receive thread on the radio: it records the
// command and wakes the stream thread, which sends.
void logstream_command(const uint8_t *p, int len);
