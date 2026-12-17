// The air log stream (KA_MSG_LOG, KA_CMD_LOGS): the pure decisions,
// host-tested (tests/test_logstream.c) like ground/reserved.h and
// video/link_fallback.h. ground/logstream.c owns the thread, the
// files and the sending; everything here is arithmetic on values it
// is handed, so the wire format, the rate, the catch-up mapping, the
// enable/resume plan and the backlog skip can be driven without a
// radio or a log file.
//
// The stream is previous.log then current.log as one virtual
// sequence (protocol/kestrel_air.h, wire v2). A catch-up resync
// anchors it: the tail at the snapshot is previous+current size,
// catch-up starts at most LOGSTREAM_CATCHUP_BYTES before that, and
// the offset only grows from there across rotation and truncation
// until the next catch-up re-anchors it. The cursor is retained
// across a link flap and across disable (C7): a re-enable resumes
// from the ground's expected offset (extended enable) or the air
// cursor (legacy), never rewinding past progress unless the ground
// says it is behind.
#pragma once
#include <stdint.h>
#include <string.h>

#include "kestrel_air.h"

// Bench-tunable constants (C10): every number below was invented for
// run110/run111, none is measured on device. They are labelled here
// so bench tuning changes them knowingly, with the stats log (rate,
// rung, retries, heartbeats, dropped) as the readout. In particular
// the LF-off/R0 full rate (12288 B/s, logstream_rate_bps) streams
// unaccounted by ByteCap on a weak link before Link Fallback steps
// down; whether that budget policy is right is Alex's decision, not
// silently changed here - the stats log the rate and rung in force.
#define LOGSTREAM_CATCHUP_BYTES (128u * 1024u)   // bench-tunable: a catch-up sends at most this much history
#define LOGSTREAM_BACKLOG_MAX   (256u * 1024u)   // bench-tunable: tail-cursor past this: skip (below)
#define LOGSTREAM_BURST_BYTES   1024             // bench-tunable: token bucket capacity, frame bytes
#define LOGSTREAM_DEBOUNCE_MS   5000             // bench-tunable: re-enable-while-on proof window (below)
#define LOGSTREAM_POLL_MS       100              // bench-tunable: the thread's wake while on and idle
#define LOGSTREAM_FRAME_BYTES   (KA_LOG_HDR_LEN + 11)   // header + frame overhead (frame.h):
                                                        // what a chunk costs past its text,
                                                        // and what the bucket charges for it
#define LOGSTREAM_SEND_BOUND_MS 25               // bench-tunable: ground_send_log's per-write
                                                 // timeout budget (not a wall bound, below)
#define LOGSTREAM_CHUNK_GAP_MS  10               // bench-tunable: mutex-free window after every chunk
                                                 // attempt, before the next (below)
#define LOGSTREAM_PROOF_MIN_MS  1000             // bench-tunable: proof chunks at most this
                                                 // often; a queued proof waits, below
#define LOGSTREAM_HEARTBEAT_MS  1000             // bench-tunable: idle liveness proof period (C2):
                                                 // while on and no chunk sent for this long, a
                                                 // zero-text HEARTBEAT at cursor+tail, 1 Hz
#define LOGSTREAM_RETRY_MAX     3                // bench-tunable: attempts for one chunk (data or
                                                 // END) before it counts as dropped (C3); a
                                                 // trylock/partial drop retries next wake, the
                                                 // cursor does not advance past unsent bytes
                                                 // until the bound is exhausted, then GAP is honest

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

// The 28-byte v2 chunk header (protocol/kestrel_air.h): run_id,
// offset, dropped_before and the declared tail_offset on every
// chunk, zero-text provenance chunks included (C3). The text, at
// most KA_LOG_TEXT_MAX bytes, follows at out + KA_LOG_HDR_LEN.
static inline void logstream_encode_header(uint8_t *out, uint8_t flags, uint32_t run_id,
                                           uint64_t offset, uint32_t dropped_before,
                                           uint64_t tail_offset) {
    out[0] = KA_MSG_LOG;
    out[1] = KA_LOG_VERSION;
    out[2] = flags;
    out[3] = 0;
    for (int i = 0; i < 4; i++) out[4 + i] = (uint8_t)(run_id >> (8 * i));
    for (int i = 0; i < 8; i++) out[8 + i] = (uint8_t)(offset >> (8 * i));
    for (int i = 0; i < 4; i++) out[16 + i] = (uint8_t)(dropped_before >> (8 * i));
    for (int i = 0; i < 8; i++) out[20 + i] = (uint8_t)(tail_offset >> (8 * i));
}

// File generation identity (C27): dev and inode together. Inode
// numbers alone collide across filesystems and are reused; a
// rotation/pending check that compares inode only can splice a
// different generation in as the same file.
static inline int logstream_same_file(uint64_t dev_a, uint64_t ino_a,
                                      uint64_t dev_b, uint64_t ino_b) {
    return dev_a == dev_b && ino_a == ino_b;
}

// ---- the command --------------------------------------------------------------

// KA_CMD_LOGS takes exactly: {0x42,0} disable, {0x42,1} legacy
// enable, or {0x42,1,run_id u32 LE,expected u64 LE} extended enable
// (14 bytes, resume from the ground's expected offset). Anything
// else - a longer stock-shaped send, a value past 1, a truncated or
// over-long extended shape - is garbage: refused loudly, state
// unchanged. In particular a u32-shaped send whose first byte is 1
// must never switch the stream on, and an extended shape with
// value 0 is not a disable.
enum { LOGSTREAM_CMD_GARBAGE = 0, LOGSTREAM_CMD_DISABLE, LOGSTREAM_CMD_ENABLE };
typedef struct {
    int kind;            // LOGSTREAM_CMD_*
    int has_resume;      // extended enable: run_id/expected are the ground's cursor
    uint32_t run_id;
    uint64_t expected;
} logstream_cmd;
static inline logstream_cmd logstream_cmd_parse(int len, const uint8_t *p) {
    logstream_cmd c = { LOGSTREAM_CMD_GARBAGE, 0, 0, 0 };
    if (len == 2 && p[1] == 0) {
        c.kind = LOGSTREAM_CMD_DISABLE;
    } else if (len == 2 && p[1] == 1) {
        c.kind = LOGSTREAM_CMD_ENABLE;
    } else if (len == 14 && p[1] == 1) {
        c.kind = LOGSTREAM_CMD_ENABLE;
        c.has_resume = 1;
        for (int i = 0; i < 4; i++) c.run_id |= (uint32_t)p[2 + i] << (8 * i);
        for (int i = 0; i < 8; i++) c.expected |= (uint64_t)p[6 + i] << (8 * i);
    }
    return c;
}

// A garbage command is refused loudly once per shape, value and
// state: a ground repeating the same bad send every link-up gets
// one line in the log (which the stream itself may be carrying),
// and a new bad shape/value, or the same one after the stream
// changed state, is news again. Keyed by shape class (2-byte,
// 14-byte, other) and the value byte, or 256 when there is none.
typedef struct {
    uint8_t seen[128];   // 1024 bits: 3 shape classes x values 0..256
    int state;           // the enabled state the bits belong to, -1 none yet
} logstream_refusals;

static inline int logstream_refusal_should_log(logstream_refusals *r, int enabled,
                                               int len, const uint8_t *p) {
    if (r->state != enabled) {
        memset(r->seen, 0, sizeof(r->seen));
        r->state = enabled;
    }
    const int shape = len == 2 ? 0 : len == 14 ? 1 : 2;
    const int key = shape * 257 + (len >= 2 ? p[1] : 256);
    const uint8_t bit = (uint8_t)(1u << (key & 7));
    if (r->seen[key >> 3] & bit) return 0;
    r->seen[key >> 3] |= bit;
    return 1;
}

// The enable plan (C7 flap starvation, C5 proof provenance). The
// cursor is retained across flap and disable, so an enable is
// planned against progress already made, never a blind restart:
//  - extended, same run, expected within the pair generation:
//    resume at expected - rewind only because the ground says it is
//    behind, skip ahead when it is ahead. Inside the debounce
//    window with expected already at the cursor there is nothing to
//    reposition: a PROOF chunk answers instead.
//  - extended, run mismatch or expected outside the pair: catch-up
//    (fresh anchor, last LOGSTREAM_CATCHUP_BYTES).
//  - legacy with retained progress: resume at the air cursor; a
//    re-enable while on inside the debounce window is answered
//    with a PROOF at the cursor, catch-up not restarted, progress
//    untouched - so a flap period shorter than the catch-up drain
//    still advances the live tail instead of re-sending history.
//  - legacy with no progress: catch-up.
// Live-tail priority (newest bytes first, then backfill) was not
// taken: out-of-order backfill complicates the ground's reassembly
// for a case resume-cursor already makes progress on every flap;
// resume + no-restart is the floor, proven by the flap sweep tests.
enum {
    LOGSTREAM_PLAN_PROOF = 0,          // debounced: PROOF at the cursor, no reposition
    LOGSTREAM_PLAN_CATCHUP,            // fresh anchor, RESYNC at catch-up start
    LOGSTREAM_PLAN_RESUME_CURSOR,      // RESYNC at the retained air cursor
    LOGSTREAM_PLAN_RESUME_EXPECTED,    // RESYNC at the ground's expected offset
};
static inline int logstream_enable_plan(int enabled, int have_progress,
                                        int has_resume, int run_matches,
                                        int expected_within_pair,
                                        uint64_t expected, uint64_t cursor,
                                        uint64_t last_resync_ms, uint64_t now_ms) {
    const int debounced = enabled && now_ms - last_resync_ms < LOGSTREAM_DEBOUNCE_MS;
    if (has_resume) {
        if (!run_matches || !expected_within_pair) return LOGSTREAM_PLAN_CATCHUP;
        if (debounced && expected == cursor) return LOGSTREAM_PLAN_PROOF;
        return LOGSTREAM_PLAN_RESUME_EXPECTED;
    }
    if (!have_progress) return LOGSTREAM_PLAN_CATCHUP;
    return debounced ? LOGSTREAM_PLAN_PROOF : LOGSTREAM_PLAN_RESUME_CURSOR;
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

// Heartbeat due (C2): while on, a zero-text HEARTBEAT proof at
// cursor+tail once no chunk of any kind has been sent for
// LOGSTREAM_HEARTBEAT_MS, then 1 Hz while idle - so silence grades
// as silence on the ground, never as completeness, and a wedged or
// dead stream path is visible within a second instead of never.
// Data flowing is its own liveness; the heartbeat only fills idle.
static inline int logstream_heartbeat_due(int enabled, int have_last_send,
                                          uint64_t last_send_ms, uint64_t now_ms) {
    if (!enabled) return 0;
    if (!have_last_send) return 1;
    return now_ms - last_send_ms >= LOGSTREAM_HEARTBEAT_MS;
}

// Zero-text provenance flags, distinct (C5): a proof is PROOF,
// never RESYNC, so it cannot forge a segment start or resync=1
// provenance at the cursor; a heartbeat is HEARTBEAT; a resync is
// RESYNC; the end is END. GAP rides on any of them when bytes were
// dropped before the cursor - the chunk then carries
// dropped_before exactly (the caller clears the latch once the
// chunk is sent, so the next data chunk does not report the same
// loss twice), and its offset ahead of the ground's expected says
// by how much (dropped_before 0 when the loss was uncounted, as in
// a double rotation or a copytruncate).
static inline uint8_t logstream_proof_flags(int latch_gap) {
    return (uint8_t)(KA_LOG_F_PROOF | (latch_gap ? KA_LOG_F_GAP : 0));
}
static inline uint8_t logstream_heartbeat_flags(int latch_gap) {
    return (uint8_t)(KA_LOG_F_HEARTBEAT | (latch_gap ? KA_LOG_F_GAP : 0));
}
static inline uint8_t logstream_resync_flags(int latch_gap) {
    return (uint8_t)(KA_LOG_F_RESYNC | (latch_gap ? KA_LOG_F_GAP : 0));
}
static inline uint8_t logstream_end_flags(int latch_gap) {
    return (uint8_t)(KA_LOG_F_END | (latch_gap ? KA_LOG_F_GAP : 0));
}

// Dropped-chunk retry (C3): a chunk the radio would not take
// (trylock busy, or a partial write whose truncated frame the
// ground's parser rejects) does not advance the cursor; it retries
// at the next wake, at most LOGSTREAM_RETRY_MAX attempts in all,
// and only then counts as dropped with an honest GAP on the next
// chunk. Bounded, so a permanently busy radio sheds log bytes
// instead of wedging the stream, and each retry re-trylocks, so an
// acknowledgement queued meanwhile still wins first.
static inline int logstream_retry_again(int attempts) {
    return attempts < LOGSTREAM_RETRY_MAX;
}


// Supervisor dropped bytes, surfaced (C27): the supervisor captures
// kestrel-air's output through a pipe into current.log; when the
// log cannot be opened it drops output, counted, and writes an
// in-band note "supervise: N log bytes dropped" into the log when
// it can write again. That note is the only record of the loss -
// the offset sequence has no hole - so the stream scans the text it
// sends for the note and folds N into dropped_before/GAP on the
// chunk carrying it (and the stats), instead of a gap-free sidecar
// grading as a complete copy of an incomplete record. buf is the
// chunk text with a carry of the previous bytes prepended (a note
// may split across chunks); buf_vstart is its virtual offset and
// watermark the virtual end of the last note already counted, so a
// retry or a resume rewind resending the same bytes does not count
// a note twice. Returns the newly surfaced bytes; *new_watermark
// advances past them. A note forged by log text itself counts the
// same - in-band provenance is all there is, as on the ground.
static inline uint64_t logstream_scan_supervisor_dropped(const uint8_t *buf, int n,
                                                         uint64_t buf_vstart,
                                                         uint64_t watermark,
                                                         uint64_t *new_watermark) {
    static const char pre[] = "supervise: ";
    static const char post[] = " log bytes dropped";
    const int pre_len = (int)sizeof(pre) - 1, post_len = (int)sizeof(post) - 1;
    uint64_t total = 0;
    *new_watermark = watermark;
    for (int i = 0; i + pre_len < n; i++) {
        if (memcmp(buf + i, pre, (size_t)pre_len)) continue;
        int j = i + pre_len;
        if (j >= n || buf[j] < '0' || buf[j] > '9') continue;
        uint64_t v = 0;
        while (j < n && buf[j] >= '0' && buf[j] <= '9') {
            v = v * 10 + (uint64_t)(buf[j] - '0');
            if (v > (1ull << 40)) v = 1ull << 40;   // saturate: a forged huge note stays bounded
            j++;
        }
        if (j + post_len > n || memcmp(buf + j, post, (size_t)post_len)) continue;
        const uint64_t end_v = buf_vstart + (uint64_t)(j + post_len);
        if (end_v > watermark) {
            total += v;
            if (end_v > *new_watermark) *new_watermark = end_v;
        }
        i = j + post_len - 1;
    }
    return total;
}

// ---- the rate -----------------------------------------------------------------

// Frame bytes a second by Link Fallback rung: R0, or Link Fallback
// off (-1), the full rate; the weak rungs shed the log first.
// Bench-tunable (C10), and the LF-off full rate is a budget policy
// decision still Alex's: it is logged in the stats, not changed here.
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
// timeout cannot carry the frame past the deadline. 0: no time
// left, drop the remainder. Claim bound, corrected (C9): 25 ms is
// a timeout grant, not a wall-clock or delivery bound. The deadline
// is taken after the trylock and frame build; a bbc_write that
// overruns its timeout, preemption while holding write_mtx (no
// priority inheritance), and radio FIFO/resend queueing behind the
// chunk are all outside it. What it does bound, when the timeout
// is honoured, is the granted write time a log chunk can add to a
// sender queued behind it - and only when the log won the trylock
// first; queued behind them, the chunk retries/drops instead of
// waiting. Bench-measure the wall delay; do not quote 25 ms as it.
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
// P1/AR9311 only: the Lite build does not compile logstream.c in
// and its dispatch is inert (C24, Makefile/commands.c/ground.c).
int logstream_start(void);
// One KA_CMD_LOGS payload from the ground (commands.c dispatch).
// Never blocks the receive thread on the radio: it records the
// command and wakes the stream thread, which sends.
void logstream_command(const uint8_t *p, int len);
