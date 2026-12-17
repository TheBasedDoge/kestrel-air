// The air log stream: previous.log and current.log under
// /run/kestrel-air/ (the supervisor's rotation), tailed and sent to
// the ground as KA_MSG_LOG chunks (wire v2, protocol/kestrel_air.h)
// while the ground has it on (KA_CMD_LOGS). Starts off at every air
// start; an old ground never commands it and is sent nothing. The
// pure decisions - wire format, command validation, enable/resume
// plan, token bucket, catch-up mapping, backlog skip, retry and
// heartbeat policy - are in ground/logstream.h, host-tested; here:
// the thread, the files, the sending.
//
// One low-priority thread, a 100 ms poll while on and idle, asleep
// on a condition while off. It never blocks the video, the reports,
// the acknowledgements or the FC relay: chunks go through
// ground_send_log (trylock, one frame, 25 ms timeout budget - not a
// wall bound, logstream.h C9 - retried bounded at the next wake
// rather than queued behind them), one chunk per wake with a 10 ms
// mutex-free window after every attempt so a burst cannot re-win
// the non-FIFO write mutex ahead of a queued acknowledgement
// (logstream.h), the rate is token-bucketed by Link Fallback rung,
// and backlog sheds by skipping the cursor in the file - the file
// is the only queue. Memory is fixed: one chunk buffer, no
// allocation.
//
// Run111 semantics (run110 swarm audit): proof and heartbeat are
// distinct flags, never RESYNC provenance (C5); every chunk
// declares tail_offset (C3); a 1 Hz zero-text heartbeat while on
// and idle proves liveness so silence cannot grade as completeness
// (C2); the cursor, anchor and counters are retained across flap
// and disable and a re-enable resumes from the ground's expected
// offset or the air cursor instead of restarting catch-up, so a
// flap period shorter than the catch-up drain still advances the
// live tail (C7; live-tail-first backfill not taken, logstream.h);
// a dropped chunk retries bounded before it counts as dropped (C3);
// generation identity is dev+inode, a pending-unknown advance
// gap-flags, counters are cumulative across resyncs, and
// supervisor drop notes are surfaced in dropped_before (C27).
//
// KA_LOGSTREAM_DIR overrides the log directory: bench/test only
// (the host tests point it at a temp directory), loud in the log
// when in effect and documented in README/settings (C24); unset,
// /run/kestrel-air as the supervisor lays it out. The Lite build
// does not compile this file in at all (Makefile) and its
// KA_CMD_LOGS dispatch is inert - pruned means deleted, not
// dormant (C24). The stream's own log lines (transitions, a
// minute's stats, refused garbage once per shape/value/state) land
// in the log it tails; they are bounded so the stream cannot feed
// itself.
#include "ground/logstream.h"
#include "ground/internal.h"

#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include "common/clock.h"
#include "radio/radio.h"
#include "video/video.h"

// ---- commanded state (the receive thread writes, the stream thread reads) ----

static pthread_mutex_t mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t cv;
static int cv_ready;
static int desired_on;              // commanded on
static int enable_requested;        // thread to plan this enable (proof/resume/catch-up)
static int req_has_resume;          // extended enable: the ground's cursor follows
static uint32_t req_run_id;
static uint64_t req_expected;
static logstream_refusals refusals;
static char log_dir[256] = "/run/kestrel-air";

void logstream_command(const uint8_t *p, int len) {
    const logstream_cmd cmd = logstream_cmd_parse(len, p);
    int log_garbage = 0, log_enable = 0, log_disable = 0, was_on = 0;
    pthread_mutex_lock(&mtx);
    was_on = desired_on;
    if (cmd.kind == LOGSTREAM_CMD_GARBAGE) {
        log_garbage = logstream_refusal_should_log(&refusals, desired_on, len, p);
    } else if (cmd.kind == LOGSTREAM_CMD_ENABLE) {
        // Record and wake; the stream thread plans proof vs resume
        // vs catch-up against the retained cursor (logstream.h).
        // A later enable before the thread wakes supersedes this
        // one - the ground's latest expected offset is the truth.
        desired_on = 1;
        enable_requested = 1;
        req_has_resume = cmd.has_resume;
        req_run_id = cmd.run_id;
        req_expected = cmd.expected;
        log_enable = 1;
        if (cv_ready) pthread_cond_signal(&cv);
    } else if (desired_on || enable_requested) {
        desired_on = 0;
        enable_requested = 0;
        log_disable = 1;
        if (cv_ready) pthread_cond_signal(&cv);
    }
    pthread_mutex_unlock(&mtx);
    if (log_garbage)
        printf("logstream: garbage KA_CMD_LOGS len=%d value=%d refused, stream %s unchanged\n",
               len, len >= 2 ? p[1] : -1, was_on ? "on" : "off");
    if (log_enable && cmd.has_resume)
        printf("logstream: enable commanded, resume run=%08x expected=%llu (air run=%08x)\n",
               cmd.run_id, (unsigned long long)cmd.expected, ground_run_id());
    else if (log_enable)
        printf("logstream: enable commanded, legacy (run=%08x)\n", ground_run_id());
    if (log_disable)
        puts("logstream: disable commanded");
}

// ---- stream state (the stream thread only) ------------------------------------

// Which segment the open fd is: the snapshot's previous (catch-up,
// the snapshot's current still to come), the current file (live
// tail), or a drained old current (rotated away, the new current
// still to come).
enum { SEG_NONE = 0, SEG_PREV, SEG_CURR, SEG_OLD };
// Segment ids for the backlog skip: the open fd, previous.log's
// path, current.log's path.
enum { SEGID_FD = 0, SEGID_PREV_PATH, SEGID_CURR_PATH };

typedef struct {
    int fd;
    dev_t dev;
    ino_t ino;
    int kind;
    uint64_t vstart;        // virtual offset of the segment's first byte
    uint64_t pos;           // next byte to send, in the segment; cursor = vstart + pos
    uint64_t prev_snap_size;   // SEG_PREV: previous.log's size at the snapshot
    int pending_known;      // SEG_PREV: the snapshot's current exists (else it may appear)
    dev_t pending_dev;
    ino_t pending_ino;
    uint64_t pending_vstart;
    uint64_t snap_tail_v;   // bytes before this are catchup-flagged
    // Anchor generation identity (C27): the pair a catch-up/resume
    // anchored on, dev+inode. An extended resume is only honoured
    // while the pair on disk is still this generation; a rotation
    // since makes expected unverifiable and falls back to catch-up.
    int anchored;
    int anchor_have_prev, anchor_have_curr;
    dev_t anchor_prev_dev, anchor_curr_dev;
    ino_t anchor_prev_ino, anchor_curr_ino;
    uint64_t anchor_prev_size, anchor_curr_size;
    int latch_gap, latch_rotation;   // flags for the next chunk sent
    uint32_t dropped_pending;        // lost since the last chunk sent (dropped_before)
    // Cumulative since the thread started, never reset per resync
    // (C27): a resync is a new segment for the ground, not a new
    // stream, and resetting hid exactly the loss the stats exist
    // to show.
    uint64_t sent_chunks, sent_text, dropped_total, last_sent_end_v;
    uint64_t heartbeats, retries, partial_drops, debounced;
    uint64_t supervisor_dropped;     // surfaced supervisor drop notes (C27)
    int pending_resync;     // the resync chunk still to send (before any data)
    int resync_latch_gap;   // GAP/dropped_before ride on that resync chunk
    uint64_t resync_offset;
    uint64_t resync_sent_offset;   // offset of the resync chunk last sent
    int resync_drop_logged;
    int have_last_resync;
    uint64_t last_resync_ms;   // last resync planned (the debounce window)
    int pending_proof;      // a debounced enable's proof chunk still to send
    int have_last_proof;
    uint64_t last_proof_ms; // last proof chunk sent (the proof rate bound)
    int have_last_chunk_sent;
    uint64_t last_chunk_sent_ms;   // last chunk of any kind sent (heartbeat idle)
    uint64_t last_heartbeat_attempt_ms;
    int have_last_send;
    uint64_t last_send_us;  // last send attempt's return (the chunk gap)
    int retry_attempts;     // attempts at the chunk at retry_offset (C3)
    uint64_t retry_offset;
    // Supervisor-note scan carry (logstream.h): the tail of the
    // last text scanned, so a note split across chunks still
    // matches, and the watermark of notes already counted.
    uint8_t scan_carry[64];
    int scan_carry_len;
    uint64_t scan_carry_vstart, scan_watermark, scan_offset;
    int scan_offset_valid;
    uint64_t last_stats_ms, last_shed_log_ms;
    logstream_bucket bucket;
} stream;

static uint64_t cursor_v(const stream *s) { return s->vstart + s->pos; }
static uint64_t cursor_or_resync(const stream *s) {
    return s->fd >= 0 ? cursor_v(s) : s->resync_offset;
}

static void path_of(char *out, size_t cap, const char *name) {
    snprintf(out, cap, "%s/%s", log_dir, name);
}

// stat a log path: 1 present (size/dev/ino filled), 0 absent.
static int stat_log(const char *name, uint64_t *size, dev_t *dev, ino_t *ino) {
    char path[320];
    struct stat st;
    path_of(path, sizeof(path), name);
    if (stat(path, &st) || !S_ISREG(st.st_mode)) return 0;
    *size = st.st_size > 0 ? (uint64_t)st.st_size : 0;
    *dev = st.st_dev;
    *ino = st.st_ino;
    return 1;
}

static int same_path_file(dev_t dev_a, ino_t ino_a, dev_t dev_b, ino_t ino_b) {
    return logstream_same_file((uint64_t)dev_a, (uint64_t)ino_a,
                               (uint64_t)dev_b, (uint64_t)ino_b);
}

// Open a log path as the segment. want_ino 0 accepts whatever is
// there now (a gap advance); else the file must still be the one
// the snapshot saw, dev and inode (C27), or the open fails and the
// next poll retries - a rotation between stat and open must not
// silently swap segments.
static int open_seg(stream *s, const char *name, int kind, uint64_t vstart, uint64_t pos,
                    dev_t want_dev, ino_t want_ino) {
    char path[320];
    struct stat st;
    path_of(path, sizeof(path), name);
    const int fd = open(path, O_RDONLY);
    if (fd < 0) return 0;
    if (fstat(fd, &st) ||
        (want_ino && !same_path_file(st.st_dev, st.st_ino, want_dev, want_ino))) {
        close(fd);
        return 0;
    }
    if (s->fd >= 0) close(s->fd);
    s->fd = fd;
    s->dev = st.st_dev;
    s->ino = st.st_ino;
    s->kind = kind;
    s->vstart = vstart;
    s->pos = pos;
    return 1;
}

static void unanchor(stream *s) {
    if (s->fd >= 0) close(s->fd);
    s->fd = -1;
    s->kind = SEG_NONE;
    s->vstart = s->pos = 0;
    s->pending_known = 0;
}

// The declared tail (C3): the stream's high-water as known now,
// from the open segment and what the paths hold. Every chunk
// carries it, so the ground can tell a prefix from a complete
// stream. Never behind the cursor.
static uint64_t compute_tail(stream *s) {
    uint64_t prev_size = 0, curr_size = 0;
    dev_t prev_dev = 0, curr_dev = 0;
    ino_t prev_ino = 0, curr_ino = 0;
    const int have_prev = stat_log("previous.log", &prev_size, &prev_dev, &prev_ino);
    const int have_curr = stat_log("current.log", &curr_size, &curr_dev, &curr_ino);
    struct stat st;
    const uint64_t fd_size = s->fd >= 0 && fstat(s->fd, &st) == 0 && st.st_size > 0
                                 ? (uint64_t)st.st_size : s->pos;
    uint64_t tail;
    if (s->kind == SEG_PREV) {
        tail = s->pending_vstart;
        if (s->pending_known && have_curr &&
            same_path_file(curr_dev, curr_ino, s->pending_dev, s->pending_ino))
            tail += curr_size;
        else if (s->pending_known && have_prev &&
                 same_path_file(prev_dev, prev_ino, s->pending_dev, s->pending_ino)) {
            tail += prev_size;
            if (have_curr) tail += curr_size;   // the new current after it
        } else if (!s->pending_known && have_curr)
            tail += curr_size;   // appeared since the snapshot (generation unknown)
    } else if (s->kind == SEG_OLD) {
        tail = s->vstart + fd_size;
        if (have_curr && !same_path_file(curr_dev, curr_ino, s->dev, s->ino))
            tail += curr_size;
    } else if (s->kind == SEG_CURR) {
        tail = s->vstart + fd_size;
        if (have_curr && same_path_file(curr_dev, curr_ino, s->dev, s->ino) &&
            s->vstart + curr_size > tail)
            tail = s->vstart + curr_size;
    } else {
        tail = s->snap_tail_v;
    }
    const uint64_t cursor = cursor_or_resync(s);
    return tail > cursor ? tail : cursor;
}

// Anchor the cursor on a fresh snapshot of previous+current: the
// catch-up plan (logstream.h) says where in which file to start.
// No file yet, or both empty with no current: unanchored, the poll
// retries and anchors when a file appears (the resync chunk has
// already proven the stream running). Records the anchor
// generation identity. Returns 1 anchored on a file.
static int anchor_files(stream *s) {
    uint64_t prev_size = 0, curr_size = 0;
    dev_t prev_dev = 0, curr_dev = 0;
    ino_t prev_ino = 0, curr_ino = 0;
    const int have_prev = stat_log("previous.log", &prev_size, &prev_dev, &prev_ino);
    const int have_curr = stat_log("current.log", &curr_size, &curr_dev, &curr_ino);
    const logstream_catchup plan =
        logstream_plan_catchup(have_prev, prev_size, have_curr, curr_size);
    s->anchored = 1;
    s->anchor_have_prev = have_prev;
    s->anchor_prev_dev = prev_dev;
    s->anchor_prev_ino = prev_ino;
    s->anchor_prev_size = plan.prev_size;
    s->anchor_have_curr = have_curr;
    s->anchor_curr_dev = curr_dev;
    s->anchor_curr_ino = curr_ino;
    s->anchor_curr_size = curr_size;
    s->resync_offset = plan.start_v;
    s->snap_tail_v = plan.tail_v;
    if (plan.start_seg == 0) {
        if (!open_seg(s, "previous.log", SEG_PREV, 0, plan.start_off, prev_dev, prev_ino)) {
            unanchor(s);
            return 0;
        }
        s->prev_snap_size = plan.prev_size;
        s->pending_known = have_curr;
        s->pending_dev = curr_dev;
        s->pending_ino = curr_ino;
        s->pending_vstart = plan.prev_size;
        return 1;
    }
    if (plan.start_seg == 1) {
        if (!open_seg(s, "current.log", SEG_CURR, plan.prev_size, plan.start_off,
                      curr_dev, curr_ino)) {
            unanchor(s);
            return 0;
        }
        return 1;
    }
    // Nothing to catch up. A present-but-empty current is the live
    // tail from offset 0; anything else waits for a file to appear.
    if (have_curr && open_seg(s, "current.log", SEG_CURR, 0, 0, curr_dev, curr_ino)) {
        s->snap_tail_v = 0;
        return 1;
    }
    unanchor(s);
    return 0;
}

static void scan_reset(stream *s) {
    s->scan_carry_len = 0;
    s->scan_watermark = 0;
    s->scan_offset_valid = 0;
}

// A catch-up resync: fresh anchor, the zero-text RESYNC chunk to
// send before any data. Counters and the bucket are NOT reset
// (C27; a disable/enable flap must not mint a fresh burst or erase
// the dropped total). The gap latch clears: the RESYNC provenance
// itself says this segment starts at its offset, and the catch-up
// bound is not dropped bytes.
static void plan_catchup(stream *s) {
    s->latch_gap = s->latch_rotation = 0;
    s->dropped_pending = 0;
    s->retry_attempts = 0;
    scan_reset(s);
    s->pending_resync = 1;
    s->resync_latch_gap = 0;
    s->resync_drop_logged = 0;
    s->pending_proof = 0;       // the resync chunk supersedes any queued proof
    anchor_files(s);
}

// Is the ground's expected offset within the pair generation the
// anchor recorded (or, with no anchor yet, within the pair on
// disk)? Fills the pair's prev size and tail in virtual offsets.
// A rotation since the anchor, a truncated current, or an expected
// past the tail is outside: the caller falls back to catch-up
// rather than splicing bytes from a different generation (C27).
static int expected_within_pair(stream *s, uint64_t expected,
                                uint64_t *prev_size_v, uint64_t *tail_v) {
    uint64_t prev_size = 0, curr_size = 0;
    dev_t prev_dev = 0, curr_dev = 0;
    ino_t prev_ino = 0, curr_ino = 0;
    const int have_prev = stat_log("previous.log", &prev_size, &prev_dev, &prev_ino);
    const int have_curr = stat_log("current.log", &curr_size, &curr_dev, &curr_ino);
    if (s->anchored && (s->anchor_have_prev || s->anchor_have_curr)) {
        if (s->anchor_have_prev &&
            (!have_prev || !same_path_file(prev_dev, prev_ino,
                                           s->anchor_prev_dev, s->anchor_prev_ino) ||
             prev_size != s->anchor_prev_size))
            return 0;
        if (!s->anchor_have_prev && have_prev) return 0;   // a previous appeared: rotated
        if (s->anchor_have_curr &&
            (!have_curr || !same_path_file(curr_dev, curr_ino,
                                           s->anchor_curr_dev, s->anchor_curr_ino)))
            return 0;
        *prev_size_v = s->anchor_have_prev ? s->anchor_prev_size : 0;
        // A current that appeared after an anchor with a previous
        // but no current is a generation we cannot verify: only
        // the previous is within the pair (advance gap-flags into
        // it, C27). With no previous either, the appearing current
        // is the pair.
        if (have_curr && (s->anchor_have_curr || !s->anchor_have_prev))
            *tail_v = *prev_size_v + curr_size;
        else
            *tail_v = *prev_size_v;
    } else {
        *prev_size_v = have_prev ? prev_size : 0;
        *tail_v = *prev_size_v + (have_curr ? curr_size : 0);
    }
    if (expected > *tail_v) return 0;
    if (expected < *prev_size_v) return have_prev;
    if (expected == *prev_size_v && *prev_size_v > 0 && !have_curr) return have_prev;
    return have_curr || expected == *tail_v;
}

// Resume at the ground's expected offset: reposition the segment
// in the pair, RESYNC there with the tail declared. The ground's
// cursor is the truth, so the gap latch clears - rewinding resends
// what it missed, skipping ahead passes only what it already has.
static void plan_resume_expected(stream *s, uint64_t expected,
                                 uint64_t prev_size_v, uint64_t tail_v) {
    uint64_t prev_size = 0, curr_size = 0;
    dev_t prev_dev = 0, curr_dev = 0;
    ino_t prev_ino = 0, curr_ino = 0;
    const int have_prev = stat_log("previous.log", &prev_size, &prev_dev, &prev_ino);
    const int have_curr = stat_log("current.log", &curr_size, &curr_dev, &curr_ino);
    if (!s->anchored || (!s->anchor_have_prev && !s->anchor_have_curr)) {
        // First anchor is this resume: record the generation.
        s->anchored = 1;
        s->anchor_have_prev = have_prev;
        s->anchor_prev_dev = prev_dev;
        s->anchor_prev_ino = prev_ino;
        s->anchor_prev_size = prev_size_v;
        s->anchor_have_curr = have_curr;
        s->anchor_curr_dev = curr_dev;
        s->anchor_curr_ino = curr_ino;
        s->anchor_curr_size = curr_size;
        scan_reset(s);
    }
    s->latch_gap = s->latch_rotation = 0;
    s->dropped_pending = 0;
    s->retry_attempts = 0;
    s->scan_carry_len = 0;
    s->scan_offset_valid = 0;
    s->snap_tail_v = tail_v;
    s->resync_offset = expected;
    s->pending_resync = 1;
    s->resync_latch_gap = 0;
    s->resync_drop_logged = 0;
    s->pending_proof = 0;
    int opened = 0;
    if (expected < prev_size_v && have_prev) {
        opened = open_seg(s, "previous.log", SEG_PREV, 0, expected, prev_dev, prev_ino);
        if (opened) {
            s->prev_snap_size = prev_size_v;
            s->pending_known = have_curr;
            s->pending_dev = curr_dev;
            s->pending_ino = curr_ino;
            s->pending_vstart = prev_size_v;
        }
    } else if (have_curr) {
        opened = open_seg(s, "current.log", SEG_CURR, prev_size_v,
                          expected - prev_size_v, curr_dev, curr_ino);
    } else if (have_prev) {
        opened = open_seg(s, "previous.log", SEG_PREV, 0, prev_size_v,
                          prev_dev, prev_ino);
        if (opened) {
            s->prev_snap_size = prev_size_v;
            s->pending_known = 0;
            s->pending_vstart = prev_size_v;
        }
    }
    if (!opened && (have_prev || have_curr)) plan_catchup(s);   // raced a rotation
    else if (!opened) unanchor(s);   // empty pair, expected 0: resync proves, poll anchors
}

// Resume at the retained air cursor (legacy re-enable): RESYNC at
// the cursor, tail declared, gap latch riding if set. No rewind,
// no catch-up restart - the flap-starvation fix (C7).
static void plan_resume_cursor(stream *s) {
    s->pending_resync = 1;
    s->resync_latch_gap = s->latch_gap;
    s->resync_offset = cursor_or_resync(s);
    s->resync_drop_logged = 0;
    s->pending_proof = 0;
}

// Plan one enable against retained progress (logstream.h).
static void plan_enable(stream *s, int has_resume, uint32_t run_id, uint64_t expected,
                        int was_on) {
    const uint64_t now = mono_ms();
    const uint64_t cursor = cursor_or_resync(s);
    uint64_t prev_size_v = 0, tail_v = 0;
    const int within = has_resume && expected_within_pair(s, expected, &prev_size_v, &tail_v);
    const int plan = logstream_enable_plan(
        was_on, s->fd >= 0, has_resume, run_id == ground_run_id(), within,
        expected, cursor, s->have_last_resync ? s->last_resync_ms : 0, now);
    // From off there is no debounce: the pure plan's debounced
    // branch needs enabled, and a first resync long ago must not
    // proof-answer a fresh enable. was_on carries that.
    switch (plan) {
    case LOGSTREAM_PLAN_PROOF:
        s->pending_proof = 1;
        s->debounced++;
        break;
    case LOGSTREAM_PLAN_RESUME_EXPECTED:
        plan_resume_expected(s, expected, prev_size_v, tail_v);
        s->have_last_resync = 1;
        s->last_resync_ms = now;
        printf("logstream: resume at ground expected=%llu cursor was %llu tail=%llu\n",
               (unsigned long long)expected, (unsigned long long)cursor,
               (unsigned long long)tail_v);
        break;
    case LOGSTREAM_PLAN_RESUME_CURSOR:
        plan_resume_cursor(s);
        s->have_last_resync = 1;
        s->last_resync_ms = now;
        printf("logstream: resume at retained cursor=%llu tail=%llu\n",
               (unsigned long long)cursor, (unsigned long long)compute_tail(s));
        break;
    default:
        plan_catchup(s);
        s->have_last_resync = 1;
        s->last_resync_ms = now;
        printf("logstream: catch-up resync offset=%llu tail=%llu %s\n",
               (unsigned long long)s->resync_offset,
               (unsigned long long)s->snap_tail_v,
               s->fd >= 0 ? "log open" : "no log file yet");
        break;
    }
}

// Send one chunk; 1 sent, 0 dropped whole (trylock busy), -1
// dropped partial (a truncated frame went out; the ground's parser
// rejects it, so a retry cannot duplicate accepted text). Zero-text
// chunks (resync, proof, heartbeat, end) do not draw on the bucket:
// they are rare, debounced or rate-bounded, and they are the
// running/liveness proof - they must not wait for tokens. Every
// attempt, sent or dropped, stamps last_send_us on return: the next
// attempt, of any kind, waits out the chunk gap from there
// (logstream.h), so no two chunks can hold write_mtx back to back
// ahead of a queued acknowledgement.
static int send_chunk(stream *s, uint8_t flags, uint64_t offset, uint64_t tail,
                      const uint8_t *text, int n) {
    uint8_t payload[KA_LOG_HDR_LEN + KA_LOG_TEXT_MAX];
    if (tail < offset + (uint64_t)(n > 0 ? n : 0)) tail = offset + (uint64_t)(n > 0 ? n : 0);
    logstream_encode_header(payload, flags, ground_run_id(), offset,
                            s->dropped_pending, tail);
    if (n > 0) {
        memcpy(payload + KA_LOG_HDR_LEN, text, (size_t)n);
        logstream_sanitize(payload + KA_LOG_HDR_LEN, n);
    }
    const int sent = ground_send_log(payload, KA_LOG_HDR_LEN + n);
    s->last_send_us = mono_us();
    s->have_last_send = 1;
    if (sent == 1) {
        s->have_last_chunk_sent = 1;
        s->last_chunk_sent_ms = mono_ms();
    }
    return sent;
}

// Milliseconds of chunk gap still to wait before the next attempt.
static int gap_wait_ms(const stream *s) {
    return s->have_last_send ? logstream_gap_wait_ms(s->last_send_us, mono_us()) : 0;
}

// The open segment is drained; move to the next one if it is
// there. 1 moved (or renamed back), 0 wait for it to appear.
// Rotation mid-catch-up: the snapshot's current is now
// previous.log's path, and is read next, then the new current -
// no bytes lost. A double rotation loses the snapshot's current
// whole: advance to the new current with a gap, offsets kept
// continuous (the lost length is unknowable; gap_before says so).
// A current that appears after a snapshot with none is a
// generation we cannot verify - it may be the first, or a later
// one whose predecessor rotated away unseen - so that advance
// gap-flags too (C27 pending-unknown), dropped_before 0.
static int advance(stream *s) {
    uint64_t prev_size = 0, curr_size = 0;
    dev_t prev_dev = 0, curr_dev = 0;
    ino_t prev_ino = 0, curr_ino = 0;
    const int have_prev = stat_log("previous.log", &prev_size, &prev_dev, &prev_ino);
    const int have_curr = stat_log("current.log", &curr_size, &curr_dev, &curr_ino);
    if (s->kind == SEG_PREV) {
        if (s->pending_known && have_curr &&
            same_path_file(curr_dev, curr_ino, s->pending_dev, s->pending_ino))
            return open_seg(s, "current.log", SEG_CURR, s->pending_vstart, 0,
                            curr_dev, curr_ino);
        if (s->pending_known && have_prev &&
            same_path_file(prev_dev, prev_ino, s->pending_dev, s->pending_ino)) {
            if (!open_seg(s, "previous.log", SEG_OLD, s->pending_vstart, 0,
                          prev_dev, prev_ino))
                return 0;
            s->latch_rotation = 1;
            return 1;
        }
        if (!s->pending_known && have_curr) {
            if (!open_seg(s, "current.log", SEG_CURR, s->pending_vstart, 0,
                          curr_dev, curr_ino))
                return 0;
            s->latch_gap = 1;        // pending-unknown generation (C27)
            s->latch_rotation = 1;
            return 1;
        }
        if (s->pending_known && have_curr) {   // the snapshot's current is gone whole
            const uint64_t v = cursor_v(s);
            if (!open_seg(s, "current.log", SEG_CURR, v, 0, 0, 0)) return 0;
            s->latch_gap = 1;
            s->latch_rotation = 1;
            if (s->snap_tail_v > v) s->snap_tail_v = v;
            return 1;
        }
        return 0;   // no current yet: wait
    }
    if (s->kind == SEG_OLD) {
        if (have_curr && same_path_file(curr_dev, curr_ino, s->dev, s->ino)) {
            s->kind = SEG_CURR;   // renamed back: live again
            return 1;
        }
        if (have_curr) {
            if (!open_seg(s, "current.log", SEG_CURR, cursor_v(s), 0, 0, 0)) return 0;
            s->latch_rotation = 1;
            return 1;
        }
        return 0;
    }
    return 0;   // SEG_CURR is the live tail; nothing follows it yet
}

// Shed backlog past the bound (logstream_backlog_skip): build the
// segment runs the cursor could land in from what the paths hold
// now, and move. Dropped bytes are accounted only once the move
// has actually happened.
static void shed_backlog(stream *s, uint64_t fd_size) {
    uint64_t prev_size = 0, curr_size = 0;
    dev_t prev_dev = 0, curr_dev = 0;
    ino_t prev_ino = 0, curr_ino = 0;
    const int have_prev = stat_log("previous.log", &prev_size, &prev_dev, &prev_ino);
    const int have_curr = stat_log("current.log", &curr_size, &curr_dev, &curr_ino);
    logstream_seg segs[3];
    int n = 0, curr_rotated = 0;
    uint64_t tail_v;
    if (s->kind == SEG_PREV) {
        segs[n++] = (logstream_seg){ s->vstart, s->prev_snap_size, SEGID_FD };
        tail_v = s->pending_vstart;
        if (s->pending_known && have_curr &&
            same_path_file(curr_dev, curr_ino, s->pending_dev, s->pending_ino)) {
            segs[n++] = (logstream_seg){ s->pending_vstart, curr_size, SEGID_CURR_PATH };
            tail_v += curr_size;
        } else if (s->pending_known && have_prev &&
                   same_path_file(prev_dev, prev_ino, s->pending_dev, s->pending_ino)) {
            segs[n++] = (logstream_seg){ s->pending_vstart, prev_size, SEGID_PREV_PATH };
            tail_v += prev_size;
            if (have_curr) {
                segs[n++] = (logstream_seg){ tail_v, curr_size, SEGID_CURR_PATH };
                tail_v += curr_size;
                curr_rotated = 1;
            }
        } else if (!s->pending_known && have_curr) {
            segs[n++] = (logstream_seg){ s->pending_vstart, curr_size, SEGID_CURR_PATH };
            tail_v += curr_size;
        }
        // Pending lost whole: shed only within previous; the gap
        // advance at its end re-anchors the accounting.
    } else if (s->kind == SEG_OLD) {
        segs[n++] = (logstream_seg){ s->vstart, fd_size, SEGID_FD };
        tail_v = s->vstart + fd_size;
        if (have_curr && !same_path_file(curr_dev, curr_ino, s->dev, s->ino)) {
            segs[n++] = (logstream_seg){ tail_v, curr_size, SEGID_CURR_PATH };
            tail_v += curr_size;
            curr_rotated = 1;
        }
    } else {   // SEG_CURR
        segs[n++] = (logstream_seg){ s->vstart, fd_size, SEGID_FD };
        tail_v = s->vstart + fd_size;
    }
    uint64_t target_v, seg_off, dropped;
    int seg_idx;
    if (!logstream_backlog_skip(segs, n, cursor_v(s), tail_v,
                                &target_v, &seg_idx, &seg_off, &dropped))
        return;
    const logstream_seg *land = &segs[seg_idx];
    int moved = 0;
    if (land->id == SEGID_FD) {
        s->pos = seg_off;
        moved = 1;
    } else if (land->id == SEGID_PREV_PATH) {
        moved = open_seg(s, "previous.log", SEG_OLD, land->vstart, seg_off,
                         prev_dev, prev_ino);
        if (moved) s->latch_rotation = 1;
    } else {
        moved = open_seg(s, "current.log", SEG_CURR, land->vstart, seg_off,
                         curr_dev, curr_ino);
        if (moved && curr_rotated) s->latch_rotation = 1;
    }
    if (!moved) return;   // raced a rotation; the next poll re-decides
    s->dropped_pending = logstream_sat_add32(s->dropped_pending, dropped);
    s->dropped_total += dropped;
    s->latch_gap = 1;
    s->retry_attempts = 0;   // the cursor moved; any retry chunk is shed with it
    s->scan_carry_len = 0;
    s->scan_offset_valid = 0;
    // Throttled: a writer outrunning the stream sheds every wake,
    // and this line lands in the log being tailed. The minute
    // stats carry the dropped total either way.
    if (mono_ms() - s->last_shed_log_ms >= 10000) {
        s->last_shed_log_ms = mono_ms();
        printf("logstream: backlog shed, skipped %llu B to offset %llu\n",
               (unsigned long long)dropped, (unsigned long long)target_v);
    }
}

// Scan one data chunk's text for a supervisor drop note before it
// is sent, folding any newly surfaced bytes into dropped_pending
// and the gap latch so this chunk's header carries them (C27).
// Once per offset: a retry resends the same text and must not
// count the note twice.
static void scan_supervisor(stream *s, uint64_t offset, const uint8_t *text, int n) {
    if (s->scan_offset_valid && s->scan_offset == offset) return;
    uint8_t buf[64 + KA_LOG_TEXT_MAX];
    int len = 0;
    uint64_t buf_vstart = offset;
    if (s->scan_carry_len > 0 &&
        s->scan_carry_vstart + (uint64_t)s->scan_carry_len == offset) {
        memcpy(buf, s->scan_carry, (size_t)s->scan_carry_len);
        len = s->scan_carry_len;
        buf_vstart = s->scan_carry_vstart;
    }
    memcpy(buf + len, text, (size_t)n);
    len += n;
    uint64_t watermark = s->scan_watermark;
    const uint64_t dropped = logstream_scan_supervisor_dropped(
        buf, len, buf_vstart, s->scan_watermark, &watermark);
    s->scan_watermark = watermark;
    if (dropped) {
        s->supervisor_dropped += dropped;
        s->dropped_total += dropped;
        s->dropped_pending = logstream_sat_add32(s->dropped_pending, dropped);
        s->latch_gap = 1;
        printf("logstream: supervisor dropped %llu B surfaced at offset %llu\n",
               (unsigned long long)dropped, (unsigned long long)offset);
    }
    const int carry = len > 63 ? 63 : len;
    memcpy(s->scan_carry, buf + len - carry, (size_t)carry);
    s->scan_carry_len = carry;
    s->scan_carry_vstart = offset + (uint64_t)n - (uint64_t)carry;
    s->scan_offset = offset;
    s->scan_offset_valid = 1;
}

// One wake's work while on: anchor if a file appeared, notice
// rotation and truncation, shed backlog, send at most one chunk
// (the chunk gap, logstream.h). Returns how long to sleep before
// the next wake.
static int step(stream *s) {
    if (s->fd < 0) {
        if (!anchor_files(s)) return LOGSTREAM_POLL_MS;   // still no log file
        // Anchored on appearance, after the resync chunk went
        // with no file to measure: if the catch-up now starts
        // past that chunk's offset, send the resync chunk again
        // at the true start, so a resync chunk's offset is
        // always the first data chunk's offset.
        if (s->resync_offset != s->resync_sent_offset) {
            s->pending_resync = 1;
            s->resync_latch_gap = 0;
            s->resync_drop_logged = 0;
            return 1;
        }
    }
    // Rotation and truncation of the live file, noticed by
    // dev+inode and size against the open segment (C27).
    if (s->kind == SEG_CURR) {
        uint64_t curr_size = 0;
        dev_t curr_dev = 0;
        ino_t curr_ino = 0;
        if (!stat_log("current.log", &curr_size, &curr_dev, &curr_ino)) {
            s->kind = SEG_OLD;   // gone: drain the fd, await the new current
        } else if (!same_path_file(curr_dev, curr_ino, s->dev, s->ino)) {
            s->kind = SEG_OLD;   // rotated: drain, then the new current
            s->latch_rotation = 1;
        } else if (curr_size < s->pos) {
            // Truncated under the cursor (copytruncate): the bytes
            // between are lost uncounted; restart this file at the
            // cursor's virtual offset, gap and rotation flagged.
            s->vstart = cursor_v(s);
            s->pos = 0;
            s->latch_gap = 1;
            s->latch_rotation = 1;
            s->retry_attempts = 0;
            s->scan_carry_len = 0;
            s->scan_offset_valid = 0;
            if (s->snap_tail_v > s->vstart) s->snap_tail_v = s->vstart;
        }
    }
    struct stat st;
    uint64_t fd_size = fstat(s->fd, &st) ? s->pos : (st.st_size > 0 ? (uint64_t)st.st_size : 0);
    shed_backlog(s, fd_size);
    if (fstat(s->fd, &st) == 0) fd_size = st.st_size > 0 ? (uint64_t)st.st_size : 0;

    for (;;) {
        pthread_mutex_lock(&mtx);
        const int stop = !desired_on || enable_requested;
        pthread_mutex_unlock(&mtx);
        if (stop || !radio_connected()) return LOGSTREAM_POLL_MS;
        if (s->pos >= fd_size) {
            if (!advance(s)) return LOGSTREAM_POLL_MS;
            if (fstat(s->fd, &st) == 0) fd_size = st.st_size > 0 ? (uint64_t)st.st_size : 0;
            continue;
        }
        // The chunk gap, however this wake arrived (a command
        // signal or a spurious wake must not shorten it).
        const int gap = gap_wait_ms(s);
        if (gap) return gap;
        const int rung = video_link_fallback_rung();
        const int avail = logstream_bucket_available(&s->bucket, rung, mono_ms());
        const uint64_t pending = fd_size - s->pos;
        const int n = logstream_chunk_len(pending, avail);
        if (!n) {
            const int want = (pending > 256 ? 256 : (int)pending) + LOGSTREAM_FRAME_BYTES;
            uint32_t wait = logstream_bucket_wait_ms(&s->bucket, rung, want);
            if (wait < 10) wait = 10;
            if (wait > LOGSTREAM_POLL_MS) wait = LOGSTREAM_POLL_MS;
            return (int)wait;
        }
        uint8_t text[KA_LOG_TEXT_MAX];
        const ssize_t got = pread(s->fd, text, (size_t)n, (off_t)s->pos);
        if (got <= 0) return LOGSTREAM_POLL_MS;   // shrank under us; re-decide next wake
        const uint64_t offset = cursor_v(s);
        if (s->retry_offset != offset) s->retry_attempts = 0;
        s->retry_offset = offset;
        scan_supervisor(s, offset, text, (int)got);
        uint8_t flags = 0;
        if (offset < s->snap_tail_v) flags |= KA_LOG_F_CATCHUP;
        if (s->latch_gap) flags |= KA_LOG_F_GAP;
        if (s->latch_rotation) flags |= KA_LOG_F_ROTATION;
        const int sent = send_chunk(s, flags, offset, compute_tail(s), text, (int)got);
        if (sent == 1) {
            logstream_bucket_spend(&s->bucket, (int)got + LOGSTREAM_FRAME_BYTES);
            s->pos += (uint64_t)got;
            s->sent_chunks++;
            s->sent_text += (uint64_t)got;
            s->last_sent_end_v = cursor_v(s);
            s->dropped_pending = 0;
            s->latch_gap = s->latch_rotation = 0;
            s->retry_attempts = 0;
            // One chunk per wake: sleep the chunk gap, or the
            // bucket wait for the next chunk if longer, before
            // sending again - a burst's second chunk must not
            // re-win write_mtx ahead of a queued acknowledgement.
            return logstream_after_send_sleep_ms(&s->bucket, rung,
                                                 fd_size > s->pos ? fd_size - s->pos : 0);
        }
        // Dropped whole or partial (C3): the cursor does not
        // advance; retry the same bytes at the next wake, bounded.
        // The bucket is not spent on an unsent chunk. Only when
        // the bound is exhausted do the bytes count as dropped,
        // with an honest GAP on the next chunk.
        s->retry_attempts++;
        s->retries++;
        if (sent < 0) s->partial_drops++;
        if (logstream_retry_again(s->retry_attempts))
            return LOGSTREAM_CHUNK_GAP_MS;   // retry next wake
        s->pos += (uint64_t)got;
        s->dropped_pending = logstream_sat_add32(s->dropped_pending, (uint64_t)got);
        s->dropped_total += (uint64_t)got;
        s->latch_gap = 1;
        s->retry_attempts = 0;
        printf("logstream: chunk at offset %llu dropped after %d attempts, %zd B gap\n",
               (unsigned long long)offset, LOGSTREAM_RETRY_MAX, got);
        return LOGSTREAM_POLL_MS;
    }
}

static void log_stats(stream *s, const char *what) {
    const int rung = video_link_fallback_rung();
    // Rate and rung in force are logged (C10): the LF-off/R0 full
    // rate is a budget policy still Alex's, visible here rather
    // than silently changed. Counters are cumulative (C27).
    printf("logstream: %s sent=%llu chunks %llu B dropped=%llu B supervisor_dropped=%llu B "
           "last_offset=%llu cursor=%llu tail=%llu rung=%d rate=%d B/s debounced=%llu "
           "heartbeats=%llu retries=%llu partial=%llu\n",
           what, (unsigned long long)s->sent_chunks, (unsigned long long)s->sent_text,
           (unsigned long long)s->dropped_total,
           (unsigned long long)s->supervisor_dropped,
           (unsigned long long)s->last_sent_end_v,
           (unsigned long long)cursor_or_resync(s),
           (unsigned long long)compute_tail(s),
           rung, logstream_rate_bps(rung),
           (unsigned long long)s->debounced,
           (unsigned long long)s->heartbeats,
           (unsigned long long)s->retries,
           (unsigned long long)s->partial_drops);
}

// Sleep, waking at once on a command.
static void wait_ms(int ms) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    ts.tv_sec += ms / 1000;
    ts.tv_nsec += (long)(ms % 1000) * 1000000L;
    if (ts.tv_nsec >= 1000000000L) {
        ts.tv_sec++;
        ts.tv_nsec -= 1000000000L;
    }
    pthread_mutex_lock(&mtx);
    if (desired_on && !enable_requested)
        pthread_cond_timedwait(&cv, &mtx, &ts);
    pthread_mutex_unlock(&mtx);
}

static void *thread(void *arg) {
    (void)arg;
    // Low priority by mechanism, not by nice: the 100 ms poll,
    // the token bucket and the trylock-drop are what make the log
    // yield. A niced thread preempted while holding write_mtx
    // would stretch ground_send_log's timeout budget for everyone
    // queued behind it, so it runs at the default priority and
    // simply asks for very little.
    stream s;
    memset(&s, 0, sizeof(s));
    s.fd = -1;
    s.last_stats_ms = mono_ms();
    logstream_bucket_init(&s.bucket, mono_ms());
    int was_on = 0;
    for (;;) {
        pthread_mutex_lock(&mtx);
        while (!desired_on && !enable_requested)
            pthread_cond_wait(&cv, &mtx);
        const int do_enable = enable_requested;
        const int has_resume = req_has_resume;
        const uint32_t run_id = req_run_id;
        const uint64_t expected = req_expected;
        enable_requested = 0;
        pthread_mutex_unlock(&mtx);
        if (do_enable) {
            plan_enable(&s, has_resume, run_id, expected, was_on);
            was_on = 1;
        }
        // On: resync chunk first (the segment start), then a
        // queued debounced-enable proof, then a heartbeat when
        // idle at the tail, then data - one chunk per wake, each
        // gated by the chunk gap. Paused while the radio is
        // unconnected, cursor and queued proof retained; the
        // ground resumes on link-up with its expected offset.
        for (;;) {
            pthread_mutex_lock(&mtx);
            const int on = desired_on, again = enable_requested;
            pthread_mutex_unlock(&mtx);
            if (!on || again) break;
            int sleep = LOGSTREAM_POLL_MS;
            if (radio_connected()) {
                const int gap = gap_wait_ms(&s);
                if (s.pending_resync) {
                    if (gap) {
                        sleep = gap;
                    } else if (send_chunk(&s, logstream_resync_flags(s.resync_latch_gap),
                                          s.resync_offset, compute_tail(&s),
                                          NULL, 0) == 1) {
                        s.pending_resync = 0;
                        s.pending_proof = 0;
                        s.resync_sent_offset = s.resync_offset;
                        if (s.resync_latch_gap) {
                            s.dropped_pending = 0;
                            s.latch_gap = 0;
                        }
                        s.resync_latch_gap = 0;
                        sleep = LOGSTREAM_CHUNK_GAP_MS;
                        printf("logstream: running, resync sent offset=%llu tail=%llu %s\n",
                               (unsigned long long)s.resync_offset,
                               (unsigned long long)compute_tail(&s),
                               s.fd >= 0 ? "log open" : "no log file yet");
                    } else if (!s.resync_drop_logged) {
                        s.resync_drop_logged = 1;
                        puts("logstream: resync chunk dropped, retrying");
                    }
                } else if (s.pending_proof && !gap &&
                           logstream_proof_due(s.have_last_proof, s.last_proof_ms,
                                               mono_ms())) {
                    // The debounced enable's proof: PROOF flag,
                    // never RESYNC (C5), zero text at the cursor
                    // with the tail declared, bucket bypassed,
                    // catch-up not restarted. A gap latch rides on
                    // it with dropped_before exact and is cleared,
                    // so the next data chunk chains from the proof
                    // without reporting the same loss twice. A
                    // dropped proof stays queued and retries.
                    if (send_chunk(&s, logstream_proof_flags(s.latch_gap),
                                   cursor_or_resync(&s), compute_tail(&s),
                                   NULL, 0) == 1) {
                        s.pending_proof = 0;
                        s.have_last_proof = 1;
                        s.last_proof_ms = mono_ms();
                        s.dropped_pending = 0;
                        s.latch_gap = 0;
                        sleep = LOGSTREAM_CHUNK_GAP_MS;
                    }
                } else if (!gap && !s.pending_proof &&
                           cursor_or_resync(&s) >= compute_tail(&s) &&
                           mono_ms() - s.last_heartbeat_attempt_ms >= LOGSTREAM_HEARTBEAT_MS &&
                           logstream_heartbeat_due(1, s.have_last_chunk_sent,
                                                   s.last_chunk_sent_ms, mono_ms())) {
                    // Idle at the tail for a second (C2): a
                    // zero-text HEARTBEAT at cursor+tail, bucket
                    // bypassed, so the ground sees liveness and a
                    // declared tail instead of silence. Supervisor
                    // drops already folded into dropped_pending
                    // ride on it with the gap latch. A dropped
                    // heartbeat retries at the next period, not in
                    // a spin.
                    s.last_heartbeat_attempt_ms = mono_ms();
                    if (send_chunk(&s, logstream_heartbeat_flags(s.latch_gap),
                                   cursor_or_resync(&s), compute_tail(&s),
                                   NULL, 0) == 1) {
                        s.heartbeats++;
                        s.dropped_pending = 0;
                        s.latch_gap = 0;
                        sleep = LOGSTREAM_CHUNK_GAP_MS;
                    }
                } else {
                    // Data, including while a proof is queued
                    // behind its rate bound or the chunk gap:
                    // step gap-gates itself and data is proof.
                    sleep = step(&s);
                }
            }
            if (mono_ms() - s.last_stats_ms >= 60000) {
                s.last_stats_ms = mono_ms();
                log_stats(&s, "on");
            }
            wait_ms(sleep);
        }
        pthread_mutex_lock(&mtx);
        int still_on = desired_on || enable_requested;
        pthread_mutex_unlock(&mtx);
        if (!still_on && was_on) {
            // Disable: the END chunk best-effort with bounded
            // retries (C3), tail declared, then stop. The cursor,
            // anchor, fd and counters are retained for a resume
            // (C7) - one fd held while off, like tail -F, bounded
            // by the supervisor's pair. The chunk gap applies
            // here too, and a re-enable in the window supersedes
            // the END chunk entirely.
            int sent = 0;
            for (int attempt = 0; attempt < LOGSTREAM_RETRY_MAX && !sent; attempt++) {
                const int gap = gap_wait_ms(&s);
                if (gap) usleep((useconds_t)gap * 1000);
                pthread_mutex_lock(&mtx);
                still_on = desired_on || enable_requested;
                pthread_mutex_unlock(&mtx);
                if (still_on) break;
                sent = send_chunk(&s, logstream_end_flags(s.latch_gap),
                                  cursor_or_resync(&s), compute_tail(&s),
                                  NULL, 0) == 1;
                if (!sent) s.retries++;
            }
            if (!still_on) {
                if (sent) {
                    s.dropped_pending = 0;
                    s.latch_gap = 0;
                }
                s.pending_resync = 0;
                s.pending_proof = 0;
                log_stats(&s, sent ? "off, end chunk sent" : "off, end chunk dropped");
                was_on = 0;
            }
        }
    }
    return NULL;
}

int logstream_start(void) {
    const char *dir = getenv("KA_LOGSTREAM_DIR");
    if (dir && *dir && strlen(dir) < sizeof(log_dir)) {
        snprintf(log_dir, sizeof(log_dir), "%s", dir);
        // Bench/test override, loud (C24): a unit streaming from
        // anywhere but the supervisor's pair must say so in the
        // log it streams.
        printf("logstream: KA_LOGSTREAM_DIR override in effect: %s "
               "(bench/test; default /run/kestrel-air)\n", log_dir);
    }
    pthread_condattr_t attr;
    pthread_condattr_init(&attr);
    pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
    pthread_cond_init(&cv, &attr);
    pthread_condattr_destroy(&attr);
    pthread_mutex_lock(&mtx);
    cv_ready = 1;
    pthread_mutex_unlock(&mtx);
    pthread_t t;
    if (pthread_create(&t, NULL, thread, NULL)) {
        puts("logstream: thread would not start, log stream unavailable");
        return -1;
    }
    pthread_detach(t);
    return 0;
}
