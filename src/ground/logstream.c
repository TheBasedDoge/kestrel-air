// The air log stream: previous.log and current.log under
// /run/kestrel-air/ (the supervisor's rotation), tailed and sent to
// the ground as KA_MSG_LOG chunks while the ground has it on
// (KA_CMD_LOGS). Starts off at every air start; an old ground never
// commands it and is sent nothing. The pure decisions - wire
// format, command validation, debounce, token bucket, catch-up
// mapping, backlog skip - are in ground/logstream.h, host-tested;
// here: the thread, the files, the sending.
//
// One low-priority thread, a 100 ms poll while on and idle, asleep
// on a condition while off. It never blocks the video, the reports,
// the acknowledgements or the FC relay: chunks go through
// ground_send_log (trylock, one frame, 25 ms bound, dropped rather
// than queued behind them), one chunk per wake with a 10 ms
// mutex-free window after every attempt so a burst cannot re-win
// the non-FIFO write mutex ahead of a queued acknowledgement
// (logstream.h), the rate is token-bucketed by Link Fallback rung,
// and backlog sheds by skipping the cursor in the file - the file
// is the only queue. Memory is fixed: one chunk buffer, no
// allocation. A debounced re-enable is answered with a zero-text
// proof chunk at the cursor (logstream.h), never a catch-up
// restart.
//
// KA_LOGSTREAM_DIR overrides the log directory (bench bring-up, and
// the host tests); unset, /run/kestrel-air as the supervisor lays
// it out. The stream's own log lines (transitions, a minute's
// stats, refused garbage once per value) land in the log it tails;
// they are bounded so the stream cannot feed itself.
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
static int resync_requested;        // thread to re-anchor and send the resync chunk
static int proof_requested;         // debounced enable: thread to send a proof chunk
static uint64_t last_resync_cmd_ms; // for the re-enable debounce
static unsigned debounced_count;    // enables the debounce turned away (proof sent)
static logstream_refusals refusals;
static char log_dir[256] = "/run/kestrel-air";

void logstream_command(const uint8_t *p, int len) {
    const int cls = logstream_cmd_classify(len, p);
    const uint64_t now = mono_ms();
    int log_garbage = 0, log_enable = 0, log_disable = 0, was_on = 0;
    pthread_mutex_lock(&mtx);
    was_on = desired_on;
    if (cls == LOGSTREAM_CMD_GARBAGE) {
        log_garbage = logstream_refusal_should_log(&refusals, desired_on, len, p);
    } else if (cls == LOGSTREAM_CMD_ENABLE) {
        if (logstream_enable_decision(desired_on, last_resync_cmd_ms, now) ==
            LOGSTREAM_ENABLE_RESYNC) {
            desired_on = 1;
            resync_requested = 1;
            proof_requested = 0;   // the resync chunk is the proof
            last_resync_cmd_ms = now;
            log_enable = 1;
            if (cv_ready) pthread_cond_signal(&cv);
        } else {
            // Debounced: no catch-up restart, but answer with a
            // proof chunk at the cursor (logstream.h) - a quiet
            // log would otherwise leave the ground hearing
            // nothing after its link-flap resend. Coalesced here
            // and rate-bounded in the thread; counted for the
            // minute stats, not logged per flap.
            debounced_count++;
            proof_requested = 1;
            if (cv_ready) pthread_cond_signal(&cv);
        }
    } else if (desired_on) {
        desired_on = 0;
        resync_requested = 0;
        proof_requested = 0;   // no proof after the end chunk
        log_disable = 1;
        if (cv_ready) pthread_cond_signal(&cv);
    }
    pthread_mutex_unlock(&mtx);
    if (log_garbage)
        printf("logstream: garbage KA_CMD_LOGS len=%d value=%d refused, stream %s unchanged\n",
               len, len >= 2 ? p[1] : -1, was_on ? "on" : "off");
    if (log_enable)
        printf("logstream: enable commanded, resyncing (run=%08x)\n", ground_run_id());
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
    int latch_gap, latch_rotation;   // flags for the next chunk sent
    uint32_t dropped_pending;        // lost since the last chunk sent (dropped_before)
    uint64_t sent_chunks, sent_text, dropped_total, last_sent_end_v;
    int pending_resync;     // the resync chunk still to send (before any data)
    uint64_t resync_offset;
    uint64_t resync_sent_offset;   // offset of the resync chunk last sent
    int resync_drop_logged;
    int pending_proof;      // a debounced enable's proof chunk still to send
    int have_last_proof;
    uint64_t last_proof_ms; // last proof chunk sent (the proof rate bound)
    int have_last_send;
    uint64_t last_send_us;  // last send attempt's return (the chunk gap)
    uint64_t last_stats_ms, last_shed_log_ms;
    logstream_bucket bucket;
} stream;

static uint64_t cursor_v(const stream *s) { return s->vstart + s->pos; }

static void path_of(char *out, size_t cap, const char *name) {
    snprintf(out, cap, "%s/%s", log_dir, name);
}

// stat a log path: 1 present (size/ino/dev filled), 0 absent.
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

// Open a log path as the segment. want_ino 0 accepts whatever is
// there now (a gap advance); else the file must still be the one
// the snapshot saw, or the open fails and the next poll retries -
// a rotation between stat and open must not silently swap segments.
static int open_seg(stream *s, const char *name, int kind, uint64_t vstart, uint64_t pos,
                    ino_t want_ino) {
    char path[320];
    struct stat st;
    path_of(path, sizeof(path), name);
    const int fd = open(path, O_RDONLY);
    if (fd < 0) return 0;
    if (fstat(fd, &st) || (want_ino && st.st_ino != want_ino)) {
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

// Anchor the cursor on a fresh snapshot of previous+current: the
// catch-up plan (logstream.h) says where in which file to start.
// No file yet, or both empty with no current: unanchored, the poll
// retries and anchors when a file appears (the resync chunk has
// already proven the stream running). Returns 1 anchored.
static int anchor(stream *s) {
    uint64_t prev_size = 0, curr_size = 0;
    dev_t prev_dev = 0, curr_dev = 0;
    ino_t prev_ino = 0, curr_ino = 0;
    const int have_prev = stat_log("previous.log", &prev_size, &prev_dev, &prev_ino);
    const int have_curr = stat_log("current.log", &curr_size, &curr_dev, &curr_ino);
    const logstream_catchup plan =
        logstream_plan_catchup(have_prev, prev_size, have_curr, curr_size);
    s->resync_offset = plan.start_v;
    s->snap_tail_v = plan.tail_v;
    if (plan.start_seg == 0) {
        if (!open_seg(s, "previous.log", SEG_PREV, 0, plan.start_off, prev_ino)) {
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
        if (!open_seg(s, "current.log", SEG_CURR, plan.prev_size, plan.start_off, curr_ino)) {
            unanchor(s);
            return 0;
        }
        return 1;
    }
    // Nothing to catch up. A present-but-empty current is the live
    // tail from offset 0; anything else waits for a file to appear.
    if (have_curr && open_seg(s, "current.log", SEG_CURR, 0, 0, curr_ino)) {
        s->snap_tail_v = 0;
        return 1;
    }
    unanchor(s);
    return 0;
}

// A resync: fresh anchor, fresh session counters, the zero-text
// resync chunk to send before any data. The bucket is not reset:
// a disable/enable flap must not mint a fresh burst each time.
static void resync(stream *s) {
    s->latch_gap = s->latch_rotation = 0;
    s->dropped_pending = 0;
    s->sent_chunks = s->sent_text = s->dropped_total = 0;
    s->last_sent_end_v = 0;
    s->pending_resync = 1;
    s->resync_drop_logged = 0;
    s->pending_proof = 0;       // the resync chunk supersedes any queued proof
    s->have_last_proof = 0;     // a new session's first proof is prompt
    s->last_stats_ms = mono_ms();
    s->last_shed_log_ms = 0;
    anchor(s);
}

// Send one chunk; 1 sent, 0 dropped (trylock busy or the frame
// would not go in its bound). Zero-text chunks (resync, proof,
// end) do not draw on the bucket: they are rare, debounced or
// rate-bounded, and the resync and proof chunks are the running
// proof - they must not wait for tokens. Every attempt, sent or
// dropped, stamps last_send_us on return: the next attempt, of
// any kind, waits out the chunk gap from there (logstream.h), so
// no two chunks can hold write_mtx back to back ahead of a queued
// acknowledgement.
static int send_chunk(stream *s, uint8_t flags, uint64_t offset, const uint8_t *text, int n) {
    uint8_t payload[KA_LOG_HDR_LEN + KA_LOG_TEXT_MAX];
    logstream_encode_header(payload, flags, ground_run_id(), offset, s->dropped_pending);
    if (n > 0) {
        memcpy(payload + KA_LOG_HDR_LEN, text, (size_t)n);
        logstream_sanitize(payload + KA_LOG_HDR_LEN, n);
    }
    const int sent = ground_send_log(payload, KA_LOG_HDR_LEN + n);
    s->last_send_us = mono_us();
    s->have_last_send = 1;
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
static int advance(stream *s) {
    uint64_t prev_size = 0, curr_size = 0;
    dev_t prev_dev = 0, curr_dev = 0;
    ino_t prev_ino = 0, curr_ino = 0;
    const int have_prev = stat_log("previous.log", &prev_size, &prev_dev, &prev_ino);
    const int have_curr = stat_log("current.log", &curr_size, &curr_dev, &curr_ino);
    if (s->kind == SEG_PREV) {
        if (s->pending_known && have_curr && curr_ino == s->pending_ino)
            return open_seg(s, "current.log", SEG_CURR, s->pending_vstart, 0, curr_ino);
        if (s->pending_known && have_prev && prev_ino == s->pending_ino) {
            if (!open_seg(s, "previous.log", SEG_OLD, s->pending_vstart, 0, prev_ino))
                return 0;
            s->latch_rotation = 1;
            return 1;
        }
        if (!s->pending_known && have_curr)
            return open_seg(s, "current.log", SEG_CURR, s->pending_vstart, 0, curr_ino);
        if (s->pending_known && have_curr) {   // the snapshot's current is gone whole
            const uint64_t v = cursor_v(s);
            if (!open_seg(s, "current.log", SEG_CURR, v, 0, 0)) return 0;
            s->latch_gap = 1;
            s->latch_rotation = 1;
            if (s->snap_tail_v > v) s->snap_tail_v = v;
            return 1;
        }
        return 0;   // no current yet: wait
    }
    if (s->kind == SEG_OLD) {
        if (have_curr && curr_ino == s->ino) {   // renamed back: live again
            s->kind = SEG_CURR;
            return 1;
        }
        if (have_curr) {
            if (!open_seg(s, "current.log", SEG_CURR, cursor_v(s), 0, 0)) return 0;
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
        if (s->pending_known && have_curr && curr_ino == s->pending_ino) {
            segs[n++] = (logstream_seg){ s->pending_vstart, curr_size, SEGID_CURR_PATH };
            tail_v += curr_size;
        } else if (s->pending_known && have_prev && prev_ino == s->pending_ino) {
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
        if (have_curr && curr_ino != s->ino) {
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
        moved = open_seg(s, "previous.log", SEG_OLD, land->vstart, seg_off, prev_ino);
        if (moved) s->latch_rotation = 1;
    } else {
        moved = open_seg(s, "current.log", SEG_CURR, land->vstart, seg_off, curr_ino);
        if (moved && curr_rotated) s->latch_rotation = 1;
    }
    if (!moved) return;   // raced a rotation; the next poll re-decides
    s->dropped_pending = logstream_sat_add32(s->dropped_pending, dropped);
    s->dropped_total += dropped;
    s->latch_gap = 1;
    // Throttled: a writer outrunning the stream sheds every wake,
    // and this line lands in the log being tailed. The minute
    // stats carry the dropped total either way.
    if (mono_ms() - s->last_shed_log_ms >= 10000) {
        s->last_shed_log_ms = mono_ms();
        printf("logstream: backlog shed, skipped %llu B to offset %llu\n",
               (unsigned long long)dropped, (unsigned long long)target_v);
    }
}

// One wake's work while on: anchor if a file appeared, notice
// rotation and truncation, shed backlog, send at most one chunk
// (the chunk gap, logstream.h). Returns how long to sleep before
// the next wake.
static int step(stream *s) {
    if (s->fd < 0) {
        if (!anchor(s)) return LOGSTREAM_POLL_MS;   // still no log file
        // Anchored on appearance, after the resync chunk went
        // with no file to measure: if the catch-up now starts
        // past that chunk's offset, send the resync chunk again
        // at the true start, so a resync chunk's offset is
        // always the first data chunk's offset.
        if (s->resync_offset != s->resync_sent_offset) {
            s->pending_resync = 1;
            s->resync_drop_logged = 0;
            return 1;
        }
    }
    // Rotation and truncation of the live file, noticed by inode
    // and size against the open segment.
    if (s->kind == SEG_CURR) {
        uint64_t curr_size = 0;
        dev_t curr_dev = 0;
        ino_t curr_ino = 0;
        if (!stat_log("current.log", &curr_size, &curr_dev, &curr_ino)) {
            s->kind = SEG_OLD;   // gone: drain the fd, await the new current
        } else if (curr_ino != s->ino) {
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
            if (s->snap_tail_v > s->vstart) s->snap_tail_v = s->vstart;
        }
    }
    struct stat st;
    uint64_t fd_size = fstat(s->fd, &st) ? s->pos : (st.st_size > 0 ? (uint64_t)st.st_size : 0);
    shed_backlog(s, fd_size);
    if (fstat(s->fd, &st) == 0) fd_size = st.st_size > 0 ? (uint64_t)st.st_size : 0;

    for (;;) {
        pthread_mutex_lock(&mtx);
        const int stop = !desired_on || resync_requested;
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
        uint8_t flags = 0;
        if (cursor_v(s) < s->snap_tail_v) flags |= KA_LOG_F_CATCHUP;
        if (s->latch_gap) flags |= KA_LOG_F_GAP;
        if (s->latch_rotation) flags |= KA_LOG_F_ROTATION;
        if (send_chunk(s, flags, cursor_v(s), text, (int)got)) {
            logstream_bucket_spend(&s->bucket, (int)got + LOGSTREAM_FRAME_BYTES);
            s->pos += (uint64_t)got;
            s->sent_chunks++;
            s->sent_text += (uint64_t)got;
            s->last_sent_end_v = cursor_v(s);
            s->dropped_pending = 0;
            s->latch_gap = s->latch_rotation = 0;
            // One chunk per wake: sleep the chunk gap, or the
            // bucket wait for the next chunk if longer, before
            // sending again - a burst's second chunk must not
            // re-win write_mtx ahead of a queued acknowledgement.
            return logstream_after_send_sleep_ms(&s->bucket, rung,
                                                 fd_size > s->pos ? fd_size - s->pos : 0);
        } else {
            // Dropped, not queued: the bytes are lost, counted,
            // and the next chunk carries the gap. One drop a wake:
            // whatever holds the radio now gets its turn first.
            s->pos += (uint64_t)got;
            s->dropped_pending = logstream_sat_add32(s->dropped_pending, (uint64_t)got);
            s->dropped_total += (uint64_t)got;
            s->latch_gap = 1;
            return LOGSTREAM_POLL_MS;
        }
    }
}

static void log_stats(const stream *s, const char *what) {
    unsigned debounced;
    pthread_mutex_lock(&mtx);
    debounced = debounced_count;
    pthread_mutex_unlock(&mtx);
    printf("logstream: %s sent=%llu chunks %llu B dropped=%llu B last_offset=%llu "
           "cursor=%llu rung=%d debounced=%u\n",
           what, (unsigned long long)s->sent_chunks, (unsigned long long)s->sent_text,
           (unsigned long long)s->dropped_total, (unsigned long long)s->last_sent_end_v,
           (unsigned long long)(s->fd >= 0 ? cursor_v(s) : 0),
           video_link_fallback_rung(), debounced);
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
    if (desired_on && !resync_requested)
        pthread_cond_timedwait(&cv, &mtx, &ts);
    pthread_mutex_unlock(&mtx);
}

static void *thread(void *arg) {
    (void)arg;
    // Low priority by mechanism, not by nice: the 100 ms poll,
    // the token bucket and the trylock-drop are what make the log
    // yield. A niced thread preempted while holding write_mtx
    // would stretch ground_send_log's 25 ms bound for everyone
    // queued behind it, so it runs at the default priority and
    // simply asks for very little.
    stream s;
    memset(&s, 0, sizeof(s));
    s.fd = -1;
    logstream_bucket_init(&s.bucket, mono_ms());
    int was_on = 0;
    for (;;) {
        pthread_mutex_lock(&mtx);
        while (!desired_on && !resync_requested)
            pthread_cond_wait(&cv, &mtx);
        const int do_resync = resync_requested;
        resync_requested = 0;
        pthread_mutex_unlock(&mtx);
        if (do_resync) {
            resync(&s);
            was_on = 1;
        }
        // On: resync chunk first (the running proof), then a
        // queued debounced-enable proof, then data - one chunk
        // per wake, each gated by the chunk gap. Paused while
        // the radio is unconnected, cursor and queued proof
        // retained; the ground resyncs on link-up to cover the
        // gap.
        for (;;) {
            pthread_mutex_lock(&mtx);
            const int on = desired_on, again = resync_requested;
            const int proof_req = proof_requested;
            proof_requested = 0;
            pthread_mutex_unlock(&mtx);
            if (!on || again) {
                s.pending_proof = 0;   // the end/resync chunk supersedes it
                break;
            }
            if (proof_req) s.pending_proof = 1;
            int sleep = LOGSTREAM_POLL_MS;
            if (radio_connected()) {
                const int gap = gap_wait_ms(&s);
                if (s.pending_resync) {
                    if (gap) {
                        sleep = gap;
                    } else if (send_chunk(&s, KA_LOG_F_RESYNC, s.resync_offset, NULL, 0)) {
                        s.pending_resync = 0;
                        s.pending_proof = 0;
                        s.resync_sent_offset = s.resync_offset;
                        s.dropped_pending = 0;
                        sleep = LOGSTREAM_CHUNK_GAP_MS;
                        printf("logstream: running, resync sent offset=%llu tail=%llu %s\n",
                               (unsigned long long)s.resync_offset,
                               (unsigned long long)s.snap_tail_v,
                               s.fd >= 0 ? "log open" : "no log file yet");
                    } else if (!s.resync_drop_logged) {
                        s.resync_drop_logged = 1;
                        puts("logstream: resync chunk dropped, retrying");
                    }
                } else if (s.pending_proof && !gap &&
                           logstream_proof_due(s.have_last_proof, s.last_proof_ms,
                                               mono_ms())) {
                    // The debounced enable's proof: zero text at
                    // the cursor, bucket bypassed, catch-up not
                    // restarted. A gap latch rides on it with
                    // dropped_before exact and is cleared, so
                    // the next data chunk chains from the proof
                    // without reporting the same loss twice. A
                    // dropped proof stays queued and retries.
                    const uint64_t at = s.fd >= 0 ? cursor_v(&s) : s.resync_offset;
                    if (send_chunk(&s, logstream_proof_flags(s.latch_gap), at, NULL, 0)) {
                        s.pending_proof = 0;
                        s.have_last_proof = 1;
                        s.last_proof_ms = mono_ms();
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
        int still_on = desired_on;
        pthread_mutex_unlock(&mtx);
        if (!still_on && was_on) {
            // Disable: the end chunk best-effort, then stop. The
            // cursor is dropped; a re-enable resyncs from scratch.
            // The chunk gap applies here too - a disable landing
            // just after a data chunk must not put the end chunk
            // back to back with it on write_mtx - so wait it out
            // (at most the gap), then re-check: a re-enable in
            // that window supersedes the end chunk entirely.
            const int gap = gap_wait_ms(&s);
            if (gap) usleep((useconds_t)gap * 1000);
            pthread_mutex_lock(&mtx);
            still_on = desired_on || resync_requested;
            pthread_mutex_unlock(&mtx);
            if (!still_on) {
                // GAP rides on the end chunk when bytes were
                // dropped before the cursor, with dropped_before
                // exact: the end offset is ahead of the ground's
                // expected offset and this says by how much.
                const int sent = send_chunk(&s, logstream_end_flags(s.latch_gap),
                                            s.fd >= 0 ? cursor_v(&s) : s.resync_offset,
                                            NULL, 0);
                log_stats(&s, sent ? "off, end chunk sent" : "off, end chunk dropped");
                unanchor(&s);
                s.pending_resync = 0;
                s.pending_proof = 0;
                was_on = 0;
            }
        }
    }
    return NULL;
}

int logstream_start(void) {
    const char *dir = getenv("KA_LOGSTREAM_DIR");
    if (dir && *dir && strlen(dir) < sizeof(log_dir))
        snprintf(log_dir, sizeof(log_dir), "%s", dir);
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
