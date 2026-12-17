// Messages with the ground over radio socket port 2, as the stock air app
// exchanges them ("SG" messages): the framing, the acknowledgements, the
// ground's commands and the air's periodic reports. Reverse-engineered;
// the framing rebuilt every frame of three captured sessions byte for byte.
//
// The frame is in frame.c, the air's reports in reports.c, the ground's
// commands in commands.c; here: sending, receiving and acknowledging.

#include "ground/ground.h"
#include "ground/internal.h"
#include "ground/frame.h"
#include "ground/logstream.h"
#include "ground/echo.h"
#include "ground/lanes.h"
#include "video/video.h"
#include "camera/image.h"
#include "app/app.h"
#include "app/state.h"

#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#include "radio/radio.h"
#include "app/config.h"
#include "kestrel_air.h"
#include "common/clock.h"
#include "common/crc.h"



static pthread_mutex_t tx_mtx = PTHREAD_MUTEX_INITIALIZER;
static uint8_t tx_seq;

// One writer at a time. The reports (the tick thread), the flight controller's
// relay (fc.c) and the acknowledgements (the receive thread) all write to the one
// control socket; a frame goes out in as many writes as the radio takes, and
// another thread's frame in between corrupts both - and the socket's byte
// count, after which every write fails and the ground hears nothing more.
static pthread_mutex_t write_mtx = PTHREAD_MUTEX_INITIALIZER;

static int write_frame_locked(const uint8_t *f, int n, int timeout_ms, int tries);

static void on_rx(const uint8_t *d, uint32_t n, void *arg);

// The socket counts the bytes written to it, and the goggle's end counts from
// zero each time its app starts: when the goggle's app restarts (the link stays
// up, so there is no link event) every write after fails. Writing again does not
// help; a new socket counts from zero too. Three reports in a row that the
// radio would not take, and it is reopened - at most every 3 s.
static void reopen_ctrl(void) {
    static uint32_t last_ms;
    uint32_t now = mono_ms32();
    if (last_ms && now - last_ms < 3000) return;
    last_ms = now;
    printf("ground: the control socket takes no writes - reopening it\n");
    bbc_close(&radio_ctrl);
    if (bbc_open(&radio_ctrl, 0, 2, 2, 0x800, on_rx, NULL)) puts("ground: the control socket would not reopen");
}

// Up to three tries of 200 ms, a few ms apart, as stock writes.
int write_frame(const uint8_t *f, int n, int timeout_ms, int tries) {
    static int failed_in_a_row;
    pthread_mutex_lock(&write_mtx);
    int r = write_frame_locked(f, n, timeout_ms, tries);
    if (tries >= 2) {                        // the reports; an acknowledgement's one quick try is not a verdict
        if (r >= 0) failed_in_a_row = 0;
        else if (++failed_in_a_row >= 3) { failed_in_a_row = 0; reopen_ctrl(); }
    }
    pthread_mutex_unlock(&write_mtx);
    return r;
}

static int write_frame_locked(const uint8_t *f, int n, int timeout_ms, int tries) {
    for (int t = 0; t < tries; t++) {
        int off = 0;
        while (off < n) {
            int w = bbc_write(&radio_ctrl, f + off, n - off, timeout_ms);
            if (w <= 0) break;
            off += w;
        }
        if (off == n) return n;
        usleep(5000 + (rand() % 8) * 1000);
    }
    return -1;
}

int ground_send(const uint8_t *payload, int len) {
    uint8_t f[4096 + 11];
    if (len > 0xffa) return 0;
    pthread_mutex_lock(&tx_mtx);
    uint8_t seq = ++tx_seq;
    pthread_mutex_unlock(&tx_mtx);
    int n = frame_build(f, seq, 0, payload, len);
    return write_frame(f, n, 200, 3);
}

// One log chunk (KA_MSG_LOG, ground/logstream.c): shed, never queue.
// The write mutex is trylocked - a report, acknowledgement or FC
// relay holding it drops the chunk outright, at no delay to them -
// and the one frame write is given a timeout budget of
// LOGSTREAM_SEND_BOUND_MS (25 ms): partial writes continue inside
// the budget, each granted only the whole milliseconds left
// (logstream_write_timeout_ms), and a remainder that will not go is
// dropped. Claim bound, corrected (C9): 25 ms is that timeout
// grant, not a wall-clock or delivery bound - the deadline is taken
// after the trylock and frame build, a bbc_write overrunning its
// timeout or preemption while holding write_mtx (no priority
// inheritance) stretches the wall delay, and radio FIFO/resend
// queueing behind the chunk is outside it entirely. Bench-measure
// the wall delay; do not quote 25 ms as it. The stream then waits
// out a 10 ms mutex-free window before its next chunk
// (logstream.h), so back-to-back chunks cannot stack the grant
// ahead of the queued sender. The video never takes this mutex at
// all. A dropped remainder leaves a truncated frame the ground's
// parser resyncs past, and the byte count both ends keep still
// agrees - the bytes written are the bytes counted. Failures here
// never count toward reopen_ctrl: a log chunk the radio would not
// take is not a verdict on the control socket. The sequence number
// is the shared tx_seq, consumed even when the chunk drops.
// 1 sent, 0 dropped whole (trylock busy, nothing written), -1
// dropped partial (a truncated frame went out; the caller retries
// bounded, C3, and the ground never accepted the partial text).
// P1/AR9311 only: the Lite build compiles no streamer (C24).
#ifdef KA_PLATFORM_AR9311
int ground_send_log(const uint8_t *payload, int len) {
    uint8_t f[KA_LOG_HDR_LEN + KA_LOG_TEXT_MAX + FRAME_OVERHEAD];
    if (len > KA_LOG_HDR_LEN + KA_LOG_TEXT_MAX) return 0;
    if (pthread_mutex_trylock(&write_mtx)) return 0;
    pthread_mutex_lock(&tx_mtx);
    uint8_t seq = ++tx_seq;
    pthread_mutex_unlock(&tx_mtx);
    int n = frame_build(f, seq, 0, payload, len);
    const uint64_t deadline = mono_us() + LOGSTREAM_SEND_BOUND_MS * 1000;
    int off = 0;
    while (off < n) {
        const int timeout = logstream_write_timeout_ms(deadline, mono_us());
        if (!timeout) break;
        int w = bbc_write(&radio_ctrl, f + off, n - off, timeout);
        if (w <= 0) break;
        off += w;
    }
    pthread_mutex_unlock(&write_mtx);
    return off == n ? 1 : off > 0 ? -1 : 0;
}
#endif

// ---- receive: ACK/dispatch lanes (run114, ground/lanes.h) -----------------
//
// rx_thread parses and dedups, enqueues the receipt ACK to a
// bounded queue a dedicated writer drains, dispatches the urgent
// lane inline (Link Fallback 0x4c, IDR 0x20, logs 0x42, echo
// 0x5f) and enqueues everything else to one ordered slow thread.
// ACK order (F7, lanes.h lane_ack_enqueue): urgent/dedup/empty
// enqueue the ACK before dispatch, as it was written before
// dispatch; a slow command enqueues its ACK only after the slow
// queue accepts it - a slow-full drop gets no ACK, so the ground
// retries instead of the command being lost silently behind a
// receipt ACK. A blocked ACK write (write_mtx behind a failing
// report, modelled worst ~636 ms) no longer delays dispatch, and
// a slow dispatch (SET_CHN_RES pipeline restart) no longer delays
// Link Fallback behind it (timeline: LF behind a slow
// SET_CHN_RES). Neither queue blocks rx: full drops the newest,
// counted and logged rate-limited - commanded != running is loud,
// and the echo record not advancing is the ground's divergence
// signal. An ACK-queue-full drop still dispatches. Ordering
// among slow commands is exact arrival order. Urgent jumping the
// slow queue, audited:
//  - IDR (0x20) counted >5 clears stream_pause: six urgent IDRs
//    can clear the pause while a slow SET_CHN_RES / INIT_CFG /
//    angle-stop is still queued. The read thread may then try to
//    create the encoder before the queued restart/stop lands;
//    the slow command still runs after and has the final word
//    (restart sequence, or stopped). Transient picture churn at
//    link-up, no state the slow lane does not overwrite.
//  - Link Fallback (0x4c) jumping slow manual Ring Cap / Link
//    Profile / Bitrate Share: those handlers store the manual
//    value while Link Fallback owns the actuator and restore it
//    on off, so landing after the rung is the same state as
//    landing before it - provided store+ownership check and
//    take/restore are serialised, which the one ownership mutex
//    now does (F3, video/link_fallback.h lf_own_*); unserialised,
//    both sides could read the other's old value and the newest
//    manual value was lost.
//  - Logs/echo toggles jumping settings: independent state.
// Liveness: both lane threads heartbeat on a 1 s timed wait;
// reports.c log_status prints depths/counters every second and
// logs loudly if a heartbeat goes stale (dead thread, or a slow
// dispatch running long - labelled as either).

#define ACK_Q_CAP 64    // receipt ACKs awaiting the writer
#define SLOW_Q_CAP 32   // slow commands awaiting dispatch

static uint8_t rxbuf[0x1400];
static int rxlen;
static pthread_mutex_t rx_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t rx_cv = PTHREAD_COND_INITIALIZER;

static void on_rx(const uint8_t *d, uint32_t n, void *arg) {
    (void)arg;
    pthread_mutex_lock(&rx_mtx);
    if (rxlen + (int)n > (int)sizeof(rxbuf)) {
        puts("ground: receive buffer full, reset");
        rxlen = 0;
    }
    if (n <= sizeof(rxbuf)) {
        memcpy(rxbuf + rxlen, d, n);
        rxlen += n;
    }
    pthread_cond_signal(&rx_cv);
    pthread_mutex_unlock(&rx_mtx);
}

// Lane counters: written by rx / writer / slow threads, read by
// log_status. Atomic adds/loads only; population is never silent.
static volatile unsigned ack_enqueued, ack_written, ack_dropped, ack_failed;
static volatile unsigned slow_enqueued, slow_done, slow_dropped;
static volatile unsigned lane_suppressed, lane_deduped;
static volatile uint64_t ack_hb_ms, slow_hb_ms;

// Suppression link generation (lanes.h): bumped on every link
// down/up edge (video_link, the radio event funnel), read by the
// slow thread at each suppression decision. Process state only,
// zero at air start like the cache it guards - an air restart
// clears both, nothing is persisted, so the ground's re-assert
// after a restart always dispatches.
static volatile unsigned suppress_gen;
void ground_link_event(void) {
    __atomic_add_fetch(&suppress_gen, 1, __ATOMIC_RELAXED);
}

static void hb(volatile uint64_t *slot) {
    __atomic_store_n(slot, mono_ms(), __ATOMIC_RELEASE);
}

// Rate-limited loud log for drop/suppress paths (1/s per site):
// the counter is the record, the line is the alarm.
static int loud_due(uint64_t *last_ms) {
    uint64_t now = mono_ms();
    if (now - *last_ms < 1000) return 0;
    *last_ms = now;
    return 1;
}

// ---- ACK queue + writer -----------------------------------------------------

typedef struct { uint8_t frame[16]; uint8_t len; } ack_entry;
static ack_entry ack_q[ACK_Q_CAP];
static lane_queue ack_queue = { ACK_Q_CAP, 0, 0 };
static pthread_mutex_t ack_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t ack_cv = PTHREAD_COND_INITIALIZER;

// Enqueue one receipt ACK; never blocks. 1 queued, 0 dropped full.
static int ack_enqueue(const uint8_t *frame, int len) {
    pthread_mutex_lock(&ack_mtx);
    int slot = lane_queue_push(&ack_queue);
    if (slot >= 0) {
        memcpy(ack_q[slot].frame, frame, (size_t)len);
        ack_q[slot].len = (uint8_t)len;
        pthread_cond_signal(&ack_cv);
    }
    pthread_mutex_unlock(&ack_mtx);
    if (slot < 0) {
        unsigned n = __atomic_add_fetch(&ack_dropped, 1, __ATOMIC_RELAXED);
        static uint64_t last_log;
        if (loud_due(&last_log))
            printf("ground: ACK queue full, receipt ACK dropped (%u total) - "
                   "dispatch proceeds, ground retry is the recovery\n", n);
        return 0;
    }
    __atomic_add_fetch(&ack_enqueued, 1, __ATOMIC_RELAXED);
    return 1;
}

static void *ack_writer_thread(void *arg) {
    (void)arg;
    for (;;) {
        hb(&ack_hb_ms);
        pthread_mutex_lock(&ack_mtx);
        while (!ack_queue.count) {
            struct timespec until;
            clock_gettime(CLOCK_REALTIME, &until);
            until.tv_sec += 1;
            if (pthread_cond_timedwait(&ack_cv, &ack_mtx, &until)) break;
            hb(&ack_hb_ms);
        }
        int slot = lane_queue_pop(&ack_queue);
        ack_entry e;
        if (slot >= 0) e = ack_q[slot];
        pthread_mutex_unlock(&ack_mtx);
        if (slot < 0) continue;    // heartbeat wake, nothing queued
        hb(&ack_hb_ms);
        // One quick try, as before: a receipt ACK that will not go
        // is not retried here; the ground's ACK timeout re-sends
        // the command with a fresh seq and suppression absorbs it.
        if (write_frame(e.frame, e.len, 10, 1) >= 0)
            __atomic_add_fetch(&ack_written, 1, __ATOMIC_RELAXED);
        else
            __atomic_add_fetch(&ack_failed, 1, __ATOMIC_RELAXED);
    }
    return NULL;
}

// ---- slow-dispatch queue + thread -------------------------------------------

typedef struct { uint8_t seq; int len; uint8_t *payload; } slow_entry;
static slow_entry slow_q[SLOW_Q_CAP];
static lane_queue slow_queue = { SLOW_Q_CAP, 0, 0 };
static pthread_mutex_t slow_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t slow_cv = PTHREAD_COND_INITIALIZER;

// Enqueue one slow command (payload copied); never blocks rx.
// 1 queued (rx then enqueues the ACK, F7), 0 dropped (full or no
// memory) - loud either way, and no ACK, so the ground retries.
static int slow_enqueue(int seq, const uint8_t *p, int len) {
    uint8_t *copy = malloc((size_t)len);
    if (!copy) {
        unsigned n = __atomic_add_fetch(&slow_dropped, 1, __ATOMIC_RELAXED);
        printf("ground: slow queue copy failed, cmd 0x%02x dropped "
               "(%u total) - no ACK, ground retries\n", p[0], n);
        return 0;
    }
    memcpy(copy, p, (size_t)len);
    pthread_mutex_lock(&slow_mtx);
    int slot = lane_queue_push(&slow_queue);
    if (slot >= 0) {
        slow_q[slot].seq = (uint8_t)seq;
        slow_q[slot].len = len;
        slow_q[slot].payload = copy;
        pthread_cond_signal(&slow_cv);
    }
    pthread_mutex_unlock(&slow_mtx);
    if (slot < 0) {
        free(copy);
        unsigned n = __atomic_add_fetch(&slow_dropped, 1, __ATOMIC_RELAXED);
        static uint64_t last_log;
        if (loud_due(&last_log))
            printf("ground: slow queue full, cmd 0x%02x dropped newest "
                   "(%u total) - no ACK, ground retries; commanded != "
                   "running, echo will not advance\n", p[0], n);
        return 0;
    }
    __atomic_add_fetch(&slow_enqueued, 1, __ATOMIC_RELAXED);
    return 1;
}

// Dispatch, then publish the echo record if recordable: after
// dispatch returns, dispatch-completed, not actuated (echo.h).
static void dispatch_and_record(int seq, const uint8_t *p, int len) {
    dispatch(p, len);
    if (len > 0 && echo_recordable(p[0]))
        echo_publish(seq, p[0], echo_hash16(p[0], p + 1, len - 1));
}

static void *slow_dispatch_thread(void *arg) {
    (void)arg;
    // Per-cmd last dispatch-completed, for recent-duplicate
    // suppression (lanes.h). This thread's alone: the decision is
    // taken in queue order, so an intervening different value
    // for the same cmd defeats suppression. Static, zero at air
    // start, never persisted: an air restart clears the cache.
    static lane_done_entry done[256];
    for (;;) {
        hb(&slow_hb_ms);
        pthread_mutex_lock(&slow_mtx);
        while (!slow_queue.count) {
            struct timespec until;
            clock_gettime(CLOCK_REALTIME, &until);
            until.tv_sec += 1;
            if (pthread_cond_timedwait(&slow_cv, &slow_mtx, &until)) break;
            hb(&slow_hb_ms);
        }
        int slot = lane_queue_pop(&slow_queue);
        slow_entry e;
        if (slot >= 0) e = slow_q[slot];
        pthread_mutex_unlock(&slow_mtx);
        if (slot < 0) continue;    // heartbeat wake, nothing queued
        hb(&slow_hb_ms);
        const int cmd = e.payload[0];
        const uint16_t hash = echo_hash16(cmd, e.payload + 1, e.len - 1);
        // Generation at decision time: a link edge since the last
        // dispatch of this cmd defeats suppression (re-assert
        // after a flap dispatches), and a dispatch spanning an
        // edge records the old generation, so it cannot eat the
        // re-assert either (lanes.h).
        const unsigned gen = __atomic_load_n(&suppress_gen,
                                             __ATOMIC_RELAXED);
        if (lane_suppress(&done[cmd], cmd, e.payload, e.len, mono_ms(), gen)) {
            // F1: publish the echo record under the retry's new
            // seq - the value is already applied, and the ground
            // judge matches seq+cmd+hash. Keeping the original
            // seq read as a false DIVERGED/WIRING FAULT.
            if (lane_suppressed_record(e.seq, cmd, hash))
                echo_publish(e.seq, cmd, hash);
            unsigned n = __atomic_add_fetch(&lane_suppressed, 1,
                                            __ATOMIC_RELAXED);
            static uint64_t last_log;
            if (loud_due(&last_log))
                printf("ground: cmd 0x%02x repeat suppressed (same value "
                       "dispatch-completed within %d ms; %u total, ACK "
                       "sent on acceptance, echo republished seq %d)\n",
                       cmd, LANE_SUPPRESS_WINDOW_MS, n, e.seq);
        } else {
            dispatch_and_record(e.seq, e.payload, e.len);
            lane_done_record(&done[cmd], e.payload, e.len, mono_ms(), gen);
            __atomic_add_fetch(&slow_done, 1, __ATOMIC_RELAXED);
        }
        free(e.payload);
    }
    return NULL;
}

void ground_lane_stats(ground_lane_snapshot *out) {
    pthread_mutex_lock(&ack_mtx);
    out->ack_depth = ack_queue.count;
    pthread_mutex_unlock(&ack_mtx);
    pthread_mutex_lock(&slow_mtx);
    out->slow_depth = slow_queue.count;
    pthread_mutex_unlock(&slow_mtx);
    out->ack_enqueued = ack_enqueued;
    out->ack_written = ack_written;
    out->ack_dropped = ack_dropped;
    out->ack_failed = ack_failed;
    out->slow_enqueued = slow_enqueued;
    out->slow_done = slow_done;
    out->slow_dropped = slow_dropped;
    out->suppressed = lane_suppressed;
    out->deduped = lane_deduped;
    out->ack_hb_ms = __atomic_load_n(&ack_hb_ms, __ATOMIC_ACQUIRE);
    out->slow_hb_ms = __atomic_load_n(&slow_hb_ms, __ATOMIC_ACQUIRE);
}

static void *rx_thread(void *arg) {
    (void)arg;
    static uint8_t buf[0x1400];
    int have = 0;
    lane_dedup_key last = { 0 };
    for (;;) {
        pthread_mutex_lock(&rx_mtx);
        while (!rxlen) pthread_cond_wait(&rx_cv, &rx_mtx);
        int n = rxlen < (int)sizeof(buf) - have ? rxlen : (int)sizeof(buf) - have;
        memcpy(buf + have, rxbuf, n);
        memmove(rxbuf, rxbuf + n, rxlen - n);
        rxlen -= n;
        pthread_mutex_unlock(&rx_mtx);
        have += n;

        int i = 0;
        while (have - i >= 6) {
            uint8_t *b = buf + i;
            int len = 0, r = frame_parse(b, have - i, &len);
            if (r == FRAME_MORE) break;               // the rest comes later
            if (r == FRAME_BAD_SUM) puts("ground: frame header checksum wrong");
            if (r == FRAME_BAD_CRC) puts("ground: frame CRC wrong");
            if (r != FRAME_OK) { i++; continue; }
            if (!(b[4] & 0x08) && (b[4] & 7) == 0) {
                // Receipt ACK enqueued, never written inline (a
                // blocked write_mtx must not delay dispatch - ACK
                // write blocked timeline). Order by class (F7,
                // lanes.h lane_ack_enqueue): urgent/dedup/empty
                // ACK before dispatch; slow ACKs only after the
                // slow queue accepts, so a slow-full drop gets no
                // ACK and the ground retries. An ACK-queue-full
                // drop still dispatches (result ignored).
                uint8_t ack[16];
                int an = frame_build(ack, b[3], 1, b + 6, len ? 1 : 0);
                const lane_dedup_key key = lane_key_of(b[3], b + 6, len);
                if (lane_key_equal(&key, &last)) {
                    // Exact repeat: ACK still sent, dispatch
                    // dropped; the echo record already carries
                    // this seq (dispatch, or the F1 suppression
                    // republish), so no publish is owed. A
                    // ground-restart seq collision with a
                    // different payload keys differently and
                    // dispatches below.
                    if (lane_ack_enqueue(LANE_RX_DEDUP, 0))
                        ack_enqueue(ack, an);
                    unsigned n = __atomic_add_fetch(&lane_deduped, 1,
                                                    __ATOMIC_RELAXED);
                    printf("ground: frame %d again, cmd 0x%x, t=%u "
                           "(exact repeat deduped, %u total)\n",
                           b[3], len ? b[6] : 0, mono_ms32(), n);
                } else if (!len) {
                    if (lane_ack_enqueue(LANE_RX_EMPTY, 0))
                        ack_enqueue(ack, an);
                    last = key;
                } else if (lane_urgent(b[6])) {
                    if (lane_ack_enqueue(LANE_RX_URGENT, 0))
                        ack_enqueue(ack, an);
                    dispatch_and_record(b[3], b + 6, len);
                    last = key;
                } else {
                    const int accepted = slow_enqueue(b[3], b + 6, len);
                    if (lane_ack_enqueue(LANE_RX_SLOW, accepted)) {
                        ack_enqueue(ack, an);
                        last = key;
                    }
                    // Slow-queue drop: no ACK (ground retries)
                    // and last key not updated, so an exact
                    // retransmit retries the enqueue instead of
                    // deduping against a command that never ran.
                }
            }
            i += len + FRAME_OVERHEAD;
        }
        memmove(buf, buf + i, have - i);
        have -= i;
    }
    return NULL;
}

int ground_start(void) {
    pthread_t t;
    crc32c_init();
    bbc_set_rx(&radio_ctrl, on_rx, NULL);
#ifdef KA_PLATFORM_AR9311
    logstream_start();   // off until commanded; before the receive thread can command it.
                         // Lite: no streamer compiled in at all (C24, Makefile)
#endif
    // Lane threads before rx: a command must never arrive to a
    // queue nobody drains. Failure is fatal and loud, not a
    // silently degraded single-thread fallback.
    if (pthread_create(&t, NULL, ack_writer_thread, NULL)) {
        puts("ground: ACK writer thread would not start");
        return -1;
    }
    pthread_detach(t);
    if (pthread_create(&t, NULL, slow_dispatch_thread, NULL)) {
        puts("ground: slow dispatch thread would not start");
        return -1;
    }
    pthread_detach(t);
    if (pthread_create(&t, NULL, rx_thread, NULL)) return -1;
    pthread_detach(t);
    if (pthread_create(&t, NULL, tick_thread, NULL)) return -1;
    pthread_detach(t);
    return 0;
}
