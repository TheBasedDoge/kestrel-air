// ACK/dispatch lane split (run114): the pure decisions, host-
// tested (tests/test_lanes.c); the threads and queues live in
// ground.c. Before: rx_thread wrote the ACK inline (blocking on
// write_mtx, modelled worst ~636 ms behind a failing report) and
// only then dispatched, so a blocked ACK write delayed Link
// Fallback dispatch by the same. Now rx_thread parses, dedups,
// enqueues the ACK to a bounded queue a dedicated writer drains,
// dispatches the urgent lane inline, and enqueues everything else
// to one ordered slow-dispatch thread. ACK order (F7): urgent and
// dedup/empty frames enqueue the ACK before dispatch, as before;
// a slow command enqueues its ACK only after the slow queue has
// accepted it, so a slow-full drop is never ACKed and the ground's
// retry is the recovery (ACKing it lost the command silently).
// The ACK still proves acceptance only, never actuation. Neither
// queue ever blocks rx: full means drop-newest with a loud
// counter; an ACK-queue-full drop still dispatches.
#pragma once
#include <stdint.h>
#include <string.h>

#include "ground/echo.h"
#include "kestrel_air.h"

// Urgent lane, dispatched inline on rx_thread: Link Fallback rung
// (0x4c, the highest periodic), IDR (0x20), log stream (0x42) and
// the echo toggle (0x5f). Everything else is slow-lane, in exact
// arrival order among itself. Urgent commands jump queued slow
// ones; the interactions that creates are audited at the dispatch
// site in ground.c (IDR vs stream_pause, Link Fallback vs manual
// Ring Cap / Link Profile / share ownership).
static inline int lane_urgent(int cmd) {
    return cmd == KA_CMD_LINK_FALLBACK || cmd == 0x20 ||
           cmd == KA_CMD_LOGS || cmd == KA_CMD_ECHO;
}

// Dedup key (seq, cmd, len, full payload), replacing seq alone:
// a ground restart replaying a seq the air last saw with a
// different payload now dispatches instead of being ACKed and
// silently dropped (~1/255 per restart before); an exact repeat
// (same seq and byte-identical payload) is still dropped, its
// ACK still sent. Single-entry, as before: only the last
// accepted frame is remembered, so a delayed duplicate behind
// an intervening frame dispatches again - the recent-duplicate
// suppression below is the backstop for absolute settings.
// len 0 (no cmd byte) keys as cmd 0 with an empty payload.
//
// Full payload, not the echo hash16 (run114 verifier round2):
// hash16 collides on real values - KA_CMD_MAX_EXP 7400 and
// 25600 (u32 LE) both hash 0xa149 - so a hash-only match read a
// different command as an exact repeat / suppressible retry and
// the new value never dispatched, while the echo record matched
// the ground's judge. The stored bytes are bounded: the dedup
// cap covers the largest legitimate command payloads (work
// channel list 257 B, INIT_CFG ~50 B + TLVs); a longer frame
// keys invalid, never equals, and always dispatches. The
// suppression cap below is smaller because every suppress-safe
// handler reads at most cmd + u32 (5 B); 16 B covers padded
// variants, and anything longer dispatches instead of being
// suppressed. Hash16 remains only the echo record's match key
// (echo.h), never a dispatch decision.
#define LANE_DEDUP_PAYLOAD_CAP 272
#define LANE_SUPPRESS_PAYLOAD_CAP 16

typedef struct {
    int valid;    // 0: nothing stored, or payload over the cap
    int seq, cmd, len;
    uint8_t payload[LANE_DEDUP_PAYLOAD_CAP];   // cmd byte first
} lane_dedup_key;

static inline lane_dedup_key lane_key_of(int seq, const uint8_t *p, int len) {
    lane_dedup_key k;
    memset(&k, 0, sizeof(k));
    if (len < 0 || len > LANE_DEDUP_PAYLOAD_CAP) return k;
    k.valid = 1;
    k.seq = seq & 0xff;
    k.cmd = len > 0 ? p[0] : 0;
    k.len = len;
    if (len > 0) memcpy(k.payload, p, (size_t)len);
    return k;
}

static inline int lane_key_equal(const lane_dedup_key *a,
                                 const lane_dedup_key *b) {
    return a->valid && b->valid && a->seq == b->seq &&
           a->cmd == b->cmd && a->len == b->len &&
           memcmp(a->payload, b->payload, (size_t)a->len) == 0;
}

// Recent-duplicate suppression: a slow-lane command whose exact
// payload (byte-identical, cmd byte first) last
// dispatch-completed within the window is
// not dispatched again (still ACKed on slow-queue acceptance,
// counted, rate-limited log). The ground's settings retry (fresh
// seq after a 1 s ACK timeout) is the case this absorbs. The
// decision is taken in the slow thread, in queue order, against
// the per-cmd last-completed entry: A=5, B=6, A=5 queued in that
// order must end at 5, so an intervening different value for the
// same cmd (which overwrites the entry) defeats suppression. A
// suppressed dispatch does not refresh the window, but it DOES
// publish the echo record under the retry's new seq (F1: the
// value is already applied, and the ground's judge matches
// seq+cmd+hash - keeping the old seq read as DIVERGED/WIRING
// FAULT on every ACK-lost retry). An exact repeat (same seq) is
// deduped in rx and needs no publish: the record already carries
// that seq. Window bench-tunable, labelled: 3 s covers the
// ground's 1 s ACK timeout plus its retries, short enough that a
// deliberate re-send of the same value soon after a state change
// elsewhere is not eaten for long.
//
// Link generation: each entry carries the link generation its
// dispatch was decided in (ground.c bumps it on every link
// down/up event), and suppression requires the same generation,
// so a same-value re-assert after a flap - when air-side state
// may have lapsed or been restored - always dispatches. A
// dispatch spanning a flap records the old generation and so
// cannot eat the re-assert either. The cache is process state
// only (a static array in the slow thread, zero at start): an
// air restart clears it, nothing is persisted.
#define LANE_SUPPRESS_WINDOW_MS 3000

// Absolute-setting class only: re-dispatching the same value is
// a no-op on state, so suppressing it changes nothing. Audited
// against every dispatch case in commands.c; default-deny.
// NOT safe, excluded explicitly (momentary / toggle / counted /
// query / ordering-barrier / large-payload):
//   0x06 angle (stores, then stops video - a repeat is a stop)
//   0x08 SET_CHN_RES (pipeline restart; a repeat re-restarts)
//   0x10 INIT_CFG (apply thread, busy guard, ~50 B payload)
//   0x12 cam-settings ack (clears a flag others set)
//   0x1e config reset (reboot)
//   0x20 IDR (counted: >5 clears stream_pause; urgent anyway)
//   0x21 RF channel move (a hop action, not a stored setting)
//   0x26 bitrate scale (relative: venc_kbps * num/den, counted)
//   0x28 start video (momentary stream_pause clear)
//   0x29 work channel list (ordering barrier before 0x21 hop,
//        up to 257 B payload - over the suppression cap anyway)
//   0x2c work-list query (sends a response; a repeat re-asks)
//   0x2d relay update (refreshes relay_t; suppressing stales it)
//   0x42 logs / 0x4c Link Fallback / 0x5f echo (urgent lane)
//   reserved codes (no-ops already; repeats stay cheap and the
//        refused-once log keeps its meaning)
//   unknown / log-only stock codes (unaudited semantics)
//   geometry / recreate class (strips-lapse transient): the only
//        suppress-listed handlers that set venc_recreate, and
//        whose state can lapse air-side between dispatch and a
//        same-value re-ask inside the window, so the re-ask must
//        dispatch, never be suppression-eaten:
//   0x44 KA_CMD_STRIPS (link flap -> strips unasked, lapse to
//        whole pictures 4/8 s on; recreate on count change)
//   0x46 KA_CMD_EARLY_STRIP_FRAC (marks computed in venc_create;
//        recreate on change)
//   0x5a strip overlap (recreate on change)
//   other lapse class, same reasoning:
//   0x24 bandwidth gear (the radio widens itself at link-up, a
//        change that loses the link is undone after 3 s, and
//        KA_BW40 auto-steps it - gear is radio state, not a
//        stored setting; the handler no-ops the same gear)
//   0x52 KA_CMD_CODEC_CLOCK (100 C thermal revert to 300 MHz
//        air-side; a same-value 500 re-ask must dispatch)
//   0x57 KA_CMD_HTS_POKE (a stream restart rolls the sensor HTS
//        back; the handler resyncs from silicon only on dispatch)
// Safe: camera absolutes (0x01 scene, 0x02 EV, 0x03 saturation,
// 0x04 sharpness, 0x05 white balance, 0x0e focus enable, 0x16
// record pack, 0x1b/0x1c DNR, 0x27 contrast), stored absolutes
// (0x22 TX power, 0x23 standby mode - cfg only, no actuation in
// dispatch, 0x25 strategy, 0x2a UART mode), and the KA absolutes
// below. Ring Cap / Link Profile / Bitrate Share stay safe: Link
// Fallback owns only the effective value, the manual value is
// stored (atomically against restore, video/link_fallback.h
// lf_own_*) and restored on off/link loss, so a suppressed
// same-value manual re-assert loses nothing. The link-generation
// check above covers the rest after a flap.
static inline int lane_suppress_safe(int cmd) {
    switch (cmd) {
    case 0x01: case 0x02: case 0x03: case 0x04: case 0x05:
    case 0x0e: case 0x16: case 0x1b: case 0x1c: case 0x22:
    case 0x23: case 0x25: case 0x27: case 0x2a:
    case KA_CMD_MAX_KBPS: case KA_CMD_MAX_BW: case KA_CMD_MAX_EXP:
    case KA_CMD_ANTIFLICKER: case KA_CMD_RING_CAP:
    case KA_CMD_LINK_PROFILE: case KA_CMD_BITRATE_SHARE:
    case KA_CMD_QUEUE_REORDER: case KA_CMD_PREDICT:
    case KA_CMD_BYTE_CAP:
        return 1;
    default:
        return 0;
    }
}

// Per-cmd last dispatch-completed entry (slow thread's alone;
// zero - invalid - at every air start, never persisted). The
// full payload is stored (cmd byte first, bounded by
// LANE_SUPPRESS_PAYLOAD_CAP above): an over-cap dispatch
// records an invalid entry, overwriting whatever was there, so
// it both never suppresses a later repeat of itself and
// defeats suppression of an earlier value it intervened on.
typedef struct {
    int valid;
    int len;
    uint8_t payload[LANE_SUPPRESS_PAYLOAD_CAP];
    uint64_t done_ms;
    unsigned gen;    // link generation the dispatch was decided in
} lane_done_entry;

static inline void lane_done_record(lane_done_entry *e,
                                    const uint8_t *p, int len,
                                    uint64_t now_ms, unsigned gen) {
    memset(e, 0, sizeof(*e));
    if (len <= 0 || len > LANE_SUPPRESS_PAYLOAD_CAP) return;
    e->valid = 1;
    e->len = len;
    memcpy(e->payload, p, (size_t)len);
    e->done_ms = now_ms;
    e->gen = gen;
}

// Suppress iff safe class, byte-identical payload to the cmd's
// last completed dispatch (never the hash16 alone - the
// MAX_EXP collision above), same link generation, and inside
// the window. An over-cap payload never suppresses; it
// dispatches. Age exactly at the window still suppresses; past
// it dispatches.
static inline int lane_suppress(const lane_done_entry *last, int cmd,
                                const uint8_t *p, int len,
                                uint64_t now_ms, unsigned gen) {
    if (!lane_suppress_safe(cmd) || !last->valid) return 0;
    if (len <= 0 || len > LANE_SUPPRESS_PAYLOAD_CAP) return 0;
    if (last->gen != gen) return 0;
    if (last->len != len || memcmp(last->payload, p, (size_t)len) != 0)
        return 0;
    return now_ms >= last->done_ms &&
           now_ms - last->done_ms <= LANE_SUPPRESS_WINDOW_MS;
}

// The echo record a suppressed retry publishes (F1): the retry's
// own seq/cmd/hash, the value already being applied - or 0 for a
// non-recordable cmd (stock absolutes publish nothing, as on
// dispatch). ground.c publishes exactly this record.
static inline uint64_t lane_suppressed_record(int seq, int cmd,
                                              uint16_t hash) {
    return echo_recordable(cmd) ? echo_record_pack(seq, cmd, hash) : 0;
}

// ACK-enqueue decision (F7): every class ACKs except a slow
// command the slow queue did not accept (full / no memory) -
// that one gets no ACK, so the ground retries instead of the
// command being lost silently behind a receipt ACK. Urgent ACKs
// before dispatch; if the ACK queue itself is full the dispatch
// still proceeds (ground.c ignores the enqueue result there).
typedef enum {
    LANE_RX_DEDUP,    // exact repeat: ACK, no dispatch
    LANE_RX_EMPTY,    // no cmd byte: ACK, nothing to dispatch
    LANE_RX_URGENT,   // ACK, then dispatch inline
    LANE_RX_SLOW,     // dispatch queued: ACK only if accepted
} lane_rx_class;

static inline int lane_ack_enqueue(lane_rx_class cls, int slow_accepted) {
    return cls != LANE_RX_SLOW || slow_accepted;
}

// Bounded FIFO index logic shared by the ACK and slow queues:
// push returns the slot to fill or -1 when full (drop-newest,
// never block the producer); pop returns the oldest slot or -1
// when empty. The caller owns the slots and the mutex.
typedef struct {
    int cap, head, count;
} lane_queue;

static inline int lane_queue_push(lane_queue *q) {
    if (q->count >= q->cap) return -1;
    int slot = (q->head + q->count) % q->cap;
    q->count++;
    return slot;
}

static inline int lane_queue_pop(lane_queue *q) {
    if (!q->count) return -1;
    int slot = q->head;
    q->head = (q->head + 1) % q->cap;
    q->count--;
    return slot;
}
