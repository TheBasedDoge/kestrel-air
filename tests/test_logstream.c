// The air log stream (KA_MSG_LOG, wire v2): pure decisions from
// ground/logstream.h, then the real thread (ground/logstream.c,
// linked into the host tests) against log files in a temp
// directory, with the radio and ground stubbed below. Regression
// names: weak-link R2 burst, ack stall bound (timeout grant, not
// wall - C9), ack-stall aggregate bound (burst chunks back to
// back), rotation mid-catch-up, double rotation, copytruncate,
// proof provenance distinct from resync (C5), tail declared on
// resync/proof/heartbeat/end (C3), heartbeat idle liveness (C2),
// flap sweep starvation (C7: resume cursor/expected, never
// restart catch-up past progress), extended resume same-run /
// wrong-run / outside-pair, dropped chunk retry-next-wake bounded
// and partial-write retry (C3), pending-unknown advance gap
// (C27), supervisor dropped surfaced (C27), generation dev+inode
// compare (C27), disable after dropped chunk, file absent then
// appears, Lite prune build graph (C24, Makefile test target).
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "check.h"
#include "ground/logstream.h"
#include "common/clock.h"

// ---- stubs for logstream.c ---------------------------------------------------

static volatile int stub_connected = 1;
static volatile int stub_rung = -1;
static volatile int stub_drop_remaining, stub_drop_partial_remaining;
static volatile int stub_drop_consumed;

int radio_connected(void) { return stub_connected; }
int video_link_fallback_rung(void) { return stub_rung; }
uint32_t ground_run_id(void) { return 0x1234abcd; }

#define CAP_MAX 4096
static struct {
    int len;
    uint64_t at_us;   // attempt start, for the ack-stall aggregate bound
    uint8_t data[KA_LOG_HDR_LEN + KA_LOG_TEXT_MAX];
} cap[CAP_MAX];
static int cap_n;
static pthread_mutex_t cap_mtx = PTHREAD_MUTEX_INITIALIZER;

int ground_send_log(const uint8_t *payload, int len) {
    const uint64_t at_us = mono_us();
    if (stub_drop_partial_remaining) {
        stub_drop_partial_remaining--;
        stub_drop_consumed++;
        return -1;   // truncated frame out, ground parser rejects it
    }
    if (stub_drop_remaining) {
        stub_drop_remaining--;
        stub_drop_consumed++;
        return 0;    // trylock busy, nothing written
    }
    pthread_mutex_lock(&cap_mtx);
    if (cap_n < CAP_MAX && len <= (int)sizeof(cap[0].data)) {
        memcpy(cap[cap_n].data, payload, (size_t)len);
        cap[cap_n].len = len;
        cap[cap_n].at_us = at_us;
        cap_n++;
    }
    pthread_mutex_unlock(&cap_mtx);
    return 1;
}

static int cap_count(void) {
    pthread_mutex_lock(&cap_mtx);
    const int n = cap_n;
    pthread_mutex_unlock(&cap_mtx);
    return n;
}

// Chunk i copied out; 0 if there is no such chunk yet.
static int cap_get(int i, uint8_t *out, int *len) {
    pthread_mutex_lock(&cap_mtx);
    const int ok = i < cap_n;
    if (ok) {
        memcpy(out, cap[i].data, (size_t)cap[i].len);
        *len = cap[i].len;
    }
    pthread_mutex_unlock(&cap_mtx);
    return ok;
}

// Attempt-start time of chunk i, 0 if there is no such chunk yet.
static uint64_t cap_at(int i) {
    pthread_mutex_lock(&cap_mtx);
    const uint64_t at = i < cap_n ? cap[i].at_us : 0;
    pthread_mutex_unlock(&cap_mtx);
    return at;
}

static uint64_t chunk_offset(const uint8_t *c) {
    uint64_t v = 0;
    for (int i = 0; i < 8; i++) v |= (uint64_t)c[8 + i] << (8 * i);
    return v;
}
static uint32_t chunk_dropped(const uint8_t *c) {
    uint32_t v = 0;
    for (int i = 0; i < 4; i++) v |= (uint32_t)c[16 + i] << (8 * i);
    return v;
}
static uint64_t chunk_tail(const uint8_t *c) {
    uint64_t v = 0;
    for (int i = 0; i < 8; i++) v |= (uint64_t)c[20 + i] << (8 * i);
    return v;
}

// Wait until at least n chunks are captured; 0 on timeout.
static int wait_chunks(int n, int timeout_ms) {
    const uint64_t deadline = mono_ms() + (uint64_t)timeout_ms;
    while (cap_count() < n) {
        if (mono_ms() >= deadline) return 0;
        usleep(5000);
    }
    return 1;
}

// The next chunk at or after index from whose flags include want
// and whose text contains needle (either may be 0/NULL for any);
// waits for it. Returns its index, -1 on timeout.
static int wait_chunk(int from, int want_flags, const char *needle, int timeout_ms) {
    const uint64_t deadline = mono_ms() + (uint64_t)timeout_ms;
    for (;;) {
        uint8_t c[KA_LOG_HDR_LEN + KA_LOG_TEXT_MAX];
        int len;
        for (int i = from; cap_get(i, c, &len); i++) {
            if (want_flags && !(c[2] & want_flags)) continue;
            if (needle) {
                char text[KA_LOG_TEXT_MAX + 1];
                memcpy(text, c + KA_LOG_HDR_LEN, (size_t)(len - KA_LOG_HDR_LEN));
                text[len - KA_LOG_HDR_LEN] = 0;
                if (!strstr(text, needle)) continue;
            }
            return i;
        }
        if (mono_ms() >= deadline) return -1;
        usleep(5000);
    }
}

static char dir[256];
static void log_path(char *out, size_t cap, const char *name) {
    snprintf(out, cap, "%s/%s", dir, name);
}
static void write_log(const char *name, const char *data, const char *mode) {
    char path[320];
    log_path(path, sizeof(path), name);
    FILE *f = fopen(path, mode);
    if (f) {
        fwrite(data, 1, strlen(data), f);
        fclose(f);
    }
}
static void command(uint8_t value) {
    const uint8_t p[2] = { KA_CMD_LOGS, value };
    logstream_command(p, 2);
}
// Extended enable {0x42,1,run_id LE,expected LE}: resume from the
// ground's expected offset if same run and within the pair.
static void command_extended(uint32_t run_id, uint64_t expected) {
    uint8_t p[14] = { KA_CMD_LOGS, 1 };
    for (int i = 0; i < 4; i++) p[2 + i] = (uint8_t)(run_id >> (8 * i));
    for (int i = 0; i < 8; i++) p[6 + i] = (uint8_t)(expected >> (8 * i));
    logstream_command(p, 14);
}
// Force a fresh catch-up whatever cursor is retained: an extended
// enable for another run falls back to catch-up by contract. Test
// setups that rewrite the log files use this to start a segment.
static void command_catchup(void) { command_extended(0x0badf00d, 0); }

// ---- pure logic ----------------------------------------------------------------

static void test_pure(void) {
    // Chunk header encode v2: every field at its wire offset,
    // tail_offset declared after dropped_before (C3).
    uint8_t h[KA_LOG_HDR_LEN];
    logstream_encode_header(h, KA_LOG_F_CATCHUP | KA_LOG_F_GAP, 0x1234abcd,
                            0x0102030405060708ull, 0xa0b0c0d0u,
                            0x1112131415161718ull);
    CHECK(h[0] == KA_MSG_LOG && h[1] == 2 &&
          h[2] == (KA_LOG_F_CATCHUP | KA_LOG_F_GAP) && h[3] == 0);
    CHECK(h[4] == 0xcd && h[5] == 0xab && h[6] == 0x34 && h[7] == 0x12);
    CHECK(h[8] == 0x08 && h[15] == 0x01);
    CHECK(h[16] == 0xd0 && h[19] == 0xa0);
    CHECK(h[20] == 0x18 && h[27] == 0x11);
    CHECK(chunk_offset(h) == 0x0102030405060708ull && chunk_dropped(h) == 0xa0b0c0d0u);
    CHECK(chunk_tail(h) == 0x1112131415161718ull);
    // Generation identity is dev+inode (C27): same inode on
    // another device is a different file.
    CHECK(logstream_same_file(7, 42, 7, 42) == 1);
    CHECK(logstream_same_file(7, 42, 8, 42) == 0);
    CHECK(logstream_same_file(7, 42, 7, 43) == 0);

    // Sanitize: printable and '\n' kept, tab to space, the rest '?'.
    uint8_t text[] = { 'a', '~', ' ', '\n', '\t', '\r', 0, 0x1b, 0x7f, 0x80, 0xff, 'z' };
    logstream_sanitize(text, (int)sizeof(text));
    CHECK(!memcmp(text, "a~ \n ??????z", sizeof(text)));

    // dropped_before saturates, never wraps.
    CHECK(logstream_sat_add32(5, 7) == 12);
    CHECK(logstream_sat_add32(0xfffffff0u, 0x100) == 0xffffffffu);
    CHECK(logstream_sat_add32(0, 0x100000000ull) == 0xffffffffu);

    // Commands: legacy {0x42,0/1} and extended
    // {0x42,1,run_id,expected} act; everything else is garbage,
    // refused loud, state unchanged.
    const uint8_t on[2] = { KA_CMD_LOGS, 1 }, off[2] = { KA_CMD_LOGS, 0 };
    const uint8_t two[2] = { KA_CMD_LOGS, 2 }, ff[2] = { KA_CMD_LOGS, 0xff };
    const uint8_t u32shape[5] = { KA_CMD_LOGS, 1, 0, 0, 0 };
    uint8_t ext[14] = { KA_CMD_LOGS, 1 };
    for (int i = 0; i < 4; i++) ext[2 + i] = (uint8_t)(0x1234abcd >> (8 * i));
    for (int i = 0; i < 8; i++) ext[6 + i] = (uint8_t)(0x0102030405060708ull >> (8 * i));
    logstream_cmd cmd = logstream_cmd_parse(2, on);
    CHECK(cmd.kind == LOGSTREAM_CMD_ENABLE && !cmd.has_resume);
    CHECK(logstream_cmd_parse(2, off).kind == LOGSTREAM_CMD_DISABLE);
    cmd = logstream_cmd_parse(14, ext);
    CHECK(cmd.kind == LOGSTREAM_CMD_ENABLE && cmd.has_resume);
    CHECK(cmd.run_id == 0x1234abcd && cmd.expected == 0x0102030405060708ull);
    CHECK(logstream_cmd_parse(2, two).kind == LOGSTREAM_CMD_GARBAGE);
    CHECK(logstream_cmd_parse(2, ff).kind == LOGSTREAM_CMD_GARBAGE);
    CHECK(logstream_cmd_parse(5, u32shape).kind == LOGSTREAM_CMD_GARBAGE);
    CHECK(logstream_cmd_parse(1, on).kind == LOGSTREAM_CMD_GARBAGE);
    CHECK(logstream_cmd_parse(0, on).kind == LOGSTREAM_CMD_GARBAGE);
    uint8_t ext_off[14] = { KA_CMD_LOGS, 0 };   // extended shape is not a disable
    CHECK(logstream_cmd_parse(14, ext_off).kind == LOGSTREAM_CMD_GARBAGE);
    CHECK(logstream_cmd_parse(13, ext).kind == LOGSTREAM_CMD_GARBAGE);
    CHECK(logstream_cmd_parse(15, ext).kind == LOGSTREAM_CMD_GARBAGE);
    uint8_t ext_two[14] = { KA_CMD_LOGS, 2 };
    CHECK(logstream_cmd_parse(14, ext_two).kind == LOGSTREAM_CMD_GARBAGE);

    // Refusal logging: once per shape, value and state.
    logstream_refusals r = { { 0 }, -1 };
    CHECK(logstream_refusal_should_log(&r, 0, 2, two) == 1);
    CHECK(logstream_refusal_should_log(&r, 0, 2, two) == 0);   // same shape/value/state
    CHECK(logstream_refusal_should_log(&r, 0, 2, ff) == 1);    // a new value is news
    CHECK(logstream_refusal_should_log(&r, 0, 14, ext_two) == 1);   // a new shape is news
    CHECK(logstream_refusal_should_log(&r, 0, 14, ext_two) == 0);
    CHECK(logstream_refusal_should_log(&r, 1, 2, two) == 1);   // state changed: news again
    CHECK(logstream_refusal_should_log(&r, 1, 2, two) == 0);
    CHECK(logstream_refusal_should_log(&r, 1, 1, on) == 1);    // no value byte: its own key
    CHECK(logstream_refusal_should_log(&r, 1, 1, on) == 0);

    // Enable plan (C7 flap starvation, C5 proof provenance):
    // legacy first enable catches up; with retained progress a
    // re-enable resumes the cursor (proof inside the debounce
    // window while on, RESYNC at the cursor otherwise, including
    // from off after a disable); extended same-run within-pair
    // resumes expected even inside the window when the ground is
    // behind or ahead, proofs when already at the cursor; wrong
    // run or outside the pair catches up.
    const uint64_t t0 = 100000;
    CHECK(logstream_enable_plan(0, 0, 0, 0, 0, 0, 0, 0, t0) == LOGSTREAM_PLAN_CATCHUP);
    CHECK(logstream_enable_plan(1, 1, 0, 0, 0, 0, 5000, t0, t0 + 1000) == LOGSTREAM_PLAN_PROOF);
    CHECK(logstream_enable_plan(1, 1, 0, 0, 0, 0, 5000, t0, t0 + 4999) == LOGSTREAM_PLAN_PROOF);
    CHECK(logstream_enable_plan(1, 1, 0, 0, 0, 0, 5000, t0, t0 + 5000) ==
          LOGSTREAM_PLAN_RESUME_CURSOR);
    CHECK(logstream_enable_plan(0, 1, 0, 0, 0, 0, 5000, t0, t0 + 1000) ==
          LOGSTREAM_PLAN_RESUME_CURSOR);   // disable/enable flap: no restart, no proof-only
    CHECK(logstream_enable_plan(1, 1, 1, 1, 1, 4000, 5000, t0, t0 + 1000) ==
          LOGSTREAM_PLAN_RESUME_EXPECTED);   // ground behind: rewind to expected only
    CHECK(logstream_enable_plan(1, 1, 1, 1, 1, 6000, 5000, t0, t0 + 1000) ==
          LOGSTREAM_PLAN_RESUME_EXPECTED);   // ground ahead: skip to expected
    CHECK(logstream_enable_plan(1, 1, 1, 1, 1, 5000, 5000, t0, t0 + 1000) ==
          LOGSTREAM_PLAN_PROOF);             // already there: proof at cursor+tail
    CHECK(logstream_enable_plan(0, 1, 1, 1, 1, 5000, 5000, t0, t0 + 1000) ==
          LOGSTREAM_PLAN_RESUME_EXPECTED);   // from off: resync, not proof
    CHECK(logstream_enable_plan(1, 1, 1, 0, 1, 4000, 5000, t0, t0 + 1000) ==
          LOGSTREAM_PLAN_CATCHUP);           // wrong run
    CHECK(logstream_enable_plan(1, 1, 1, 1, 0, 4000, 5000, t0, t0 + 1000) ==
          LOGSTREAM_PLAN_CATCHUP);           // expected outside the pair
    CHECK(logstream_enable_plan(0, 0, 1, 1, 1, 4000, 0, 0, t0) ==
          LOGSTREAM_PLAN_RESUME_EXPECTED);   // ground restart, air same run, no cursor yet

    // Flap sweep (pure timeline, C7): 128 KiB catch-up at R2
    // (2048 B/s) drains in ~64 s; a flap every 6 s restarting
    // catch-up would never reach the live tail. With resume, each
    // flap plans PROOF/RESUME (never CATCHUP past progress), the
    // cursor advances by a period's rate each flap and reaches
    // the tail in bounded flaps, never rewinding. Extended flaps
    // carry expected = ground progress, which tracks the cursor.
    {
        uint64_t cursor = 0;
        const uint64_t tail = LOGSTREAM_CATCHUP_BYTES;
        uint64_t last_resync = t0;
        int flaps = 0;
        while (cursor < tail && flaps < 100) {
            const uint64_t now = t0 + (uint64_t)(flaps + 1) * 6000;
            const int plan = logstream_enable_plan(
                1, 1, flaps % 2, 1, 1, cursor, cursor, last_resync, now);
            // have_progress: anchored on the catch-up from the start
            CHECK(plan != LOGSTREAM_PLAN_CATCHUP);
            if (plan == LOGSTREAM_PLAN_RESUME_CURSOR ||
                plan == LOGSTREAM_PLAN_RESUME_EXPECTED)
                last_resync = now;
            const uint64_t before = cursor;
            cursor += (uint64_t)logstream_rate_bps(2) * 6;   // a period of drain
            if (cursor > tail) cursor = tail;
            CHECK(cursor > before);   // progress every flap, no starvation
            flaps++;
        }
        CHECK(cursor == tail && flaps <= 12);
    }

    // Proof rate bound and distinct provenance flags (C5): proof
    // is PROOF, never RESYNC; heartbeat HEARTBEAT; GAP rides on
    // each exactly when the latch is set.
    CHECK(logstream_proof_due(0, 0, 0) == 1);
    CHECK(logstream_proof_due(1, 10000, 10000) == 0);
    CHECK(logstream_proof_due(1, 10000, 10999) == 0);
    CHECK(logstream_proof_due(1, 10000, 11000) == 1);
    CHECK(logstream_proof_flags(0) == KA_LOG_F_PROOF);
    CHECK(logstream_proof_flags(1) == (KA_LOG_F_PROOF | KA_LOG_F_GAP));
    CHECK(!(logstream_proof_flags(1) & KA_LOG_F_RESYNC));
    CHECK(logstream_heartbeat_flags(0) == KA_LOG_F_HEARTBEAT);
    CHECK(logstream_heartbeat_flags(1) == (KA_LOG_F_HEARTBEAT | KA_LOG_F_GAP));
    CHECK(!(logstream_heartbeat_flags(1) & (KA_LOG_F_RESYNC | KA_LOG_F_PROOF)));
    CHECK(logstream_resync_flags(0) == KA_LOG_F_RESYNC);
    CHECK(logstream_resync_flags(1) == (KA_LOG_F_RESYNC | KA_LOG_F_GAP));
    CHECK(logstream_end_flags(0) == KA_LOG_F_END);
    CHECK(logstream_end_flags(1) == (KA_LOG_F_END | KA_LOG_F_GAP));

    // Heartbeat due (C2): while on and idle a second, then 1 Hz;
    // never while off; data flowing resets the idle clock.
    CHECK(logstream_heartbeat_due(0, 1, 0, 100000) == 0);
    CHECK(logstream_heartbeat_due(1, 0, 0, 0) == 1);
    CHECK(logstream_heartbeat_due(1, 1, 10000, 10999) == 0);
    CHECK(logstream_heartbeat_due(1, 1, 10000, 11000) == 1);
    CHECK(logstream_heartbeat_due(1, 1, 11000, 12000) == 1);

    // Dropped-chunk retry bound (C3): retry next wake until the
    // attempt bound, then honest GAP - never unbounded, never
    // advance on the first drop.
    CHECK(logstream_retry_again(0) == 1);
    CHECK(logstream_retry_again(LOGSTREAM_RETRY_MAX - 1) == 1);
    CHECK(logstream_retry_again(LOGSTREAM_RETRY_MAX) == 0);

    // Supervisor dropped surfaced (C27): the in-band note counts
    // once, a split note matches with its carry prepended, the
    // watermark stops a resend recounting it, and a forged huge
    // count saturates.
    {
        const char *note = "boot\nsupervise: 1234 log bytes dropped\nnext\n";
        uint64_t wm = 0;
        CHECK(logstream_scan_supervisor_dropped((const uint8_t *)note,
                                                (int)strlen(note), 1000, 0, &wm) == 1234);
        CHECK(wm == 1000 + strlen("boot\nsupervise: 1234 log bytes dropped"));
        CHECK(logstream_scan_supervisor_dropped((const uint8_t *)note,
                                                (int)strlen(note), 1000, wm, &wm) == 0);
        const char *split = "xxsupervise: 77 log bytes dropped";
        wm = 0;
        CHECK(logstream_scan_supervisor_dropped((const uint8_t *)split,
                                                (int)strlen(split), 500, 0, &wm) == 77);
        const char *none = "supervise: log bytes dropped, supervise: 5 bytes\n";
        wm = 0;
        CHECK(logstream_scan_supervisor_dropped((const uint8_t *)none,
                                                (int)strlen(none), 0, 0, &wm) == 0);
        const char *huge = "supervise: 99999999999999999999 log bytes dropped";
        wm = 0;
        CHECK(logstream_scan_supervisor_dropped((const uint8_t *)huge,
                                                (int)strlen(huge), 0, 0, &wm) ==
              (1ull << 40));
    }

    // Rates by rung: R0 and off the full rate, weak rungs shed.
    CHECK(logstream_rate_bps(-1) == 12288 && logstream_rate_bps(0) == 12288);
    CHECK(logstream_rate_bps(1) == 6144 && logstream_rate_bps(2) == 2048);
    CHECK(logstream_rate_bps(3) == 2048);

    // Weak-link R2 burst: the bucket starts at the 1024 burst cap,
    // a full chunk costs text + frame, and at 2048 B/s the next
    // chunk waits for 256 bytes of text rather than dribbling.
    logstream_bucket b;
    logstream_bucket_init(&b, 0);
    CHECK(logstream_bucket_available(&b, 2, 0) == LOGSTREAM_BURST_BYTES);
    CHECK(logstream_chunk_len(512, 1024) == 512);
    logstream_bucket_spend(&b, 512 + LOGSTREAM_FRAME_BYTES);
    CHECK(logstream_bucket_available(&b, 2, 0) == 1024 - 551);   // 512 text + 39 frame (v2 header)
    CHECK(logstream_chunk_len(512, 473) == 434);
    logstream_bucket_spend(&b, 473);
    CHECK(logstream_bucket_available(&b, 2, 0) == 0);
    CHECK(logstream_bucket_available(&b, 2, 100) == 204);      // 204.8 B, floored
    CHECK(logstream_chunk_len(512, 204) == 0);                 // wait for a fuller chunk
    CHECK(logstream_bucket_wait_ms(&b, 2, 256 + LOGSTREAM_FRAME_BYTES) == 45);
    CHECK(logstream_bucket_available(&b, 2, 145) == 296);
    CHECK(logstream_chunk_len(512, 296) == 257);
    // The burst cap binds however long the stream idles or pauses.
    logstream_bucket_init(&b, 0);
    CHECK(logstream_bucket_available(&b, 0, 3600000) == LOGSTREAM_BURST_BYTES);
    // Sustained rate, one chunk per wake (the ack-stall aggregate
    // fix): 10 s of the thread's own wake arithmetic - send one
    // chunk if the bucket allows, sleep after_send_sleep, else
    // sleep the bucket wait clamped as step clamps it - stays
    // within burst + rate x time and makes progress near the
    // rate, at R0 and at R2. The 10 ms gap must not cost
    // sustained rate: the bucket caps the average and tokens
    // refill through the sleep.
    for (int rung = 0; rung <= 2; rung += 2) {
        logstream_bucket_init(&b, 0);
        uint64_t sent = 0;
        for (uint64_t t = 0; t <= 10000;) {
            const int avail = logstream_bucket_available(&b, rung, t);
            const int n = logstream_chunk_len(512, avail);
            if (n > 0) {
                logstream_bucket_spend(&b, n + LOGSTREAM_FRAME_BYTES);
                sent += (uint64_t)(n + LOGSTREAM_FRAME_BYTES);
                t += (uint64_t)logstream_after_send_sleep_ms(&b, rung, 512);
            } else {
                uint32_t wait = logstream_bucket_wait_ms(&b, rung, 256 + LOGSTREAM_FRAME_BYTES);
                if (wait < 10) wait = 10;
                if (wait > LOGSTREAM_POLL_MS) wait = LOGSTREAM_POLL_MS;
                t += wait;
            }
        }
        const uint64_t bound = LOGSTREAM_BURST_BYTES + (uint64_t)logstream_rate_bps(rung) * 10;
        CHECK(sent <= bound);
        CHECK(sent > bound - 2048);
    }
    // After-send sleep arithmetic: burst tokens remaining sleep
    // exactly the gap; an empty bucket sleeps the token wait for
    // the next chunk (capped at the poll); a small pending waits
    // only for its whole chunk.
    logstream_bucket_init(&b, 0);
    logstream_bucket_spend(&b, 512 + LOGSTREAM_FRAME_BYTES);
    CHECK(logstream_after_send_sleep_ms(&b, 0, 512) == LOGSTREAM_CHUNK_GAP_MS);
    logstream_bucket_init(&b, 0);
    logstream_bucket_spend(&b, LOGSTREAM_BURST_BYTES);
    CHECK(logstream_after_send_sleep_ms(&b, 0, 512) == 25);   // 295 B at 12288 B/s
    CHECK(logstream_after_send_sleep_ms(&b, 2, 512) == LOGSTREAM_POLL_MS);
    CHECK(logstream_after_send_sleep_ms(&b, 0, 10) == LOGSTREAM_CHUNK_GAP_MS);
    // Chunk sizing edges.
    CHECK(logstream_chunk_len(0, 1024) == 0);
    CHECK(logstream_chunk_len(10, 49) == 10);        // whole small pending
    CHECK(logstream_chunk_len(10, 48) == 0);         // not quite: wait, don't split a line
    CHECK(logstream_chunk_len(512, 551) == 512);
    CHECK(logstream_chunk_len(512, 550) == 511);
    CHECK(logstream_chunk_len(512, 295) == 256);
    CHECK(logstream_chunk_len(512, 294) == 0);

    // Ack stall timeout grant (C9 wording): each partial write is
    // given only the whole milliseconds left, so writes honouring
    // their timeouts cannot carry the granted time past 25 ms
    // however they split. That is not a wall/delivery bound:
    // timeout overrun, preemption and radio queueing are outside
    // it (logstream.h), and no test here claims otherwise.
    const uint64_t deadline = 1000000 + LOGSTREAM_SEND_BOUND_MS * 1000;
    CHECK(logstream_write_timeout_ms(deadline, 1000000) == 25);
    CHECK(logstream_write_timeout_ms(deadline, deadline - 1500) == 1);
    CHECK(logstream_write_timeout_ms(deadline, deadline - 999) == 0);
    CHECK(logstream_write_timeout_ms(deadline, deadline) == 0);
    CHECK(logstream_write_timeout_ms(deadline, deadline + 5000) == 0);
    uint64_t now = 1000000;
    int total = 0, timeout;
    while ((timeout = logstream_write_timeout_ms(deadline, now)) > 0) {
        now += (uint64_t)timeout * 1000;   // the write eats its whole timeout
        total += timeout;
    }
    CHECK(total <= LOGSTREAM_SEND_BOUND_MS && now <= deadline);

    // Ack-stall aggregate bound (simulated timeline): a burst is
    // two chunks; each attempt holds write_mtx the full 25 ms and
    // an acknowledgement queues 1 ms into the first. One chunk
    // per wake plus the gap means the second attempt cannot start
    // until 10 ms after the first returns - a mutex-free window
    // the queued ack wins - so the aggregate hold ahead of it is
    // 25 ms, never ~50. The gap wait rounds up, never short.
    CHECK(logstream_gap_wait_ms(25000, 25000) == LOGSTREAM_CHUNK_GAP_MS);
    CHECK(logstream_gap_wait_ms(25000, 34999) == 1);
    CHECK(logstream_gap_wait_ms(25000, 35000) == 0);
    CHECK(logstream_gap_wait_ms(25000, 100000) == 0);
    logstream_bucket_init(&b, 0);
    uint64_t attempt_start = 0;
    int avail = logstream_bucket_available(&b, 0, attempt_start);
    int n = logstream_chunk_len(512, avail);
    CHECK(n == 512);
    logstream_bucket_spend(&b, n + LOGSTREAM_FRAME_BYTES);
    const uint64_t first_return = attempt_start + LOGSTREAM_SEND_BOUND_MS;
    const int sleep = logstream_after_send_sleep_ms(&b, 0, 512);
    CHECK(sleep >= LOGSTREAM_CHUNK_GAP_MS);
    const uint64_t second_start = first_return + (uint64_t)sleep;
    CHECK(second_start - first_return >= LOGSTREAM_CHUNK_GAP_MS);
    CHECK(logstream_gap_wait_ms(first_return * 1000, second_start * 1000) == 0);
    // Even a wake arriving early (command signal, spurious) is
    // held by the gap check step and the thread both make.
    CHECK(logstream_gap_wait_ms(first_return * 1000, (first_return + 3) * 1000) ==
          LOGSTREAM_CHUNK_GAP_MS - 3);

    // Catch-up bound and offset mapping.
    logstream_catchup c = logstream_plan_catchup(0, 0, 0, 0);
    CHECK(c.start_seg == -1 && c.total == 0 && c.start_v == 0);
    c = logstream_plan_catchup(0, 0, 1, 5000);                 // current only
    CHECK(c.start_seg == 1 && c.start_off == 0 && c.tail_v == 5000);
    c = logstream_plan_catchup(1, 5000, 0, 0);                 // previous only
    CHECK(c.start_seg == 0 && c.start_off == 0 && c.tail_v == 5000);
    c = logstream_plan_catchup(1, 60000, 1, 60000);            // under the bound: all of it
    CHECK(c.start_seg == 0 && c.start_v == 0 && c.tail_v == 120000);
    c = logstream_plan_catchup(1, 100000, 1, 100000);          // over: last 128 KiB
    CHECK(c.start_v == 200000 - LOGSTREAM_CATCHUP_BYTES);
    CHECK(c.start_seg == 0 && c.start_off == c.start_v);
    c = logstream_plan_catchup(1, 1000, 1, 500000);            // bound inside current
    CHECK(c.start_seg == 1 && c.start_off == c.start_v - 1000);
    c = logstream_plan_catchup(1, 1000, 1, LOGSTREAM_CATCHUP_BYTES);
    CHECK(c.start_v == 1000 && c.start_seg == 1 && c.start_off == 0);   // exactly at the join
    c = logstream_plan_catchup(1, LOGSTREAM_CATCHUP_BYTES, 1, 0);
    CHECK(c.start_v == 0 && c.start_seg == 0);

    // Backlog skip and dropped accounting.
    const logstream_seg segs[2] = { { 0, 200000, 0 }, { 200000, 200000, 1 } };
    uint64_t target, seg_off, dropped;
    int idx;
    CHECK(logstream_backlog_skip(segs, 2, 0, LOGSTREAM_BACKLOG_MAX,
                                 &target, &idx, &seg_off, &dropped) == 0);   // at the bound: no skip
    CHECK(logstream_backlog_skip(segs, 2, 0, LOGSTREAM_BACKLOG_MAX + 1,
                                 &target, &idx, &seg_off, &dropped) == 1);
    CHECK(target == LOGSTREAM_BACKLOG_MAX + 1 - LOGSTREAM_CATCHUP_BYTES);
    CHECK(idx == 0 && seg_off == target && dropped == target);
    CHECK(logstream_backlog_skip(segs, 2, 100000, 400000,
                                 &target, &idx, &seg_off, &dropped) == 1);
    CHECK(target == 400000 - LOGSTREAM_CATCHUP_BYTES && idx == 1);
    CHECK(seg_off == target - 200000 && dropped == target - 100000);
    // A hole between segments (lost generation): land at the next
    // segment's start, dropped covering the hole.
    const logstream_seg holed[2] = { { 0, 100000, 0 }, { 300000, 200000, 1 } };
    CHECK(logstream_backlog_skip(holed, 2, 0, 400000,
                                 &target, &idx, &seg_off, &dropped) == 1);
    CHECK(idx == 1 && target == 300000 && seg_off == 0 && dropped == 300000);
    // No segment holds the target: no skip, the caller re-decides.
    const logstream_seg short_segs[1] = { { 0, 1000, 0 } };
    CHECK(logstream_backlog_skip(short_segs, 1, 0, 400000,
                                 &target, &idx, &seg_off, &dropped) == 0);
}

// ---- the thread against real files ----------------------------------------------

static void test_thread(void) {
    char tmpl[] = "/tmp/ka-logstream-XXXXXX";
    CHECK(mkdtemp(tmpl) != NULL);
    snprintf(dir, sizeof(dir), "%s", tmpl);
    setenv("KA_LOGSTREAM_DIR", dir, 1);
    CHECK(logstream_start() == 0);

    uint8_t c[KA_LOG_HDR_LEN + KA_LOG_TEXT_MAX];
    int len;

    // File absent then appears: the resync chunk proves the stream
    // running with no log file at all; data follows when one does.
    command(1);
    CHECK(wait_chunks(1, 3000));
    CHECK(cap_get(0, c, &len) && len == KA_LOG_HDR_LEN);
    CHECK(c[0] == KA_MSG_LOG && c[1] == 2 && c[2] == KA_LOG_F_RESYNC &&
          chunk_offset(c) == 0 && chunk_tail(c) == 0);   // tail declared (C3)
    CHECK(c[4] == 0xcd && c[7] == 0x12);   // run_id, the info's run=
    usleep(300000);
    CHECK(cap_count() == 1);               // nothing more without a file
    write_log("current.log", "hello\tworld\x01\xff\npartial", "w");
    int i = wait_chunk(1, KA_LOG_F_CATCHUP, "hello world??", 3000);
    CHECK(i > 0);
    CHECK(cap_get(i, c, &len) && chunk_offset(c) == 0 && chunk_tail(c) == 21);
    CHECK(len - KA_LOG_HDR_LEN == 21);     // partial final line sent as it stands
    write_log("current.log", " rest\n", "a");
    i = wait_chunk(i + 1, 0, " rest", 3000);
    CHECK(i > 0);
    CHECK(cap_get(i, c, &len) && chunk_offset(c) == 21 && !(c[2] & KA_LOG_F_CATCHUP));

    // Rotation: current renamed to previous, a new current; the
    // next chunk is rotation-flagged at the continuous offset.
    write_log("current.log", "before rotation\n", "a");
    i = wait_chunk(i + 1, 0, "before rotation", 3000);
    CHECK(i > 0 && cap_get(i, c, &len));
    const uint64_t rot_at = chunk_offset(c) + (uint64_t)(len - KA_LOG_HDR_LEN);
    char from[320], to[320];
    log_path(from, sizeof(from), "current.log");
    log_path(to, sizeof(to), "previous.log");
    CHECK(rename(from, to) == 0);
    write_log("current.log", "after rotation\n", "w");
    i = wait_chunk(i + 1, KA_LOG_F_ROTATION, "after rotation", 3000);
    CHECK(i > 0 && cap_get(i, c, &len) && chunk_offset(c) == rot_at);

    // Copytruncate: same inode, smaller; the next chunk is at the
    // equal offset (the cursor does not move) with gap and
    // rotation flagged and dropped_before 0 - the loss between is
    // uncounted, the flags say so.
    const uint64_t trunc_at = chunk_offset(c) + (uint64_t)(len - KA_LOG_HDR_LEN);
    write_log("current.log", "x\n", "w");
    i = wait_chunk(i + 1, KA_LOG_F_ROTATION, "x\n", 3000);
    CHECK(i > 0 && cap_get(i, c, &len));
    CHECK((c[2] & KA_LOG_F_GAP) && (c[2] & KA_LOG_F_ROTATION));
    CHECK(chunk_offset(c) == trunc_at && chunk_dropped(c) == 0);

    // Garbage while on changes nothing; the stream runs on.
    const uint8_t garbage[2] = { KA_CMD_LOGS, 7 };
    const uint8_t u32shape[5] = { KA_CMD_LOGS, 1, 0, 0, 0 };
    logstream_command(garbage, 2);
    logstream_command(u32shape, 5);
    write_log("current.log", "still streaming\n", "a");
    i = wait_chunk(i + 1, 0, "still streaming", 3000);
    CHECK(i > 0);

    // Flap proof provenance (thread, C5/C7): disable/enable
    // resumes the retained cursor with a RESYNC there (no
    // catch-up restart); re-enable while on inside the debounce
    // restarts nothing and loses no progress, but each debounced
    // enable is answered with a zero-text PROOF chunk at the
    // cursor - PROOF flag, never RESYNC, tail declared -
    // rate-bounded to one a second: the second flap's proof
    // queues until the window opens.
    command(0);
    i = wait_chunk(i + 1, KA_LOG_F_END, NULL, 3000);
    CHECK(i > 0 && cap_get(i, c, &len));
    CHECK(c[2] == KA_LOG_F_END && chunk_tail(c) == chunk_offset(c));
    const uint64_t resume_at = chunk_offset(c);
    command(1);
    i = wait_chunk(i + 1, KA_LOG_F_RESYNC, NULL, 3000);
    CHECK(i > 0 && cap_get(i, c, &len));
    CHECK(chunk_offset(c) == resume_at && chunk_tail(c) >= resume_at);
    write_log("current.log", "tail marker\n", "a");
    i = wait_chunk(i + 1, 0, "tail marker", 3000);
    CHECK(i > 0 && cap_get(i, c, &len));
    const uint64_t flap_cursor = chunk_offset(c) + (uint64_t)(len - KA_LOG_HDR_LEN);
    const int before_flap = cap_count();
    command(1);
    i = wait_chunk(before_flap, KA_LOG_F_PROOF, NULL, 3000);
    CHECK(i >= before_flap && cap_get(i, c, &len));
    CHECK(len == KA_LOG_HDR_LEN && c[2] == KA_LOG_F_PROOF);
    CHECK(!(c[2] & KA_LOG_F_RESYNC));   // proof never forges resync provenance
    CHECK(chunk_offset(c) == flap_cursor && chunk_tail(c) == flap_cursor);
    CHECK(chunk_dropped(c) == 0);
    command(1);
    usleep(350000);
    int proofs = 0;
    for (int k = before_flap; cap_get(k, c, &len); k++)
        if (c[2] & KA_LOG_F_PROOF) proofs++;
    CHECK(proofs == 1);   // the second proof is queued behind the rate bound
    i = wait_chunk(i + 1, KA_LOG_F_PROOF, NULL, 3000);
    CHECK(i > 0 && cap_get(i, c, &len));
    CHECK(len == KA_LOG_HDR_LEN && c[2] == KA_LOG_F_PROOF &&
          chunk_offset(c) == flap_cursor && chunk_tail(c) == flap_cursor);
    write_log("current.log", "after flap\n", "a");
    i = wait_chunk(i + 1, 0, "after flap", 3000);
    CHECK(i > 0 && cap_get(i, c, &len) && chunk_offset(c) == flap_cursor);

    // Dropped chunk retry-next-wake (C3): a trylock drop does not
    // advance the cursor; the same bytes retry and land, no gap.
    // A partial-write drop retries the same way (the truncated
    // frame was never accepted). Only exhausting the bounded
    // retries counts bytes as dropped, gap-flagged on the next.
    stub_drop_consumed = 0;
    stub_drop_remaining = 1;
    write_log("current.log", "retry line\n", "a");
    i = wait_chunk(i + 1, 0, "retry line", 3000);
    CHECK(i > 0 && cap_get(i, c, &len));
    CHECK(stub_drop_consumed == 1 && !(c[2] & KA_LOG_F_GAP) && chunk_dropped(c) == 0);
    stub_drop_consumed = 0;
    stub_drop_partial_remaining = 1;
    write_log("current.log", "partial line\n", "a");
    i = wait_chunk(i + 1, 0, "partial line", 3000);
    CHECK(i > 0 && cap_get(i, c, &len));
    CHECK(stub_drop_consumed == 1 && !(c[2] & KA_LOG_F_GAP) && chunk_dropped(c) == 0);
    stub_drop_consumed = 0;
    stub_drop_remaining = LOGSTREAM_RETRY_MAX;
    write_log("current.log", "gone line\n", "a");
    const uint64_t deadline = mono_ms() + 3000;
    while (stub_drop_consumed < LOGSTREAM_RETRY_MAX && mono_ms() < deadline) usleep(5000);
    CHECK(stub_drop_consumed == LOGSTREAM_RETRY_MAX);
    write_log("current.log", "next line\n", "a");
    i = wait_chunk(i + 1, KA_LOG_F_GAP, "next line", 3000);
    CHECK(i > 0 && cap_get(i, c, &len) && chunk_dropped(c) == strlen("gone line\n"));

    // Pause while the radio is unconnected: cursor retained, the
    // bytes arrive after reconnect (no resync needed for a short
    // pause; a ground resyncs on link-up to cover a long one).
    stub_connected = 0;
    const int before_pause = cap_count();
    write_log("current.log", "while paused\n", "a");
    usleep(350000);
    CHECK(cap_count() == before_pause);
    stub_connected = 1;
    i = wait_chunk(i + 1, 0, "while paused", 3000);
    CHECK(i > 0);

    // Disable: END chunk with tail declared, then silence
    // whatever the log does - no heartbeat while off (C2).
    command(0);
    i = wait_chunk(i + 1, KA_LOG_F_END, NULL, 3000);
    CHECK(i > 0 && cap_get(i, c, &len) && len == KA_LOG_HDR_LEN);
    CHECK(chunk_tail(c) >= chunk_offset(c));
    const uint64_t end_cursor = chunk_offset(c);
    const int after_end = cap_count();
    write_log("current.log", "while off\n", "a");
    logstream_command(garbage, 2);   // garbage while off: still off
    usleep(1150000);
    CHECK(cap_count() == after_end);

    // Legacy re-enable resumes the retained cursor (C7): RESYNC
    // at the END cursor, the while-off bytes chain from there,
    // history is not re-sent. An extended enable for another run
    // falls back to catch-up from previous+current.
    command(1);
    i = wait_chunk(after_end, KA_LOG_F_RESYNC, NULL, 3000);
    CHECK(i > 0 && cap_get(i, c, &len) && chunk_offset(c) == end_cursor);
    i = wait_chunk(i + 1, 0, "while off", 3000);
    CHECK(i > 0 && cap_get(i, c, &len) && chunk_offset(c) == end_cursor);
    command_catchup();
    i = wait_chunk(i + 1, KA_LOG_F_RESYNC, NULL, 3000);
    CHECK(i > 0 && cap_get(i, c, &len) && chunk_offset(c) == 0);
    i = wait_chunk(i + 1, KA_LOG_F_CATCHUP, "hello world??", 3000);
    CHECK(i > 0 && cap_get(i, c, &len) && chunk_offset(c) == 0);
    command(0);
    i = wait_chunk(i + 1, KA_LOG_F_END, NULL, 3000);
    CHECK(i > 0);

    // Rotation mid-catch-up: 8 KiB of previous and 8 KiB of
    // current, rotated while catch-up is still in previous. The
    // stream must deliver previous, then the old current (now
    // previous.log), then the new current, offsets continuous,
    // rotation flagged, nothing lost.
    char fill[8192];
    memset(fill, 'p', sizeof(fill));
    char path[320];
    log_path(path, sizeof(path), "previous.log");
    FILE *f = fopen(path, "w");
    fwrite(fill, 1, sizeof(fill), f);
    fclose(f);
    memset(fill, 'c', sizeof(fill));
    log_path(path, sizeof(path), "current.log");
    f = fopen(path, "w");
    fwrite(fill, 1, sizeof(fill), f);
    fclose(f);
    const int session = cap_count();
    command_catchup();
    i = wait_chunk(session, KA_LOG_F_CATCHUP, "pppp", 3000);
    CHECK(i > 0);
    log_path(from, sizeof(from), "current.log");
    log_path(to, sizeof(to), "previous.log");
    CHECK(rename(from, to) == 0);
    write_log("current.log", "new current\n", "w");
    // Wait for the new current's bytes, then audit the session:
    // data offsets chain exactly, p's then c's then the new line.
    i = wait_chunk(session, KA_LOG_F_ROTATION, "new current", 10000);
    CHECK(i > 0);
    uint64_t expect_off = 0, p_bytes = 0, c_bytes = 0;
    int chained = 1, saw_resync = 0;
    for (int k = session; cap_get(k, c, &len); k++) {
        if (c[2] & KA_LOG_F_RESYNC) { saw_resync = 1; continue; }
        if (len == KA_LOG_HDR_LEN) continue;
        if (chunk_offset(c) != expect_off) chained = 0;
        if (chunk_dropped(c) != 0) chained = 0;
        expect_off += (uint64_t)(len - KA_LOG_HDR_LEN);
        for (int t = KA_LOG_HDR_LEN; t < len; t++) {
            if (c[t] == 'p') p_bytes++;
            else if (c[t] == 'c') c_bytes++;
        }
        if (k == i) break;
    }
    CHECK(saw_resync && chained);
    CHECK(p_bytes == 8192 && c_bytes == 8192 + 1);   // +1: the c in "new current"
    CHECK(expect_off == 8192 + 8192 + strlen("new current\n"));

    // Backlog shed: 300 KiB appended at once outruns the bucket;
    // the cursor skips to the last 128 KiB, gap-flagged, with the
    // dropped count matching the offset jump.
    log_path(path, sizeof(path), "current.log");
    f = fopen(path, "a");
    memset(fill, 'z', sizeof(fill));
    for (int k = 0; k < 38; k++) fwrite(fill, 1, sizeof(fill), f);   // 311296 B
    fclose(f);
    i = wait_chunk(session, KA_LOG_F_GAP, "zzzz", 10000);
    CHECK(i > 0 && cap_get(i, c, &len));
    CHECK(chunk_dropped(c) > 0);
    // The chunk before it: offset + text + dropped == this offset.
    uint8_t prev[KA_LOG_HDR_LEN + KA_LOG_TEXT_MAX];
    int prev_len;
    CHECK(cap_get(i - 1, prev, &prev_len));
    CHECK(chunk_offset(prev) + (uint64_t)(prev_len - KA_LOG_HDR_LEN) +
          chunk_dropped(c) == chunk_offset(c));

    command(0);
    i = wait_chunk(i + 1, KA_LOG_F_END, NULL, 3000);
    CHECK(i > 0);

    // File absent then appears, already past the catch-up bound:
    // a second resync chunk at the true start, so a resync
    // chunk's offset is always the first data chunk's offset.
    log_path(path, sizeof(path), "previous.log");
    unlink(path);
    log_path(path, sizeof(path), "current.log");
    unlink(path);
    const int absent_session = cap_count();
    command_catchup();
    i = wait_chunk(absent_session, KA_LOG_F_RESYNC, NULL, 3000);
    CHECK(i > 0 && cap_get(i, c, &len) && chunk_offset(c) == 0 && chunk_tail(c) == 0);
    f = fopen(path, "w");
    memset(fill, 'q', sizeof(fill));
    for (int k = 0; k < 25; k++) fwrite(fill, 1, sizeof(fill), f);   // 204800 B
    fclose(f);
    i = wait_chunk(i + 1, KA_LOG_F_RESYNC, NULL, 3000);
    CHECK(i > 0 && cap_get(i, c, &len));
    CHECK(chunk_offset(c) == 204800 - LOGSTREAM_CATCHUP_BYTES);
    CHECK(chunk_tail(c) == 204800);   // resync declares the tail (C3)
    const uint64_t appear_start = chunk_offset(c);
    i = wait_chunk(i + 1, KA_LOG_F_CATCHUP, "qqqq", 3000);
    CHECK(i > 0 && cap_get(i, c, &len) && chunk_offset(c) == appear_start);
    command(0);
    i = wait_chunk(i + 1, KA_LOG_F_END, NULL, 3000);
    CHECK(i > 0);

    // Ack-stall aggregate bound (thread): a full burst bucket and
    // 4 KiB to catch up - the two burst chunks cannot attempt
    // within 10 ms of each other, nor can the resync before them
    // or the end chunk after a disable landing mid-burst, so no
    // two chunks hold write_mtx back to back ahead of a queued
    // acknowledgement.
    log_path(path, sizeof(path), "previous.log");
    unlink(path);
    log_path(path, sizeof(path), "current.log");
    f = fopen(path, "w");
    memset(fill, 'a', 4096);
    fwrite(fill, 1, 4096, f);
    fclose(f);
    usleep(150000);   // let the bucket refill to the burst cap while off
    const int burst_session = cap_count();
    command_catchup();
    CHECK(wait_chunks(burst_session + 3, 3000));   // resync + two burst chunks
    CHECK(cap_get(burst_session + 1, c, &len) && len - KA_LOG_HDR_LEN == 512);
    CHECK(cap_get(burst_session + 2, c, &len) && len - KA_LOG_HDR_LEN == 512);
    CHECK(cap_at(burst_session + 1) - cap_at(burst_session) >= 10000);
    CHECK(cap_at(burst_session + 2) - cap_at(burst_session + 1) >= 10000);
    command(0);
    i = wait_chunk(burst_session + 3, KA_LOG_F_END, NULL, 3000);
    CHECK(i > 0);
    CHECK(cap_at(i) - cap_at(i - 1) >= 10000);

    // Flap-quiet-log debounced proof (thread, C5): enable, catch
    // up, then the log goes quiet; a re-enable inside the
    // debounce (the ground resending after a link flap) is
    // answered with a zero-text PROOF at the cursor with tail
    // declared - never RESYNC provenance - and progress is
    // unchanged: the next data chains from the proof's offset,
    // no catch-up repeated.
    write_log("current.log", "quiet line\n", "w");
    const int quiet_session = cap_count();
    command_catchup();
    i = wait_chunk(quiet_session, 0, "quiet line", 3000);
    CHECK(i > 0 && cap_get(i, c, &len));
    const uint64_t quiet_cursor = chunk_offset(c) + (uint64_t)(len - KA_LOG_HDR_LEN);
    usleep(300000);
    const int quiet_count = cap_count();
    CHECK(quiet_count == i + 1);   // nothing since: the log is quiet
    command(1);
    i = wait_chunk(quiet_count, KA_LOG_F_PROOF, NULL, 3000);
    CHECK(i >= quiet_count && cap_get(i, c, &len));
    CHECK(len == KA_LOG_HDR_LEN && c[2] == KA_LOG_F_PROOF);
    CHECK(chunk_offset(c) == quiet_cursor && chunk_tail(c) == quiet_cursor);
    CHECK(chunk_dropped(c) == 0);
    write_log("current.log", "after proof\n", "a");
    i = wait_chunk(i + 1, 0, "after proof", 3000);
    CHECK(i > 0 && cap_get(i, c, &len));
    CHECK(chunk_offset(c) == quiet_cursor && !(c[2] & (KA_LOG_F_CATCHUP | KA_LOG_F_GAP)));
    command(0);
    i = wait_chunk(i + 1, KA_LOG_F_END, NULL, 3000);
    CHECK(i > 0 && cap_get(i, c, &len) && c[2] == KA_LOG_F_END);

    // Disable after dropped chunk (retries exhausted, C3): the
    // lost bytes are never reported by a data chunk, so the END
    // chunk carries GAP with dropped_before exact and tail
    // declared, at the cursor past the loss.
    write_log("current.log", "base\n", "w");
    const int drop_session = cap_count();
    command_catchup();
    i = wait_chunk(drop_session, 0, "base\n", 3000);
    CHECK(i > 0 && cap_get(i, c, &len));
    const uint64_t base_end = chunk_offset(c) + (uint64_t)(len - KA_LOG_HDR_LEN);
    stub_drop_consumed = 0;
    stub_drop_remaining = LOGSTREAM_RETRY_MAX;
    write_log("current.log", "lost line\n", "a");
    const uint64_t drop_deadline = mono_ms() + 3000;
    while (stub_drop_consumed < LOGSTREAM_RETRY_MAX && mono_ms() < drop_deadline)
        usleep(5000);
    CHECK(stub_drop_consumed == LOGSTREAM_RETRY_MAX);
    command(0);
    i = wait_chunk(i + 1, KA_LOG_F_END, NULL, 3000);
    CHECK(i > 0 && cap_get(i, c, &len) && len == KA_LOG_HDR_LEN);
    CHECK(c[2] == (KA_LOG_F_END | KA_LOG_F_GAP));
    CHECK(chunk_dropped(c) == strlen("lost line\n"));
    CHECK(chunk_offset(c) == base_end + strlen("lost line\n"));
    CHECK(chunk_tail(c) == chunk_offset(c));

    // Double rotation mid-catch-up: previous and current 8 KiB
    // each, rotated twice while catch-up is still in previous, so
    // the snapshot's current is lost whole. The next chunk after
    // previous is the new current at the equal offset (the cursor
    // does not move for an unknowable loss) with GAP and ROTATION
    // flagged and dropped_before 0; none of the lost generation's
    // bytes arrive.
    log_path(path, sizeof(path), "previous.log");
    f = fopen(path, "w");
    memset(fill, 'p', sizeof(fill));
    fwrite(fill, 1, sizeof(fill), f);
    fclose(f);
    log_path(path, sizeof(path), "current.log");
    f = fopen(path, "w");
    memset(fill, 'c', sizeof(fill));
    fwrite(fill, 1, sizeof(fill), f);
    fclose(f);
    const int double_session = cap_count();
    command_catchup();
    i = wait_chunk(double_session, KA_LOG_F_CATCHUP, "pppp", 3000);
    CHECK(i > 0);
    log_path(from, sizeof(from), "current.log");
    log_path(to, sizeof(to), "previous.log");
    CHECK(rename(from, to) == 0);              // snapshot current -> previous
    write_log("current.log", "lost generation\n", "w");
    CHECK(rename(from, to) == 0);              // ... and away again, lost whole
    write_log("current.log", "new tail\n", "w");
    i = wait_chunk(double_session, KA_LOG_F_ROTATION, "new tail", 10000);
    CHECK(i > 0 && cap_get(i, c, &len));
    CHECK((c[2] & KA_LOG_F_GAP) && (c[2] & KA_LOG_F_ROTATION));
    CHECK(chunk_offset(c) == 8192 && chunk_dropped(c) == 0);
    uint64_t double_p = 0, double_c = 0, double_expect = 0;
    int double_chained = 1;
    for (int k = double_session; k < i && cap_get(k, c, &len); k++) {
        if (len == KA_LOG_HDR_LEN) continue;
        if (chunk_offset(c) != double_expect) double_chained = 0;
        double_expect += (uint64_t)(len - KA_LOG_HDR_LEN);
        for (int t = KA_LOG_HDR_LEN; t < len; t++) {
            if (c[t] == 'p') double_p++;
            else if (c[t] == 'c') double_c++;
        }
    }
    CHECK(double_chained && double_expect == 8192);
    CHECK(double_p == 8192 && double_c == 0);
    command(0);
    i = wait_chunk(i + 1, KA_LOG_F_END, NULL, 3000);
    CHECK(i > 0 && cap_get(i, c, &len) && c[2] == KA_LOG_F_END);

    // Heartbeat idle liveness (thread, C2/C3): quiet log while
    // on - a zero-text HEARTBEAT at cursor+tail within ~1 s of
    // idle, then 1 Hz, distinct from PROOF and RESYNC, so
    // silence never grades as completeness.
    log_path(path, sizeof(path), "previous.log");
    unlink(path);
    write_log("current.log", "hb line\n", "w");
    const int hb_session = cap_count();
    command_catchup();
    i = wait_chunk(hb_session, 0, "hb line", 3000);
    CHECK(i > 0 && cap_get(i, c, &len));
    const uint64_t hb_cursor = chunk_offset(c) + (uint64_t)(len - KA_LOG_HDR_LEN);
    i = wait_chunk(i + 1, KA_LOG_F_HEARTBEAT, NULL, 3000);
    CHECK(i > 0 && cap_get(i, c, &len));
    CHECK(len == KA_LOG_HDR_LEN && c[2] == KA_LOG_F_HEARTBEAT);
    CHECK(chunk_offset(c) == hb_cursor && chunk_tail(c) == hb_cursor);
    CHECK(chunk_dropped(c) == 0);
    const uint64_t hb_first_at = cap_at(i);
    i = wait_chunk(i + 1, KA_LOG_F_HEARTBEAT, NULL, 3000);
    CHECK(i > 0 && cap_get(i, c, &len) && c[2] == KA_LOG_F_HEARTBEAT);
    CHECK(cap_at(i) - hb_first_at >= 900000);   // ~1 Hz, not a spin
    // END retry bounded (C3): a dropped END retries and lands.
    stub_drop_consumed = 0;
    stub_drop_remaining = 1;
    command(0);
    i = wait_chunk(i + 1, KA_LOG_F_END, NULL, 3000);
    CHECK(i > 0 && stub_drop_consumed == 1);
    CHECK(cap_get(i, c, &len) && chunk_tail(c) == hb_cursor);

    // Extended resume (thread): same run, expected behind the
    // cursor resends from expected; expected at the cursor
    // inside the debounce proofs; expected past the tail and a
    // wrong run fall back to catch-up. Garbage extended shapes
    // are refused and change nothing.
    write_log("current.log", "line A\nline B\nline C\n", "w");
    const int resume_session = cap_count();
    command_catchup();
    i = wait_chunk(resume_session, 0, "line C", 3000);
    CHECK(i > 0 && cap_get(i, c, &len));
    const uint64_t resume_tail = chunk_offset(c) + (uint64_t)(len - KA_LOG_HDR_LEN);
    CHECK(resume_tail == strlen("line A\nline B\nline C\n"));
    const uint8_t ext_garbage[14] = { KA_CMD_LOGS, 2 };
    logstream_command(ext_garbage, 14);
    command_extended(0x1234abcd, resume_tail);   // at cursor, debounced: proof
    i = wait_chunk(i + 1, KA_LOG_F_PROOF, NULL, 3000);
    CHECK(i > 0 && cap_get(i, c, &len) && c[2] == KA_LOG_F_PROOF);
    CHECK(chunk_offset(c) == resume_tail && chunk_tail(c) == resume_tail);
    command_extended(0x1234abcd, strlen("line A\n"));   // ground behind: rewind to B
    i = wait_chunk(i + 1, KA_LOG_F_RESYNC, NULL, 3000);
    CHECK(i > 0 && cap_get(i, c, &len));
    CHECK(chunk_offset(c) == strlen("line A\n") && chunk_tail(c) == resume_tail);
    i = wait_chunk(i + 1, 0, "line B", 3000);
    CHECK(i > 0 && cap_get(i, c, &len) && chunk_offset(c) == strlen("line A\n"));
    // B and C ride in the one resumed chunk, chaining to the tail.
    CHECK(chunk_offset(c) + (uint64_t)(len - KA_LOG_HDR_LEN) == resume_tail);
    command_extended(0x1234abcd, resume_tail + 100000);   // outside pair: catch-up
    i = wait_chunk(i + 1, KA_LOG_F_RESYNC, NULL, 3000);
    CHECK(i > 0 && cap_get(i, c, &len) && chunk_offset(c) == 0);
    CHECK(chunk_tail(c) == resume_tail);
    i = wait_chunk(i + 1, KA_LOG_F_CATCHUP, "line A", 3000);
    CHECK(i > 0 && cap_get(i, c, &len) && chunk_offset(c) == 0);
    command(0);
    i = wait_chunk(i + 1, KA_LOG_F_END, NULL, 3000);
    CHECK(i > 0);

    // Extended resume within previous.log: expected in the
    // previous segment repositions there, then chains into
    // current at the pair offset.
    write_log("previous.log", "prev one\nprev two\n", "w");
    write_log("current.log", "curr one\n", "w");
    const int prev_session = cap_count();
    command_catchup();
    i = wait_chunk(prev_session, 0, "curr one", 3000);
    CHECK(i > 0);
    command_extended(0x1234abcd, strlen("prev one\n"));
    i = wait_chunk(i + 1, KA_LOG_F_RESYNC, NULL, 3000);
    CHECK(i > 0 && cap_get(i, c, &len));
    CHECK(chunk_offset(c) == strlen("prev one\n"));
    CHECK(chunk_tail(c) == strlen("prev one\nprev two\ncurr one\n"));
    i = wait_chunk(i + 1, 0, "prev two", 3000);
    CHECK(i > 0 && cap_get(i, c, &len) && chunk_offset(c) == strlen("prev one\n"));
    i = wait_chunk(i + 1, 0, "curr one", 3000);
    CHECK(i > 0 && cap_get(i, c, &len));
    CHECK(chunk_offset(c) == strlen("prev one\nprev two\n"));
    command(0);
    i = wait_chunk(i + 1, KA_LOG_F_END, NULL, 3000);
    CHECK(i > 0);

    // Pending-unknown advance gap (thread, C27): previous only
    // at the snapshot, a current appears later - a generation we
    // cannot verify, so the advance gap-flags with dropped 0
    // instead of splicing silently.
    log_path(path, sizeof(path), "current.log");
    unlink(path);
    memset(fill, 'p', 100);
    log_path(path, sizeof(path), "previous.log");
    f = fopen(path, "w");
    fwrite(fill, 1, 100, f);
    fclose(f);
    const int pending_session = cap_count();
    command_catchup();
    i = wait_chunk(pending_session, KA_LOG_F_CATCHUP, "pppp", 3000);
    CHECK(i > 0);
    usleep(300000);   // previous drained, waiting for a current
    write_log("current.log", "appeared\n", "w");
    i = wait_chunk(i + 1, KA_LOG_F_GAP, "appeared", 3000);
    CHECK(i > 0 && cap_get(i, c, &len));
    CHECK((c[2] & KA_LOG_F_GAP) && (c[2] & KA_LOG_F_ROTATION));
    CHECK(chunk_offset(c) == 100 && chunk_dropped(c) == 0);
    command(0);
    i = wait_chunk(i + 1, KA_LOG_F_END, NULL, 3000);
    CHECK(i > 0);

    // Supervisor dropped surfaced (thread, C27): the in-band
    // note folds into dropped_before/GAP on the chunk carrying
    // it, so the segment cannot grade gap-free complete.
    log_path(path, sizeof(path), "previous.log");
    unlink(path);
    write_log("current.log", "supervise: 1234 log bytes dropped\nafter note\n", "w");
    const int sup_session = cap_count();
    command_catchup();
    i = wait_chunk(sup_session, KA_LOG_F_GAP, "log bytes dropped", 3000);
    CHECK(i > 0 && cap_get(i, c, &len));
    CHECK(chunk_dropped(c) == 1234);
    command(0);
    i = wait_chunk(i + 1, KA_LOG_F_END, NULL, 3000);
    CHECK(i > 0);

    // Flap sweep (thread, C7): 32 KiB to catch up at the full
    // rate, disable/enable flap every ~170 ms - far shorter than
    // the drain. Offsets never restart, progress is monotonic,
    // and the live tail marker lands. Restarting catch-up per
    // flap would starve it indefinitely.
    log_path(path, sizeof(path), "current.log");
    f = fopen(path, "w");
    memset(fill, 'f', sizeof(fill));
    for (int k = 0; k < 4; k++) fwrite(fill, 1, sizeof(fill), f);   // 32768 B
    fputs("FLAP TAIL\n", f);
    fclose(f);
    const int flap_session = cap_count();
    command_catchup();
    int flaps = 0, tail_seen = 0;
    for (int iter = 0; iter < 40 && !tail_seen; iter++) {
        usleep(170000);
        uint8_t tc[KA_LOG_HDR_LEN + KA_LOG_TEXT_MAX];
        int tlen;
        for (int k = flap_session; cap_get(k, tc, &tlen); k++) {
            if (tlen <= KA_LOG_HDR_LEN) continue;
            char text[KA_LOG_TEXT_MAX + 1];
            memcpy(text, tc + KA_LOG_HDR_LEN, (size_t)(tlen - KA_LOG_HDR_LEN));
            text[tlen - KA_LOG_HDR_LEN] = 0;
            if (strstr(text, "FLAP TAIL")) tail_seen = 1;
        }
        if (!tail_seen) {
            command(0);
            usleep(20000);
            command(1);   // legacy flap: resume retained cursor
            flaps++;
        }
    }
    CHECK(tail_seen && flaps >= 3);
    uint64_t last_off = 0;
    int monotonic = 1, restarted = 0, data_chunks = 0;
    for (int k = flap_session; cap_get(k, c, &len); k++) {
        if (len <= KA_LOG_HDR_LEN) continue;
        data_chunks++;
        if (chunk_offset(c) < last_off) monotonic = 0;
        if (data_chunks > 1 && chunk_offset(c) == 0) restarted = 1;
        last_off = chunk_offset(c);
    }
    CHECK(monotonic && !restarted && data_chunks > 10);
    command(0);
    i = wait_chunk(flap_session, KA_LOG_F_END, NULL, 3000);
    CHECK(i > 0);
    unsetenv("KA_LOGSTREAM_DIR");
}

void test_logstream(void) {
    test_pure();
    test_thread();
}
