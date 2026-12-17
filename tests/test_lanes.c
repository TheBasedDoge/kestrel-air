// ACK/dispatch lanes (run114): dedup key, urgent class,
// recent-duplicate suppression, bounded queue logic.
#include <string.h>

#include "check.h"
#include "ground/lanes.h"

void test_lanes(void) {
    // Ground-restart seq collision timeline: the air last accepted
    // seq 7 carrying Byte Cap HARD; the ground restarts, its seq
    // counter replays 7 carrying Byte Cap OFF. Seq alone (the old
    // key) ACKed and silently dropped it; the (seq, full-payload)
    // key differs, so it dispatches. An exact repeat (byte-
    // identical payload) still keys equal and drops (ACK still
    // sent, ground.c).
    const uint8_t hard[2] = { KA_CMD_BYTE_CAP, 2 };
    const uint8_t off[2] = { KA_CMD_BYTE_CAP, 0 };
    lane_dedup_key last = lane_key_of(7, hard, 2);
    lane_dedup_key key = lane_key_of(7, off, 2);
    CHECK(!lane_key_equal(&key, &last));
    key = lane_key_of(7, hard, 2);
    CHECK(lane_key_equal(&key, &last));
    // Same payload, fresh seq (the ground's ACK-timeout retry):
    // not a dedup drop - suppression below is its backstop.
    key = lane_key_of(8, hard, 2);
    CHECK(!lane_key_equal(&key, &last));
    // Same seq/cmd, different length keys differently.
    const uint8_t hard_long[5] = { KA_CMD_BYTE_CAP, 2, 0, 0, 0 };
    key = lane_key_of(7, hard_long, 5);
    CHECK(!lane_key_equal(&key, &last));
    // Empty frame keys as cmd 0; invalid never equals.
    lane_dedup_key empty = lane_key_of(7, NULL, 0);
    CHECK(empty.cmd == 0 && empty.len == 0);
    key = lane_key_of(7, NULL, 0);
    CHECK(lane_key_equal(&key, &empty));
    lane_dedup_key none = { 0 };
    CHECK(!lane_key_equal(&none, &none));

    // Hash16-collision false-MATCH timeline (run114 verifier
    // round2): MAX_EXP 7400 dispatch-completes; the ground then
    // sends MAX_EXP 25600 - a different exposure cap whose
    // payload hashes to the same 0xa149. Hash-only dedup (same
    // seq replayed) and hash-only suppression (fresh seq inside
    // the window) both read it as the same command: ACKed,
    // never dispatched, cap stayed 7400 while the echo record
    // matched the ground's judge. Full-payload compare keys it
    // differently on both paths, so it dispatches; the exact
    // repeat still dedups/suppresses.
    const uint8_t exp_7400[5] = { KA_CMD_MAX_EXP, 0xe8, 0x1c, 0, 0 };
    const uint8_t exp_25600[5] = { KA_CMD_MAX_EXP, 0x00, 0x64, 0, 0 };
    CHECK(echo_hash16(KA_CMD_MAX_EXP, exp_7400 + 1, 4) == 0xa149);
    CHECK(echo_hash16(KA_CMD_MAX_EXP, exp_25600 + 1, 4) == 0xa149);
    lane_dedup_key exp_last = lane_key_of(9, exp_7400, 5);
    key = lane_key_of(9, exp_25600, 5);
    CHECK(!lane_key_equal(&key, &exp_last));   // same seq: dispatches
    key = lane_key_of(9, exp_7400, 5);
    CHECK(lane_key_equal(&key, &exp_last));    // exact repeat: dedups
    lane_done_entry exp_done;
    lane_done_record(&exp_done, exp_7400, 5, 10000, 1);
    CHECK(!lane_suppress(&exp_done, KA_CMD_MAX_EXP, exp_25600, 5,
                         11000, 1));           // fresh seq: dispatches
    CHECK(lane_suppress(&exp_done, KA_CMD_MAX_EXP, exp_7400, 5,
                        11000, 1));            // exact retry: absorbed

    // Over-cap payloads dispatch, never dedup/suppress: at the
    // cap the full bytes are stored and compare; one byte over,
    // the key/entry is invalid and even a byte-identical repeat
    // dispatches (no truncated-prefix match).
    uint8_t big[LANE_DEDUP_PAYLOAD_CAP + 1];
    memset(big, 0x5a, sizeof(big));
    big[0] = 0x29;                             // work list, 257 B class
    lane_dedup_key big_last = lane_key_of(3, big, LANE_DEDUP_PAYLOAD_CAP);
    key = lane_key_of(3, big, LANE_DEDUP_PAYLOAD_CAP);
    CHECK(big_last.valid && lane_key_equal(&key, &big_last));
    big_last = lane_key_of(3, big, LANE_DEDUP_PAYLOAD_CAP + 1);
    key = lane_key_of(3, big, LANE_DEDUP_PAYLOAD_CAP + 1);
    CHECK(!big_last.valid && !lane_key_equal(&key, &big_last));
    uint8_t padded[LANE_SUPPRESS_PAYLOAD_CAP + 1];
    memset(padded, 0, sizeof(padded));
    padded[0] = KA_CMD_BYTE_CAP;
    padded[1] = 2;
    lane_done_entry pad_done;
    lane_done_record(&pad_done, padded, LANE_SUPPRESS_PAYLOAD_CAP,
                     10000, 1);
    CHECK(lane_suppress(&pad_done, KA_CMD_BYTE_CAP, padded,
                        LANE_SUPPRESS_PAYLOAD_CAP, 11000, 1));
    CHECK(!lane_suppress(&pad_done, KA_CMD_BYTE_CAP, padded,
                         LANE_SUPPRESS_PAYLOAD_CAP + 1, 11000, 1));
    lane_done_record(&pad_done, padded, LANE_SUPPRESS_PAYLOAD_CAP + 1,
                     10000, 1);
    CHECK(!pad_done.valid);
    CHECK(!lane_suppress(&pad_done, KA_CMD_BYTE_CAP, padded,
                         LANE_SUPPRESS_PAYLOAD_CAP + 1, 11000, 1));
    // An intervening over-cap dispatch overwrites the entry, so
    // an earlier value it intervened on no longer suppresses
    // (A=hard, B=over-cap, A=hard must dispatch the last A).
    lane_done_record(&pad_done, hard, 2, 10000, 1);
    CHECK(lane_suppress(&pad_done, KA_CMD_BYTE_CAP, hard, 2, 11000, 1));
    lane_done_record(&pad_done, padded, LANE_SUPPRESS_PAYLOAD_CAP + 1,
                     10500, 1);
    CHECK(!lane_suppress(&pad_done, KA_CMD_BYTE_CAP, hard, 2, 11000, 1));

    // LF behind slow SET_CHN_RES timeline: the rung is urgent
    // (inline on rx), the mode restart is slow (queued), so the
    // rung never waits behind the restart. IDR/logs/echo urgent;
    // settings and stock absolutes slow, exact order among them.
    CHECK(lane_urgent(KA_CMD_LINK_FALLBACK));
    CHECK(lane_urgent(0x20) && lane_urgent(KA_CMD_LOGS));
    CHECK(lane_urgent(KA_CMD_ECHO));
    CHECK(!lane_urgent(0x08));               // SET_CHN_RES
    CHECK(!lane_urgent(KA_CMD_BYTE_CAP) && !lane_urgent(0x10));

    // Suppress-safe audit spot checks: absolutes in, momentary /
    // counted / query / barrier / urgent out (full table in
    // lanes.h).
    CHECK(lane_suppress_safe(KA_CMD_BYTE_CAP));
    CHECK(lane_suppress_safe(0x23) && lane_suppress_safe(KA_CMD_RING_CAP));
    CHECK(lane_suppress_safe(KA_CMD_LINK_PROFILE));
    CHECK(!lane_suppress_safe(0x06));        // angle: repeat is a stop
    CHECK(!lane_suppress_safe(0x08));        // SET_CHN_RES restart
    CHECK(!lane_suppress_safe(0x10));        // INIT_CFG
    CHECK(!lane_suppress_safe(0x1e));        // config reset
    CHECK(!lane_suppress_safe(0x20));        // IDR counted
    CHECK(!lane_suppress_safe(0x21));        // RF hop
    CHECK(!lane_suppress_safe(0x26));        // relative bitrate scale
    CHECK(!lane_suppress_safe(0x28));        // start video
    CHECK(!lane_suppress_safe(0x29));        // work list barrier
    CHECK(!lane_suppress_safe(0x2c));        // query
    CHECK(!lane_suppress_safe(0x2d));        // relay refresh
    CHECK(!lane_suppress_safe(KA_CMD_LINK_FALLBACK));
    CHECK(!lane_suppress_safe(KA_CMD_LOGS));
    CHECK(!lane_suppress_safe(KA_CMD_ECHO));
    CHECK(!lane_suppress_safe(0x47));        // reserved no-op
    CHECK(!lane_suppress_safe(0x7f));        // unknown
    // Geometry/recreate + lapse class out (strips-lapse transient
    // timeline: strips asked, link flaps, strips lapse to whole
    // pictures, ground re-asks the same count inside 3 s - the
    // re-ask must dispatch, not be suppression-eaten; likewise
    // early-frac/overlap recreate, codec-clock thermal revert,
    // HTS stream-restart rollback, bandwidth-gear radio undo).
    CHECK(!lane_suppress_safe(KA_CMD_STRIPS));
    CHECK(!lane_suppress_safe(KA_CMD_EARLY_STRIP_FRAC));
    CHECK(!lane_suppress_safe(0x5a));        // strip overlap
    CHECK(!lane_suppress_safe(KA_CMD_CODEC_CLOCK));
    CHECK(!lane_suppress_safe(KA_CMD_HTS_POKE));
    CHECK(!lane_suppress_safe(0x24));        // bandwidth gear

    // Suppression decision, in slow-queue order: same payload
    // completed within the window suppresses; an intervening
    // different value overwrites the per-cmd entry and defeats
    // it (A=5,B=6,A=5 must end at 5).
    lane_done_entry done;
    const uint16_t h_hard = echo_hash16(KA_CMD_BYTE_CAP, &hard[1], 1);
    lane_done_record(&done, hard, 2, 10000, 1);
    CHECK(lane_suppress(&done, KA_CMD_BYTE_CAP, hard, 2, 11000, 1));
    CHECK(lane_suppress(&done, KA_CMD_BYTE_CAP, hard, 2,
                        10000 + LANE_SUPPRESS_WINDOW_MS, 1));
    CHECK(!lane_suppress(&done, KA_CMD_BYTE_CAP, hard, 2,
                         10001 + LANE_SUPPRESS_WINDOW_MS, 1));
    CHECK(!lane_suppress(&done, KA_CMD_BYTE_CAP, off, 2, 11000, 1));
    CHECK(!lane_suppress(&done, KA_CMD_BYTE_CAP, hard_long, 5, 11000, 1));
    lane_done_record(&done, off, 2, 10500, 1);   // B=6 landed between
    CHECK(!lane_suppress(&done, KA_CMD_BYTE_CAP, hard, 2, 11000, 1));
    lane_done_entry never = { 0 };
    CHECK(!lane_suppress(&never, KA_CMD_BYTE_CAP, hard, 2, 11000, 1));
    // Unsafe class never suppresses, however recent - geometry
    // included (strips-lapse timeline above, at decision level).
    const uint8_t idr_p[2] = { 0x20, 1 };
    lane_done_entry idr;
    lane_done_record(&idr, idr_p, 2, 10000, 1);
    CHECK(!lane_suppress(&idr, 0x20, idr_p, 2, 10001, 1));
    CHECK(!lane_suppress(&idr, KA_CMD_STRIPS, idr_p, 2, 10001, 1));
    CHECK(!lane_suppress(&idr, KA_CMD_EARLY_STRIP_FRAC, idr_p, 2, 10001, 1));
    CHECK(!lane_suppress(&idr, 0x5a, idr_p, 2, 10001, 1));

    // F1 suppressed-retry false-fault timeline, composed at air
    // level: seq 10 Byte Cap HARD dispatch-completes and echoes
    // seq 10; its ACK is lost; the ground retries the same
    // cmd+hash at fresh seq 11 inside the window. Suppression
    // absorbs the dispatch but republishes the echo record under
    // seq 11 (value already applied), so the ground judge's
    // seq+cmd+hash match succeeds instead of DIVERGED. An exact
    // repeat of seq 11 then dedups against a record already
    // carrying seq 11 - no publish owed.
    lane_done_record(&done, hard, 2, 20000, 1);
    uint64_t record = echo_record_pack(10, KA_CMD_BYTE_CAP, h_hard);
    CHECK(echo_record_seq(record) == 10);
    CHECK(lane_suppress(&done, KA_CMD_BYTE_CAP, hard, 2, 21000, 1));
    record = lane_suppressed_record(11, KA_CMD_BYTE_CAP, h_hard);
    CHECK(echo_record_valid(record) && echo_record_seq(record) == 11);
    CHECK(echo_record_cmd(record) == KA_CMD_BYTE_CAP);
    CHECK(echo_record_hash(record) == h_hard);
    key = lane_key_of(11, hard, 2);
    lane_dedup_key key11 = lane_key_of(11, hard, 2);
    CHECK(lane_key_equal(&key, &key11));
    // Non-recordable (stock) suppression publishes nothing.
    CHECK(lane_suppressed_record(12, 0x02, 0x1234) == 0);

    // Link-flap re-assert timeline: the same dispatch completed
    // in generation 1; a link down/up edge bumps the generation
    // (ground_link_event), and the ground's same-value re-assert
    // inside the window now dispatches - air-side state may have
    // lapsed/restored across the flap. Same generation still
    // suppresses (the ACK-lost retry above).
    CHECK(lane_suppress(&done, KA_CMD_BYTE_CAP, hard, 2, 21500, 1));
    CHECK(!lane_suppress(&done, KA_CMD_BYTE_CAP, hard, 2, 21500, 2));
    CHECK(!lane_suppress(&done, KA_CMD_BYTE_CAP, hard, 2, 21500, 3));

    // Bounded queue logic (ACK write blocked timeline: rx keeps
    // enqueueing while the writer is stuck on write_mtx; full
    // drops newest, never blocks). FIFO order, wrap, full/empty.
    lane_queue q = { 4, 0, 0 };
    CHECK(lane_queue_pop(&q) == -1);
    CHECK(lane_queue_push(&q) == 0 && lane_queue_push(&q) == 1);
    CHECK(lane_queue_push(&q) == 2 && lane_queue_push(&q) == 3);
    CHECK(lane_queue_push(&q) == -1);        // full: drop newest
    CHECK(q.count == 4);
    CHECK(lane_queue_pop(&q) == 0 && lane_queue_pop(&q) == 1);
    CHECK(lane_queue_push(&q) == 0);         // wraps
    CHECK(lane_queue_push(&q) == 1);
    CHECK(lane_queue_push(&q) == -1);
    CHECK(lane_queue_pop(&q) == 2 && lane_queue_pop(&q) == 3);
    CHECK(lane_queue_pop(&q) == 0 && lane_queue_pop(&q) == 1);
    CHECK(lane_queue_pop(&q) == -1 && q.count == 0);

    // F7 slow-full silent-loss timeline: the slow queue is full,
    // the push drops the command, and no ACK is enqueued for it -
    // the ground's ACK timeout retries instead of a receipt ACK
    // covering a command that never ran. Once a slot frees, the
    // retry is accepted and ACKed. Urgent/dedup/empty always ACK
    // (urgent before dispatch; an ACK-queue-full drop there still
    // dispatches, ground.c).
    lane_queue slow = { 2, 0, 0 };
    CHECK(lane_queue_push(&slow) >= 0 && lane_queue_push(&slow) >= 0);
    const int dropped = lane_queue_push(&slow);
    CHECK(dropped == -1);
    CHECK(!lane_ack_enqueue(LANE_RX_SLOW, dropped >= 0));
    CHECK(lane_queue_pop(&slow) >= 0);
    const int accepted = lane_queue_push(&slow);
    CHECK(accepted >= 0 && lane_ack_enqueue(LANE_RX_SLOW, accepted >= 0));
    CHECK(lane_ack_enqueue(LANE_RX_URGENT, 0));
    CHECK(lane_ack_enqueue(LANE_RX_DEDUP, 0));
    CHECK(lane_ack_enqueue(LANE_RX_EMPTY, 0));
}
