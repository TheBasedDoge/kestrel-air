// Strip-0 echo (run114): hash golden vectors, record/state
// packing, TLV layout, recordable class, extras-length decision.
#include <string.h>

#include "check.h"
#include "ground/echo.h"

void test_echo(void) {
    // Golden vectors from the shared air/ground contract:
    // h=0x811c, per byte of cmd||payload h=((h^b)*0x011b)&0xffff.
    const uint8_t one = 0x01, two = 0x02;
    CHECK(echo_hash16(0x4c, &one, 1) == 0x1deb);
    CHECK(echo_hash16(0x5e, &two, 1) == 0xfebc);
    // Payload is the bytes after the cmd byte, as received: a
    // longer payload hashes differently, an empty one is the cmd
    // alone (deterministic, distinct from both goldens).
    const uint8_t two_bytes[2] = { 0x02, 0x00 };
    CHECK(echo_hash16(0x5e, two_bytes, 2) != 0xfebc);
    CHECK(echo_hash16(0x5e, NULL, 0) != echo_hash16(0x5e, &two, 1));

    // Recordable class: 0x40..0x5e except logs (0x42) and Link
    // Fallback (0x4c); echo itself (0x5f) and stock never record.
    CHECK(echo_recordable(0x40) && echo_recordable(0x5e));
    CHECK(echo_recordable(0x5a));            // strip overlap, live
    CHECK(echo_recordable(0x47));            // reserved: dispatch completes
    CHECK(!echo_recordable(0x42) && !echo_recordable(0x4c));
    CHECK(!echo_recordable(0x5f) && !echo_recordable(0x20));
    CHECK(!echo_recordable(0x3f) && !echo_recordable(0x60));

    // Record pack/unpack round-trip, one atomic word.
    uint64_t r = echo_record_pack(0xab, 0x5e, 0xfebc);
    CHECK(echo_record_valid(r));
    CHECK(echo_record_seq(r) == 0xab && echo_record_cmd(r) == 0x5e);
    CHECK(echo_record_hash(r) == 0xfebc);
    CHECK(!echo_record_valid(0));

    // Menu burst eviction timeline: each recordable dispatch in
    // a settings burst evicts the previous record, so the echo
    // only ever proves the last of the burst - by design, the
    // ground matches hash and counts divergence for the rest.
    r = echo_record_pack(1, 0x40, 0x1111);
    r = echo_record_pack(2, 0x5e, 0xfebc);
    CHECK(echo_record_seq(r) == 2 && echo_record_cmd(r) == 0x5e);

    // State pack: scale-250 in bits 0..9, rung 10..11, failsafe
    // 12, profile 13..14, valid 15.
    CHECK(echo_state_pack(1000, -1, 0, 0, 0) == (750 | 3 << 10));
    CHECK(echo_state_pack(250, 0, 0, 1, 1) ==
          (0 | 0 << 10 | 1 << 13 | 1 << 15));
    CHECK(echo_state_pack(700, 2, 1, 2, 1) ==
          (450 | 2 << 10 | 1 << 12 | 2 << 13 | 1 << 15));
    // Clamps: scale into [250,1000], rung outside 0..2 is off,
    // profile into [0,2].
    CHECK(echo_state_pack(0, 7, 0, 9, 0) == (0 | 3 << 10 | 2 << 13));
    CHECK(echo_state_pack(5000, -2, 0, -1, 0) == (750 | 3 << 10));

    // TLV layout: [8][0x03][seq][cmd][hash LE][state LE].
    uint8_t tlv[KA_ECHO_TLV_LEN];
    echo_tlv_build(tlv, echo_record_pack(0xab, 0x5e, 0xfebc),
                   echo_state_pack(700, 1, 0, 2, 0));
    CHECK(tlv[0] == 8 && tlv[1] == KA_EXT_ECHO);
    CHECK(tlv[2] == 0xab && tlv[3] == 0x5e);
    CHECK(tlv[4] == 0xbc && tlv[5] == 0xfe);
    const uint16_t st = echo_state_pack(700, 1, 0, 2, 1);
    CHECK(tlv[6] == (st & 0xff) && tlv[7] == (st >> 8));
    CHECK(st & (1u << 15));                  // valid forced from record

    // Invalid record: seq/cmd/hash zero, valid bit clear, state
    // bits still mean what they say.
    echo_tlv_build(tlv, 0, echo_state_pack(1000, -1, 0, 0, 1));
    CHECK(tlv[0] == 8 && tlv[1] == KA_EXT_ECHO);
    CHECK(tlv[2] == 0 && tlv[3] == 0 && tlv[4] == 0 && tlv[5] == 0);
    CHECK(!(tlv[7] & 0x80));

    // Extras order/lengths: ECHO,XOR,TOTAL = 8+6+6 = 20; without
    // the echo XOR,TOTAL = 12, byte-identical to before.
    CHECK(KA_ECHO_TLV_LEN + 6 + 6 == KA_EXT_LEN_ECHO);
    CHECK(6 + 6 == KA_EXT_LEN);
    CHECK(KA_PKT_OVERHEAD == 62 && KA_PKT_OVERHEAD_ECHO == 70);

    // Whole-picture first slice timeline: slice_idx 0 is the
    // first slice strip or whole; only it grows, only while on.
    CHECK(echo_ext_len(0, 1) == 20);
    CHECK(echo_ext_len(1, 1) == 12 && echo_ext_len(3, 1) == 12);
    CHECK(echo_ext_len(0, 0) == 12 && echo_ext_len(1, 0) == 12);
}
