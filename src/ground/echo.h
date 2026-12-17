// The strip-0 applied-state echo (run114, KA_CMD_ECHO): pure
// packing/hash logic, host-tested (tests/test_echo.c); the shared
// state (echo on/off, the last dispatch-completed record) lives in
// ground/echo.c behind atomic accessors, sampled by the video read
// thread at packet build with no mutex, printf or cfg read.
//
// Semantics, named exactly: the record is the last recordable
// command whose dispatch COMPLETED (its handler was entered and
// returned from) this air start - dispatch-completed, not actuated.
// A handler that defers work (INIT_CFG's apply thread, a strips
// change at the next picture) is recorded when dispatch returns,
// before the deferred work lands. The state bits beside it are the
// Link Fallback / Byte Cap state sampled at packet build, so the
// ground can tell commanded from running per picture; shadow mode
// changes no control behaviour.
#pragma once
#include <stdint.h>

#include "kestrel_air.h"

// Recordable class: KA commands 0x40..0x5e except KA_CMD_LOGS
// (0x42, urgent, its proof is the stream itself) and
// KA_CMD_LINK_FALLBACK (0x4c, urgent, its rung rides the state
// bits). KA_CMD_ECHO (0x5f) is not recorded - turning the echo on
// must not evict the last real command (menu-burst eviction: a
// burst of recordable settings each evicts the previous, so only
// the last of a burst is ever echoed; that is the design, the
// ground matches by hash and counts divergence). Stock commands
// are not recorded. Reserved codes in range are recorded: their
// dispatch completes as a no-op/refusal, and the echo says so.
static inline int echo_recordable(int cmd) {
    return cmd >= 0x40 && cmd <= 0x5e &&
           cmd != KA_CMD_LOGS && cmd != KA_CMD_LINK_FALLBACK;
}

// Hash of cmd||payload as received (payload = the bytes after the
// cmd byte in the dispatch frame): h = 0x811c, then per byte
// h = ((h ^ b) * 0x011b) & 0xffff. Golden vectors, pinned in
// tests: cmd 0x4c payload [0x01] -> 0x1deb; cmd 0x5e payload
// [0x02] -> 0xfebc. A 16-bit hash can collide; it is a match key
// beside seq/cmd, not a proof on its own.
static inline uint16_t echo_hash16(int cmd, const uint8_t *payload, int len) {
    uint32_t h = 0x811c;
    h = ((h ^ (uint32_t)(cmd & 0xff)) * 0x011b) & 0xffff;
    for (int i = 0; i < len; i++)
        h = ((h ^ payload[i]) * 0x011b) & 0xffff;
    return (uint16_t)h;
}

// The dispatch-completed record, packed in one atomic word so the
// video thread samples seq/cmd/hash/valid together, never torn:
// bit 63 valid, bits 32..47 hash16, bits 8..15 cmd, bits 0..7 seq.
static inline uint64_t echo_record_pack(int seq, int cmd, uint16_t hash) {
    return (1ull << 63) | (uint64_t)hash << 32 |
           (uint64_t)(cmd & 0xff) << 8 | (uint64_t)(seq & 0xff);
}
static inline int echo_record_valid(uint64_t r) { return (int)(r >> 63); }
static inline int echo_record_seq(uint64_t r) { return (int)(r & 0xff); }
static inline int echo_record_cmd(uint64_t r) { return (int)((r >> 8) & 0xff); }
static inline uint16_t echo_record_hash(uint64_t r) {
    return (uint16_t)(r >> 32);
}

// State u16: bits 0..9 Byte Cap scale-250 (scale clamped
// 250..1000 permille), bits 10..11 Link Fallback rung (0/1/2,
// 3 off - any rung outside 0..2 packs as off), bit 12 fail-safe
// active, bits 13..14 Byte Cap profile (clamped 0..2), bit 15
// valid (a recordable dispatch has completed this air start).
static inline uint16_t echo_state_pack(int scale_permille, int lf_rung,
                                       int lf_failsafe, int bytecap_profile,
                                       int valid) {
    int scale = scale_permille < 250 ? 250
              : scale_permille > 1000 ? 1000 : scale_permille;
    int rung = lf_rung >= 0 && lf_rung <= 2 ? lf_rung : 3;
    int profile = bytecap_profile < 0 ? 0
                : bytecap_profile > 2 ? 2 : bytecap_profile;
    return (uint16_t)((scale - 250) | rung << 10 |
                      (lf_failsafe ? 1 << 12 : 0) | profile << 13 |
                      (valid ? 1 << 15 : 0));
}

// The 8-byte ECHO TLV: [0]=8 [1]=KA_EXT_ECHO [2]=seq [3]=cmd
// [4..5]=hash16 LE [6..7]=state LE. While the record is invalid
// seq/cmd/hash go out zero whatever the packed word holds, and
// the state's valid bit is forced to match the record.
static inline void echo_tlv_build(uint8_t out[KA_ECHO_TLV_LEN],
                                  uint64_t record, uint16_t state) {
    const int valid = echo_record_valid(record);
    state = (uint16_t)((state & ~(1u << 15)) | (valid ? 1u << 15 : 0));
    out[0] = KA_ECHO_TLV_LEN;
    out[1] = KA_EXT_ECHO;
    out[2] = valid ? (uint8_t)echo_record_seq(record) : 0;
    out[3] = valid ? (uint8_t)echo_record_cmd(record) : 0;
    const uint16_t hash = valid ? echo_record_hash(record) : 0;
    out[4] = (uint8_t)hash;
    out[5] = (uint8_t)(hash >> 8);
    out[6] = (uint8_t)state;
    out[7] = (uint8_t)(state >> 8);
}

// This packet's extras length, decided before stream_get from
// slice_idx + echo_on (video.c read thread): the first slice of
// each picture - strip 0 or a whole picture's only slice, both
// slice_idx 0 - carries ECHO,XOR,TOTAL at 20 while on; every
// other slice, and everything while off, is 12.
static inline int echo_ext_len(int slice_idx, int on) {
    return slice_idx == 0 && on ? KA_EXT_LEN_ECHO : KA_EXT_LEN;
}

// Shared state (ground/echo.c). All atomic; echo_is_on and
// echo_record_load are the video path's only reads. The echo
// starts OFF at every air start and the record invalid.
int      echo_is_on(void);
void     echo_set_on(int on);            // KA_CMD_ECHO dispatch
uint64_t echo_record_load(void);
void     echo_publish(int seq, int cmd, uint16_t hash);  // after dispatch returns
