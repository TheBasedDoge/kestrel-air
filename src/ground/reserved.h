// Reserved ground->air command codes (run 97 prune): the pruned
// controls are deleted air-side - no handler actuates anything, no
// info key advertises them, no env override revives them. The codes
// stay reserved (never reused) and a ground that still sends one is
// paired safely: the standard value is accepted as a no-op (the
// standard tuple a run96 ground sends an air unit that advertises
// the old keys), a nonstandard value is refused, loudly, once a
// code (ground/commands.c). Pure logic, host-tested
// (tests/test_reserved.c).
//
//   0x47 genlock phase error   standard 0 (s32 LE)
//   0x48 TDD phase (N3)        standard 0 (u8)
//   0x4b camera lock           standard enable 0 (u8, then period/anchor)
//   0x4d binning filter        standard 0 (u8)
//   0x4e binned 544            standard 0 (u8)
//   0x4f debug540              standard variant 0, pokes 0 (u8, u8)
//   0x54 RDO skip              standard 0 (u8)
//   0x55 strip shape           standard 0 CURRENT (u8)
//   0x56 loop filter           standard 1 ON, the vendor default (u8)
//   0x58 strip geom            standard 0 CURRENT 5/4/4/4 (u8)
//   0x59 search prune          standard 0 CURRENT, vendor search (u8)
//   0x5a strip overlap         standard 0 = 16 rows (u8)
//   0x5b chroma QP             standard 0 CURRENT (u8)
//
// Standard geometry/encoder state these guard: 4 strips 5/4/4/4,
// joins 320/576/832, coded 336/288/288/264, overlap 16,
// row-proportional bits, vendor encoder defaults.
#pragma once
#include <stdint.h>

// 1: a reserved code carrying its standard value (accept, no-op).
// 0: a reserved code carrying anything else (refuse). -1: not reserved.
static inline int reserved_standard(int id, const uint8_t *p, int len) {
    switch (id) {
    case 0x47:  // s32 LE phase error: only 0 is standard
        return len >= 5 && !p[1] && !p[2] && !p[3] && !p[4];
    case 0x48: case 0x4d: case 0x4e: case 0x54: case 0x55:
    case 0x58: case 0x59: case 0x5a: case 0x5b:
        return len >= 2 && p[1] == 0;
    case 0x56:  // loop filter ON is the standard
        return len >= 2 && p[1] == 1;
    case 0x4b:  // camera lock enable byte; period/anchor are inert at 0
        return len >= 2 && p[1] == 0;
    case 0x4f:  // debug540 variant + pokes
        return len >= 2 && p[1] == 0 && (len < 3 || p[2] == 0);
    default:
        return -1;
    }
}
