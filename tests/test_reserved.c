#include "check.h"
#include "ground/reserved.h"

// Reserved pruned codes (run 97): a ground that still sends one
// gets its standard value accepted as a no-op and anything else
// refused. Keeper codes are not reserved.
void test_reserved(void) {
    // Standard tuple, as a run96 ground sends it.
    const uint8_t zero2[] = { 0, 0 };
    const uint8_t loop_on[] = { 0, 1 };
    const uint8_t genlock0[] = { 0, 0, 0, 0, 0 };
    const uint8_t camlock_off[] = { 0, 0, 9, 9, 9, 9, 9, 9, 9, 9 };
    const uint8_t debug540_off[] = { 0, 0, 0 };
    CHECK(reserved_standard(0x47, genlock0, 5) == 1);
    CHECK(reserved_standard(0x48, zero2, 2) == 1);
    CHECK(reserved_standard(0x4b, camlock_off, 10) == 1);
    CHECK(reserved_standard(0x4d, zero2, 2) == 1);
    CHECK(reserved_standard(0x4e, zero2, 2) == 1);
    CHECK(reserved_standard(0x4f, debug540_off, 3) == 1);
    CHECK(reserved_standard(0x54, zero2, 2) == 1);
    CHECK(reserved_standard(0x55, zero2, 2) == 1);
    CHECK(reserved_standard(0x56, loop_on, 2) == 1);
    CHECK(reserved_standard(0x58, zero2, 2) == 1);
    CHECK(reserved_standard(0x59, zero2, 2) == 1);
    CHECK(reserved_standard(0x5a, zero2, 2) == -1); // overlap live run102
    CHECK(reserved_standard(0x5b, zero2, 2) == 1);
    // A u32-shaped send still lands the value in the first byte.
    const uint8_t zero5[] = { 0, 0, 0, 0, 0 };
    CHECK(reserved_standard(0x55, zero5, 5) == 1);

    // Nonstandard: refused, every code.
    const uint8_t one2[] = { 0, 1 };
    const uint8_t two2[] = { 0, 2 };
    const uint8_t genlock_err[] = { 0, 100, 0, 0, 0 };
    const uint8_t camlock_on[] = { 0, 1, 0, 0, 0, 0, 0, 0, 0, 0 };
    const uint8_t debug540_poke[] = { 0, 0, 1 };
    CHECK(reserved_standard(0x47, genlock_err, 5) == 0);
    CHECK(reserved_standard(0x48, one2, 2) == 0);
    CHECK(reserved_standard(0x4b, camlock_on, 10) == 0);
    CHECK(reserved_standard(0x4d, one2, 2) == 0);
    CHECK(reserved_standard(0x4e, one2, 2) == 0);
    CHECK(reserved_standard(0x4f, one2, 2) == 0);
    CHECK(reserved_standard(0x4f, debug540_poke, 3) == 0);
    CHECK(reserved_standard(0x54, one2, 2) == 0);
    CHECK(reserved_standard(0x55, two2, 2) == 0);
    CHECK(reserved_standard(0x56, zero2, 2) == 0);   // loop filter OFF is nonstandard
    CHECK(reserved_standard(0x58, two2, 2) == 0);
    CHECK(reserved_standard(0x59, two2, 2) == 0);
    CHECK(reserved_standard(0x5a, one2, 2) == -1);
    CHECK(reserved_standard(0x5b, two2, 2) == 0);
    // Truncated sends are not standard either.
    CHECK(reserved_standard(0x55, zero2, 1) == 0);
    CHECK(reserved_standard(0x47, genlock0, 4) == 0);

    // Keeper codes pass through untouched.
    CHECK(reserved_standard(0x46, zero5, 5) == -1);   // Early Strip
    CHECK(reserved_standard(0x52, zero2, 2) == -1);   // Codec Clock
    CHECK(reserved_standard(0x57, zero2, 2) == -1);   // HTS Poke
    CHECK(reserved_standard(0x44, zero2, 2) == -1);   // Strips
    CHECK(reserved_standard(0x42, zero2, 2) == -1);   // Logs: live run110, wire v2 run111, never reserved
    CHECK(reserved_standard(0x60, zero2, 2) == -1);   // KA_MSG_LOG is air->ground, not a command
}
