#include "check.h"
#include "video/bytecap.h"
#include "video/pktsize.h"

void test_bytecap(void) {
    // Profile clamp: OFF/SHADOW only, actuation cannot be reached.
    CHECK(bytecap_clamp(-1) == 0 && bytecap_clamp(0) == 0);
    CHECK(bytecap_clamp(1) == 1 && bytecap_clamp(2) == 2 && bytecap_clamp(9) == 2);
    CHECK(bytecap_frame_cap_bytes(40000, 60) == 74999);
    CHECK(bytecap_peak_scale(75000, 75000, 2) == 1000);
    CHECK(bytecap_peak_scale(150000, 75000, 1) == 700);
    CHECK(bytecap_peak_scale(150000, 75000, 2) == 500);
    CHECK(bytecap_peak_scale(1000000, 75000, 2) == 250);

    // Grid shape: knee {2,4,6} x floor {500,700}, headline 4/700.
    CHECK(BYTECAP_CELLS == 6 && BYTECAP_HEADLINE == 3);
    CHECK(bytecap_knee_ms(0) == 2 && bytecap_knee_ms(2) == 4 && bytecap_knee_ms(5) == 6);
    CHECK(bytecap_floor(0) == 500 && bytecap_floor(1) == 700 &&
          bytecap_floor(BYTECAP_HEADLINE) == 700);

    // At/under the knee nothing binds, any cell.
    for (int c = 0; c < BYTECAP_CELLS; c++) {
        CHECK(bytecap_scale_us(0, c) == 1000);
        CHECK(bytecap_scale_us(bytecap_knee_ms(c) * 1000, c) == 1000);
        CHECK(!bytecap_binds(bytecap_scale_us(bytecap_knee_ms(c) * 1000, c)));
    }
    // Just past the knee it binds once a whole permille is
    // owed (300 permille over 8 ms: 1 us past owes none yet).
    CHECK(bytecap_scale_us(4001, BYTECAP_HEADLINE) == 1000);
    CHECK(bytecap_binds(bytecap_scale_us(4100, BYTECAP_HEADLINE)));
    // Linear to the floor at 12 ms, the floor past it.
    CHECK(bytecap_scale_us(8000, BYTECAP_HEADLINE) == 850);   // 4->12, half of 300
    CHECK(bytecap_scale_us(12000, BYTECAP_HEADLINE) == 700);
    CHECK(bytecap_scale_us(60000, BYTECAP_HEADLINE) == 700);
    CHECK(bytecap_scale_us(12000, 0) == 500);                  // knee 2, floor 500
    CHECK(bytecap_scale_us(7000, 0) == 750);                   // 2->12, half of 500
    CHECK(bytecap_scale_us(9000, 5) == 850);                   // knee 6, floor 700, half
    // A wider knee / higher floor never asks for less at one eff-age.
    for (int64_t eff = 0; eff <= 20000; eff += 500) {
        CHECK(bytecap_scale_us(eff, 0) <= bytecap_scale_us(eff, 1));
        CHECK(bytecap_scale_us(eff, 1) <= bytecap_scale_us(eff, 3));
        CHECK(bytecap_scale_us(eff, 3) <= bytecap_scale_us(eff, 5));
    }
    // Unknown eff-age (no fresh chip) reads 1000: the caller
    // counts it invalid, it must never bind as if empty/full.
    for (int c = 0; c < BYTECAP_CELLS; c++)
        CHECK(bytecap_scale_us(-1, c) == 1000);

    // Packet cliff (pktsize.h): 10,213 data bytes a write, KA
    // overhead 62, so the payload cliff is 10,151 slice bytes.
    CHECK(PKTSIZE_WRITE_MAX == 10213 && PKTSIZE_OVERHEAD == 62);
    CHECK(pktsize_writes(0) == 0 && pktsize_writes(-5) == 0);
    CHECK(pktsize_writes(1) == 1 && pktsize_writes(10213) == 1);
    CHECK(pktsize_writes(10214) == 2 && pktsize_writes(20426) == 2);
    CHECK(pktsize_writes(20427) == 3);
    CHECK(!pktsize_crosses(10151 + PKTSIZE_OVERHEAD));
    CHECK(pktsize_crosses(10152 + PKTSIZE_OVERHEAD));
    CHECK(pktsize_tail_bytes(10213) == 0);
    CHECK(pktsize_tail_bytes(10300) == 87);
    CHECK(pktsize_tail_bytes(20426) == 10213);
    CHECK(pktsize_tail_bytes(20427) == 1);
}
