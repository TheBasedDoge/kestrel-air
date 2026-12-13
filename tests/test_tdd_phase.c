#include "check.h"
#include "video/tdd_phase.h"

#include <math.h>

void test_tdd_phase(void) {
    // Mode-2 40 MHz grid: period 3250.56, window 1600.
    const double T = 3250.56, vlen = 1600, phi = 2000;  // open at 400
    // Ready at window-open: phase 0, in window, bucket 0.
    CHECK(fabs(tdd_phase_open_us(400, T, phi, vlen)) < 0.01);
    CHECK(tdd_in_window(0, vlen) && tdd_bucket(0, T) == 0);
    // Ready at window end: phase = vlen, gap starts.
    CHECK(fabs(tdd_phase_open_us(2000, T, phi, vlen) - 1600) < 0.01);
    CHECK(!tdd_in_window(1600, vlen));
    // Just before open wraps to just under T, last bucket.
    double p = tdd_phase_open_us(399, T, phi, vlen);
    CHECK(p > T - 2 && p < T && tdd_bucket(p, T) == 7 && tdd_hist16(p, T) == 15);
    // Many periods later, same phase.
    CHECK(fabs(tdd_phase_open_us(400 + 325056, T, phi, vlen)) < 0.01);
    // Unknown frame: -1, no bucket.
    CHECK(tdd_phase_open_us(400, 0, phi, vlen) == -1);
    CHECK(tdd_phase_open_us(400, T, phi, 0) == -1);
    CHECK(tdd_phase_open_us(400, T, phi, T + 1) == -1);
    CHECK(tdd_bucket(-1, T) == -1 && tdd_bucket(T, T) == -1);
    CHECK(tdd_hist16(T / 2, T) == 8);

    // Kill readout: each criterion alone and together.
    CHECK(tdd_kill_mask(830, 100, 100, 0.13, 200, 800, 1600) == 0);
    CHECK(tdd_kill_mask(299, 100, 100, 0.13, 200, 800, 1600) == TDD_KILL_GAP);
    CHECK(tdd_kill_mask(300, 100, 100, 0.13, 200, 800, 1600) == 0);
    CHECK(tdd_kill_mask(830, 100, 100, 0.26, 200, 800, 1600) == TDD_KILL_CLUSTER);
    CHECK(tdd_kill_mask(830, 100, 100, 0.26, 99, 800, 1600) == 0);
    CHECK(tdd_kill_mask(830, 100, 100, 0.13, 200, 1601, 1600) == TDD_KILL_CHIP);
    // Unknowns fire nothing.
    CHECK(tdd_kill_mask(-1, 0, 100, -1, 0, -1, 1600) == 0);
    CHECK(tdd_kill_mask(0, 0, 0, 1.0, 200, 800, 1600) == TDD_KILL_CLUSTER);
}
