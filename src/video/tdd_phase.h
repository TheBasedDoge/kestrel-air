/* TDD phase-bucket math (run 64, round11/tdd-retune-build.md
 * section 5): where in the TDD frame a strip left the encoder,
 * relative to the video window opening, so queue+write can be
 * read by phase before anyone builds the frame/5 retune.
 * Pure, host-tested (tests/test_tdd_phase.c). Log-only: no
 * control consumes this, no setting, no sky command. */
#pragma once
#include <math.h>
#include <stdint.h>

#define TDD_BUCKETS 8    /* per strip, over one frame period */
#define TDD_HIST16 16    /* strip 0/3 phase histogram */

/* Phase of radio-clock ap_us relative to window-open, us in
 * [0, period): the window opens vlen before its end phi
 * (frameclock_frame's phase), so open = phi - vlen. -1 where
 * the frame is not known (period/vlen <= 0, vlen > period). */
static inline double tdd_phase_open_us(uint64_t ap_us, double period_us,
                                       double phi_us, double vlen_us) {
    if (period_us <= 0 || vlen_us <= 0 || vlen_us > period_us) return -1;
    double p = fmod((double)ap_us - (phi_us - vlen_us), period_us);
    if (p < 0) p += period_us;
    return p;
}

/* Bucket 0..TDD_BUCKETS-1 of a phase in [0, period); -1 bad. */
static inline int tdd_bucket(double phase_us, double period_us) {
    if (phase_us < 0 || period_us <= 0 || phase_us >= period_us) return -1;
    int b = (int)(phase_us * TDD_BUCKETS / period_us);
    return b < TDD_BUCKETS ? b : TDD_BUCKETS - 1;
}

static inline int tdd_hist16(double phase_us, double period_us) {
    if (phase_us < 0 || period_us <= 0 || phase_us >= period_us) return -1;
    int b = (int)(phase_us * TDD_HIST16 / period_us);
    return b < TDD_HIST16 ? b : TDD_HIST16 - 1;
}

/* Ready inside the video window (phase < vlen) vs in the gap
 * before it opens. The retune model's excess lives in the
 * gap: ready there, the strip waits for window-open. */
static inline int tdd_in_window(double phase_us, double vlen_us) {
    return phase_us >= 0 && vlen_us > 0 && phase_us < vlen_us;
}

/* Kill-criteria readout (tdd-retune-build.md section 6),
 * judged on one 5 s window - the bench aggregates packs:
 *  - gap_minus_win_us: strip 0 in-gap minus in-window mean
 *    queue+write; < 300 us kills (backlog/airtime, not
 *    phase, dominates). -1: a side had no samples.
 *  - clustered: strip 0's largest bucket share > 25% (2x
 *    uniform over 8) with n >= 100 - something already
 *    locks phase; find it before retuning.
 *  - chip_age_p50_us > one window (vlen, ~1600 us at
 *    40 MHz mode 2) kills: enqueue phase is decoupled
 *    from air phase. -1: no chip sample.
 * Returns a bitmask of kills that fired; inputs that are
 * unknown fire nothing and are named in the log line. */
#define TDD_KILL_GAP     1
#define TDD_KILL_CLUSTER 2
#define TDD_KILL_CHIP    4
static inline int tdd_kill_mask(double gap_minus_win_us, int gap_n, int win_n,
                                double max_bucket_share, int strip0_n,
                                double chip_age_p50_us, double vlen_us) {
    int m = 0;
    if (gap_n > 0 && win_n > 0 && gap_minus_win_us < 300.0) m |= TDD_KILL_GAP;
    if (strip0_n >= 100 && max_bucket_share > 0.25) m |= TDD_KILL_CLUSTER;
    if (chip_age_p50_us >= 0 && vlen_us > 0 && chip_age_p50_us > vlen_us)
        m |= TDD_KILL_CHIP;
    return m;
}
