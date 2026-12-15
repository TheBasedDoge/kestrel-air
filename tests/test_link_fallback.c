// Link Fallback rung table, share derating and air-local guard
// (src/video/link_fallback.h).
#include "check.h"
#include "video/link_fallback.h"

void test_link_fallback(void) {
    // Table is the design's R0-R2.
    CHECK(link_fallback_rungs[0].share_permille == 500 && link_fallback_rungs[0].retx_cap_frames == 2 &&
          link_fallback_rungs[0].retx_off_frames == 4 && !link_fallback_rungs[0].focus_qp);
    CHECK(link_fallback_rungs[1].share_permille == 420 && link_fallback_rungs[1].retx_cap_frames == 3 &&
          link_fallback_rungs[1].focus_qp);
    CHECK(link_fallback_rungs[2].share_permille == 360 && link_fallback_rungs[2].retx_cap_frames == 4 &&
          link_fallback_rungs[2].retx_off_frames == 2 && link_fallback_rungs[2].focus_qp);
    CHECK(link_fallback_rungs[0].ring_cap_ms == 8 && link_fallback_rungs[2].ring_cap_ms == 8);
    // Share never raises above today at low MCS.
    CHECK(link_fallback_share_permille(0, 8, 1000) == 500);
    CHECK(link_fallback_share_permille(0, -1, 1000) == 410);
    CHECK(link_fallback_share_permille(0, -2, 1000) == 287);
    CHECK(link_fallback_share_permille(2, -2, 1000) == 287);
    CHECK(link_fallback_share_permille(1, 0, 1000) == 420);
    // Trim applies, floored at 700.
    CHECK(link_fallback_share_permille(0, 8, 700) == 350);
    CHECK(link_fallback_share_permille(0, 8, 100) == 350);
    CHECK(link_fallback_share_permille(0, 8, 5000) == 500);
    CHECK(link_fallback_share_permille(-1, 8, 1000) == 0);
    // Guard: pressure steps down at most once per 500 ms to 700,
    // clean recovers slowly, never above 1000.
    link_fallback_guard g = {0, 0};
    CHECK(link_fallback_guard_eval(&g, 20000, 0, 0, 0, 1000) == 900);
    CHECK(link_fallback_guard_eval(&g, 20000, 0, 0, 0, 1100) == 900);   // rate limit
    CHECK(link_fallback_guard_eval(&g, 20000, 0, 0, 0, 1500) == 800);
    CHECK(link_fallback_guard_eval(&g, 0, 12, 0, 0, 2000) == 700);
    CHECK(link_fallback_guard_eval(&g, 0, 12, 0, 0, 2500) == 700);      // floor
    CHECK(link_fallback_guard_eval(&g, 1000, 1, 0, 0, 3000) == 750);    // recovery
    CHECK(link_fallback_guard_eval(&g, 1000, 1, 1, 0, 3500) == 750);    // busy holds
    CHECK(link_fallback_guard_eval(&g, 1000, 1, 1, 1, 4000) == 700); // busy+flag: pressure (700 floor via step)
    link_fallback_guard g2 = {1000, 0};
    CHECK(link_fallback_guard_eval(&g2, 1000, 1, 0, 0, 1000) == 1000);  // clean, no raise

    // Bitrate Share A/B (run 44): 0 is CURRENT (no override),
    // menu shares pass at high MCS, and the cap at today's
    // share means it never raises the target at low MCS.
    CHECK(bitrate_share_permille(0, 8) == 0);
    CHECK(bitrate_share_permille(-5, 8) == 0);
    CHECK(bitrate_share_permille(500, 8) == 500);
    CHECK(bitrate_share_permille(420, 0) == 420);
    CHECK(bitrate_share_permille(360, 8) == 360);
    CHECK(bitrate_share_permille(500, -1) == 410);
    CHECK(bitrate_share_permille(500, -2) == 287);
    CHECK(bitrate_share_permille(1000, 8) == 574);

    // Guard trim carry (run 37): up-steps keep learned trim,
    // down-steps / fresh entry reset, carried trim clamps.
    CHECK(link_fallback_guard_carry_trim(2, 1, 750) == 750);
    CHECK(link_fallback_guard_carry_trim(1, 0, 700) == 700);
    CHECK(link_fallback_guard_carry_trim(2, 0, 800) == 800);
    CHECK(link_fallback_guard_carry_trim(0, 1, 750) == 1000);
    CHECK(link_fallback_guard_carry_trim(1, 2, 750) == 1000);
    CHECK(link_fallback_guard_carry_trim(-1, 2, 750) == 1000);
    CHECK(link_fallback_guard_carry_trim(2, 1, 100) == 700);
    CHECK(link_fallback_guard_carry_trim(2, 1, 5000) == 1000);

    // Effective resend cap (run 48 logging): Link Fallback override wins,
    // LOW LATENCY caps 2/off 4, BALANCED/QUALITY uncapped,
    // profile not applied yet is unknown, not a guessed cap.
    int off = -9;
    CHECK(retx_effective_cap(0, -2, 0, &off) == 2 && off == 4);
    CHECK(retx_effective_cap(1, -1, 0, &off) == -1 && off == 0);
    CHECK(retx_effective_cap(2, -2, 0, &off) == -1 && off == 0);
    CHECK(retx_effective_cap(1, 3, 4, &off) == 3 && off == 4);
    CHECK(retx_effective_cap(0, 4, 2, &off) == 4 && off == 2);
    CHECK(retx_effective_cap(-1, -2, 0, &off) == -2 && off == 0);
    CHECK(retx_effective_cap(-1, 2, 4, &off) == 2 && off == 4);
}
