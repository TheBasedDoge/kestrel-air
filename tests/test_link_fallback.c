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

    // F3 cross-lane restore race, Ring Cap timeline: manual 4 ms,
    // Link Fallback takes the cap at 8 ms, then the slow lane's
    // manual store (0, off) races the urgent restore. Under the
    // ownership mutex only the two serial orders exist, and both
    // end at the newest manual value, unowned. (Unserialised, the
    // interleaving store-sees-owned / restore-reads-old-manual
    // ended at 4 ms with manual 0 - the new value lost.)
    lf_own_state ring = { 0, 0, 0 };
    CHECK(!lf_own_manual_store(&ring, 4) && ring.effective == 4);
    lf_own_take(&ring, 8);
    CHECK(ring.owned && ring.effective == 8 && ring.manual == 4);
    // Order A: slow manual store first (stored only), then restore.
    lf_own_state a = ring;
    CHECK(lf_own_manual_store(&a, 0) && a.effective == 8);
    CHECK(lf_own_restore(&a) == 0 && !a.owned && a.effective == 0);
    // Order B: urgent restore first, then slow manual store applies.
    lf_own_state b = ring;
    CHECK(lf_own_restore(&b) == 4 && b.effective == 4);
    CHECK(!lf_own_manual_store(&b, 0) && b.effective == 0);
    // Manual-then-take: the store applies, the take overrides it,
    // restore brings the stored manual back.
    lf_own_state c = { 0, 0, 0 };
    CHECK(!lf_own_manual_store(&c, 4) && c.effective == 4);
    lf_own_take(&c, 8);
    CHECK(c.effective == 8 && lf_own_restore(&c) == 4);

    // F3 cross-lane restore race, Link Profile timeline: manual
    // BALANCED (1), Link Fallback takes LOW LATENCY (0), slow
    // manual QUALITY (2) races the urgent restore - both serial
    // orders end at 2, unowned.
    lf_own_state lp = { 0, 1, 1 };
    lf_own_take(&lp, 0);
    CHECK(lp.owned && lp.effective == 0 && lp.manual == 1);
    lf_own_state d = lp;
    CHECK(lf_own_manual_store(&d, 2) && d.effective == 0);
    CHECK(lf_own_restore(&d) == 2 && !d.owned && d.effective == 2);
    lf_own_state e = lp;
    CHECK(lf_own_restore(&e) == 1 && e.effective == 1);
    CHECK(!lf_own_manual_store(&e, 2) && e.effective == 2);
    // Re-take (rung change / fail-safe) keeps the newest manual.
    lf_own_take(&d, 0);
    CHECK(d.effective == 0 && d.manual == 2);
    CHECK(lf_own_restore(&d) == 2);

    // Stale-rung race timeline (run114 verifier round2): the
    // fail-safe poll publishes R2 under the ownership mutex,
    // drops it, and stalls before its radio apply; rx publishes
    // R0 and applies it (resend want = R0's cap 2/off 4); the
    // poll's stale R2 apply then reaches radio.c. The old
    // sign-only guard (apply unless off) let it land R2's cap
    // 4/off 2 under a published R0, and the 1 Hz refresh
    // (changed == false) never re-applied. Identity check:
    // caller R2 != published R0, so the stale apply stores
    // nothing and the want stays R0's.
    int published = 2;                       // poll published R2
    const int poll_caller = 2;               // ...and stalls
    published = 0;                           // rx publishes R0
    int rtx_want_cap = -2, rtx_want_off = 0;
    if (lf_radio_rung_current(0, published)) {   // rx R0 apply lands
        rtx_want_cap = link_fallback_rungs[0].retx_cap_frames;
        rtx_want_off = link_fallback_rungs[0].retx_off_frames;
    }
    CHECK(rtx_want_cap == 2 && rtx_want_off == 4);
    if (lf_radio_rung_current(poll_caller, published)) {  // stale R2
        rtx_want_cap = link_fallback_rungs[2].retx_cap_frames;
        rtx_want_off = link_fallback_rungs[2].retx_off_frames;
    }
    CHECK(rtx_want_cap == 2 && rtx_want_off == 4);   // unchanged
    // Identity matrix: only the published rung applies; off and
    // out-of-range callers never do.
    CHECK(lf_radio_rung_current(0, 0) && lf_radio_rung_current(2, 2));
    CHECK(!lf_radio_rung_current(2, 0) && !lf_radio_rung_current(0, 2));
    CHECK(!lf_radio_rung_current(1, -1) && !lf_radio_rung_current(-1, -1));
    CHECK(!lf_radio_rung_current(3, 3));
    // Refresh self-healing: suppose a divergence did slip in
    // (want at R2's cap under published R0, applied likewise).
    // The 1 Hz R0 refresh re-applies: identity passes, the want
    // store changes, so a try is owed and the want heals to
    // R0's. In the steady state (want == applied, unchanged) no
    // try is owed - the refresh is compares only.
    rtx_want_cap = 4;
    rtx_want_off = 2;
    const int want_changed = rtx_want_cap !=
            link_fallback_rungs[published].retx_cap_frames ||
        rtx_want_off != link_fallback_rungs[published].retx_off_frames;
    CHECK(want_changed && lf_radio_rung_current(published, published));
    if (lf_radio_rung_current(published, published)) {
        rtx_want_cap = link_fallback_rungs[published].retx_cap_frames;
        rtx_want_off = link_fallback_rungs[published].retx_off_frames;
    }
    CHECK(rtx_want_cap == 2 && rtx_want_off == 4);
    CHECK(lf_radio_try_owed(want_changed, rtx_want_cap, 4, 0));
    CHECK(!lf_radio_try_owed(0, 2, 2, 0));        // steady refresh
    CHECK(lf_radio_try_owed(0, 2, 4, 0));         // want != applied
    CHECK(lf_radio_try_owed(0, 2, 4, LF_RADIO_TRY_MAX - 1));
    CHECK(!lf_radio_try_owed(0, 2, 4, LF_RADIO_TRY_MAX));  // give-up holds
    CHECK(lf_radio_try_owed(1, 2, 2, LF_RADIO_TRY_MAX));   // new want tries

    // Stale-restore mirror timeline: restore publishes off and
    // stalls before its radio apply; a fresh R1 session
    // publishes and applies; the stalled off apply must not
    // tear the session's profile down. A genuine off (off still
    // published) applies.
    published = -1;                          // restore published off
    published = 1;                           // fresh R1 session
    CHECK(!lf_radio_off_current(published)); // stale off: skipped
    published = -1;                          // genuine off
    CHECK(lf_radio_off_current(published));
    CHECK(!lf_radio_off_current(0) && !lf_radio_off_current(2));
}
