// Link Fallback (VIDEO > Link Fallback, KA_CMD_LINK_FALLBACK): the rung table, the
// share math and the air-local guard as pure logic the host tests can
// drive (tests/test_link_fallback.c), like video/ringcap.h. video.c owns the
// state and threads; radio.c owns the profile/retx requests.
//
// Rungs (design steps 1-2; R3/R4 later): R0 Full share 50% resend
// cap 2/off 4, R1 Cruise 42% cap 3/off 4 focus QP, R2 Weak 36%
// cap 4/off 2 focus QP (MCS/width caps are ground-led). Ring Cap
// 8 ms at every rung. Partial-picture concealment is design step 3
// and is NOT here.
#pragma once
#include <stdint.h>

typedef struct {
    int share_permille;   // of the MCS-table throughput
    int retx_cap_frames;
    int retx_off_frames;
    int focus_qp;
    int ring_cap_ms;
} link_fallback_rung_t;
static const link_fallback_rung_t link_fallback_rungs[3] = {
    {500, 2, 4, 0, 8},   // R0 Full
    {420, 3, 4, 1, 8},   // R1 Cruise
    {360, 4, 2, 1, 8},   // R2 Weak
};

// Today's share (strategy 0) as permille, the ceiling Link Fallback never
// raises above: MCS -2 35% x82, -1 50% x82, >=0 70% x82.
static inline int link_fallback_base_permille(int mcs) {
    return mcs <= -2 ? 287 : mcs == -1 ? 410 : 574;
}

// The rung's share at this MCS, guard trim applied (permille of the
// rung share, floor 700): never above today's share at low MCS,
// never above the rung. Max Bitrate and the 40 Mbps ceiling are
// applied by the caller after, unchanged.
static inline int link_fallback_share_permille(int rung, int mcs, int trim_permille) {
    if (rung < 0 || rung > 2) return 0;
    int share = link_fallback_rungs[rung].share_permille;
    const int base = link_fallback_base_permille(mcs);
    if (share > base) share = base;
    if (trim_permille < 700) trim_permille = 700;
    if (trim_permille > 1000) trim_permille = 1000;
    return share * trim_permille / 1000;
}

// Bitrate Share A/B (run 44, VIDEO > Bitrate Share,
// KA_CMD_BITRATE_SHARE): a flat share of throughput for the
// bench A/B the round9 bitrate audit asked for, without the
// rest of a Link Fallback rung (no resend cap, Ring Cap or focus QP).
// 0 is CURRENT - today's strategy table, x82 and fps
// coefficient exactly. A requested permille (menu 500/420/
// 360, the R0/R1/R2 shares) bypasses strategy/x82/fps_coef
// like a rung, but is capped at today's share at this MCS,
// so it can only ever lower the target, never raise it at
// low MCS where flat 50% would exceed 35%x82. Link Fallback rungs
// win while active; Max Bitrate and the 40 Mbps ceiling
// still bind after, in the caller.
static inline int bitrate_share_permille(int requested, int mcs) {
    if (requested <= 0) return 0;
    const int base = link_fallback_base_permille(mcs);
    return requested < base ? requested : base;
}

// The resend cap actually in force on the air radio (run 48
// logging): a Link Fallback override (>= 0) wins; cleared (-1) or never
// sent (-2) leaves the Link Profile's - LOW LATENCY (0) caps at
// 2 frames/off 4, BALANCED/QUALITY are uncapped (-1: stock's
// retx_count watchdog). Profile unknown (-1, nothing applied
// yet) is -2, not a guessed cap. *off gets the off-frames.
static inline int retx_effective_cap(int profile, int override_cap,
                                     int override_off, int *off) {
    if (override_cap >= 0) { *off = override_off; return override_cap; }
    if (profile == 0) { *off = 4; return 2; }
    *off = 0;
    return profile < 0 ? -2 : -1;
}

// Manual-vs-Link-Fallback ownership (F3), one instance per owned
// actuator: Ring Cap (video.c, manual ms vs the rung's 8 ms) and
// Link Profile (radio.c, manual profile vs LOW LATENCY 0). The
// manual store+ownership check (slow lane) races the urgent
// restore/take (rx lane, link-loss event, fail-safe poll): without
// serialisation both sides can read the other's old value (slow
// stores manual=new, sees owned, stores only; restore clears
// owned, reads manual=old, applies old - the new manual value is
// lost until re-sent, and symmetrically a manual apply can land
// after a take). Every transition below therefore runs under the
// one ownership mutex (video.c link_fallback_own_lock, declared
// in video/video.h), which is held only for these stores and the
// cheap effective-value publish - never across an ioctl, printf
// or roi_update, and never in the video packet-build path (the
// read thread takes it only on a fail-safe transition, not per
// slice). Under the mutex the race collapses to the two serial
// orders, both ending at the newest manual value once restored;
// tests/test_link_fallback.c drives both orders.
typedef struct {
    int owned;      // Link Fallback owns the actuator
    int manual;     // the pilot's stored value, restored on off
    int effective;  // what the actuator is asked to run now
} lf_own_state;

// Slow-lane manual store: always records the manual value; it
// becomes effective only while Link Fallback does not own it.
// Returns owned (1 = stored only, restore will apply it).
static inline int lf_own_manual_store(lf_own_state *s, int manual) {
    s->manual = manual;
    if (!s->owned) s->effective = manual;
    return s->owned;
}

// Link Fallback takes (or re-takes, rung change / fail-safe) the
// actuator at its own value; the manual value is untouched.
static inline void lf_own_take(lf_own_state *s, int owned_value) {
    s->owned = 1;
    s->effective = owned_value;
}

// Link Fallback off / link loss: the stored manual value - the
// newest one, whichever side of the restore it was stored -
// becomes effective again. Returns it.
static inline int lf_own_restore(lf_own_state *s) {
    s->owned = 0;
    s->effective = s->manual;
    return s->effective;
}

// Stale-apply identity (run114 verifier round2): the rung is
// published under the ownership mutex (video.c set / fail-safe
// poll / restore), the mutex is dropped, and only then does the
// publisher call radio.c to apply the profile/resend wants - so
// a publisher can stall between publish and apply while another
// thread publishes and applies a newer rung. Timeline: the
// fail-safe poll publishes R2 and stalls, rx publishes and
// applies R0, then the poll's stale R2 apply lands its resend
// cap while the published rung is R0, and the 1 Hz R0 refresh
// (changed == false) never re-applied - retx stayed at R2's cap
// under an R0 share/ring/focus indefinitely. The old guard was
// sign-only (apply unless restored to off), which that timeline
// passes. Now the radio apply runs only if the caller's rung is
// still the published rung, checked under the same mutex the
// publish took, so publish and check are serial. Identity is
// enough (no generation counter): the radio wants are a pure
// function of the rung (LOW LATENCY + the rung's resend cap,
// manual untouched), so a stale caller whose rung was since
// re-published would store identical wants, deduped to no-ops.
// The restore path mirrors it: an off apply runs only while off
// is still published, so a stalled restore cannot tear down a
// fresh rung session's profile.
static inline int lf_radio_rung_current(int caller_rung,
                                        int published_rung) {
    return caller_rung >= 0 && caller_rung <= 2 &&
           caller_rung == published_rung;
}
static inline int lf_radio_off_current(int published_rung) {
    return published_rung < 0;
}

// Refresh self-healing: the 1 Hz rung refresh re-applies the
// radio wants (video.c), deduped on want in radio.c, so the
// steady state costs a mutex and compares - no ioctl, no log.
// A try (the ioctl) is owed when the want just changed, or when
// want != applied and the bounded retry budget remains; past
// the budget the give-up stands, so a refusing radio is not
// retried at 1 Hz on the rx thread forever (the timer thread's
// 2 s retry shares the same budget).
#define LF_RADIO_TRY_MAX 10
static inline int lf_radio_try_owed(int want_changed, int want,
                                    int applied, int tries) {
    return want_changed ||
           (want != applied && tries < LF_RADIO_TRY_MAX);
}

// Air-local guard: reacts to queue pressure the ground's 100 ms
// score cannot see yet (retx-busy + ring head age/depth), trimming
// the share in steps. Rate-limited (one step per 500 ms: every trim
// retriggers the encoder's 0.7x drop, so steps must be sparse),
// floor 700 permille, slow recovery. Never raises above the rung.
typedef struct {
    int trim_permille;      // 700..1000
    uint64_t last_step_ms;
} link_fallback_guard;

static inline int link_fallback_guard_eval(link_fallback_guard *g, int64_t head_age_us, int depth,
                                  int retx_busy, int retx_flag_fresh,
                                  uint64_t now_ms) {
    if (!g->trim_permille) g->trim_permille = 1000;
    const int pressure = head_age_us > 8000 || depth >= 8 ||
                         retx_busy >= 2 || (retx_busy >= 1 && retx_flag_fresh);
    if (now_ms - g->last_step_ms < 500) return g->trim_permille;
    if (pressure && g->trim_permille > 700) {
        g->trim_permille -= 100;
        if (g->trim_permille < 700) g->trim_permille = 700;
        g->last_step_ms = now_ms;
    } else if (!pressure && g->trim_permille < 1000 &&
               head_age_us < 4000 && depth < 4 && !retx_busy) {
        g->trim_permille += 50;
        if (g->trim_permille > 1000) g->trim_permille = 1000;
        g->last_step_ms = now_ms;
    }
    return g->trim_permille;
}

// Guard trim across a rung change (run 37): an up-step keeps the
// learned trim - resetting it forgot queue pressure the guard had
// just measured and jumped share the full rung step into it;
// recovery rides the existing +50/500 ms path. Down-steps and
// fresh entry reset (share drops anyway / nothing learned).
static inline int link_fallback_guard_carry_trim(int old_rung, int new_rung,
                                        int trim_permille) {
    if (old_rung >= 0 && new_rung >= 0 && new_rung < old_rung)
        return trim_permille < 700 ? 700 : trim_permille > 1000 ? 1000
                                                                 : trim_permille;
    return 1000;
}
