// Byte Cap shadow (VIDEO > Byte Cap, KA_CMD_BYTE_CAP, run 68):
// log-only measurement of a queue-aware per-picture byte cap
// (round12/tail-levers.md section 2, shadow stage). Pure logic
// the host tests can drive; video.c/stats.c own the threads and
// counters. SHADOW changes no bitrate, no send order and no
// header byte - no scale is applied anywhere, and profiles above
// SHADOW do not exist in this build (the air clamps them to
// SHADOW, so a ground that offers actuation early cannot
// actuate). Actuation, if the shadow gate passes, is one scale
// inside radio_tgt_bitrate() shared with Predictive MCS stage
// P2 - never a direct set_venc_bitrate cut, which the read
// thread's target loop would fight.
//
// The question the shadow answers: at strip 0's ring-put, what
// scale would a cap computed from the queue state then (eff-age:
// ring head age + chip age-equivalent, the Ring Cap terms) have
// asked for, and what did that picture then realise (its bytes,
// strip 0's queue time, whether Ring Cap stale-dropped it
// anyway)? The candidate family is a grid, not a picked
// threshold - knee {2,4,6} ms x floor {500,700} permille, scale
// 1000 at or under the knee, linear to the floor at 12 ms - so
// the flight data picks the rule instead of taste (the predict
// shadow pattern). The headline cell knee 4 / floor 700 carries
// the bound-picture bytes/queue samples in the 5 s line.
#pragma once
#include <stdint.h>

#define BYTECAP_OFF    0
#define BYTECAP_SOFT   1   // quality floor: max 30% cut, bounded spill
#define BYTECAP_HARD   2   // no quality floor: cap wins over quality
#define BYTECAP_SHADOW 1   // legacy alias: stored SHADOW migrates to SOFT
#define BYTECAP_CELLS  6   // knee {2,4,6} ms x floor {500,700}
#define BYTECAP_HEADLINE 3 // knee 4 ms, floor 700 (cell order below)

static inline int bytecap_clamp(int profile) {
    return profile <= 0 ? BYTECAP_OFF
         : profile >= 2 ? BYTECAP_HARD : BYTECAP_SOFT;
}
// Run102 two mechanisms (Alex): (1) average bitrate held at
// half current link capacity (radio_tgt_bitrate), (2) peak
// cap near full frame capacity: picture cap = 90% of frame
// capacity bytes (throughput/fps), row-proportional per strip
// by construction of the picture total. Predictive: last
// picture's margin to cap scales next picture's target.
// SOFT floor 700 permille = quality floor, bounded spill.
// HARD floor 250 = no quality floor; prediction error may
// still spill, counted loud, never claimed literal.
static inline int bytecap_frame_cap_bytes(int capacity_kbps, int fps) {
    if (capacity_kbps <= 0 || fps <= 0) return 0;
    return (int)((int64_t)capacity_kbps * 125 / fps * 9 / 10);
}
static inline int bytecap_peak_scale(int last_bytes, int cap_bytes,
                                     int profile) {
    if (profile == BYTECAP_OFF || cap_bytes <= 0 ||
        last_bytes <= cap_bytes) return 1000;
    int scale = (int)((int64_t)cap_bytes * 1000 / last_bytes);
    const int floor = profile == BYTECAP_HARD ? 250 : 700;
    return scale < floor ? floor : scale;
}

// Cell order: knee-major, floor minor -
//   0: 2/500  1: 2/700  2: 4/500  3: 4/700  4: 6/500  5: 6/700
static inline int bytecap_knee_ms(int cell) {
    static const int knee[3] = {2, 4, 6};
    return cell >= 0 && cell < BYTECAP_CELLS ? knee[cell / 2] : 4;
}
static inline int bytecap_floor(int cell) {
    return cell >= 0 && cell < BYTECAP_CELLS ? (cell % 2 ? 700 : 500) : 700;
}

// The would-be scale, permille: 1000 while eff-age is at or
// under the knee, linear down to the floor at 12 ms, the floor
// past it. eff_age_us < 0 (no fresh chip sample) is unknown,
// never empty: it reads 1000 here and the caller counts the
// sample invalid instead of evaluating a bind on it.
static inline int bytecap_scale_us(int64_t eff_age_us, int cell) {
    if (eff_age_us < 0) return 1000;
    const int64_t knee = (int64_t)bytecap_knee_ms(cell) * 1000;
    const int floor = bytecap_floor(cell);
    if (eff_age_us <= knee) return 1000;
    if (eff_age_us >= 12000) return floor;
    return 1000 - (int)((1000 - floor) * (eff_age_us - knee) / (12000 - knee));
}

// A bind is a scale under 1000: the cap would have asked for
// fewer bytes than the target already allows.
static inline int bytecap_binds(int scale_permille) {
    return scale_permille < 1000;
}
