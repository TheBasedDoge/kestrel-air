// Byte Cap (VIDEO > Byte Cap, KA_CMD_BYTE_CAP): SOFT/HARD
// actuate (run102): average bitrate held at half link capacity
// plus a peak per-picture byte cap whose earned scale prices
// the next picture inside radio_tgt_bitrate() - never a direct
// set_venc_bitrate cut, which the read thread's target loop
// would fight. Legacy stored SHADOW=1 is now SOFT (both-flash
// pairing; capability token "bytecap" unchanged); garbage
// coerces to OFF, never HARD. Pure logic the host tests can
// drive; video.c/stats.c own the threads and counters.
//
// The knee/floor grid below is the old shadow family, kept as
// counterfactual evidence only: at strip 0's ring-put, what
// scale would a queue-priced cap (eff-age: ring head age +
// chip age-equivalent, the Ring Cap terms) have asked for, and
// what did that picture then realise (its bytes, strip 0's
// queue time, whether Ring Cap stale-dropped it anyway)?
// Knee {2,4,6} ms x floor {500,700} permille, scale 1000 at or
// under the knee, linear to the floor at 12 ms. The headline
// cell knee 4 / floor 700 carries the bound-picture
// bytes/queue samples in the 5 s line. The grid actuates
// nothing; SOFT/HARD actuation is the peak scale below.
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "setting_domains_air.h"  // generated domain (gnd descriptor)

#define BYTECAP_OFF    0
#define BYTECAP_SOFT   1   // quality floor: max 30% cut, bounded spill
#define BYTECAP_HARD   2   // no quality floor: cap wins over quality
#define BYTECAP_SHADOW 1   // legacy alias: stored SHADOW migrates to SOFT
#define BYTECAP_CELLS  6   // knee {2,4,6} ms x floor {500,700}
#define BYTECAP_HEADLINE 3 // knee 4 ms, floor 700 (cell order below)

_Static_assert(BYTECAP_OFF == 0 && BYTECAP_SOFT == 1 && BYTECAP_HARD == 2 &&
               KA_SETTING_BYTE_CAP_COUNT == 3 &&
               KA_SETTING_BYTE_CAP_DEFAULT == BYTECAP_OFF &&
               KA_SETTING_BYTE_CAP_SKY_CMD == 0x5e,
               "bytecap defines drifted from generated domain");
static inline int bytecap_clamp(int profile) {
    // Identity-or-0 (run103 adversarial): out-of-domain garbage
    // normalizes to OFF, never HARD. Domain from the generated
    // header (single source: gnd setting_descriptors.hpp).
    return ka_setting_byte_cap_coerce(profile);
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
static inline const char *bytecap_mode_name(int profile) {
    profile = bytecap_clamp(profile);
    return profile == BYTECAP_HARD ? "HARD"
         : profile == BYTECAP_SOFT ? "SOFT" : "OFF";
}
// Peak-scale quality floor, permille (OFF: no cut, 1000).
static inline int bytecap_peak_floor(int profile) {
    profile = bytecap_clamp(profile);
    return profile == BYTECAP_HARD ? 250
         : profile == BYTECAP_SOFT ? 700 : 1000;
}
static inline int bytecap_peak_scale(int last_bytes, int cap_bytes,
                                     int profile) {
    if (profile == BYTECAP_OFF || cap_bytes <= 0 ||
        last_bytes <= cap_bytes) return 1000;
    int scale = (int)((int64_t)cap_bytes * 1000 / last_bytes);
    const int floor = bytecap_peak_floor(profile);
    return scale < floor ? floor : scale;
}
// A floor hit: the picture spilled and the scale it earned sits
// at the profile floor (the floor, not the cap ratio, priced
// the next picture). OFF never hits: its scale is 1000 by fiat.
static inline int bytecap_floor_hit(int pic_bytes, int cap_bytes,
                                    int profile, int scale_permille) {
    return bytecap_clamp(profile) != BYTECAP_OFF && cap_bytes > 0 &&
           pic_bytes > cap_bytes &&
           scale_permille == bytecap_peak_floor(profile);
}

// ---- picture-byte accumulator (L14 carry) ------------------
// Whole-picture bytes summed slice by slice; at frame_end the
// total earns the next picture's peak scale. The boundary
// signal is the picture id the caller passes (video.c: f.pts -
// every strip/slice of a picture shares it, the next picture's
// is strictly greater; seq/strip_idx cannot serve, both derive
// from slice_idx, which only resets on frame_end). If a slice
// of a new picture arrives while the previous never saw
// frame_end, the partial total is dropped and counted
// (carry_drops) instead of inflating the new picture's
// bytes/spill/scale. A constant id (pts stuck at 0) never
// fires the boundary: behaviour degrades to the old carry,
// never a false drop. Complete pictures are byte-identical to
// the old bare counter. Reset (profile change, venc recreate)
// discards any partial and clears the earned scale to 1000 -
// a stale scale must not price a fresh channel/profile - but
// keeps carry_drops, the cumulative evidence. No expiry timer:
// the scale is re-earned at the next frame_end.
typedef struct {
    uint64_t pic_id;      // id of the open picture (open != 0)
    int open;             // slices seen, frame_end not yet
    uint32_t bytes;       // open picture's bytes so far
    int scale_permille;   // scale earned by the last finished pic
    unsigned carry_drops; // partials dropped at a boundary
} bytecap_accum;
static inline void bytecap_accum_init(bytecap_accum *a) {
    memset(a, 0, sizeof(*a));
    a->scale_permille = 1000;
}
static inline void bytecap_accum_reset(bytecap_accum *a) {
    a->pic_id = 0;
    a->open = 0;
    a->bytes = 0;
    a->scale_permille = 1000;
}
// Add one slice's bytes; returns 1 iff a carry-drop happened
// (previous picture abandoned at this boundary).
static inline int bytecap_accum_add(bytecap_accum *a, uint64_t pic_id,
                                    uint32_t nbytes) {
    int carry = 0;
    if (a->open && pic_id != a->pic_id) {
        a->bytes = 0;
        a->carry_drops++;
        carry = 1;
    }
    a->open = 1;
    a->pic_id = pic_id;
    a->bytes += nbytes;
    return carry;
}
// frame_end: close the picture, earn its scale, return its
// total bytes. The earned scale is a->scale_permille.
static inline int bytecap_accum_finish(bytecap_accum *a, int cap_bytes,
                                       int profile) {
    const int total = (int)a->bytes;
    a->scale_permille = bytecap_peak_scale(total, cap_bytes, profile);
    a->open = 0;
    a->bytes = 0;
    a->pic_id = 0;
    return total;
}
static inline unsigned bytecap_accum_carry_drops(const bytecap_accum *a) {
    return a->carry_drops;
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

// ---- 5 s effectiveness window (instrumentation only) -------
// One window of whole pictures, reset by the stats print (and
// on a profile change, so an A/B switch never mixes modes in
// one line; the transition window then holds fewer pictures -
// pics vs fps*win_ms names it). Aggregates are exact; the
// sample store caps at BYTECAP_WIN_SAMPLES (5 s at 120 fps is
// 600), past which pic_bytes_p95 covers the stored prefix
// while mean/max/counts stay exact. Rates are per-picture
// samples of radio_bytecap_rates(): cap = effective capacity
// (relay weaker hop included), avg_pre_peak = after the
// half-capacity clamp, before the peak scale (OFF: the raw
// target, no half rule), tgt = after the peak scale. thr is
// the local throughput the frame cap itself is priced from
// (video.c), logged beside cap so a relay hop weaker than the
// local link is visible instead of silently conflated.
#define BYTECAP_WIN_SAMPLES 1024
typedef struct {
    unsigned pics, spills, floor_hits, cap_binds, carry_drops;
    uint64_t sum_bytes, sum_cap_kbps, sum_thr_kbps;
    uint64_t sum_avg_kbps, sum_tgt_kbps, sum_scale;
    int scale_min, max_bytes, last_frame_cap_bytes, n_samples;
    int samples[BYTECAP_WIN_SAMPLES];
} bytecap_window;
typedef struct {
    int pic_bytes, frame_cap_bytes, scale_permille;
    int cap_kbps, thr_kbps, avg_pre_peak_kbps, tgt_kbps;
} bytecap_pic;

static inline void bytecap_win_reset(bytecap_window *w) {
    memset(w, 0, sizeof(*w));
    w->scale_min = 1000;
}
static inline void bytecap_win_add(bytecap_window *w, int profile,
                                   const bytecap_pic *p) {
    w->pics++;
    if (p->frame_cap_bytes > 0 && p->pic_bytes > p->frame_cap_bytes)
        w->spills++;   // OFF too: the baseline spill rate
    if (bytecap_floor_hit(p->pic_bytes, p->frame_cap_bytes, profile,
                          p->scale_permille))
        w->floor_hits++;
    if (bytecap_binds(p->scale_permille)) w->cap_binds++;
    w->sum_bytes += (uint64_t)(p->pic_bytes > 0 ? p->pic_bytes : 0);
    w->sum_cap_kbps += (uint64_t)(p->cap_kbps > 0 ? p->cap_kbps : 0);
    w->sum_thr_kbps += (uint64_t)(p->thr_kbps > 0 ? p->thr_kbps : 0);
    w->sum_avg_kbps += (uint64_t)(p->avg_pre_peak_kbps > 0 ? p->avg_pre_peak_kbps : 0);
    w->sum_tgt_kbps += (uint64_t)(p->tgt_kbps > 0 ? p->tgt_kbps : 0);
    w->sum_scale += (uint64_t)(p->scale_permille > 0 ? p->scale_permille : 0);
    if (p->scale_permille < w->scale_min) w->scale_min = p->scale_permille;
    if (p->pic_bytes > w->max_bytes) w->max_bytes = p->pic_bytes;
    w->last_frame_cap_bytes = p->frame_cap_bytes;
    if (w->n_samples < BYTECAP_WIN_SAMPLES)
        w->samples[w->n_samples++] = p->pic_bytes;
}
static inline int bytecap_cmp_int(const void *a, const void *b) {
    const int x = *(const int *)a, y = *(const int *)b;
    return (x > y) - (x < y);
}
static inline int bytecap_win_p95(const bytecap_window *w) {
    if (!w->n_samples) return 0;
    int sorted[BYTECAP_WIN_SAMPLES];
    memcpy(sorted, w->samples, sizeof(int) * (size_t)w->n_samples);
    qsort(sorted, (size_t)w->n_samples, sizeof(int), bytecap_cmp_int);
    return sorted[(int)(950L * (w->n_samples - 1) / 1000)];
}
static inline int bytecap_win_mean(uint64_t sum, unsigned n) {
    return n ? (int)(sum / n) : 0;
}
// The parseable 5 s line, emitted in every mode (OFF is the
// A/B baseline: scale 1000, no binds/floor hits, spills are
// would-spill pictures over the frame cap). Window fields are
// means/counts over the window's pictures; scale_now,
// enc_cmd_kbps (the commanded encoder rate, venc_kbps) and
// ring/chip are at print time. enc_pic_kbps is measured:
// whole-picture packet bytes (strip overhead included) over
// win_ms. ring_p95/max and chip_p95_bytes are -1 unsampled.
// carry_drops counts partial pictures dropped at a picture
// boundary in the window (lost frame_end, L14); 0 is normal.
static inline int bytecap_format_5s(char *buf, size_t len, int profile,
                                    int win_ms, int fps,
                                    const bytecap_window *w, int scale_now,
                                    int enc_cmd_kbps, int ring_p95,
                                    int ring_max, int chip_p95_bytes) {
    profile = bytecap_clamp(profile);
    return snprintf(buf, len,
        "bytecap5s mode=%s running=%d win_ms=%d fps=%d "
        "cap_kbps_mean=%d thr_kbps_mean=%d avg_pre_peak_kbps_mean=%d "
        "tgt_kbps_mean=%d scale_mean=%d scale_min=%d scale_now=%d "
        "frame_cap_bytes=%d pic_bytes_mean=%d pic_bytes_p95=%d "
        "pic_bytes_max=%d spills=%u/%u floor_hits=%u cap_binds=%u "
        "enc_cmd_kbps=%d enc_pic_kbps=%d ring_p95=%d ring_max=%d "
        "chip_p95_bytes=%d carry_drops=%u",
        bytecap_mode_name(profile), profile, win_ms, fps,
        bytecap_win_mean(w->sum_cap_kbps, w->pics),
        bytecap_win_mean(w->sum_thr_kbps, w->pics),
        bytecap_win_mean(w->sum_avg_kbps, w->pics),
        bytecap_win_mean(w->sum_tgt_kbps, w->pics),
        w->pics ? bytecap_win_mean(w->sum_scale, w->pics) : 1000,
        w->scale_min, scale_now, w->last_frame_cap_bytes,
        bytecap_win_mean(w->sum_bytes, w->pics), bytecap_win_p95(w),
        w->max_bytes, w->spills, w->pics, w->floor_hits, w->cap_binds,
        enc_cmd_kbps,
        win_ms > 0 ? (int)(w->sum_bytes * 8 / (uint64_t)win_ms) : 0,
        ring_p95, ring_max, chip_p95_bytes, w->carry_drops);
}
