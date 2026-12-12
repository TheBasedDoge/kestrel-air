// Per-strip bitrate shaping (VIDEO > Strip Shape, KA_CMD_STRIP_SHAPE,
// run 61): weights on coded rows, renormalised, moving bits from the
// top strips to the bottom at constant total. Strip 0 must encode,
// transmit and decode before the beam passes the top of the picture;
// strip 3 has roughly 3/4 of a panel frame more slack, and in FPV
// content the detail is usually at the bottom (near-field ground)
// while the top is sky. Profile 0 CURRENT is row-proportional
// exactly - today's split, bit for bit. Profiles apply only at 4
// strips; 2/3-strip and whole-picture modes stay CURRENT whatever
// the setting says. Pure arithmetic, host-tested
// (tests/test_strip_shape.c).
#pragma once
#include <stdint.h>

// Per mille multipliers on coded rows, by profile and strip index.
static const int strip_shape_w[3][4] = {
    {1000, 1000, 1000, 1000},   // 0 CURRENT
    { 750,  900, 1100, 1250},   // 1 MILD:   28.6/24.5/24.5/22.4 -> 21.8/22.4/27.4/28.5% at 1080p
    { 600,  850, 1150, 1400},   // 2 STRONG: -> 17.6/21.3/28.9/32.2%
};

static inline int strip_shape_clamp(int profile)
{
    return profile < 0 ? 0 : profile > 2 ? 2 : profile;
}

// Strip k's share of kbps: its weighted share of the coded rows,
// floored at 64 kbps as the unshaped split always was.
static inline int strip_shape_kbps(int kbps, const unsigned *rows,
                                   int nstrips, int profile, int k)
{
    if (nstrips < 2) return kbps;
    profile = strip_shape_clamp(profile);
    if (nstrips != 4) profile = 0;
    int64_t coded = 0;
    for (int i = 0; i < nstrips; i++)
        coded += (int64_t)rows[i] * strip_shape_w[profile][i];
    int v = (int)((int64_t)kbps * rows[k] * strip_shape_w[profile][k] /
                  (coded ? coded : 1));
    return v < 64 ? 64 : v;
}
