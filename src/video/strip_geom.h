// Unequal strip heights (VIDEO > Strip Geom, KA_CMD_STRIP_GEOM,
// run 63): the picture's 17 CTU rows at 1080p shared front-loaded
// instead of today's 5/4/4/4, whose largest strip is strip 0 -
// exactly backwards for front TEAR, where the beam reaches the top
// rows first and strip 0's encode-out gates the picture. FRONT1
// 4/4/4/5 / FRONT2 3/4/5/5 move centre-strip encode-out ~0.95 /
// ~1.9 ms earlier in the serial model; total coded rows and the
// last strip's encode-out are invariant, but its coded height grows
// 264 -> 328 rows (RC share, TX and decode of the last packet grow
// with it), so the bench judges margin/severe/glass at fixed phase,
// never span (span grows by the strip-0 gain by construction).
// FRONT1's join at row 512 sits 28 rows above centre - the seam
// check is mandatory; FRONT2's joins (192/448/768) keep off centre.
// Profile 0 CURRENT is today's computation for any height/nstrips,
// bit-for-bit. FRONT profiles apply only at height 1080, 4 strips;
// every other mode (720p, 540p, 2/3 strips, whole) stays CURRENT
// whatever the setting says. Pure arithmetic, host-tested
// (tests/test_strip_geom.c).
#pragma once

// CTU rows a strip by profile and strip index (1080p, 4 strips).
static const int strip_geom_ctu[3][4] = {
    {5, 4, 4, 4},   // 0 CURRENT: joins 320/576/832, coded 336/288/288/264
    {4, 4, 4, 5},   // 1 FRONT1:  joins 256/512/768, coded 272/288/288/328
    {3, 4, 5, 5},   // 2 FRONT2:  joins 192/448/768, coded 208/288/352/328
};

static inline int strip_geom_clamp(int profile)
{
    return profile < 0 ? 0 : profile > 2 ? 2 : profile;
}

// Strip k's CTU rows under the profile, or 0 where the profile does
// not apply and today's sharing computation stands.
static inline int strip_geom_rows(int profile, int height, int nstrips, int k)
{
    profile = strip_geom_clamp(profile);
    if (!profile || height != 1080 || nstrips != 4 || k < 0 || k > 3)
        return 0;
    return strip_geom_ctu[profile][k];
}
