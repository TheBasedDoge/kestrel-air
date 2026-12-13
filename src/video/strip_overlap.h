// Strip overlap rows (VIDEO > Strip Overlap, KA_CMD_STRIP_OVERLAP,
// run 65): how many rows each strip codes past each of its joins,
// which the ground joiner cuts off again (header byte
// KA_H_STRIP_OV). Profile 0 is 16 rows, today exactly; profile 1 is
// 8 - 48 fewer coded rows a picture at 1080p 4 strips (1176 ->
// 1128, -4.1%), ~0.30 ms serial encode in the 6.3 us/row model, and
// unlike Strip Geom the last strip moves too, so margin/severe can
// improve at fixed phase. The risk is purely the seam: shown join
// rows sit 8 rows (4 chroma rows) from the coded edge instead of
// 16, where intra-prediction context and deblocking across the join
// have decayed less. No OV0 menu cell; env KA_STRIP_OVERLAP keeps
// the bench values 0/24/32. Pure mapping, host-tested
// (tests/test_strip_overlap.c).
#pragma once

static inline int strip_overlap_clamp(int profile)
{
    return profile < 0 ? 0 : profile > 1 ? 1 : profile;
}

// Rows past each join for a menu profile: 0 -> 16 (today), 1 -> 8.
static inline int strip_overlap_rows(int profile)
{
    return strip_overlap_clamp(profile) ? 8 : 16;
}

// The env bench override's rows: 0/8/16/24/32 honoured, anything
// else 16. Before run 65 an invalid value silently yielded overlap
// 0 - seam mode by typo; that trap is fixed here.
static inline int strip_overlap_env_rows(int env)
{
    return env == 0 || env == 8 || env == 16 || env == 24 || env == 32
               ? env
               : 16;
}
