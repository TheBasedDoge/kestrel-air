// Encoder search pruning, stage 1 (VIDEO > Search Prune,
// KA_CMD_SEARCH_PRUNE, run 63): the two standard V4L2 HEVC controls
// that reach the Wave5 firmware today, each its own cell so the
// bench attributes any saving. MERGE1 caps merge candidates 2 -> 1,
// TMVP0 turns temporal MV prediction off; both trim mode-decision
// candidates on inter CUs. Profile 0 CURRENT sets neither control -
// vendor byte-for-byte, zero new failure surface. CU-size pruning
// and intra-NxN-off need a kernel private control (stage 2, only on
// stage-1/RDO-Skip evidence); ME search range's register packing is
// unknown and stays unpoked. Pure mapping, host-tested
// (tests/test_search_prune.c).
#pragma once

static inline int search_prune_clamp(int profile)
{
    return profile < 0 ? 0 : profile > 3 ? 3 : profile;
}

// 1 MERGE1 and 3 BOTH cap the merge candidates.
static inline int search_prune_merge1(int profile)
{
    profile = search_prune_clamp(profile);
    return profile == 1 || profile == 3;
}

// 2 TMVP0 and 3 BOTH turn TMVP off.
static inline int search_prune_tmvp0(int profile)
{
    profile = search_prune_clamp(profile);
    return profile == 2 || profile == 3;
}
