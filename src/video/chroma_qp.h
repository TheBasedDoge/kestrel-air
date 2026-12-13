// Chroma QP starvation (VIDEO > Chroma QP, KA_CMD_CHROMA_QP,
// run 65): pps_cb_qp_offset / pps_cr_qp_offset raised so chroma
// codes coarser than luma. Profile 0 CURRENT sets nothing - vendor
// byte-for-byte, zero new failure surface; 1 is +6, 2 is +12 (the
// HEVC PPS range is -12..+12, and the chroma QP table flattens
// near 51, so +6 may capture most of +12 at racing luma QPs).
// Mechanism is weak by design of RC: at fixed kbps the chroma bits
// saved are re-spent as finer luma, so radio airtime does not
// fall; only entropy/transform work and the max-picture-KB tail
// can win, and converting bits to latency needs a paired bitrate
// cut. The bench's first gate is parsing the PPS out of a DVR
// capture: if the firmware ignores the offset on the HEVC path the
// item is dead regardless of timings. Pure mapping, host-tested
// (tests/test_chroma_qp.c).
#pragma once

static inline int chroma_qp_clamp(int profile)
{
    return profile < 0 ? 0 : profile > 2 ? 2 : profile;
}

// The PPS offset for a profile: 0 CURRENT (+0, control untouched),
// 1 -> +6, 2 -> +12. One value drives both Cb and Cr (the driver
// has no separate controls).
static inline int chroma_qp_offset(int profile)
{
    static const int offset[3] = {0, 6, 12};
    return offset[chroma_qp_clamp(profile)];
}
