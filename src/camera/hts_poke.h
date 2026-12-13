// TEMPORARY HTS trim stage-1 poke (VIDEO > HTS Poke, KA_CMD_HTS_POKE,
// run 62; remove with the stage-2 driver setting): pure logic the host
// tests can drive. backends/ar9311/pipeline.c owns the I2C writes;
// this decides which values may ever reach the sensor.
//
// The SC231AI's line is HTS pixel clocks at 151.2 MHz (2240 = 14.815
// us, 1920 active + 320 blanking). Shortening HTS in 40 px steps
// reads the picture out faster (0.29 ms a step at the bottom row,
// half that at the centre) at the same 60 fps: VTS grows to hold the
// frame period, VTS = round(151.2 MHz / (HTS x 60)), fps within
// +-0.04 of 60 at every step. The compensation is applied through
// the driver's writable VBLANK (VTS - 1080), so only HTS itself is
// written behind the driver's back and HBLANK keeps reporting 320
// while poked - the known stage-1 lie: judge picture + span, not
// margin, and Camera Lock (whose phase maths believe HBLANK) is
// refused both ways while poked.
//
// The whitelist is the whole safety story: any value not in the
// table is refused, never clamped - a corrupted or future-ground
// value must not reach the sensor. 2240 is normal, the default at
// every start, and the recovery value.
#pragma once

struct hts_poke_step { int hts, vts, vblank; };

static const struct hts_poke_step hts_poke_steps[] = {
    { 2240, 1125,  45 },   // normal (default)
    { 2200, 1145,  65 },
    { 2160, 1167,  87 },
    { 2120, 1189, 109 },
    { 2080, 1212, 132 },
    { 2040, 1235, 155 },
    { 2000, 1260, 180 },
    { 1960, 1286, 206 },
};
#define HTS_POKE_N ((int)(sizeof(hts_poke_steps) / sizeof(hts_poke_steps[0])))
#define HTS_POKE_NORMAL 2240

// The table row for an HTS, or -1 where it is not a step (refuse).
static inline int hts_poke_index(int hts) {
    for (int i = 0; i < HTS_POKE_N; i++)
        if (hts_poke_steps[i].hts == hts) return i;
    return -1;
}
static inline int hts_poke_vts(int hts) {
    const int i = hts_poke_index(hts);
    return i < 0 ? -1 : hts_poke_steps[i].vts;
}
static inline int hts_poke_vblank(int hts) {
    const int i = hts_poke_index(hts);
    return i < 0 ? -1 : hts_poke_steps[i].vblank;
}

// The line time and the 1080-row readout at a step, for the log.
static inline double hts_poke_line_us(int hts) { return hts / 151.2; }
static inline double hts_poke_readout_ms(int hts) {
    return 1080.0 * hts / 151200.0;
}

// Byte order for the two HTS register writes (0x320c hi, 0x320d lo,
// no group hold - the AE service owns that hold for exposure): the
// transient HTS between the writes must never shorten the frame.
// Stepping down the VBLANK goes first (the long VTS), so the
// transient HTS must stay >= the target: lo first (2080 -> 2040
// transits 0x08f8 = 2296, one slow frame). Stepping up the HTS goes
// first (the VBLANK is still long), so the transient must stay >=
// the source: hi first. Either way the transient frame period only
// ever lengthens - fps dips for at most a frame, never spikes (the
// wrong order at 1960 is a 68.6 fps transient).
static inline int hts_poke_lo_first(int from, int to) { return to < from; }
static inline int hts_poke_transient(int from, int to) {
    return hts_poke_lo_first(from, to)
        ? (from & 0xff00) | (to & 0xff)
        : (to & 0xff00) | (from & 0xff);
}
