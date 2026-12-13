// TEMPORARY HTS poke (run 62): the step table, the whitelist and
// the byte-order rule (camera/hts_poke.h).
#include <math.h>

#include "check.h"
#include "camera/hts_poke.h"

void test_hts_poke(void) {
    // The table: 2240 normal down to 1960 in 40 steps, VBLANK =
    // VTS - 1080, fps held within +-0.04 of 60 at 151.2 MHz.
    CHECK(HTS_POKE_N == 8);
    CHECK(hts_poke_steps[0].hts == HTS_POKE_NORMAL);
    for (int i = 0; i < HTS_POKE_N; i++) {
        const struct hts_poke_step *s = &hts_poke_steps[i];
        CHECK(s->hts == 2240 - 40 * i);
        CHECK(s->vblank == s->vts - 1080);
        const double fps = 151200000.0 / ((double)s->hts * s->vts);
        CHECK(fabs(fps - 60.0) < 0.04);
        // VTS is the rounded compensation, not a neighbour.
        CHECK(s->vts == (int)(151200000.0 / (s->hts * 60.0) + 0.5));
        CHECK(hts_poke_index(s->hts) == i);
        CHECK(hts_poke_vts(s->hts) == s->vts);
        CHECK(hts_poke_vblank(s->hts) == s->vblank);
    }
    CHECK(hts_poke_vblank(2240) == 45 && hts_poke_vblank(1960) == 206);

    // Off-table values are refused, never clamped: between steps,
    // past both ends, and nonsense.
    const int bad[] = { 0, -2240, 1959, 1961, 1980, 2220, 2239, 2241, 2280, 4096 };
    for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        CHECK(hts_poke_index(bad[i]) == -1);
        CHECK(hts_poke_vts(bad[i]) == -1);
        CHECK(hts_poke_vblank(bad[i]) == -1);
    }

    // Readout gain: 2.00 ms at the bottom row at 1960, 16.0 normal.
    CHECK(fabs(hts_poke_readout_ms(2240) - 16.0) < 0.01);
    CHECK(fabs(hts_poke_readout_ms(1960) - 14.0) < 0.01);
    CHECK(fabs(hts_poke_line_us(2240) - 14.815) < 0.01);

    // Byte order: lo first stepping down, hi first stepping up, and
    // for every pair the transient frame period (with the VTS the
    // apply sequence has in force then: the target's going down,
    // the source's going up) never shortens below the shorter
    // endpoint's - fps dips or holds, never spikes past either
    // endpoint's rate (the table's own +-0.04 fps rounding).
    CHECK(hts_poke_lo_first(2240, 2200) && !hts_poke_lo_first(2200, 2240));
    CHECK(hts_poke_transient(2080, 2040) == 0x08f8);   // 2296
    for (int i = 0; i < HTS_POKE_N; i++)
        for (int j = 0; j < HTS_POKE_N; j++) {
            const int from = hts_poke_steps[i].hts, to = hts_poke_steps[j].hts;
            if (from == to) continue;
            const int tr = hts_poke_transient(from, to);
            const int vts_then = to < from ? hts_poke_vts(to) : hts_poke_vts(from);
            const double period = (double)tr * vts_then;
            const double pf = (double)from * hts_poke_vts(from);
            const double pt = (double)to * hts_poke_vts(to);
            CHECK(period >= (pf < pt ? pf : pt) - 1);
        }
}
