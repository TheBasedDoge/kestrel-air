#include "check.h"
#include "video/strip_geom.h"

void test_strip_geom(void) {
    // CURRENT never overrides today's sharing, at any mode.
    for (int k = 0; k < 4; k++)
        CHECK(strip_geom_rows(0, 1080, 4, k) == 0);
    // FRONT1 4/4/4/5 and FRONT2 3/4/5/5 at 1080p 4 strips; each
    // still sums to the picture's 17 CTU rows.
    const int front1[4] = {4, 4, 4, 5}, front2[4] = {3, 4, 5, 5};
    int sum1 = 0, sum2 = 0;
    for (int k = 0; k < 4; k++) {
        CHECK(strip_geom_rows(1, 1080, 4, k) == front1[k]);
        CHECK(strip_geom_rows(2, 1080, 4, k) == front2[k]);
        sum1 += front1[k];
        sum2 += front2[k];
    }
    CHECK(sum1 == 17 && sum2 == 17);
    // Coded heights with the 16-row overlap (the audit's table):
    // FRONT1 272/288/288/328, FRONT2 208/288/352/328; the last
    // strip's visible rows end at 1080 either way.
    for (int p = 1; p <= 2; p++) {
        int y = 0, coded_total = 0;
        for (int k = 0; k < 4; k++) {
            const int r = strip_geom_rows(p, 1080, 4, k);
            const int end = k == 3 ? 1080 : y + r * 64;
            const int coded = (k == 3 ? end : end + 16) - (k ? y - 16 : 0);
            coded_total += coded;
            if (p == 1) CHECK(coded == (k == 0 ? 272 : k == 3 ? 328 : 288));
            else CHECK(coded == (k == 0 ? 208 : k == 1 ? 288 : k == 2 ? 352 : 328));
            y += r * 64;
        }
        CHECK(coded_total == 1176);   // invariant: today's total too
    }
    // Every other mode stays CURRENT whatever the setting says.
    for (int k = 0; k < 4; k++) {
        CHECK(strip_geom_rows(2, 720, 4, k) == 0);
        CHECK(strip_geom_rows(2, 540, 4, k) == 0);
        CHECK(strip_geom_rows(1, 1080, 3, k) == 0);
        CHECK(strip_geom_rows(1, 1080, 2, k) == 0);
        CHECK(strip_geom_rows(1, 1080, 1, k) == 0);
    }
    CHECK(strip_geom_rows(2, 1080, 4, 4) == 0);
    CHECK(strip_geom_rows(2, 1080, 4, -1) == 0);
    // Profile clamps.
    CHECK(strip_geom_clamp(-1) == 0 && strip_geom_clamp(9) == 2);
    CHECK(strip_geom_rows(9, 1080, 4, 0) == 3);
}
