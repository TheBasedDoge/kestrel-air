#include "check.h"
#include "video/strip_shape.h"

void test_strip_shape(void) {
    // 1080p 4-strip coded rows (336/288/288/264, overlaps counted).
    const unsigned rows4[4] = {336, 288, 288, 264};
    // CURRENT is row-proportional exactly, as strip_kbps always was.
    for (int k = 0; k < 4; k++) {
        int want = 12000 * (int)rows4[k] / 1176;
        CHECK(strip_shape_kbps(12000, rows4, 4, 0, k) == want);
    }
    // MILD / STRONG shares at 12 Mbps (audit arithmetic).
    CHECK(strip_shape_kbps(12000, rows4, 4, 1, 0) == 2611);   // 21.8%
    CHECK(strip_shape_kbps(12000, rows4, 4, 1, 3) == 3419);   // 28.5%
    CHECK(strip_shape_kbps(12000, rows4, 4, 2, 0) == 2108);   // 17.6%
    CHECK(strip_shape_kbps(12000, rows4, 4, 2, 3) == 3866);   // 32.2%
    // Shares sum to the total (integer truncation only), top < bottom.
    for (int p = 1; p <= 2; p++) {
        int sum = 0;
        for (int k = 0; k < 4; k++) sum += strip_shape_kbps(12000, rows4, 4, p, k);
        CHECK(sum <= 12000 && sum > 12000 - 4);
        CHECK(strip_shape_kbps(12000, rows4, 4, p, 0) <
              strip_shape_kbps(12000, rows4, 4, p, 3));
    }
    // Not 4 strips: CURRENT whatever the profile.
    const unsigned rows3[3] = {384, 384, 368};
    for (int k = 0; k < 3; k++)
        CHECK(strip_shape_kbps(12000, rows3, 3, 2, k) ==
              strip_shape_kbps(12000, rows3, 3, 0, k));
    CHECK(strip_shape_kbps(12000, rows4, 1, 2, 0) == 12000);
    // The 64 kbps floor holds at a thin total; profile clamps.
    CHECK(strip_shape_kbps(200, rows4, 4, 2, 0) == 64);
    CHECK(strip_shape_clamp(-1) == 0 && strip_shape_clamp(9) == 2);
    CHECK(strip_shape_kbps(12000, rows4, 4, 9, 0) ==
          strip_shape_kbps(12000, rows4, 4, 2, 0));
}
