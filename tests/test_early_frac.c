#include "check.h"
#include "video/early_frac.h"

// Early Strip's fraction clamp: OFF stays OFF, anything else lands
// in 400..950 per mille.
void test_early_frac(void) {
    CHECK(early_frac_clamp(0) == 0);
    CHECK(early_frac_clamp(-5) == 0);
    CHECK(early_frac_clamp(1) == 400);
    CHECK(early_frac_clamp(399) == 400);
    CHECK(early_frac_clamp(400) == 400);
    CHECK(early_frac_clamp(650) == 650);
    CHECK(early_frac_clamp(950) == 950);
    CHECK(early_frac_clamp(1000) == 950);
}
