#include "check.h"
#include "video/strip_overlap.h"

void test_strip_overlap(void) {
    // Profile 0 is today exactly; 1 halves the overlap.
    CHECK(strip_overlap_rows(0) == 16);
    CHECK(strip_overlap_rows(1) == 8);
    // Profile clamps.
    CHECK(strip_overlap_clamp(-1) == 0 && strip_overlap_clamp(9) == 1);
    CHECK(strip_overlap_rows(-2) == 16 && strip_overlap_rows(9) == 8);
    // Env bench values honoured, including seam-mode 0.
    CHECK(strip_overlap_env_rows(0) == 0);
    CHECK(strip_overlap_env_rows(8) == 8);
    CHECK(strip_overlap_env_rows(16) == 16);
    CHECK(strip_overlap_env_rows(24) == 24);
    CHECK(strip_overlap_env_rows(32) == 32);
    // Anything else is 16, never the old silent 0.
    CHECK(strip_overlap_env_rows(7) == 16);
    CHECK(strip_overlap_env_rows(40) == 16);
    CHECK(strip_overlap_env_rows(-8) == 16);
}
