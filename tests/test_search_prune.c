#include "check.h"
#include "video/search_prune.h"

void test_search_prune(void) {
    // CURRENT touches neither control (vendor byte-for-byte).
    CHECK(!search_prune_merge1(0) && !search_prune_tmvp0(0));
    // Each cell separated, BOTH is both.
    CHECK(search_prune_merge1(1) && !search_prune_tmvp0(1));
    CHECK(!search_prune_merge1(2) && search_prune_tmvp0(2));
    CHECK(search_prune_merge1(3) && search_prune_tmvp0(3));
    // Profile clamps.
    CHECK(search_prune_clamp(-1) == 0 && search_prune_clamp(9) == 3);
    CHECK(search_prune_merge1(9) && search_prune_tmvp0(9));
    CHECK(!search_prune_merge1(-2) && !search_prune_tmvp0(-2));
}
