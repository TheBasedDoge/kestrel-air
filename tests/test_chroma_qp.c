#include "check.h"
#include "video/chroma_qp.h"

void test_chroma_qp(void) {
    // CURRENT is +0: the control stays untouched, vendor exactly.
    CHECK(chroma_qp_offset(0) == 0);
    CHECK(chroma_qp_offset(1) == 6);
    CHECK(chroma_qp_offset(2) == 12);
    // Profile clamps.
    CHECK(chroma_qp_clamp(-1) == 0 && chroma_qp_clamp(9) == 2);
    CHECK(chroma_qp_offset(-2) == 0 && chroma_qp_offset(9) == 12);
}
