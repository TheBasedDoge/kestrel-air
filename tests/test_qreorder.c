#include "check.h"
#include "video/qreorder.h"

static qreorder_desc desc(uint16_t pic, int strip, int type, uint32_t len,
                          uint64_t t, int owned) {
    qreorder_desc d = {pic, strip, type, len, t, owned};
    return d;
}

void test_qreorder(void) {
    // Profile clamp: OFF/SHADOW only, actuation cannot be reached.
    CHECK(qreorder_clamp(-1) == 0 && qreorder_clamp(0) == 0);
    CHECK(qreorder_clamp(1) == 1 && qreorder_clamp(2) == 1 && qreorder_clamp(9) == 1);

    // Composition ahead of strip 0 of picture 11: picture 10's
    // strips 2/3 queued count; strip 1 of 10, same-picture strip,
    // older picture, keyframe strip and whole-picture packets do not.
    {
        qreorder_desc d[] = {
            desc(10, 1, 0, 5000, 100, 0),   // strip 1: not jumped
            desc(10, 2, 0, 4000, 110, 0),   // prev bottom queued
            desc(10, 3, 0, 3000, 120, 0),   // prev bottom queued
            desc(11, 0, 0, 6000, 130, 0),   // same picture (already queued)
            desc(9, 3, 0, 3000, 90, 0),     // two pictures back
            desc(10, 2, 1, 4000, 105, 0),   // keyframe strip: never
            desc(10, -1, 0, 9000, 115, 0),  // whole picture: never
        };
        qreorder_snap s = qreorder_snapshot(d, 7, 11);
        CHECK(s.prev_bottom_n == 2 && s.queued_bytes == 7000 && s.inflight_bytes == 0);
        CHECK(s.oldest_t_got == 110 && s.depth == 7 && !s.trunc);
        CHECK(s.total_bytes == 34000);
    }
    // Sender-owned prev-bottom is in flight, not overtakeable.
    {
        qreorder_desc d[] = {
            desc(10, 2, 0, 4000, 110, 1),
            desc(10, 3, 0, 3000, 120, 0),
        };
        qreorder_snap s = qreorder_snapshot(d, 2, 11);
        CHECK(s.queued_bytes == 3000 && s.inflight_bytes == 4000);
        CHECK(s.oldest_t_got == 110);
    }
    // Picture wrap: prev of 0 is 65535.
    {
        qreorder_desc d[] = {desc(65535, 3, 0, 3000, 50, 0), desc(0, 2, 0, 3000, 60, 0)};
        qreorder_snap s = qreorder_snapshot(d, 2, 0);
        CHECK(s.prev_bottom_n == 1 && s.queued_bytes == 3000);
    }
    // Empty and truncation.
    {
        qreorder_snap s = qreorder_snapshot(NULL, 0, 11);
        CHECK(s.depth == 0 && s.queued_bytes == 0 && s.oldest_t_got == 0 && !s.trunc);
        qreorder_desc d[QREORDER_WALK_MAX + 5];
        for (int i = 0; i < QREORDER_WALK_MAX + 5; i++)
            d[i] = desc(10, 2, 0, 100, (uint64_t)i, 0);
        s = qreorder_snapshot(d, QREORDER_WALK_MAX + 5, 11);
        CHECK(s.trunc && s.depth == QREORDER_WALK_MAX);
        CHECK(s.queued_bytes == QREORDER_WALK_MAX * 100);
    }
    // Opportunity pricing and chip-ok gate.
    CHECK(qreorder_opp_us(12500, 10000) == 10000);   // 12.5 KB at 10 Mbps = 10 ms
    CHECK(qreorder_opp_us(0, 10000) == 0 && qreorder_opp_us(12500, 0) == 0);
    CHECK(qreorder_chip_ok(0, 1000) && qreorder_chip_ok(1000, 1000));
    CHECK(!qreorder_chip_ok(1001, 1000) && !qreorder_chip_ok(-1, 1000));
    CHECK(!qreorder_chip_ok(0, 0));
}
