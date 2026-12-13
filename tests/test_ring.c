#include <string.h>

#include "check.h"
#include "video/ring.h"

void test_ring(void) {
    CHECK(ring_init() == 0);
    CHECK(ring_count() == 0);
    uint32_t len;
    uint64_t t;
    CHECK(ring_get(&len, &t, NULL, NULL, 10) == NULL);    // empty: times out

    // In order, with what each packet carried.
    for (int i = 0; i < 3; i++) {
        uint8_t *p = ring_reserve(1000);
        CHECK(p != NULL);
        memset(p, 'a' + i, 1000);
        ring_put(p, 1000 - i, 100 + i, (uint16_t)(10 + i), i, 0, 0, -2);
    }
    CHECK(ring_count() == 3);
    for (int i = 0; i < 3; i++) {
        uint8_t *p = ring_get(&len, &t, NULL, NULL, 10);
        CHECK(p && len == (uint32_t)(1000 - i) && t == (uint64_t)(100 + i) && p[0] == 'a' + i);
        ring_release();
    }
    CHECK(ring_count() == 0);

    // Identity + snapshot (run 66): prev picture's bottom strips
    // queued, the sender-owned head in flight, FIFO order unchanged.
    for (int i = 0; i < 4; i++) {
        uint8_t *p = ring_reserve(1000);
        CHECK(p != NULL);
        ring_put(p, 1000, 200 + i, 20, i, 0, i == 0 ? 123 : 0, i == 0 ? 456 : -2);
    }
    {
        qreorder_snap s = ring_snapshot_ahead(21);
        CHECK(s.prev_bottom_n == 2 && s.queued_bytes == 2000 && s.inflight_bytes == 0);
        uint64_t opp; int chip;
        CHECK(ring_get(&len, &t, &opp, &chip, 10) != NULL);
        CHECK(opp == 123 && chip == 456);   // carried from put
        s = ring_snapshot_ahead(21);
        CHECK(s.queued_bytes == 2000);      // head is strip 0, not bottom
        ring_release();
        CHECK(ring_get(&len, &t, NULL, NULL, 10) != NULL);   // strip 1
        ring_release();
        CHECK(ring_get(&len, &t, NULL, NULL, 10) != NULL);   // strip 2, sender-owned
        s = ring_snapshot_ahead(21);
        CHECK(s.inflight_bytes == 1000 && s.queued_bytes == 1000);
        ring_release();
        ring_flush(50);
        CHECK(ring_count() == 0);
    }

    // Fill it (2 MiB of 300 KiB packets), drain, and go round again.
    int put = 0;
    for (;;) {
        uint8_t *p = ring_reserve(300 << 10);
        if (!p) break;
        ring_put(p, 300 << 10, 0, 0, -1, 0, 0, -2);
        put++;
    }
    CHECK(put == 6);
    // Steady state, wrapping round: one out, one in. Wrapping to the start
    // needs strictly more room before the oldest packet than the packet (so a
    // full ring never looks empty): with exactly as much, it waits for one more
    // to go - never longer.
    for (int k = 0; k < 20; k++) {
        CHECK(ring_get(&len, &t, NULL, NULL, 10) != NULL);
        ring_release();
        uint8_t *p = ring_reserve(300 << 10);
        if (!p) {
            CHECK(ring_get(&len, &t, NULL, NULL, 10) != NULL);
            ring_release();
            p = ring_reserve(300 << 10);
        }
        CHECK(p != NULL);
        if (p) ring_put(p, 300 << 10, 0, 0, -1, 0, 0, -2);
        CHECK(ring_count() >= 4);
    }
    ring_flush(50);
    CHECK(ring_count() == 0);
}
