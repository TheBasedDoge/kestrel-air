// The local packet ring: the read thread puts each packet in, the send
// thread takes them out in order. One writer, one reader; 2 MiB, 512 packets.
#include "video/ring.h"

#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>

#define RING (2u << 20)
#define QMAX 512
static uint8_t *ring;

int ring_init(void) { return (ring = malloc(RING)) ? 0 : -1; }
static struct { uint32_t off, len; uint64_t t_got;
                uint16_t pic; int strip, type;
                uint64_t opp_us; int chip_bytes; } q[QMAX];
static int qh, qt;
static int sender_idx = -1;   // descriptor the sender owns (ring_get..release), -1 none
static uint32_t wr;                     // next write offset
static pthread_mutex_t rmtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t rcv = PTHREAD_COND_INITIALIZER;
static volatile int sender_busy, flushing;

int ring_count(void) { return (qt - qh + QMAX) % QMAX; }

// The oldest queued packet's t_got without taking it (Ring Cap's head age,
// video/ringcap.h): 1 with it set, 0 where the ring is empty. The packet
// the sender is on still counts: it is the head until ring_release.
int ring_head_t_got(uint64_t *t_got) {
    pthread_mutex_lock(&rmtx);
    int ok = ring_count() > 0;
    if (ok) *t_got = q[qh].t_got;
    pthread_mutex_unlock(&rmtx);
    return ok;
}

// Room for a packet of up to n bytes, contiguous; NULL if there is none.
uint8_t *ring_reserve(uint32_t n) {
    pthread_mutex_lock(&rmtx);
    uint32_t rd = ring_count() ? q[qh].off : wr;
    uint8_t *p = NULL;
    if ((qt + 1) % QMAX != qh) {
        if (!ring_count()) wr = 0, rd = 0;
        if (wr >= rd) {
            if (RING - wr >= n) p = ring + wr;
            else if (rd > n) { wr = 0; p = ring; }
        } else if (rd - wr > n) {
            p = ring + wr;
        }
    }
    pthread_mutex_unlock(&rmtx);
    return p;
}

void ring_put(uint8_t *p, uint32_t len, uint64_t t_got, uint16_t pic,
              int strip, int type, uint64_t opp_us, int chip_bytes) {
    pthread_mutex_lock(&rmtx);
    q[qt].off = (uint32_t)(p - ring);
    q[qt].len = len;
    q[qt].t_got = t_got;
    q[qt].pic = pic;
    q[qt].strip = strip;
    q[qt].type = type;
    q[qt].opp_us = opp_us;
    q[qt].chip_bytes = chip_bytes;
    qt = (qt + 1) % QMAX;
    wr = q[(qt + QMAX - 1) % QMAX].off + len;
    pthread_cond_signal(&rcv);
    pthread_mutex_unlock(&rmtx);
}

qreorder_snap ring_snapshot_ahead(uint16_t pic) {
    qreorder_desc d[QREORDER_WALK_MAX];
    pthread_mutex_lock(&rmtx);
    int n = ring_count();
    int walk = n > QREORDER_WALK_MAX ? QREORDER_WALK_MAX : n;
    for (int i = 0; i < walk; i++) {
        int idx = (qh + i) % QMAX;
        d[i].pic = q[idx].pic;
        d[i].strip = q[idx].strip;
        d[i].type = q[idx].type;
        d[i].len = q[idx].len;
        d[i].t_got = q[idx].t_got;
        d[i].sender_owned = idx == sender_idx;
    }
    pthread_mutex_unlock(&rmtx);
    // n past the cap: qreorder_snapshot flags the truncation itself.
    return qreorder_snapshot(d, n > QREORDER_WALK_MAX ? QREORDER_WALK_MAX + 1 : n, pic);
}

uint8_t *ring_get(uint32_t *len, uint64_t *t_got, uint64_t *opp_us,
                  int *chip_bytes, int timeout_ms) {
    struct timespec until;
    clock_gettime(CLOCK_REALTIME, &until);
    until.tv_sec += timeout_ms / 1000;
    until.tv_nsec += (long)(timeout_ms % 1000) * 1000000;
    if (until.tv_nsec >= 1000000000) { until.tv_sec++; until.tv_nsec -= 1000000000; }
    pthread_mutex_lock(&rmtx);
    while (!ring_count() || flushing)
        if (pthread_cond_timedwait(&rcv, &rmtx, &until)) { pthread_mutex_unlock(&rmtx); return NULL; }
    uint8_t *p = ring + q[qh].off;
    *len = q[qh].len;
    *t_got = q[qh].t_got;
    if (opp_us) *opp_us = q[qh].opp_us;
    if (chip_bytes) *chip_bytes = q[qh].chip_bytes;
    sender_busy = 1;
    sender_idx = qh;
    pthread_mutex_unlock(&rmtx);
    return p;
}

void ring_release(void) {
    pthread_mutex_lock(&rmtx);
    qh = (qh + 1) % QMAX;
    sender_busy = 0;
    sender_idx = -1;
    pthread_mutex_unlock(&rmtx);
}

// Flush: wait (up to ms) for the sender to finish the
// packet it is on, then drop everything queued.
void ring_flush(int ms) {
    flushing = 1;
    int ok = 0;
    for (int t = 0; t <= ms; t += 10) {
        pthread_mutex_lock(&rmtx);
        if (!sender_busy) {
            qh = qt = 0;
            sender_idx = -1;
            wr = 0;
            ok = 1;
        }
        pthread_mutex_unlock(&rmtx);
        if (ok) break;
        usleep(10000);
    }
    flushing = 0;
    printf("video: ring flush, ok=%d, left_ms=%d\n", ok, ms);
}
