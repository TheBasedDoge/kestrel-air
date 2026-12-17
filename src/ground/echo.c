// The echo's shared state (ground/echo.h): on/off and the last
// dispatch-completed record, both single atomic words. Writers are
// the dispatch lanes (ground.c: urgent inline, slow thread after
// dispatch returns); the reader is the video read thread at packet
// build. No mutex ever crosses into the video path.
#include "ground/echo.h"

static volatile int echo_on;             // OFF at every air start
static volatile uint64_t echo_record;    // invalid (0) until first publish

int echo_is_on(void) {
    return __atomic_load_n(&echo_on, __ATOMIC_ACQUIRE);
}

void echo_set_on(int on) {
    __atomic_store_n(&echo_on, on ? 1 : 0, __ATOMIC_RELEASE);
}

uint64_t echo_record_load(void) {
    return __atomic_load_n(&echo_record, __ATOMIC_ACQUIRE);
}

// Publish after dispatch returns (dispatch-completed, not
// actuated - see echo.h). One release store: a picture built
// after it echoes the whole record, never a torn half.
void echo_publish(int seq, int cmd, uint16_t hash) {
    __atomic_store_n(&echo_record, echo_record_pack(seq, cmd, hash),
                     __ATOMIC_RELEASE);
}
