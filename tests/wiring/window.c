// The 5 s lines' window (stats.c, taken in whole for its insides): not printed
// while a video thread is still in it, with a printer or without; said when that
// takes long.
#include "stubs.h"
#include "../../src/video/stats.c"
#undef ts

int radio_bitrate_share(void) { return 0; }
int radio_mcs(void) { return 8; }
int radio_tgt_bitrate(void) { return 12000; }
int radio_throughput(void) { return 45000; }
int video_kbps(void) { return 12000; }
int video_tgt_fps(void) { return 60; }
int video_byte_cap(void) { return 0; }
void video_byte_cap_counts(unsigned *a, unsigned *b) { *a = *b = 0; }
int video_byte_cap_scale(void) { return 1000; }
void video_byte_cap_window_take(bytecap_window *w) { memset(w, 0, sizeof *w); }
int video_link_fallback_rung(void) { return 0; }
int video_link_fallback_trim(void) { return 0; }
int video_predict(void) { return 0; }
int video_queue_reorder(void) { return 0; }
int video_ring_cap_ms(void) { return 0; }
volatile unsigned ringcap_pauses, ringcap_pause_ms, ringcap_stale_pics, ringcap_stale_slices, ringcap_dropped_capture, ringcap_venc_downs;
int video_send_window(void) { return 1; }
int bbc_write_batch(void) { return 1; }
int bbc_take_latencies(bbc_sock *s, int *o, int m, bbc_write_counts *c) { (void)s; (void)o; (void)m; memset(c, 0, sizeof *c); return 0; }

static int blocks(void) {
    int n = 0;
    for (const char *p = log_text(); (p = strstr(p, "video: timing (5 s)")); p++) n++;
    return n;
}
static void slice(uint64_t t) { tstat_add(t - 9000, t - 4000, t - 3000, t, 1, 0, 1); }

int main(void) {
    char path[64];
    snprintf(path, sizeof path, "/tmp/ka-window-%d", (int)getpid());
    log_to(path);
    // No thread to print: the sending one does, once the window is nobody's.
    slice(1000000);
    tstat_win *in = win_enter();               // a video thread, put off the CPU in it
    slice(1000000 + WINDOW_US);
    slice(1000000 + WINDOW_US + 100);
    CHECK(blocks() == 0);
    usleep(1100000);
    slice(1000000 + WINDOW_US + 200);
    CHECK(blocks() == 0);
    CHECK(strstr(log_text(), "NO TIMING LINES: 1 thread still in the window handed over 1.1 s ago"));
    win_leave(&in);
    slice(1000000 + WINDOW_US + 300);
    CHECK(blocks() == 1);
    CHECK(strstr(log_text(), "video: the timing window is free after"));
    // With one.
    tstat_start();
    in = win_enter();
    slice(1000000 + 2 * WINDOW_US + 1000);
    usleep(1300000);
    CHECK(blocks() == 1);
    const char *l = strstr(log_text(), "NO TIMING LINES");
    CHECK(l && strstr(l + 1, "NO TIMING LINES"));
    win_leave(&in);
    usleep(100000);
    CHECK(blocks() == 2);
    unlink(path);
    dprintf(2, "timing window: %s\n", bad ? "FAILED" : "ok");
    return bad != 0;
}
