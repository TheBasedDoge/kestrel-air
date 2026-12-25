// The air unit's send path as it runs - video.c, ring.c, stats.c, client.c - on
// a radio library that takes, refuses or cuts what it is told to: that a strip
// goes out in the call it should, that the radio's queue is asked for after it
// and read against what of it was queued, and that the 5 s line counts what the
// radio refused. The rules themselves have tests of their own (test_chipsample).
#include "stubs.h"
#include "arlink.h"
#include <errno.h>
#include <pthread.h>
#include <sys/wait.h>
#include <time.h>

app_state shared;
volatile uint32_t radio_total_video_send;
#define TGT_KBPS 12000
#define LIM      38400          // the backlog the rate is trimmed at: 1.5 pictures of it at 60 fps
#define PIECE    10240          // the library's own largest write

// ---- strips out of the encoder: one every 4 ms, 12000-odd bytes and 25000-odd in turn
static volatile unsigned got;
int stream_get(uint8_t *dst, uint32_t room, vframe *out, int timeout_ms) {
    (void)timeout_ms;
    usleep(4000);
    static unsigned pic, strip;
    const uint32_t len = strip & 1 ? 25000 : 12000;
    if (len > room) return 0;
    memset(dst, 0x5a, len);
    out->type = 0; out->len = len; out->strip = 1; out->strip_ov = 16;
    out->pts = mono_us() - 5000;
    out->frame_end = strip == 3;
    if (++strip == 4) { strip = 0; pic++; }
    got++;
    return 1;
}

// ---- the radio's library -------------------------------------------------------------
enum { TAKES, FAILS_HALF_WAY, REFUSES };
static volatile int radio = TAKES;
static volatile unsigned all_calls, one_calls, refused, refused_calls, slices_done;
static volatile uint32_t taken_of_slice;       // of the slice going out, by the radio
static uint32_t slice_left;
static arlink_write_cb told;
static void *told_arg;
static int take(const uint8_t *p, uint32_t len, int back_to_back) {
    if (!slice_left) {                         // a packet starts: its header says how long
        uint32_t pl;
        memcpy(&pl, p + KA_PKT_START + KA_H_LEN, 4);
        slice_left = pl + KA_PKT_START + KA_HDR_LEN + p[KA_PKT_START + KA_H_EXT_LEN] + KA_TRAILER_LEN;
        taken_of_slice = 0;
        // Now and then the next slice is ready before this one is out.
        if (got % 5 == 0) for (const unsigned g = got; got == g;) usleep(200);
    }
    uint32_t took = 0;
    int stopped = 0;
    for (uint32_t at = 0; at < len; at += PIECE) {
        const uint32_t n = len - at < PIECE ? len - at : PIECE;
        if (!stopped && radio == FAILS_HALF_WAY && taken_of_slice + took >= PIECE) stopped = -ETIMEDOUT;
        if (!stopped && radio == REFUSES && at && back_to_back) stopped = -263;
        if (stopped) { if (stopped == -263) refused++; }
        else took += n;
        if (told) told(7, n, stopped ? stopped : (int32_t)n, 1000, told_arg);
    }
    refused_calls += stopped == -263;
    taken_of_slice += took;
    slice_left -= took;
    if (!took) slice_left = 0;                 // given up on
    if (!slice_left) slices_done++;
    return took ? (int)took : -1;
}
int arlink_socket_write_all(int fd, const void *b, uint32_t n, int t) { (void)fd; (void)t; all_calls++; return take(b, n, 1); }
int bb_socket_write(int fd, const void *b, uint32_t n, int t) { (void)fd; (void)t; one_calls++; return take(b, n, 0); }
int arlink_socket_on_write(int fd, arlink_write_cb cb, void *u) { (void)fd; told = cb; told_arg = u; return 0; }
int bb_host_connect(bb_host_t **h, const char *a, int p) { (void)a; (void)p; *h = (bb_host_t *)&told; return 0; }
int bb_dev_getlist(bb_host_t *h, bb_dev_list_t **l) { (void)h; static bb_dev_list_t one[1]; *l = one; return 1; }
int bb_dev_freelist(bb_dev_list_t *l) { (void)l; return 0; }
bb_dev_handle_t *bb_dev_open(bb_dev_t *d) { (void)d; return (bb_dev_handle_t *)&told; }
int bb_socket_open(bb_dev_handle_t *d, int s, uint32_t p, uint32_t f, bb_sock_opt_t *o) { (void)d; (void)s; (void)p; (void)f; (void)o; return 7; }
int bb_socket_read(int fd, void *b, uint32_t n, int t) { (void)fd; (void)b; (void)n; usleep((useconds_t)t * 1000); return 0; }
int bb_socket_close(int fd) { (void)fd; return 0; }
const char *arlink_version(void) { return "a stand-in (tests/wiring/send.c)"; }
int arlink_request(uint32_t c, const void *i, uint32_t n, void *o, uint32_t m, uint32_t *g, int t) { (void)c; (void)i; (void)n; (void)o; (void)m; (void)g; (void)t; return -1; }
int arlink_subscribe(int e, arlink_event_cb cb, void *u) { (void)e; (void)cb; (void)u; return 0; }

// ---- the radio's queue ----------------------------------------------------------------
static volatile int ahead;                     // of the slice, once it is in the queue
static volatile unsigned asked, asked_in_hand, asked_early, trims;
int radio_ringbuf_left(void) {
    static uint64_t last;
    const uint64_t now = mono_us();
    asked++;
    if (slices_done == 0 || slice_left) asked_in_hand++;
    // Another slice waiting: only where the last answer is getting old.
    if (got > slices_done && now - last < 60000) asked_early++;
    last = now;
    return ahead + (int)taken_of_slice;
}
void set_venc_bitrate(int f, int kbps, int why) { (void)f; (void)kbps; if (why == 5) trims++; }

int radio_connected(void) { return 1; }
int radio_tgt_bitrate(void) { return TGT_KBPS; }
int radio_throughput(void) { return 45000; }
void radio_bytecap_rates(int *a, int *b, int *c) { if (a) *a = 45000; if (b) *b = TGT_KBPS; if (c) *c = TGT_KBPS; }
int radio_mcs(void) { return 8; }
int radio_reconnect_count(void) { return 0; }
int radio_relay_mode(void) { return 0; }
int radio_relay_vbuf(void) { return 0; }
int radio_relay_bb_left(void) { return 0; }
void radio_retx_snapshot(int *b, int *f) { *b = *f = 0; }
int radio_retx_too_many(void) { return 0; }
void radio_set_fps_coef(int c) { (void)c; }
int radio_bitrate_share(void) { return 0; }
void radio_link_fallback_off(void) {}
void radio_link_fallback_rung(int r) { (void)r; }
int radio_wireless_time(uint32_t *ms) { *ms = (uint32_t)(mono_us() / 1000); return 0; }
int frameclock_ap_us(uint64_t t, uint64_t *ap) { *ap = t; return 0; }
int frameclock_frame(double *p, double *f, unsigned *g) { (void)p; (void)f; (void)g; return -1; }
double frameclock_video_len_us(void) { return 0; }
int cfg_get(const char *k, int d) { return !strcmp(k, "ch0_fps") ? 60 : d; }
int echo_is_on(void) { return 0; }
uint64_t echo_record_load(void) { return 0; }
void ground_link_event(void) {}
uint32_t imu_sei(uint8_t *d, uint32_t r, uint64_t p, uint16_t s) { (void)d; (void)r; (void)p; (void)s; return 0; }
int lat_info(void) { return 1; }
void roi_update(int o) { (void)o; }
void venc_down(int r) { (void)r; }
void tune_poll(void) {}
int venc_create(int k) { venc_kbps = k; venc_fps = 60; return 0; }
int venc_start(void) { venc_running = 1; return 0; }
void venc_stop_destroy(void) { venc_running = 0; }
void venc_input_enable(int e) { (void)e; }
uint8_t video_features(void) { return 0; }
int video_kbps(void) { return venc_kbps; }
int video_tgt_fps(void) { return 60; }
int video_send_stop(void) { return 0; }
void video_strips_link(int u) { (void)u; }

static void settle(void) { usleep(150000); asked = asked_in_hand = asked_early = trims = 0; }

static int run(int batch) {
    char path[64];
    snprintf(path, sizeof path, "/tmp/ka-send-%d-%d", batch, (int)getpid());
    log_to(path);
    setenv("KA_WRITE_BATCH", batch ? "1" : "0", 1);
    setenv("KA_REPLY_PRIO", "-5", 1);
    CHECK(bbc_hello() > 0 && !bbc_open(&radio_video, 0, 3, 5, 0x800, NULL, NULL));
    CHECK(strstr(log_text(), "KA_REPLY_PRIO -5 IS NEITHER 0 NOR 31-49, TAKEN AS 31"));
    fps = src_fps = 60;
    CHECK(!video_start());

    // The queue short of the limit but for the slice just queued: no trim. (The
    // slice counted in, there would be one.)
    ahead = LIM - 500;
    settle();
    usleep(700000);
    CHECK(slices_done > 50);
    CHECK(batch ? all_calls && !one_calls : one_calls && !all_calls);
    CHECK(asked >= 5);
    CHECK(!asked_in_hand);
    CHECK(asked_early <= 1);                   // (one may land as it is being asked)
    CHECK(!trims);
    ahead = LIM + 500;
    settle();
    usleep(400000);
    CHECK(trims);
    // A slice that fails half way: what the radio has of it is in the figure.
    radio = FAILS_HALF_WAY;
    ahead = LIM - 500;
    settle();
    usleep(700000);
    CHECK(asked >= 5);
    CHECK(!trims);
    // Pieces refused, in the 5 s line.
    radio = REFUSES;
    ahead = 0;
    usleep(1000000);
    radio = TAKES;
    for (int i = 0; i < 80 && !strstr(log_text(), "  pkt size:"); i++) usleep(50000);
    const char *l = strstr(log_text(), "  pkt size:");
    CHECK(l);
    unsigned pieces = 0, ref = 0, cut = 0, none = 0, brief = 0, failed = 0;
    l = l ? strstr(l, batch ? "batch on, pieces " : "batch off, pieces ") : NULL;
    CHECK(l);
    if (l) sscanf(strstr(l, "pieces"), "pieces %u: %u refused, %u cut, %u unanswered; calls: %u short, %u failed",
                  &pieces, &ref, &cut, &none, &brief, &failed);
    CHECK(pieces > 200);
    CHECK(ref == refused);                     // each, not a call's worth as one
    CHECK(batch ? refused > refused_calls : !refused);
    CHECK(none > 0 && failed > 0);
    if (bad) dprintf(2, "%s\n", l ? l : "(no such line)");
    unlink(path);
    return bad != 0;
}

int main(void) {
    const pid_t off = fork();
    if (!off) _exit(run(0));
    const int on = run(1);
    int st = 0;
    waitpid(off, &st, 0);
    dprintf(2, "send path: %s\n", on || st ? "FAILED" : "ok, back to back and one at a time");
    return on || st;
}
