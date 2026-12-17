// The video path: the encoder channel, the packets around each slice, the
// local ring and the sender to the radio (see video.c).
#pragma once
#include <stdint.h>
#include "video/bytecap.h"

int  video_start(void);                  // the video read and send threads
void video_stop(void);
void video_link(int up);                 // radio link events mark the send path busy
extern int video_verbose;                // --bb-verbose
extern int video_window;                 // --bb-window: unacknowledged video writes allowed
extern volatile int video_stream_flag;   // 1 got a packet, 0 a 50 ms wait came up empty
void video_set_bitrate(int kbps);
void video_scale_bitrate(int num, int den);
void video_enable_idr(int enable);
int video_tune_armed(void);  // /tmp/ka-tune armed=1: the FC taken as armed (bench)
int video_tune_pwr(void);    // /tmp/ka-tune pwr=N: TX power N dBm (13..26) while armed, -1 none
int video_tune_pathb(void);  // /tmp/ka-tune pathb=0: the second TX path off while armed
int  video_kbps(void);      // the encoder's bitrate now
int  video_tgt_fps(void);
int  video_send_start(void);
int  video_send_stop(void);
void video_set_format(int w, int h, int fps, int sensor_fps);
int  video_low_delay_lines(void);        // for camera_set_low_delay_lines
// Strips (KA_CMD_STRIPS): the strips a picture is to be encoded in (0 or 1:
// whole pictures), taken at the next channel; how many it is in now and the
// most this backend encodes (1: none).
void video_set_strips(int n);
void video_set_early_strip_frac(int frac);   // KA_CMD_EARLY_STRIP_FRAC: the early-strip fraction,
// per mille (0: off, else 400..950); a change takes effect at the next picture
void video_set_queue_reorder(int profile); // KA_CMD_QUEUE_REORDER: cross-picture
// queue reorder shadow (0 OFF, the default, today exactly; 1 SHADOW log-only,
// FIFO untouched; above 1 clamps to SHADOW - no actuation in this build); live
int  video_queue_reorder(void);    // the profile now, for the 5 s shadow line
void video_set_predict(int profile); // KA_CMD_PREDICT: predictive MCS shadow
// (0 OFF, the default; 1 SHADOW). The predictor runs on the ground; the air
// unit only records the profile for its log context - no bitrate scale, no
// MCS cap, nothing actuated in this build. Above 1 clamps to SHADOW.
int  video_predict(void);
void video_set_strip_overlap(int rows); // 16/8/0 run102
void video_set_byte_cap(int profile); // KA_CMD_BYTE_CAP: queue-aware byte cap
// shadow (0 OFF, the default, today exactly; 1 SHADOW log-only would-be scale
// grid at strip 0's ring-put, no bitrate scale applied; above 1 clamps to
// SHADOW - no actuation in this build); live
int  video_byte_cap(void);    // 0 OFF 1 SOFT 2 HARD
int  video_byte_cap_scale(void);  // predictive peak scale permille
void video_byte_cap_counts(unsigned *spills, unsigned *pics);
// Take (copy + reset) the 5 s bytecap5s window: whole-picture
// aggregates in every mode, OFF included (the A/B baseline).
void video_byte_cap_window_take(bytecap_window *out);
void video_set_ring_cap(int ms);   // KA_CMD_RING_CAP: the packet ring's age cap, ms
// (0: off, today's depth-only bound; else 4 or 8); live, from the next slice
int  video_ring_cap_ms(void);      // the cap now, for the 5 s timing lines
void video_link_fallback_set(int rung);     // KA_CMD_LINK_FALLBACK: rung 0/1/2, 0xff off (manual restored)
// The one Link Fallback ownership mutex (F3, video/link_fallback.h
// lf_own_*): serialises manual store+ownership check (slow lane)
// against take/restore (urgent lane, link loss, fail-safe) for
// both Ring Cap (video.c) and Link Profile (radio.c). Held only
// for state stores and the cheap effective publish - never across
// an ioctl/printf/roi_update, never in the packet-build path.
void link_fallback_own_lock(void);
void link_fallback_own_unlock(void);
int  video_link_fallback_rung(void);        // the rung now, -1 off (5 s lines)
int  video_link_fallback_trim(void);        // air-local guard trim, permille (1000 none)
int  video_link_fallback_focus(void);       // Link Fallback forces focus QP (R1/R2)
int  video_send_window(void);      // unacknowledged video writes allowed: --bb-window,
// raised to 4 while Ring Cap is on (write_nowait under the same toggle)
void video_strips_link(int up);          // the link lost / found: strips the next ground's to ask for
void video_strips_kestrel_ground(void);  // a kestrel-gnd's command came: time for its strips ask
void video_strips(int *now, int *max);

// What this air app can do (KA_FEAT_* in protocol/kestrel_air.h), announced
// in the version message and every slice header.
uint8_t video_features(void);
