// kestrel_air.h - what kestrel-air puts on the radio for the ground to read:
// the video packet around each slice, and what is ours in it and in the
// messages. The stock air app's layout (reverse-engineered) with kestrel-air's
// additions in bytes the stock app sends as zero. Plain C, no dependencies, so
// a ground (kestrel-gnd) can take this file as it is.
#ifndef KESTREL_AIR_PROTOCOL_H
#define KESTREL_AIR_PROTOCOL_H

#include <stdint.h>

// ---- version and features ---------------------------------------------------
// The version message (ground message 0x04) and every slice header carry the
// tag, the protocol number and the feature bits. A stock air app sends zeros
// there, which is how a ground tells the two apart.
#define KA_PROTOCOL 1
#define KA_TAG      0x4B   // 'K'

#define KA_FEAT_LATINFO       0x01   // header bytes 35..41: the air-side times
#define KA_FEAT_INTRA_REFRESH 0x02   // intra refresh: keyframes only when asked for
#define KA_FEAT_CAM_IMU       0x04   // the camera's own IMU: its samples ride in the video as SEI
#define KA_FEAT_APCLOCK       0x08   // header 26..29 + 2: the radio clock at encoder out, 1/256 ms
#define KA_FEAT_MAXBW         0x10   // takes the ground's bandwidth cap (KA_CMD_MAX_BW)
#define KA_FEAT_FC_IMU        0x20   // the flight controller's IMU instead: MSP_RAW_IMU polled 20 a
                                     // second, its responses relayed to the ground as all others
#define KA_FEAT_864P120       0x40   // 864p120: asked for 1536x864 at 120 (SET_CHN_RES), the camera
                                     // runs a 1536x864 window of its sensor at 120 fps
#define KA_FEAT_PWRLVL        0x80   // TX power (ground command 0x22) takes 150, 200 and 316 mW and
                                     // their AUTO (N + 1: 151, 201, 317) besides stock's 25, 100,
                                     // 500 and AUTO 101, 501: AUTO's top can be set under 500 mW

// Version message: payload byte offsets of what is ours.
#define KA_VER_TAG0   1   // 'K'
#define KA_VER_TAG1   2   // 'A'
#define KA_VER_PROTO  3
#define KA_VER_FEAT   4

// ---- air -> ground messages that are ours -----------------------------------
// What the air unit is and runs, sent after each version message: text,
// "key=value" lines, '\n' after each. Keys: app (kestrel-air), ver (its
// version), os (the fpvOS image), radio (ar_libre), kernel, stock (the stock
// firmware under it, APP_VERSION), board (stock's board type), model, sensor,
// hw (the board-ID version, as in the version message), readout (us: the
// sensor's readout of the picture's rows in the mode running now), exposure
// (us: each row's, as AE has it now), 864p144=1 (it has that mode), 720p90=1
// (it has 1280x720@90; a 1280x720@120 request runs it too), pwr400=1
// (TX power takes 400 mW and its AUTO, 401: a board that goes to 25 dBm),
// strips=N/M (it encodes up to M strips, N now: KA_CMD_STRIPS), cam_ctrl (the camera settings it applies,
// of rotate,scene,ev,wb,wb_lock,sat,contrast,sharpness,3dnr,focus: a ground
// offers only those, and White Balance's Lock current only where listed),
// modes (the live view's sizes and rates it runs, as SET_CHN_RES asks for them:
// "WxH@fps" comma-separated, where not the stock four - 1280x720 and 1920x1080
// at 60 and 120 - and the 864p ones its features say; a ground offers only
// those, and asks for one of them in place of another), run (a number new
// each time kestrel-air starts: a ground sends its settings again when it
// changes), logstream=1 (it streams its log on KA_CMD_LOGS, KA_MSG_LOG
// below), echo=1 (it takes KA_CMD_ECHO: the strip-0 applied-state
// echo TLV below, off at every air start). A key may be missing; a ground that does not know one skips it.
#define KA_MSG_INFO 0x50
// The radio's TDD frame on the radio clock, once a second while known
// (radio/frameclock.c): u8 a generation (new each time the frame's edges are
// counted again), u32 LE the frame (us x 256, whole 0.64 us ticks), u32 LE the
// radio clock (us x 256, modulo the frame) where its video part ends, u8 the
// radio frames a picture would take under a frame lock (0: none here). The
// slices' radio-clock stamps are then on the frame's edges, to some 10-20 us;
// a ground that finds the same edges on its own radio reads the same clock.
#define KA_MSG_FRAME 0x51
// A chunk of the air unit's log (ground/logstream.c), only while the
// ground has it on (KA_CMD_LOGS; it starts off at every air start, so a
// ground that never commands it is sent nothing). Wire v2 (run111;
// v1 had no tail_offset and proof chunks reused the RESYNC flag, so a
// proof could forge resync provenance - C5). Payload:
//   [0]    KA_MSG_LOG
//   [1]    version, 2
//   [2]    flags (KA_LOG_F_*)
//   [3]    0
//   [4..7] run_id u32 LE: the info's run=, this air start's number
//   [8..15] offset u64 LE: the text's place in the log stream. The
//          stream is previous.log then current.log as one sequence,
//          anchored at each catch-up resync (the tail then is
//          previous+current size); it only grows across rotation and
//          truncation until a catch-up resync re-anchors it. A
//          chunk's text follows the chunk before it exactly when its
//          offset is that chunk's offset plus its text length.
//   [16..19] dropped_before u32 LE, saturating: log bytes lost since
//          the last chunk sent (skipped backlog, a chunk the radio
//          would not take after bounded retries, supervisor drops
//          when the supervisor reports them), not a running total;
//          0 in a clean stream. The catch-up bound itself is not
//          dropped: a catch-up resync's first data chunk simply
//          starts near the tail, and its RESYNC provenance says so.
//   [20..27] tail_offset u64 LE: the stream's tail (high-water) as
//          the air knew it when the chunk was sent - declared on
//          every chunk, resync, proof, heartbeat and end included
//          (C3), so a prefix, a mid-catch-up disable or a lost tail
//          chunk cannot grade as complete: completeness needs
//          offset+text reaching a declared tail, not marker pairing.
//   [28..] text, at most 512 bytes, as written but sanitised:
//          printable ASCII and '\n' kept, tab sent as space, every
//          other byte '?'. A partial final line is sent as it stands.
// Flags are distinct provenance, never interchangeable: RESYNC starts
// a (re)anchored or resumed segment at its offset; PROOF answers a
// debounced re-enable at the cursor and starts nothing; HEARTBEAT is
// the 1 Hz zero-text liveness proof while on and idle, at the cursor;
// END closes on disable. All four are zero-text and carry cursor
// (offset) and tail_offset. GAP: bytes were lost before this chunk
// (dropped_before counts them when countable, 0 when not, as in a
// double rotation). CATCHUP: bytes before the resync's declared
// tail. ROTATION: the log rotated or was truncated since the last
// chunk. A proof or heartbeat never carries RESYNC.
// Enable (KA_CMD_LOGS): legacy {0x42,1} - catch-up (the last at most
// 128 KiB of previous+current) on first enable, thereafter resume
// from the retained air cursor: the cursor is kept across a link
// flap and across disable, and a re-enable never rewinds past
// progress already made (C7 flap starvation: restarting catch-up on
// every flap starved the live tail indefinitely). Extended
// {0x42,1,run_id u32 LE,expected u64 LE} - resume from the ground's
// expected offset when run_id is this start's and expected lies
// within the same previous+current pair generation (rewinding to
// expected when the ground is behind the air cursor, skipping ahead
// when it is ahead); a run mismatch or an expected outside the pair
// falls back to catch-up. Disable {0x42,0}: a zero-text END chunk
// best-effort (bounded retries), cursor retained. Anything else is
// garbage: refused loudly, state unchanged. A re-enable while on
// inside the debounce window, with nothing to reposition, is
// answered with a PROOF chunk at the cursor instead of a resync.
// Rate is token-bucketed by Link Fallback rung (12288 B/s at R0 or
// off, 6144 R1, 2048 R2, frame bytes counted, burst 1024; constants
// bench-tunable, LF-off full rate is a policy decision still Alex's,
// logged in the stream stats - C10); backlog past 256 KiB is skipped
// to the last 128 KiB (GAP, dropped_before counts it). A chunk the
// radio would not take is retried at the next wake, bounded, before
// it counts as dropped (C3). While the radio is unconnected nothing
// is sent and the cursor is kept; the ground resumes on link-up
// with its expected offset to cover the gap.
#define KA_MSG_LOG 0x60
#define KA_LOG_VERSION 2
#define KA_LOG_HDR_LEN 28
#define KA_LOG_TEXT_MAX 512
#define KA_LOG_F_CATCHUP   0x01   // catch-up bytes, before the resync's tail
#define KA_LOG_F_GAP       0x02   // bytes were lost before this chunk
#define KA_LOG_F_ROTATION  0x04   // the log rotated or was truncated since the last chunk
#define KA_LOG_F_RESYNC    0x08   // a resync starts here (zero text, offset is the segment start)
#define KA_LOG_F_END       0x10   // the stream ends here (zero text, on disable)
#define KA_LOG_F_PROOF     0x20   // debounced-enable proof at the cursor (zero text, NOT a resync)
#define KA_LOG_F_HEARTBEAT 0x40   // idle liveness proof at the cursor (zero text, 1 Hz while on)
#define KA_LOG_CAPABILITY "logstream=1\n"

// ---- ground -> air commands that are ours ------------------------------------
#define KA_CMD_MAX_KBPS 0x40   // u32 LE: video bitrate cap in kbps, 0 = none
#define KA_CMD_MAX_BW   0x41   // u8: video link bandwidth cap in MHz (20, or 40/0 = none)
#define KA_CMD_LOGS     0x42   // the air log stream (KA_MSG_LOG): {0x42,1} legacy enable
                               // (catch-up, then resume the retained cursor), {0x42,1,
                               // run_id u32 LE, expected u64 LE} extended enable (resume
                               // from the ground's expected offset if same run and within
                               // the pair, else catch-up), {0x42,0} disable; anything else
                               // is garbage, refused loudly, state unchanged. Starts off
                               // at every air start; an air unit that streams says
                               // logstream=1 in its info (KA_MSG_INFO). Only the P1/AR9311
                               // build compiles the streamer in; on the Lite the command
                               // is inert (refused, nothing streams - C24).
#define KA_CMD_MAX_EXP  0x43   // u32 LE: the auto exposure's longest exposure in us, 0 = none
                               // (the camera's own); an air unit that takes it says maxexp=1
                               // in its info (KA_MSG_INFO)
#define KA_CMD_STRIPS   0x44   // u8: strips a picture is encoded in (KA_SLICE_STRIP), 0 or 1:
                               // whole pictures; an air unit that has them says strips=N/M in
                               // its info, and goes back to whole pictures when the link drops
#define KA_CMD_ANTIFLICKER 0x45 // u8: the mains frequency the auto exposure avoids banding
                               // under, 50 or 60 (Hz), 0 = none; an air unit that takes it says
                               // antiflicker=1 in its info. An exposure longer than a mains
                               // half-period (10 ms, 8.33 ms) is shortened to whole ones, the
                               // gain making up the rest; a shorter one is left as it is
#define KA_CMD_EARLY_STRIP_FRAC 0x46 // u32 LE: the early-strip fraction, per mille (0: off,
                               // else 550..850, default 650): how far into each strip the
                               // encoder starts on it. An air unit that takes it says
                               // earlyfrac=1 in its info (KA_MSG_INFO); a change takes
                               // effect at the next picture (the encoder channel is
                               // recreated, as a Strips change is).
// Reserved, never reused (run 97 prune; ground/reserved.h): 0x47
// genlock, 0x48 TDD phase, 0x4b camera lock, 0x4d binning filter,
// 0x4e binned 544, 0x4f debug540, 0x54 RDO skip, 0x55 strip shape,
// 0x56 loop filter, 0x58 strip geom, 0x59 search prune, 0x5b chroma
// QP. Deleted air-side: nothing actuates, no info key advertises
// them. A ground that still sends one gets its standard value
// accepted as a no-op and anything else refused. (0x57 HTS poke and
// 0x5a strip overlap are live commands below, not reserved.)
#define KA_CMD_RING_CAP 0x49   // u32 LE: Ring Cap, the age bound on the air unit's packet
                               // ring in ms (0: off, the default and today's depth-only
                               // bound; else 4 or 8). Past the cap the encoder's input
                               // pauses until the ring drains, and a picture whose head
                               // slice is over 25 ms old is dropped whole. An air unit
                               // that takes it says ringcap=1 in its info (KA_MSG_INFO);
                               // it starts off at every start, so a ground that never
                               // sends it leaves today's behaviour. 0x49 is the next free
                               // command (0x40..0x48 are taken).
#define KA_CMD_LINK_PROFILE 0x4a // u8: the ground's Link Profile (0 LOW LATENCY,
                               // 1 BALANCED, 2 QUALITY), for this unit's radio:
                               // kestrel-air switches its Open8030 radio to the
                               // same-numbered profile in its config (request
                               // 0x0c5a0038), where only the resend cap differs -
                               // LOW LATENCY bounds a broadcast stall at 2 TDD
                               // frames (off 4), the others are uncapped stock.
                               // An air unit that takes it says retxcap=1 in its
                               // info (KA_MSG_INFO; only with an Open8030 radio);
                               // its radio starts on BALANCED at every start, so
                               // a ground that never sends it leaves today's
                               // behaviour. 0x4a is the next free command
                               // (0x40..0x49 are taken).

#define KA_CMD_CODEC_CLOCK 0x52 // u16 LE MHz: the Wave521C codec clock
                               // (VIDEO > Codec Clock; 0 = bootloader
                               // rate, the default and today's
                               // behaviour, else 300/400/500/600).
                               // Vendor change_clock caps at 300
                               // ("over signoff") and never changes
                               // the mux; fpvOS wave5 codec_clock_mhz
                               // writes sel/div directly (300=
                               // adc600/2, 400=fix400, 500=fix500,
                               // 600=adc600). Live, starts at 0 every
                               // start, temperature logged while
                               // raised and reverted to 300 at
                               // 100 C. An air unit that takes it
                               // says codecclock=1 in its info.
                               // 0x52 is the next free command
                               // (0x40..0x51 are taken).
#define KA_CMD_LINK_FALLBACK 0x4c // u8 rung 0/1/2, 0xff off: Link Fallback's ladder
                               // (VIDEO > Link Fallback; src/video/link_fallback.h). The
                               // ground computes a signal score and steps
                               // share/resend cap/Ring Cap/focus QP between
                               // R0 Full, R1 Cruise and R2 Weak; LOCK R0 locks
                               // R0. Fire-and-forget, refreshed at 1 Hz; on
                               // 5 s of silence the air unit falls to the
                               // R2-equivalent fail-safe, on link loss or
                               // 0xff it restores the manual Ring Cap/Link
                               // Profile/focus/share exactly. Starts off at
                               // every start. An air unit that takes it says
                               // linkfallback=1 in its info and also the
                               // pre-rename race=1 token, so old ground still
                               // actuates it (only with an Open8030 radio:
                               // the score and resend cap need it).
                               // 0x4c is the next free command (0x40..0x4b
                               // are taken).
#define KA_LINK_FALLBACK_CAPABILITY "linkfallback=1\n"
#define KA_LINK_FALLBACK_LEGACY_CAPABILITY "race=1\n"

#define KA_CMD_HTS_POKE 0x57 // TEMPORARY bench (run 62, HTS trim
                               // stage 1; remove with the stage-2
                               // driver setting): u16 LE sensor
                               // HTS, 2240 (default/normal) down to
                               // 1960 in 40 steps, whitelist only.
                               // VIDEO > HTS Poke shortens the
                               // SC231AI's line blanking live over
                               // I2C (0x320c/d) with VTS raised
                               // through the writable-VBLANK path
                               // to hold 60 fps; readout falls
                               // ~0.29 ms a step at the bottom row.
                               // Session-only ground-side, never
                               // saved or resent; 2240 at every
                               // air start. 1080p60 sc231ai only.
                               // An air unit
                               // that takes it says htspoke=1 in
                               // its info (sc231ai only). 0x57 is
                               // the next free command after Loop
                               // Filter's 0x56.
#define KA_CMD_QUEUE_REORDER 0x5c // u8 profile: VIDEO > Queue
                               // Reorder (run 66, shadow
                               // stage Q0). 0 OFF (the
                               // default, today exactly),
                               // 1 SHADOW: log-only ring-
                               // composition snapshots at
                               // strip 0/1 put, FIFO
                               // untouched, no header byte
                               // changed. Actuation profiles
                               // do not exist in this build;
                               // above 1 clamps to SHADOW.
                               // Starts OFF every start. An
                               // air unit that takes it says
                               // qreorder=1 in its info.
                               // 0x5c is the next free command
                               // after Chroma QP's 0x5b.
#define KA_CMD_PREDICT 0x5d // u8 profile: VIDEO > Predictive
                               // MCS (run 66, shadow stage
                               // P1). 0 OFF (the default),
                               // 1 SHADOW. The predictor runs
                               // on the ground; the air unit
                               // only records the profile
                               // for its log context - no
                               // bitrate scale, no MCS cap,
                               // nothing actuated. Above 1
                               // clamps to SHADOW. Starts OFF
                               // every start. An air unit
                               // that takes it says
                               // predict=1 in its info. 0x5d
                               // is the next free command
                               // after Queue Reorder's 0x5c.
#define KA_CMD_BYTE_CAP 0x5e // u8 profile: VIDEO > Byte Cap
                               // (run 68, shadow stage).
                               // 0 OFF (the default, today
                               // exactly), 1 SHADOW: log-only
                               // would-be scale grid from
                               // eff-age at strip 0's ring-
                               // put, joined to the picture's
                               // bytes/queue realised. No
                               // bitrate scale is applied;
                               // actuation profiles do not
                               // exist in this build, above
                               // 1 clamps to SHADOW. Starts
                               // OFF every start. An air unit
                               // that takes it says
                               // bytecap=1 in its info. 0x5e
                               // is the next free command
                               // after Predictive MCS's 0x5d.
#define KA_CMD_ECHO 0x5f // u8 0/1: the strip-0 applied-state echo
                               // (run114, shadow): while on, the first
                               // slice of each picture (slice index 0,
                               // strip or whole) carries extras of 20
                               // bytes - ECHO, XOR, TOTAL in that
                               // order - else extras stay 12, byte-
                               // identical to before. Starts OFF at
                               // every air start; an air unit that
                               // takes it says echo=1 in its info.
                               // Shadow only: it changes no control
                               // behaviour, it proves per picture what
                               // dispatch completed (below) and what
                               // Link Fallback / Byte Cap state ran.
                               // 0x5f is the next free command (0x40..
                               // 0x5e are taken or reserved).
#define KA_ECHO_CAPABILITY "echo=1\n"
#define KA_CMD_BITRATE_SHARE 0x53 // u32 LE permille: VIDEO > Bitrate
                               // Share, the A/B test setting (run 44).
                               // 0 = CURRENT (the default: today's
                               // strategy share x82 and fps
                               // coefficient exactly); else a flat
                               // share of throughput (menu 500/420/
                               // 360, the Link Fallback rung shares) bypassing
                               // strategy/x82/fps_coef, capped at
                               // today's share at the current MCS so
                               // it never raises the target. Link Fallback
                               // rungs win while active; Max Bitrate
                               // and 40 Mbps still bind. Starts at 0
                               // every start. An air unit that takes
                               // it says bitrateshare=1 in its info.
                               // 0x53 is the next free command
                               // (0x40..0x52 are taken; 0x50/0x51 are
                               // KA_MSG_INFO/FRAME).

// ---- the video packet ----------------------------------------------------------
// 00 00 00 01 | header (42) | extras (12, or 20 on a picture's first
// slice while KA_CMD_ECHO is on) | slice | ee 29 55 9f
#define KA_PKT_START    4
#define KA_HDR_LEN      42
#define KA_EXT_LEN      12   // extras without the echo: XOR, TOTAL
#define KA_EXT_LEN_ECHO 20  // first slice, echo on: ECHO, XOR, TOTAL
#define KA_TRAILER_LEN  4
#define KA_PKT_OVERHEAD (KA_PKT_START + KA_HDR_LEN + KA_EXT_LEN + KA_TRAILER_LEN)
#define KA_PKT_OVERHEAD_ECHO (KA_PKT_START + KA_HDR_LEN + KA_EXT_LEN_ECHO + KA_TRAILER_LEN)

// Header byte offsets (from the header's first byte, after the start code).
#define KA_H_MAGIC    0    // 0x80
#define KA_H_SUM      1    // sum of bytes 2..41
#define KA_H_APFRAC   2    // ours: the radio clock's sub-ms part, 1/256 ms (KA_FEAT_APCLOCK)
#define KA_H_TYPE     3    // picture type (keyframe)
#define KA_H_LEN      4    // u32 LE: the slice's length (with any SEI after it)
#define KA_H_STRIP_OV 8    // ours, a strip's (KA_SLICE_STRIP): the rows it codes past each of
                           // its joins - its first ones (but the top strip's) and its last
                           // ones (but the bottom strip's) are the next strip's, not shown
#define KA_H_FPS      9    // encoded frame rate
#define KA_H_PROTO    10   // ours: KA_PROTOCOL
#define KA_H_FEAT     11   // ours: KA_FEAT_* bits
#define KA_H_PIC      12   // u16 LE: picture number
#define KA_H_WIDTH    14   // u16 LE
#define KA_H_HEIGHT   16   // u16 LE
#define KA_H_PTS      18   // u64 LE: capture time, us (MPP clock, CLOCK_MONOTONIC)
#define KA_H_RADIO_MS 26   // u32 LE: the radio clock, ms (with KA_FEAT_APCLOCK: at encoder out)
#define KA_H_CAP_MS   30   // ms from capture to the packet being built
#define KA_H_EXT_LEN  31   // the extras' length: KA_EXT_LEN, or KA_EXT_LEN_ECHO
#define KA_H_SLICE    32   // slice index | KA_SLICE_MORE | KA_SLICE_LAST | KA_SLICE_STRIP
#define KA_H_TAG      33   // ours: KA_TAG
#define KA_H_SET_FPS  34   // the configured frame rate
// Ours (KA_FEAT_LATINFO), each a u16 LE in 10 us units, clipped to 65535:
#define KA_H_T_ENC    35   // capture -> out of the encoder
#define KA_H_T_QUEUE  37   // waiting in the air's packet ring
#define KA_H_T_WRITE  39   // the previous slice's write to the radio
#define KA_H_DEPTH    41   // u8: slices in the ring behind this one (clipped to 255)

#define KA_SLICE_INDEX 0x1f
#define KA_SLICE_MORE  0x20
#define KA_SLICE_LAST  0x40
// Ours: the slice is a strip of the picture, its index the strip's - each
// strip its own stream (its own parameter sets, a picture of the strip's
// rows), strips top to bottom, the picture's number shared. Only to a ground
// that asked for strips (KA_CMD_STRIPS).
#define KA_SLICE_STRIP 0x80

// The extras, TLVs [len incl. these 2] [id] [data]: without the echo
// 06 02 <XOR32 of the slice>, 06 01 <bytes sent since link-up>; with
// it, on the first slice only, the 8-byte ECHO TLV first (a ground
// walking TLVs must meet it before XOR), then XOR and TOTAL as above.
// ECHO data: seq u8, cmd u8, hash16 LE, state u16 LE - the last
// recordable command whose dispatch completed this air start (KA
// commands 0x40..0x5e except KA_CMD_LOGS and KA_CMD_LINK_FALLBACK;
// dispatch-completed, not actuated: a handler that defers work has
// only been entered and returned from), its frame's seq, and a hash
// of cmd||payload as received (ground/echo.h). State: bits 0..9 the
// Byte Cap scale minus 250 (scale clamped 250..1000 permille), bits
// 10..11 the Link Fallback rung (0/1/2, 3 off), bit 12 its fail-safe
// active, bits 13..14 the Byte Cap profile (0/1/2), bit 15 valid: a
// recordable dispatch has completed; while clear seq/cmd/hash are 0
// and only the state bits mean anything.
#define KA_EXT_XOR   0x02
#define KA_EXT_TOTAL 0x01
#define KA_EXT_ECHO  0x03
#define KA_ECHO_TLV_LEN 8

// The extras' checksum of the slice: XOR of its little-endian u32 words, then
// of the bytes left over.
static inline uint32_t ka_xor32(const uint8_t *b, uint32_t n) {
    uint32_t x = 0;
    for (uint32_t i = 0; i + 4 <= n; i += 4)
        x ^= (uint32_t)b[i] | (uint32_t)b[i + 1] << 8 | (uint32_t)b[i + 2] << 16 | (uint32_t)b[i + 3] << 24;
    for (uint32_t i = n & ~3u; i < n; i++) x ^= b[i];
    return x;
}

// The header's checksum byte: the sum of bytes 2..41.
static inline uint8_t ka_hdr_sum(const uint8_t *h) {
    uint8_t s = 0;
    for (int i = KA_H_APFRAC; i < KA_HDR_LEN; i++) s += h[i];
    return s;
}

// A time in 10 us units into a LE u16, clipped.
static inline void ka_put_t10(uint8_t *p, uint64_t t10) {
    uint64_t v = t10 > 65535 ? 65535 : t10;
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

#endif
