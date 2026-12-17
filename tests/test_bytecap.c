#include "check.h"
#include <string.h>
#include "video/bytecap.h"
#include "video/pktsize.h"

void test_bytecap(void) {
    // Profile clamp: OFF/SOFT/HARD actuate; garbage -> OFF.
    CHECK(bytecap_clamp(-1) == 0 && bytecap_clamp(0) == 0);
    CHECK(bytecap_clamp(1) == 1 && bytecap_clamp(2) == 2 && bytecap_clamp(9) == 0);
    // Generated domain header (src/setting_domains_air.h, from
    // the gnd descriptor; regen diff gate is gen_setting_domains.py
    // --check in kestrel-gnd): six domains, identity-else-0, wire
    // codes golden-pinned, ground-only rows carry no sky cmd.
    CHECK(KA_SETTING_BYTE_CAP_COUNT == 3 && KA_SETTING_STRIP_OVERLAP_COUNT == 3 &&
          KA_SETTING_E2E_TS_COUNT == 3 && KA_SETTING_QUEUE_REORDER_COUNT == 2 &&
          KA_SETTING_PREDICT_MCS_COUNT == 2 && KA_SETTING_DECODE_DEFER_COUNT == 2);
    CHECK(KA_SETTING_BYTE_CAP_SKY_CMD == 0x5e && KA_SETTING_STRIP_OVERLAP_SKY_CMD == 0x5a &&
          KA_SETTING_QUEUE_REORDER_SKY_CMD == 0x5c && KA_SETTING_PREDICT_MCS_SKY_CMD == 0x5d &&
          KA_SETTING_E2E_TS_SKY_CMD == -1 && KA_SETTING_DECODE_DEFER_SKY_CMD == -1);
    CHECK(ka_setting_strip_overlap_coerce(2) == 2 && ka_setting_strip_overlap_coerce(9) == 0 &&
          ka_setting_e2e_ts_coerce(2) == 2 && ka_setting_queue_reorder_coerce(2) == 0 &&
          ka_setting_predict_mcs_coerce(1) == 1 && ka_setting_decode_defer_coerce(-1) == 0);
    CHECK(!strcmp(ka_setting_byte_cap_labels[1], "SOFT") &&
          !strcmp(ka_setting_byte_cap_capability, "bytecap") &&
          ka_setting_e2e_ts_capability == 0);
    // Strip Overlap rows map (commands.c 0x5a): index by coerced
    // profile into {16,8,0} - sound only while generated vals
    // are 0/1/2 in label order "16"/"8"/"0"; pin both here so a
    // regen that reorders the domain fails this test, not the
    // flight. Garbage coerces to 0 (16 rows), never 2 (0 rows).
    CHECK(ka_setting_strip_overlap_vals[0] == 0 &&
          ka_setting_strip_overlap_vals[1] == 1 &&
          ka_setting_strip_overlap_vals[2] == 2 &&
          !strcmp(ka_setting_strip_overlap_labels[0], "16") &&
          !strcmp(ka_setting_strip_overlap_labels[1], "8") &&
          !strcmp(ka_setting_strip_overlap_labels[2], "0"));
    CHECK(ka_setting_strip_overlap_coerce(0) == 0 &&
          ka_setting_strip_overlap_coerce(1) == 1 &&
          ka_setting_strip_overlap_coerce(-1) == 0 &&
          ka_setting_strip_overlap_coerce(9) == 0);
    CHECK(bytecap_frame_cap_bytes(40000, 60) == 74999);
    CHECK(bytecap_peak_scale(75000, 75000, 2) == 1000);
    CHECK(bytecap_peak_scale(150000, 75000, 1) == 700);
    CHECK(bytecap_peak_scale(150000, 75000, 2) == 500);
    CHECK(bytecap_peak_scale(1000000, 75000, 2) == 250);

    // Grid shape: knee {2,4,6} x floor {500,700}, headline 4/700.
    CHECK(BYTECAP_CELLS == 6 && BYTECAP_HEADLINE == 3);
    CHECK(bytecap_knee_ms(0) == 2 && bytecap_knee_ms(2) == 4 && bytecap_knee_ms(5) == 6);
    CHECK(bytecap_floor(0) == 500 && bytecap_floor(1) == 700 &&
          bytecap_floor(BYTECAP_HEADLINE) == 700);

    // At/under the knee nothing binds, any cell.
    for (int c = 0; c < BYTECAP_CELLS; c++) {
        CHECK(bytecap_scale_us(0, c) == 1000);
        CHECK(bytecap_scale_us(bytecap_knee_ms(c) * 1000, c) == 1000);
        CHECK(!bytecap_binds(bytecap_scale_us(bytecap_knee_ms(c) * 1000, c)));
    }
    // Just past the knee it binds once a whole permille is
    // owed (300 permille over 8 ms: 1 us past owes none yet).
    CHECK(bytecap_scale_us(4001, BYTECAP_HEADLINE) == 1000);
    CHECK(bytecap_binds(bytecap_scale_us(4100, BYTECAP_HEADLINE)));
    // Linear to the floor at 12 ms, the floor past it.
    CHECK(bytecap_scale_us(8000, BYTECAP_HEADLINE) == 850);   // 4->12, half of 300
    CHECK(bytecap_scale_us(12000, BYTECAP_HEADLINE) == 700);
    CHECK(bytecap_scale_us(60000, BYTECAP_HEADLINE) == 700);
    CHECK(bytecap_scale_us(12000, 0) == 500);                  // knee 2, floor 500
    CHECK(bytecap_scale_us(7000, 0) == 750);                   // 2->12, half of 500
    CHECK(bytecap_scale_us(9000, 5) == 850);                   // knee 6, floor 700, half
    // A wider knee / higher floor never asks for less at one eff-age.
    for (int64_t eff = 0; eff <= 20000; eff += 500) {
        CHECK(bytecap_scale_us(eff, 0) <= bytecap_scale_us(eff, 1));
        CHECK(bytecap_scale_us(eff, 1) <= bytecap_scale_us(eff, 3));
        CHECK(bytecap_scale_us(eff, 3) <= bytecap_scale_us(eff, 5));
    }
    // Unknown eff-age (no fresh chip) reads 1000: the caller
    // counts it invalid, it must never bind as if empty/full.
    for (int c = 0; c < BYTECAP_CELLS; c++)
        CHECK(bytecap_scale_us(-1, c) == 1000);

    // 5 s effectiveness line: mode names (profile 2 is HARD,
    // running), floor/bind counting, OFF baseline.
    CHECK(!strcmp(bytecap_mode_name(0), "OFF"));
    CHECK(!strcmp(bytecap_mode_name(1), "SOFT"));
    CHECK(!strcmp(bytecap_mode_name(2), "HARD"));
    CHECK(!strcmp(bytecap_mode_name(9), "OFF"));
    CHECK(bytecap_peak_floor(0) == 1000 && bytecap_peak_floor(1) == 700 &&
          bytecap_peak_floor(2) == 250);
    {
        bytecap_window w; bytecap_win_reset(&w);
        const int cap = 75000;
        // HARD: under cap (no bind), 2x cap (bind, scale 500,
        // no floor), 10x cap (bind at the 250 floor).
        const int pics[3] = {50000, 150000, 750000};
        for (int i = 0; i < 3; i++) {
            bytecap_pic pic = { .pic_bytes = pics[i],
                .frame_cap_bytes = cap,
                .scale_permille = bytecap_peak_scale(pics[i], cap, 2),
                .cap_kbps = 40000, .thr_kbps = 40000,
                .avg_pre_peak_kbps = 20000, .tgt_kbps = 10000 };
            bytecap_win_add(&w, 2, &pic);
        }
        CHECK(w.pics == 3 && w.spills == 2 && w.cap_binds == 2 &&
              w.floor_hits == 1 && w.scale_min == 250);
        CHECK(w.max_bytes == 750000);
        bytecap_window w20; bytecap_win_reset(&w20);
        for (int i = 1; i <= 20; i++) {
            bytecap_pic pic = { .pic_bytes = i * 1000,
                .frame_cap_bytes = cap, .scale_permille = 1000 };
            bytecap_win_add(&w20, 2, &pic);
        }
        // Same index convention as tstat_pct_sorted.
        CHECK(bytecap_win_p95(&w20) == 19000);
        w.carry_drops = 2;   // lost frame_ends in the window (L14)
        char line[512];
        bytecap_format_5s(line, sizeof(line), 2, 5000, 60, &w, 250,
                          9000, 3, 7, 12345);
        CHECK(strstr(line, "bytecap5s mode=HARD running=2") == line);
        CHECK(strstr(line, "cap_kbps_mean=40000") &&
              strstr(line, "avg_pre_peak_kbps_mean=20000") &&
              strstr(line, "spills=2/3") &&
              strstr(line, "floor_hits=1 cap_binds=2") &&
              strstr(line, "ring_p95=3 ring_max=7") &&
              strstr(line, "carry_drops=2"));
    }
    {
        // SOFT floor hit at 700; OFF: scale 1000, no binds or
        // floor hits, would-spill still counted, line emitted.
        bytecap_window w; bytecap_win_reset(&w);
        bytecap_pic soft = { .pic_bytes = 300000, .frame_cap_bytes = 75000,
            .scale_permille = bytecap_peak_scale(300000, 75000, 1) };
        bytecap_win_add(&w, 1, &soft);
        CHECK(w.floor_hits == 1 && w.cap_binds == 1 && w.scale_min == 700);
        bytecap_win_reset(&w);
        bytecap_pic off = { .pic_bytes = 150000, .frame_cap_bytes = 75000,
            .scale_permille = bytecap_peak_scale(150000, 75000, 0),
            .cap_kbps = 40000, .thr_kbps = 40000,
            .avg_pre_peak_kbps = 28000, .tgt_kbps = 28000 };
        bytecap_win_add(&w, 0, &off);
        CHECK(w.spills == 1 && w.cap_binds == 0 && w.floor_hits == 0 &&
              w.scale_min == 1000);
        char line[512];
        bytecap_format_5s(line, sizeof(line), 0, 5000, 60, &w, 1000,
                          28000, -1, -1, -1);
        CHECK(strstr(line, "bytecap5s mode=OFF running=0") == line);
        CHECK(strstr(line, "scale_mean=1000 scale_min=1000 scale_now=1000"));
        CHECK(strstr(line, "floor_hits=0 cap_binds=0"));
        CHECK(strstr(line, "carry_drops=0"));
        // Empty window still formats (link down / no pictures).
        bytecap_win_reset(&w);
        bytecap_format_5s(line, sizeof(line), 0, 5000, 60, &w, 1000,
                          0, -1, -1, -1);
        CHECK(strstr(line, "spills=0/0") && strstr(line, "scale_mean=1000"));
    }

    // Picture-byte accumulator (L14): complete pictures are
    // byte-identical to the old bare counter; a lost frame_end
    // drops the partial at the next picture's id boundary
    // instead of inflating it; reset (profile change / venc
    // recreate) clears partial + earned scale, keeps the
    // cumulative carry count.
    {
        bytecap_accum a; bytecap_accum_init(&a);
        CHECK(a.scale_permille == 1000 && !a.open &&
              bytecap_accum_carry_drops(&a) == 0);
        // Complete picture, 4 strips of one pts: no carry, total
        // exact, scale earned at finish (2x cap SOFT -> 700).
        CHECK(bytecap_accum_add(&a, 1000, 40000) == 0);
        CHECK(bytecap_accum_add(&a, 1000, 40000) == 0);
        CHECK(bytecap_accum_add(&a, 1000, 40000) == 0);
        CHECK(bytecap_accum_add(&a, 1000, 30000) == 0);
        CHECK(bytecap_accum_finish(&a, 75000, 1) == 150000);
        CHECK(a.scale_permille == 700 && !a.open && a.bytes == 0);
        // Next complete picture under cap re-earns 1000.
        CHECK(bytecap_accum_add(&a, 2000, 50000) == 0);
        CHECK(bytecap_accum_finish(&a, 75000, 1) == 50000);
        CHECK(a.scale_permille == 1000);
        // Lost frame_end: picture 3000 partial (2 strips), then
        // 4000 arrives - partial dropped+counted, 4000's total
        // is its own bytes only, scale from 4000 alone.
        CHECK(bytecap_accum_add(&a, 3000, 60000) == 0);
        CHECK(bytecap_accum_add(&a, 3000, 60000) == 0);
        CHECK(bytecap_accum_add(&a, 4000, 50000) == 1);
        CHECK(bytecap_accum_carry_drops(&a) == 1);
        CHECK(bytecap_accum_add(&a, 4000, 25000) == 0);
        CHECK(bytecap_accum_finish(&a, 75000, 1) == 75000);
        CHECK(a.scale_permille == 1000);   // not priced on 195000
        // Boundary after a finished picture is not a carry,
        // however far the id jumps.
        CHECK(bytecap_accum_add(&a, 9000, 10000) == 0);
        CHECK(bytecap_accum_finish(&a, 75000, 2) == 10000);
        CHECK(bytecap_accum_carry_drops(&a) == 1);
        // Constant id (pts stuck at 0): no boundary ever fires,
        // old carry behaviour, never a false drop.
        CHECK(bytecap_accum_add(&a, 0, 60000) == 0);
        CHECK(bytecap_accum_add(&a, 0, 60000) == 0);
        CHECK(bytecap_accum_finish(&a, 75000, 1) == 120000);
        CHECK(a.scale_permille == 700);   // 75000*1000/120000=625 -> floor
        CHECK(bytecap_accum_carry_drops(&a) == 1);
        // Reset mid-picture (recreate/profile): partial gone
        // without a carry count, stale scale cleared to 1000,
        // cumulative carry_drops kept.
        CHECK(bytecap_accum_add(&a, 5000, 60000) == 0);
        bytecap_accum_reset(&a);
        CHECK(!a.open && a.bytes == 0 && a.scale_permille == 1000);
        CHECK(bytecap_accum_carry_drops(&a) == 1);
        // First picture after reset starts clean even reusing
        // the pre-reset id (recreate may restart pts).
        CHECK(bytecap_accum_add(&a, 5000, 50000) == 0);
        CHECK(bytecap_accum_finish(&a, 75000, 1) == 50000);
        CHECK(a.scale_permille == 1000);
        // OFF finish: scale 1000 by fiat, total still exact.
        CHECK(bytecap_accum_add(&a, 6000, 150000) == 0);
        CHECK(bytecap_accum_finish(&a, 75000, 0) == 150000);
        CHECK(a.scale_permille == 1000);
    }

    // Packet cliff (pktsize.h): 10,213 data bytes a write, KA
    // overhead 62, so the payload cliff is 10,151 slice bytes.
    // Run114 echo first slice: extras 20, overhead 70, cliff
    // 10,143 - a 10,144..10,151-byte first slice crosses only
    // while the echo is on.
    CHECK(PKTSIZE_WRITE_MAX == 10213 && PKTSIZE_OVERHEAD == 62);
    CHECK(PKTSIZE_OVERHEAD_ECHO == 70);
    CHECK(pktsize_overhead_for_ext(12) == 62);
    CHECK(pktsize_overhead_for_ext(20) == 70);
    CHECK(pktsize_overhead_for_ext(13) == -1);
    CHECK(pktsize_payload_cliff(62) == 10151);
    CHECK(pktsize_payload_cliff(70) == 10143);
    CHECK(pktsize_writes(0) == 0 && pktsize_writes(-5) == 0);
    CHECK(pktsize_writes(1) == 1 && pktsize_writes(10213) == 1);
    CHECK(pktsize_writes(10214) == 2 && pktsize_writes(20426) == 2);
    CHECK(pktsize_writes(20427) == 3);
    CHECK(!pktsize_crosses(10151 + PKTSIZE_OVERHEAD));
    CHECK(pktsize_crosses(10152 + PKTSIZE_OVERHEAD));
    CHECK(!pktsize_crosses(10143 + PKTSIZE_OVERHEAD_ECHO));
    CHECK(pktsize_crosses(10144 + PKTSIZE_OVERHEAD_ECHO));
    CHECK(pktsize_tail_bytes(10213) == 0);
    CHECK(pktsize_tail_bytes(10300) == 87);
    CHECK(pktsize_tail_bytes(20426) == 10213);
    CHECK(pktsize_tail_bytes(20427) == 1);

    // ByteCap accounting at ext 20 (video.c HDR+ext+plen+4): an
    // echo picture's first slice prices 8 bytes more than the
    // same slice at ext 12, and the picture total/scale earn on
    // bytes actually sent.
    {
        bytecap_accum e;
        bytecap_accum_init(&e);
        const int hdr = 4 + 42;
        bytecap_accum_add(&e, 7000, hdr + 20 + 10000 + 4);  // strip 0, echo
        bytecap_accum_add(&e, 7000, hdr + 12 + 10000 + 4);  // strip 1
        CHECK(bytecap_accum_finish(&e, 100000, 2) ==
              2 * (hdr + 10000 + 4) + 20 + 12);
    }
}
