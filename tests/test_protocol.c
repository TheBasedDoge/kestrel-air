#include <string.h>

#include "check.h"
#include "kestrel_air.h"

void test_protocol(void) {
    uint8_t h[KA_HDR_LEN];
    memset(h, 0, sizeof(h));
    CHECK(ka_hdr_sum(h) == 0);
    h[KA_H_MAGIC] = 0x80;
    h[KA_H_SUM] = 0x55;                       // neither counts
    h[KA_H_APFRAC] = 0x10;
    h[KA_H_DEPTH] = 0xf5;
    CHECK(ka_hdr_sum(h) == (uint8_t)(0x10 + 0xf5));

    uint8_t t[2];
    ka_put_t10(t, 0x1234);
    CHECK(t[0] == 0x34 && t[1] == 0x12);
    ka_put_t10(t, 70000);                     // clipped
    CHECK(t[0] == 0xff && t[1] == 0xff);

    const uint8_t b[7] = { 1, 2, 3, 4, 0x10, 0x20, 0x30 };
    CHECK(ka_xor32(b, 4) == 0x04030201u);
    CHECK(ka_xor32(b, 7) == (0x04030201u ^ 0x10 ^ 0x20 ^ 0x30));
    CHECK(ka_xor32(b, 0) == 0);

    // The layout adds up: the last header byte is the last offset.
    CHECK(KA_H_DEPTH == KA_HDR_LEN - 1);
    CHECK(KA_PKT_OVERHEAD == 62);
    // Run114 echo: first-slice extras 20 (ECHO,XOR,TOTAL), packet
    // overhead 70; KA_CMD_ECHO takes 0x5f, past Byte Cap's 0x5e.
    CHECK(KA_EXT_LEN == 12 && KA_EXT_LEN_ECHO == 20);
    CHECK(KA_PKT_OVERHEAD_ECHO == 70 && KA_ECHO_TLV_LEN == 8);
    CHECK(KA_EXT_ECHO == 0x03 && KA_EXT_XOR == 0x02 && KA_EXT_TOTAL == 0x01);
    CHECK(KA_CMD_ECHO == 0x5f);
    CHECK(strcmp(KA_ECHO_CAPABILITY, "echo=1\n") == 0);

    // Our ground commands: one each, none reused (0x50/0x51 are the
    // air's KA_MSG_INFO/FRAME). Echo (0x5f) is the last; the next
    // one takes 0x60's neighbour past KA_MSG_LOG, audited then.
    // The pruned codes (0x47, 0x48, 0x4b, 0x4d, 0x4e, 0x4f,
    // 0x54-0x56, 0x58, 0x59, 0x5b) are reserved, never reused: no
    // defines exist for them (ground/reserved.h). 0x57 HTS poke
    // and 0x5a strip overlap are live, not reserved.
    CHECK(KA_CMD_MAX_KBPS == 0x40 && KA_CMD_MAX_BW == 0x41 && KA_CMD_LOGS == 0x42 &&
          KA_CMD_MAX_EXP == 0x43 && KA_CMD_STRIPS == 0x44 && KA_CMD_ANTIFLICKER == 0x45 &&
          KA_CMD_EARLY_STRIP_FRAC == 0x46 && KA_CMD_RING_CAP == 0x49 &&
          KA_CMD_LINK_PROFILE == 0x4a && KA_CMD_LINK_FALLBACK == 0x4c &&
          KA_CMD_CODEC_CLOCK == 0x52 && KA_CMD_BITRATE_SHARE == 0x53 &&
          KA_CMD_HTS_POKE == 0x57 && KA_CMD_QUEUE_REORDER == 0x5c &&
          KA_CMD_PREDICT == 0x5d && KA_CMD_BYTE_CAP == 0x5e);
    // Run108 rename: dual capability advertisement keeps old ground
    // actuating new air; the command byte above is unchanged.
    CHECK(strcmp(KA_LINK_FALLBACK_CAPABILITY, "linkfallback=1\n") == 0);
    CHECK(strcmp(KA_LINK_FALLBACK_LEGACY_CAPABILITY, "race=1\n") == 0);
    // The log stream (run110, wire v2 run111): KA_MSG_LOG is ours
    // air->ground, past the command range; KA_CMD_LOGS (0x42,
    // above) is live, not reserved. Flags are one bit each, and
    // PROOF/HEARTBEAT are distinct from RESYNC (C5/C2): a proof
    // can never forge resync provenance. Header v2 declares
    // tail_offset after dropped_before (C3). Lite prune (C24) is
    // a build-graph check in the Makefile test target: no
    // logstream object in the hisilicon graph, present in ar9311.
    CHECK(KA_MSG_LOG == 0x60 && KA_LOG_VERSION == 2);
    CHECK(KA_LOG_HDR_LEN == 28 && KA_LOG_TEXT_MAX == 512);
    CHECK(KA_LOG_F_CATCHUP == 0x01 && KA_LOG_F_GAP == 0x02 &&
          KA_LOG_F_ROTATION == 0x04 && KA_LOG_F_RESYNC == 0x08 &&
          KA_LOG_F_END == 0x10 && KA_LOG_F_PROOF == 0x20 &&
          KA_LOG_F_HEARTBEAT == 0x40);
    CHECK(strcmp(KA_LOG_CAPABILITY, "logstream=1\n") == 0);
}
