// Packet-length counters (run 68, round12/tail-levers.md
// section 3): always-on log-only measurement in the air 5 s
// stats, no toggle, no command, no menu. The 500-700 B packet
// cap is killed as proposed - the resend unit is PHY HARQ
// blocks, not host packets, and the chip already takes each
// SDIO write as one packet of at most 10,213 data bytes
// (ar_libre WRITE_MAX = SDIO_FRAME_MAX 10240 - 19 - 8), one
// write deep, a reply per write. The live question is the
// opposite cliff: a strip packet crossing 10,213 bytes pays a
// second write grant for its tail piece. These counters size
// that: per-strip packet-length percentiles, crossing rate,
// tail-piece size, write time split by write count. Nothing
// here changes a packet, a write or a header byte.
#pragma once
#include <stdint.h>

#define PKTSIZE_WRITE_MAX 10213   // ar_libre WRITE_MAX, data bytes a write
// KA packet overhead around the slice: start 4 + header 42 +
// extras 12 + trailer 4 (protocol/kestrel_air.h KA_PKT_OVERHEAD).
// The payload cliff is therefore 10213 - 62 = 10151 slice bytes.
#define PKTSIZE_OVERHEAD 62

// Writes a packet of total bytes pays, at WRITE_MAX a write.
// A zero/negative length pays none (never sent).
static inline int pktsize_writes(int total_bytes) {
    if (total_bytes <= 0) return 0;
    return (total_bytes + PKTSIZE_WRITE_MAX - 1) / PKTSIZE_WRITE_MAX;
}

// Over the cliff: more than one write.
static inline int pktsize_crosses(int total_bytes) {
    return pktsize_writes(total_bytes) > 1;
}

// The tail piece's bytes where it crosses (the last write's
// size, 1..WRITE_MAX); 0 where it does not cross.
static inline int pktsize_tail_bytes(int total_bytes) {
    if (!pktsize_crosses(total_bytes)) return 0;
    const int tail = total_bytes % PKTSIZE_WRITE_MAX;
    return tail ? tail : PKTSIZE_WRITE_MAX;
}
