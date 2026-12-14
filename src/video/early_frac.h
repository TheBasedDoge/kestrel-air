// Early Strip's fraction clamp: pure logic the host tests can
// drive. encoder.c owns the marks; this decides what fraction of a
// strip's coded rows must have landed before its encoder is given
// the strip (the race is in encoder.c: the encoder must not pass
// the camera before the strip's last row lands).
#pragma once

// The fraction as asked, clamped to what the menu can offer:
// 0 off (marks at each strip's last row), else 400..950 per mille.
static inline int early_frac_clamp(int f) {
    if (f <= 0) return 0;
    if (f < 400) return 400;
    if (f > 950) return 950;
    return f;
}
