// Messages with the ground over radio socket port 2 (see ground.c).
#pragma once
#include <stdint.h>

int  ground_start(void);
int  ground_send(const uint8_t *payload, int len);   // one message to the ground
// A radio link down/up edge (video_link): bumps the suppression
// cache's link generation (ground/lanes.h), so a same-value
// re-assert after a flap always dispatches instead of being
// suppression-eaten while air-side state has lapsed/restored.
void ground_link_event(void);
