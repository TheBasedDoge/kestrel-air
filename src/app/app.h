// The whole air side: start-up and the pipeline's size and rate.
#pragma once
#include <signal.h>

int  app_run(volatile sig_atomic_t *keep_running);
void app_ch0_remap(int *w, int *h, int *fps);
// A new output size or rate, the encoder stopped first. w/h/fps come back
// as the mode that actually runs, so what a caller stores and reports is
// the truth. -1: no pipeline runs.
int  app_set_sensor_res(int *w, int *h, int *fps, int angle);
