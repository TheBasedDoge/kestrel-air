// Linux owns sensor clocks, reset, CSI, ISP and capture buffers. The launcher
// loads those drivers; this backend verifies the supported camera before use.
#include "camera/pipeline.h"
#include "camera/hts_poke.h"
#include "backends/ar9311/camera.h"
#include "camera/image.h"
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <stdlib.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <sys/ioctl.h>
#include <unistd.h>

static int capture_w = 1920, capture_h = 1080;   // the mode the pipeline was made for
static int hts_poke = HTS_POKE_NORMAL;  // TEMPORARY HTS poke (run 62): the HTS now, 2240 normal
static void hts_poke_counters_snapshot(void);  // TEMPORARY HTS poke counter baseline

// The sensor the launcher found (KA_SENSOR, its driver's name): the P1 Air has
// an SC231AI (fpvOS sc231ai) or an NT99235 (ml-kernel nt99235) behind one
// device tree node. Its subdevice is named after its driver, "<driver> <bus>".
const char *camera_sensor_name(void) {
    static const char *name;
    if (!name) {
        const char *e = getenv("KA_SENSOR");
        name = e && *e && !strchr(e, '/') ? e : "sc231ai";
    }
    return name;
}

// Node lookup by sysfs name. The sensor's subdevice name is its
// driver's ("<driver> <bus>" expected), but on the real unit that
// exact form found 0 nodes (2026-12-10 device log) while ml-aed saw
// the SC231AI - so match the sensor case-insensitively, as a prefix
// or contained, and on failure log every name present (rate-limited
// per name) so the next bench names the actual convention instead
// of repeating "found 0".
static int sensor_name_match(const char *v, const char *name) {
    const size_t len = strlen(name);
    if (!strcasecmp(v, name)) return 1;
    if (!strncasecmp(v, name, len) && (v[len] == ' ' || v[len] == '-' || v[len] == '_'))
        return 1;
    // Contained, e.g. a bus-qualified or vendor-prefixed entity name.
    for (const char *s = v; *s; s++)
        if (!strncasecmp(s, name, len)) return 1;
    return 0;
}
int ar9311_node(const char *name, char *path, size_t size) {
    DIR *d = opendir("/sys/class/video4linux");
    struct dirent *e;
    int n = 0;
    char seen[512] = "";
    if (!d) {
        fprintf(stderr, "camera: /sys/class/video4linux unreadable (%m)\n");
        return -1;
    }
    const int sensor = !strcmp(name, camera_sensor_name());
    while ((e = readdir(d))) {
        char p[512], v[128];
        snprintf(p, sizeof(p), "/sys/class/video4linux/%s/name", e->d_name);
        FILE *f = fopen(p, "r");
        if (!f) continue;
        if (fgets(v, sizeof(v), f)) {
            v[strcspn(v, "\r\n")] = 0;
            if (seen[0] && strlen(seen) < sizeof(seen) - 140)
                strncat(seen, ", ", sizeof(seen) - strlen(seen) - 1);
            if (strlen(seen) < sizeof(seen) - 140) {
                strncat(seen, e->d_name, sizeof(seen) - strlen(seen) - 1);
                strncat(seen, "=", sizeof(seen) - strlen(seen) - 1);
                strncat(seen, v, sizeof(seen) - strlen(seen) - 1);
            }
            if (!strcmp(v, name) || (sensor && sensor_name_match(v, name))) {
                if (snprintf(path, size, "/dev/%s", e->d_name) >= (int)size) n = 2;
                else n++;
            }
        }
        fclose(f);
    }
    closedir(d);
    if (n != 1) {
        static char last_name[64];
        static int last_n = -1;
        fprintf(stderr, "camera: expected one %s node, found %d\n", name, n);
        if (strcmp(last_name, name) || last_n != n) {
            snprintf(last_name, sizeof(last_name), "%s", name);
            last_n = n;
            fprintf(stderr, "camera: video4linux nodes present: %s\n",
                    seen[0] ? seen : "(none)");
        }
    }
    return n == 1 ? 0 : -1;
}
int camera_sensor_probe(void) { char p[128]; return ar9311_node(camera_sensor_name(), p, sizeof(p)); }

// The sensor's mode is chosen when its driver loads (fpvOS sc231ai's mode
// parameter): the capture chain behind it is brought up once and never torn
// down, so another mode is the camera drivers reloaded with it
// (ar9311-camera-load), with nothing of them open - the encoder stopped and
// the AE and AWB services paused, as app_set_sensor_res does first. The
// ISP's image settings are module and debugfs state: set again after.
static char loaded_mode[16];
// Migration scrub (run 97): 540p/binning/debug540 are deleted, but
// their fpvOS module parameters survive an air restart that does not
// reload the drivers - a leaked scaler540/width_lie/binning_filter
// once blacked 1080p. Read the scaler state here so a create that
// finds it on reloads the drivers back to standard; the pokes are
// written back to 0 by pruned_param_scrub below. -1: no parameter
// (a capture driver without the scaler - already standard).
static int scaler540_loaded(void) {
    FILE *f = fopen("/sys/module/ar_cvisp/parameters/scaler540", "r");
    if (!f) return -1;
    int c = fgetc(f);
    fclose(f);
    return c == 'Y' || c == 'y' || c == '1' ? 1 :
           c == 'N' || c == 'n' || c == '0' ? 0 : -1;
}
// A driver without a mode parameter (nt99235) has one mode here: 1080p60.
static int sensor_mode(char *mode, size_t size) {
    char path[96];
    snprintf(path, sizeof(path), "/sys/module/%s/parameters/mode", camera_sensor_name());
    FILE *f = fopen(path, "r");
    int ok = f && fgets(mode, (int)size, f);
    if (f) fclose(f);
    if (ok) mode[strcspn(mode, "\r\n")] = 0;
    if (!f) {
        snprintf(path, sizeof(path), "/sys/module/%s", camera_sensor_name());
        if (access(path, F_OK) == 0) { snprintf(mode, size, "1080p60"); ok = 1; }
    }
    return ok ? 0 : -1;
}
// Write a leaked pruned module parameter back to its standard 0,
// only where it exists and is not already 0, said loudly. Absent
// parameters (another driver) are already standard: silent.
static void pruned_param_scrub_one(const char *path) {
    FILE *f = fopen(path, "r");
    if (!f) return;
    int v = -1;
    if (fscanf(f, "%d", &v) != 1) v = -1;
    fclose(f);
    if (v == 0) return;
    f = fopen(path, "w");
    if (!f) {
        fprintf(stderr, "camera: pruned parameter %s=%d scrub failed (%m)\n", path, v);
        return;
    }
    const int bad = fprintf(f, "0\n") < 0;
    if (fclose(f) != 0 || bad) {
        fprintf(stderr, "camera: pruned parameter %s=%d scrub failed (%m)\n", path, v);
        return;
    }
    printf("camera: pruned parameter %s scrubbed %d -> 0 (run 97)\n", path, v);
}
static void pruned_param_scrub(void) {
    pruned_param_scrub_one("/sys/module/ar_isp/parameters/binning_filter");
    pruned_param_scrub_one("/sys/module/ar_isp/parameters/width_lie");
    pruned_param_scrub_one("/sys/module/ar_cvisp/parameters/width_lie");
    pruned_param_scrub_one("/sys/module/ar_cvisp/parameters/scaler_ratio");
    pruned_param_scrub_one("/sys/module/ar_cvisp/parameters/scaler_enable");
    pruned_param_scrub_one("/sys/module/ar_cvisp/parameters/scaler_outgeom");
}

int camera_pipeline_create(char sensor, short w, short h, char rate, int slices) {
    char p[128], want[16], cmd[64];
    (void)sensor; (void)slices;
    if (!((w == 1920 && h == 1080 && rate == 60) ||
          (w == 1280 && h == 720 && rate == 90))) return -1;
    snprintf(want, sizeof(want), "%dp%d", h, rate);
    if (sensor_mode(loaded_mode, sizeof(loaded_mode))) loaded_mode[0] = 0;
    if (strcmp(loaded_mode, want) || scaler540_loaded() == 1) {
        printf("camera: pipeline mode -> %s (loaded %s scaler540=%d), reloading the camera drivers\n",
               want, loaded_mode[0] ? loaded_mode : "?", scaler540_loaded());
        fflush(stdout);  // stage marker before the reload script's own logs
        snprintf(cmd, sizeof(cmd), "ar9311-camera-load %s", want);
        if (system(cmd) != 0 || sensor_mode(loaded_mode, sizeof(loaded_mode)) ||
            strcmp(loaded_mode, want) || scaler540_loaded() == 1) {
            fprintf(stderr, "camera: could not load pipeline mode %s (sensor %s scaler540=%d)\n",
                    want, loaded_mode[0] ? loaded_mode : "?",
                    scaler540_loaded());
            return -1;
        }
        image_apply_all();
    }
    pruned_param_scrub();
    // TEMPORARY HTS poke: every create states it - a mode round-trip
    // reloads the drivers and stream start rewrites the sensor timing
    // (HTS 2240, VTS nominal), so the poke does not survive one. A
    // same-mode create may not restart the stream, so this only
    // resyncs the variable; the next poke's silicon readback catches
    // any disagreement (and a row back to 2240 then really applies).
    // The ground row is session-only and resets on our restart, not
    // here: after a mode round-trip it may still claim a poked value
    // the sensor no longer runs - move it to 2240, then step.
    if (hts_poke != HTS_POKE_NORMAL)
        printf("camera: hts poke %d reset to %d at pipeline create "
               "(mode round-trip / stream restart restores normal timing)\n",
               hts_poke, HTS_POKE_NORMAL);
    hts_poke = HTS_POKE_NORMAL;
    capture_w = w; capture_h = h;
    // The sensor subdevice node can lag the driver reload (async
    // registration) and its name convention on the real unit found 0
    // nodes while ml-aed saw the sensor (2026-12-10): retry briefly,
    // then proceed without it - timing/angle/VBLANK reads fail and
    // log, but video through ar-cvisp + the encoder must not stay
    // down because a subdevice node is missing. Those two are fatal.
    int tries = 0;
    while (tries < 50 && camera_sensor_probe()) { usleep(100000); tries++; }
    if (tries)
        printf("camera: sensor node appeared after %d00 ms of polling\n", tries);
    if (camera_sensor_probe())
        fprintf(stderr, "camera: sensor node missing after reload - continuing, "
                        "timing/angle unavailable until it appears\n");
    return ar9311_node("ar-cvisp", p, sizeof(p)) ||
        ar9311_node("C&M Wave5 VPU encoder", p, sizeof(p)) ? -1 : 0;
}
void camera_pipeline_destroy(void) { }
void camera_system_deinit(void) { }
// Rotate 180 (the goggle's Camera > Rotate, angle 1): the sensor's mirror and
// flip, fpvOS sc231ai's V4L2 controls, which it applies at each stream start
// too. Its Bayer phase stays in all four (bench 2026-11-04).
void camera_set_sensor_angle(int angle) {
    char path[128];
    if (ar9311_node(camera_sensor_name(), path, sizeof(path))) return;
    int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0) { perror(path); return; }
    struct v4l2_ext_control c[2] = {
        { .id = V4L2_CID_HFLIP, .value = angle != 0 }, { .id = V4L2_CID_VFLIP, .value = angle != 0 },
    };
    struct v4l2_ext_controls cs = { .which = V4L2_CTRL_WHICH_CUR_VAL, .count = 2, .controls = c };
    if (ioctl(fd, VIDIOC_S_EXT_CTRLS, &cs)) {
        if (angle) fprintf(stderr, "camera: rotation: %s has no mirror and flip controls here (%m)\n",
                           camera_sensor_name());
    } else {
        printf("camera: sensor at %d degrees\n", angle ? 180 : 0);
    }
    close(fd);
}
void camera_set_low_delay_lines(int lines) { (void)lines; }
int camera_sensor_type(void) { return 0; } // No verified stock protocol sensor ID
int camera_sensor_angle_tuning(void) { return 0; }
void camera_capture_size(int *w, int *h) { *w = capture_w; *h = capture_h; }
int camera_has_864p120(void) { return 0; }
int camera_has_864p144(void) { return 0; }
// 720p90: fpvOS sc231ai's 720 rows at 90 fps, where the driver has them (its
// mode parameter comes with them). The goggle then names its 1280x720@120
// request 720p90, the rate it runs at, not the Ascent's 720p100. Once seen,
// kept: another mode unloads the driver for a moment (ar9311-camera-load),
// and the info sent then would take the 720p modes off the goggle's menu.
int camera_has_720p90(void) {
    static int seen;
    if (!seen) {
        char path[96];
        snprintf(path, sizeof(path), "/sys/module/%s/parameters/mode", camera_sensor_name());
        seen = access(path, F_OK) == 0;
    }
    return seen;
}

// TEMPORARY HTS poke (KA_CMD_HTS_POKE, ground VIDEO > HTS Poke,
// run 62; REMOVE with the stage-2 driver setting): HTS trim stage
// 1. The SC231AI's line blanking shortened live, 2240 -> 1960 in
// 40 steps (camera/hts_poke.h whitelist), readout falling ~0.29 ms
// a step at the bottom row. Only HTS (0x320c/d) is written behind
// the driver's back, over /dev/i2c-0 to the sensor at 0x30; the
// VTS compensation goes through the writable-VBLANK path
// (ar9311_sensor_set_vblank, driver group hold + readback), so the
// V4L2 ctrl stays truthful and the exposure ceiling moves with the
// frame length. HBLANK still reports 320 while poked - the known
// stage-1 lie (exposure readouts high by the trim ratio): judge
// picture + span, not margin. Session-only ground-side, never saved
// or resent; 2240 at every start and at every pipeline create.
// Bench only: do not fly the poke.
int camera_hts_poke(void) { return hts_poke; }

// The four capture counters, for the floor signature: healthy is
// ~+300/5 s each at 60 fps and drops +0; completions stalling or
// drops climbing is the floor even if the picture looks clean.
// They live in the capture overlay, so a missing/unreadable file
// logs n/a and never fails the poke.
static const char *const hts_counter_paths[4] = {
    "/sys/kernel/debug/ar-vif/irq_events",
    "/sys/kernel/debug/ar-isp/irq_events",
    "/sys/kernel/debug/ar-cvisp/completions",
    "/sys/kernel/debug/ar-cvisp/drops",
};
static unsigned long long hts_counters[4];
static int hts_counters_ok[4];
static int hts_tick_count;   // 500 ms adc ticks since the snapshot

static int hts_counter_read(int i, unsigned long long *v) {
    FILE *f = fopen(hts_counter_paths[i], "r");
    if (!f) return -1;
    const int ok = fscanf(f, "%llu", v) == 1;
    fclose(f);
    return ok ? 0 : -1;
}
static void hts_poke_counters_snapshot(void) {
    for (int i = 0; i < 4; i++)
        hts_counters_ok[i] = hts_counter_read(i, &hts_counters[i]) == 0;
    hts_tick_count = 0;
}
// The adc thread's 500 ms tick: while poked, counter deltas every
// 5 s. Nothing here blocks the command path.
void camera_hts_poke_tick(void) {
    if (hts_poke == HTS_POKE_NORMAL) return;
    if (++hts_tick_count < 10) return;
    char d[4][24];
    for (int i = 0; i < 4; i++) {
        unsigned long long now;
        if (hts_counters_ok[i] && hts_counter_read(i, &now) == 0)
            snprintf(d[i], sizeof(d[i]), "+%llu", now - hts_counters[i]);
        else
            snprintf(d[i], sizeof(d[i]), "n/a");
    }
    printf("camera: hts poke %d counters/5s vif %s isp %s cvisp %s drops %s\n",
           hts_poke, d[0], d[1], d[2], d[3]);
    hts_poke_counters_snapshot();
}

// One sensor register (16-bit address, 8-bit value) over the open
// I2C fd, the Lite sensor_read pattern. -1 on any short transfer.
static int hts_reg_read(int fd, unsigned reg) {
    unsigned char a[2] = { (unsigned char)(reg >> 8), (unsigned char)reg }, v = 0;
    if (write(fd, a, 2) != 2 || read(fd, &v, 1) != 1) return -1;
    return v;
}
static int hts_reg_write(int fd, unsigned reg, unsigned v) {
    unsigned char a[3] = { (unsigned char)(reg >> 8), (unsigned char)reg,
                           (unsigned char)v };
    return write(fd, a, 3) == 3 ? 0 : -1;
}
static int hts_silicon_read(int fd) {
    const int hi = hts_reg_read(fd, 0x320c), lo = hts_reg_read(fd, 0x320d);
    return hi < 0 || lo < 0 ? -1 : (hi << 8) | lo;
}
// The HTS bytes in the order that never shortens the frame
// (hts_poke.h), without group hold: the AE service owns 0x3812
// for exposure writes and an interleaved release could split one.
static int hts_bytes_write(int fd, int from, int to) {
    if (hts_poke_lo_first(from, to))
        return hts_reg_write(fd, 0x320d, (unsigned)to & 0xff) ||
               hts_reg_write(fd, 0x320c, (unsigned)to >> 8);
    return hts_reg_write(fd, 0x320c, (unsigned)to >> 8) ||
           hts_reg_write(fd, 0x320d, (unsigned)to & 0xff);
}
// One ordered step, verified: stepping down the VBLANK goes first
// (frame period only lengthens), stepping up / recovering the HTS
// bytes first. State is the caller's to update on exact readback.
static int hts_apply(int fd, int from, int to) {
    if (to < from) {
        if (ar9311_sensor_set_vblank(hts_poke_vblank(to))) return -1;
        if (hts_bytes_write(fd, from, to)) return -1;
    } else {
        if (hts_bytes_write(fd, from, to)) return -1;
        if (ar9311_sensor_set_vblank(hts_poke_vblank(to))) return -1;
    }
    if (hts_silicon_read(fd) != to) return -1;
    if (camera_vblank_readback() != hts_poke_vblank(to)) return -1;
    return 0;
}

void camera_hts_poke_set(int want) {
    if (hts_poke_index(want) < 0) {
        fprintf(stderr, "camera: hts poke %d refused: not a step "
                        "(2240..1960 by 40, whitelist)\n", want);
        return;
    }
    if (strcmp(camera_sensor_name(), "sc231ai")) {
        fprintf(stderr, "camera: hts poke %d refused: sensor is %s, not sc231ai\n",
                want, camera_sensor_name());
        return;
    }
    if (capture_w != 1920 || capture_h != 1080) {
        fprintf(stderr, "camera: hts poke %d refused: capture is %dx%d, "
                        "stage 1 is 1080p60 only\n", want, capture_w, capture_h);
        return;
    }
    // /dev/i2c-0: CONFIG_I2C_CHARDEV=y in the p1-air fragment
    // (run 62) makes the node deterministic; the modprobe is the
    // fallback for an older kernel (i2c-dev is =m there and
    // nothing loads it), attempted once a process.
    int fd = open("/dev/i2c-0", O_RDWR | O_CLOEXEC);
    if (fd < 0 && errno == ENOENT) {
        static int modprobe_tried;
        if (!modprobe_tried) {
            modprobe_tried = 1;
            printf("camera: hts poke: /dev/i2c-0 absent, trying modprobe i2c-dev\n");
            if (system("modprobe i2c-dev") != 0)
                fprintf(stderr, "camera: hts poke: modprobe i2c-dev failed\n");
            fd = open("/dev/i2c-0", O_RDWR | O_CLOEXEC);
        }
    }
    if (fd < 0) {
        fprintf(stderr, "camera: hts poke %d refused: /dev/i2c-0 unopenable (%m)\n",
                want);
        return;
    }
    // The driver owns the sensor: I2C_SLAVE_FORCE, the -f equivalent.
    if (ioctl(fd, 0x0706 /* I2C_SLAVE_FORCE */, 0x30) != 0) {
        fprintf(stderr, "camera: hts poke %d refused: I2C_SLAVE_FORCE 0x30 (%m)\n",
                want);
        close(fd);
        return;
    }
    const int id_hi = hts_reg_read(fd, 0x3107), id_lo = hts_reg_read(fd, 0x3108);
    if (id_hi != 0xcb || id_lo != 0x6a) {
        fprintf(stderr, "camera: hts poke %d refused: chip id %02x %02x, "
                        "want cb 6a (not streaming, or not an SC231AI)\n",
                want, id_hi & 0xff, id_lo & 0xff);
        close(fd);
        return;
    }
    const int silicon = hts_silicon_read(fd);
    if (silicon < 0) {
        fprintf(stderr, "camera: hts poke %d refused: HTS unreadable\n", want);
        close(fd);
        return;
    }
    if (silicon != hts_poke) {
        // A stream restart already rolled the sensor back (or a
        // same-mode create resynced only the variable): believe
        // the silicon, apply from there if it is a step.
        if (hts_poke_index(silicon) < 0) {
            fprintf(stderr, "camera: hts poke %d refused: sensor HTS reads %d, "
                            "not a step (state %d) - mode round-trip to recover\n",
                    want, silicon, hts_poke);
            close(fd);
            return;
        }
        printf("camera: hts poke state resynced %d -> %d (sensor readback)\n",
               hts_poke, silicon);
        hts_poke = silicon;
    }
    if (want == hts_poke) {
        printf("camera: hts poke already %d (reads %04x, vblank %d)\n",
               want, silicon, camera_vblank_readback());
        hts_poke_counters_snapshot();
        close(fd);
        return;
    }
    const int from = hts_poke;
    if (hts_apply(fd, from, want) == 0) {
        hts_poke = want;
        printf("camera: hts poke %d -> %d (vts %d vblank %d, line %.2f us, "
               "readout %.2f ms, reads %04x/%04x)\n",
               from, want, hts_poke_vts(want), hts_poke_vblank(want),
               hts_poke_line_us(want), hts_poke_readout_ms(want),
               want, hts_poke_vts(want));
        hts_poke_counters_snapshot();
        close(fd);
        return;
    }
    // Mid-sequence failure: roll back to the previous step (the
    // reverse ordering rule) and say so loudly. The ordering means
    // a VBLANK-only success leaves a slow-but-clean picture, never
    // a fast/corrupt one.
    fprintf(stderr, "camera: hts poke %d -> %d FAILED mid-sequence, "
                    "rolling back to %d\n", from, want, from);
    if (hts_apply(fd, want, from) == 0) {
        hts_poke = from;
        fprintf(stderr, "camera: hts poke rolled back to %d (reads %04x)\n",
                from, hts_silicon_read(fd));
    } else {
        const int now = hts_silicon_read(fd);
        if (hts_poke_index(now) >= 0) hts_poke = now;
        fprintf(stderr, "camera: hts poke ROLLBACK FAILED, sensor HTS reads %d "
                        "(state %d) - row to 2240, else mode round-trip, "
                        "else power cycle\n", now, hts_poke);
    }
    hts_poke_counters_snapshot();
    close(fd);
}

// The Wave521C codec clock (KA_CMD_CODEC_CLOCK, VIDEO > Codec Clock,
// default 0 = bootloader rate): fpvOS wave5 codec_clock_mhz writes the
// sel/div of register 0x0a104018 directly (300=adc600/2, 400=fix400,
// 500=fix500, 600=adc600; vendor change_clock caps at 300 and never
// changes the mux). Live single RMW in the kernel, old/new/readback in
// dmesg. While raised, temperature is logged every 10 s (the adc
// thread's check) and 100 C reverts to 300 MHz, below the 110 C reboot.
static int codec_clock_mhz;
static int codec_clock_temp_ticks;
// Run 45 soak record: peak temperature and seconds spent raised
// since the clock was last set above 300, on the 10 s line - a
// codec-500 soak verdict from the log, not from sampling it. And a
// missing temperature reading while raised is said at once and
// re-warned on the same 20-tick (10 s) cadence with the blind
// seconds (L26: warn-once left a long blind soak looking like a
// single transient; no auto-revert change - that bound is an
// Alex decision, not invented here).
static int codec_clock_peak_x100;
static int codec_clock_raised_ticks;   // 500 ms adc ticks above 300
static int codec_clock_temp_blind;
static int codec_clock_blind_ticks;    // 500 ms adc ticks blind
static void codec_clock_write(int mhz) {
    const char *path = "/sys/module/wave5/parameters/codec_clock_mhz";
    FILE *f = fopen(path, "w");
    if (!f) {
        fprintf(stderr, "camera: codec clock %d MHz: %s unwritable (%m)\n",
                mhz, path);
        return;
    }
    fprintf(f, "%d\n", mhz);
    if (fclose(f) != 0) {
        fprintf(stderr, "camera: codec clock %d MHz: write refused (%m)\n",
                mhz);
        return;
    }
    codec_clock_mhz = mhz;
    codec_clock_temp_ticks = 0;
    if (mhz != 300) {   // a fresh raise (or off): the soak restarts
        codec_clock_peak_x100 = 0;
        codec_clock_raised_ticks = 0;
    }
    codec_clock_temp_blind = 0;
    codec_clock_blind_ticks = 0;
    char v[16] = "?";
    f = fopen(path, "r");
    if (f) { if (!fgets(v, sizeof(v), f)) v[0] = '?', v[1] = 0; fclose(f); }
    v[strcspn(v, "\r\n")] = 0;
    printf("camera: codec clock air commanded %d MHz actual-setting %d MHz (parameter reads %s)\n", mhz, codec_clock_mhz, v);
}
int camera_codec_clock_actual_mhz(void) { return codec_clock_mhz; }
void camera_codec_clock_set(int mhz) {
    // Run 89: external payload DEFAULT/500 only. 600 gated,
    // 300/400/garbage refused loud, NEVER clamped to 500.
    // 300 is thermal-revert actual via codec_clock_write only.
    if (mhz != 0 && mhz != 500) {
        fprintf(stderr, "camera: codec clock air %d MHz refused (DEFAULT/500 only, 600 gated, no clamp)\n", mhz);
        return;
    }
    if (codec_clock_mhz == 500 && mhz == 0)
        printf("camera: codec clock air DEFAULT requested: live register may retain 500 until reboot/power-cycle (0 write no-op)\n");
    codec_clock_write(mhz);
}
void camera_codec_clock_temp_check(int temp_x100) {
    if (!codec_clock_mhz) return;
    if (temp_x100 == INT_MIN) {   // no reading: the revert is blind
        codec_clock_blind_ticks++;
        if (!codec_clock_temp_blind ||
            ++codec_clock_temp_ticks >= 20) {   // adc ticks 500 ms
            codec_clock_temp_blind = 1;
            codec_clock_temp_ticks = 0;
            printf("camera: codec clock %d MHz: SoC temperature unavailable - the 100 C revert is blind (blind %d s)\n",
                   codec_clock_mhz, codec_clock_blind_ticks / 2);
        }
        return;
    }
    codec_clock_temp_blind = 0;
    codec_clock_blind_ticks = 0;
    if (temp_x100 > codec_clock_peak_x100) codec_clock_peak_x100 = temp_x100;
    if (codec_clock_mhz > 300) codec_clock_raised_ticks++;
    if (temp_x100 >= 10000 && codec_clock_mhz > 300) {
        printf("camera: codec clock %d MHz at %d.%02d C: reverting to 300 MHz (peak %d.%02d C after %d s raised)\n",
               codec_clock_mhz, temp_x100 / 100, temp_x100 % 100,
               codec_clock_peak_x100 / 100, codec_clock_peak_x100 % 100,
               codec_clock_raised_ticks / 2);
        codec_clock_write(300);  // thermal actual only
        return;
    }
    if (++codec_clock_temp_ticks >= 20) {   // the adc thread ticks 500 ms
        codec_clock_temp_ticks = 0;
        printf("camera: codec clock %d MHz, SoC %d.%02d C (peak %d.%02d C, %d s raised)\n",
               codec_clock_mhz, temp_x100 / 100, temp_x100 % 100,
               codec_clock_peak_x100 / 100, codec_clock_peak_x100 % 100,
               codec_clock_raised_ticks / 2);
    }
}

// A line is the active width and the horizontal blanking at the pixel rate
// (SC231AI: 2240 / 151.2 MHz, 14.8 us in every mode), all read from the sensor's
// subdevice with the exposure the AE service last set.
static uint32_t frame_lines;   // rows + vertical blanking, as last read
static uint32_t frame_rows;    // rows, as last read (with frame_lines)

int ar9311_sensor_timing(uint32_t *line_ps, uint32_t *rows, uint32_t *exposure_lines) {
    char path[128];
    if (ar9311_node(camera_sensor_name(), path, sizeof(path))) return -1;
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    struct v4l2_subdev_format f = { .which = V4L2_SUBDEV_FORMAT_ACTIVE, .pad = 0 };
    struct v4l2_ext_control c[4] = {
        { .id = V4L2_CID_PIXEL_RATE }, { .id = V4L2_CID_HBLANK }, { .id = V4L2_CID_EXPOSURE },
        { .id = V4L2_CID_VBLANK },
    };
    struct v4l2_ext_controls cs = { .which = V4L2_CTRL_WHICH_CUR_VAL, .count = 4, .controls = c };
    int ok = !ioctl(fd, VIDIOC_SUBDEV_G_FMT, &f) && !ioctl(fd, VIDIOC_G_EXT_CTRLS, &cs) &&
             c[0].value64 > 0 && c[1].value >= 0 && c[2].value > 0 && f.format.height > 0;
    close(fd);
    if (!ok) return -1;
    *line_ps = (uint32_t)((f.format.width + (uint64_t)c[1].value) * 1000000000000ull / (uint64_t)c[0].value64);
    *rows = f.format.height;
    *exposure_lines = (uint32_t)c[2].value;
    frame_lines = f.format.height + (uint32_t)(c[3].value > 0 ? c[3].value : 0);
    frame_rows = f.format.height;
    return 0;
}

// The sensor's vertical blanking now, in lines; -1 when never read.
int ar9311_sensor_vblank(void)
{
    if (!frame_lines || !frame_rows) { return -1; }
    return (int)frame_lines - (int)frame_rows;
}

// Set the sensor's vertical blanking, in lines. The HTS poke's VTS
// compensation: one line is ~14.8 us of frame period. The fpvOS sc231ai
// driver takes this while streaming (writable VBLANK, read back there);
// a driver without it (nt99235) refuses and the caller logs/faults.
// Ours with KA_SENSOR: the sensor the launcher found, as the timing read
// above.
int ar9311_sensor_set_vblank(int vblank)
{
    char path[128];
    if (vblank < 0 || ar9311_node(camera_sensor_name(), path, sizeof(path))) { return -1; }
    int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0) { return -1; }
    struct v4l2_ext_control c = { .id = V4L2_CID_VBLANK, .value = vblank };
    struct v4l2_ext_controls cs = { .which = V4L2_CTRL_WHICH_CUR_VAL, .count = 1, .controls = &c };
    int rc = ioctl(fd, VIDIOC_S_EXT_CTRLS, &cs);
    close(fd);
    return rc;
}

// The capture driver (fpvOS ar-cvisp) completes a buffer `depth` ticks after
// arming it and stamps it then. Measured (rows marked before each queue and
// timed as they were overwritten, 2026-11-04): at depth 1 the stamp comes as
// the frame starts landing - row 0 0.1 ms before it, row 1079 15.6 ms after,
// a row every 14.6 us; at depth 2 every row is in place, the last 1 ms before
// it. So row 0 is (depth - 1) frames and 0.1 ms before the stamp: 16.8 ms at
// 1080p60 with depth 2. (The time the ISP takes before a row lands is not in
// it: it is not measured, and short against a frame.)
uint32_t ar9311_capture_lag_us(void) {
    uint32_t line, rows, exp, depth = 0;
    FILE *f = fopen("/sys/module/ar_cvisp/parameters/depth", "r");
    if (f) { if (fscanf(f, "%u", &depth) != 1) depth = 0; fclose(f); }
    if (!depth || ar9311_sensor_timing(&line, &rows, &exp)) return 0;
    return (uint32_t)(((uint64_t)line * (depth - 1) * frame_lines + 500000) / 1000000) + 100;
}
// The sensor reading out the picture's rows, top to bottom: the line time
// above by the rows the subdevice reports - 16.0 ms at 1080p60.
uint32_t camera_readout_us(void) {
    uint32_t line, rows, exp;
    return ar9311_sensor_timing(&line, &rows, &exp) ? 0 : (uint32_t)(((uint64_t)line * rows + 500000) / 1000000);
}

// Fresh VBLANK readback for the HTS poke log (run 47): ar9311_sensor_vblank
// alone is the last timing read's cache, so read the timing again first.
// The driver's value is the ctrl it verified in the sensor registers on
// write (sc231ai s_ctrl reads 0x320e/0x320f back while streaming); this
// proves the value still stands, not that a frame latched it.
int camera_vblank_readback(void) {
    uint32_t line_ps, rows, exp;
    if (strcmp(camera_sensor_name(), "sc231ai")) return -1;
    if (ar9311_sensor_timing(&line_ps, &rows, &exp)) return -1;
    return ar9311_sensor_vblank();
}
