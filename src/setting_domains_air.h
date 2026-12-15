/* GENERATED FILE - do not edit by hand.
 * Source of truth: kestrel-gnd system/air/setting_descriptors.hpp
 * (settings single-source tranche 1: byte_cap, strip_overlap,
 * e2e_ts, queue_reorder, predict_mcs, decode_defer).
 * Regen / diff gate, from the kestrel-gnd checkout:
 *   python3 tools/gen_setting_domains.py \
 *       --out <kestrel-air>/src/setting_domains_air.h
 *   python3 tools/gen_setting_domains.py --check \
 *       --out <kestrel-air>/src/setting_domains_air.h
 * Domain facts only: actuation semantics stay hand code.
 * Coercion is identity-else-0 for all six (garbage ->
 * OFF/default, never clamped to a non-zero cell). Rows with
 * sky_cmd -1 are ground-only: the air unit must never
 * receive them; their domains are listed so both ends
 * enumerate the same six settings. */
#pragma once

/* Identity-else-0 over a generated domain. */
static inline int ka_setting_domain_coerce(const int *vals,
                                           int count, int value) {
    int i;
    for (i = 0; i < count; i++)
        if (vals[i] == value) return value;
    return 0;
}

/* Byte Cap (ar8030_byte_cap): legacy stored 1 was SHADOW, now SOFT actuating (loud at boot); stored garbage -> OFF loud, never HARD; both-flash pairing, capability token bytecap unchanged */
#define KA_SETTING_BYTE_CAP_COUNT 3
#define KA_SETTING_BYTE_CAP_DEFAULT 0
#define KA_SETTING_BYTE_CAP_SKY_CMD 0x5e
#define KA_SETTING_BYTE_CAP_ACTUATES 1
static const int ka_setting_byte_cap_vals[KA_SETTING_BYTE_CAP_COUNT] = { 0, 1, 2 };
static const char *const ka_setting_byte_cap_labels[KA_SETTING_BYTE_CAP_COUNT] = { "OFF", "SOFT", "HARD" };
static const char *const ka_setting_byte_cap_capability = "bytecap";
static inline int ka_setting_byte_cap_coerce(int value) {
    return ka_setting_domain_coerce(ka_setting_byte_cap_vals,
                                    KA_SETTING_BYTE_CAP_COUNT, value);
}

/* Strip Overlap (ar8030_strip_overlap): valid 0/1/2 (16/8/0 rows) persist across boot (prune88); invalid -> 0 (16) loud rewrite, never clamped to 2 */
#define KA_SETTING_STRIP_OVERLAP_COUNT 3
#define KA_SETTING_STRIP_OVERLAP_DEFAULT 0
#define KA_SETTING_STRIP_OVERLAP_SKY_CMD 0x5a
#define KA_SETTING_STRIP_OVERLAP_ACTUATES 1
static const int ka_setting_strip_overlap_vals[KA_SETTING_STRIP_OVERLAP_COUNT] = { 0, 1, 2 };
static const char *const ka_setting_strip_overlap_labels[KA_SETTING_STRIP_OVERLAP_COUNT] = { "16", "8", "0" };
static const char *const ka_setting_strip_overlap_capability = "stripoverlap";
static inline int ka_setting_strip_overlap_coerce(int value) {
    return ka_setting_domain_coerce(ka_setting_strip_overlap_vals,
                                    KA_SETTING_STRIP_OVERLAP_COUNT, value);
}

/* E2E Timestamps (ar8030_e2e_ts): ground-only, no wire/capability; garbage -> OFF */
#define KA_SETTING_E2E_TS_COUNT 3
#define KA_SETTING_E2E_TS_DEFAULT 0
#define KA_SETTING_E2E_TS_SKY_CMD -1
#define KA_SETTING_E2E_TS_ACTUATES 0
static const int ka_setting_e2e_ts_vals[KA_SETTING_E2E_TS_COUNT] = { 0, 1, 2 };
static const char *const ka_setting_e2e_ts_labels[KA_SETTING_E2E_TS_COUNT] = { "OFF", "LOG", "OSD" };
static const char *const ka_setting_e2e_ts_capability = 0;
static inline int ka_setting_e2e_ts_coerce(int value) {
    return ka_setting_domain_coerce(ka_setting_e2e_ts_vals,
                                    KA_SETTING_E2E_TS_COUNT, value);
}

/* Queue Reorder (ar8030_queue_reorder): shadow only, no actuation cell; garbage -> OFF */
#define KA_SETTING_QUEUE_REORDER_COUNT 2
#define KA_SETTING_QUEUE_REORDER_DEFAULT 0
#define KA_SETTING_QUEUE_REORDER_SKY_CMD 0x5c
#define KA_SETTING_QUEUE_REORDER_ACTUATES 0
static const int ka_setting_queue_reorder_vals[KA_SETTING_QUEUE_REORDER_COUNT] = { 0, 1 };
static const char *const ka_setting_queue_reorder_labels[KA_SETTING_QUEUE_REORDER_COUNT] = { "OFF", "SHADOW" };
static const char *const ka_setting_queue_reorder_capability = "qreorder";
static inline int ka_setting_queue_reorder_coerce(int value) {
    return ka_setting_domain_coerce(ka_setting_queue_reorder_vals,
                                    KA_SETTING_QUEUE_REORDER_COUNT, value);
}

/* Predictive MCS (ar8030_predict_mcs): shadow only, predictor runs ground-side; garbage -> OFF */
#define KA_SETTING_PREDICT_MCS_COUNT 2
#define KA_SETTING_PREDICT_MCS_DEFAULT 0
#define KA_SETTING_PREDICT_MCS_SKY_CMD 0x5d
#define KA_SETTING_PREDICT_MCS_ACTUATES 0
static const int ka_setting_predict_mcs_vals[KA_SETTING_PREDICT_MCS_COUNT] = { 0, 1 };
static const char *const ka_setting_predict_mcs_labels[KA_SETTING_PREDICT_MCS_COUNT] = { "OFF", "SHADOW" };
static const char *const ka_setting_predict_mcs_capability = "predict";
static inline int ka_setting_predict_mcs_coerce(int value) {
    return ka_setting_domain_coerce(ka_setting_predict_mcs_vals,
                                    KA_SETTING_PREDICT_MCS_COUNT, value);
}

/* Decode Defer (ar8030_decode_defer): ground-only shadow, no wire/capability; garbage -> OFF */
#define KA_SETTING_DECODE_DEFER_COUNT 2
#define KA_SETTING_DECODE_DEFER_DEFAULT 0
#define KA_SETTING_DECODE_DEFER_SKY_CMD -1
#define KA_SETTING_DECODE_DEFER_ACTUATES 0
static const int ka_setting_decode_defer_vals[KA_SETTING_DECODE_DEFER_COUNT] = { 0, 1 };
static const char *const ka_setting_decode_defer_labels[KA_SETTING_DECODE_DEFER_COUNT] = { "OFF", "SHADOW" };
static const char *const ka_setting_decode_defer_capability = 0;
static inline int ka_setting_decode_defer_coerce(int value) {
    return ka_setting_domain_coerce(ka_setting_decode_defer_vals,
                                    KA_SETTING_DECODE_DEFER_COUNT, value);
}
