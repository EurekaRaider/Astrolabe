/*
 * Astrolabe External C-ABI Standard Plugin Sample: IEEE 802.15.4 Zigbee (2.4 GHz O-QPSK)
 * Pure C11 DSP declarations (zero C++ runtime dependencies).
 */
#ifndef ASTROLABE_ZIGBEE_DSP_H_
#define ASTROLABE_ZIGBEE_DSP_H_

#include <stddef.h>

#define ZIGB_GRID_FS_HZ 8.0e6
#define ZIGB_SYM_DUR_S 16.0e-6
#define ZIGB_GRID_TC 4u
#define ZIGB_GRID_2TC 8u
#define ZIGB_GRID_SYM 128u
#define ZIGB_MAX_GRID_SAMPS 36864u

typedef struct ZigbeeGateStats {
    size_t start;
    size_t count;
    double rms_amp;
    double rms_dbm;
    double peak_dbm;
} ZigbeeGateStats;

int zigbee_parse_kv_double(const char* params_kv, const char* key, double* out_val);

int zigbee_gate_active_burst(const float* iq,
                             size_t n,
                             double fs_hz,
                             ZigbeeGateStats* out_gate);

void zigbee_analyze_cw_and_mod_var(const float* iq_act,
                                   size_t n_act,
                                   double fs_hz,
                                   double rms_amp,
                                   double* out_cfo_hz,
                                   double* out_evm_pct,
                                   double* out_dth_var);

int zigbee_analyze_oqpsk_dsss(const float* iq_act,
                              size_t n_act,
                              double fs_hz,
                              double rms_amp,
                              double lag1_cfo_hz,
                              double* out_cfo_hz,
                              double* out_evm_pct,
                              int* out_dsss_valid);

#endif /* ASTROLABE_ZIGBEE_DSP_H_ */
