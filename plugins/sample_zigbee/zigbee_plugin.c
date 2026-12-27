/*
 * Astrolabe External C-ABI Standard Plugin Sample: IEEE 802.15.4 Zigbee (2.4 GHz O-QPSK)
 * Standalone C11 shared library (.dylib / .so / .dll) with zero C++ runtime dependencies.
 */
#include "zigbee_dsp.h"

#include <astrolabe/plugin/plugin_abi.h>

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static inline double iq_pow_mw(const float* iq, size_t idx) {
    const double re = (double)iq[2u * idx];
    const double im = (double)iq[2u * idx + 1u];
    return re * re + im * im;
}

int zigbee_parse_kv_double(const char* params_kv, const char* key, double* out_val) {
    if (!params_kv || !key || !out_val) return 0;
    const size_t klen = strlen(key);
    for (const char* p = params_kv; *p != '\0';) {
        const char* semi = strchr(p, ';');
        const char* nl = strchr(p, '\n');
        const char* end = (nl && (!semi || nl < semi)) ? nl : semi;
        const size_t len = end ? (size_t)(end - p) : strlen(p);
        if (len >= klen + 1u && strncmp(p, key, klen) == 0 && p[klen] == '=') {
            const size_t vlen = len - (klen + 1u);
            if (vlen == 0u || vlen >= 64u) return -1;
            char buf[64];
            memcpy(buf, p + klen + 1u, vlen);
            buf[vlen] = '\0';
            char* endptr = NULL;
            const double val = strtod(buf, &endptr);
            if (endptr == buf || *endptr != '\0' || !isfinite(val)) return -1;
            *out_val = val;
            return 1;
        }
        if (!end) break;
        p = end + 1;
    }
    return 0;
}

static int scan_burst_envelope(const float* iq,
                               size_t n,
                               size_t win_len,
                               double* out_peak_mw,
                               double* out_min_win_mw) {
    double peak_mw = 0.0, win_sum_mw = 0.0, min_win_mw = 1.0e300;
    for (size_t i = 0; i < n; ++i) {
        if (!isfinite(iq[2u * i]) || !isfinite(iq[2u * i + 1u])) return -2;
        const double p_mw = iq_pow_mw(iq, i);
        if (p_mw > peak_mw) peak_mw = p_mw;
        win_sum_mw += p_mw;
        if (i >= win_len) win_sum_mw -= iq_pow_mw(iq, i - win_len);
        if (i + 1u >= win_len && (win_sum_mw / (double)win_len) < min_win_mw) {
            min_win_mw = win_sum_mw / (double)win_len;
        }
    }
    *out_peak_mw = peak_mw;
    *out_min_win_mw = (n >= win_len) ? min_win_mw : peak_mw;
    return 0;
}

static void find_gated_bounds(const float* iq,
                              size_t n,
                              size_t smooth_len,
                              size_t max_gap,
                              double thresh_mw,
                              size_t* out_start,
                              size_t* out_end) {
    double win_sum_mw = 0.0;
    size_t best_s = n, best_e = 0u, best_len = 0u;
    size_t cur_s = n, cur_e = 0u, gap = 0u;
    for (size_t i = 0; i < n; ++i) {
        win_sum_mw += iq_pow_mw(iq, i);
        if (i >= smooth_len) win_sum_mw -= iq_pow_mw(iq, i - smooth_len);
        const size_t cur_w = (i + 1u < smooth_len) ? (i + 1u) : smooth_len;
        if (win_sum_mw >= thresh_mw * (double)cur_w) {
            if (cur_s == n) cur_s = (i + 1u >= cur_w) ? (i + 1u - cur_w) : 0u;
            cur_e = i;
            gap = 0u;
            if (cur_e - cur_s + 1u > best_len) {
                best_len = cur_e - cur_s + 1u;
                best_s = cur_s;
                best_e = cur_e;
            }
        } else if (cur_s < n && ++gap > max_gap) {
            cur_s = n;
            gap = 0u;
        }
    }
    while (best_s < best_e && iq_pow_mw(iq, best_s) < thresh_mw) ++best_s;
    while (best_e > best_s && iq_pow_mw(iq, best_e) < thresh_mw) --best_e;
    *out_start = best_s;
    *out_end = best_e;
}

int zigbee_gate_active_burst(const float* iq, size_t n, double fs_hz, ZigbeeGateStats* out_gate) {
    const double raw_win = fmin(64.0, fmax(8.0, round(1.0e-6 * fs_hz)));
    size_t win_len = (size_t)raw_win;
    if (win_len > n / 2u) win_len = n / 2u;

    double all_peak_mw = 0.0, min_win_mw = 0.0;
    if (scan_burst_envelope(iq, n, win_len, &all_peak_mw, &min_win_mw) != 0) return -2;

    size_t start = 0u, end = n - 1u;
    if (all_peak_mw > 0.0 && min_win_mw < 0.05 * all_peak_mw) {
        size_t gs = n, ge = 0u;
        const double raw_gap = fmin((double)(n / 2u), fmax(16.0, round(4.0e-6 * fs_hz)));
        const size_t max_gap = (size_t)raw_gap;
        find_gated_bounds(iq, n, (win_len / 2u >= 1u) ? (win_len / 2u) : 1u, max_gap,
                          0.10 * all_peak_mw, &gs, &ge);
        if (gs < n && ge >= gs && (ge - gs + 1u) >= 32u) {
            start = gs;
            end = ge;
        }
    }

    double sum_mw = 0.0, peak_mw = 0.0;
    for (size_t i = start; i <= end; ++i) {
        const double p_mw = iq_pow_mw(iq, i);
        sum_mw += p_mw;
        if (p_mw > peak_mw) peak_mw = p_mw;
    }
    const size_t count = end - start + 1u;
    const double safe_mean =
        (sum_mw / (double)count > 1.0e-20) ? (sum_mw / (double)count) : 1.0e-20;
    const double safe_peak = (peak_mw > 1.0e-20) ? peak_mw : 1.0e-20;
    *out_gate = (ZigbeeGateStats){start, count, sqrt(safe_mean), 10.0 * log10(safe_mean),
                                  10.0 * log10(safe_peak)};
    return 0;
}

void zigbee_analyze_cw_and_mod_var(const float* iq_act,
                                   size_t n_act,
                                   double fs_hz,
                                   double rms_amp,
                                   double* out_cfo_hz,
                                   double* out_evm_pct,
                                   double* out_dth_var) {
    double env_err_sq = 0.0, lag1_re = 0.0, lag1_im = 0.0;
    double prev_re = 0.0, prev_im = 0.0;
    for (size_t i = 0; i < n_act; ++i) {
        const double re = (double)iq_act[2u * i] / rms_amp;
        const double im = (double)iq_act[2u * i + 1u] / rms_amp;
        const double dm = sqrt(re * re + im * im) - 1.0;
        env_err_sq += dm * dm;
        if (i > 0u) {
            lag1_re += re * prev_re + im * prev_im;
            lag1_im += im * prev_re - re * prev_im;
        }
        prev_re = re;
        prev_im = im;
    }
    *out_evm_pct = sqrt(env_err_sq / (double)n_act) * 100.0;
    *out_cfo_hz = (lag1_re == 0.0 && lag1_im == 0.0)
                      ? 0.0
                      : atan2(lag1_im, lag1_re) * (fs_hz / (2.0 * M_PI));

    // Boxcar-average down to ~8 MSps before measuring phase-step variance so O-QPSK variance stays
    // ~0.15 rad^2 while high-rate white CW noise averages down by 1/lag instead of amplifying.
    const size_t raw_lag = (fs_hz > ZIGB_GRID_FS_HZ) ? (size_t)llround(fs_hz / ZIGB_GRID_FS_HZ) : 1u;
    const size_t lag = (raw_lag > 1u && n_act >= 4u * raw_lag) ? raw_lag : 1u;
    const size_t n_blk = n_act / lag;
    double dth_sum = 0.0, dth_sq_sum = 0.0, bp_re = 0.0, bp_im = 0.0;
    for (size_t b = 0; b < n_blk; ++b) {
        double sr = 0.0, si = 0.0;
        for (size_t j = 0; j < lag; ++j) {
            sr += (double)iq_act[2u * (b * lag + j)];
            si += (double)iq_act[2u * (b * lag + j) + 1u];
        }
        if (b > 0u) {
            const double dth_rad = atan2(si * bp_re - sr * bp_im, sr * bp_re + si * bp_im);
            dth_sum += dth_rad;
            dth_sq_sum += dth_rad * dth_rad;
        }
        bp_re = sr;
        bp_im = si;
    }
    const double inv_m = (n_blk > 1u) ? (1.0 / (double)(n_blk - 1u)) : 0.0;
    const double var_rad2 = dth_sq_sum * inv_m - (dth_sum * inv_m) * (dth_sum * inv_m);
    *out_dth_var = (var_rad2 > 0.0) ? var_rad2 : 0.0;
}

static int32_t zigbee_analyze(const AstrolabeBurstViewC* burst,
                              const char* params_kv,
                              AstrolabeMetricC* out_metrics,
                              size_t max_metrics,
                              int32_t* out_pass) {
    if (!burst || !burst->iq_interleaved || burst->num_channels == 0u ||
        burst->samples_per_channel < 64u || !isfinite(burst->sample_rate_hz) ||
        burst->sample_rate_hz < 1.0e3 || burst->sample_rate_hz > 1.28e9 || !out_metrics ||
        max_metrics < 4u) {
        return -1;
    }
    double max_evm_limit_pct = 35.0, max_freq_limit_hz = 98000.0, req_mod_flag = 0.0;
    if (zigbee_parse_kv_double(params_kv, "max_evm_pct", &max_evm_limit_pct) < 0 ||
        zigbee_parse_kv_double(params_kv, "max_freq_err_hz", &max_freq_limit_hz) < 0 ||
        zigbee_parse_kv_double(params_kv, "require_mod", &req_mod_flag) < 0 ||
        max_evm_limit_pct <= 0.0 || max_freq_limit_hz <= 0.0) {
        return -1;
    }

    ZigbeeGateStats gate;
    if (zigbee_gate_active_burst(burst->iq_interleaved, burst->samples_per_channel,
                                 burst->sample_rate_hz, &gate) != 0) {
        return -2;
    }
    const float* iq_act = burst->iq_interleaved + 2u * gate.start;
    double freq_err_hz = 0.0, evm_pct = 0.0, dth_var = 0.0;
    zigbee_analyze_cw_and_mod_var(iq_act, gate.count, burst->sample_rate_hz, gate.rms_amp,
                                  &freq_err_hz, &evm_pct, &dth_var);

    const int is_modulated = (gate.rms_dbm > -180.0 && dth_var > 1.0e-2) ? 1 : 0;
    int dsss_valid = 0;
    if (is_modulated) {
        if (burst->sample_rate_hz >= 2.0e6 &&
            (double)gate.count >= 2.0 * ZIGB_SYM_DUR_S * burst->sample_rate_hz) {
            if (zigbee_analyze_oqpsk_dsss(iq_act, gate.count, burst->sample_rate_hz, gate.rms_amp,
                                          freq_err_hz, &freq_err_hz, &evm_pct, &dsss_valid) < 0) {
                return -2;
            }
        } else {
            evm_pct = 100.0;
        }
    }

    out_metrics[0] = (AstrolabeMetricC){"POWER_RMS", gate.rms_dbm, "dBm"};
    out_metrics[1] = (AstrolabeMetricC){"POWER_PEAK", gate.peak_dbm, "dBm"};
    out_metrics[2] = (AstrolabeMetricC){"FREQ_ERROR", freq_err_hz, "Hz"};
    out_metrics[3] = (AstrolabeMetricC){"EVM_RMS_PCT", evm_pct, "%"};

    const int mod_ok = (req_mod_flag <= 0.5) ? (is_modulated == 0 || dsss_valid != 0)
                                             : (dsss_valid != 0);
    if (out_pass) {
        *out_pass =
            (evm_pct <= max_evm_limit_pct && fabs(freq_err_hz) <= max_freq_limit_hz && mod_ok)
                ? 1
                : 0;
    }
    return 4;
}

#ifdef _WIN32
#define ASTROLABE_PLUGIN_EXPORT __declspec(dllexport)
#else
#define ASTROLABE_PLUGIN_EXPORT __attribute__((visibility("default")))
#endif

ASTROLABE_PLUGIN_EXPORT int32_t astrolabe_plugin_init(uint32_t host_abi_version,
                                                      AstrolabeRegisterPluginFn register_fn,
                                                      void* host_ctx) {
    if (host_abi_version != ASTROLABE_PLUGIN_ABI_VERSION || !register_fn) return -1;
    static const AstrolabePluginDescriptorC kDesc = {
        ASTROLABE_PLUGIN_ABI_VERSION, "ZIGBEE", "ZIGB", "1.0.0", &zigbee_analyze,
        0.5, 2.0e6, 10.0, -20.0,
    };
    return register_fn(&kDesc, host_ctx);
}
