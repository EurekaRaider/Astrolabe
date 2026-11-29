/*
 * Astrolabe External C-ABI Standard Plugin Sample: IEEE 802.15.4 Zigbee (2.4 GHz O-QPSK)
 *
 * Built as a 100% standalone shared library (.dylib / .so / .dll) with ZERO linkage
 * to any Astrolabe C++ libraries — proving strict binary ABI stability & hot extensibility.
 */
#include <astrolabe/plugin/plugin_abi.h>

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int parse_kv_double(const char* params_kv, const char* key, double* out_val) {
    if (!params_kv || !key || !out_val) {
        return 0;
    }
    const size_t klen = strlen(key);
    const char* p = params_kv;
    while (*p != '\0') {
        const char* semi = strchr(p, ';');
        const char* nl = strchr(p, '\n');
        const char* line_end = semi;
        if (nl && (!line_end || nl < line_end)) {
            line_end = nl;
        }
        const size_t line_len = line_end ? (size_t)(line_end - p) : strlen(p);
        if (line_len > klen + 1 && strncmp(p, key, klen) == 0 && p[klen] == '=') {
            char buf[64];
            const size_t vlen = line_len - (klen + 1);
            if (vlen < sizeof(buf)) {
                memcpy(buf, p + klen + 1, vlen);
                buf[vlen] = '\0';
                char* endptr = NULL;
                const double v = strtod(buf, &endptr);
                if (endptr != buf && *endptr == '\0' && isfinite(v)) {
                    *out_val = v;
                    return 1;
                }
            }
        }
        if (!line_end) {
            break;
        }
        p = line_end + 1;
    }
    return 0;
}

static int32_t zigbee_analyze(const AstrolabeBurstViewC* burst,
                              const char* params_kv,
                              AstrolabeMetricC* out_metrics,
                              size_t max_metrics,
                              int32_t* out_pass) {
    if (!burst || !burst->iq_interleaved || burst->num_channels == 0 ||
        burst->samples_per_channel < 64 || !isfinite(burst->sample_rate_hz) ||
        burst->sample_rate_hz <= 0.0 || !out_metrics || max_metrics < 4) {
        return -1;
    }

    double max_evm_limit_pct = 35.0;
    double max_freq_limit_hz = 98000.0;
    double req_mod_flag = 0.0;
    (void)parse_kv_double(params_kv, "max_evm_pct", &max_evm_limit_pct);
    (void)parse_kv_double(params_kv, "max_freq_err_hz", &max_freq_limit_hz);
    (void)parse_kv_double(params_kv, "require_mod", &req_mod_flag);

    const size_t n = burst->samples_per_channel;
    const float* iq = burst->iq_interleaved;

    /* 1. Compute RMS & Peak power directly from calibrated sqrt(mW) baseband IQ */
    double sum_mw = 0.0;
    double peak_mw = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const double re = iq[2 * i];
        const double im = iq[2 * i + 1];
        if (!isfinite(re) || !isfinite(im)) {
            return -2;
        }
        const double p = re * re + im * im;
        sum_mw += p;
        if (p > peak_mw) peak_mw = p;
    }
    const double mean_mw = sum_mw / (double)n;
    const double rms_amp = sqrt(mean_mw > 1e-20 ? mean_mw : 1e-20);
    const double rms_dbm = 10.0 * log10(mean_mw > 1e-20 ? mean_mw : 1e-20);
    const double peak_dbm = 10.0 * log10(peak_mw > 1e-20 ? peak_mw : 1e-20);

    /* 2. IEEE 802.15.4 O-QPSK constant-envelope amplitude EVM & 4th-power frequency error */
    double env_err_sq = 0.0;
    double c4_re_prev = 0.0;
    double c4_im_prev = 0.0;
    double dphi_acc_re = 0.0;
    double dphi_acc_im = 0.0;
    double prev_re = 0.0;
    double prev_im = 0.0;
    double dtheta_sum = 0.0;
    double dtheta_sq_sum = 0.0;

    for (size_t i = 0; i < n; ++i) {
        const double re = iq[2 * i] / rms_amp;
        const double im = iq[2 * i + 1] / rms_amp;
        const double mag = sqrt(re * re + im * im);
        const double dm = mag - 1.0;
        env_err_sq += dm * dm;

        if (i > 0) {
            const double d_re = re * prev_re + im * prev_im;
            const double d_im = im * prev_re - re * prev_im;
            const double dth = atan2(d_im, d_re);
            dtheta_sum += dth;
            dtheta_sq_sum += dth * dth;
        }
        prev_re = re;
        prev_im = im;

        /* z^4 strips QPSK/O-QPSK 90-degree phase modulation */
        const double z2_re = re * re - im * im;
        const double z2_im = 2.0 * re * im;
        const double z4_re = z2_re * z2_re - z2_im * z2_im;
        const double z4_im = 2.0 * z2_re * z2_im;
        if (i > 0) {
            dphi_acc_re += z4_re * c4_re_prev + z4_im * c4_im_prev;
            dphi_acc_im += z4_im * c4_re_prev - z4_re * c4_im_prev;
        }
        c4_re_prev = z4_re;
        c4_im_prev = z4_im;
    }

    const double evm_pct = sqrt(env_err_sq / (double)n) * 100.0;
    const double freq_err_hz =
        (atan2(dphi_acc_im, dphi_acc_re) / 4.0) * (burst->sample_rate_hz / (2.0 * M_PI));
    const double dth_mean = dtheta_sum / (double)(n - 1);
    const double dth_var = (dtheta_sq_sum / (double)(n - 1)) - dth_mean * dth_mean;
    const int mod_ok = (req_mod_flag <= 0.5) || (dth_var > 1e-3);

    out_metrics[0].name = "POWER_RMS";
    out_metrics[0].value = rms_dbm;
    out_metrics[0].unit = "dBm";

    out_metrics[1].name = "POWER_PEAK";
    out_metrics[1].value = peak_dbm;
    out_metrics[1].unit = "dBm";

    out_metrics[2].name = "FREQ_ERROR";
    out_metrics[2].value = freq_err_hz;
    out_metrics[2].unit = "Hz";

    out_metrics[3].name = "EVM_RMS_PCT";
    out_metrics[3].value = evm_pct;
    out_metrics[3].unit = "%";

    /* IEEE 802.15.4 §12.3.4 limit: EVM <= 35%, |freq_err| <= 40 ppm (~98 kHz at 2.45 GHz) */
    if (out_pass) {
        *out_pass =
            (evm_pct <= max_evm_limit_pct && fabs(freq_err_hz) <= max_freq_limit_hz && mod_ok) ? 1
                                                                                               : 0;
    }
    return 4;
}

#ifdef _WIN32
#define ASTROLABE_PLUGIN_EXPORT __declspec(dllexport)
#else
#define ASTROLABE_PLUGIN_EXPORT __attribute__((visibility("default")))
#endif

ASTROLABE_PLUGIN_EXPORT int32_t astrolabe_plugin_init(
    uint32_t host_abi_version,
    AstrolabeRegisterPluginFn register_fn,
    void* host_ctx) {
    if (host_abi_version != ASTROLABE_PLUGIN_ABI_VERSION || !register_fn) {
        return -1;
    }
    static const AstrolabePluginDescriptorC kDesc = {
        ASTROLABE_PLUGIN_ABI_VERSION,
        "ZIGBEE",
        "ZIGB",
        "1.0.0",
        &zigbee_analyze,
        0.5,       /* papr_db (constant-envelope O-QPSK) */
        2.0e6,     /* occupied_bw_hz (IEEE 802.15.4 2 MHz) */
        10.0,      /* min_required_snr_db */
        -20.0,     /* required_evm_floor_db */
    };
    return register_fn(&kDesc, host_ctx);
}
