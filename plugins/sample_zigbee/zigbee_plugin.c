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

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int32_t zigbee_analyze(const AstrolabeBurstViewC* burst,
                              const char* params_kv,
                              AstrolabeMetricC* out_metrics,
                              size_t max_metrics,
                              int32_t* out_pass) {
    (void)params_kv;
    if (!burst || !burst->iq_interleaved || burst->samples_per_channel < 64 || !out_metrics ||
        max_metrics < 4) {
        return -1;
    }

    const size_t n = burst->samples_per_channel;
    const float* iq = burst->iq_interleaved;

    /* 1. Compute RMS & Peak power directly from calibrated sqrt(mW) baseband IQ */
    double sum_mw = 0.0;
    double peak_mw = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const double re = iq[2 * i];
        const double im = iq[2 * i + 1];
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

    for (size_t i = 0; i < n; ++i) {
        const double re = iq[2 * i] / rms_amp;
        const double im = iq[2 * i + 1] / rms_amp;
        const double mag = sqrt(re * re + im * im);
        const double dm = mag - 1.0;
        env_err_sq += dm * dm;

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
        *out_pass = (evm_pct <= 35.0 && fabs(freq_err_hz) <= 98000.0) ? 1 : 0;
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
    };
    return register_fn(&kDesc, host_ctx);
}
