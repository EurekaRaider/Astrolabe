#pragma once

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ASTROLABE_PLUGIN_ABI_VERSION 1u

typedef struct AstrolabeMetricC {
    const char* name;
    double value;
    const char* unit;
} AstrolabeMetricC;

typedef struct AstrolabeBurstViewC {
    const float* iq_interleaved; /* [I0, Q0, I1, Q1, ...] in sqrt(mW) at DUT plane */
    size_t num_channels;
    size_t samples_per_channel;
    double center_freq_hz;
    double sample_rate_hz;
    double bandwidth_hz;
    uint64_t calibration_version;
} AstrolabeBurstViewC;

typedef struct AstrolabePluginDescriptorC {
    uint32_t abi_version;
    const char* standard_name;   /* e.g. "ZIGBEE", "LTE", "NR5G" */
    const char* scpi_prefix;     /* e.g. "ZIGB", "LTE", "NR5G" */
    const char* version_str;
    /* Analyze calibrated baseband IQ and write up to max_metrics entries.
     * Returns number of metrics written, or negative error code on failure. */
    int32_t (*analyze_fn)(
        const AstrolabeBurstViewC* burst,
        const char* params_kv,
        AstrolabeMetricC* out_metrics,
        size_t max_metrics,
        int32_t* out_pass);
} AstrolabePluginDescriptorC;

typedef int32_t (*AstrolabeRegisterPluginFn)(const AstrolabePluginDescriptorC* desc, void* host_ctx);

/* Every external .so / .dylib / .dll standard plugin exports this single C entry point. */
typedef int32_t (*AstrolabePluginInitFn)(
    uint32_t host_abi_version,
    AstrolabeRegisterPluginFn register_fn,
    void* host_ctx);

#ifdef __cplusplus
}
#endif
