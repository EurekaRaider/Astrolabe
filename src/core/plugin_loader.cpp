#include <astrolabe/plugin/plugin_abi.h>
#include <astrolabe/plugin/standard_module.hpp>

#include <filesystem>
#include <sstream>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <dlfcn.h>
#endif

namespace astrolabe {

namespace {

class CAbiDemodulator final : public IDemodulator {
public:
    explicit CAbiDemodulator(AstrolabePluginDescriptorC desc) : desc_(desc) {}

    Result<MeasurementResult> analyze(const CalibratedIqBurst& burst,
                                      const ParameterMap& params) override {
        if (!desc_.analyze_fn) {
            return make_error(ErrorCode::NotSupported, "Plugin does not implement analyze_fn");
        }

        std::ostringstream kv;
        bool first = true;
        for (const auto& [k, v] : params) {
            if (!first) kv << ';';
            kv << k << '=' << v;
            first = false;
        }
        const std::string kv_str = kv.str();

        AstrolabeBurstViewC view{};
        view.iq_interleaved =
            burst.samples.empty() ? nullptr : reinterpret_cast<const float*>(burst.samples.data());
        view.num_channels = burst.meta.num_channels;
        view.samples_per_channel = burst.meta.samples_per_channel;
        view.center_freq_hz = burst.meta.center_freq_hz;
        view.sample_rate_hz = burst.meta.sample_rate_hz;
        view.bandwidth_hz = burst.meta.bandwidth_hz;
        view.calibration_version = burst.meta.calibration_version;

        constexpr std::size_t kMaxMetrics = 64;
        AstrolabeMetricC raw_metrics[kMaxMetrics]{};
        int32_t pass_flag = 1;

        const int32_t count =
            desc_.analyze_fn(&view, kv_str.c_str(), raw_metrics, kMaxMetrics, &pass_flag);
        if (count < 0) {
            return make_error(ErrorCode::PluginLoadError,
                              "External plugin analyze_fn returned error");
        }

        MeasurementResult res;
        res.standard = desc_.standard_name ? desc_.standard_name : "UNKNOWN";
        res.pass = (pass_flag != 0);
        res.calibration_version = burst.meta.calibration_version;
        const std::size_t n = static_cast<std::size_t>(count) < kMaxMetrics
                                  ? static_cast<std::size_t>(count)
                                  : kMaxMetrics;
        res.metrics.reserve(n);
        for (std::size_t i = 0; i < n; ++i) {
            res.metrics.push_back(MetricEntry{
                raw_metrics[i].name ? raw_metrics[i].name : "",
                raw_metrics[i].value,
                raw_metrics[i].unit ? raw_metrics[i].unit : "",
            });
        }
        return res;
    }

private:
    AstrolabePluginDescriptorC desc_;
};

class CAbiStandardModule final : public IStandardModule {
public:
    explicit CAbiStandardModule(AstrolabePluginDescriptorC desc) : desc_(desc) {}

    std::string name() const override { return desc_.standard_name ? desc_.standard_name : ""; }
    std::string scpi_prefix() const override { return desc_.scpi_prefix ? desc_.scpi_prefix : ""; }
    std::string version() const override { return desc_.version_str ? desc_.version_str : "0.0.0"; }

    std::unique_ptr<IDemodulator> create_demodulator() const override {
        return std::make_unique<CAbiDemodulator>(desc_);
    }

    std::unique_ptr<IWaveformGenerator> create_waveform_generator() const override {
        return nullptr;
    }

private:
    AstrolabePluginDescriptorC desc_;
};

struct RegisterCallbackCtx {
    StandardRegistry* registry{nullptr};
    std::size_t registered_count{0};
};

int32_t c_abi_register_callback(const AstrolabePluginDescriptorC* desc, void* host_ctx) {
    if (!desc || !host_ctx || desc->abi_version != ASTROLABE_PLUGIN_ABI_VERSION) {
        return -1;
    }
    auto* ctx = static_cast<RegisterCallbackCtx*>(host_ctx);
    auto mod = std::make_shared<CAbiStandardModule>(*desc);
    auto res = ctx->registry->register_module(std::move(mod));
    if (!res) {
        return -2;
    }
    ++ctx->registered_count;
    return 0;
}

bool is_shared_lib_extension(const std::filesystem::path& p) {
    const auto ext = p.extension().string();
#ifdef _WIN32
    return ext == ".dll";
#elif defined(__APPLE__)
    return ext == ".dylib";
#else
    return ext == ".so";
#endif
}

} // namespace

Result<std::size_t> StandardRegistry::load_external_plugins_from_dir(const std::string& dir_path) {
    namespace fs = std::filesystem;
    if (dir_path.empty() || !fs::exists(dir_path)) {
        return std::size_t{0};
    }

    RegisterCallbackCtx ctx{this, 0};
    for (const auto& entry : fs::directory_iterator(dir_path)) {
        if (!entry.is_regular_file() || !is_shared_lib_extension(entry.path())) {
            continue;
        }
        const std::string path_str = entry.path().string();
#ifdef _WIN32
        HMODULE handle = LoadLibraryA(path_str.c_str());
        if (!handle) {
            return make_error(ErrorCode::PluginLoadError, "Failed to load plugin: " + path_str);
        }
        auto init_fn = reinterpret_cast<AstrolabePluginInitFn>(
            GetProcAddress(handle, "astrolabe_plugin_init"));
        if (!init_fn) {
            FreeLibrary(handle);
            return make_error(ErrorCode::PluginLoadError,
                              "Missing astrolabe_plugin_init in: " + path_str);
        }
        loaded_handles_.push_back(reinterpret_cast<void*>(handle));
#else
        void* handle = dlopen(path_str.c_str(), RTLD_NOW | RTLD_LOCAL);
        if (!handle) {
            return make_error(ErrorCode::PluginLoadError,
                              "Failed to dlopen plugin: " + path_str);
        }
        auto init_fn =
            reinterpret_cast<AstrolabePluginInitFn>(dlsym(handle, "astrolabe_plugin_init"));
        if (!init_fn) {
            dlclose(handle);
            return make_error(ErrorCode::PluginLoadError,
                              "Missing astrolabe_plugin_init in: " + path_str);
        }
        loaded_handles_.push_back(handle);
#endif
        if (init_fn(ASTROLABE_PLUGIN_ABI_VERSION, &c_abi_register_callback, &ctx) != 0) {
            return make_error(ErrorCode::PluginLoadError,
                              "Plugin initialization failed: " + path_str);
        }
    }
    return ctx.registered_count;
}

} // namespace astrolabe
