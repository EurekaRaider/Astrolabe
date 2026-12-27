#include <astrolabe/core/async_logger.hpp>
#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/plugin/plugin_abi.h>
#include <astrolabe/plugin/standard_module.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <dlfcn.h>
#endif

namespace astrolabe {

namespace {

void close_shared_lib_handle(void* handle) noexcept {
    if (!handle) return;
#ifdef _WIN32
    FreeLibrary(reinterpret_cast<HMODULE>(handle));
#else
    dlclose(handle);
#endif
}

[[nodiscard]] std::string serialize_params_kv(const ParameterMap& params) {
    std::ostringstream kv;
    bool first = true;
    for (const auto& [k, v] : params) {
        if (!first) kv << ';';
        kv << k << '=' << v;
        first = false;
    }
    return kv.str();
}

[[nodiscard]] std::vector<MetricEntry> collect_c_abi_metrics(const AstrolabeMetricC* raw_metrics,
                                                             std::size_t max_metrics,
                                                             std::int32_t count) {
    const std::size_t n = static_cast<std::size_t>(count) < max_metrics
                              ? static_cast<std::size_t>(count)
                              : max_metrics;
    std::vector<MetricEntry> out;
    out.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
        out.push_back(MetricEntry{
            raw_metrics[i].name ? raw_metrics[i].name : "",
            raw_metrics[i].value,
            raw_metrics[i].unit ? raw_metrics[i].unit : "",
        });
    }
    return out;
}

class CAbiDemodulator final : public IDemodulator {
public:
    CAbiDemodulator(AstrolabePluginDescriptorC desc,
                    std::string std_name,
                    std::shared_ptr<void> lib_handle)
        : desc_(desc),
          standard_name_(std::move(std_name)),
          lib_handle_(std::move(lib_handle)) {}

    [[nodiscard]] Result<MeasurementResult> analyze(const CalibratedIqBurst& burst,
                                                    const ParameterMap& params) override {
        if (!desc_.analyze_fn) {
            return make_error(ErrorCode::NotSupported, "Plugin does not implement analyze_fn");
        }
        if (burst.meta.num_channels == 0 || burst.meta.samples_per_channel == 0 ||
            burst.samples.size() / burst.meta.num_channels < burst.meta.samples_per_channel) {
            return make_error(ErrorCode::InvalidArgument,
                              "Invalid or truncated CalibratedIqBurst passed to C-ABI plugin");
        }

        const std::string kv_str = serialize_params_kv(params);
        AstrolabeBurstViewC view{};
        view.iq_interleaved = reinterpret_cast<const float*>(burst.samples.data());
        view.num_channels = burst.meta.num_channels;
        view.samples_per_channel = burst.meta.samples_per_channel;
        view.center_freq_hz = burst.meta.center_freq_hz;
        view.sample_rate_hz = burst.meta.sample_rate_hz;
        view.bandwidth_hz = burst.meta.bandwidth_hz;
        view.calibration_version = burst.meta.calibration_version;

        constexpr std::size_t kMaxMetrics = 64;
        AstrolabeMetricC raw_metrics[kMaxMetrics]{};
        std::int32_t pass_flag = 1;

        const std::int32_t rc =
            desc_.analyze_fn(&view, kv_str.c_str(), raw_metrics, kMaxMetrics, &pass_flag);
        if (rc == -1) {
            return make_error(ErrorCode::InvalidArgument,
                              "External plugin analyze_fn rejected invalid arguments (rc=-1)");
        }
        if (rc < -1) {
            return make_error(ErrorCode::ScpiExecutionError,
                              "External plugin analyze_fn execution failed (rc=" +
                                  std::to_string(rc) + ")");
        }

        MeasurementResult res;
        res.standard = standard_name_;
        res.pass = (pass_flag != 0);
        res.calibration_version = burst.meta.calibration_version;
        res.metrics = collect_c_abi_metrics(raw_metrics, kMaxMetrics, rc);
        return res;
    }

private:
    AstrolabePluginDescriptorC desc_;
    std::string standard_name_;
    std::shared_ptr<void> lib_handle_;
};

class CAbiStandardModule final : public IStandardModule {
public:
    CAbiStandardModule(AstrolabePluginDescriptorC desc, std::shared_ptr<void> lib_handle)
        : desc_(desc),
          name_(desc.standard_name ? desc.standard_name : "UNKNOWN"),
          prefix_(desc.scpi_prefix ? trim(desc.scpi_prefix) : ""),
          version_(desc.version_str ? desc.version_str : "0.0.0"),
          lib_handle_(std::move(lib_handle)) {}

    [[nodiscard]] std::string name() const override { return name_; }
    [[nodiscard]] std::string scpi_prefix() const override { return prefix_; }
    [[nodiscard]] std::string version() const override { return version_; }

    [[nodiscard]] std::unique_ptr<IDemodulator> create_demodulator() const override {
        return std::make_unique<CAbiDemodulator>(desc_, name_, lib_handle_);
    }

    [[nodiscard]] std::unique_ptr<IWaveformGenerator> create_waveform_generator() const override {
        return nullptr;
    }

    [[nodiscard]] bool supports_waveform_generation() const noexcept override { return false; }
    [[nodiscard]] bool is_external_plugin() const noexcept override { return true; }

    [[nodiscard]] SignalCharacteristics signal_characteristics(
        const VsaConfig& vsa,
        const ParameterMap& /*params*/) const override {
        const double fallback_bw_hz =
            (std::isfinite(vsa.bandwidth_hz) && vsa.bandwidth_hz > 0.0) ? vsa.bandwidth_hz : 1e6;
        return SignalCharacteristics{
            .papr_db = (std::isfinite(desc_.papr_db) && desc_.papr_db > 0.0) ? desc_.papr_db : 0.0,
            .occupied_bw_hz = (std::isfinite(desc_.occupied_bw_hz) && desc_.occupied_bw_hz > 0.0)
                                  ? desc_.occupied_bw_hz
                                  : fallback_bw_hz,
            .min_required_snr_db =
                (std::isfinite(desc_.min_required_snr_db) && desc_.min_required_snr_db > 0.0)
                    ? desc_.min_required_snr_db
                    : 10.0,
            .required_evm_floor_db =
                (std::isfinite(desc_.required_evm_floor_db) && desc_.required_evm_floor_db < 0.0)
                    ? desc_.required_evm_floor_db
                    : -20.0,
        };
    }

private:
    AstrolabePluginDescriptorC desc_;
    std::string name_;
    std::string prefix_;
    std::string version_;
    std::shared_ptr<void> lib_handle_;
};

struct RegisterCallbackCtx {
    std::shared_ptr<void> lib_handle;
    std::vector<std::shared_ptr<IStandardModule>> pending_modules;
};

extern "C" {
static std::int32_t c_abi_register_callback(const AstrolabePluginDescriptorC* desc,
                                            void* host_ctx) noexcept {
    if (!desc || !host_ctx || desc->abi_version != ASTROLABE_PLUGIN_ABI_VERSION ||
        !desc->analyze_fn || !desc->scpi_prefix) {
        return -1;
    }
    try {
        if (trim_view(desc->scpi_prefix).empty()) {
            return -1;
        }
        auto* ctx = static_cast<RegisterCallbackCtx*>(host_ctx);
        ctx->pending_modules.push_back(std::make_shared<CAbiStandardModule>(*desc, ctx->lib_handle));
        return 0;
    } catch (...) {
        return -1;
    }
}
} // extern "C"

[[nodiscard]] bool is_shared_lib_extension(const std::filesystem::path& p) {
    const auto ext = p.extension().string();
#ifdef _WIN32
    return ext == ".dll";
#elif defined(__APPLE__)
    return ext == ".dylib";
#else
    return ext == ".so";
#endif
}

[[nodiscard]] bool open_shared_lib_and_init_fn(const std::filesystem::path& file_path,
                                               void*& out_raw_handle,
                                               AstrolabePluginInitFn& out_init_fn,
                                               std::string& out_err) {
    const std::string path_str = file_path.string();
    out_raw_handle = nullptr;
    out_init_fn = nullptr;

#ifdef _WIN32
    HMODULE handle = LoadLibraryW(file_path.c_str());
    if (!handle) {
        out_err = "Failed to load plugin: " + path_str +
                  " (Win32 error " + std::to_string(GetLastError()) + ")";
        AsyncLogger::global().log(LogLevel::Warn, "PLUGIN", out_err);
        return false;
    }
    out_raw_handle = reinterpret_cast<void*>(handle);
    FARPROC proc = GetProcAddress(handle, "astrolabe_plugin_init");
    if (proc) {
        static_assert(sizeof(out_init_fn) == sizeof(proc));
        std::memcpy(&out_init_fn, &proc, sizeof(out_init_fn));
    }
#else
    void* handle = dlopen(path_str.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (!handle) {
        const char* dl_err = dlerror();
        out_err = "Failed to dlopen plugin: " + path_str +
                  (dl_err ? (std::string(" (") + dl_err + ")") : std::string{});
        AsyncLogger::global().log(LogLevel::Warn, "PLUGIN", out_err);
        return false;
    }
    out_raw_handle = handle;
    void* sym = dlsym(handle, "astrolabe_plugin_init");
    if (sym) {
        static_assert(sizeof(out_init_fn) == sizeof(sym));
        std::memcpy(&out_init_fn, &sym, sizeof(out_init_fn));
    }
#endif
    return true;
}

[[nodiscard]] bool load_single_plugin_file(
    const std::filesystem::path& file_path,
    std::shared_ptr<void>& out_handle,
    std::vector<std::shared_ptr<IStandardModule>>& out_modules,
    std::string& out_err) {
    void* raw_handle = nullptr;
    AstrolabePluginInitFn init_fn = nullptr;
    if (!open_shared_lib_and_init_fn(file_path, raw_handle, init_fn, out_err)) {
        return false;
    }

    const std::string path_str = file_path.string();
    std::shared_ptr<void> shared_handle(raw_handle, &close_shared_lib_handle);
    if (!init_fn) {
        out_err = "Missing astrolabe_plugin_init in: " + path_str;
        AsyncLogger::global().log(LogLevel::Warn, "PLUGIN", out_err);
        return false;
    }

    // Stage descriptors before committing so a failing init_fn never leaves partial modules.
    RegisterCallbackCtx ctx{shared_handle, {}};
    if (init_fn(ASTROLABE_PLUGIN_ABI_VERSION, &c_abi_register_callback, &ctx) != 0 ||
        ctx.pending_modules.empty()) {
        out_err = "Plugin initialization failed: " + path_str;
        AsyncLogger::global().log(LogLevel::Warn, "PLUGIN", out_err);
        return false;
    }

    out_handle = std::move(shared_handle);
    out_modules = std::move(ctx.pending_modules);
    return true;
}

[[nodiscard]] Result<std::vector<std::filesystem::path>> collect_sorted_plugin_candidates(
    const std::string& dir_path,
    bool& out_iter_failed,
    std::string& out_err) {
    namespace fs = std::filesystem;
    out_iter_failed = false;
    std::error_code ec;
    fs::directory_iterator it(dir_path, ec);
    if (ec) {
        return make_error(ErrorCode::PluginLoadError,
                          "Failed to open plugins directory '" + dir_path + "': " + ec.message());
    }

    std::vector<fs::path> candidates;
    const fs::directory_iterator end;
    while (it != end) {
        std::error_code entry_ec;
        if (it->is_regular_file(entry_ec) && !entry_ec && is_shared_lib_extension(it->path())) {
            candidates.push_back(it->path());
        }
        it.increment(ec);
        if (ec) {
            out_err = "Directory iteration error in '" + dir_path + "': " + ec.message();
            out_iter_failed = true;
            break;
        }
    }
    std::sort(candidates.begin(), candidates.end(),
              [](const fs::path& a, const fs::path& b) { return a.string() < b.string(); });
    return candidates;
}

} // namespace

StandardRegistry::~StandardRegistry() {
    std::unordered_map<std::string, std::shared_ptr<IStandardModule>> mods;
    std::unordered_map<std::string, std::shared_ptr<void>> handles;
    {
        std::lock_guard<std::mutex> lock(mu_);
        mods.swap(modules_);
        handles.swap(loaded_handles_);
    }
    // Unmap shared libraries outside mu_ ONLY after all modules/demodulators are released.
    mods.clear();
    handles.clear();
}

Result<std::size_t> StandardRegistry::load_external_plugins_from_dir(const std::string& dir_path) {
    namespace fs = std::filesystem;
    std::error_code ec;
    if (dir_path.empty() || !fs::exists(dir_path, ec) || ec) {
        return std::size_t{0};
    }

    bool iter_failed = false;
    std::string last_err;
    auto cand_res = collect_sorted_plugin_candidates(dir_path, iter_failed, last_err);
    if (!cand_res) {
        return std::unexpected(cand_res.error());
    }

    std::size_t total_registered = 0;
    for (const auto& candidate : *cand_res) {
        std::shared_ptr<void> shared_handle;
        std::vector<std::shared_ptr<IStandardModule>> staged;
        if (!load_single_plugin_file(candidate, shared_handle, staged, last_err)) {
            continue;
        }
        std::size_t committed = 0;
        for (auto& mod : staged) {
            if (auto r = register_module(std::move(mod)); r) {
                ++committed;
            } else {
                last_err = r.error().message;
            }
        }
        if (committed > 0) {
            total_registered += committed;
            std::error_code canon_ec;
            const auto canon_path = fs::weakly_canonical(candidate, canon_ec);
            const std::string key_path =
                canon_ec ? candidate.lexically_normal().string() : canon_path.string();
            std::shared_ptr<void> displaced_handle;
            {
                std::lock_guard<std::mutex> lock(mu_);
                auto& slot = loaded_handles_[key_path];
                displaced_handle = std::move(slot);
                slot = std::move(shared_handle);
            }
        }
    }

    if ((!cand_res->empty() || iter_failed) && total_registered == 0 && !last_err.empty()) {
        return make_error(ErrorCode::PluginLoadError, last_err);
    }
    return total_registered;
}

} // namespace astrolabe
