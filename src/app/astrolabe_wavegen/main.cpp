#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/plugin/standard_module.hpp>
#include <astrolabe/standards/bluetooth/bt_module.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>
#include <astrolabe/standards/lte/lte_module.hpp>
#include <astrolabe/standards/nr/nr_module.hpp>
#include <astrolabe/standards/wifi/wifi_module.hpp>
#include <astrolabe/waveform/sigmf.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <optional>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

namespace {

struct WavegenOptions {
    std::string inspect_path;
    std::string import_raw_path;
    std::string standard;
    std::string params_str;
    std::string out_stem;
    std::string export_raw_path;
    std::string plugins_dir;
    std::optional<double> sample_rate_hz;
    astrolabe::waveform::SampleEncoding encoding{astrolabe::waveform::SampleEncoding::Cf32Le};
    bool show_help{false};
};

void print_usage() {
    std::cout
        << "Astrolabe Offline Waveform Generator & Inspector (v1.0.0)\n"
        << "Usage:\n"
        << "  astrolabe-wavegen --standard <gprf|bt|wifi|lte|nr5g> --out <path_stem> [options]\n"
        << "  astrolabe-wavegen --import-raw <raw_file> --srate <hz> --out <path_stem> [options]\n"
        << "  astrolabe-wavegen --inspect <path_or_sigmf_meta>\n\n"
        << "Options:\n"
        << "  --standard <name>    Standard prefix (gprf, bt, wifi, lte, nr5g, or loaded plugin)\n"
        << "  --params <k=v;...>   Semicolon-separated parameters, e.g.:\n"
        << "                       \"mode=ble1m;payload=prbs9;len=37;srate=8e6;idle_us=150\"\n"
        << "  --out <stem>         Output SigMF path stem (writes .sigmf-meta + .sigmf-data)\n"
        << "  --encoding <fmt>     cf32 (default) | ci16\n"
        << "  --import-raw <file>  Import raw interleaved IQ binary and save as SigMF\n"
        << "  --srate <hz>         Sample rate in Hz for --import-raw (alias: --sample-rate)\n"
        << "  --export-raw <path>  Also export raw headerless interleaved IQ binary\n"
        << "  --plugins-dir <dir>  Optional external C-ABI plugins directory\n"
        << "  --inspect <path>     Inspect an existing SigMF waveform pair\n";
}

[[nodiscard]] astrolabe::Result<astrolabe::ParameterMap> parse_kv_params(const std::string& raw) {
    astrolabe::ParameterMap out;
    std::istringstream iss(raw);
    std::string tok;
    while (std::getline(iss, tok, ';')) {
        const std::string_view trimmed = astrolabe::trim_view(tok);
        if (trimmed.empty()) continue;
        const std::size_t eq = trimmed.find('=');
        if (eq == std::string_view::npos) {
            return astrolabe::make_error(astrolabe::ErrorCode::InvalidArgument,
                                         "Malformed --params token (expected k=v): '" +
                                             std::string(trimmed) + "'");
        }
        const std::string_view key_sv = astrolabe::trim_view(trimmed.substr(0, eq));
        const std::string_view val_sv = astrolabe::trim_view(trimmed.substr(eq + 1));
        if (key_sv.empty() || val_sv.empty()) {
            return astrolabe::make_error(astrolabe::ErrorCode::InvalidArgument,
                                         "Empty key or value in --params token: '" +
                                             std::string(trimmed) + "'");
        }
        out[astrolabe::to_lower(key_sv)] = std::string(val_sv);
    }
    return out;
}

[[nodiscard]] astrolabe::Result<astrolabe::waveform::SampleEncoding> parse_encoding_arg(
    std::string_view raw) {
    const std::string enc = astrolabe::to_upper(astrolabe::trim(raw));
    if (enc == "CF32" || enc == "FC32") {
        return astrolabe::waveform::SampleEncoding::Cf32Le;
    }
    if (enc == "CI16" || enc == "SC16") {
        return astrolabe::waveform::SampleEncoding::Ci16Le;
    }
    return astrolabe::make_error(astrolabe::ErrorCode::InvalidArgument,
                                 "Unsupported --encoding '" + std::string(raw) +
                                     "' (expected cf32|fc32|ci16|sc16)");
}

[[nodiscard]] astrolabe::Result<void> apply_wavegen_flag(std::string_view arg,
                                                         const char* val,
                                                         WavegenOptions& opts) {
    struct StrOpt {
        std::string_view flag;
        std::string WavegenOptions::* field;
    };
    constexpr std::array<StrOpt, 7> kStrOpts{{
        {"--inspect", &WavegenOptions::inspect_path},
        {"--import-raw", &WavegenOptions::import_raw_path},
        {"--standard", &WavegenOptions::standard},
        {"--params", &WavegenOptions::params_str},
        {"--out", &WavegenOptions::out_stem},
        {"--export-raw", &WavegenOptions::export_raw_path},
        {"--plugins-dir", &WavegenOptions::plugins_dir},
    }};
    for (const auto& so : kStrOpts) {
        if (arg == so.flag) {
            opts.*(so.field) = val;
            return {};
        }
    }
    if (arg == "--srate" || arg == "--sample-rate") {
        auto sr_hz = astrolabe::parse_double(val);
        if (!sr_hz || !std::isfinite(*sr_hz) || !(*sr_hz > 0.0)) {
            return astrolabe::make_error(astrolabe::ErrorCode::InvalidArgument,
                                         "Invalid positive sample rate for " + std::string(arg) +
                                             ": '" + std::string(val) + "'");
        }
        opts.sample_rate_hz = *sr_hz;
        return {};
    }
    if (arg == "--encoding") {
        auto enc = parse_encoding_arg(val);
        if (!enc) return std::unexpected(enc.error());
        opts.encoding = *enc;
        return {};
    }
    return astrolabe::make_error(astrolabe::ErrorCode::InvalidArgument,
                                 "Unknown argument: " + std::string(arg));
}

[[nodiscard]] bool is_wavegen_value_flag(std::string_view arg) noexcept {
    return arg == "--inspect" || arg == "--import-raw" || arg == "--standard" ||
           arg == "--params" || arg == "--out" || arg == "--export-raw" ||
           arg == "--plugins-dir" || arg == "--srate" || arg == "--sample-rate" ||
           arg == "--encoding";
}

[[nodiscard]] astrolabe::Result<WavegenOptions> parse_wavegen_args(int argc, char** argv) {
    WavegenOptions opts;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            opts.show_help = true;
            return opts;
        }
        if (!is_wavegen_value_flag(arg)) {
            return astrolabe::make_error(astrolabe::ErrorCode::InvalidArgument,
                                         "Unknown argument: " + arg);
        }
        if (i + 1 >= argc) {
            return astrolabe::make_error(astrolabe::ErrorCode::InvalidArgument,
                                         "Missing value for " + arg);
        }
        if (auto r = apply_wavegen_flag(arg, argv[++i], opts); !r) {
            return std::unexpected(r.error());
        }
    }
    const int mode_count = (!opts.inspect_path.empty() ? 1 : 0) +
                           (!opts.import_raw_path.empty() ? 1 : 0) +
                           (!opts.standard.empty() ? 1 : 0);
    if (mode_count > 1) {
        return astrolabe::make_error(astrolabe::ErrorCode::InvalidArgument,
                                     "--inspect, --import-raw, and --standard are mutually exclusive");
    }
    return opts;
}

[[nodiscard]] double compute_mimo_active_rms(const astrolabe::IdealBasebandWaveform& wf,
                                             std::size_t n_ch,
                                             std::size_t samps_per_ch) noexcept {
    const std::size_t active_per_ch =
        (wf.packet_samples > 0) ? std::min(wf.packet_samples, samps_per_ch) : samps_per_ch;
    if (active_per_ch == 0 || n_ch == 0) return 0.0;
    double mean_mw_sum = 0.0;
    for (std::size_t ch = 0; ch < n_ch; ++ch) {
        const auto ch_span = std::span<const astrolabe::ComplexF>(
            wf.samples.data() + ch * samps_per_ch, active_per_ch);
        mean_mw_sum += astrolabe::dsp::compute_power_stats_mw(ch_span).mean_mw;
    }
    return std::sqrt(mean_mw_sum / static_cast<double>(n_ch));
}

int run_inspect(const std::string& inspect_path) {
    auto wf_res = astrolabe::waveform::SigMfCodec::load(inspect_path);
    if (!wf_res) {
        std::cerr << "Failed to inspect SigMF: " << wf_res.error().message << "\n";
        return 1;
    }
    const auto& wf = *wf_res;
    const std::size_t n_ch = std::max<std::size_t>(1, wf.num_channels);
    const std::size_t samps_per_ch = wf.samples.size() / n_ch;
    const double active_rms = compute_mimo_active_rms(wf, n_ch, samps_per_ch);
    const double duration_us =
        (wf.sample_rate_hz > 0.0)
            ? (static_cast<double>(samps_per_ch) / wf.sample_rate_hz * 1e6)
            : 0.0;
    std::cout << std::fixed << std::setprecision(3)
              << "Standard       : " << wf.standard_name << "\n"
              << "Description    : " << wf.description << "\n"
              << "Channels       : " << n_ch << "\n"
              << "Sample Rate    : " << (wf.sample_rate_hz / 1e6) << " MSps\n"
              << "Samples/Ch     : " << samps_per_ch << " (" << duration_us << " us)\n"
              << "Total Samples  : " << wf.samples.size() << "\n"
              << "Active Packet  : " << wf.packet_samples << " samples\n"
              << "Idle Gap       : " << wf.idle_samples << " samples\n"
              << "Active RMS     : " << active_rms << "\n"
              << "PAPR           : " << wf.papr_db << " dB\n";
    return 0;
}

[[nodiscard]] astrolabe::Result<double> resolve_import_sample_rate_hz(const WavegenOptions& opts) {
    if (opts.sample_rate_hz) {
        return *opts.sample_rate_hz;
    }
    if (!opts.params_str.empty()) {
        auto params = parse_kv_params(opts.params_str);
        if (!params) return std::unexpected(params.error());
        for (const char* key : {"srate", "sample_rate_hz", "sample_rate"}) {
            if (auto it = params->find(key); it != params->end()) {
                auto sr_hz = astrolabe::parse_double(it->second);
                if (!sr_hz || !std::isfinite(*sr_hz) || !(*sr_hz > 0.0)) {
                    return astrolabe::make_error(astrolabe::ErrorCode::InvalidArgument,
                                                 "Invalid positive sample rate in --params: '" +
                                                     it->second + "'");
                }
                return *sr_hz;
            }
        }
    }
    return astrolabe::make_error(
        astrolabe::ErrorCode::InvalidArgument,
        "--import-raw requires a positive sample rate via --srate <hz> or --params \"srate=<hz>\"");
}

int save_waveform_outputs(const WavegenOptions& opts,
                          const astrolabe::IdealBasebandWaveform& wf,
                          const char* verb) {
    auto saved = astrolabe::waveform::SigMfCodec::save(opts.out_stem, wf, opts.encoding);
    if (!saved) {
        std::cerr << "Failed saving SigMF: " << saved.error().message << "\n";
        return 1;
    }
    if (!opts.export_raw_path.empty()) {
        if (auto r = astrolabe::waveform::SigMfCodec::export_raw(opts.export_raw_path, wf,
                                                                 opts.encoding);
            !r) {
            std::cerr << "Failed exporting raw binary: " << r.error().message << "\n";
            return 1;
        }
    }
    std::cout << "[astrolabe-wavegen] " << verb << " " << *saved << " (" << wf.samples.size()
              << " samples @ " << (wf.sample_rate_hz / 1e6) << " MSps, PAPR=" << std::fixed
              << std::setprecision(2) << wf.papr_db << " dB)\n";
    return 0;
}

int run_import_raw(const WavegenOptions& opts) {
    if (opts.out_stem.empty()) {
        std::cerr << "--import-raw requires --out <stem>\n";
        print_usage();
        return 1;
    }
    auto sr_hz = resolve_import_sample_rate_hz(opts);
    if (!sr_hz) {
        std::cerr << sr_hz.error().message << "\n";
        return 1;
    }
    auto wf_res =
        astrolabe::waveform::SigMfCodec::import_raw(opts.import_raw_path, *sr_hz, opts.encoding);
    if (!wf_res) {
        std::cerr << "Failed importing raw IQ: " << wf_res.error().message << "\n";
        return 1;
    }
    return save_waveform_outputs(opts, *wf_res, "Imported");
}

[[nodiscard]] astrolabe::Result<void> register_wavegen_standards(astrolabe::StandardRegistry& reg,
                                                                 const std::string& plugins_dir) {
    for (auto mod : {astrolabe::standards::create_gprf_module(),
                     astrolabe::standards::create_bluetooth_module(),
                     astrolabe::standards::create_wifi_module(),
                     astrolabe::standards::create_lte_module(),
                     astrolabe::standards::create_nr_module()}) {
        if (auto r = reg.register_module(std::move(mod)); !r) {
            return r;
        }
    }
    if (!plugins_dir.empty()) {
        std::error_code ec;
        if (!std::filesystem::exists(plugins_dir, ec) || ec ||
            !std::filesystem::is_directory(plugins_dir, ec) || ec) {
            return astrolabe::make_error(
                astrolabe::ErrorCode::PluginLoadError,
                "Explicit --plugins-dir does not exist or is not a directory: " + plugins_dir);
        }
        if (auto count = reg.load_external_plugins_from_dir(plugins_dir); !count) {
            return std::unexpected(count.error());
        }
    }
    return {};
}

int run_generate(const WavegenOptions& opts) {
    astrolabe::StandardRegistry registry;
    if (auto r = register_wavegen_standards(registry, opts.plugins_dir); !r) {
        std::cerr << "Failed to initialize standards/plugins: " << r.error().message << "\n";
        return 1;
    }
    auto mod = registry.find_by_prefix(opts.standard);
    if (!mod) {
        std::cerr << "Unknown standard: " << opts.standard << "\n";
        return 1;
    }
    auto gen = mod->create_waveform_generator();
    if (!gen) {
        std::cerr << "Standard does not support waveform generation: " << opts.standard << "\n";
        return 1;
    }
    auto raw_params = parse_kv_params(opts.params_str);
    if (!raw_params) {
        std::cerr << raw_params.error().message << "\n";
        return 1;
    }
    astrolabe::ParameterMap normalized_params;
    mod->merge_param_map(normalized_params, *raw_params);
    auto wf_res = gen->generate(normalized_params);
    if (!wf_res) {
        std::cerr << "Waveform generation failed: " << wf_res.error().message << "\n";
        return 1;
    }
    return save_waveform_outputs(opts, *wf_res, "Generated");
}

} // namespace

int main(int argc, char** argv) {
    auto opts_res = parse_wavegen_args(argc, argv);
    if (!opts_res) {
        std::cerr << opts_res.error().message << "\n";
        print_usage();
        return 1;
    }
    const WavegenOptions opts = std::move(*opts_res);
    if (opts.show_help) {
        print_usage();
        return 0;
    }
    if (!opts.inspect_path.empty()) {
        return run_inspect(opts.inspect_path);
    }
    if (!opts.import_raw_path.empty()) {
        return run_import_raw(opts);
    }
    if (opts.standard.empty()) {
        print_usage();
        return 1;
    }
    if (opts.out_stem.empty()) {
        std::cerr << "--standard requires --out <stem>\n";
        print_usage();
        return 1;
    }
    return run_generate(opts);
}
