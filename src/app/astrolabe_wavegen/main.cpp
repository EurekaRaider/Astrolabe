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
#include <cmath>
#include <iomanip>
#include <iostream>
#include <span>
#include <sstream>
#include <string>

namespace {

struct WavegenOptions {
    std::string inspect_path;
    std::string standard;
    std::string params_str;
    std::string out_stem;
    std::string export_raw_path;
    std::string plugins_dir;
    astrolabe::waveform::SampleEncoding encoding{astrolabe::waveform::SampleEncoding::Cf32Le};
    bool show_help{false};
};

void print_usage() {
    std::cout
        << "Astrolabe Offline Waveform Generator & Inspector (v1.0.0)\n"
        << "Usage:\n"
        << "  astrolabe-wavegen --standard <gprf|bt|wifi|lte|nr5g> --out <path_stem> [options]\n"
        << "  astrolabe-wavegen --inspect <path_or_sigmf_meta>\n\n"
        << "Options:\n"
        << "  --standard <name>    Standard prefix (gprf, bt, wifi, lte, nr5g, or loaded plugin)\n"
        << "  --params <k=v;...>   Semicolon-separated parameters, e.g.:\n"
        << "                       \"mode=ble1m;payload=prbs9;len=37;srate=8e6;idle_us=150\"\n"
        << "  --out <stem>         Output SigMF path stem (writes .sigmf-meta + .sigmf-data)\n"
        << "  --encoding <fmt>     cf32 (default) | ci16\n"
        << "  --export-raw <path>  Also export raw headerless interleaved IQ binary\n"
        << "  --plugins-dir <dir>  Optional external C-ABI plugins directory\n"
        << "  --inspect <path>     Inspect an existing SigMF waveform pair\n";
}

astrolabe::ParameterMap parse_kv_params(const std::string& raw) {
    astrolabe::ParameterMap out;
    std::istringstream iss(raw);
    std::string tok;
    while (std::getline(iss, tok, ';')) {
        if (tok.empty()) continue;
        const auto eq = tok.find('=');
        if (eq != std::string::npos) {
            out[tok.substr(0, eq)] = tok.substr(eq + 1);
        }
    }
    return out;
}

astrolabe::Result<WavegenOptions> parse_wavegen_args(int argc, char** argv) {
    WavegenOptions opts;
    auto next_val = [&](const std::string& flag, int& i) -> astrolabe::Result<const char*> {
        if (i + 1 >= argc) {
            return astrolabe::make_error(astrolabe::ErrorCode::InvalidArgument,
                                         "Missing value for " + flag);
        }
        return argv[++i];
    };
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            opts.show_help = true;
            return opts;
        } else if (arg == "--inspect") {
            auto v = next_val(arg, i);
            if (!v) return std::unexpected(v.error());
            opts.inspect_path = *v;
        } else if (arg == "--standard") {
            auto v = next_val(arg, i);
            if (!v) return std::unexpected(v.error());
            opts.standard = *v;
        } else if (arg == "--params") {
            auto v = next_val(arg, i);
            if (!v) return std::unexpected(v.error());
            opts.params_str = *v;
        } else if (arg == "--out") {
            auto v = next_val(arg, i);
            if (!v) return std::unexpected(v.error());
            opts.out_stem = *v;
        } else if (arg == "--export-raw") {
            auto v = next_val(arg, i);
            if (!v) return std::unexpected(v.error());
            opts.export_raw_path = *v;
        } else if (arg == "--plugins-dir") {
            auto v = next_val(arg, i);
            if (!v) return std::unexpected(v.error());
            opts.plugins_dir = *v;
        } else if (arg == "--encoding") {
            auto v = next_val(arg, i);
            if (!v) return std::unexpected(v.error());
            const std::string enc = astrolabe::to_upper(astrolabe::trim(*v));
            if (enc == "CF32" || enc == "FC32") {
                opts.encoding = astrolabe::waveform::SampleEncoding::Cf32Le;
            } else if (enc == "CI16" || enc == "SC16") {
                opts.encoding = astrolabe::waveform::SampleEncoding::Ci16Le;
            } else {
                return astrolabe::make_error(astrolabe::ErrorCode::InvalidArgument,
                                             "Unsupported --encoding '" + std::string(*v) +
                                                 "' (expected cf32|fc32|ci16|sc16)");
            }
        } else {
            return astrolabe::make_error(astrolabe::ErrorCode::InvalidArgument,
                                         "Unknown argument: " + arg);
        }
    }
    return opts;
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
    const auto act_stats = astrolabe::dsp::compute_power_stats_mw(
        std::span<const astrolabe::ComplexF>(wf.samples.data(),
                                             std::min(wf.packet_samples, samps_per_ch)));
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
              << "Active RMS     : " << std::sqrt(act_stats.mean_mw) << "\n"
              << "PAPR           : " << wf.papr_db << " dB\n";
    return 0;
}

int run_generate(const WavegenOptions& opts) {
    astrolabe::StandardRegistry registry;
    for (auto mod : {astrolabe::standards::create_gprf_module(),
                     astrolabe::standards::create_bluetooth_module(),
                     astrolabe::standards::create_wifi_module(),
                     astrolabe::standards::create_lte_module(),
                     astrolabe::standards::create_nr_module()}) {
        if (auto r = registry.register_module(std::move(mod)); !r) {
            std::cerr << "Failed to register built-in module: " << r.error().message << "\n";
            return 1;
        }
    }
    if (!opts.plugins_dir.empty()) {
        if (auto count = registry.load_external_plugins_from_dir(opts.plugins_dir); !count) {
            std::cerr << "Warning: external plugin load error: " << count.error().message << "\n";
        }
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

    auto wf_res = gen->generate(parse_kv_params(opts.params_str));
    if (!wf_res) {
        std::cerr << "Waveform generation failed: " << wf_res.error().message << "\n";
        return 1;
    }
    auto saved = astrolabe::waveform::SigMfCodec::save(opts.out_stem, *wf_res, opts.encoding);
    if (!saved) {
        std::cerr << "Failed saving SigMF: " << saved.error().message << "\n";
        return 1;
    }
    if (!opts.export_raw_path.empty()) {
        if (auto r = astrolabe::waveform::SigMfCodec::export_raw(opts.export_raw_path, *wf_res,
                                                                 opts.encoding);
            !r) {
            std::cerr << "Failed exporting raw binary: " << r.error().message << "\n";
            return 1;
        }
    }

    std::cout << "[astrolabe-wavegen] Generated " << *saved << " (" << wf_res->samples.size()
              << " samples @ " << (wf_res->sample_rate_hz / 1e6) << " MSps, PAPR=" << std::fixed
              << std::setprecision(2) << wf_res->papr_db << " dB)\n";
    return 0;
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
    if (opts.standard.empty() || opts.out_stem.empty()) {
        print_usage();
        return 1;
    }
    return run_generate(opts);
}
