#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/plugin/standard_module.hpp>
#include <astrolabe/standards/bluetooth/bt_module.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>
#include <astrolabe/standards/wifi/wifi_module.hpp>
#include <astrolabe/waveform/sigmf.hpp>

#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

namespace {

void print_usage() {
    std::cout
        << "Astrolabe Offline Waveform Generator & Inspector (v0.3.0)\n"
        << "Usage:\n"
        << "  astrolabe-wavegen --standard <gprf|bt|wifi> --out <path_stem> [options]\n"
        << "  astrolabe-wavegen --inspect <path_or_sigmf_meta>\n\n"
        << "Options:\n"
        << "  --standard <name>    Standard prefix (gprf, bt, wifi)\n"
        << "  --params <k=v;...>   Semicolon-separated parameters, e.g.:\n"
        << "                       \"mode=ble1m;payload=prbs9;len=37;srate=8e6;idle_us=150\"\n"
        << "  --out <stem>         Output SigMF path stem (writes .sigmf-meta + .sigmf-data)\n"
        << "  --encoding <fmt>     cf32 (default) | ci16\n"
        << "  --export-raw <path>  Also export raw headerless interleaved IQ binary\n"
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

} // namespace

int main(int argc, char** argv) {
    std::string inspect_path;
    std::string standard;
    std::string params_str;
    std::string out_stem;
    std::string export_raw_path;
    auto encoding = astrolabe::waveform::SampleEncoding::Cf32Le;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        } else if (arg == "--inspect" && i + 1 < argc) {
            inspect_path = argv[++i];
        } else if (arg == "--standard" && i + 1 < argc) {
            standard = argv[++i];
        } else if (arg == "--params" && i + 1 < argc) {
            params_str = argv[++i];
        } else if (arg == "--out" && i + 1 < argc) {
            out_stem = argv[++i];
        } else if (arg == "--export-raw" && i + 1 < argc) {
            export_raw_path = argv[++i];
        } else if (arg == "--encoding" && i + 1 < argc) {
            const std::string enc = argv[++i];
            if (enc == "ci16" || enc == "sc16") {
                encoding = astrolabe::waveform::SampleEncoding::Ci16Le;
            } else {
                encoding = astrolabe::waveform::SampleEncoding::Cf32Le;
            }
        } else {
            std::cerr << "Unknown argument: " << arg << "\n";
            print_usage();
            return 1;
        }
    }

    if (!inspect_path.empty()) {
        auto wf_res = astrolabe::waveform::SigMfCodec::load(inspect_path);
        if (!wf_res) {
            std::cerr << "Failed to inspect SigMF: " << wf_res.error().message << "\n";
            return 1;
        }
        const auto& wf = *wf_res;
        const auto act_stats = astrolabe::dsp::compute_power_stats_mw(
            std::span<const astrolabe::ComplexF>(wf.samples.data(),
                                                 std::min(wf.packet_samples, wf.samples.size())));
        const double duration_us =
            (wf.sample_rate_hz > 0.0)
                ? (static_cast<double>(wf.samples.size()) / wf.sample_rate_hz * 1e6)
                : 0.0;
        std::cout << std::fixed << std::setprecision(3)
                  << "Standard       : " << wf.standard_name << "\n"
                  << "Description    : " << wf.description << "\n"
                  << "Sample Rate    : " << (wf.sample_rate_hz / 1e6) << " MSps\n"
                  << "Total Samples  : " << wf.samples.size() << " (" << duration_us << " us)\n"
                  << "Active Packet  : " << wf.packet_samples << " samples\n"
                  << "Idle Gap       : " << wf.idle_samples << " samples\n"
                  << "Active RMS     : " << std::sqrt(act_stats.mean_mw) << "\n"
                  << "PAPR           : " << wf.papr_db << " dB\n";
        return 0;
    }

    if (standard.empty() || out_stem.empty()) {
        print_usage();
        return 1;
    }

    astrolabe::StandardRegistry registry;
    (void)registry.register_module(astrolabe::standards::create_gprf_module());
    (void)registry.register_module(astrolabe::standards::create_bluetooth_module());
    (void)registry.register_module(astrolabe::standards::create_wifi_module());

    auto mod = registry.find_by_prefix(standard);
    if (!mod) {
        std::cerr << "Unknown standard: " << standard << "\n";
        return 1;
    }
    auto gen = mod->create_waveform_generator();
    if (!gen) {
        std::cerr << "Standard does not support waveform generation: " << standard << "\n";
        return 1;
    }

    const auto params = parse_kv_params(params_str);
    auto wf_res = gen->generate(params);
    if (!wf_res) {
        std::cerr << "Waveform generation failed: " << wf_res.error().message << "\n";
        return 1;
    }

    auto saved = astrolabe::waveform::SigMfCodec::save(out_stem, *wf_res, encoding);
    if (!saved) {
        std::cerr << "Failed saving SigMF: " << saved.error().message << "\n";
        return 1;
    }

    if (!export_raw_path.empty()) {
        if (auto r = astrolabe::waveform::SigMfCodec::export_raw(export_raw_path, *wf_res, encoding);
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
