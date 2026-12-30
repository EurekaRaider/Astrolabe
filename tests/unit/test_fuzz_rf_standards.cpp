#include "../test_utils.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/plugin/standard_module.hpp>
#include <astrolabe/standards/bluetooth/bt_module.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>
#include <astrolabe/standards/lte/lte_module.hpp>
#include <astrolabe/standards/nr/nr_module.hpp>
#include <astrolabe/standards/wifi/wifi_module.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <random>
#include <string>
#include <string_view>
#include <vector>

namespace astrolabe::test {
namespace {

std::size_t fuzz_iters(std::size_t default_iters) {
    if (const char* env = std::getenv("ASTROLABE_FUZZ_ITERS")) {
        const long v = std::strtol(env, nullptr, 10);
        if (v > 0) return static_cast<std::size_t>(v);
    }
    return default_iters;
}

std::uint64_t fuzz_seed() {
    if (const char* env = std::getenv("ASTROLABE_FUZZ_SEED")) {
        return std::strtoull(env, nullptr, 0);
    }
    return 0x51F2A8C30917B4E1ULL;
}

void assert_finite_measurement_result(const MeasurementResult& res,
                                      std::string_view std_name,
                                      std::string_view tag) {
    for (const auto& m : res.metrics) {
        EXPECT_TRUE(std::isfinite(m.value))
            << "[" << std_name << " / " << tag << "] Non-finite metric " << m.name << " = "
            << m.value;
    }
    for (std::size_t i = 0; i < res.spectrum.power_dbm.size(); ++i) {
        EXPECT_TRUE(std::isfinite(res.spectrum.power_dbm[i]))
            << "[" << std_name << " / " << tag << "] Non-finite spectrum bin " << i;
    }
    for (const auto& seg : res.spectrum.mask_segments) {
        EXPECT_TRUE(std::isfinite(seg.start_freq_hz) && std::isfinite(seg.stop_freq_hz) &&
                    std::isfinite(seg.start_limit_dbm) && std::isfinite(seg.stop_limit_dbm))
            << "[" << std_name << " / " << tag << "] Non-finite mask segment";
    }
    for (std::size_t i = 0; i < res.constellation.size(); ++i) {
        EXPECT_TRUE(std::isfinite(res.constellation[i].real()) &&
                    std::isfinite(res.constellation[i].imag()))
            << "[" << std_name << " / " << tag << "] Non-finite constellation point " << i;
    }
    for (std::size_t i = 0; i < res.rb_profile.rb_power_dbc.size(); ++i) {
        EXPECT_TRUE(std::isfinite(res.rb_profile.rb_power_dbc[i]))
            << "[" << std_name << " / " << tag << "] Non-finite RB profile bin " << i;
    }
}

void assert_valid_ideal_waveform(const IdealBasebandWaveform& wf, std::string_view std_name) {
    EXPECT_FALSE(wf.samples.empty()) << std_name;
    EXPECT_GE(wf.num_channels, 1u) << std_name;
    EXPECT_GE(wf.packet_samples, 1u) << std_name;
    EXPECT_EQ((wf.packet_samples + wf.idle_samples) * wf.num_channels, wf.samples.size())
        << std_name;
    EXPECT_TRUE(std::isfinite(wf.sample_rate_hz) && wf.sample_rate_hz > 0.0) << std_name;
    EXPECT_TRUE(std::isfinite(wf.occupied_bw_hz) && wf.occupied_bw_hz > 0.0) << std_name;
    EXPECT_TRUE(std::isfinite(wf.papr_db)) << std_name;
    EXPECT_TRUE(dsp::all_finite_iq(wf.samples))
        << "[" << std_name << "] Generator emitted non-finite or float-squaring-overflow IQ!";
}

void populate_all_standards_registry(StandardRegistry& reg) {
    EXPECT_TRUE(reg.register_module(standards::create_gprf_module()).has_value());
    EXPECT_TRUE(reg.register_module(standards::create_bluetooth_module()).has_value());
    EXPECT_TRUE(reg.register_module(standards::create_wifi_module()).has_value());
    EXPECT_TRUE(reg.register_module(standards::create_lte_module()).has_value());
    EXPECT_TRUE(reg.register_module(standards::create_nr_module()).has_value());
#ifdef ASTROLABE_PLUGINS_DIR
    auto loaded = reg.load_external_plugins_from_dir(ASTROLABE_PLUGINS_DIR);
    EXPECT_TRUE(loaded.has_value());
    EXPECT_GE(*loaded, 1u);
#endif
}

void fill_cellular_fuzz_params(std::mt19937_64& rng, std::string_view prefix, ParameterMap& pm) {
    static constexpr std::array<std::string_view, 5> kCh{{"PUSCH", "PUCCH", "PRACH", "SRS", "X"}};
    pm["dir"] = (rng() % 4 == 0) ? "DL" : "UL";
    pm["ch"] = std::string(kCh[rng() % kCh.size()]);
    if ((rng() % 5) == 0) pm["ca"] = "2CC";
    if (prefix == "LTE") {
        static constexpr std::array<std::string_view, 7> kBw{{"1.4", "3", "5", "10", "15", "20", "7"}};
        pm["bw"] = std::string(kBw[rng() % kBw.size()]);
        if (rng() & 1u) pm["pucch_fmt"] = std::to_string(rng() % 7);
        if (rng() & 1u) pm["rb_start"] = std::to_string(static_cast<int>(rng() % 120) - 5);
        if (rng() & 1u) pm["rb_num"] = std::to_string(rng() % 120);
        return;
    }
    static constexpr std::array<std::string_view, 4> kScs{{"15", "30", "60", "45"}};
    static constexpr std::array<std::string_view, 6> kBw{{"5", "10", "20", "40", "100", "999"}};
    pm["scs"] = std::string(kScs[rng() % kScs.size()]);
    pm["bw"] = std::string(kBw[rng() % kBw.size()]);
    if (rng() & 1u) pm["tp"] = (rng() & 1u) ? "1" : "0";
    if (rng() & 1u) pm["pucch_fmt"] = std::to_string(rng() % 6);
    if (rng() & 1u) pm["rb_start"] = std::to_string(rng() % 300);
    if (rng() & 1u) pm["rb_num"] = std::to_string(rng() % 300);
}

ParameterMap random_params_for_standard(std::mt19937_64& rng, std::string_view prefix) {
    static constexpr std::array<std::string_view, 16> kBogusVals{{
        "", "0", "-1", "999999", "NaN", "Inf", "-1e309", "1e309", "AUTO", "BOGUS",
        "1;drop", "20", "16e6", "0.0", "-0.0", "99999999999999999999999",
    }};
    ParameterMap pm;
    if (prefix == "LTE" || prefix == "NR5G") {
        fill_cellular_fuzz_params(rng, prefix, pm);
        return pm;
    }
    if (prefix == "GPRF") {
        static constexpr std::array<std::string_view, 3> kModes{{"CONT", "GATED", "BOGUS"}};
        pm["mode"] = std::string(kModes[rng() % kModes.size()]);
        if (rng() & 1u) pm["rbw"] = std::string(kBogusVals[rng() % kBogusVals.size()]);
        if (rng() & 1u) pm["chan_bw_hz"] = std::string(kBogusVals[rng() % kBogusVals.size()]);
        if (rng() & 1u) pm["gate_dbm"] = std::string(kBogusVals[rng() % kBogusVals.size()]);
    } else if (prefix == "BT") {
        static constexpr std::array<std::string_view, 9> kModes{{
            "BLE1M", "BLE2M", "BLE_CODED_S2", "BLE_CODED_S8", "BR", "EDR2", "EDR3", "AUTO", "INVALID",
        }};
        pm["mode"] = std::string(kModes[rng() % kModes.size()]);
        if (rng() & 1u) pm["len"] = std::string(kBogusVals[rng() % kBogusVals.size()]);
        if (rng() & 1u) pm["payload"] = std::string(kBogusVals[rng() % kBogusVals.size()]);
        if (rng() & 1u) pm["srate"] = std::string(kBogusVals[rng() % kBogusVals.size()]);
    } else if (prefix == "WIFI") {
        static constexpr std::array<std::string_view, 8> kModes{{
            "AUTO", "11B", "11AG", "11N", "11AC", "11AX", "11BE", "BOGUS",
        }};
        static constexpr std::array<std::string_view, 6> kBws{{"20", "40", "80", "160", "320", "0"}};
        pm["mode"] = std::string(kModes[rng() % kModes.size()]);
        if (rng() & 1u) pm["bw"] = std::string(kBws[rng() % kBws.size()]);
        if (rng() & 1u) pm["mcs"] = std::to_string(static_cast<int>(rng() % 18) - 2);
        if (rng() & 1u) pm["nss"] = (rng() & 1u) ? "2" : "9";
    } else {
        pm["chan"] = std::to_string(static_cast<int>(rng() % 35));
        pm["require_mod"] = (rng() & 1u) ? "1" : "0";
    }
    if ((rng() % 3) == 0) {
        pm["fuzz_unknown"] = std::string(kBogusVals[rng() % kBogusVals.size()]);
    }
    return pm;
}

void fill_pathology_samples(CalibratedIqBurst& b, std::size_t kind, std::mt19937_64& rng) {
    const float qnan = std::numeric_limits<float>::quiet_NaN();
    const float pinf = std::numeric_limits<float>::infinity();
    const float fmax = std::numeric_limits<float>::max();
    switch (kind) {
    case 4: b.meta.samples_per_channel = 4096; b.samples.assign(4096, ComplexF{0.0f, 0.0f}); break;
    case 5: b.meta.samples_per_channel = 4096; b.samples.assign(4096, ComplexF{0.25f, -0.25f}); break;
    case 6: b.meta.samples_per_channel = 4096; b.samples.assign(4096, ComplexF{1.0e-42f, -1.0e-42f}); break;
    case 7: b.meta.samples_per_channel = 4096; b.samples.assign(4096, (rng() & 1u) ? ComplexF{1.0e20f, -1.0e20f} : ComplexF{fmax, fmax}); break;
    case 8: b.meta.samples_per_channel = 4096; b.samples.assign(4096, ComplexF{1.0e18f, 1.0e18f}); break;
    case 9:
        b.meta.samples_per_channel = 4099;
        b.samples.assign(4099, ComplexF{0.2f, 0.1f});
        b.samples[4098] = (rng() & 1u) ? ComplexF{qnan, 0.0f} : ComplexF{0.0f, -pinf};
        break;
    case 10:
        b.meta.samples_per_channel = 4096;
        b.samples.assign(4096, ComplexF{0.0f, 0.0f});
        b.samples[rng() % 4096] = ComplexF{1.0f, -1.0f};
        break;
    case 11:
        b.meta.samples_per_channel = 1 + (rng() % 513);
        b.samples.resize(b.meta.samples_per_channel);
        for (auto& s : b.samples) s = ComplexF{static_cast<float>((rng() % 200) - 100) * 0.01f, static_cast<float>((rng() % 200) - 100) * 0.01f};
        break;
    case 12:
        b.meta.samples_per_channel = 8192;
        b.samples.resize(8192);
        for (std::size_t k = 0; k < 8192; ++k) b.samples[k] = (k & 1u) ? ComplexF{0.5f, -0.5f} : ComplexF{-0.5f, 0.5f};
        break;
    default: {
        static constexpr std::array<double, 6> kRates{{1.92e6, 8e6, 15.36e6, 16e6, 20e6, 30.72e6}};
        b.meta.sample_rate_hz = kRates[rng() % kRates.size()];
        b.meta.num_channels = (rng() % 4 == 0) ? 2 : 1;
        b.meta.samples_per_channel = 256 + (rng() % 18000);
        b.samples.resize(b.meta.samples_per_channel * b.meta.num_channels);
        std::uniform_real_distribution<float> dist(-0.5f, 0.5f);
        for (auto& s : b.samples) s = ComplexF{dist(rng), dist(rng)};
        break;
    }
    }
}

CalibratedIqBurst build_pathology_burst(std::size_t case_id, std::mt19937_64& rng) {
    const double dnan = std::numeric_limits<double>::quiet_NaN();
    const double dinf = std::numeric_limits<double>::infinity();
    CalibratedIqBurst b;
    b.meta.center_freq_hz = 2.412e9;
    b.meta.sample_rate_hz = 20.0e6;
    b.meta.bandwidth_hz = 20.0e6;
    b.meta.num_channels = 1;
    const std::size_t kind = case_id % 14;
    if (kind == 0) {
        b.meta.samples_per_channel = 0;
    } else if (kind == 1) {
        b.meta.num_channels = (rng() & 1u) ? 0 : 4;
        b.meta.samples_per_channel = 16384;
        b.samples.assign(127, ComplexF{0.1f, -0.1f});
    } else if (kind == 2) {
        b.meta.num_channels = 4;
        b.meta.samples_per_channel = (std::numeric_limits<std::size_t>::max() / 2) + 7;
        b.samples.assign(64, ComplexF{0.1f, 0.1f});
    } else if (kind == 3) {
        const std::array<double, 6> kBadRates{{0.0, -20e6, dnan, dinf, -dinf, 1e-12}};
        b.meta.sample_rate_hz = kBadRates[rng() % kBadRates.size()];
        b.meta.center_freq_hz = kBadRates[rng() % kBadRates.size()];
        b.meta.bandwidth_hz = kBadRates[rng() % kBadRates.size()];
        b.meta.samples_per_channel = 2048;
        b.samples.assign(2048, ComplexF{0.2f, -0.1f});
    } else {
        fill_pathology_samples(b, kind, rng);
    }
    return b;
}

struct CorpusSeed {
    double srate_hz;
    std::vector<ComplexF> samples;
};

std::vector<CorpusSeed> build_waveform_fuzz_corpus(StandardRegistry& reg) {
    std::vector<CorpusSeed> corpus;
    auto push_seed = [&](std::string_view pfx, const ParameterMap& pm) {
        auto mod = reg.find_by_prefix(std::string(pfx));
        if (!mod || !mod->supports_waveform_generation()) return;
        auto gen = mod->create_waveform_generator();
        if (!gen) return;
        if (auto wf = gen->generate(pm); wf.has_value()) {
            assert_valid_ideal_waveform(*wf, pfx);
            corpus.push_back(CorpusSeed{wf->sample_rate_hz, std::move(wf->samples)});
        }
    };
    push_seed("GPRF", {{"offset_hz", "200e3"}, {"srate", "10e6"}});
    push_seed("BT", {{"mode", "BLE1M"}, {"len", "20"}, {"srate", "8e6"}});
    push_seed("BT", {{"mode", "EDR3"}, {"len", "40"}, {"srate", "8e6"}});
    push_seed("WIFI", {{"mode", "11B"}, {"mcs", "1"}, {"len", "48"}});
    push_seed("WIFI", {{"mode", "11BE"}, {"bw", "20"}, {"mcs", "0"}, {"len", "64"}});
    push_seed("LTE", {{"dir", "UL"}, {"bw", "1.4"}, {"ch", "PUSCH"}, {"subframes", "1"}});
    push_seed("LTE", {{"dir", "UL"}, {"bw", "1.4"}, {"ch", "PUCCH"}, {"pucch_fmt", "2"}});
    push_seed("NR5G", {{"dir", "UL"}, {"bw", "20"}, {"scs", "30"}, {"ch", "PUSCH"}, {"slots", "1"}});
    push_seed("NR5G", {{"dir", "UL"}, {"bw", "20"}, {"scs", "30"}, {"ch", "PUCCH"}, {"pucch_fmt", "1"}});
    return corpus;
}

CalibratedIqBurst build_mutated_corpus_burst(const CorpusSeed& seed, std::mt19937_64& rng) {
    CalibratedIqBurst burst;
    burst.meta = {.center_freq_hz = 2.412e9, .sample_rate_hz = seed.srate_hz,
                  .bandwidth_hz = seed.srate_hz * 0.8, .num_channels = 1};
    burst.samples = seed.samples;
    if (!burst.samples.empty()) {
        const int mut = static_cast<int>(rng() % 5);
        if (mut == 0) {
            burst.samples.resize(1 + (rng() % burst.samples.size()));
        } else if (mut == 1) {
            const std::size_t a = rng() % burst.samples.size();
            const std::size_t len = std::min<std::size_t>(burst.samples.size() - a, 1u + static_cast<std::size_t>(rng() % 512u));
            std::fill_n(burst.samples.begin() + static_cast<std::ptrdiff_t>(a), len, ComplexF{0.0f, 0.0f});
        } else if (mut == 2) {
            burst.samples[rng() % burst.samples.size()] = (rng() & 1u) ? ComplexF{1.0e17f, -1.0e17f} : ComplexF{-500.0f, 500.0f};
        } else if (mut == 3) {
            std::uniform_real_distribution<float> nd(-2.0f, 2.0f);
            for (auto& z : burst.samples) z = z * 0.2f + ComplexF{nd(rng), nd(rng)};
        }
    }
    burst.meta.samples_per_channel = burst.samples.size();
    return burst;
}

TEST(FuzzRfStandardsTest, AllSixDemodulatorsSurvivePathologyAndMutatedWaveformsWithFiniteMetrics) {
    StandardRegistry reg;
    populate_all_standards_registry(reg);
    const auto prefixes = reg.list_prefixes();
    ASSERT_GE(prefixes.size(), 5u);

    std::mt19937_64 rng(fuzz_seed());
    const std::size_t per_std_iters = fuzz_iters(90);
    const auto corpus = build_waveform_fuzz_corpus(reg);
    ASSERT_GE(corpus.size(), 8u);

    for (const auto& pfx : prefixes) {
        const auto mod = reg.find_by_prefix(pfx);
        ASSERT_NE(mod, nullptr);
        auto demod = mod->create_demodulator();
        ASSERT_NE(demod, nullptr);

        for (std::size_t c = 0; c < 28; ++c) {
            const auto burst = build_pathology_burst(c, rng);
            const ParameterMap pm = (c < 14) ? ParameterMap{} : random_params_for_standard(rng, pfx);
            if (auto res = demod->analyze(burst, pm); res.has_value()) {
                assert_finite_measurement_result(*res, pfx, "pathology_" + std::to_string(c));
            }
        }
        for (std::size_t it = 0; it < per_std_iters; ++it) {
            const CalibratedIqBurst burst = ((it & 1u) == 0u)
                ? build_pathology_burst(static_cast<std::size_t>(rng()), rng)
                : build_mutated_corpus_burst(corpus[rng() % corpus.size()], rng);
            const auto pm = random_params_for_standard(rng, pfx);
            VsaConfig vsa{.center_freq_hz = burst.meta.center_freq_hz,
                          .sample_rate_hz = burst.meta.sample_rate_hz,
                          .bandwidth_hz = burst.meta.bandwidth_hz};
            const auto sc = mod->signal_characteristics(vsa, pm);
            EXPECT_TRUE(std::isfinite(sc.papr_db) && std::isfinite(sc.occupied_bw_hz));
            if (auto res = demod->analyze(burst, pm); res.has_value()) {
                assert_finite_measurement_result(*res, pfx, "iter_" + std::to_string(it));
            }
            if (mod->supports_stitched_mask()) {
                SpectrumTrace tr;
                tr.start_freq_hz = (it % 5 == 0) ? std::numeric_limits<double>::quiet_NaN() : 2.38e9;
                tr.bin_spacing_hz = (it % 7 == 0) ? -10e3 : 25e3;
                tr.rbw_hz = (it % 9 == 0) ? 0.0 : 100e3;
                tr.power_dbm.assign(it % 64, (it % 11 == 0) ? std::numeric_limits<float>::quiet_NaN() : -45.0f);
                if (auto mr = mod->evaluate_stitched_mask(tr, 2.412e9, pm); mr.has_value()) {
                    assert_finite_measurement_result(*mr, pfx, "stitched_mask");
                }
            }
        }
    }
}

TEST(FuzzRfStandardsTest, AllFiveWaveformGeneratorsEnforceSacredBasebandUnderFuzzParams) {
    StandardRegistry reg;
    populate_all_standards_registry(reg);
    std::mt19937_64 rng(fuzz_seed() ^ 0x7F4A7C159E3779B9ULL);
    const std::size_t per_std_iters = fuzz_iters(60);

    for (const auto& pfx : reg.list_prefixes()) {
        const auto mod = reg.find_by_prefix(pfx);
        ASSERT_NE(mod, nullptr);
        if (!mod->supports_waveform_generation()) continue;
        auto gen = mod->create_waveform_generator();
        ASSERT_NE(gen, nullptr);

        for (std::size_t it = 0; it < per_std_iters; ++it) {
            ParameterMap pm = random_params_for_standard(rng, pfx);
            // Bound multi-slot / long-payload durations so valid generations remain fast in CI
            pm["slots"] = "1";
            pm["subframes"] = "1";
            if ((rng() & 3u) != 0u) pm["idle_us"] = "0";
            if (auto wf = gen->generate(pm); wf.has_value()) {
                assert_valid_ideal_waveform(*wf, pfx);
            }
        }
    }
}

} // namespace
} // namespace astrolabe::test
