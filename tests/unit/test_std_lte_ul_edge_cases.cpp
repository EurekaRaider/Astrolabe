#include "../test_utils.hpp"

#include "lte_internal.hpp"

#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>
#include <astrolabe/standards/lte/lte_module.hpp>

#include <cmath>
#include <numbers>
#include <vector>

namespace {

using namespace astrolabe;
using namespace astrolabe::standards;
using namespace astrolabe::standards::lte;

CalibratedIqBurst make_burst(const IdealBasebandWaveform& wf,
                             double level_dbm,
                             double cfo_hz = 0.0) {
    CalibratedIqBurst b;
    b.meta = {.center_freq_hz = 1950e6,
              .sample_rate_hz = wf.sample_rate_hz,
              .bandwidth_hz = wf.occupied_bw_hz,
              .num_channels = 1,
              .samples_per_channel = wf.samples.size()};
    b.samples.resize(wf.samples.size());
    const float amp = static_cast<float>(std::pow(10.0, level_dbm / 20.0));
    const double dphi = 2.0 * std::numbers::pi * cfo_hz / wf.sample_rate_hz;
    for (std::size_t i = 0; i < wf.samples.size(); ++i) {
        const double ph = dphi * static_cast<double>(i);
        b.samples[i] = wf.samples[i] *
                       ComplexF(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph))) *
                       amp;
    }
    return b;
}

TEST(LteUlEdgeCasesTest, PuschHalfSlipCollisionsAndLargeMuxUci) {
    auto mod = create_lte_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    // 1. Half-subframe slip on cell_id=0, subframe=5 (both slots share n_PN): crop first slot so
    //    capture begins at slot 11 and forces half-subframe slip disambiguation onto subframe 6.
    const ParameterMap pm_sf5{{"ch", "PUSCH"}, {"bw", "5"}, {"mod", "QPSK"},
                              {"cell_id", "0"}, {"subframe", "5"}, {"subframes", "2"}};
    auto wf_sf5 = gen->generate(pm_sf5);
    ASSERT_TRUE(wf_sf5.has_value()) << wf_sf5.error().message;
    auto b_slip = make_burst(*wf_sf5, -10.0, 120.0);
    const std::size_t sf_len = wf_sf5->samples.size() / 2u;
    b_slip.samples.erase(b_slip.samples.begin(),
                         b_slip.samples.begin() + static_cast<std::ptrdiff_t>(sf_len / 2u));
    b_slip.meta.samples_per_channel = b_slip.samples.size();
    auto r_slip = demod->analyze(b_slip, pm_sf5);
    ASSERT_TRUE(r_slip.has_value()) << r_slip.error().message;
    EXPECT_TRUE(r_slip->pass && ASTROLABE_EXPECT_METRIC(r_slip, "CRC_PASS") == 1.0);

    // 2. Multi-subframe collision fallback: configure RX for subframes {7,8,9,0} while feeding only sf=0.
    const ParameterMap pm_sf0{{"ch", "PUSCH"}, {"bw", "5"}, {"mod", "QPSK"},
                              {"cell_id", "0"}, {"subframe", "0"}, {"subframes", "1"}};
    auto wf_sf0 = gen->generate(pm_sf0);
    ASSERT_TRUE(wf_sf0.has_value());
    const ParameterMap pm_rx7{{"ch", "PUSCH"}, {"bw", "5"}, {"mod", "QPSK"},
                              {"cell_id", "0"}, {"subframe", "7"}, {"subframes", "4"}};
    auto r_coll = demod->analyze(make_burst(*wf_sf0, -10.0, 120.0), pm_rx7);
    ASSERT_TRUE(r_coll.has_value()) << r_coll.error().message;
    EXPECT_TRUE(r_coll->pass && ASTROLABE_EXPECT_METRIC(r_coll, "CRC_PASS") == 1.0);

    // 3. Large mux UCI (>32 bits -> RM+CRC-8 path) and 1-RB mux UCI.
    for (const auto& pm : std::vector<ParameterMap>{
             {{"ch", "PUSCH"}, {"bw", "10"}, {"mod", "16QAM"}, {"rb_num", "6"}, {"mux_uci", "1"}, {"uci_bits", "48"}},
             {{"ch", "PUSCH"}, {"bw", "5"}, {"mod", "QPSK"}, {"rb_num", "1"}, {"mux_uci", "1"}, {"uci_bits", "12"}},
         }) {
        auto wf = gen->generate(pm);
        ASSERT_TRUE(wf.has_value()) << wf.error().message;
        auto res = demod->analyze(make_burst(*wf, -10.0, 120.0), pm);
        ASSERT_TRUE(res.has_value()) << res.error().message;
        EXPECT_TRUE(res->pass);
        EXPECT_EQ(ASTROLABE_EXPECT_METRIC(res, "CRC_PASS"), 1.0);
        EXPECT_EQ(ASTROLABE_EXPECT_METRIC(res, "UCI_PASS"), 1.0);
    }
}

TEST(LteUlEdgeCasesTest, NearDcPucchF345TruncatedPrachConfigAndExtremeTurboLlr) {
    auto mod = create_lte_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    // 1. Near-DC PUCCH Format 3/4/5 (straddling carrier DC across slot halves) must have < 0.5% EVM.
    for (const auto& pm : std::vector<ParameterMap>{
             {{"ch", "PUCCH"}, {"bw", "20"}, {"pucch_fmt", "3"}, {"rb_start", "49"}, {"uci_bits", "16"}},
             {{"ch", "PUCCH"}, {"bw", "20"}, {"pucch_fmt", "4"}, {"rb_start", "49"}, {"rb_num", "2"}, {"uci_bits", "16"}},
             {{"ch", "PUCCH"}, {"bw", "3"}, {"pucch_fmt", "5"}, {"rb_start", "7"}, {"uci_bits", "16"}},
             {{"ch", "PUCCH"}, {"bw", "20"}, {"pucch_fmt", "1A"}, {"rb_start", "10"}}, // omitted rb_num -> 1
         }) {
        auto wf = gen->generate(pm);
        ASSERT_TRUE(wf.has_value()) << wf.error().message;
        auto res = demod->analyze(make_burst(*wf, -10.0), pm);
        ASSERT_TRUE(res.has_value()) << res.error().message;
        EXPECT_TRUE(res->pass && ASTROLABE_EXPECT_METRIC(res, "UCI_PASS") == 1.0);
        EXPECT_LT(ASTROLABE_EXPECT_METRIC(res, "EVM_RMS_PCT"), 0.5);
    }

    // 2. Truncated PRACH Format 2/3 must NOT falsely detect.
    const ParameterMap p2{{"ch", "PRACH"}, {"bw", "10"}, {"prach_fmt", "2"}, {"prach_idx", "5"}};
    auto wf_p2 = gen->generate(p2);
    ASSERT_TRUE(wf_p2.has_value());
    auto b_trunc = make_burst(*wf_p2, -10.0);
    b_trunc.samples.resize(b_trunc.samples.size() / 2);
    b_trunc.meta.samples_per_channel = b_trunc.samples.size();
    const auto r_trunc = demod->analyze(b_trunc, p2);
    EXPECT_TRUE(!r_trunc.has_value() || !r_trunc->pass);

    // 3. Config parser: ETM_1.1 valid, bogus ETM / PI2BPSK / 3CC / huge idle_us / non-smooth UL RB / Nyquist rejected.
    EXPECT_TRUE(gen->generate({{"ch", "ETM_1.1"}, {"bw", "10"}}).has_value());
    EXPECT_FALSE(gen->generate({{"ch", "ETM_BOGUS"}, {"bw", "10"}}).has_value());
    EXPECT_FALSE(gen->generate({{"ch", "PUSCH"}, {"bw", "10"}, {"mod", "PI2BPSK"}}).has_value());
    EXPECT_FALSE(gen->generate({{"ch", "PUSCH"}, {"bw", "10"}, {"ca", "3CC"}}).has_value());
    EXPECT_FALSE(gen->generate({{"ch", "PUSCH"}, {"bw", "10"}, {"idle_us", "1e12"}}).has_value());
    EXPECT_FALSE(gen->generate({{"ch", "PUSCH"}, {"bw", "10"}, {"rb_num", "7"}}).has_value());
    EXPECT_FALSE(gen->generate({{"ch", "PUSCH"}, {"bw", "10"}, {"rb_num", "11"}}).has_value());
    EXPECT_FALSE(gen->generate({{"ch", "PUSCH"}, {"bw", "20"}, {"rb_start", "90"}, {"rb_num", "10"}, {"srate", "5e6"}}).has_value());
    EXPECT_FALSE(gen->generate({{"ca", "2CC"}, {"cc0.bw", "20"}, {"cc1.bw", "20"}, {"srate", "20e6"}}).has_value());

    // 4. Turbo decoder with extreme +/-1e6f LLRs remains finite and passes CRC.
    const auto tb = threegpp::generate_gold_bits(0x4242u, 104);
    auto cw = lte_turbo_encode_tb(tb, 384, 0);
    ASSERT_TRUE(cw.has_value());
    std::vector<float> ext_llrs(cw->size());
    for (std::size_t i = 0; i < cw->size(); ++i) ext_llrs[i] = (*cw)[i] ? -1e6f : 1e6f;
    const auto dec = lte_turbo_decode_tb(ext_llrs, tb.size(), 0, 6);
    ASSERT_TRUE(dec.has_value() && dec->crc_pass);
    EXPECT_EQ(dec->payload_bits, tb);
}

TEST(LteUlEdgeCasesTest, HalfSubframeSlipDifferentSlotDmrsAndOddIntegerCfo) {
    auto mod = create_lte_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    // 1. Half-subframe slip on (a,a)->(a,b) DMRS transition (cell_id=2, sf 5=(3,3) -> sf 6=(3,9)).
    const ParameterMap slip_pm{{"ch", "PUSCH"}, {"bw", "10"}, {"mod", "QPSK"},
                               {"cell_id", "2"}, {"subframe", "5"}, {"subframes", "2"}};
    auto wf_slip = gen->generate(slip_pm);
    ASSERT_TRUE(wf_slip.has_value());
    auto b_slip = make_burst(*wf_slip, -10.0);
    const std::size_t half_sf = static_cast<std::size_t>(std::llround(0.0005 * wf_slip->sample_rate_hz));
    b_slip.samples.erase(b_slip.samples.begin(), b_slip.samples.begin() + static_cast<std::ptrdiff_t>(half_sf));
    b_slip.meta.samples_per_channel = b_slip.samples.size();
    auto r_slip = demod->analyze(b_slip, slip_pm);
    ASSERT_TRUE(r_slip.has_value()) << r_slip.error().message;
    EXPECT_TRUE(r_slip->pass && ASTROLABE_EXPECT_METRIC(r_slip, "CRC_PASS") == 1.0);

    // 2. LTE UL PUSCH with +18 kHz odd integer CFO (+1 bin = 180 deg inter-symbol phase).
    const ParameterMap cfo_pm{{"ch", "PUSCH"}, {"bw", "10"}, {"mod", "16QAM"}, {"subframes", "1"}};
    auto wf_cfo = gen->generate(cfo_pm);
    ASSERT_TRUE(wf_cfo.has_value());
    auto b_cfo = make_burst(*wf_cfo, -10.0, 18000.0);
    auto r_cfo = demod->analyze(b_cfo, cfo_pm);
    ASSERT_TRUE(r_cfo.has_value()) << r_cfo.error().message;
    EXPECT_TRUE(r_cfo->pass && ASTROLABE_EXPECT_METRIC(r_cfo, "CRC_PASS") == 1.0);
    EXPECT_LT(ASTROLABE_EXPECT_METRIC(r_cfo, "EVM_RMS_PCT"), 1.0);
}

TEST(LteUlEdgeCasesTest, NonEqualDmrsHalfSubframeSlipAndAsymmetric2ccPowerIsolation) {
    auto mod = create_lte_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    // 1. Default cell_id=0: SF0=(4,10), SF1=(2,0), SF2=(10,2). Generate SF0..SF1, crop first
    //    half-subframe -> [10, 2, 0], and analyze starting from subframe=2 so cands[0]=SF2=(10,2)
    //    early-locks on the straddle [10, 2], fails CRC, and exercises +half slip onto SF1=(2,0).
    const ParameterMap gen_str_pm{{"ch", "PUSCH"}, {"bw", "10"}, {"mod", "QPSK"},
                                  {"cell_id", "0"}, {"subframe", "0"}, {"subframes", "2"}};
    const ParameterMap rx_str_pm{{"ch", "PUSCH"}, {"bw", "10"}, {"mod", "QPSK"},
                                 {"cell_id", "0"}, {"subframe", "2"}, {"subframes", "10"}};
    auto wf_str = gen->generate(gen_str_pm);
    ASSERT_TRUE(wf_str.has_value());
    auto b_str = make_burst(*wf_str, -10.0);
    const std::size_t half_sf = static_cast<std::size_t>(std::llround(0.0005 * wf_str->sample_rate_hz));
    b_str.samples.erase(b_str.samples.begin(), b_str.samples.begin() + static_cast<std::ptrdiff_t>(half_sf));
    b_str.meta.samples_per_channel = b_str.samples.size();
    auto r_str = demod->analyze(b_str, rx_str_pm);
    ASSERT_TRUE(r_str.has_value()) << r_str.error().message;
    EXPECT_TRUE(r_str->pass && ASTROLABE_EXPECT_METRIC(r_str, "CRC_PASS") == 1.0);

    // 2. Asymmetric LTE 2CC 20 + 1.4 MHz (spacing 9.60 MHz, 60 kHz occupied gap): zero CC1 power leakage.
    const ParameterMap ca_asym{{"ca", "2CC"}, {"cc0.bw", "20"}, {"cc0.mod", "64QAM"},
                               {"cc1.bw", "1.4"}, {"cc1.mod", "QPSK"}};
    auto wf_asym = gen->generate(ca_asym);
    ASSERT_TRUE(wf_asym.has_value()) << wf_asym.error().message;
    auto r_asym = demod->analyze(make_burst(*wf_asym, -10.0), ca_asym);
    ASSERT_TRUE(r_asym.has_value()) << r_asym.error().message;
    EXPECT_TRUE(r_asym->pass);
    EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(r_asym, "CC0_POWER_RMS"), -13.01, 0.30);
    EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(r_asym, "CC1_POWER_RMS"), -13.01, 0.30);
}

TEST(LteUlEdgeCasesTest, McsModulationMappingDistinguishesDownlinkAndUplinkTables) {
    // 3GPP TS 36.213 DL (Table 7.1.7.1-1): QPSK 0..9, 16QAM 10..16, 64QAM 17..24, 256QAM 25..28.
    auto dl9 = resolve_lte_config({{"dir", "DL"}, {"mcs", "9"}});
    auto dl10 = resolve_lte_config({{"dir", "DL"}, {"mcs", "10"}});
    auto dl18 = resolve_lte_config({{"dir", "DL"}, {"mcs", "18"}});
    auto dl25 = resolve_lte_config({{"dir", "DL"}, {"mcs", "25"}});
    ASSERT_TRUE(dl9 && dl10 && dl18 && dl25);
    EXPECT_EQ(dl9->mod, threegpp::ModScheme::Qpsk);
    EXPECT_EQ(dl10->mod, threegpp::ModScheme::Qam16);
    EXPECT_EQ(dl18->mod, threegpp::ModScheme::Qam64);
    EXPECT_EQ(dl25->mod, threegpp::ModScheme::Qam256);

    // 3GPP TS 36.213 UL (Table 8.6.1-1): QPSK 0..10, 16QAM 11..20, 64QAM 21..24, 256QAM 25..28.
    auto ul10 = resolve_lte_config({{"dir", "UL"}, {"mcs", "10"}});
    auto ul18 = resolve_lte_config({{"dir", "UL"}, {"mcs", "18"}});
    auto ul21 = resolve_lte_config({{"dir", "UL"}, {"mcs", "21"}});
    ASSERT_TRUE(ul10 && ul18 && ul21);
    EXPECT_EQ(ul10->mod, threegpp::ModScheme::Qpsk);
    EXPECT_EQ(ul18->mod, threegpp::ModScheme::Qam16);
    EXPECT_EQ(ul21->mod, threegpp::ModScheme::Qam64);
}

} // namespace
