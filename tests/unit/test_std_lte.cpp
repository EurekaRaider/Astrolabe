#include "../test_utils.hpp"

#include "lte_internal.hpp"

#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/crc_and_rm.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>
#include <astrolabe/standards/lte/lte_module.hpp>

#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <random>
#include <string>
#include <vector>

namespace {

using namespace astrolabe;
using namespace astrolabe::standards;
using namespace astrolabe::standards::lte;

CalibratedIqBurst make_lte_burst(const IdealBasebandWaveform& wf,
                                 double level_dbm,
                                 double fc_hz = 1950e6,
                                 double cfo_hz = 0.0) {
    CalibratedIqBurst b;
    b.meta.center_freq_hz = fc_hz;
    b.meta.sample_rate_hz = wf.sample_rate_hz;
    b.meta.bandwidth_hz = wf.occupied_bw_hz;
    b.meta.num_channels = 1;
    b.meta.samples_per_channel = wf.samples.size();
    b.samples.resize(wf.samples.size());
    const float amp = static_cast<float>(std::pow(10.0, level_dbm / 20.0));
    const double dphi = 2.0 * std::numbers::pi * cfo_hz / wf.sample_rate_hz;
    for (std::size_t i = 0; i < wf.samples.size(); ++i) {
        const double ph = dphi * static_cast<double>(i);
        b.samples[i] =
            wf.samples[i] * ComplexF(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph))) * amp;
    }
    return b;
}

struct TbccCase {
    std::size_t info_bits;
    std::size_t coded_bits;
};

class LteTbccCodecTest : public ::testing::TestWithParam<TbccCase> {};

TEST_P(LteTbccCodecTest, EncodeRateMatchAndViterbiDecodeRoundtrip) {
    const auto tc = GetParam();
    const auto info = threegpp::append_crc_bits(
        threegpp::generate_gold_bits(0x3141u, tc.info_bits), threegpp::CrcType::Crc8);
    auto enc = lte_tbcc_encode_ratematch(info, tc.coded_bits);
    ASSERT_TRUE(enc.has_value());
    ASSERT_EQ(enc->size(), tc.coded_bits);

    std::vector<float> llrs(enc->size());
    for (std::size_t i = 0; i < enc->size(); ++i) llrs[i] = (*enc)[i] ? -5.0f : 5.0f;
    llrs[2] = -llrs[2]; // Single bit error corrected by K=7 tail-biting Viterbi

    auto dec = lte_tbcc_deratematch_decode(llrs, info.size());
    ASSERT_TRUE(dec.has_value());
    EXPECT_TRUE(threegpp::verify_crc_bits(*dec, threegpp::CrcType::Crc8));
    EXPECT_EQ(*dec, info);
}

INSTANTIATE_TEST_SUITE_P(
    TbccCases,
    LteTbccCodecTest,
    ::testing::Values(
        TbccCase{12, 60},   // Punctured below 3*(12+8)=60
        TbccCase{16, 96},   // Rate ~ 1/4
        TbccCase{32, 160},  // Medium block
        TbccCase{64, 360})); // Circular repetition

struct TurboCase {
    std::size_t payload_bits;
    std::size_t coded_bits;
    std::size_t rv;
};

class LteTurboCodecTest : public ::testing::TestWithParam<TurboCase> {};

TEST_P(LteTurboCodecTest, EncodeDecodeAcrossQppSizesAndRedundancyVersions) {
    const auto tc = GetParam();
    const auto msg = threegpp::generate_gold_bits(0x777u + static_cast<std::uint32_t>(tc.rv), tc.payload_bits);
    auto enc = lte_turbo_encode_tb(msg, tc.coded_bits, tc.rv);
    ASSERT_TRUE(enc.has_value());
    ASSERT_EQ(enc->size(), tc.coded_bits);

    std::vector<float> llrs(enc->size());
    for (std::size_t i = 0; i < enc->size(); ++i) llrs[i] = (*enc)[i] ? -4.5f : 4.5f;
    llrs[5] = -llrs[5];
    llrs[enc->size() / 3] = -llrs[enc->size() / 3];

    auto dec = lte_turbo_decode_tb(llrs, tc.payload_bits, tc.rv, 8);
    ASSERT_TRUE(dec.has_value());
    EXPECT_TRUE(dec->crc_pass);
    EXPECT_EQ(dec->payload_bits, msg);
}

INSTANTIATE_TEST_SUITE_P(
    TurboCases,
    LteTurboCodecTest,
    ::testing::Values(
        TurboCase{16, 144, 0},     // Min QPP block K=40 (16 + 24 = 40)
        TurboCase{256, 900, 1},    // RV1
        TurboCase{1024, 2400, 2},  // Punctured R ~ 0.43 + RV2
        TurboCase{1024, 1600, 0},  // Punctured R ~ 0.65 (> 1/2) verifying TS 36.212 interlaced parity!
        TurboCase{4096, 13000, 3}, // Large QPP + RV3
        TurboCase{6120, 19000, 0})); // Max QPP block K=6144 (6120 + 24 = 6144)

TEST(LteCodecValidationTest, RejectsInvalidLengthsAndDetectsBadCrc) {
    EXPECT_FALSE(lte_tbcc_encode_ratematch({}, 64).has_value());
    EXPECT_FALSE(lte_tbcc_deratematch_decode({}, 16).has_value());
    EXPECT_FALSE(lte_turbo_encode_tb({}, 256, 0).has_value());
    EXPECT_FALSE(lte_turbo_encode_tb(std::vector<std::uint8_t>(6200, 0), 20000, 0).has_value());
    EXPECT_FALSE(lte_turbo_decode_tb({}, 128, 0).has_value());

    std::vector<float> bad(400, 0.2f);
    for (std::size_t i = 0; i < bad.size(); i += 5) bad[i] = -0.3f;
    auto dec = lte_turbo_decode_tb(bad, 128, 0, 6);
    ASSERT_TRUE(dec.has_value());
    EXPECT_FALSE(dec->crc_pass);
}

TEST(LtePhyContractTest, SrsPucchPrachActivePowerAndAllPucchFormats) {
    auto mod = create_lte_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    // P2: Verify exact -10.0 dBm active POWER_RMS across SRS (1/14 slot!), PUCCH, PRACH, and resampled srate!
    const std::vector<ParameterMap> power_cases = {
        {{"ch", "SRS"}, {"bw", "20"}, {"rb_start", "0"}, {"rb_num", "100"}, {"idle_us", "200"}},
        {{"ch", "SRS"}, {"bw", "10"}, {"rb_start", "0"}, {"rb_num", "50"}, {"srate", "61.44e6"}},
        {{"ch", "PUCCH"}, {"bw", "20"}, {"pucch_fmt", "1B"}, {"idle_us", "150"}},
        {{"ch", "PUCCH"}, {"bw", "20"}, {"pucch_fmt", "2A"}, {"uci_bits", "6"}},
        {{"ch", "PUCCH"}, {"bw", "20"}, {"pucch_fmt", "5"}, {"uci_bits", "16"}},
        {{"ch", "PRACH"}, {"bw", "20"}, {"prach_fmt", "2"}, {"prach_idx", "9"}, {"idle_us", "100"}},
    };
    for (const auto& pm : power_cases) {
        auto wf = gen->generate(pm);
        ASSERT_TRUE(wf.has_value());
        if (pm.contains("idle_us")) EXPECT_GT(wf->idle_samples, 0u);
        auto r = demod->analyze(make_lte_burst(*wf, -10.0, 1950e6, -240.0), pm);
        ASSERT_TRUE(r.has_value());
        EXPECT_TRUE(r->pass);
        EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(r, "POWER_RMS"), -10.0, 0.20);
    }

    // Pure thermal noise on LTE PUCCH F1A must never false-pass
    for (std::uint32_t seed = 1; seed <= 50; ++seed) {
        std::mt19937 rng(0x5000u + seed);
        std::normal_distribution<float> gauss(0.0f, 0.01f);
        CalibratedIqBurst noise;
        noise.meta.center_freq_hz = 1950e6;
        noise.meta.sample_rate_hz = 30.72e6;
        noise.meta.num_channels = 1;
        noise.meta.samples_per_channel = 32000;
        noise.samples.resize(32000);
        for (auto& s : noise.samples) s = ComplexF{gauss(rng), gauss(rng)};
        auto r = demod->analyze(noise, {{"ch", "PUCCH"}, {"bw", "20"}, {"pucch_fmt", "1A"}});
        if (r.has_value()) {
            EXPECT_FALSE(r->pass);
            EXPECT_EQ(ASTROLABE_EXPECT_METRIC(r, "UCI_PASS"), 0.0);
        }
    }
}

TEST(LtePhyContractTest, NativeRateSemFailClosedEtmProfilesAndValidation) {
    auto mod = create_lte_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    // P5a: 20 MHz LTE PUSCH captured at narrow 20.0 MSps has 0 OOB points -> MASK_PASS=0.0 & pass=false!
    {
        auto wf20 = gen->generate({{"preset", "RMC_A3-7"}, {"srate", "20e6"}});
        ASSERT_TRUE(wf20.has_value());
        auto r = demod->analyze(make_lte_burst(*wf20, -10.0), {{"preset", "RMC_A3-7"}});
        ASSERT_TRUE(r.has_value());
        EXPECT_EQ(ASTROLABE_EXPECT_METRIC(r, "MASK_PASS"), 0.0);
        EXPECT_FALSE(r->pass);
    }

    // P5b: 10 MHz LTE PUSCH captured at 100 MSps with +5 dBm OOB interferer at +12 MHz must fail SEM!
    {
        auto wf100 = gen->generate({{"preset", "RMC_A3-5"}, {"srate", "100e6"}});
        ASSERT_TRUE(wf100.has_value());
        auto b = make_lte_burst(*wf100, -10.0);
        const float spur_amp = std::pow(10.0f, 5.0f / 20.0f);
        const double w_spur = 2.0 * std::numbers::pi * 12.0e6 / 100.0e6;
        for (std::size_t n = 0; n < b.samples.size(); ++n) {
            b.samples[n] += ComplexF(static_cast<float>(std::cos(w_spur * n)),
                                     static_cast<float>(std::sin(w_spur * n))) *
                            spur_amp;
        }
        auto r = demod->analyze(b, {{"preset", "RMC_A3-5"}});
        ASSERT_TRUE(r.has_value());
        EXPECT_EQ(ASTROLABE_EXPECT_METRIC(r, "MASK_PASS"), 0.0);
        EXPECT_FALSE(r->pass);
    }
}

TEST(LtePhyContractTest, EtmProfilesAndInvalidConfigRejection) {
    auto mod = create_lte_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    // E-TM profiles + NaN IQ + invalid config rejection
    for (const char* etm : {"ETM_1.1", "ETM_1.2", "ETM_2", "ETM_3.2", "ETM_3.3"}) {
        auto dl = gen->generate({{"preset", etm}});
        ASSERT_TRUE(dl.has_value());
        EXPECT_NEAR(dsp::compute_power_stats_mw(dl->samples).mean_mw, 1.0, 0.01);
    }
    auto pr = gen->generate({{"ch", "PRACH"}, {"bw", "20"}, {"prach_fmt", "0"}});
    ASSERT_TRUE(pr.has_value());
    auto nan_b = make_lte_burst(*pr, -10.0);
    nan_b.samples[5] = ComplexF{0.0f, std::numeric_limits<float>::infinity()};
    EXPECT_FALSE(demod->analyze(nan_b, {{"ch", "PRACH"}, {"bw", "20"}}).has_value());
    EXPECT_FALSE(demod->analyze(make_lte_burst(*pr, -10.0), {{"preset", "ETM_1.1"}}).has_value());

    EXPECT_FALSE(gen->generate({{"pucch_fmt", "99"}}).has_value());
    EXPECT_FALSE(gen->generate({{"pc", "INVALID"}}).has_value());
    EXPECT_FALSE(gen->generate({{"mux_uci", "MAYBE"}}).has_value());
    EXPECT_FALSE(gen->generate({{"aclr_limit_dbc", "nan"}}).has_value());

    VsaConfig vsa{};
    EXPECT_GE(mod->signal_characteristics(vsa, {{"preset", "RMC_A7-7"}}).min_required_snr_db, 30.0);
    SpectrumTrace empty_tr;
    auto m_empty = mod->evaluate_stitched_mask(empty_tr, 1950e6, {{"bw", "20"}});
    ASSERT_TRUE(m_empty.has_value());
    EXPECT_FALSE(m_empty->pass);
}

TEST(LteWave3StandardsTest, PucchFormat3DualRmFormat1AxialSem1p4MhzAndSegmentedTurbo) {
    auto mod = create_lte_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    // 1. PUCCH Format 3 (16-bit dual RM + length-5 DFT OCC) & Format 1A/1B axial constellation
    for (const auto& pm : std::vector<ParameterMap>{
             {{"ch", "PUCCH"}, {"bw", "20"}, {"pucch_fmt", "3"}, {"uci_bits", "16"}},
             {{"ch", "PUCCH"}, {"bw", "20"}, {"pucch_fmt", "1A"}, {"uci_bits", "1"}},
             {{"ch", "PUCCH"}, {"bw", "20"}, {"pucch_fmt", "1B"}, {"uci_bits", "2"}}}) {
        auto wf = gen->generate(pm);
        ASSERT_TRUE(wf.has_value()) << wf.error().message;
        auto res = demod->analyze(make_lte_burst(*wf, -10.0, 1950e6, 180.0), pm);
        ASSERT_TRUE(res.has_value()) << res.error().message;
        EXPECT_TRUE(res->pass);
        EXPECT_EQ(ASTROLABE_EXPECT_METRIC(res, "UCI_PASS"), 1.0);
        EXPECT_LT(ASTROLABE_EXPECT_METRIC(res, "EVM_RMS_PCT"), 1.5);
    }

    // 2. LTE 1.4 MHz narrow [2.5, 2.8] MHz SEM segment must be evaluated (not skipped!)
    {
        SpectrumTrace tr;
        tr.start_freq_hz = 1940e6;
        tr.bin_spacing_hz = 15e3;
        tr.rbw_hz = 15e3;
        tr.power_dbm.assign(1334, -85.0f); // 1940..1960 MHz clean floor
        for (std::size_t b = 630; b <= 703; ++b) tr.power_dbm[b] = -25.0f; // In-band 1.08 MHz carrier
        auto mask_ok = mod->evaluate_stitched_mask(tr, 1950e6, {{"bw", "1.4"}});
        ASSERT_TRUE(mask_ok.has_value());
        EXPECT_TRUE(mask_ok->pass);

        // Inject a 0 dBm spur at +3.35 MHz from carrier center (+2.65 MHz from 0.7 MHz edge -> inside [2.5, 2.8] MHz!)
        const std::size_t spur_bin = static_cast<std::size_t>((1953.35e6 - tr.start_freq_hz) / tr.bin_spacing_hz);
        tr.power_dbm[spur_bin] = 0.0f;
        auto mask_bad = mod->evaluate_stitched_mask(tr, 1950e6, {{"bw", "1.4"}});
        ASSERT_TRUE(mask_bad.has_value());
        EXPECT_FALSE(mask_bad->pass);
    }

    // 3. Multi-codeblock segmented Turbo codec with filler bits F=8 in CB 0 only + Qm=6 alignment
    {
        const auto msg = threegpp::generate_gold_bits(0x6144u, 6128);
        auto enc = lte_turbo_encode_segmented_tb(msg, 18000, 0, 6);
        ASSERT_TRUE(enc.has_value()) << enc.error().message;
        std::vector<float> llrs(enc->size());
        for (std::size_t i = 0; i < enc->size(); ++i) llrs[i] = (*enc)[i] ? -4.5f : 4.5f;
        auto dec = lte_turbo_decode_segmented_tb(llrs, msg.size(), 0, 8, 6);
        ASSERT_TRUE(dec.has_value()) << dec.error().message;
        EXPECT_TRUE(dec->crc_pass);
        EXPECT_EQ(dec->payload_bits, msg);
    }
}

TEST(LteWave3StandardsTest, PucchFormat3CellCyclicShiftAndFormat1OccOrthogonality) {
    auto mod = create_lte_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    const ParameterMap f3_pm{{"ch", "PUCCH"},      {"bw", "20"},     {"pucch_fmt", "3"},
                             {"uci_bits", "16"},   {"cell_id", "17"}, {"subframe", "3"},
                             {"pucch_occ_idx", "2"}};
    auto wf_f3 = gen->generate(f3_pm);
    ASSERT_TRUE(wf_f3.has_value()) << wf_f3.error().message;
    auto res_f3 = demod->analyze(make_lte_burst(*wf_f3, -10.0, 1950e6, 150.0), f3_pm);
    ASSERT_TRUE(res_f3.has_value()) << res_f3.error().message;
    EXPECT_TRUE(res_f3->pass);
    EXPECT_EQ(ASTROLABE_EXPECT_METRIC(res_f3, "UCI_PASS"), 1.0);
    EXPECT_LT(ASTROLABE_EXPECT_METRIC(res_f3, "EVM_RMS_PCT"), 1.5);

    const ParameterMap f1_occ1{{"ch", "PUCCH"}, {"bw", "20"}, {"pucch_fmt", "1A"},
                               {"uci_bits", "1"}, {"pucch_occ_idx", "1"}};
    const ParameterMap f1_occ2{{"ch", "PUCCH"}, {"bw", "20"}, {"pucch_fmt", "1A"},
                               {"uci_bits", "1"}, {"pucch_occ_idx", "2"}};
    auto wf_f1 = gen->generate(f1_occ1);
    ASSERT_TRUE(wf_f1.has_value());
    auto ok_f1 = demod->analyze(make_lte_burst(*wf_f1, -10.0), f1_occ1);
    ASSERT_TRUE(ok_f1.has_value());
    EXPECT_TRUE(ok_f1->pass);
    auto mismatch_f1 = demod->analyze(make_lte_burst(*wf_f1, -10.0), f1_occ2);
    ASSERT_TRUE(mismatch_f1.has_value());
    EXPECT_FALSE(mismatch_f1->pass);
    EXPECT_EQ(ASTROLABE_EXPECT_METRIC(mismatch_f1, "UCI_PASS"), 0.0);
}

TEST(LteRemediationTest, MultiRootPrachAndConfigBounds) {
    auto mod = create_lte_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    for (const auto& pm : std::vector<ParameterMap>{
             {{"ch", "PRACH"}, {"bw", "20"}, {"prach_fmt", "0"}, {"prach_ncs", "26"}, {"prach_idx", "35"}},
             {{"ch", "PRACH"}, {"bw", "20"}, {"prach_fmt", "4"}, {"prach_ncs", "13"}, {"prach_idx", "17"}},
             {{"ch", "PRACH"}, {"bw", "20"}, {"prach_fmt", "4"}, {"prach_ncs", "0"}, {"prach_idx", "5"}}}) {
        auto wf = gen->generate(pm);
        ASSERT_TRUE(wf.has_value()) << wf.error().message;
        auto res = demod->analyze(make_lte_burst(*wf, -10.0), pm);
        ASSERT_TRUE(res.has_value()) << res.error().message;
        EXPECT_TRUE(res->pass);
        EXPECT_EQ(ASTROLABE_EXPECT_METRIC(res, "DETECTED_PREAMBLE_IDX"), std::stod(pm.at("prach_idx")));
    }

    EXPECT_FALSE(gen->generate({{"bw", "20"}, {"rb_start", "18446744073709551615"}, {"rb_num", "10"}}).has_value());
    EXPECT_FALSE(gen->generate({{"ch", "PRACH"}, {"bw", "20"}, {"prach_fmt", "4"}, {"prach_root", "138"}}).has_value());
    EXPECT_FALSE(gen->generate({{"ch", "PRACH"}, {"bw", "20"}, {"prach_fmt", "4"}, {"prach_ncs", "139"}}).has_value());
    EXPECT_FALSE(gen->generate({{"ch", "PRACH"}, {"bw", "20"}, {"prach_fmt", "0"}, {"prach_ncs", "839"}}).has_value());
    EXPECT_FALSE(gen->generate({{"bw", "20"}, {"tbs", "200000"}}).has_value());
    EXPECT_TRUE(resolve_lte_config({{"bw", "20"}, {"tbs", "12000"}}).has_value());
}

TEST(LteRemediationTest, PucchSlotMirroringF3Rm32AndTbccGuards) {
    auto mod = create_lte_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    for (const char* bits : {"2", "15", "22"}) {
        const ParameterMap pm{{"ch", "PUCCH"}, {"bw", "20"}, {"pucch_fmt", "3"}, {"uci_bits", bits},
                              {"cell_id", "17"}, {"subframe", "3"}, {"pucch_occ_idx", "2"}};
        auto wf = gen->generate(pm);
        ASSERT_TRUE(wf.has_value()) << wf.error().message;
        auto res = demod->analyze(make_lte_burst(*wf, -10.0, 1950e6, 120.0), pm);
        ASSERT_TRUE(res.has_value()) << res.error().message;
        EXPECT_TRUE(res->pass);
        EXPECT_EQ(ASTROLABE_EXPECT_METRIC(res, "UCI_PASS"), 1.0);
        EXPECT_LT(ASTROLABE_EXPECT_METRIC(res, "EVM_RMS_PCT"), 1.5);
    }

    // TS 36.211 §5.4.3 slot-boundary PRB mirroring: rb_start=0 -> slot 0 uses PRB 0, slot 1 uses PRB 99
    auto wf_f2 = gen->generate({{"ch", "PUCCH"}, {"bw", "20"}, {"pucch_fmt", "2"}, {"rb_start", "0"}});
    ASSERT_TRUE(wf_f2.has_value());
    auto fft = dsp::create_default_fft_backend();
    const auto gspec = make_lte_slot_grid({20.0, 100, 2048}, false, true);
    auto grid = threegpp::demodulate_slot_grid(gspec, wf_f2->samples, 0, 0, *fft);
    ASSERT_TRUE(grid.has_value());
    const auto p0 = threegpp::build_rb_power_profile(*grid, 0, 1, 15.0, std::array<std::size_t, 1>{{1}});
    const auto p1 = threegpp::build_rb_power_profile(*grid, 99, 1, 15.0, std::array<std::size_t, 1>{{8}});
    EXPECT_NEAR(p0.rb_power_dbc[0], 0.0f, 0.2f);
    EXPECT_LT(p0.rb_power_dbc[99], -40.0f);
    EXPECT_NEAR(p1.rb_power_dbc[99], 0.0f, 0.2f);
    EXPECT_LT(p1.rb_power_dbc[0], -40.0f);

    std::vector<float> nan_llrs(60, 1.0f);
    nan_llrs[4] = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(lte_tbcc_deratematch_decode(nan_llrs, 20).has_value());
}

TEST(LteRemediationTest, EtmOccupiedBwClassCSemAndEarlyOnsetSrs) {
    auto mod = create_lte_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    for (const char* etm : {"ETM_3.2", "ETM_3.3"}) {
        auto wf = gen->generate({{"preset", etm}});
        ASSERT_TRUE(wf.has_value());
        EXPECT_NEAR(wf->occupied_bw_hz, 18.0e6, 1.0);
    }
    const auto segs_40 = build_lte_sem_segments(40.0);
    ASSERT_FALSE(segs_40.empty());
    EXPECT_GT(segs_40.back().stop_offset_hz, 20.0e6);
    VsaConfig vsa{};
    const auto sc_2cc = mod->signal_characteristics(
        vsa, {{"ca", "2CC"}, {"cc0.bw", "20"}, {"cc1.bw", "20"}});
    EXPECT_GT(sc_2cc.occupied_bw_hz, 36.0e6);

    const ParameterMap srs_pm{{"ch", "SRS"}, {"bw", "20"}, {"rb_start", "0"}, {"rb_num", "100"}};
    auto wf_srs = gen->generate(srs_pm);
    ASSERT_TRUE(wf_srs.has_value());
    auto burst = make_lte_burst(*wf_srs, -10.0);
    burst.samples.erase(burst.samples.begin(), burst.samples.begin() + 28000);
    burst.meta.samples_per_channel = burst.samples.size();
    auto res = demod->analyze(burst, srs_pm);
    ASSERT_TRUE(res.has_value()) << res.error().message;
    EXPECT_TRUE(res->pass);
    EXPECT_LT(ASTROLABE_EXPECT_METRIC(res, "EVM_RMS_PCT"), 1.0);
}

} // namespace
