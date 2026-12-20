#include "../test_utils.hpp"

#include "nr_internal.hpp"

#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>
#include <astrolabe/standards/nr/nr_module.hpp>

#include <cmath>
#include <limits>
#include <numbers>
#include <random>
#include <vector>

namespace {

using namespace astrolabe;
using namespace astrolabe::standards;
using namespace astrolabe::standards::nr;

CalibratedIqBurst make_burst(const IdealBasebandWaveform& wf,
                             double level_dbm,
                             double fc_hz = 3500e6,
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

struct PolarCase {
    std::size_t payload_bits;
    threegpp::CrcType crc;
    std::size_t coded_bits;
    std::uint32_t rnti_mask;
};

class NrPolarCodecTest : public ::testing::TestWithParam<PolarCase> {};

TEST_P(NrPolarCodecTest, EncodeDecodeRoundtripAndErrorRejection) {
    const auto tc = GetParam();
    const auto msg = threegpp::generate_gold_bits(0x1357u, tc.payload_bits);
    auto enc = nr_polar_encode_with_crc(msg, tc.crc, tc.coded_bits, tc.rnti_mask);
    ASSERT_TRUE(enc.has_value());
    ASSERT_EQ(enc->size(), tc.coded_bits);

    std::vector<float> llrs(enc->size());
    for (std::size_t i = 0; i < enc->size(); ++i) llrs[i] = (*enc)[i] ? -6.0f : 6.0f;

    auto dec = nr_polar_decode_with_crc(llrs, tc.payload_bits, tc.crc, tc.rnti_mask);
    ASSERT_TRUE(dec.has_value());
    EXPECT_TRUE(dec->crc_pass);
    EXPECT_EQ(dec->payload_bits, msg);

    // Wrong RNTI mask must fail CRC
    auto bad_rnti = nr_polar_decode_with_crc(llrs, tc.payload_bits, tc.crc, tc.rnti_mask ^ 0x1Fu);
    ASSERT_TRUE(bad_rnti.has_value());
    EXPECT_FALSE(bad_rnti->crc_pass);
}

INSTANTIATE_TEST_SUITE_P(
    PolarCases,
    NrPolarCodecTest,
    ::testing::Values(
        PolarCase{12, threegpp::CrcType::Crc6, 32, 0},     // P4: K_tot=18, E=32 < N_mother=64 shortened!
        PolarCase{15, threegpp::CrcType::Crc6, 48, 0},     // Non-power-of-two shortened E=48 < N=64
        PolarCase{16, threegpp::CrcType::Crc6, 64, 0},     // Exact mother N=64
        PolarCase{24, threegpp::CrcType::Crc11, 128, 0x4601u}, // Crc11 + RNTI mask
        PolarCase{32, threegpp::CrcType::Crc24C, 256, 0xBEEFu}, // Repetition / larger mother
        PolarCase{64, threegpp::CrcType::Crc11, 300, 0}));      // E > N_mother circular repetition

TEST(NrPolarValidationTest, RejectsInvalidCodeRateAndNanLlrs) {
    const std::vector<std::uint8_t> msg(20, 1u);
    // K_tot = 20 + 11 = 31 > E = 24 -> code rate > 1.0 must fail!
    EXPECT_FALSE(nr_polar_encode_with_crc(msg, threegpp::CrcType::Crc11, 24).has_value());
    EXPECT_FALSE(nr_polar_encode_with_crc({}, threegpp::CrcType::Crc6, 32).has_value());
    std::vector<float> bad_llrs(24, 5.0f);
    EXPECT_FALSE(nr_polar_decode_with_crc(bad_llrs, 20, threegpp::CrcType::Crc11).has_value());

    std::vector<float> nan_llrs(64, 5.0f);
    nan_llrs[7] = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(nr_polar_decode_with_crc(nan_llrs, 16, threegpp::CrcType::Crc6).has_value());
}

struct LdpcCase {
    std::size_t payload_bits;
    std::size_t coded_bits;
    double rate;
    std::size_t rv;
};

class NrLdpcCodecTest : public ::testing::TestWithParam<LdpcCase> {};

TEST_P(NrLdpcCodecTest, EncodeDecodeAcrossBaseGraphsAndRedundancyVersions) {
    const auto tc = GetParam();
    const auto msg = threegpp::generate_gold_bits(0x2468u + static_cast<std::uint32_t>(tc.rv), tc.payload_bits);
    auto enc = nr_ldpc_encode_tb(msg, tc.coded_bits, tc.rate, tc.rv);
    ASSERT_TRUE(enc.has_value());
    ASSERT_EQ(enc->size(), tc.coded_bits);

    std::vector<float> llrs(enc->size());
    for (std::size_t i = 0; i < enc->size(); ++i) llrs[i] = (*enc)[i] ? -5.0f : 5.0f;
    // Flip a couple of channel bits to exercise Min-Sum parity recovery
    llrs[3] = -llrs[3];
    llrs[enc->size() / 2] = -llrs[enc->size() / 2];

    auto dec = nr_ldpc_decode_tb(llrs, tc.payload_bits, tc.rate, tc.rv, 15);
    ASSERT_TRUE(dec.has_value());
    EXPECT_TRUE(dec->crc_pass);
    EXPECT_EQ(dec->payload_bits, msg);
}

INSTANTIATE_TEST_SUITE_P(
    LdpcCases,
    NrLdpcCodecTest,
    ::testing::Values(
        LdpcCase{128, 384, 0.33, 0},    // 42x52 BG2 + CRC16
        LdpcCase{512, 3100, 0.42, 1},   // 42x52 BG2 + self-decodable RV1 wraparound
        LdpcCase{1024, 2560, 0.75, 2},  // 46x68 BG1 (rate > 0.67) + CRC16 + RV2 wraparound
        LdpcCase{4096, 8192, 0.50, 0},  // BG2/BG1 > 3824 -> CRC24A
        LdpcCase{4096, 6200, 0.70, 3})); // 46x68 BG1 + CRC24A + RV3

TEST(NrLdpcValidationTest, RejectsInvalidSizesAndFailsCorruptedCodeword) {
    EXPECT_FALSE(nr_ldpc_encode_tb({}, 256, 0.5, 0).has_value());
    EXPECT_FALSE(nr_ldpc_decode_tb({}, 128, 0.5, 0).has_value());
    std::vector<float> garbage(512, 0.1f);
    for (std::size_t i = 0; i < garbage.size(); i += 3) garbage[i] = -0.2f;
    auto dec = nr_ldpc_decode_tb(garbage, 256, 0.5, 0, 8);
    ASSERT_TRUE(dec.has_value());
    EXPECT_FALSE(dec->crc_pass);

    // All-zero systematic erasure on non-self-decodable high-rate RV1 must NOT false-pass CRC-16!
    const auto msg512 = threegpp::generate_gold_bits(0x2469u, 512);
    auto rv1_unwrapped = nr_ldpc_encode_tb(msg512, 1200, 0.42, 1);
    ASSERT_TRUE(rv1_unwrapped.has_value());
    std::vector<float> rv1_llrs(rv1_unwrapped->size());
    for (std::size_t i = 0; i < rv1_unwrapped->size(); ++i) {
        rv1_llrs[i] = (*rv1_unwrapped)[i] ? -5.0f : 5.0f;
    }
    auto rv1_dec = nr_ldpc_decode_tb(rv1_llrs, 512, 0.42, 1, 8);
    ASSERT_TRUE(rv1_dec.has_value());
    EXPECT_FALSE(rv1_dec->crc_pass);
}

TEST(NrPhyContractTest, PucchFormat0NoiseRejectionAmplitudeStepAndShortPolarF2) {
    auto mod = create_nr_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    // P3a: 200 independent pure thermal noise captures must produce ZERO false passes on PUCCH F0!
    for (int uci_b : {1, 2}) {
        const ParameterMap p0{{"ch", "PUCCH"}, {"bw", "20"}, {"scs", "30"},
                              {"pucch_fmt", "0"}, {"uci_bits", std::to_string(uci_b)}};
        for (std::uint32_t seed = 1; seed <= 100; ++seed) {
            std::mt19937 rng(0x9000u + seed + static_cast<std::uint32_t>(uci_b * 1000));
            std::normal_distribution<float> gauss(0.0f, 0.01f);
            CalibratedIqBurst noise;
            noise.meta.center_freq_hz = 3500e6;
            noise.meta.sample_rate_hz = 30.72e6;
            noise.meta.num_channels = 1;
            noise.meta.samples_per_channel = 32000;
            noise.samples.resize(32000);
            for (auto& s : noise.samples) s = ComplexF{gauss(rng), gauss(rng)};

            auto r = demod->analyze(noise, p0);
            if (r.has_value()) {
                EXPECT_FALSE(r->pass) << "False pass on thermal noise seed=" << seed;
                EXPECT_EQ(ASTROLABE_EXPECT_METRIC(r, "UCI_PASS"), 0.0);
            }
        }
    }
}

TEST(NrPhyContractTest, PucchFormat0AmplitudeStepAndShortPolarF2) {
    auto mod = create_nr_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    // P3b: +3 dB amplitude step on symbol 13 of PUCCH F0 must report ~41.4% EVM (NOT 0.0%!) and FAIL
    {
        const ParameterMap p0{{"ch", "PUCCH"}, {"bw", "20"}, {"scs", "30"},
                              {"pucch_fmt", "0"}, {"uci_bits", "2"}};
        auto wf = gen->generate(p0);
        ASSERT_TRUE(wf.has_value());
        auto burst = make_burst(*wf, -10.0);
        // Symbol 13 occupies the final (72 + 1024) = 1096 samples of the 15360-sample 30kHz slot
        const std::size_t sym13_start = burst.samples.size() - 1096;
        const float gain_3db = std::sqrt(2.0f);
        for (std::size_t i = sym13_start; i < burst.samples.size(); ++i) {
            burst.samples[i] *= gain_3db;
        }
        auto r = demod->analyze(burst, p0);
        ASSERT_TRUE(r.has_value());
        EXPECT_FALSE(r->pass);
        EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(r, "EVM_RMS_PCT"), 41.42, 3.0);
    }

    // P4 end-to-end: PUCCH Format 2 with 1 RB and uci_bits=12 (K_tot=18, E=32 < N_mother=64)
    {
        const ParameterMap p2{{"ch", "PUCCH"}, {"bw", "20"}, {"scs", "30"},
                              {"rb_start", "0"}, {"rb_num", "1"}, {"pucch_fmt", "2"},
                              {"uci_bits", "12"}};
        auto wf = gen->generate(p2);
        ASSERT_TRUE(wf.has_value());
        auto r = demod->analyze(make_burst(*wf, -10.0), p2);
        ASSERT_TRUE(r.has_value());
        EXPECT_TRUE(r->pass);
        EXPECT_EQ(ASTROLABE_EXPECT_METRIC(r, "UCI_PASS"), 1.0);
        EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(r, "POWER_RMS"), -10.0, 0.15);
    }
}

TEST(NrPhyContractTest, SacredBasebandActivePowerAndNativeSpectrumOob) {
    auto mod = create_nr_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    // P2: Every NR UL channel (including partial-slot SRS 1/2/4-sym & Short PUCCH F0/F2 + resampled)
    // must measure -10.0 dBm active POWER_RMS when scaled by -10.0 dBm, and honor idle_us!
    const std::vector<ParameterMap> power_cases = {
        {{"ch", "SRS"}, {"bw", "20"}, {"scs", "30"}, {"rb_start", "0"}, {"rb_num", "51"}, {"srs_comb", "2"}, {"idle_us", "200"}},
        {{"ch", "SRS"}, {"bw", "20"}, {"scs", "30"}, {"rb_start", "0"}, {"rb_num", "51"}, {"srs_comb", "4"}, {"srate", "61.44e6"}},
        {{"ch", "PUCCH"}, {"bw", "20"}, {"scs", "30"}, {"pucch_fmt", "0"}, {"uci_bits", "2"}, {"idle_us", "100"}},
        {{"ch", "PUCCH"}, {"bw", "20"}, {"scs", "30"}, {"pucch_fmt", "1"}, {"uci_bits", "1"}},
        {{"ch", "PRACH"}, {"bw", "20"}, {"scs", "30"}, {"prach_fmt", "B4"}, {"prach_idx", "11"}, {"idle_us", "100"}},
    };
    for (const auto& pm : power_cases) {
        auto wf = gen->generate(pm);
        ASSERT_TRUE(wf.has_value());
        if (pm.contains("idle_us")) EXPECT_GT(wf->idle_samples, 0u);
        auto r = demod->analyze(make_burst(*wf, -10.0, 3500e6, 350.0), pm);
        ASSERT_TRUE(r.has_value());
        EXPECT_TRUE(r->pass);
        EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(r, "POWER_RMS"), -10.0, 0.20);
    }

    // P5a: Narrow 20 MSps capture on 20 MHz NR PUSCH lacks OOB coverage -> MASK_PASS must be 0.0!
    {
        const ParameterMap pm{{"ch", "PUSCH"}, {"bw", "20"}, {"scs", "30"}, {"mod", "QPSK"}};
        auto wf20 = gen->generate({{"ch", "PUSCH"}, {"bw", "20"}, {"scs", "30"}, {"mod", "QPSK"}, {"srate", "20e6"}});
        ASSERT_TRUE(wf20.has_value());
        auto r_narrow = demod->analyze(make_burst(*wf20, -10.0), pm);
        ASSERT_TRUE(r_narrow.has_value());
        EXPECT_EQ(ASTROLABE_EXPECT_METRIC(r_narrow, "MASK_PASS"), 0.0);
        EXPECT_FALSE(r_narrow->pass);
    }

    // P5b: Wideband 100 MSps capture with a +5 dBm OOB interferer at +15 MHz must fail SEM/ACLR!
    {
        const ParameterMap pm{{"ch", "PUSCH"}, {"bw", "20"}, {"scs", "30"}, {"mod", "QPSK"}};
        auto wf100 = gen->generate({{"ch", "PUSCH"}, {"bw", "20"}, {"scs", "30"}, {"mod", "QPSK"}, {"srate", "100e6"}});
        ASSERT_TRUE(wf100.has_value());
        auto b = make_burst(*wf100, -10.0);
        const float spur_amp = std::pow(10.0f, 5.0f / 20.0f);
        const double w_spur = 2.0 * std::numbers::pi * 15.0e6 / 100.0e6;
        for (std::size_t n = 0; n < b.samples.size(); ++n) {
            b.samples[n] += ComplexF(static_cast<float>(std::cos(w_spur * n)),
                                     static_cast<float>(std::sin(w_spur * n))) *
                            spur_amp;
        }
        auto r_spur = demod->analyze(b, pm);
        ASSERT_TRUE(r_spur.has_value());
        EXPECT_EQ(ASTROLABE_EXPECT_METRIC(r_spur, "MASK_PASS"), 0.0);
        EXPECT_FALSE(r_spur->pass);
    }
}

TEST(NrPhyContractTest, RejectsNanIqDownlinkVsaAndInvalidConfigs) {
    auto mod = create_nr_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    // P1 & S5: NaN IQ, Downlink VSA, and invalid config flags rejected cleanly
    {
        auto wf = gen->generate({{"ch", "PRACH"}, {"bw", "20"}, {"scs", "30"}, {"prach_fmt", "A1"}});
        ASSERT_TRUE(wf.has_value());
        auto b = make_burst(*wf, -10.0);
        b.samples[10] = ComplexF{std::numeric_limits<float>::quiet_NaN(), 0.0f};
        EXPECT_FALSE(demod->analyze(b, {{"ch", "PRACH"}, {"bw", "20"}, {"scs", "30"}}).has_value());
        EXPECT_FALSE(demod->analyze(make_burst(*wf, -10.0), {{"preset", "DL_RMC_20M"}}).has_value());
        EXPECT_FALSE(gen->generate({{"tp", "INVALID"}}).has_value());
        EXPECT_FALSE(gen->generate({{"waveform", "INVALID"}}).has_value());
        EXPECT_FALSE(gen->generate({{"dmrs_type_map", "Z"}}).has_value());
        EXPECT_FALSE(gen->generate({{"pc", "PC99"}}).has_value());

        VsaConfig vsa{};
        const auto sc = mod->signal_characteristics(vsa, {{"preset", "UL_CP_256QAM"}});
        EXPECT_GE(sc.min_required_snr_db, 30.0);
        SpectrumTrace empty_tr;
        auto m_empty = mod->evaluate_stitched_mask(empty_tr, 3500e6, {{"bw", "20"}, {"scs", "30"}});
        ASSERT_TRUE(m_empty.has_value());
        EXPECT_FALSE(m_empty->pass);
    }
}

TEST(NrDownlinkCaAndPucchFormatsTest, CoversDlGenerationPucchF1F2F3And2CcCarrierAggregation) {
    auto mod = create_nr_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    // 1. Downlink PDSCH + SSB waveform synthesis
    auto dl_wf = gen->generate({{"dir", "DL"}, {"bw", "20"}, {"scs", "30"}, {"mcs", "18"}});
    ASSERT_TRUE(dl_wf.has_value()) << dl_wf.error().message;
    EXPECT_GT(dl_wf->samples.size(), 1000u);

    // 2. PUCCH Format 1, Format 2, and Format 3 TX -> RX
    for (const char* fmt : {"1", "2", "3"}) {
        const char* bits = (fmt[0] == '1') ? "2" : "16";
        ParameterMap pm{{"dir", "UL"},       {"ch", "PUCCH"}, {"bw", "20"},
                        {"scs", "30"},       {"pucch_fmt", fmt},
                        {"uci_bits", bits},  {"rb_start", "4"},
                        {"rb_len", "2"}};
        auto wf = gen->generate(pm);
        ASSERT_TRUE(wf.has_value()) << wf.error().message;
        auto res = demod->analyze(make_burst(*wf, -10.0), pm);
        ASSERT_TRUE(res.has_value()) << res.error().message;
        EXPECT_TRUE(res->pass) << "PUCCH Format " << fmt << " failed";
    }

    // 3. 2CC Contiguous Intra-band Carrier Aggregation + DFT-s-OFDM (Transform Precoding)
    {
        ParameterMap ca_pm{{"dir", "UL"},    {"ch", "PUSCH"}, {"ca", "2CC"},
                           {"bw", "20"},     {"scs", "30"},   {"mcs", "10"},
                           {"tp", "ON"},     {"rb_start", "0"},
                           {"rb_len", "24"}};
        auto ca_wf = gen->generate(ca_pm);
        ASSERT_TRUE(ca_wf.has_value()) << ca_wf.error().message;
        auto ca_res = demod->analyze(make_burst(*ca_wf, -10.0), ca_pm);
        ASSERT_TRUE(ca_res.has_value()) << ca_res.error().message;
        EXPECT_TRUE(ca_res->pass);
        EXPECT_LT(ASTROLABE_EXPECT_METRIC(ca_res, "EVM_RMS_PCT"), 1.5);
    }
}

TEST(NrDownlinkCaAndPucchFormatsTest, Pusch100MhzSemOverlayMonotonicOutOfBand) {
    auto mod = create_nr_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    // 4. 100 MHz PUSCH SEM overlay must omit the in-band span and step monotonically down outward
    {
        ParameterMap nr100{{"preset", "UL_CP_256QAM"}};
        auto wf100 = gen->generate(nr100);
        ASSERT_TRUE(wf100.has_value()) << wf100.error().message;
        auto r100 = demod->analyze(make_burst(*wf100, -13.0), nr100);
        ASSERT_TRUE(r100.has_value()) << r100.error().message;
        const auto& segs = r100->spectrum.mask_segments;
        ASSERT_EQ(segs.size(), 8u);
        const double fc_hz = r100->center_freq_hz;
        const double lo_edge_hz = fc_hz - 50.0e6;
        const double hi_edge_hz = fc_hz + 50.0e6;
        for (const auto& s : segs) {
            EXPECT_TRUE(s.stop_freq_hz <= lo_edge_hz + 1.0 || s.start_freq_hz >= hi_edge_hz - 1.0);
        }
        // Lower shoulder rises toward carrier edge; upper shoulder falls away from carrier edge
        for (std::size_t i = 0; i < 3; ++i) {
            EXPECT_LE(segs[i].stop_limit_dbm, segs[i + 1].start_limit_dbm + 1e-6);
        }
        for (std::size_t i = 4; i < 7; ++i) {
            EXPECT_GE(segs[i].stop_limit_dbm, segs[i + 1].start_limit_dbm - 1e-6);
        }
    }
}

TEST(NrWave3StandardsTest, PuschDmrsType2PucchFormat4OccAndMultiCodeblockLdpc) {
    auto mod = create_nr_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    // 1. CP-OFDM PUSCH with DMRS Configuration Type 2 ({0, 1, 6, 7} REs/RB)
    {
        const ParameterMap pm{{"dir", "UL"}, {"ch", "PUSCH"}, {"bw", "20"}, {"scs", "30"},
                              {"mcs", "12"}, {"dmrs_type", "2"}, {"rb_start", "4"}, {"rb_len", "20"}};
        auto wf = gen->generate(pm);
        ASSERT_TRUE(wf.has_value()) << wf.error().message;
        auto res = demod->analyze(make_burst(*wf, -10.0, 3500e6, 220.0), pm);
        ASSERT_TRUE(res.has_value()) << res.error().message;
        EXPECT_TRUE(res->pass);
        EXPECT_EQ(ASTROLABE_EXPECT_METRIC(res, "CRC_PASS"), 1.0);
        EXPECT_LT(ASTROLABE_EXPECT_METRIC(res, "EVM_RMS_PCT"), 1.0);
        EXPECT_LT(ASTROLABE_EXPECT_METRIC(res, "DMRS_EVM_RMS_PCT"), 0.5);
    }

    // 2. PUCCH Format 4 with length-4 pre-DFT OCC index 1 and post-OCC Annex F EVM
    {
        const ParameterMap pm{{"dir", "UL"}, {"ch", "PUCCH"}, {"bw", "20"}, {"scs", "30"},
                              {"pucch_fmt", "4"}, {"pucch_occ_len", "4"}, {"pucch_occ_idx", "1"},
                              {"uci_bits", "16"}, {"rb_start", "6"}};
        auto wf = gen->generate(pm);
        ASSERT_TRUE(wf.has_value()) << wf.error().message;
        auto res = demod->analyze(make_burst(*wf, -10.0), pm);
        ASSERT_TRUE(res.has_value()) << res.error().message;
        EXPECT_TRUE(res->pass);
        EXPECT_EQ(ASTROLABE_EXPECT_METRIC(res, "UCI_PASS"), 1.0);
        EXPECT_LT(ASTROLABE_EXPECT_METRIC(res, "EVM_RMS_PCT"), 1.0);
    }

    // 3. Multi-codeblock LDPC segmentation (payload > 8424 bits -> C=2 codeblocks + CRC24B + Qm=6)
    {
        const auto msg = threegpp::generate_gold_bits(0x5150u, 10000);
        auto enc = nr_ldpc_encode_tb(msg, 18000, 0.60, 0, 6);
        ASSERT_TRUE(enc.has_value()) << enc.error().message;
        std::vector<float> llrs(enc->size());
        for (std::size_t i = 0; i < enc->size(); ++i) llrs[i] = (*enc)[i] ? -5.0f : 5.0f;
        auto dec = nr_ldpc_decode_tb(llrs, msg.size(), 0.60, 0, 15, 6);
        ASSERT_TRUE(dec.has_value()) << dec.error().message;
        EXPECT_TRUE(dec->crc_pass);
        EXPECT_EQ(dec->payload_bits, msg);
    }
}

TEST(NrWave3StandardsTest, All39Fr1GridsPrachBoundsMultiSlotSyncAndUtra2Metrics) {
    for (const auto& r : threegpp::kNrFr1CanonicalRbTable) {
        auto g = lookup_nr_fr1_grid(r.bw_mhz, r.scs_khz);
        ASSERT_TRUE(g.has_value()) << r.bw_mhz << "MHz/" << r.scs_khz << "kHz";
        EXPECT_EQ(g->max_rb, r.max_rb);
    }
    auto mod = create_nr_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    // PRACH Format A1 occupies 12 RBs -> rb_offset=45 on 51-RB BWP (45 + 12 = 57 > 51) must fail!
    EXPECT_FALSE(gen->generate({{"ch", "PRACH"},
                                {"bw", "20"},
                                {"scs", "30"},
                                {"prach_fmt", "A1"},
                                {"prach_rb_offset", "45"}})
                     .has_value());

    // Multi-slot PUSCH (slots=6) targeting slot_idx=4 must acquire DMRS lock and emit UTRA2 ACLR
    const ParameterMap ms_pm{{"dir", "UL"}, {"ch", "PUSCH"}, {"bw", "20"},
                             {"scs", "30"}, {"mcs", "8"},    {"slots", "6"},
                             {"slot_idx", "4"}};
    auto wf6 = gen->generate(ms_pm);
    ASSERT_TRUE(wf6.has_value()) << wf6.error().message;
    auto res6 = demod->analyze(make_burst(*wf6, -10.0, 3500e6, -180.0), ms_pm);
    ASSERT_TRUE(res6.has_value()) << res6.error().message;
    EXPECT_TRUE(res6->pass);
    EXPECT_EQ(ASTROLABE_EXPECT_METRIC(res6, "CRC_PASS"), 1.0);
    (void)ASTROLABE_EXPECT_METRIC(res6, "ACLR_UTRA2_LOWER_DBC");
    (void)ASTROLABE_EXPECT_METRIC(res6, "ACLR_UTRA2_UPPER_DBC");
}

} // namespace
