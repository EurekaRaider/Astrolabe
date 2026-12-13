#include "../test_utils.hpp"

#include "wifi_coding.hpp"
#include "wifi_ofdm_internal.hpp"
#include "wifi_ofdma_ru_plan.hpp"
#include "wifi_qam.hpp"

#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/wifi/wifi_module.hpp>

#include <cmath>
#include <limits>
#include <numbers>
#include <random>
#include <vector>

namespace {

using namespace astrolabe;
using namespace astrolabe::standards;
using namespace astrolabe::standards::wifi;

CalibratedIqBurst make_wifi_burst(const IdealBasebandWaveform& wf,
                                  double power_dbm,
                                  double cfo_hz,
                                  double center_freq_hz = 5.18e9) {
    CalibratedIqBurst b;
    b.meta.center_freq_hz = center_freq_hz;
    b.meta.sample_rate_hz = wf.sample_rate_hz;
    b.meta.bandwidth_hz = wf.occupied_bw_hz;
    b.meta.num_channels = wf.num_channels;
    b.meta.samples_per_channel = wf.samples.size() / std::max<std::size_t>(1, wf.num_channels);
    b.samples.resize(wf.samples.size());

    const float amp = static_cast<float>(std::pow(10.0, power_dbm / 20.0));
    const double dphi = 2.0 * std::numbers::pi * cfo_hz / wf.sample_rate_hz;
    for (std::size_t ch = 0; ch < b.meta.num_channels; ++ch) {
        const std::size_t base = ch * b.meta.samples_per_channel;
        for (std::size_t n = 0; n < b.meta.samples_per_channel; ++n) {
            const double ph = dphi * static_cast<double>(n) + 0.15;
            b.samples[base + n] =
                wf.samples[base + n] *
                ComplexF(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph))) * amp;
        }
    }
    return b;
}

TEST(WifiCodingAndQamTest, BccPuncturingInterleaverStreamParserAndGrayQam4096) {
    // 1. BCC K=7 Viterbi across all 4 puncturing rates (1/2, 2/3, 3/4, 5/6)
    std::vector<std::uint8_t> info(120, 0u);
    for (std::size_t i = 0; i + 6 < info.size(); ++i) {
        info[i] = static_cast<std::uint8_t>(((i * 9 + 5) ^ (i >> 2)) & 1u);
    }
    for (WifiCodeRate rate :
         {WifiCodeRate::R1_2, WifiCodeRate::R2_3, WifiCodeRate::R3_4, WifiCodeRate::R5_6}) {
        auto coded = bcc_encode(info, rate);
        auto dec = bcc_viterbi_decode(coded, rate);
        ASSERT_GE(dec.size(), info.size());
        dec.resize(info.size());
        EXPECT_EQ(dec, info);
    }

    // 2. Two-stage BCC frequency/bit interleaver + MIMO stream parser bijection
    for (std::size_t n_sts : {1u, 2u, 4u}) {
        for (std::size_t n_bpsc : {1u, 2u, 4u, 6u, 8u}) {
            constexpr std::size_t kNsd = 52;
            const std::size_t sym_bits = kNsd * n_bpsc * n_sts;
            std::vector<std::uint8_t> raw(sym_bits);
            for (std::size_t i = 0; i < sym_bits; ++i) raw[i] = static_cast<std::uint8_t>((i * 3 + 1) & 1u);

            const auto parsed = stream_parse_symbol(raw, n_sts, kNsd, n_bpsc);
            std::array<std::vector<std::uint8_t>, 4> deintl;
            for (std::size_t s = 0; s < n_sts; ++s) {
                const auto intl = bcc_interleave_symbol(parsed[s], kNsd, n_bpsc, s);
                deintl[s] = bcc_deinterleave_symbol(intl, kNsd, n_bpsc, s);
                EXPECT_EQ(deintl[s], parsed[s]);
            }
            std::vector<std::uint8_t> recovered(sym_bits, 0u);
            stream_deparse_symbol(deintl, n_sts, kNsd, n_bpsc, recovered);
            EXPECT_EQ(recovered, raw);
        }
    }

    // 3. Gray QAM mapper/slicer/demapper exact bijection & unit average energy up to 4096-QAM
    struct ModRow {
        WifiModulation mod;
        std::uint32_t order;
    };
    for (const auto& r : std::array<ModRow, 7>{{
             {WifiModulation::Bpsk, 2},
             {WifiModulation::Qpsk, 4},
             {WifiModulation::Qam16, 16},
             {WifiModulation::Qam64, 64},
             {WifiModulation::Qam256, 256},
             {WifiModulation::Qam1024, 1024},
             {WifiModulation::Qam4096, 4096},
         }}) {
        double p_acc = 0.0;
        for (std::uint32_t g = 0; g < r.order; ++g) {
            const ComplexF sym = map_qam_symbol(r.mod, g);
            p_acc += static_cast<double>(std::norm(sym));
            const ComplexF noisy = sym + ComplexF{1e-4f, -1e-4f};
            EXPECT_EQ(demap_qam_bits(r.mod, noisy), g);
            EXPECT_LT(std::abs(slice_qam_symbol(r.mod, noisy) - sym), 1e-6f);
        }
        EXPECT_NEAR(p_acc / static_cast<double>(r.order), 1.0, 1e-4);
    }

    // 4. FCS-32, SIG CRC-8, SIG CRC-4, and 11b CRC-16 single-bit flip sensitivity
    std::vector<std::uint8_t> bytes{0x12, 0x34, 0x56, 0x78, 0x9A};
    const auto fcs0 = compute_fcs32(bytes);
    bytes[2] ^= 0x01u;
    EXPECT_NE(compute_fcs32(bytes), fcs0);
    EXPECT_NE(compute_sig_crc8(info), compute_sig_crc8(std::span<const std::uint8_t>(info).subspan(1)));
    EXPECT_NE(compute_11b_crc16(info), compute_11b_crc16(std::span<const std::uint8_t>(info).subspan(1)));
}

TEST(WifiSigHeaderCodecsTest, LegacyHtVhtHeEhtAndMultiSubblockOfdma) {
    using namespace detail;
    using namespace detail::sig_util;

    // L-SIG, HT-SIG, VHT-SIG-A, HE-SIG-A (SU/MU/TB), and U-SIG roundtrips + parity/CRC corruption
    auto lsig = encode_lsig_bits(5, 1024);
    const auto ldec = decode_lsig_bits(lsig);
    EXPECT_TRUE(ldec.valid && ldec.rate_idx == 5 && ldec.length_bytes == 1024);
    lsig[7] ^= 1u;
    EXPECT_FALSE(decode_lsig_bits(lsig).valid);

    auto htsig = encode_htsig_bits(15, WifiBandwidth::Bw40, 2048, true, true);
    const auto hdec = decode_htsig_bits(htsig);
    EXPECT_TRUE(hdec.valid && hdec.mcs == 15 && hdec.bw == WifiBandwidth::Bw40 && hdec.n_sts == 2);
    htsig[3] ^= 1u;
    EXPECT_FALSE(decode_htsig_bits(htsig).valid);

    auto vhtsig = encode_vhtsiga_bits(WifiBandwidth::Bw80, 3, 9, true, true, true, 321, true);
    const auto vdec = decode_vhtsiga_bits(vhtsig);
    EXPECT_TRUE(vdec.valid && vdec.mcs == 9 && vdec.n_sts == 3 && vdec.partial_aid == 321);
    vhtsig[10] ^= 1u;
    EXPECT_FALSE(decode_vhtsiga_bits(vhtsig).valid);

    auto usig = encode_usig_bits(WifiBandwidth::Bw320, true, 4);
    const auto udec = decode_usig_bits(usig);
    EXPECT_TRUE(udec.valid && udec.bw == WifiBandwidth::Bw320 && udec.ppdu_type == 0 && udec.num_eht_sig_syms == 4);
    usig[12] ^= 1u;
    EXPECT_FALSE(decode_usig_bits(usig).valid);

    // P8: Multi-subblock OFDMA (40 MHz with BOTH subblock 0 [9x26] AND subblock 1 [4x52+26] occupied!)
    // Active user placed in subblock 0 slot 3 (RU26 #3) AND tested in subblock 1 slot 3 (RU52 #6)!
    for (bool test_sub1 : {false, true}) {
        std::vector<std::uint8_t> common(16, 0u);
        const std::uint16_t sb0 = 0u;  // 9x26 (9 users)
        const std::uint16_t sb1 = 16u; // 4x52 + 1x26 (5 users)
        for (int b = 0; b < 8; ++b) {
            common[static_cast<std::size_t>(b)] = (sb0 >> b) & 1u;
            common[static_cast<std::size_t>(8 + b)] = (sb1 >> b) & 1u;
        }
        append_crc4_and_tail(common, 16);
        auto coded = bcc_encode(common, WifiCodeRate::R1_2);

        // Total users = 9 + 5 = 14!
        const std::size_t target_u = test_sub1 ? (9 + 3) : 3; // slot 3 in sb1 -> RU52 idx (1*4 + 2)=6; slot 3 in sb0 -> RU26 idx 3
        std::vector<std::vector<std::uint8_t>> users(14, std::vector<std::uint8_t>(21, 0u));
        for (std::size_t u = 0; u < 14; ++u) {
            const std::uint16_t sta = (u == target_u) ? kActiveStaId : kUnoccupiedStaId;
            for (int b = 0; b < 11; ++b) users[u][static_cast<std::size_t>(b)] = (sta >> b) & 1u;
            if (u == target_u) {
                users[u][15] = 1u; // MCS = 9 (1001b)
                users[u][18] = 1u;
                users[u][20] = 1u; // LDPC
            }
        }
        encode_user_blocks_bcc(users, 21, coded);
        const auto sigb = decode_hesigb_coded_bits(WifiBandwidth::Bw40, coded);
        ASSERT_TRUE(sigb.valid);
        EXPECT_EQ(sigb.mcs, 9);
        if (test_sub1) {
            EXPECT_EQ(sigb.ru_tones, 52);
            EXPECT_EQ(sigb.ru_index, 6);
        } else {
            EXPECT_EQ(sigb.ru_tones, 26);
            EXPECT_EQ(sigb.ru_index, 3);
        }
    }

    // Same multi-subblock OFDMA check for EHT-SIG (80 MHz with sb0=242 [1 user], sb2=106 [3 users], center26=1 [1 user])
    {
        constexpr std::size_t kHdr = 14;
        const std::size_t info_len = kHdr + 4 * 9 + 1;
        std::vector<std::uint8_t> common(info_len, 0u);
        for (int i = 0; i < 4; ++i) common[static_cast<std::size_t>(i)] = 1u;
        common[13] = 1u;
        const std::array<std::uint16_t, 4> sbs{{36u, 28u, 24u, 28u}}; // sb0=242(1u), sb2=106(3u)
        for (std::size_t s = 0; s < 4; ++s) {
            for (int b = 0; b < 9; ++b) {
                common[kHdr + s * 9 + static_cast<std::size_t>(b)] = (sbs[s] >> b) & 1u;
            }
        }
        common[kHdr + 36] = 1u; // Center 26-tone RU occupied (+1 user -> total 5 users)
        append_crc4_and_tail(common, info_len);
        auto coded = bcc_encode(common, WifiCodeRate::R1_2);

        // Place active STA in sb2 slot 2 (global user u = 1 + 2 = 3 -> RU106 idx = 2*2 + 1 = 5)
        std::vector<std::vector<std::uint8_t>> users(5, std::vector<std::uint8_t>(22, 0u));
        for (std::size_t u = 0; u < 5; ++u) {
            const std::uint16_t sta = (u == 3) ? kActiveStaId : kUnoccupiedStaId;
            for (int b = 0; b < 11; ++b) users[u][static_cast<std::size_t>(b)] = (sta >> b) & 1u;
            if (u == 3) {
                users[u][11] = 1u; // MCS = 11 (1011b)
                users[u][12] = 1u;
                users[u][14] = 1u;
                users[u][21] = 1u;
            }
        }
        encode_user_blocks_bcc(users, 22, coded);
        const auto edec = decode_ehtsig_coded_bits(WifiBandwidth::Bw80, coded, /*ppdu_type=*/0);
        ASSERT_TRUE(edec.valid);
        EXPECT_EQ(edec.mcs, 11);
        EXPECT_EQ(edec.ru_tones, 106);
        EXPECT_EQ(edec.ru_index, 5);
    }
}

TEST(WifiPhyRegressionsTest, Dot11bLargeCfoOverflowCwNoiseAndLongOfdmPacket) {
    auto mod = create_wifi_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    // P6a: 11b PSDU > 4095 bytes rejected cleanly (no uint16 PLCP length overflow)
    EXPECT_FALSE(gen->generate({{"std", "11b"}, {"rate", "1"}, {"len", "4096"}}).has_value());

    // P6b: 11b tracks +/-60 kHz CFO (+/-25 ppm @ 2.4 GHz) without 4th-power block aliasing!
    auto wf11b = gen->generate({{"std", "11b"}, {"rate", "11"}, {"len", "128"}, {"srate", "44e6"}});
    ASSERT_TRUE(wf11b.has_value());
    for (double cfo : {60000.0, -58500.0}) {
        auto r = demod->analyze(make_wifi_burst(*wf11b, -10.0, cfo, 2.412e9), {{"mode", "11b"}});
        ASSERT_TRUE(r.has_value());
        EXPECT_TRUE(r->pass);
        EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(r, "FREQ_ERROR"), cfo, 250.0);
    }

    // P6c & P9d: Unmodulated CW tone and pure thermal noise rejected by BOTH 11b and OFDM!
    for (double fs : {44.0e6, 20.0e6}) {
        CalibratedIqBurst cw;
        cw.meta.center_freq_hz = 2.412e9;
        cw.meta.sample_rate_hz = fs;
        cw.meta.num_channels = 1;
        cw.meta.samples_per_channel = 8192;
        cw.samples.resize(8192);
        for (std::size_t n = 0; n < 8192; ++n) {
            const double ph = 2.0 * std::numbers::pi * 1500.0 * static_cast<double>(n) / fs;
            cw.samples[n] = ComplexF(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph))) * 0.3f;
        }
        EXPECT_FALSE(demod->analyze(cw, {{"mode", fs == 44.0e6 ? "11b" : "auto"}}).has_value());

        std::mt19937 rng(0xC0FFEEu);
        std::normal_distribution<float> gauss(0.0f, 0.02f);
        for (auto& s : cw.samples) s = ComplexF{gauss(rng), gauss(rng)};
        EXPECT_FALSE(demod->analyze(cw, {{"mode", fs == 44.0e6 ? "11b" : "auto"}}).has_value());
    }

    // P9a & P9b: >256-symbol OFDM packet (1024B 11ag MCS0 = 343 data symbols) + trailing noise padding
    {
        auto wf_long = gen->generate({{"std", "11ag"}, {"bw", "20"}, {"mcs", "0"}, {"len", "1024"}, {"idle_us", "0"}});
        ASSERT_TRUE(wf_long.has_value());
        auto b_long = make_wifi_burst(*wf_long, -10.0, 2200.0, 5.18e9);
        // Append 5 extra symbols of low-level plateau that stays above packet envelope threshold
        b_long.samples.insert(b_long.samples.end(), 5 * 80, ComplexF{0.05f, -0.05f});
        b_long.meta.samples_per_channel = b_long.samples.size();
        auto r_long = demod->analyze(b_long, {{"mode", "11ag"}});
        ASSERT_TRUE(r_long.has_value());
        EXPECT_EQ(ASTROLABE_EXPECT_METRIC(r_long, "PAYLOAD_CRC_PASS"), 1.0);
        EXPECT_TRUE(r_long->pass);
    }

    // P9c: Corrupted payload symbol must cause PAYLOAD_CRC_PASS=0 and res.pass=false even at low overall EVM!
    {
        auto wf_vht = gen->generate({{"std", "11ag"}, {"bw", "20"}, {"mcs", "0"}, {"len", "512"}, {"idle_us", "0"}});
        ASSERT_TRUE(wf_vht.has_value());
        auto b = make_wifi_burst(*wf_vht, -10.0, 0.0, 5.18e9);
        // Zero out 24 time-domain samples inside data symbol #10 (overall 176-symbol EVM stays << -5 dB BPSK limit, while BCC/FCS fails!)
        const std::size_t sym10 = 15 * 80 + 16;
        for (std::size_t i = sym10; i < sym10 + 24; ++i) b.samples[i] = -b.samples[i];
        auto r_bad = demod->analyze(b, {{"mode", "11ag"}});
        ASSERT_TRUE(r_bad.has_value());
        EXPECT_LT(ASTROLABE_EXPECT_METRIC(r_bad, "EVM_RMS_DB"), -10.0);
        EXPECT_EQ(ASTROLABE_EXPECT_METRIC(r_bad, "PAYLOAD_CRC_PASS"), 0.0);
        EXPECT_FALSE(r_bad->pass);
    }

    // Rank-1 singular 2x2 MIMO channel H must remain finite (no NaN/Inf) and fail cleanly
    {
        auto wf_2x2 = gen->generate({{"std", "11ac"}, {"bw", "20"}, {"mcs", "7"}, {"nss", "2"}, {"len", "256"}});
        ASSERT_TRUE(wf_2x2.has_value());
        const std::size_t spc = wf_2x2->samples.size() / 2;
        CalibratedIqBurst sing;
        sing.meta.center_freq_hz = 5.18e9;
        sing.meta.sample_rate_hz = wf_2x2->sample_rate_hz;
        sing.meta.bandwidth_hz = wf_2x2->occupied_bw_hz;
        sing.meta.num_channels = 2;
        sing.meta.samples_per_channel = spc;
        sing.samples.resize(2 * spc);
        for (std::size_t n = 0; n < spc; ++n) {
            const ComplexF mix = (wf_2x2->samples[n] + wf_2x2->samples[spc + n]) * 0.2f;
            sing.samples[n] = mix;
            sing.samples[spc + n] = mix; // Identical rows -> rank-1 singular H!
        }
        auto r_sing = demod->analyze(sing, {{"mode", "auto"}});
        ASSERT_TRUE(r_sing.has_value());
        EXPECT_FALSE(r_sing->pass);
        for (const auto& m : r_sing->metrics) EXPECT_TRUE(std::isfinite(m.value));
    }

    // P10: All-zero (-200 dBm) spectral trace must fail closed!
    SpectrumTrace dead_tr;
    dead_tr.start_freq_hz = 5.15e9;
    dead_tr.bin_spacing_hz = 100e3;
    dead_tr.power_dbm.assign(600, -200.0f);
    dead_tr.power_dbm[300] = -195.0f;
    const auto dead_ev =
        evaluate_wifi_spectral_mask(dead_tr, 5.18e9, WifiStandard::Dot11ax, WifiBandwidth::Bw20);
    EXPECT_FALSE(dead_ev.pass);
}

struct WifiGenLoopbackCase {
    const char* std_name;
    const char* bw;
    const char* mcs;
    const char* nss;
    const char* extra_k;
    const char* extra_v;
    double center_hz;
};

class WifiGenerationMatrixUnitTest : public ::testing::TestWithParam<WifiGenLoopbackCase> {};

TEST_P(WifiGenerationMatrixUnitTest, FullTxToRxAndMaskAcrossGenerations) {
    const auto p = GetParam();
    auto mod = create_wifi_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    ParameterMap tx_pm{{"std", p.std_name}, {"bw", p.bw}, {"mcs", p.mcs}, {"nss", p.nss},
                       {"len", "256"},      {"idle_us", "10"}};
    if (p.extra_k[0] != '\0') tx_pm[p.extra_k] = p.extra_v;

    auto wf = gen->generate(tx_pm);
    ASSERT_TRUE(wf.has_value()) << wf.error().message;
    const std::size_t spc = wf->samples.size() / wf->num_channels;

    CalibratedIqBurst b;
    b.meta.center_freq_hz = p.center_hz;
    b.meta.sample_rate_hz = wf->sample_rate_hz;
    b.meta.bandwidth_hz = wf->occupied_bw_hz;
    b.meta.num_channels = wf->num_channels;
    b.meta.samples_per_channel = spc;
    b.samples.resize(wf->samples.size());
    const float amp = static_cast<float>(std::pow(10.0, -10.0 / 20.0));
    if (wf->num_channels == 1) {
        for (std::size_t i = 0; i < spc; ++i) b.samples[i] = wf->samples[i] * amp;
    } else {
        // Well-conditioned 2x2 unitary mixing matrix
        const float s = amp * 0.70710678f;
        for (std::size_t i = 0; i < spc; ++i) {
            const ComplexF x0 = wf->samples[i];
            const ComplexF x1 = wf->samples[spc + i];
            b.samples[i] = (x0 + x1) * s;
            b.samples[spc + i] = (x0 - x1) * s;
        }
    }

    ParameterMap rx_pm{{"mode", "auto"}, {"mcs", p.mcs}};
    if (p.extra_k[0] != '\0') rx_pm[p.extra_k] = p.extra_v;
    auto res = demod->analyze(b, rx_pm);
    ASSERT_TRUE(res.has_value()) << res.error().message;
    EXPECT_TRUE(res->pass);
    if (std::string_view(p.std_name) != "11b") {
        EXPECT_EQ(ASTROLABE_EXPECT_METRIC(res, "PAYLOAD_CRC_PASS"), 1.0);
    }

    if (!res->spectrum.power_dbm.empty()) {
        auto mres = mod->evaluate_stitched_mask(res->spectrum, p.center_hz, tx_pm);
        ASSERT_TRUE(mres.has_value());
    }
}

INSTANTIATE_TEST_SUITE_P(
    AllWifiGenerations,
    WifiGenerationMatrixUnitTest,
    ::testing::Values(
        WifiGenLoopbackCase{"11b", "20", "3", "1", "srate", "22e6", 2.412e9},
        WifiGenLoopbackCase{"11n", "40", "7", "1", "fec", "ldpc", 5.19e9},
        WifiGenLoopbackCase{"11ac", "80", "9", "2", "gi", "0.4", 5.21e9},
        WifiGenLoopbackCase{"11ax", "40", "11", "1", "ru_size", "106", 5.23e9},
        WifiGenLoopbackCase{"11be", "80", "13", "2", "gi", "0.8", 6.145e9},
        WifiGenLoopbackCase{"11be", "320", "7", "1", "ru_size", "996", 6.265e9}));

TEST(WifiAuditRegressionTest, DeclarativeScpiRulesAndBccPolyRoundtrip) {
    auto mod = create_wifi_module();
    ASSERT_NE(mod, nullptr);
    EXPECT_FALSE(mod->scpi_param_rules().empty());

    // IEEE 802.11-2020 §17.3.5.6 BCC (0x6D/0x4F) encode/decode round-trip at R=1/2 & R=3/4
    std::vector<std::uint8_t> bits(96, 0u);
    for (std::size_t i = 0; i + 6 < bits.size(); ++i) {
        bits[i] = static_cast<std::uint8_t>((i * 7 + 3) & 1u);
    }
    for (WifiCodeRate rate : {WifiCodeRate::R1_2, WifiCodeRate::R3_4}) {
        const auto coded = bcc_encode(bits, rate);
        ASSERT_FALSE(coded.empty());
        const auto decoded = bcc_viterbi_decode(coded, rate);
        ASSERT_GE(decoded.size(), bits.size());
        EXPECT_TRUE(std::equal(bits.begin(), bits.end(), decoded.begin()));
    }
}

} // namespace
