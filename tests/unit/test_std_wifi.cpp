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

TEST(WifiCodingAndQamTest, BccPuncturingInterleaverAndSegmentParserBijection) {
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

    // 3. 160/320 MHz 80-MHz Segment Parser & Deparser bijection (VHT 468, HE/EHT 1960 & 3920; HE 40 MHz 468 stays 1-seg)
    for (auto [n_sd, is_vht, expect_perm] :
         std::array<std::tuple<std::size_t, bool, bool>, 4>{{{468, true, true},
                                                             {468, false, false},
                                                             {1960, false, true},
                                                             {3920, false, true}}}) {
        std::vector<std::uint8_t> in_b(n_sd * 4), seg_b, out_b;
        for (std::size_t i = 0; i < in_b.size(); ++i) in_b[i] = static_cast<std::uint8_t>(((i / 2) * 5 + i) & 1u);
        segment_parse_stream_bits(in_b, n_sd, 4, seg_b, is_vht);
        EXPECT_EQ(seg_b != in_b, expect_perm);
        segment_deparse_stream_bits(seg_b, n_sd, 4, out_b, is_vht);
        EXPECT_EQ(out_b, in_b);
    }
}

TEST(WifiCodingAndQamTest, GrayQam4096CrcAndMultiSubframeAmpduCorruption) {
    struct ModRow {
        WifiModulation mod;
        std::uint32_t order;
    };
    for (const auto& r : std::array<ModRow, 7>{{
             {WifiModulation::Bpsk, 2}, {WifiModulation::Qpsk, 4}, {WifiModulation::Qam16, 16},
             {WifiModulation::Qam64, 64}, {WifiModulation::Qam256, 256},
             {WifiModulation::Qam1024, 1024}, {WifiModulation::Qam4096, 4096},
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

    std::vector<std::uint8_t> bytes{0x12, 0x34, 0x56, 0x78, 0x9A};
    const auto fcs0 = compute_fcs32(bytes);
    bytes[2] ^= 0x01u;
    EXPECT_NE(compute_fcs32(bytes), fcs0);

    // Multi-subframe A-MPDU: corrupting 2nd MPDU subframe FCS must fail verify_ofdm_payload_fcs!
    auto sf1 = build_ampdu_psdu(std::vector<std::uint8_t>(24, 0xA5u), 0);
    auto sf2 = build_ampdu_psdu(std::vector<std::uint8_t>(24, 0x5Au), 0);
    sf1[0] &= static_cast<std::uint8_t>(~0x01u); // Clear EOF on subframe 1 and recompute delimiter CRC-8
    std::array<std::uint8_t, 16> d16{};
    for (int i = 0; i < 16; ++i) d16[static_cast<std::size_t>(i)] = (sf1[static_cast<std::size_t>(i / 8)] >> (i % 8)) & 1u;
    const std::uint8_t raw_crc = compute_sig_crc8(d16);
    std::uint8_t rev_crc = 0;
    for (int i = 0; i < 8; ++i) rev_crc = static_cast<std::uint8_t>(rev_crc | (((raw_crc >> (7 - i)) & 1u) << i));
    sf1[2] = rev_crc;
    sf1.insert(sf1.end(), sf2.begin(), sf2.end());
    auto pack_bcc = [&](const std::vector<std::uint8_t>& psdu) {
        std::vector<std::uint8_t> bits(16, 0u);
        for (std::uint8_t by : psdu) for (int b = 0; b < 8; ++b) bits.push_back((by >> b) & 1u);
        const std::size_t tp = bits.size();
        bits.insert(bits.end(), 6, 0u);
        scramble_ofdm_bits(bits, 0x5Du);
        std::fill_n(bits.begin() + static_cast<std::ptrdiff_t>(tp), 6, std::uint8_t{0});
        return bcc_encode(bits, WifiCodeRate::R1_2);
    };
    EXPECT_TRUE(verify_ofdm_payload_fcs(pack_bcc(sf1), WifiCodeRate::R1_2, false, 0));
    auto bad_fcs = sf1;
    bad_fcs.back() ^= 0x01u; // Corrupt FCS of 2nd subframe
    EXPECT_FALSE(verify_ofdm_payload_fcs(pack_bcc(bad_fcs), WifiCodeRate::R1_2, false, 0));
    auto bad_delim = sf1;
    bad_delim[32 + 3] = 0x00u; // Corrupt 'N' signature of 2nd subframe when sf1 had EOF=0!
    EXPECT_FALSE(verify_ofdm_payload_fcs(pack_bcc(bad_delim), WifiCodeRate::R1_2, false, 0));
}

TEST(WifiSigHeaderCodecsTest, LegacyHtVhtAndUSigRoundtrips) {
    using namespace detail;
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
}

TEST(WifiSigHeaderCodecsTest, IndependentDualCcHeSigBAndEhtSigOfdma) {
    using namespace detail;
    using namespace detail::sig_util;

    // 40 MHz HE-SIG-B independent CC1 (sb0=9x26) & CC2 (sb1=4x52+26)
    for (bool test_sub1 : {false, true}) {
        auto build_cc = [&](std::uint16_t sb_code, std::size_t n_u, int act_slot) {
            std::vector<std::uint8_t> com(8, 0u);
            for (int b = 0; b < 8; ++b) com[static_cast<std::size_t>(b)] = (sb_code >> b) & 1u;
            append_crc4_and_tail(com, 8);
            auto c = bcc_encode(com, WifiCodeRate::R1_2);
            std::vector<std::vector<std::uint8_t>> us(n_u, std::vector<std::uint8_t>(21, 0u));
            for (std::size_t u = 0; u < n_u; ++u) {
                const std::uint16_t sta = (static_cast<int>(u) == act_slot) ? kActiveStaId : kUnoccupiedStaId;
                for (int b = 0; b < 11; ++b) us[u][static_cast<std::size_t>(b)] = (sta >> b) & 1u;
                if (static_cast<int>(u) == act_slot) { us[u][15] = 1u; us[u][18] = 1u; us[u][20] = 1u; }
            }
            encode_user_blocks_bcc(us, 21, c);
            return c;
        };
        std::size_t n_syms = 0;
        const auto packed = pack_dual_cc_sig52_symbols(
            build_cc(0u, 9, test_sub1 ? -1 : 3), build_cc(15u, 5, test_sub1 ? 3 : -1), n_syms);
        const auto sigb = decode_hesigb_coded_bits(WifiBandwidth::Bw40, packed);
        ASSERT_TRUE(sigb.valid);
        EXPECT_EQ(sigb.mcs, 9);
        EXPECT_EQ(sigb.ru_tones, test_sub1 ? 52 : 26);
        EXPECT_EQ(sigb.ru_index, test_sub1 ? 6 : 3);
    }

    // 80 MHz EHT-SIG independent CC1/CC2 OFDMA round-trip (RU106 #5 on sb2 -> CC1, plus RU106 #4 on sb1 -> CC2)
    for (int ru_idx : {5, 4}) {
        std::size_t n_syms = 0;
        const auto coded = encode_ehtsig_coded_bits(WifiBandwidth::Bw80, 11, 2, 2, 1, true, 106, ru_idx, n_syms);
        const auto edec = decode_ehtsig_coded_bits(WifiBandwidth::Bw80, coded, /*ppdu_type=*/0);
        ASSERT_TRUE(edec.valid);
        EXPECT_EQ(edec.mcs, 11);
        EXPECT_EQ(edec.n_sts, 2u);
        EXPECT_EQ(edec.ru_tones, 106);
        EXPECT_EQ(edec.ru_index, ru_idx);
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
}

TEST(WifiPhyRegressionsTest, LongOfdmPayloadCorruptionSingularMimoAndHeMask1025) {
    auto mod = create_wifi_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    // P9a & P9b: >256-symbol OFDM packet (1024B 11ag MCS0 = 343 data symbols) + trailing noise padding
    {
        auto wf_long = gen->generate({{"std", "11ag"}, {"bw", "20"}, {"mcs", "0"}, {"len", "1024"}, {"idle_us", "0"}});
        ASSERT_TRUE(wf_long.has_value());
        auto b_long = make_wifi_burst(*wf_long, -10.0, 2200.0, 5.18e9);
        b_long.samples.insert(b_long.samples.end(), 5 * 80, ComplexF{0.05f, -0.05f});
        b_long.meta.samples_per_channel = b_long.samples.size();
        auto r_long = demod->analyze(b_long, {{"mode", "11ag"}});
        ASSERT_TRUE(r_long.has_value());
        EXPECT_EQ(ASTROLABE_EXPECT_METRIC(r_long, "PAYLOAD_CRC_PASS"), 1.0);
        EXPECT_TRUE(r_long->pass);
    }

    // P9c: Corrupted payload symbol must cause PAYLOAD_CRC_PASS=0 and res.pass=false
    {
        auto wf_vht = gen->generate({{"std", "11ag"}, {"bw", "20"}, {"mcs", "0"}, {"len", "512"}, {"idle_us", "0"}});
        ASSERT_TRUE(wf_vht.has_value());
        auto b = make_wifi_burst(*wf_vht, -10.0, 0.0, 5.18e9);
        for (std::size_t i = 15 * 80 + 16; i < 15 * 80 + 40; ++i) b.samples[i] = -b.samples[i];
        auto r_bad = demod->analyze(b, {{"mode", "11ag"}});
        ASSERT_TRUE(r_bad.has_value());
        EXPECT_EQ(ASTROLABE_EXPECT_METRIC(r_bad, "PAYLOAD_CRC_PASS"), 0.0);
        EXPECT_FALSE(r_bad->pass);
    }
}

TEST(WifiPhyRegressionsTest, Rank1SingularMimoAndHe20Mhz1025MaskBreakpoint) {
    auto mod = create_wifi_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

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
        sing.samples[spc + n] = mix;
    }
    auto r_sing = demod->analyze(sing, {{"mode", "auto"}});
    ASSERT_TRUE(r_sing.has_value());
    EXPECT_FALSE(r_sing->pass);
    for (const auto& m : r_sing->metrics) EXPECT_TRUE(std::isfinite(m.value));

    // Dead trace & IEEE 802.11ax Table 27-48 / 802.11be Table 36-69 20 MHz f2 = 10.25 MHz (-20 dBr) breakpoint!
    SpectrumTrace tr;
    tr.start_freq_hz = 5.15e9;
    tr.bin_spacing_hz = 50.0e3;
    tr.power_dbm.assign(1200, -200.0f);
    tr.power_dbm[600] = -195.0f;
    EXPECT_FALSE(evaluate_wifi_spectral_mask(tr, 5.18e9, WifiStandard::Dot11ax, WifiBandwidth::Bw20).pass);

    std::fill(tr.power_dbm.begin(), tr.power_dbm.end(), -60.0f);
    tr.power_dbm[600] = 0.0f;     // 0 dBm in-band reference at 5.18 GHz
    tr.power_dbm[600 + 208] = -18.5f; // +10.40 MHz: limit at 10.25->12.0 is ~-20.69 dBr (was -15.4 dBr under old 10.5 MHz bug!)
    EXPECT_FALSE(evaluate_wifi_spectral_mask(tr, 5.18e9, WifiStandard::Dot11ax, WifiBandwidth::Bw20).pass);
    EXPECT_FALSE(evaluate_wifi_spectral_mask(tr, 5.18e9, WifiStandard::Dot11be, WifiBandwidth::Bw20).pass);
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
        WifiGenLoopbackCase{"11ac", "160", "7", "2", "fec", "bcc", 5.25e9},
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

    // VHT LDPC tone mapper (IEEE 802.11ac Table 21-22: D_TM = 4/6/9/9 with 2x234 segs @ 160 MHz)
    EXPECT_EQ(ldpc_tone_mapping_distance(52, true), 4u);
    EXPECT_EQ(ldpc_tone_mapping_distance(108, true), 6u);
    EXPECT_EQ(ldpc_tone_mapping_distance(234, true), 9u);
    EXPECT_EQ(ldpc_tone_mapping_distance(468, true), 9u);

    // IEEE P802.11be §36.3.12.8.2: >= 40 MHz Non-OFDMA duplicates CC1 onto CC2 (same symbol count as 20 MHz)
    std::size_t syms_20 = 0;
    std::size_t syms_40 = 0;
    const auto c20 = detail::encode_ehtsig_coded_bits(WifiBandwidth::Bw20, 7, 1, 1, 1, true, 0, 0, syms_20);
    const auto c40 = detail::encode_ehtsig_coded_bits(WifiBandwidth::Bw40, 7, 1, 1, 1, true, 0, 0, syms_40);
    EXPECT_EQ(syms_40, syms_20);
    EXPECT_EQ(c40.size(), c20.size() * 2);
    EXPECT_TRUE(detail::decode_ehtsig_coded_bits(WifiBandwidth::Bw40, c40, 1).valid);

    // LO_LEAKAGE dBc normalization (< -40 dBc on clean 80 MHz VHT LDPC) & default 20 MHz mask BW on 11ag
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();
    auto wf80 = gen->generate({{"std", "11ac"}, {"bw", "80"}, {"mcs", "9"}, {"coding", "ldpc"}, {"len", "512"}});
    ASSERT_TRUE(wf80.has_value());
    auto r80 = demod->analyze(make_wifi_burst(*wf80, -10.0, 1500.0), {{"mode", "auto"}});
    ASSERT_TRUE(r80.has_value());
    EXPECT_TRUE(r80->pass);
    EXPECT_LT(ASTROLABE_EXPECT_METRIC(r80, "LO_LEAKAGE"), -40.0);

    auto wf20 = gen->generate({{"std", "11ag"}, {"bw", "20"}, {"mcs", "7"}, {"srate", "40e6"}, {"len", "256"}});
    ASSERT_TRUE(wf20.has_value());
    auto r20 = demod->analyze(make_wifi_burst(*wf20, -10.0, 0.0), {{"mode", "11ag"}});
    ASSERT_TRUE(r20.has_value());
    auto m20 = mod->evaluate_stitched_mask(r20->spectrum, 5.18e9, {{"mode", "11ag"}});
    ASSERT_TRUE(m20.has_value());
    EXPECT_TRUE(m20->pass);
}

TEST(WifiAuditRegressionTest, Dot11bPeakEvmPreambleAndStdMismatch) {
    auto mod = create_wifi_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();
    auto wf11b = gen->generate({{"std", "11b"}, {"rate", "11"}, {"len", "256"}, {"srate", "22e6"}});
    ASSERT_TRUE(wf11b.has_value());
    auto b11b_clean = make_wifi_burst(*wf11b, -10.0, 0.0, 2.412e9);
    auto r11b_ok = demod->analyze(b11b_clean, {{"mode", "11b"}, {"preamble", "long"}});
    ASSERT_TRUE(r11b_ok.has_value());
    EXPECT_TRUE(r11b_ok->pass);
    EXPECT_LT(ASTROLABE_EXPECT_METRIC(r11b_ok, "EVM_PEAK_PCT"), 35.0);
    auto r11b_wrong_pre = demod->analyze(b11b_clean, {{"mode", "11b"}, {"preamble", "short"}});
    ASSERT_TRUE(r11b_wrong_pre.has_value());
    EXPECT_FALSE(r11b_wrong_pre->pass);
    auto b11b_spike = b11b_clean;
    b11b_spike.samples[b11b_spike.samples.size() / 2] *= 2.2f;
    auto r11b_fail = demod->analyze(b11b_spike, {{"mode", "11b"}});
    ASSERT_TRUE(r11b_fail.has_value());
    EXPECT_FALSE(r11b_fail->pass);
    EXPECT_GT(ASTROLABE_EXPECT_METRIC(r11b_fail, "EVM_PEAK_PCT"), 35.0);

    auto wf80 = gen->generate({{"std", "11ac"}, {"bw", "80"}, {"mcs", "7"}, {"len", "256"}});
    ASSERT_TRUE(wf80.has_value());
    EXPECT_FALSE(demod->analyze(make_wifi_burst(*wf80, -10.0, 0.0), {{"mode", "11ax"}}).has_value());
    auto r80 = demod->analyze(make_wifi_burst(*wf80, -10.0, 0.0), {{"mode", "11ac"}});
    ASSERT_TRUE(r80.has_value());
    EXPECT_FALSE(mod->evaluate_stitched_mask(r80->spectrum, 5.18e9, {{"mode", "11ag"}, {"bw", "80"}}).has_value());
    EXPECT_FALSE(mod->evaluate_stitched_mask(r80->spectrum, 5.18e9, {{"mode", "11n"}, {"bw", "80"}}).has_value());
}

} // namespace
