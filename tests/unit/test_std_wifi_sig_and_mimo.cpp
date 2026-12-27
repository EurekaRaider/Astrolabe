#include "../test_utils.hpp"

#include "wifi_ofdm_internal.hpp"
#include "wifi_ofdma_ru_plan.hpp"
#include "wifi_phy_tables.hpp"

#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/standards/wifi/wifi_module.hpp>

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <numbers>
#include <vector>

namespace astrolabe::standards::wifi {
namespace {

CalibratedIqBurst make_mimo_burst(const IdealBasebandWaveform& wf,
                                  double power_dbm,
                                  double cfo_hz) {
    const std::size_t n_ch = wf.num_channels;
    const std::size_t n_s = wf.samples.size() / std::max<std::size_t>(1, n_ch);
    const float amp = static_cast<float>(std::pow(10.0, power_dbm / 20.0));
    CalibratedIqBurst b;
    b.meta = {.center_freq_hz = 5.18e9,
              .sample_rate_hz = wf.sample_rate_hz,
              .bandwidth_hz = wf.occupied_bw_hz,
              .num_channels = n_ch,
              .samples_per_channel = n_s};
    b.samples.resize(n_ch * n_s);
    const double w = 2.0 * std::numbers::pi * cfo_hz / wf.sample_rate_hz;
    for (std::size_t c = 0; c < n_ch; ++c) {
        const ComplexF rot = (c == 0) ? ComplexF{1.0f, 0.0f} : ComplexF{0.8f, 0.6f};
        for (std::size_t i = 0; i < n_s; ++i) {
            const ComplexF cfo(static_cast<float>(std::cos(w * i)),
                               static_cast<float>(std::sin(w * i)));
            b.samples[c * n_s + i] = wf.samples[c * n_s + i] * amp * rot * cfo;
        }
    }
    return b;
}

TEST(WifiSigAndMimoTest, EhtSigTablesHeSigFlagsLtf1xAndGamma160) {
    // 1. IEEE 802.11be Table 36-33 (OFDMA) & Table 36-36/36-38 (SU: 2 symbols = 104 coded bits).
    std::size_t su_syms = 0;
    const auto su_bits = detail::encode_ehtsig_coded_bits(
        WifiBandwidth::Bw20, 11, 1, 1, 1, true, 0, 0, su_syms);
    EXPECT_EQ(su_syms, 2u);
    EXPECT_EQ(su_bits.size(), 104u);
    const auto su_dec = detail::decode_ehtsig_coded_bits(WifiBandwidth::Bw20, su_bits, 1);
    EXPECT_TRUE(su_dec.valid && su_dec.mcs == 11 && su_dec.ru_tones == 0);

    for (const auto& [bw, ru_t, ru_i] : std::vector<std::tuple<WifiBandwidth, int, int>>{
             {WifiBandwidth::Bw80, 106, 3},
             {WifiBandwidth::Bw160, 484, 3},
             {WifiBandwidth::Bw320, 1992, 1}}) {
        std::size_t syms = 0;
        const auto coded = detail::encode_ehtsig_coded_bits(bw, 9, 1, 1, 1, true, ru_t, ru_i, syms);
        const auto dec = detail::decode_ehtsig_coded_bits(bw, coded, 0);
        EXPECT_TRUE(dec.valid && dec.mcs == 9 && dec.ru_tones == ru_t && dec.ru_index == ru_i);
    }
    const auto plan80 = detail::sig_util::build_ieee_ofdma_ru_plan(WifiBandwidth::Bw80, 242, 0, true);
    EXPECT_EQ(plan80.subblock_codes[1], 27u); // Table 36-34 unassigned subchannel code

    // 2. HE-SIG-A SU rejects unsupported DCM (bit 7) / STBC (bit 35) when not 4x+0.8 us.
    auto he_ok = detail::encode_hesiga_su_bits(WifiBandwidth::Bw20, 7, 1, 1, true);
    ASSERT_TRUE(detail::decode_hesiga_bits(he_ok, false).valid);
    for (std::size_t flip_bit : {7u, 35u}) {
        auto bad = he_ok;
        bad[flip_bit] ^= 1u;
        const std::uint8_t crc = compute_sig_crc4(std::span<const std::uint8_t>(bad).first(42));
        for (int i = 0; i < 4; ++i) bad[42 + static_cast<std::size_t>(i)] = (crc >> (3 - i)) & 1u;
        EXPECT_FALSE(detail::decode_hesiga_bits(bad, false).valid);
    }

    // 3. 1x HE/EHT-LTF returns 0 on DC and guard/out-of-band subcarriers.
    EXPECT_EQ(ieee_xltf_tone(WifiStandard::Dot11ax, WifiBandwidth::Bw20, 0, 1), 0.0f);
    EXPECT_EQ(ieee_xltf_tone(WifiStandard::Dot11ax, WifiBandwidth::Bw20, 128, 1), 0.0f);
    EXPECT_NE(ieee_xltf_tone(WifiStandard::Dot11ax, WifiBandwidth::Bw20, 4, 1), 0.0f);

    // 4. IEEE 802.11ac/ax/be 160 MHz gamma_160 = [+1,-1,-1,-1,+1,-1,-1,-1] (subband 7 is -1).
    static constexpr std::array<float, 8> kGamma160{{1, -1, -1, -1, 1, -1, -1, -1}};
    for (int sb = 0; sb < 8; ++sb) {
        const int k_center = -224 + sb * 64;
        const auto g = detail::ht_vht_subband_gamma(WifiStandard::Dot11ac, WifiBandwidth::Bw160, k_center);
        EXPECT_NEAR(g.real(), kGamma160[static_cast<std::size_t>(sb)], 1e-6f);
        EXPECT_NEAR(g.imag(), 0.0f, 1e-6f);
    }
}

TEST(WifiSigAndMimoTest, BccPrePadAmpdu11nSgiAndMimoPilotRMatrix) {
    auto mod = create_wifi_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    // 1. BCC pre-PAD zero-noise FCS (single MPDU len=278 & multi-subframe A-MPDU len=12002).
    for (const char* len_s : {"278", "12002"}) {
        const auto wf = gen->generate({{"std", "11ac"}, {"bw", "20"}, {"mcs", "7"},
                                       {"coding", "bcc"}, {"len", len_s}, {"idle_us", "20"}});
        ASSERT_TRUE(wf.has_value()) << len_s;
        const auto res = demod->analyze(make_mimo_burst(*wf, -10.0, 1500.0), {{"mode", "auto"}});
        ASSERT_TRUE(res.has_value()) << len_s;
        EXPECT_TRUE(res->pass && ASTROLABE_EXPECT_METRIC(res, "PAYLOAD_CRC_PASS") == 1.0) << len_s;
    }

    // 2. 11n Short-GI N_SYM % 10 == 9 exact HT-SIG length derivation (len=285).
    const auto wf_sgi = gen->generate({{"std", "11n"}, {"bw", "20"}, {"mcs", "7"},
                                       {"gi", "0.4"}, {"len", "285"}, {"idle_us", "20"}});
    ASSERT_TRUE(wf_sgi.has_value());
    const auto res_sgi = demod->analyze(make_mimo_burst(*wf_sgi, -10.0, -900.0), {{"mode", "auto"}});
    ASSERT_TRUE(res_sgi.has_value());
    EXPECT_TRUE(res_sgi->pass && ASTROLABE_EXPECT_METRIC(res_sgi, "PAYLOAD_CRC_PASS") == 1.0);

    // 3. 11ac / 11ax / 11be 2x2 MIMO with IEEE R-matrix on LTF pilot tones.
    for (const char* std_s : {"11ac", "11ax", "11be"}) {
        const auto wf_m = gen->generate({{"std", std_s}, {"bw", "40"}, {"mcs", "7"},
                                         {"nss", "2"}, {"len", "1024"}, {"idle_us", "20"}});
        ASSERT_TRUE(wf_m.has_value()) << std_s;
        const auto res_m = demod->analyze(make_mimo_burst(*wf_m, -10.0, 1800.0), {{"mode", "auto"}});
        ASSERT_TRUE(res_m.has_value()) << std_s;
        EXPECT_TRUE(res_m->pass && ASTROLABE_EXPECT_METRIC(res_m, "PAYLOAD_CRC_PASS") == 1.0) << std_s;
        EXPECT_LT(ASTROLABE_EXPECT_METRIC(res_m, "EVM_RMS_PCT"), 1.0) << std_s;
    }
}

TEST(WifiSigAndMimoTest, EhtFallbackIsolationUnsupportedSigFlagsAndGolayLtfPapr) {
    auto re_crc = [](std::vector<std::uint8_t> bits) {
        const std::uint8_t crc = compute_sig_crc4(std::span<const std::uint8_t>(bits).first(42));
        for (int i = 0; i < 4; ++i) bits[42 + static_cast<std::size_t>(i)] = (crc >> (3 - i)) & 1u;
        return bits;
    };

    // 1. HE-MU rejects SIG-B MCS != 0, SIG-B DCM, SIG-B Compression, Doppler, STBC; HE-SU rejects Doppler.
    const auto mu_ok = detail::encode_hesiga_mu_bits(WifiBandwidth::Bw20, 1, 1, 1, false, 1, 2, false);
    ASSERT_TRUE(detail::decode_hesiga_bits(mu_ok, true).valid);
    for (std::size_t bit_idx : {1u, 2u, 3u, 4u, 22u, 25u, 38u}) {
        auto bad = mu_ok;
        bad[bit_idx] ^= 1u;
        EXPECT_FALSE(detail::decode_hesiga_bits(re_crc(bad), true).valid) << "bit " << bit_idx;
    }
    auto su_doppler = detail::encode_hesiga_su_bits(WifiBandwidth::Bw20, 7, 1, 1, true);
    su_doppler[41] ^= 1u;
    EXPECT_FALSE(detail::decode_hesiga_bits(re_crc(su_doppler), false).valid);

    // 2. U-SIG rejects unsupported EHT-SIG MCS != 0 (bits 35..36).
    const auto usig_ok = detail::encode_usig_bits(WifiBandwidth::Bw20, false, 2);
    ASSERT_TRUE(detail::decode_usig_bits(usig_ok).valid);
    for (std::size_t bit_idx : {35u, 36u}) {
        auto bad = usig_ok;
        bad[bit_idx] ^= 1u;
        EXPECT_FALSE(detail::decode_usig_bits(re_crc(bad)).valid) << "bit " << bit_idx;
    }

    // 3. Corrupted EHT-SIG (32..40 us) or U-SIG (24..32 us) with intact power (unsplit burst,
    //    intact RL-SIG, L_LENGTH % 3 == 0) must be rejected — never pass as 11ax HE-TB or 11a/g!
    auto mod = create_wifi_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();
    const auto wf_be_orig = gen->generate({{"std", "11be"}, {"bw", "20"}, {"mcs", "7"},
                                           {"len", "256"}, {"idle_us", "20"}});
    ASSERT_TRUE(wf_be_orig.has_value());
    for (const auto& [start_us, len_us] : std::array<std::pair<double, double>, 2>{{{32.0, 8.0}, {24.0, 8.0}}}) {
        auto wf_be = *wf_be_orig;
        const std::size_t s0 = static_cast<std::size_t>(std::llround(start_us * 1e-6 * wf_be.sample_rate_hz));
        const std::size_t sl = static_cast<std::size_t>(std::llround(len_us * 1e-6 * wf_be.sample_rate_hz));
        ASSERT_LT(s0 + sl, wf_be.samples.size());
        for (std::size_t i = 0; i < sl; ++i) {
            wf_be.samples[s0 + i] = ((i & 3u) < 2u) ? ComplexF{-wf_be.samples[s0 + i].imag(), wf_be.samples[s0 + i].real()}
                                                    : -wf_be.samples[s0 + i];
        }
        EXPECT_FALSE(demod->analyze(make_mimo_burst(wf_be, -10.0, 0.0), {{"mode", "auto"}}).has_value());
        EXPECT_FALSE(demod->analyze(make_mimo_burst(wf_be, -10.0, 0.0), {{"mode", "11ag"}}).has_value());
    }

    // 4. Genuine Golay-32 complementary pair keeps 4x-oversampled 40 MHz 4x HE-LTF PAPR <= 5.5 dB.
    constexpr std::size_t kNfft = 2048;
    std::vector<ComplexF> freq(kNfft, {0.0f, 0.0f}), td(kNfft);
    for (int k = -244; k <= 244; ++k) {
        if (const float v = ieee_xltf_tone(WifiStandard::Dot11ax, WifiBandwidth::Bw40, k, 4); v != 0.0f) {
            freq[static_cast<std::size_t>((k + static_cast<int>(kNfft)) % static_cast<int>(kNfft))] = {v, 0.0f};
        }
    }
    ASSERT_TRUE(dsp::create_default_fft_backend()->inverse(freq, td).has_value());
    double sum_p = 0.0, peak_p = 0.0;
    for (const auto& s : td) { const double p = std::norm(s); sum_p += p; peak_p = std::max(peak_p, p); }
    EXPECT_LT(10.0 * std::log10(peak_p / (sum_p / static_cast<double>(kNfft))), 5.5);
}

std::vector<std::uint8_t> recompute_wifi_crc4(std::vector<std::uint8_t> b, std::size_t n_data) {
    std::uint8_t reg = 0xFFu;
    for (std::size_t i = 0; i < n_data; ++i) {
        const std::uint8_t fb = static_cast<std::uint8_t>(((reg >> 7) ^ (b[i] & 1u)) & 1u);
        reg = static_cast<std::uint8_t>((reg << 1) & 0xFFu);
        if (fb) reg ^= 0x07u;
    }
    const std::uint8_t crc = static_cast<std::uint8_t>((~reg) >> 4);
    for (int i = 0; i < 4; ++i) b[n_data + static_cast<std::size_t>(i)] = (crc >> (3 - i)) & 1u;
    return b;
}

std::vector<std::uint8_t> recompute_wifi_crc8(std::vector<std::uint8_t> b) {
    std::uint8_t reg = 0xFFu;
    for (std::size_t i = 0; i < 34; ++i) {
        const std::uint8_t fb = static_cast<std::uint8_t>(((reg >> 7) ^ (b[i] & 1u)) & 1u);
        reg = static_cast<std::uint8_t>((reg << 1) & 0xFFu);
        if (fb) reg ^= 0x07u;
    }
    const std::uint8_t crc = static_cast<std::uint8_t>(~reg);
    for (int i = 0; i < 8; ++i) b[static_cast<std::size_t>(34 + i)] = (crc >> (7 - i)) & 1u;
    return b;
}

TEST(WifiSigAndMimoUnitTest, RejectsUnsupportedHtVhtHeSigBAndPuncturedEhtModes) {
    const auto ht_ok = detail::encode_htsig_bits(7, WifiBandwidth::Bw20, 128, false, false);
    ASSERT_TRUE(detail::decode_htsig_bits(ht_ok).valid);
    for (std::size_t bit_idx : {28u, 29u, 32u, 33u}) {
        auto bad = ht_ok; bad[bit_idx] ^= 1u;
        EXPECT_FALSE(detail::decode_htsig_bits(recompute_wifi_crc8(bad)).valid) << "HT bit " << bit_idx;
    }
    const auto vht_ok = detail::encode_vhtsiga_bits(WifiBandwidth::Bw20, 1, 8, false, false, false);
    ASSERT_TRUE(detail::decode_vhtsiga_bits(vht_ok).valid);
    auto vht_stbc = vht_ok; vht_stbc[3] = 1u;
    EXPECT_FALSE(detail::decode_vhtsiga_bits(recompute_wifi_crc8(vht_stbc)).valid);
    auto vht_mu = vht_ok; vht_mu[4] = 1u;
    EXPECT_FALSE(detail::decode_vhtsiga_bits(recompute_wifi_crc8(vht_mu)).valid);
    EXPECT_FALSE(detail::decode_vhtsiga_bits(
        detail::encode_vhtsiga_bits(WifiBandwidth::Bw20, 1, 9, true, false, false)).valid);

    std::size_t n_sigb = 0;
    auto sigb_coded = detail::encode_hesigb_coded_bits(WifiBandwidth::Bw20, 7, 1, true, 0, 0, n_sigb);
    ASSERT_EQ(n_sigb, 2u);
    const auto sigb_clean = detail::decode_hesigb_coded_bits(WifiBandwidth::Bw20, sigb_coded);
    ASSERT_TRUE(sigb_clean.valid);
    EXPECT_EQ(sigb_clean.ru_tones, 0);
    auto user_dec = bcc_viterbi_decode_r12(std::span<const std::uint8_t>(sigb_coded).subspan(36, 62));
    user_dec.resize(31, 0u);
    auto sigb_reencoded_ok = sigb_coded;
    const auto user_re_ok = bcc_encode(recompute_wifi_crc4(user_dec, 21), WifiCodeRate::R1_2);
    std::copy_n(user_re_ok.begin(), 62, sigb_reencoded_ok.begin() + 36);
    ASSERT_TRUE(detail::decode_hesigb_coded_bits(WifiBandwidth::Bw20, sigb_reencoded_ok).valid);
    user_dec[19] = 1u;
    const auto user_re_dcm = bcc_encode(recompute_wifi_crc4(std::move(user_dec), 21), WifiCodeRate::R1_2);
    std::copy_n(user_re_dcm.begin(), 62, sigb_coded.begin() + 36);
    EXPECT_FALSE(detail::decode_hesigb_coded_bits(WifiBandwidth::Bw20, sigb_coded).valid);

    auto usig_su = detail::encode_usig_bits(WifiBandwidth::Bw20, false, 2);
    usig_su[29] = 1u;
    EXPECT_FALSE(detail::decode_usig_bits(recompute_wifi_crc4(usig_su, 42)).valid);
    auto usig_ofdma = detail::encode_usig_bits(WifiBandwidth::Bw20, true, 2);
    usig_ofdma[29] = 1u;
    EXPECT_TRUE(detail::decode_usig_bits(recompute_wifi_crc4(usig_ofdma, 42)).valid);
}

TEST(WifiSigAndMimoUnitTest, RejectsCorruptedHtVhtAndTruncatedRlSigWithoutLegacyFallback) {
    auto mod = create_wifi_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();
    for (const char* std_s : {"11n", "11ac"}) {
        auto wf = gen->generate({{"std", std_s}, {"bw", "20"}, {"mcs", "7"}, {"len", "128"}, {"idle_us", "20"}});
        ASSERT_TRUE(wf.has_value());
        // Invert positive Q-BPSK data subcarriers (k=1..26, leaving pilots ±7,±21 intact) in
        // HT-SIG2 / VHT-SIG-A2 (24..28 us) so Q-BPSK axis ratio stays intact while CRC8 fails
        // deterministically across FFTW3, Apple vDSP, and native FFT backends.
        const std::size_t n_fft = static_cast<std::size_t>(std::llround(3.2e-6 * wf->sample_rate_hz));
        const std::size_t cp = n_fft / 4;
        const std::size_t s0 = static_cast<std::size_t>(std::llround(24.0e-6 * wf->sample_rate_hz));
        ASSERT_LE(s0 + cp + n_fft, wf->samples.size());
        auto fft = dsp::create_default_fft_backend();
        std::vector<ComplexF> fd(n_fft), td(n_fft);
        ASSERT_TRUE(fft->forward(std::span<const ComplexF>(wf->samples).subspan(s0 + cp, n_fft), fd).has_value());
        for (int k = 1; k <= 26; ++k) {
            if (k == 7 || k == 21) continue;
            fd[static_cast<std::size_t>(k)] = -fd[static_cast<std::size_t>(k)];
        }
        ASSERT_TRUE(fft->inverse(fd, td).has_value());
        for (std::size_t i = 0; i < n_fft; ++i) wf->samples[s0 + cp + i] = td[i];
        for (std::size_t i = 0; i < cp; ++i) wf->samples[s0 + i] = wf->samples[s0 + cp + n_fft - cp + i];
        EXPECT_FALSE(demod->analyze(make_mimo_burst(*wf, -10.0, 0.0), {{"mode", "auto"}}).has_value()) << std_s;
    }
    auto wf_be = gen->generate({{"std", "11be"}, {"bw", "20"}, {"mcs", "7"}, {"len", "256"}, {"idle_us", "20"}});
    ASSERT_TRUE(wf_be.has_value());
    wf_be->samples.resize(580);
    EXPECT_FALSE(demod->analyze(make_mimo_burst(*wf_be, -10.0, 0.0), {{"mode", "auto"}}).has_value());
    EXPECT_FALSE(demod->analyze(make_mimo_burst(*wf_be, -10.0, 0.0), {{"mode", "11ag"}}).has_value());

    // Truncated 11n right after HT-SIG1 must never silently fall back to WIFI_11AG.
    auto wf_n_trunc = gen->generate({{"std", "11n"}, {"bw", "20"}, {"mcs", "7"}, {"len", "128"}, {"idle_us", "20"}});
    ASSERT_TRUE(wf_n_trunc.has_value());
    wf_n_trunc->samples.resize(500);
    EXPECT_FALSE(demod->analyze(make_mimo_burst(*wf_n_trunc, -10.0, 0.0), {{"mode", "auto"}}).has_value());
    EXPECT_FALSE(demod->analyze(make_mimo_burst(*wf_n_trunc, -10.0, 0.0), {{"mode", "11ag"}}).has_value());
}

TEST(WifiSigAndMimoUnitTest, DualCcOfdmaDecodesWithoutSwapUnderWiderBwHint) {
    auto mod = create_wifi_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();
    // Verify 40-in-80, 40-in-160, and 80-in-160 wider-BW hints (no subband cancellation or CC swap).
    struct Case { const char* tx_bw; const char* sr; const char* rx_bw; double exp_bw; };
    for (const char* std_s : {"11ax", "11be"}) {
        for (const Case& tc : {Case{"40", "80e6", "80", 40.0},
                               Case{"40", "160e6", "160", 40.0},
                               Case{"80", "160e6", "160", 80.0}}) {
            auto wf = gen->generate({{"std", std_s}, {"bw", tc.tx_bw}, {"mcs", "7"},
                                     {"ru", "26"}, {"ru_idx", "0"}, {"len", "256"}, {"srate", tc.sr}});
            ASSERT_TRUE(wf.has_value()) << std_s << " " << tc.tx_bw << "->" << tc.rx_bw;
            auto res = demod->analyze(make_mimo_burst(*wf, -10.0, 0.0), {{"mode", "auto"}, {"bw", tc.rx_bw}});
            ASSERT_TRUE(res.has_value()) << std_s << " " << tc.tx_bw << "->" << tc.rx_bw << ": " << res.error().message;
            EXPECT_TRUE(res->pass) << std_s << " " << tc.tx_bw << "->" << tc.rx_bw;
            EXPECT_EQ(ASTROLABE_EXPECT_METRIC(res, "SIG_CRC_PASS"), 1.0);
            EXPECT_EQ(ASTROLABE_EXPECT_METRIC(res, "PAYLOAD_CRC_PASS"), 1.0);
            EXPECT_EQ(ASTROLABE_EXPECT_METRIC(res, "DETECTED_BW_MHZ"), tc.exp_bw);
            EXPECT_LT(ASTROLABE_EXPECT_METRIC(res, "EVM_RMS_DB"), -45.0);
        }
    }
    // Bw160 full-BW HE-SIG-B must fail closed instead of silently encoding a 996-tone partial RU.
    for (int full_ru : {0, 1992}) {
        std::size_t n_160 = 99;
        EXPECT_TRUE(detail::encode_hesigb_coded_bits(WifiBandwidth::Bw160, 7, 1, true, full_ru, 0, n_160).empty());
        EXPECT_EQ(n_160, 0u);
    }
}

} // namespace
} // namespace astrolabe::standards::wifi
