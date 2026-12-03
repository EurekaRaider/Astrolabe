#include "../test_utils.hpp"

#include "bt_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/bluetooth/bt_module.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>

#include <cmath>
#include <limits>
#include <numbers>
#include <random>
#include <vector>

namespace {

using namespace astrolabe;
using namespace astrolabe::standards;

CalibratedIqBurst make_single_burst(const IdealBasebandWaveform& wf,
                                    double power_dbm,
                                    double cfo_hz = 0.0,
                                    double fc_hz = 2.402e9) {
    CalibratedIqBurst b;
    b.meta.center_freq_hz = fc_hz;
    b.meta.sample_rate_hz = wf.sample_rate_hz;
    b.meta.bandwidth_hz = wf.occupied_bw_hz;
    b.meta.num_channels = 1;
    b.meta.samples_per_channel = wf.samples.size();
    b.samples.resize(wf.samples.size());
    const float amp = static_cast<float>(std::pow(10.0, power_dbm / 20.0));
    const double dphi = 2.0 * std::numbers::pi * cfo_hz / wf.sample_rate_hz;
    for (std::size_t n = 0; n < wf.samples.size(); ++n) {
        const double ph = dphi * static_cast<double>(n);
        b.samples[n] =
            wf.samples[n] * ComplexF(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph))) * amp;
    }
    return b;
}

TEST(BluetoothUnitTest, FramingWhiteningBleLongRangeAndEdr3TrailingBits) {
    using namespace bt_detail;

    // 1. BLE CRC-24, Classic CRC-16, and 7-bit whitening LFSR involution
    auto pay = generate_payload_bits(BtPayloadPattern::Prbs9, 37);
    ASSERT_EQ(pay.size(), 37u * 8u);
    const auto orig = pay;
    const auto crc24_a = compute_ble_crc24(pay);
    const auto crc16_a = compute_bt_crc16(pay);
    pay[15] ^= 1u;
    EXPECT_NE(compute_ble_crc24(pay), crc24_a);
    EXPECT_NE(compute_bt_crc16(pay), crc16_a);
    pay = orig;
    apply_bt_whitening(pay, 19);
    EXPECT_NE(pay, orig);
    apply_bt_whitening(pay, 19);
    EXPECT_EQ(pay, orig);

    auto bt = create_bluetooth_module();
    auto gen = bt->create_waveform_generator();
    auto demod = bt->create_demodulator();

    // 2. BLE Coded PHY S=2 and S=8 (FEC Block 1 + CI decoding + 15.36 MSps cubic resampler!)
    for (const char* mode_s : {"BLE_CODED_S2", "BLE_CODED_S8"}) {
        auto wf = gen->generate({{"mode", mode_s}, {"len", "16"}, {"srate", "15.36e6"}, {"whiten", "1"}});
        ASSERT_TRUE(wf.has_value());
        auto r = demod->analyze(make_single_burst(*wf, -12.0, 4200.0), {{"mode", mode_s}});
        ASSERT_TRUE(r.has_value());
        EXPECT_TRUE(r->pass);
        EXPECT_EQ(ASTROLABE_EXPECT_METRIC(r, "CODING_SCHEME"),
                  std::string(mode_s) == "BLE_CODED_S8" ? 8.0 : 2.0);
    }

    // 3. S2: EDR3 37-byte payload (296 bits % 3 == 2) preserves trailing 2 bits (99 DPSK payload syms vs 36B = 96 syms)
    auto wf36 = gen->generate({{"mode", "EDR3"}, {"len", "36"}, {"srate", "8e6"}, {"idle_us", "0"}});
    auto wf37 = gen->generate({{"mode", "EDR3"}, {"len", "37"}, {"srate", "8e6"}, {"idle_us", "0"}});
    ASSERT_TRUE(wf36 && wf37);
    // 99 - 96 = 3 symbols * 8 sps = 24 extra samples (previously truncated to 98 syms = 16 samples!)
    EXPECT_EQ(wf37->packet_samples - wf36->packet_samples, 24u);
    auto r37 = demod->analyze(make_single_burst(*wf37, -10.0, -3500.0), {{"mode", "EDR3"}});
    ASSERT_TRUE(r37.has_value());
    EXPECT_TRUE(r37->pass);
    EXPECT_LT(ASTROLABE_EXPECT_METRIC(r37, "DEVM_RMS_PCT"), 3.0);
}

TEST(BluetoothUnitTest, UnderModulatedAlt1010FailsAndGlitchNoiseRejected) {
    using namespace bt_detail;
    auto bt = create_bluetooth_module();
    auto demod = bt->create_demodulator();

    // P7a: Under-modulated BLE 1M Alt1010 packet (h = 0.20 -> df2 ~ 85 kHz < 185 kHz limit!) MUST FAIL!
    std::vector<std::uint8_t> alt_bits(320);
    for (std::size_t i = 0; i < alt_bits.size(); ++i) alt_bits[i] = static_cast<std::uint8_t>(i & 1u);
    const auto iq_under = modulate_gfsk(alt_bits, 1.0e6, 8.0e6, /*mod_index_h=*/0.20, 0.5);
    CalibratedIqBurst under_b;
    under_b.meta.center_freq_hz = 2.402e9;
    under_b.meta.sample_rate_hz = 8.0e6;
    under_b.meta.num_channels = 1;
    under_b.meta.samples_per_channel = iq_under.size();
    under_b.samples = iq_under;

    auto r_under = demod->analyze(under_b, {{"mode", "BLE1M"}});
    ASSERT_TRUE(r_under.has_value());
    EXPECT_LT(ASTROLABE_EXPECT_METRIC(r_under, "DELTA_F2_PASS_PCT"), 5.0);
    EXPECT_FALSE(r_under->pass);

    // Compliant Alt1010 packet (h = 0.50 -> df2 ~ 215 kHz >= 185 kHz) MUST PASS!
    under_b.samples = modulate_gfsk(alt_bits, 1.0e6, 8.0e6, /*mod_index_h=*/0.50, 0.5);
    auto r_ok = demod->analyze(under_b, {{"mode", "BLE1M"}});
    ASSERT_TRUE(r_ok.has_value());
    EXPECT_GE(ASTROLABE_EXPECT_METRIC(r_ok, "DELTA_F2_PASS_PCT"), 99.0);
    EXPECT_TRUE(r_ok->pass);

    // P7b: Single-sample glitch in silence -> detect_active_burst returns {0,0} -> rejected!
    CalibratedIqBurst glitch;
    glitch.meta.sample_rate_hz = 8.0e6;
    glitch.meta.num_channels = 1;
    glitch.meta.samples_per_channel = 2048;
    glitch.samples.assign(2048, ComplexF{0.0f, 0.0f});
    glitch.samples[500] = ComplexF{1.0f, 0.0f};
    EXPECT_FALSE(demod->analyze(glitch, {{"mode", "BLE1M"}}).has_value());

    // Pure thermal noise -> never passes GFSK or EDR
    std::mt19937 rng(0xB700u);
    std::normal_distribution<float> gauss(0.0f, 0.01f);
    for (auto& s : glitch.samples) s = ComplexF{gauss(rng), gauss(rng)};
    if (auto rn = demod->analyze(glitch, {{"mode", "BLE1M"}}); rn.has_value()) {
        EXPECT_FALSE(rn->pass);
    }
}

TEST(GprfUnitTest, UnitRmsNyquistValidationNanTailAndGatedLatePulse) {
    auto gprf = create_gprf_module();
    auto gen = gprf->create_waveform_generator();
    auto demod = gprf->create_demodulator();

    // 1. CW, Dual-Tone, and Multi-Tone exact unit-RMS + Nyquist validation (S1)
    for (const auto& pm : std::vector<ParameterMap>{
             {{"srate", "10e6"}, {"offset_hz", "1.25e6"}, {"duration_s", "0.0005"}},
             {{"srate", "10e6"}, {"mode", "DUAL"}, {"offset_hz", "-1e6"}, {"offset2_hz", "1e6"}},
             {{"srate", "10e6"}, {"tones", "8"}, {"spacing_hz", "500e3"}},
         }) {
        auto wf = gen->generate(pm);
        ASSERT_TRUE(wf.has_value());
        EXPECT_NEAR(dsp::compute_power_stats_mw(wf->samples).mean_mw, 1.0, 1e-4);
    }
    EXPECT_FALSE(gen->generate({{"srate", "10e6"}, {"offset_hz", "5.0e6"}}).has_value());
    EXPECT_FALSE(gen->generate({{"srate", "10e6"}, {"offset_hz", "0"}, {"offset2_hz", "-5.1e6"}}).has_value());
    EXPECT_FALSE(gen->generate({{"srate", "10e6"}, {"tones", "12"}, {"spacing_hz", "1.0e6"}}).has_value());

    // 2. P1: NaN beyond index 16384 in a 24000-sample capture MUST be rejected (not turned into -200 dBm!)
    CalibratedIqBurst b;
    b.meta.center_freq_hz = 5.0e9;
    b.meta.sample_rate_hz = 10.0e6;
    b.meta.num_channels = 1;
    b.meta.samples_per_channel = 24000;
    b.samples.assign(24000, ComplexF{0.31622777f, 0.0f});
    b.samples[20000] = ComplexF{std::numeric_limits<float>::quiet_NaN(), 0.0f};
    EXPECT_FALSE(demod->analyze(b, {}).has_value());

    // 3. S1: Missed gate in GATED mode sets pass=false; late pulse (samples 20000..26000 of 32768)
    //    accurately reports -10 dBm GATED_POWER_RMS, -10 dBm CHANNEL_POWER, and exact FREQ_ERROR!
    CalibratedIqBurst pulse;
    pulse.meta.center_freq_hz = 5.0e9;
    pulse.meta.sample_rate_hz = 10.0e6;
    pulse.meta.num_channels = 1;
    pulse.meta.samples_per_channel = 32768;
    pulse.samples.assign(32768, ComplexF{0.0f, 0.0f});
    const float amp = std::pow(10.0f, -10.0f / 20.0f);
    for (std::size_t n = 20000; n < 26000; ++n) {
        const double ph = 2.0 * std::numbers::pi * 250e3 * static_cast<double>(n) / 10.0e6;
        pulse.samples[n] = ComplexF(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph))) * amp;
    }

    auto r_missed = demod->analyze(pulse, {{"mode", "GATED"}, {"gate_dbm", "5.0"}});
    ASSERT_TRUE(r_missed.has_value());
    EXPECT_FALSE(r_missed->pass);

    auto r_late = demod->analyze(pulse, {{"mode", "GATED"}, {"chan_bw_hz", "2.0e6"}});
    ASSERT_TRUE(r_late.has_value());
    EXPECT_TRUE(r_late->pass);
    EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(r_late, "POWER_RMS"), -10.0, 0.05);
    EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(r_late, "GATED_POWER_RMS"), -10.0, 0.05);
    EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(r_late, "CHANNEL_POWER"), -10.0, 0.15);
    EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(r_late, "FREQ_ERROR"), 250e3, 25.0);

    EXPECT_FALSE(demod->analyze(pulse, {{"chan_bw_hz", "20e6"}}).has_value());

    VsaConfig vsa{};
    const auto sc = gprf->signal_characteristics(
        vsa, {{"papr_db", "6.5"}, {"min_snr_db", "22.0"}, {"req_evm_db", "-35.0"}});
    EXPECT_DOUBLE_EQ(sc.papr_db, 6.5);
    EXPECT_DOUBLE_EQ(sc.min_required_snr_db, 22.0);
    EXPECT_DOUBLE_EQ(sc.required_evm_floor_db, -35.0);
}

} // namespace
