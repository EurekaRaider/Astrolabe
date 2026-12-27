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

    for (const auto& pm : std::vector<ParameterMap>{
             {{"srate", "10e6"}, {"offset_hz", "1.25e6"}, {"duration_s", "0.0005"}},
             {{"srate", "10e6"}, {"mode", "DUAL"}, {"offset_hz", "-1e6"}, {"offset2_hz", "1e6"}},
             {{"srate", "10e6"}, {"tones", "8"}, {"spacing_hz", "500e3"}}}) {
        const auto wf = gen->generate(pm);
        ASSERT_TRUE(wf.has_value());
        EXPECT_NEAR(dsp::compute_power_stats_mw(wf->samples).mean_mw, 1.0, 1e-4);
    }
    EXPECT_FALSE(gen->generate({{"srate", "10e6"}, {"offset_hz", "5.0e6"}}).has_value());
    EXPECT_FALSE(gen->generate({{"srate", "10e6"}, {"offset_hz", "0"}, {"offset2_hz", "-5.1e6"}}).has_value());
    EXPECT_FALSE(gen->generate({{"srate", "10e6"}, {"tones", "12"}, {"spacing_hz", "1.0e6"}}).has_value());

    CalibratedIqBurst b;
    b.meta = {.center_freq_hz = 5.0e9, .sample_rate_hz = 10.0e6, .num_channels = 1, .samples_per_channel = 24000};
    b.samples.assign(24000, ComplexF{0.31622777f, 0.0f});
    b.samples[20000] = ComplexF{std::numeric_limits<float>::quiet_NaN(), 0.0f};
    EXPECT_FALSE(demod->analyze(b, {}).has_value());

    CalibratedIqBurst pulse;
    pulse.meta = {.center_freq_hz = 5.0e9, .sample_rate_hz = 10.0e6, .num_channels = 1, .samples_per_channel = 32768};
    pulse.samples.assign(32768, ComplexF{0.0f, 0.0f});
    const float amp = std::pow(10.0f, -10.0f / 20.0f);
    for (std::size_t n = 20000; n < 26000; ++n) {
        const double ph = 2.0 * std::numbers::pi * 250e3 * static_cast<double>(n) / 10.0e6;
        pulse.samples[n] = ComplexF(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph))) * amp;
    }
    const auto r_missed = demod->analyze(pulse, {{"mode", "GATED"}, {"gate_dbm", "5.0"}});
    ASSERT_TRUE(r_missed.has_value());
    EXPECT_FALSE(r_missed->pass);

    const auto r_late = demod->analyze(pulse, {{"mode", "GATED"}, {"chan_bw_hz", "2.0e6"}});
    ASSERT_TRUE(r_late.has_value());
    EXPECT_TRUE(r_late->pass);
    EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(r_late, "POWER_RMS"), -10.0, 0.05);
    EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(r_late, "GATED_POWER_RMS"), -10.0, 0.05);
    EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(r_late, "CHANNEL_POWER"), -10.0, 0.15);
    EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(r_late, "FREQ_ERROR"), 250e3, 25.0);
    EXPECT_FALSE(demod->analyze(pulse, {{"chan_bw_hz", "20e6"}}).has_value());

    VsaConfig vsa{};
    vsa.bandwidth_hz = 20.0e6;
    const auto sc = gprf->signal_characteristics(
        vsa, {{"chan_bw_hz", "2.5e6"}, {"papr_db", "6.5"}, {"min_snr_db", "22.0"}, {"req_evm_db", "-35.0"}});
    EXPECT_TRUE(sc.occupied_bw_hz == 2.5e6 && sc.papr_db == 6.5 && sc.min_required_snr_db == 22.0);
    EXPECT_DOUBLE_EQ(sc.required_evm_floor_db, -35.0);
}

TEST(BluetoothAndGprfAuditRegressionTest, EdrSyncHecBle2mAcpAndGprfGatedPapr) {
    using namespace bt_detail;
    constexpr std::array<int, 10> kExpectedEdrSteps = {3, -3, 3, -3, 3, -3, -3, 3, 3, 3};
    EXPECT_EQ(kEdrSyncSteps, kExpectedEdrSteps);
    std::array<std::uint8_t, 10> hdr_bits{{1, 0, 1, 1, 0, 0, 1, 0, 1, 1}};
    const std::uint8_t hec0 = compute_bt_hec8(hdr_bits);
    hdr_bits[4] ^= 1u;
    EXPECT_NE(compute_bt_hec8(hdr_bits), hec0);

    auto bt = create_bluetooth_module();
    EXPECT_FALSE(bt->scpi_param_rules().empty());
    const auto wf_2m = bt->create_waveform_generator()->generate(
        {{"mode", "BLE2M"}, {"len", "37"}, {"srate", "16e6"}, {"idle_us", "0"}});
    ASSERT_TRUE(wf_2m.has_value());
    auto b_2m = make_single_burst(*wf_2m, -5.0, 0.0, 2.404e9);
    const float spur_amp = std::pow(10.0f, -12.0f / 20.0f);
    for (std::size_t n = 0; n < b_2m.samples.size(); ++n) {
        const double ph = 2.0 * std::numbers::pi * 5.0e6 * static_cast<double>(n) / 16.0e6;
        b_2m.samples[n] += ComplexF(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph))) * spur_amp;
    }
    const auto r_2m = bt->create_demodulator()->analyze(b_2m, {{"mode", "BLE2M"}});
    ASSERT_TRUE(r_2m.has_value());
    EXPECT_GT(ASTROLABE_EXPECT_METRIC(r_2m, "ACP_MAX_DBM"), -20.0);
    EXPECT_FALSE(r_2m->pass);

    auto gprf = create_gprf_module();
    EXPECT_FALSE(gprf->scpi_param_rules().empty());
    auto gprf_demod = gprf->create_demodulator();
    CalibratedIqBurst gated;
    gated.meta = {.center_freq_hz = 5.0e9, .sample_rate_hz = 10.0e6, .num_channels = 1, .samples_per_channel = 8192};
    gated.samples.assign(8192, ComplexF{0.0f, 0.0f});
    gated.samples[100] = ComplexF{3.1622777f, 0.0f};
    const float pulse_amp = std::pow(10.0f, -10.0f / 20.0f);
    for (std::size_t n = 2000; n < 6000; ++n) gated.samples[n] = ComplexF{pulse_amp, 0.0f};
    const auto rg = gprf_demod->analyze(gated, {{"mode", "GATED"}, {"gate_dbm", "-25.0"}});
    ASSERT_TRUE(rg && rg->pass);
    EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(rg, "POWER_PEAK"), -10.0, 0.1);
    EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(rg, "PAPR"), 0.0, 0.1);

    CalibratedIqBurst multi_gated = gated;
    multi_gated.samples.assign(8192, ComplexF{0.0f, 0.0f});
    for (std::size_t n = 400; n < 2400; ++n) multi_gated.samples[n] = ComplexF{pulse_amp, 0.0f};
    for (std::size_t n = 3400; n < 5600; ++n) multi_gated.samples[n] = ComplexF{pulse_amp, 0.0f};
    for (std::size_t n = 6500; n < 7800; ++n) multi_gated.samples[n] = ComplexF{pulse_amp, 0.0f};
    const auto rmg = gprf_demod->analyze(multi_gated, {{"mode", "GATED"}, {"gate_dbm", "-25.0"}});
    ASSERT_TRUE(rmg && rmg->pass);
    EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(rmg, "POWER_RMS"), -10.0, 0.1);
    EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(rmg, "GATED_POWER_RMS"), -10.0, 0.1);
}

TEST(BluetoothAndGprfBatchBRegressions, Vol2PartGCrcBleF0DriftEdrOmegaI0AndGprfModePrecedence) {
    using namespace bt_detail;
    // 1. Core v5.4 Vol 2 Part G 10-byte sample payload CRC-16 with UAP=0x47 -> 0xB64B (on-air 0x6d, 0xd2)
    static constexpr std::array<std::uint8_t, 10> kPartGBytes{
        0x4eu, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u, 0x08u, 0x09u};
    std::vector<std::uint8_t> pg_bits;
    for (std::uint8_t by : kPartGBytes) for (int b = 0; b < 8; ++b) pg_bits.push_back((by >> b) & 1u);
    EXPECT_EQ(compute_bt_crc16(pg_bits), 0xB64Bu);

    auto bt = create_bluetooth_module();
    auto bt_gen = bt->create_waveform_generator();
    auto bt_demod = bt->create_demodulator();

    // 2. BLE 1M initial drift |f_1 - f_0| > 50 kHz after preamble+AA must fail even with zero internal payload drift
    auto wf_ble = bt_gen->generate({{"mode", "BLE1M"}, {"len", "37"}, {"srate", "8e6"}, {"idle_us", "0"}});
    ASSERT_TRUE(wf_ble.has_value());
    auto b_ble = make_single_burst(*wf_ble, -10.0, 0.0);
    const std::size_t post_aa = 40 * 8; // 8 preamble + 32 AA bits at 8 sps
    for (std::size_t n = post_aa; n < b_ble.samples.size(); ++n) {
        const double ph = 2.0 * std::numbers::pi * 65.0e3 * static_cast<double>(n - post_aa) / 8.0e6;
        b_ble.samples[n] *= ComplexF(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
    }
    auto r_ble = bt_demod->analyze(b_ble, {{"mode", "BLE1M"}});
    ASSERT_TRUE(r_ble.has_value());
    EXPECT_GT(std::abs(ASTROLABE_EXPECT_METRIC(r_ble, "FREQ_DRIFT")), 50.0e3);
    EXPECT_FALSE(r_ble->pass);

    // 3. EDR2: |omega_i| = 68 kHz <= 75 kHz & |omega_0| = 9 kHz <= 10 kHz, but |omega_i + omega_0| = 77 kHz > 75 kHz -> fail!
    auto wf_edr = bt_gen->generate({{"mode", "EDR2"}, {"len", "120"}, {"srate", "8e6"}, {"idle_us", "0"}});
    ASSERT_TRUE(wf_edr.has_value());
    auto b_edr = make_single_burst(*wf_edr, -10.0, 68.0e3);
    const std::size_t dpsk_s = 131 * 8; // After 126 GFSK + 5 guard us
    for (std::size_t n = dpsk_s; n < b_edr.samples.size(); ++n) {
        const double ph = 2.0 * std::numbers::pi * 9.0e3 * static_cast<double>(n - dpsk_s) / 8.0e6;
        b_edr.samples[n] *= ComplexF(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
    }
    auto r_edr = bt_demod->analyze(b_edr, {{"mode", "EDR2"}});
    ASSERT_TRUE(r_edr.has_value());
    EXPECT_GT(ASTROLABE_EXPECT_METRIC(r_edr, "OMEGA_TOTAL"), 75.0e3);
    EXPECT_FALSE(r_edr->pass);

    // 4. GPRF: explicit mode=CW ignores latched offset2_hz, and tones=12 checks multi-tone Nyquist even with offset2_hz
    auto gprf_gen = create_gprf_module()->create_waveform_generator();
    auto cw = gprf_gen->generate({{"mode", "CW"}, {"srate", "10e6"}, {"offset_hz", "1e6"}, {"offset2_hz", "-1e6"}});
    ASSERT_TRUE(cw.has_value());
    EXPECT_LT(cw->papr_db, 0.05);
    EXPECT_FALSE(gprf_gen->generate({{"srate", "10e6"}, {"tones", "12"}, {"spacing_hz", "1e6"}, {"offset2_hz", "0"}}).has_value());
}

std::uint8_t decode_classic_pkt_type_from_iq(const IdealBasebandWaveform& wf) {
    auto bit_at = [&](std::size_t sym) -> int {
        const ComplexF prod = wf.samples[sym * 8 + 4] * std::conj(wf.samples[sym * 8 + 3]);
        return (std::atan2(prod.imag(), prod.real()) >= 0.0f) ? 1 : 0;
    };
    std::uint8_t code = 0;
    for (std::size_t bit = 0; bit < 4; ++bit) {
        const std::size_t base = 72 + 3 * (3 + bit);
        const int maj = (bit_at(base) + bit_at(base + 1) + bit_at(base + 2) >= 2) ? 1 : 0;
        code = static_cast<std::uint8_t>(code | (maj << bit));
    }
    return code;
}

TEST(GprfUnitTest, ShortGated32SamplePulseAndTxModeAliases) {
    auto gprf = create_gprf_module();
    auto demod = gprf->create_demodulator();

    // 1. 32-sample gated RF pulse inside a 256-sample 10 MSps capture succeeds via lag-1 fallback.
    CalibratedIqBurst pulse;
    pulse.meta = {.center_freq_hz = 5.0e9, .sample_rate_hz = 10.0e6, .num_channels = 1, .samples_per_channel = 256};
    pulse.samples.assign(256, ComplexF{0.0f, 0.0f});
    const float amp = std::pow(10.0f, -10.0f / 20.0f);
    for (std::size_t n = 100; n < 132; ++n) {
        const double ph = 2.0 * std::numbers::pi * 250.0e3 * static_cast<double>(n) / 10.0e6;
        pulse.samples[n] = ComplexF(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph))) * amp;
    }
    const auto r_short = demod->analyze(pulse, {{"mode", "GATED"}, {"gate_dbm", "-25.0"}});
    ASSERT_TRUE(r_short.has_value());
    EXPECT_TRUE(r_short->pass);
    EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(r_short, "POWER_RMS"), -10.0, 0.05);
    EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(r_short, "GATED_POWER_RMS"), -10.0, 0.05);
    EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(r_short, "FREQ_ERROR"), 250.0e3, 100.0);

    // 2. All TX continuous/tone modes are accepted by GprfDemodulator.
    CalibratedIqBurst cw_b;
    cw_b.meta = {.center_freq_hz = 5.0e9, .sample_rate_hz = 10.0e6, .num_channels = 1, .samples_per_channel = 256};
    cw_b.samples.assign(256, ComplexF{amp, 0.0f});
    for (const char* m : {"SINGLE", "SINGLE_TONE", "DUAL", "TWO_TONE", "MULTI", "MULTITONE"}) {
        const auto r = demod->analyze(cw_b, {{"mode", m}});
        ASSERT_TRUE(r.has_value()) << m;
        EXPECT_TRUE(r->pass) << m;
    }
}

TEST(BluetoothUnitTest, Slice4CodedDriftInPacketLimitS8FloorAndFourBitF2) {
    using namespace bt_detail;
    auto bt = create_bluetooth_module();
    auto gen = bt->create_waveform_generator();
    auto demod = bt->create_demodulator();

    // 1. LE Coded S=2 linear drift (+75 Hz/us) passes |f0 - f3| <= 19.2 kHz (previously failed
    //    across 296 us FEC Block 1), while +26 kHz preamble step between f0 and f3 fails.
    auto wf_s2 = gen->generate({{"mode", "BLE_CODED_S2"}, {"len", "8"}, {"srate", "8e6"}, {"idle_us", "0"}});
    ASSERT_TRUE(wf_s2.has_value());
    auto b_lin = make_single_burst(*wf_s2, -10.0, 0.0);
    double ph = 0.0;
    for (std::size_t n = 0; n < b_lin.samples.size(); ++n) {
        const double f_hz = 75.0 * (static_cast<double>(n) / 8.0);
        ph += 2.0 * std::numbers::pi * f_hz / 8.0e6;
        b_lin.samples[n] *= ComplexF(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
    }
    auto r_lin = demod->analyze(b_lin, {{"mode", "BLE_CODED_S2"}});
    ASSERT_TRUE(r_lin.has_value());
    EXPECT_TRUE(r_lin->pass);

    auto b_step = make_single_burst(*wf_s2, -10.0, 0.0);
    for (std::size_t n = 48 * 8; n < b_step.samples.size(); ++n) {
        const double p = 2.0 * std::numbers::pi * 26.0e3 * static_cast<double>(n - 48 * 8) / 8.0e6;
        b_step.samples[n] *= ComplexF(static_cast<float>(std::cos(p)), static_cast<float>(std::sin(p)));
    }
    auto r_step = demod->analyze(b_step, {{"mode", "BLE_CODED_S2"}});
    ASSERT_TRUE(r_step.has_value());
    EXPECT_FALSE(r_step->pass);

    // 2. BLE 1M in-packet |f_n| > 150 kHz fails even when |icft| = 135 kHz & |drift| = 25 kHz pass.
    auto wf_ble = gen->generate({{"mode", "BLE1M"}, {"len", "37"}, {"srate", "8e6"}, {"idle_us", "0"}});
    ASSERT_TRUE(wf_ble.has_value());
    auto b_abs = make_single_burst(*wf_ble, -10.0, 135.0e3);
    ph = 0.0;
    for (std::size_t n = 40 * 8; n < b_abs.samples.size(); ++n) {
        const double frac = static_cast<double>(n - 40 * 8) / static_cast<double>(b_abs.samples.size() - 40 * 8);
        ph += 2.0 * std::numbers::pi * (25.0e3 * frac) / 8.0e6;
        b_abs.samples[n] *= ComplexF(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
    }
    auto r_abs = demod->analyze(b_abs, {{"mode", "BLE1M"}});
    ASSERT_TRUE(r_abs.has_value());
    EXPECT_FALSE(r_abs->pass);
}

TEST(BluetoothUnitTest, Slice4CodedS8FloorAndFourBitF2Metrics) {
    using namespace bt_detail;
    // 1. BLE Coded S=8 185 kHz 99.9% floor: 1 depressed 8-sym block out of 20 fails.
    std::vector<std::uint8_t> s8_bits;
    std::vector<double> s8_freq;
    for (int blk = 0; blk < 20; ++blk) {
        const double dev_hz = (blk == 5) ? 160.0e3 : 250.0e3;
        for (int j = 0; j < 8; ++j) {
            s8_bits.push_back(j < 4 ? 1u : 0u);
            s8_freq.push_back(j < 4 ? dev_hz : -dev_hz);
        }
    }
    const auto s8_dev = compute_gfsk_deviation_metrics(BtMode::BleCodedS8, s8_freq, s8_bits, 0.0);
    EXPECT_NEAR(s8_dev.f2_pass_pct, 95.0, 0.1);
    const auto s8_res = build_bt_gfsk_result(BtMode::BleCodedS8, 1, -10.0, -9.5, {}, 0.0, s8_dev, {}, 8);
    EXPECT_FALSE(s8_res.pass);

    // 2. 4-bit alternating context ignores isolated 3-bit 00100 spike & enforces 99.9% threshold.
    std::vector<std::uint8_t> f2_bits(220, 0u);
    std::vector<double> f2_freq(220, -240.0e3);
    f2_bits[4] = 1u;
    f2_freq[4] = 150.0e3; // Isolated 3-bit 00100 spike below 185 kHz
    for (std::size_t k = 12; k < 216; ++k) {
        f2_bits[k] = static_cast<std::uint8_t>(k & 1u);
        f2_freq[k] = f2_bits[k] ? 225.0e3 : -225.0e3;
    }
    const auto ok_dev = compute_gfsk_deviation_metrics(BtMode::Ble1M, f2_freq, f2_bits, 0.0);
    EXPECT_DOUBLE_EQ(ok_dev.f2_pass_pct, 100.0);
    EXPECT_TRUE(build_bt_gfsk_result(BtMode::Ble1M, 1, -10.0, -9.5, {}, 0.0, ok_dev, {}, 0).pass);
    f2_freq[100] = -150.0e3; // Drop 1 valid 4-bit symbol out of ~200 -> ~99.5% < 99.9%
    const auto fail_dev = compute_gfsk_deviation_metrics(BtMode::Ble1M, f2_freq, f2_bits, 0.0);
    EXPECT_GT(fail_dev.f2_pass_pct, 99.0);
    EXPECT_LT(fail_dev.f2_pass_pct, 99.9);
    EXPECT_FALSE(build_bt_gfsk_result(BtMode::Ble1M, 1, -10.0, -9.5, {}, 0.0, fail_dev, {}, 0).pass);
}

TEST(BluetoothUnitTest, Slice4AliasesLimitsShortEdrAndAcpHeaderLpf) {
    auto bt = create_bluetooth_module();
    auto gen = bt->create_waveform_generator();
    auto demod = bt->create_demodulator();

    // 1. Mode aliases & Classic max payload limits + exact packet type codes in GFSK header.
    EXPECT_EQ(*parse_bt_mode("DH3"), BtMode::Br);
    for (const char* a : {"2DH3", "2-DH1", "2-DH3", "2-DH5"}) EXPECT_EQ(*parse_bt_mode(a), BtMode::Edr2);
    for (const char* a : {"3DH3", "3-DH1", "3-DH3", "3-DH5"}) EXPECT_EQ(*parse_bt_mode(a), BtMode::Edr3);
    EXPECT_TRUE(gen->generate({{"mode", "BR"}, {"len", "339"}}).has_value());
    EXPECT_FALSE(gen->generate({{"mode", "BR"}, {"len", "340"}}).has_value());
    EXPECT_TRUE(gen->generate({{"mode", "EDR2"}, {"len", "679"}}).has_value());
    EXPECT_FALSE(gen->generate({{"mode", "EDR2"}, {"len", "680"}}).has_value());
    EXPECT_TRUE(gen->generate({{"mode", "EDR3"}, {"len", "1021"}}).has_value());
    EXPECT_FALSE(gen->generate({{"mode", "EDR3"}, {"len", "1022"}}).has_value());

    struct TypeCheck { const char* mode; const char* len; std::uint8_t code; };
    for (const auto& tc : std::array<TypeCheck, 9>{{
             {"BR", "27", 0x04u}, {"BR", "100", 0x0Bu}, {"BR", "300", 0x0Fu},
             {"EDR2", "54", 0x04u}, {"EDR2", "200", 0x0Au}, {"EDR2", "500", 0x0Eu},
             {"EDR3", "83", 0x08u}, {"EDR3", "200", 0x0Bu}, {"EDR3", "600", 0x0Fu}}}) {
        auto wf = gen->generate({{"mode", tc.mode}, {"len", tc.len}, {"srate", "8e6"}, {"idle_us", "0"}});
        ASSERT_TRUE(wf.has_value());
        EXPECT_EQ(decode_classic_pkt_type_from_iq(*wf), tc.code) << tc.mode << " len=" << tc.len;
    }

    // 2. Short len=1..3 3-DH1 waveforms pass RX cleanly.
    for (const char* len_s : {"1", "2", "3"}) {
        auto wf = gen->generate({{"mode", "3-DH1"}, {"len", len_s}, {"srate", "8e6"}, {"idle_us", "0"}});
        ASSERT_TRUE(wf.has_value());
        auto r = demod->analyze(make_single_burst(*wf, -10.0, 1200.0), {{"mode", "3-DH1"}});
        ASSERT_TRUE(r.has_value()) << "len=" << len_s;
        EXPECT_TRUE(r->pass) << "len=" << len_s;
    }

    // 3. EDR |M-N|=1 (-26 dBc) ACP rejects -18 dBc spur at +1.25 MHz; header LPF rejects +3.2 MHz spur.
    auto wf_e2 = gen->generate({{"mode", "EDR2"}, {"len", "60"}, {"srate", "8e6"}, {"idle_us", "0"}});
    ASSERT_TRUE(wf_e2.has_value());
    auto b_adj = make_single_burst(*wf_e2, -10.0, 0.0);
    const float spur_125 = std::pow(10.0f, -28.0f / 20.0f);
    for (std::size_t n = 0; n < b_adj.samples.size(); ++n) {
        const double p = 2.0 * std::numbers::pi * 1.25e6 * static_cast<double>(n) / 8.0e6;
        b_adj.samples[n] += ComplexF(static_cast<float>(std::cos(p)), static_cast<float>(std::sin(p))) * spur_125;
    }
    auto r_adj = demod->analyze(b_adj, {{"mode", "EDR2"}});
    ASSERT_TRUE(r_adj.has_value());
    EXPECT_LT(ASTROLABE_EXPECT_METRIC(r_adj, "POWER_AVG") - ASTROLABE_EXPECT_METRIC(r_adj, "ACP_ADJ0"), 26.0);
    EXPECT_FALSE(r_adj->pass);

    auto b_oob = make_single_burst(*wf_e2, -10.0, 5000.0);
    const float spur_oob = std::pow(10.0f, -16.0f / 20.0f);
    for (std::size_t n = 0; n < b_oob.samples.size(); ++n) {
        const double p = 2.0 * std::numbers::pi * 3.2e6 * static_cast<double>(n) / 8.0e6;
        b_oob.samples[n] += ComplexF(static_cast<float>(std::cos(p)), static_cast<float>(std::sin(p))) * spur_oob;
    }
    auto r_oob = demod->analyze(b_oob, {{"mode", "EDR2"}});
    ASSERT_TRUE(r_oob.has_value());
    EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(r_oob, "OMEGA_I"), 5000.0, 1500.0);
}

} // namespace
