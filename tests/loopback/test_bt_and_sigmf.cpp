#include "../test_utils.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/standards/bluetooth/bt_module.hpp>
#include <astrolabe/waveform/sigmf.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <numbers>

namespace {


// Build a synthetic calibrated burst from an IdealBasebandWaveform at desired power & CFO
astrolabe::CalibratedIqBurst make_burst(const astrolabe::IdealBasebandWaveform& wf,
                                        double power_dbm,
                                        double cfo_hz) {
    astrolabe::CalibratedIqBurst b;
    b.meta.center_freq_hz = 2.402e9;
    b.meta.sample_rate_hz = wf.sample_rate_hz;
    b.meta.bandwidth_hz = wf.occupied_bw_hz;
    b.meta.num_channels = 1;
    b.meta.samples_per_channel = wf.samples.size();
    b.meta.calibration_version = 1;
    b.samples.resize(wf.samples.size());

    const float amp = static_cast<float>(std::pow(10.0, power_dbm / 20.0));
    const double dphi = 2.0 * std::numbers::pi * cfo_hz / wf.sample_rate_hz;
    for (std::size_t n = 0; n < wf.samples.size(); ++n) {
        const double ph = dphi * static_cast<double>(n);
        const astrolabe::ComplexF rot(static_cast<float>(std::cos(ph)),
                                      static_cast<float>(std::sin(ph)));
        b.samples[n] = wf.samples[n] * rot * amp;
    }
    return b;
}

TEST(BluetoothAndSigMfLoopbackTest, SigMfRoundtripAndNegativeChecks) {
    const astrolabe::test::ScopedTempPath dir_guard("astrolabe_sigmf_test");
    const auto& dir = dir_guard.path();

    auto gen = astrolabe::standards::create_bluetooth_module()->create_waveform_generator();
    const auto wf = gen->generate({{"mode", "ble1m"}, {"payload", "prbs9"}, {"len", "37"}, {"srate", "8e6"}, {"idle_us", "100"}});
    ASSERT_TRUE(wf.has_value());

    const auto saved_cf32 = astrolabe::waveform::SigMfCodec::save((dir / "ble1m_cf32").string(), *wf, astrolabe::waveform::SampleEncoding::Cf32Le);
    ASSERT_TRUE(saved_cf32.has_value());
    const auto loaded_cf32 = astrolabe::waveform::SigMfCodec::load(*saved_cf32);
    ASSERT_TRUE(loaded_cf32.has_value());
    EXPECT_TRUE(loaded_cf32->samples.size() == wf->samples.size() && loaded_cf32->packet_samples == wf->packet_samples);
    EXPECT_TRUE(loaded_cf32->idle_samples == wf->idle_samples && std::abs(loaded_cf32->sample_rate_hz - 8e6) < 1.0);
    EXPECT_LT(std::abs(loaded_cf32->samples[100] - wf->samples[100]), 1e-6f);

    const auto ci16_stem = (dir / "ble1m_ci16").string();
    ASSERT_TRUE(astrolabe::waveform::SigMfCodec::save(ci16_stem, *wf, astrolabe::waveform::SampleEncoding::Ci16Le).has_value());
    const auto loaded_ci16 = astrolabe::waveform::SigMfCodec::load(ci16_stem);
    ASSERT_TRUE(loaded_ci16 && loaded_ci16->samples.size() == wf->samples.size());
    EXPECT_LT(std::abs(loaded_ci16->samples[100] - wf->samples[100]), 5e-4f);

    const auto raw_path = (dir / "ble1m.cf32").string();
    EXPECT_TRUE(astrolabe::waveform::SigMfCodec::export_raw(raw_path, *wf).has_value());
    const auto raw_loaded = astrolabe::waveform::SigMfCodec::import_raw(raw_path, 8e6);
    EXPECT_TRUE(raw_loaded && raw_loaded->samples.size() == wf->samples.size());

    const auto raw_i16 = (dir / "ble1m.ci16").string();
    EXPECT_TRUE(astrolabe::waveform::SigMfCodec::export_raw(raw_i16, *wf, astrolabe::waveform::SampleEncoding::Ci16Le).has_value());
    const auto raw_i16_loaded = astrolabe::waveform::SigMfCodec::import_raw(raw_i16, 8e6, astrolabe::waveform::SampleEncoding::Ci16Le);
    ASSERT_TRUE(raw_i16_loaded.has_value());
    EXPECT_LT(std::abs(astrolabe::dsp::compute_power_stats_mw(raw_i16_loaded->samples).mean_mw - 1.0), 1e-2);

    astrolabe::IdealBasebandWaveform mimo_wf = *wf;
    mimo_wf.num_channels = 2;
    mimo_wf.samples.insert(mimo_wf.samples.end(), wf->samples.begin(), wf->samples.end());
    EXPECT_TRUE(astrolabe::waveform::SigMfCodec::save((dir / "mimo2ch").string(), mimo_wf).has_value());
    const auto mimo_loaded = astrolabe::waveform::SigMfCodec::load((dir / "mimo2ch").string());
    EXPECT_TRUE(mimo_loaded && mimo_loaded->num_channels == 2 && mimo_loaded->samples.size() == mimo_wf.samples.size());

    const auto bad_stem = (dir / "corrupt").string();
    std::ofstream(bad_stem + ".sigmf-meta") << R"({"global":{"core:datatype":"cf32_le","core:sample_rate":8e6,"astrolabe:num_channels":2}})";
    std::ofstream(bad_stem + ".sigmf-data", std::ios::binary).write("abc", 3);
    EXPECT_FALSE(astrolabe::waveform::SigMfCodec::load(bad_stem).has_value());
}

void verify_gfsk_f1_f2_mode(astrolabe::IWaveformGenerator& gen,
                            astrolabe::IDemodulator& demod,
                            const std::string& mode,
                            const std::string& srate,
                            double pow_dbm,
                            double cfo_hz,
                            double df1_lo,
                            double df1_hi,
                            double df2_min) {
    const auto wf_f1 = gen.generate({{"mode", mode}, {"payload", "11110000"}, {"len", "40"}, {"srate", srate}, {"idle_us", "80"}});
    ASSERT_TRUE(wf_f1.has_value());
    const auto res = demod.analyze(make_burst(*wf_f1, pow_dbm, cfo_hz), {{"mode", mode}});
    ASSERT_TRUE(res && res->pass);
    const double pwr = ASTROLABE_EXPECT_METRIC(res, "POWER_AVG");
    const double df1 = ASTROLABE_EXPECT_METRIC(res, "DELTA_F1_AVG");
    const double cfo = ASTROLABE_EXPECT_METRIC(res, "FREQ_OFFSET");
    EXPECT_LT(std::abs(pwr - pow_dbm), 0.25);
    EXPECT_TRUE(df1 >= df1_lo && df1 <= df1_hi);
    EXPECT_LT(std::abs(cfo - cfo_hz), 4000.0);

    const auto wf_f2 = gen.generate({{"mode", mode}, {"payload", "10101010"}, {"len", "40"}, {"srate", srate}, {"idle_us", "80"}});
    ASSERT_TRUE(wf_f2.has_value());
    const auto res2 = demod.analyze(make_burst(*wf_f2, pow_dbm, -cfo_hz * 0.5), {{"mode", mode}});
    ASSERT_TRUE(res2 && res2->pass);
    const double df2 = ASTROLABE_EXPECT_METRIC(res2, "DELTA_F2_AVG");
    EXPECT_GE(df2, df2_min);
    EXPECT_GE(df2 / df1, 0.80);
}

TEST(BluetoothAndSigMfLoopbackTest, GfskBrAndBleLoopback) {
    auto bt = astrolabe::standards::create_bluetooth_module();
    auto gen = bt->create_waveform_generator();
    auto demod = bt->create_demodulator();
    verify_gfsk_f1_f2_mode(*gen, *demod, "br", "8e6", -5.0, 8500.0, 145e3, 172e3, 125e3);
    verify_gfsk_f1_f2_mode(*gen, *demod, "ble1m", "8e6", -12.0, 15000.0, 230e3, 270e3, 200e3);
    verify_gfsk_f1_f2_mode(*gen, *demod, "ble2m", "16e6", -8.0, 22000.0, 460e3, 540e3, 400e3);
}

TEST(BluetoothAndSigMfLoopbackTest, Edr2AndEdr3ViaScpiLoopback) {
    const astrolabe::test::ScopedTempPath tmp_guard("astrolabe_bt_edr_loopback");
    const auto& tmp = tmp_guard.path();
    std::error_code ec;
    std::filesystem::create_directories(tmp, ec);

    astrolabe::hal::VirtualHwImpairments imp;
    imp.rx_gain_error_db = 0.0;
    imp.lo_freq_error_ppm = 0.0;
    imp.noise_floor_dbm_hz = -155.0;
    auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-BT", imp);
    dev->set_tx_loopback(true);
    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>((tmp / "bt.db").string());
    EXPECT_TRUE(store->initialize().has_value());

    astrolabe::HostEngine engine(std::move(dev), store);
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_bluetooth_module()).has_value());
    EXPECT_TRUE(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter scpi(engine);
    EXPECT_EQ(scpi.execute_line("VSA:FREQ 2.441e9; :VSA:SRAT 8e6; :VSA:BW 8e6; :VSA:REFL 0; :VSA:TIME 0.0012"), std::nullopt);
    EXPECT_EQ(scpi.execute_line("VSG:FREQ 2.441005e9; :VSG:POW -10.0; :VSG:PLAY:COUN 100"), std::nullopt);

    const std::string wf_edr2 = (tmp / "edr2_prbs9").string();
    const auto saved = scpi.execute_line("VSG:WAVE:GEN? \"" + wf_edr2 + "\", BT, \"mode=edr2;payload=prbs9;len=120;srate=8e6;idle_us=100\"");
    EXPECT_TRUE(saved && saved->find(".sigmf-meta") != std::string::npos);
    (void)scpi.execute_line("VSG:WAVE:LOAD \"" + wf_edr2 + "\"; :VSG:PLAY:STAT ON; :BT:MODE EDR2; :BT:INIT");
    EXPECT_EQ(scpi.execute_line("SYST:ERR?")->rfind("0,", 0), 0u);

    const auto r2 = engine.last_result("BT");
    ASSERT_TRUE(r2 && r2->pass && !r2->constellation.empty());
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(r2, "DEVM_RMS_PCT") < 2.5 && ASTROLABE_EXPECT_METRIC(r2, "DEVM_PEAK_PCT") < 6.0);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(r2, "DEVM_99_PCT") < 5.0 && std::abs(ASTROLABE_EXPECT_METRIC(r2, "EDR_REL_POWER")) < 0.8);
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(r2, "OMEGA_TOTAL") - 5000.0), 1500.0);
    const auto cons_blk = scpi.execute_line("FETC:BT:TRAC:CONS?");
    EXPECT_TRUE(cons_blk && !cons_blk->empty() && (*cons_blk)[0] == '#');

    (void)scpi.execute_line("VSG:WAVE:GEN \"" + (tmp / "edr3_prbs9").string() +
                            "\", BT, \"mode=edr3;payload=prbs9;len=150;srate=8e6;idle_us=100\"; :VSG:PLAY:STAT ON; :BT:MODE EDR3; :BT:INIT");
    const auto r3 = engine.last_result("BT");
    ASSERT_TRUE(r3 && r3->pass);
    EXPECT_TRUE(ASTROLABE_EXPECT_METRIC(r3, "DEVM_RMS_PCT") < 2.5 && ASTROLABE_EXPECT_METRIC(r3, "DEVM_PEAK_PCT") < 6.0);
    EXPECT_LT(ASTROLABE_EXPECT_METRIC(r3, "DEVM_99_PCT"), 5.0);

    (void)scpi.execute_line("VSG:PLAY:STAT OFF");
}

void verify_sigmf_phase1_edge_regressions() {
    const astrolabe::test::ScopedTempPath tmp_guard("astrolabe_sigmf_phase1_reg");
    const auto& tmp = tmp_guard.path();
    std::error_code ec;
    std::filesystem::create_directories(tmp, ec);

    astrolabe::IdealBasebandWaveform wf;
    wf.standard_name = "TEST";
    wf.description = "trick \"core:sample_rate\": 999999 inside description";
    wf.sample_rate_hz = 8.0e6;
    wf.samples = {{1.0f, 0.0f}, {0.0f, 1.0f}};
    EXPECT_TRUE(astrolabe::waveform::SigMfCodec::save((tmp / "inj").string(), wf).has_value());
    const auto loaded = astrolabe::waveform::SigMfCodec::load((tmp / "inj").string());
    ASSERT_TRUE(loaded.has_value());
    EXPECT_LT(std::abs(loaded->sample_rate_hz - 8.0e6), 1.0);

    wf.samples[0] = {std::numeric_limits<float>::quiet_NaN(), 0.0f};
    EXPECT_FALSE(astrolabe::waveform::SigMfCodec::save((tmp / "nan").string(), wf).has_value());

    const auto trunc_raw = tmp / "trunc.cf32";
    std::ofstream(trunc_raw, std::ios::binary).write("12345", 5);
    EXPECT_FALSE(astrolabe::waveform::SigMfCodec::import_raw(trunc_raw.string(), 8e6).has_value());

    wf.samples = {{0.5f, -0.25f}, {-0.5f, 0.25f}};
    wf.description = std::string("ctrl_") + '\b' + '\f' + '\x01' + "_ok";
    EXPECT_TRUE(astrolabe::waveform::SigMfCodec::save((tmp / "ctrl").string(), wf).has_value());
    const auto ctrl_loaded = astrolabe::waveform::SigMfCodec::load((tmp / "ctrl").string());
    EXPECT_TRUE(ctrl_loaded && ctrl_loaded->description == wf.description);

    std::ofstream(tmp / "scale_ovf.sigmf-meta") << R"({"global":{"core:datatype":"ci16_le","core:sample_rate":8000000,"astrolabe:ci16_scale":1e38}})";
    const std::int16_t z16[2] = {1000, -1000};
    std::ofstream(tmp / "scale_ovf.sigmf-data", std::ios::binary).write(reinterpret_cast<const char*>(z16), sizeof(z16));
    EXPECT_FALSE(astrolabe::waveform::SigMfCodec::load((tmp / "scale_ovf").string()).has_value());

    std::ofstream(tmp / "trunc_json.sigmf-meta") << R"({"global":{"core:datatype":"cf32_le","core:sample_rate":8000000},)";
    const float zf[2] = {0.0f, 0.0f};
    std::ofstream(tmp / "trunc_json.sigmf-data", std::ios::binary).write(reinterpret_cast<const char*>(zf), sizeof(zf));
    EXPECT_FALSE(astrolabe::waveform::SigMfCodec::load((tmp / "trunc_json").string()).has_value());
}

TEST(BluetoothAndSigMfLoopbackTest, FractionalSrateCodedPhyAndLimits) {
    auto bt = astrolabe::standards::create_bluetooth_module();
    auto gen = bt->create_waveform_generator();
    auto demod = bt->create_demodulator();

    for (const char* fs_str : {"15.36e6", "30.72e6"}) {
        const auto wf_edr = gen->generate({{"mode", "edr3"}, {"payload", "prbs9"}, {"len", "250"}, {"whiten", "1"}, {"srate", fs_str}, {"idle_us", "60"}});
        ASSERT_TRUE(wf_edr.has_value());
        const auto res_edr = demod->analyze(make_burst(*wf_edr, -8.0, 4200.0), {{"mode", "edr3"}});
        EXPECT_TRUE(res_edr && res_edr->pass && ASTROLABE_EXPECT_METRIC(res_edr, "DEVM_RMS_PCT") < 4.0);

        const auto wf_ble = gen->generate({{"mode", "ble2m"}, {"payload", "11110000"}, {"len", "180"}, {"whiten", "1"}, {"srate", fs_str}, {"idle_us", "60"}});
        ASSERT_TRUE(wf_ble.has_value());
        const auto res_ble = demod->analyze(make_burst(*wf_ble, -10.0, -6000.0), {{"mode", "ble2m"}});
        EXPECT_TRUE(res_ble && res_ble->pass);
    }

    for (const auto& [mstr, s_val] : std::vector<std::pair<std::string, double>>{{"ble_coded_s2", 2.0}, {"ble_coded_s8", 8.0}}) {
        const auto wf_c = gen->generate({{"mode", mstr}, {"payload", "prbs9"}, {"len", "32"}, {"whiten", "1"}, {"srate", "8e6"}, {"idle_us", "80"}});
        ASSERT_TRUE(wf_c.has_value());
        const auto res_c = demod->analyze(make_burst(*wf_c, -9.0, 11000.0), {{"mode", mstr}});
        ASSERT_TRUE(res_c && res_c->pass);
        EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(res_c, "CODING_SCHEME") - s_val), 1e-6);
        EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(res_c, "FREQ_OFFSET") - 11000.0), 3500.0);
    }

    const auto wf_uncoded = gen->generate({{"mode", "ble1m"}, {"payload", "prbs9"}, {"len", "37"}, {"srate", "8e6"}});
    ASSERT_TRUE(wf_uncoded.has_value());
    const auto res_uncoded = demod->analyze(make_burst(*wf_uncoded, -9.0, 2000.0), {{"mode", "ble_coded_s8"}});
    EXPECT_TRUE(res_uncoded && ASTROLABE_EXPECT_METRIC(res_uncoded, "CODING_SCHEME") == 0.0 && !res_uncoded->pass);

    const auto wf_s2 = gen->generate({{"mode", "ble_coded_s2"}, {"payload", "prbs9"}, {"len", "24"}, {"srate", "8e6"}});
    ASSERT_TRUE(wf_s2.has_value());
    const auto res_mismatch = demod->analyze(make_burst(*wf_s2, -9.0, 2000.0), {{"mode", "ble_coded_s8"}});
    EXPECT_TRUE(res_mismatch && std::abs(ASTROLABE_EXPECT_METRIC(res_mismatch, "CODING_SCHEME") - 2.0) < 1e-6 && !res_mismatch->pass);

    const auto res_bad = demod->analyze(make_burst(*wf_uncoded, -10.0, 220000.0), {{"mode", "ble1m"}});
    EXPECT_TRUE(res_bad && !res_bad->pass);
    EXPECT_FALSE(gen->generate({{"mode", "ble1m"}, {"len", "300"}}).has_value());

    verify_sigmf_phase1_edge_regressions();

    astrolabe::CalibratedIqBurst nan_burst;
    nan_burst.meta = {.sample_rate_hz = 8e6, .num_channels = 1, .samples_per_channel = 512};
    nan_burst.samples.assign(512, {0.1f, 0.0f});
    nan_burst.samples[100] = {std::numeric_limits<float>::quiet_NaN(), 0.0f};
    EXPECT_FALSE(demod->analyze(nan_burst, {{"mode", "ble1m"}}).has_value());
    nan_burst.samples.assign(512, {0.0f, 0.0f});
    EXPECT_FALSE(demod->analyze(nan_burst, {{"mode", "ble1m"}}).has_value());
}

TEST(BluetoothAndSigMfLoopbackTest, ClassicDh3AliasesShort3Dh1AndCodedS8Floor) {
    auto bt = astrolabe::standards::create_bluetooth_module();
    auto gen = bt->create_waveform_generator();
    auto demod = bt->create_demodulator();

    for (const auto& [mode_s, len_s] : std::vector<std::pair<std::string, std::string>>{
             {"DH3", "100"}, {"2-DH3", "200"}, {"3-DH3", "200"}, {"3-DH1", "2"}}) {
        const auto wf = gen->generate({{"mode", mode_s}, {"payload", "prbs9"}, {"len", len_s},
                                       {"srate", "8e6"}, {"idle_us", "60"}});
        ASSERT_TRUE(wf.has_value()) << mode_s;
        const auto res = demod->analyze(make_burst(*wf, -10.0, 3500.0), {{"mode", mode_s}});
        ASSERT_TRUE(res.has_value()) << mode_s;
        EXPECT_TRUE(res->pass) << mode_s;
    }

    const auto wf_s8 = gen->generate({{"mode", "BLE_CODED_S8"}, {"payload", "prbs9"}, {"len", "32"},
                                      {"whiten", "1"}, {"srate", "8e6"}, {"idle_us", "60"}});
    ASSERT_TRUE(wf_s8.has_value());
    const auto res_s8 = demod->analyze(make_burst(*wf_s8, -9.0, 6000.0), {{"mode", "BLE_CODED_S8"}});
    ASSERT_TRUE(res_s8 && res_s8->pass);
    EXPECT_GE(ASTROLABE_EXPECT_METRIC(res_s8, "DELTA_F2_PASS_PCT"), 99.9);

    // BT EDR ACP_ADJ0 must catch a narrowband -10 dBc spur inside [+1.0, +1.5] MHz
    // using peak 100 kHz sliding window against in-band 100 kHz peak (Vol 2 Part A §3.2.2.1).
    const auto wf_e2 = gen->generate({{"mode", "edr2"}, {"payload", "prbs9"}, {"len", "120"},
                                      {"srate", "16e6"}, {"idle_us", "60"}});
    ASSERT_TRUE(wf_e2.has_value());
    auto b_spur = make_burst(*wf_e2, -10.0, 0.0);
    const float spur_amp = static_cast<float>(std::pow(10.0, -20.0 / 20.0)); // -10 dBc CW spur -> exceeds -26 dBc limit
    const double w_spur = 2.0 * std::numbers::pi * 1.25e6 / b_spur.meta.sample_rate_hz;
    for (std::size_t n = 0; n < b_spur.samples.size(); ++n) {
        b_spur.samples[n] += astrolabe::ComplexF(
            static_cast<float>(std::cos(w_spur * n)) * spur_amp,
            static_cast<float>(std::sin(w_spur * n)) * spur_amp);
    }
    const auto res_spur = demod->analyze(b_spur, {{"mode", "edr2"}});
    ASSERT_TRUE(res_spur.has_value());
    EXPECT_FALSE(res_spur->pass);
    EXPECT_GT(ASTROLABE_EXPECT_METRIC(res_spur, "ACP_ADJ0"), -26.0);
}

} // namespace

