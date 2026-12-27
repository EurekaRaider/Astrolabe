#include "../test_utils.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/core/async_logger.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>

#include <cmath>
#include <filesystem>

namespace {

void verify_hotcal_dynamic_range_guardrails(astrolabe::hal::VirtualRfDevice* dev_raw,
                                            astrolabe::scpi::ScpiRouter& scpi) {
    dev_raw->set_virtual_dut_tones({astrolabe::hal::VirtualRfTone{5.18000125e9, 15.0, 0.0}});
    (void)scpi.execute_line("GPRF:INIT");
    const auto err_overload = scpi.execute_line("SYST:ERR?");
    EXPECT_TRUE(err_overload.has_value() && err_overload->find("-222") != std::string::npos &&
                err_overload->find("overload") != std::string::npos);

    dev_raw->set_virtual_dut_tones({astrolabe::hal::VirtualRfTone{5.18000125e9, -98.0, 0.0}});
    (void)scpi.execute_line("GPRF:INIT");
    const auto err_underload = scpi.execute_line("SYST:ERR?");
    EXPECT_TRUE(err_underload.has_value() && err_underload->find("-222") != std::string::npos &&
                err_underload->find("underload") != std::string::npos);

    dev_raw->set_virtual_dut_tones({astrolabe::hal::VirtualRfTone{5.18000125e9, -10.0, 0.0}});
    (void)scpi.execute_line("GPRF:INIT req_evm_db=-55.0");
    const auto err_evm = scpi.execute_line("SYST:ERR?");
    EXPECT_TRUE(err_evm.has_value() && err_evm->find("-222") != std::string::npos &&
                err_evm->find("EVM") != std::string::npos);
}

TEST(GprfAndHotCalLoopbackTest, ZeroRestartHotCalibration) {
    const astrolabe::test::ScopedTempPath db_guard("astrolabe_loopback_cal.db");
    const auto& db_path = db_guard.path();

    astrolabe::hal::VirtualHwImpairments imp;
    imp.rx_gain_error_db = -3.25;
    imp.lo_freq_error_ppm = 2.0;
    imp.rx_dc_offset = astrolabe::ComplexF(0.02f, -0.015f);
    imp.rx_iq_gain_imbal = 0.03;
    imp.rx_iq_phase_imbal_rad = 0.02;
    imp.noise_floor_dbm_hz = -165.0;

    auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-CAL", imp);
    dev->set_virtual_dut_tones({astrolabe::hal::VirtualRfTone{5.18000125e9, -10.0, 0.4}});
    auto* dev_raw = dev.get();

    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path.string());
    EXPECT_TRUE(store->initialize().has_value());
    astrolabe::HostEngine engine(std::move(dev), store);
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    EXPECT_TRUE(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter scpi(engine);
    EXPECT_EQ(scpi.execute_line("VSA:FREQ 5.18e9; :VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL 0; :VSA:TIME 0.002"), std::nullopt);

    (void)scpi.execute_line("GPRF:INIT");
    EXPECT_GT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-10.0)), 2.5);
    EXPECT_GT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "FREQ_ERROR") - 1250.0), 9000.0);

    (void)scpi.execute_line("CAL:VSA:OFFS 5.18e9,30.0,3.25; :CAL:FREQ:PPM 2.0; :CAL:IQDC 0.02,-0.015,0.02,0.03");
    EXPECT_EQ(scpi.execute_line("CAL:COMM?"), std::optional<std::string>("1"));
    EXPECT_EQ(dev_raw->active_calibration_version(), 1);

    (void)scpi.execute_line("GPRF:INIT");
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-10.0)), 0.05);
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "FREQ_ERROR") - 1250.0), 0.25);

    (void)scpi.execute_line("ROUT:PORT1:LOSS:ADD 5.18e9,2.5; :GPRF:INIT");
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-7.5)), 0.05);

    verify_hotcal_dynamic_range_guardrails(dev_raw, scpi);
}

TEST(GprfAndHotCalLoopbackTest, B200SegmentedSpectrumStitching) {
    const astrolabe::test::ScopedTempPath db_guard("astrolabe_b200_stitch.db");
    const auto& db_path = db_guard.path();

    astrolabe::hal::VirtualHwImpairments clean_imp;
    clean_imp.rx_gain_error_db = 0.0;
    clean_imp.lo_freq_error_ppm = 0.0;
    clean_imp.noise_floor_dbm_hz = -165.0;
    clean_imp.simulate_edge_rolloff = true;

    auto b200 = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::B200, "SIM-B200-STITCH", clean_imp);
    b200->set_virtual_dut_tones({
        astrolabe::hal::VirtualRfTone{5.180e9, -12.0, 0.1},
        astrolabe::hal::VirtualRfTone{5.240e9, -18.0, 0.7},
    });

    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path.string());
    EXPECT_TRUE(store->initialize().has_value());
    astrolabe::HostEngine engine(std::move(b200), store);
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    EXPECT_TRUE(engine.initialize().has_value());

    auto cfg = engine.vsa_config();
    cfg.center_freq_hz = 5.210e9;
    cfg.bandwidth_hz = 80e6;
    cfg.sample_rate_hz = 50e6;
    cfg.ref_level_dbm = -10.0;
    cfg.capture_time_s = 0.001;
    cfg.stitch_mode = astrolabe::StitchMode::Off;
    engine.set_vsa_config(cfg);
    EXPECT_FALSE(engine.capture_stitched_spectrum(5.210e9, 80e6, 100e3).has_value());

    cfg.stitch_mode = astrolabe::StitchMode::Auto;
    engine.set_vsa_config(cfg);
    const auto spec_res = engine.capture_stitched_spectrum(5.210e9, 80e6, 100e3);
    ASSERT_TRUE(spec_res.has_value());
    EXPECT_EQ(spec_res->stitched_segments, 2u);

    auto peak_near = [&](double target_hz) -> float {
        float best = -200.0f;
        for (std::size_t i = 0; i < spec_res->power_dbm.size(); ++i) {
            const double f = spec_res->start_freq_hz + (static_cast<double>(i) + 0.5) * spec_res->bin_spacing_hz;
            if (std::abs(f - target_hz) <= 300e3) best = std::max(best, spec_res->power_dbm[i]);
        }
        return best;
    };
    EXPECT_LT(std::abs(peak_near(5.180e9) - (-12.0f)), 1.0f);
    EXPECT_LT(std::abs(peak_near(5.240e9) - (-18.0f)), 1.0f);
}

TEST(GprfAndHotCalLoopbackTest, ScpiLogControl) {
    namespace fs = std::filesystem;
    const astrolabe::test::ScopedTempPath db_guard("astrolabe_log_test.db");
    const astrolabe::test::ScopedTempPath log_guard("astrolabe_scpi_logs");
    const auto& db_path = db_guard.path();
    const auto& log_dir = log_guard.path();

    auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-LOG");
    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path.string());
    EXPECT_TRUE(store->initialize().has_value());
    astrolabe::HostEngine engine(std::move(dev), store);
    EXPECT_TRUE(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter scpi(engine);
    EXPECT_EQ(scpi.execute_line("SYST:LOG:STAT?"), std::optional<std::string>{"0"});
    (void)scpi.execute_line("SYST:LOG:DIR \"" + log_dir.string() + "\"; :SYST:LOG:STAT ON");
    EXPECT_EQ(scpi.execute_line("SYST:LOG:STAT?"), std::optional<std::string>{"1"});
    (void)scpi.execute_line("*IDN?");
    astrolabe::AsyncLogger::global().flush();
    const auto st = astrolabe::AsyncLogger::global().stats();
    EXPECT_GE(st.written_count, 2u);
    EXPECT_TRUE(!st.active_file.empty() && fs::exists(st.active_file));

    (void)scpi.execute_line("SYST:LOG:STAT OFF");
    EXPECT_EQ(scpi.execute_line("SYST:LOG:STAT?"), std::optional<std::string>{"0"});
}

void verify_rx_batch_loss_and_fixtures(astrolabe::HostEngine& engine,
                                       astrolabe::scpi::ScpiRouter& scpi) {
    EXPECT_EQ(scpi.execute_line("ROUT:FIXT?"), std::optional<std::string>{"DEFAULT"});
    (void)scpi.execute_line("ROUT:PORT1:LOSS:TABL 2.4e9,1.0,5.0e9,2.0,6.0e9,4.0");
    const auto tbl = scpi.execute_line("ROUT:PORT1:LOSS:TABL?");
    EXPECT_TRUE(tbl.has_value() && tbl->find("2400000000.00,1.0000") != std::string::npos &&
                tbl->find("6000000000.00,4.0000") != std::string::npos);
    EXPECT_LT(std::abs(std::stod(*scpi.execute_line("ROUT:PORT1:LOSS? 5.5e9")) - 3.0), 1e-3);

    (void)scpi.execute_line("ROUT:PORT1:LOSS:ADD 5.18e9,2.5,7.0e9,5.5");
    EXPECT_LT(std::abs(std::stod(*scpi.execute_line("ROUT:PORT1:LOSS? 5.18e9")) - 2.5), 1e-3);
    EXPECT_LT(std::abs(std::stod(*scpi.execute_line("ROUT:PORT1:LOSS? 7.0e9")) - 5.5), 1e-3);

    (void)scpi.execute_line("ROUT:FIXT JIG_A; :ROUT:PORT1:LOSS:TABL 5.18e9,2.0");
    (void)scpi.execute_line("ROUT:FIXT JIG_B; :ROUT:PORT1:LOSS:TABL 5.18e9,6.0");
    const auto flist = scpi.execute_line("ROUT:FIXT:LIST?");
    EXPECT_TRUE(flist.has_value() && flist->find("JIG_A") != std::string::npos && flist->find("JIG_B") != std::string::npos);

    (void)scpi.execute_line("GPRF:INIT");
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-4.0)), 0.05);

    (void)scpi.execute_line("ROUT:FIXT JIG_A; :GPRF:INIT");
    EXPECT_NE(scpi.execute_line("CAL:STAT?")->find("fixture=JIG_A"), std::string::npos);
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-8.0)), 0.05);

    (void)scpi.execute_line("GPRF:INIT loss_db=5.5");
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-4.5)), 0.05);
    (void)scpi.execute_line("GPRF:INIT");
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-8.0)), 0.05);

    (void)scpi.execute_line("VSA:LOSS 4.25; :GPRF:INIT");
    EXPECT_EQ(scpi.execute_line("VSA:LOSS:EFF?"), std::optional<std::string>{"4.2500"});
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-5.75)), 0.05);
    (void)scpi.execute_line("GPRF:INIT loss_db=AUTO");
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-8.0)), 0.05);
    (void)scpi.execute_line("VSA:LOSS AUTO; :GPRF:INIT loss_db=25.0");
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - 15.0), 0.05);
    EXPECT_EQ(scpi.execute_line("SYST:ERR?")->rfind("0,", 0), 0u);
    (void)scpi.execute_line("GPRF:INIT loss_db=not_a_number");
    EXPECT_NE(scpi.execute_line("SYST:ERR?")->rfind("0,", 0), 0u);
}

void verify_vsg_directional_loss_and_overrides(astrolabe::HostEngine& engine,
                                               astrolabe::hal::VirtualRfDevice* dev_raw,
                                               astrolabe::scpi::ScpiRouter& scpi) {
    dev_raw->set_tx_loopback(true);
    (void)scpi.execute_line("ROUT:FIXT VSG_FIX; :ROUT:VSG1:LOSS:TABL 2.4e9,1.0,5.18e9,3.5");
    (void)scpi.execute_line("VSG:FREQ 5.18e9; :VSG:POW -20.0");
    EXPECT_EQ(scpi.execute_line("VSG:LOSS?"), std::optional<std::string>{"AUTO"});
    EXPECT_EQ(scpi.execute_line("VSG:LOSS:EFF?"), std::optional<std::string>{"3.5000"});
    EXPECT_EQ(scpi.execute_line("VSA:LOSS:EFF?"), std::optional<std::string>{"0.0000"});

    for (const char* legacy : {
             "ROUT:TX1:LOSS:TABL 5.18e9,1.0", "ROUT:RX1:LOSS:TABL 5.18e9,1.0",
             "CAL:RX:OFFS 5.18e9,30.0,1.0", "CAL:TX:POIN 5.18e9,50.0,-10.0,-11.0"}) {
        (void)scpi.execute_line(legacy);
        EXPECT_NE(scpi.execute_line("SYST:ERR?")->find("-113"), std::string::npos);
    }

    (void)scpi.execute_line("VSG:PLAY:STAT ON,GPRF; :GPRF:INIT");
    EXPECT_LT(std::abs(dev_raw->effective_tx_power_dbm(0) - (-16.5)), 1e-4);
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-16.5)), 0.05);

    (void)scpi.execute_line("VSG:LOSS 6.0; :VSG:PLAY:STAT ON,GPRF; :GPRF:INIT");
    EXPECT_EQ(scpi.execute_line("VSG:LOSS:EFF?"), std::optional<std::string>{"6.0000"});
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-14.0)), 0.05);

    (void)scpi.execute_line("VSG:PLAY:STAT ON,GPRF,vsg_loss_db=1.5; :GPRF:INIT");
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-18.5)), 0.05);
    EXPECT_EQ(scpi.execute_line("VSG:LOSS?"), std::optional<std::string>{"6.0000"});

    (void)scpi.execute_line("VSG:LOSS AUTO; :ROUT:VSG1:LOSS:CLE; :ROUT:PORT1:LOSS:TABL 5.18e9,2.2");
    EXPECT_EQ(scpi.execute_line("VSG:LOSS:EFF?"), std::optional<std::string>{"2.2000"});
    (void)scpi.execute_line("VSG:PLAY:STAT OFF; :ROUT:PORT1:LOSS:CLE; :ROUT:FIXT JIG_A");
    EXPECT_LT(std::abs(std::stod(*scpi.execute_line("ROUT:PORT1:LOSS? 5.18e9")) - 2.0), 1e-3);
    (void)scpi.execute_line("ROUT:FIXT JIG_B");
}

TEST(GprfAndHotCalLoopbackTest, BatchLossMultiFixtureAndOverrides) {
    const astrolabe::test::ScopedTempPath db_guard("astrolabe_loss_features.db");
    const auto& db_path = db_guard.path();

    astrolabe::hal::VirtualHwImpairments clean_imp;
    clean_imp.rx_gain_error_db = 0.0;
    clean_imp.lo_freq_error_ppm = 0.0;
    clean_imp.noise_floor_dbm_hz = -165.0;
    {
        auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
            astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-LOSS", clean_imp);
        dev->set_virtual_dut_tones({astrolabe::hal::VirtualRfTone{5.180001e9, -10.0, 0.2}});
        auto* dev_raw = dev.get();
        auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path.string());
        EXPECT_TRUE(store->initialize().has_value());
        astrolabe::HostEngine engine(std::move(dev), store);
        EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
        EXPECT_TRUE(engine.initialize().has_value());
        astrolabe::scpi::ScpiRouter scpi(engine);
        (void)scpi.execute_line("VSA:FREQ 5.18e9; :VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL 0; :VSA:TIME 0.001");
        verify_rx_batch_loss_and_fixtures(engine, scpi);
        verify_vsg_directional_loss_and_overrides(engine, dev_raw, scpi);
    }
    {
        auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
            astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-LOSS", clean_imp);
        auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path.string());
        EXPECT_TRUE(store->initialize().has_value());
        astrolabe::HostEngine engine(std::move(dev), store);
        EXPECT_TRUE(engine.initialize().has_value());
        EXPECT_EQ(engine.active_fixture(), "JIG_B");
        EXPECT_LT(std::abs(engine.device().lookup_port_fixture_loss_db(5.18e9, "PORT1") - 6.0), 1e-3);
    }
}

TEST(GprfAndHotCalLoopbackTest, DualToneUnitRmsContract) {
    auto mod = astrolabe::standards::create_gprf_module();
    auto gen = mod->create_waveform_generator();
    ASSERT_NE(gen, nullptr);

    const auto wf = gen->generate({
        {"mode", "dual"}, {"offset_hz", "500000"}, {"offset2_hz", "1500000"},
        {"srate", "20e6"}, {"duration_s", "0.0005"},
    });
    ASSERT_TRUE(wf.has_value());
    double sum_sq = 0.0, max_sq = 0.0;
    for (const auto& s : wf->samples) {
        const double p = static_cast<double>(s.real()) * s.real() + static_cast<double>(s.imag()) * s.imag();
        sum_sq += p;
        if (p > max_sq) max_sq = p;
    }
    const double mean_sq = sum_sq / static_cast<double>(wf->samples.size());
    EXPECT_LT(std::abs(std::sqrt(mean_sq) - 1.0), 1e-3);
    EXPECT_LT(std::abs(wf->papr_db - 3.0103), 0.05);
    EXPECT_LT(std::abs(10.0 * std::log10(max_sq / mean_sq) - 3.0103), 0.05);

    const auto wf_same = gen->generate({
        {"mode", "dual"}, {"offset_hz", "500000"}, {"offset2_hz", "500000"},
        {"srate", "20e6"}, {"duration_s", "0.0005"},
    });
    ASSERT_TRUE(wf_same.has_value());
    double same_sq = 0.0;
    for (const auto& s : wf_same->samples) {
        same_sq += static_cast<double>(s.real()) * s.real() + static_cast<double>(s.imag()) * s.imag();
    }
    EXPECT_LT(std::abs(std::sqrt(same_sq / static_cast<double>(wf_same->samples.size())) - 1.0), 1e-4);
    EXPECT_LT(std::abs(wf_same->papr_db), 0.05);
}

TEST(GprfAndHotCalLoopbackTest, GprfGatedChanBwAndVirtualRateGuard) {
    auto mod = astrolabe::standards::create_gprf_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();
    ASSERT_NE(gen, nullptr);
    ASSERT_NE(demod, nullptr);

    // GPRF gated mode must validate chan_bw_hz upfront even if burst fails gate threshold.
    astrolabe::CalibratedIqBurst quiet;
    quiet.meta = {.center_freq_hz = 2.4e9, .sample_rate_hz = 10e6, .num_channels = 1, .samples_per_channel = 1024};
    quiet.samples.assign(1024, {1e-5f, 0.0f});
    EXPECT_FALSE(demod->analyze(quiet, {{"mode", "gated"}, {"gate_dbm", "0"}, {"chan_bw_hz", "50e6"}}).has_value());

    // VirtualRfDevice rejects tiny RX sample_rate_hz (< 1 kHz) and survives extreme TX/RX rate ratio.
    const auto wf = gen->generate({{"mode", "cw"}, {"offset_hz", "500000"}, {"srate", "20e6"}, {"duration_s", "0.0005"}});
    ASSERT_TRUE(wf.has_value());
    astrolabe::hal::VirtualRfDevice vdev(astrolabe::hal::VirtualUsrpProfile::B200, "SIM-RATE-GUARD");
    vdev.set_tx_loopback(true);
    astrolabe::VsgConfig tcfg;
    tcfg.center_freq_hz = 2.4e9;
    tcfg.power_dbm = -15.0;
    ASSERT_TRUE(vdev.start_tx_waveform(*wf, tcfg).has_value());
    astrolabe::VsaConfig bad_vsa;
    bad_vsa.center_freq_hz = 2.4e9;
    bad_vsa.sample_rate_hz = 100.0;
    bad_vsa.bandwidth_hz = 100.0;
    EXPECT_FALSE(vdev.capture_calibrated_burst(bad_vsa).has_value());
    astrolabe::VsaConfig min_vsa;
    min_vsa.center_freq_hz = 2.4e9;
    min_vsa.sample_rate_hz = 1000.0;
    min_vsa.bandwidth_hz = 1000.0;
    min_vsa.capture_time_s = 0.01;
    EXPECT_TRUE(vdev.capture_calibrated_burst(min_vsa).has_value());
    EXPECT_TRUE(vdev.stop_tx().has_value());
}

} // namespace
