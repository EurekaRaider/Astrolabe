#include "../test_utils.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>

#include <cmath>
#include <filesystem>

namespace {

void verify_autocal_no_double_stacking(astrolabe::hal::VirtualRfDevice* dev_raw,
                                       astrolabe::scpi::ScpiRouter& scpi) {
    (void)scpi.execute_line("CAL:VSA:LOSS 10.0");
    EXPECT_EQ(scpi.execute_line("CAL:VSA:LOSS?"), std::optional<std::string>{"10.0000"});
    const auto vsa_meas2 = scpi.execute_line("CAL:VSA:MEAS? 0.0");
    ASSERT_TRUE(vsa_meas2.has_value());
    EXPECT_LT(std::abs(std::stod(vsa_meas2->substr(0, vsa_meas2->find(','))) - 3.25), 0.05);

    (void)scpi.execute_line("CAL:VSG:CW ON");
    const double raw_tx_port_dbm2 = dev_raw->effective_tx_power_dbm(0);
    EXPECT_LT(std::abs(raw_tx_port_dbm2 - (-11.75)), 1e-4);
    const auto vsg_meas2 = scpi.execute_line("CAL:VSG:MEAS? " + std::to_string(raw_tx_port_dbm2 - 12.5) + ",12.5");
    ASSERT_TRUE(vsg_meas2.has_value());
    EXPECT_LT(std::abs(std::stod(vsg_meas2->substr(0, vsg_meas2->find(','))) - 1.75), 1e-3);
    (void)scpi.execute_line("CAL:VSG:CW OFF; :CAL:VSA:LOSS AUTO");
    EXPECT_EQ(scpi.execute_line("CAL:COMM?"), std::optional<std::string>{"2"});
}

TEST(GprfAndHotCalLoopbackTest, HostDrivenAutoCalibration) {
    namespace fs = std::filesystem;
    const auto db_path = astrolabe::test::unique_temp_path("astrolabe_host_autocal.db");
    std::error_code ec;
    fs::remove(db_path, ec);

    astrolabe::hal::VirtualHwImpairments imp;
    imp.rx_gain_error_db = -3.25;
    imp.tx_gain_error_db = -1.75;
    imp.lo_freq_error_ppm = 2.5;
    imp.noise_floor_dbm_hz = -165.0;

    auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-AUTOCAL", imp);
    constexpr double kSgPowerDbm = 0.0, kVsaCableLossDb = 10.0, kVsgCableLossDb = 12.5;
    dev->set_virtual_dut_tones({astrolabe::hal::VirtualRfTone{5.180001e9, kSgPowerDbm - kVsaCableLossDb, 0.2}});
    auto* dev_raw = dev.get();

    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path.string());
    EXPECT_TRUE(store->initialize().has_value());
    astrolabe::HostEngine engine(std::move(dev), store);
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    EXPECT_TRUE(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter scpi(engine);
    (void)scpi.execute_line("VSA:FREQ 5.18e9; :VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL 0; :VSA:TIME 0.002; :VSG:FREQ 5.18e9; :VSG:POW -10.0");
    (void)scpi.execute_line("ROUT:FIXT CAL_BENCH; :ROUT:VSA1:LOSS:TABL 5.18e9,10.0; :ROUT:VSG1:LOSS:TABL 5.18e9,12.5; :CAL:CLE");
    EXPECT_EQ(scpi.execute_line("CAL:VSA:LOSS:EFF?"), std::optional<std::string>{"10.0000"});
    EXPECT_EQ(scpi.execute_line("CAL:VSG:LOSS:EFF?"), std::optional<std::string>{"12.5000"});

    const auto vsa_meas = scpi.execute_line("CAL:VSA:MEAS? 0.0");
    ASSERT_TRUE(vsa_meas.has_value());
    EXPECT_LT(std::abs(std::stod(vsa_meas->substr(0, vsa_meas->find(','))) - 3.25), 0.05);
    const auto freq_meas = scpi.execute_line("CAL:FREQ:MEAS? 1000.0");
    ASSERT_TRUE(freq_meas.has_value());
    EXPECT_LT(std::abs(std::stod(freq_meas->substr(0, freq_meas->find(','))) - 2.5), 0.01);

    (void)scpi.execute_line("CAL:VSG:CW ON");
    const double raw_tx_port_dbm = dev_raw->effective_tx_power_dbm(0);
    EXPECT_LT(std::abs(raw_tx_port_dbm - (-11.75)), 1e-4);
    const auto vsg_meas = scpi.execute_line("CAL:VSG:MEAS? " + std::to_string(raw_tx_port_dbm - kVsgCableLossDb));
    ASSERT_TRUE(vsg_meas.has_value());
    EXPECT_LT(std::abs(std::stod(vsg_meas->substr(0, vsg_meas->find(','))) - 1.75), 1e-3);
    (void)scpi.execute_line("CAL:VSG:CW OFF");

    EXPECT_EQ(scpi.execute_line("CAL:COMM?"), std::optional<std::string>{"1"});
    (void)scpi.execute_line("GPRF:INIT");
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - kSgPowerDbm), 0.05);
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "FREQ_ERROR") - 1000.0), 0.5);

    (void)scpi.execute_line("VSG:PLAY:STAT ON,GPRF");
    EXPECT_LT(std::abs((dev_raw->effective_tx_power_dbm(0) - kVsgCableLossDb) - (-10.0)), 1e-3);
    (void)scpi.execute_line("VSG:PLAY:STAT OFF");

    verify_autocal_no_double_stacking(dev_raw, scpi);
    fs::remove(db_path, ec);
}

void verify_triggers_and_finite_vsg_autostop(astrolabe::hal::VirtualRfDevice* dev_raw,
                                             astrolabe::scpi::ScpiRouter& scpi) {
    (void)scpi.execute_line("VSA:CAPT:COUN 1; :VSA:TRIG:SOUR RF_BURST; :VSA:TRIG:LEV -25.0");
    EXPECT_EQ(scpi.execute_line("VSA:TRIG:SOUR?"), std::optional<std::string>{"RF_BURST"});
    (void)scpi.execute_line("GPRF:INIT");
    EXPECT_EQ(scpi.execute_line("SYST:ERR?")->rfind("0,", 0), 0u);

    (void)scpi.execute_line("VSA:TRIG:LEV 5.0; :GPRF:INIT");
    EXPECT_NE(scpi.execute_line("SYST:ERR?")->find("trigger timeout"), std::string::npos);

    (void)scpi.execute_line("VSA:TRIG:SOUR EXT; :GPRF:INIT");
    EXPECT_EQ(scpi.execute_line("VSA:TRIG:SOUR?"), std::optional<std::string>{"EXTERNAL"});
    EXPECT_NE(scpi.execute_line("SYST:ERR?")->find("EXTERNAL"), std::string::npos);
    (void)scpi.execute_line("VSA:TRIG:SOUR IMM");

    (void)scpi.execute_line("VSG:PLAY:COUN 1; :VSG:PLAY:STAT ON,GPRF,\"duration_s=0.0002\"");
    (void)scpi.execute_line("VSA:TIME 0.001; :GPRF:INIT");
    EXPECT_FALSE(dev_raw->is_tx_active());

    dev_raw->set_tx_loopback(false);
    (void)scpi.execute_line("VSG:PLAY:COUN 2; :VSG:PLAY:STAT ON,GPRF,\"duration_s=0.002\"");
    EXPECT_TRUE(dev_raw->is_tx_active());
    EXPECT_TRUE(astrolabe::test::wait_until([&]() { return !dev_raw->is_tx_active(); }, 500, 2));
    EXPECT_EQ(scpi.execute_line("VSG:PLAY:STAT?"), std::optional<std::string>{"0"});
    dev_raw->set_tx_loopback(true);
}

void verify_txiqdc_predistortion(astrolabe::HostEngine& engine,
                                 astrolabe::hal::VirtualRfDevice* dev_raw,
                                 astrolabe::scpi::ScpiRouter& scpi,
                                 const astrolabe::hal::VirtualHwImpairments& restore_imp) {
    astrolabe::hal::VirtualHwImpairments tx_imp{};
    tx_imp.rx_gain_error_db = 0.0;
    tx_imp.lo_freq_error_ppm = 0.0;
    tx_imp.noise_floor_dbm_hz = -170.0;
    tx_imp.tx_dc_offset = astrolabe::ComplexF(0.25f, -0.18f);
    tx_imp.tx_iq_gain_imbal = 0.12;
    tx_imp.tx_iq_phase_imbal_rad = 0.10;
    dev_raw->set_impairments(tx_imp);

    (void)scpi.execute_line("CAL:CLE; :CAL:COMM");
    (void)scpi.execute_line("VSA:CHAN 1; :VSA:FREQ 5.18e9; :VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL 0; :VSA:TIME 0.002");
    (void)scpi.execute_line("VSG:CHAN 1; :VSG:FREQ 5.18e9; :VSG:POW -10.0; :VSG:PLAY:COUN 0; :VSG:PLAY:STAT ON,GPRF,\"offset_hz=1.5e6\"");

    auto bin_peak = [](const astrolabe::SpectrumTrace& tr, double target_hz) {
        float best = -200.0f;
        for (std::size_t i = 0; i < tr.power_dbm.size(); ++i) {
            const double f = tr.start_freq_hz + (static_cast<double>(i) + 0.5) * tr.bin_spacing_hz;
            if (std::abs(f - target_hz) <= 150e3) best = std::max(best, tr.power_dbm[i]);
        }
        return best;
    };

    const auto pre_sp = engine.capture_stitched_spectrum(5.18e9, 8e6, 50e3);
    ASSERT_TRUE(pre_sp.has_value());
    const float pre_dc = bin_peak(*pre_sp, 5.1800e9), pre_img = bin_peak(*pre_sp, 5.1785e9);
    EXPECT_GT(pre_dc, -25.0f);
    EXPECT_GT(pre_img, -35.0f);

    (void)scpi.execute_line("CAL:TXIQDC 0.25,-0.18,0.10,0.12,1; :CAL:COMM; :GPRF:INIT");
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-10.0)), 0.1);
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "FREQ_ERROR") - 1.5e6), 1.0);
    const auto post_sp = engine.capture_stitched_spectrum(5.18e9, 8e6, 50e3);
    ASSERT_TRUE(post_sp.has_value());
    EXPECT_LT(std::abs(bin_peak(*post_sp, 5.1815e9) - (-10.0f)), 2.0f);
    EXPECT_LT(bin_peak(*post_sp, 5.1800e9), pre_dc - 35.0f);
    EXPECT_LT(bin_peak(*post_sp, 5.1785e9), pre_img - 35.0f);
    (void)scpi.execute_line("VSG:PLAY:STAT OFF; :VSA:CHAN 0; :VSG:CHAN 0");
    dev_raw->set_impairments(restore_imp);
}

TEST(GprfAndHotCalLoopbackTest, IncrementalCalPersistenceAndTriggers) {
    namespace fs = std::filesystem;
    const auto db_path = astrolabe::test::unique_temp_path("astrolabe_inc_cal_trig.db");
    std::error_code ec;
    fs::remove(db_path, ec);

    astrolabe::hal::VirtualHwImpairments imp;
    imp.rx_gain_error_db = -2.5;
    imp.tx_gain_error_db = -1.5;
    imp.noise_floor_dbm_hz = -165.0;
    {
        auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
            astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-INC", imp);
        auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path.string());
        EXPECT_TRUE(store->initialize().has_value());
        astrolabe::HostEngine engine(std::move(dev), store);
        EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
        EXPECT_TRUE(engine.initialize().has_value());
        astrolabe::scpi::ScpiRouter scpi(engine);
        (void)scpi.execute_line("CAL:VSA:OFFS 5.18e9,20.0,2.5");
        EXPECT_EQ(scpi.execute_line("CAL:COMM?"), std::optional<std::string>{"1"});
    }
    {
        auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
            astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-INC", imp);
        dev->set_tx_loopback(true);
        auto* dev_raw = dev.get();
        auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path.string());
        EXPECT_TRUE(store->initialize().has_value());
        astrolabe::HostEngine engine(std::move(dev), store);
        EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
        EXPECT_TRUE(engine.initialize().has_value());
        astrolabe::scpi::ScpiRouter scpi(engine);

        EXPECT_EQ(dev_raw->active_calibration_version(), 1);
        (void)scpi.execute_line("CAL:VSG:OFFS 5.18e9,50.0,1.5; :CAL:TXIQ 0.001,-0.002,0.01,0.02");
        EXPECT_EQ(scpi.execute_line("CAL:COMM?"), std::optional<std::string>{"2"});
        EXPECT_NE(scpi.execute_line("CAL:STAT?")->find("vsa_pts=1,vsg_pts=1"), std::string::npos);

        (void)scpi.execute_line("VSA:FREQ 5.18e9; SRAT 10e6; BW 10e6; REFL -10; TIME 0.001; CAPT:COUN 4");
        (void)scpi.execute_line("VSG:FREQ 5.18e9; POW -10.0; PLAY:STAT ON,GPRF,\"tones=4;spacing_hz=250e3\"");
        (void)scpi.execute_line("GPRF:INIT chan_bw_hz=2e6,mode=GATED");
        const auto r = engine.last_result("GPRF");
        ASSERT_TRUE(r.has_value());
        EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(r, "POWER_RMS") - (-10.0)), 0.15);
        EXPECT_NE(r->find_metric("GATED_POWER_RMS"), nullptr);
        EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(r, "CHANNEL_POWER") - (-10.0)), 0.25);

        verify_triggers_and_finite_vsg_autostop(dev_raw, scpi);
        verify_txiqdc_predistortion(engine, dev_raw, scpi, imp);

        (void)scpi.execute_line("CAL:ACT 1");
        EXPECT_EQ(dev_raw->active_calibration_version(), 1);
        EXPECT_NE(scpi.execute_line("CAL:STAT?")->find("vsa_pts=1,vsg_pts=0"), std::string::npos);
    }
    fs::remove(db_path, ec);
}

void run_vsa_and_vsg_gain_sweeps(astrolabe::hal::VirtualRfDevice* dev_raw,
                                 astrolabe::scpi::ScpiRouter& scpi) {
    int vsa_linear_count = 0;
    bool vsa_saw_saturated = false;
    for (double g : {10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0}) {
        const auto resp = scpi.execute_line("CAL:VSA:MEAS? -30.0,AUTO," + std::to_string(g));
        ASSERT_TRUE(resp.has_value() && *resp != "ERROR");
        if (resp->find(",SATURATED,") != std::string::npos) {
            vsa_saw_saturated = true;
            EXPECT_NE(resp->find(",SATURATED,50.00"), std::string::npos);
            break;
        }
        ++vsa_linear_count;
    }
    EXPECT_EQ(vsa_linear_count, 5);
    EXPECT_TRUE(vsa_saw_saturated);
    EXPECT_EQ(scpi.execute_line("SYST:ERR?")->rfind("0,", 0), 0u);

    int vsg_linear_count = 0;
    bool vsg_saw_saturated = false;
    for (double g : {30.0, 40.0, 50.0, 60.0, 70.0, 80.0}) {
        (void)scpi.execute_line("CAL:VSG:CW ON,0," + std::to_string(g));
        const double sa_dbm = dev_raw->effective_tx_power_dbm(0);
        const auto resp = scpi.execute_line("CAL:VSG:MEAS? " + std::to_string(sa_dbm));
        ASSERT_TRUE(resp.has_value() && *resp != "ERROR");
        if (resp->find(",SATURATED,") != std::string::npos) {
            vsg_saw_saturated = true;
            EXPECT_NE(resp->find(",SATURATED,60.00"), std::string::npos);
            break;
        }
        ++vsg_linear_count;
    }
    (void)scpi.execute_line("CAL:VSG:CW OFF");
    EXPECT_EQ(vsg_linear_count, 4);
    EXPECT_TRUE(vsg_saw_saturated);
    EXPECT_EQ(scpi.execute_line("SYST:ERR?")->rfind("0,", 0), 0u);
}

void verify_manual_gain_and_overdrive_guidance(astrolabe::HostEngine& engine,
                                               astrolabe::hal::VirtualRfDevice* dev_raw,
                                               astrolabe::scpi::ScpiRouter& scpi) {
    (void)scpi.execute_line("VSA:GAIN 35.0; :GPRF:INIT");
    EXPECT_EQ(scpi.execute_line("VSA:GAIN:EFF?"), std::optional<std::string>{"35.00"});
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-10.0)), 0.05);

    (void)scpi.execute_line("VSG:POW -5.0; :VSG:PLAY:STAT ON,GPRF; :VSA:GAIN 15.0; :GPRF:INIT");
    EXPECT_EQ(scpi.execute_line("SYST:ERR?")->rfind("0,", 0), 0u);
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-5.0)), 0.08);
    (void)scpi.execute_line("VSA:GAIN 0.0; :GPRF:INIT");
    EXPECT_EQ(scpi.execute_line("SYST:ERR?")->rfind("0,", 0), 0u);

    (void)scpi.execute_line("VSG:GAIN 45.0; :VSG:PLAY:STAT ON,GPRF");
    EXPECT_EQ(scpi.execute_line("SYST:ERR?")->rfind("0,", 0), 0u);
    (void)scpi.execute_line("VSG:GAIN 65.0; :VSG:PLAY:STAT ON,GPRF");
    const auto err_vsg_gain = scpi.execute_line("SYST:ERR?");
    EXPECT_TRUE(err_vsg_gain.has_value() && err_vsg_gain->find("VSG:GAIN") != std::string::npos);

    (void)scpi.execute_line("VSG:GAIN AUTO; :VSG:POW -15.0; :VSG:PLAY:STAT ON,GPRF; :VSA:GAIN AUTO; :VSA:REFL -20.0; :VSA:MASK:AGAI ON");
    EXPECT_EQ(scpi.execute_line("VSA:SPEC:STIT? 80e6,100e3")->rfind("2,", 0), 0u);
    (void)scpi.execute_line("VSA:MASK:AGAI OFF; :VSG:PLAY:STAT OFF; :VSG:POW -20.0; :VSG:LOSS 0.0");
    const double g_loss0 = std::stod(*scpi.execute_line("VSG:GAIN:EFF?"));
    (void)scpi.execute_line("VSG:LOSS 5.0");
    EXPECT_LT(std::abs((std::stod(*scpi.execute_line("VSG:GAIN:EFF?")) - g_loss0) - 5.0), 1e-2);
    (void)scpi.execute_line("VSG:LOSS AUTO");

    dev_raw->set_tx_loopback(false);
    (void)scpi.execute_line("VSA:REFL -25.0; :GPRF:INIT");
    EXPECT_NE(scpi.execute_line("SYST:ERR?")->find("Signal overdriven"), std::string::npos);
    dev_raw->set_virtual_dut_tones({astrolabe::hal::VirtualRfTone{5.180001e9, -98.0, 0.0}});
    (void)scpi.execute_line("VSA:REFL -10.0; :GPRF:INIT");
    EXPECT_NE(scpi.execute_line("SYST:ERR?")->find("Signal underdriven"), std::string::npos);
    (void)scpi.execute_line("VSG:POW 0.0; :VSG:PLAY:STAT ON,GPRF");
    EXPECT_NE(scpi.execute_line("SYST:ERR?")->find("Signal overdriven"), std::string::npos);
    (void)scpi.execute_line("VSG:POW -95.0; :VSG:PLAY:STAT ON,GPRF");
    EXPECT_NE(scpi.execute_line("SYST:ERR?")->find("Signal underdriven"), std::string::npos);
}

TEST(GprfAndHotCalLoopbackTest, GainSweepSaturationAndOverdriveGuidance) {
    namespace fs = std::filesystem;
    const auto db_path = astrolabe::test::unique_temp_path("astrolabe_gain_sat_cal.db");
    std::error_code ec;
    fs::remove(db_path, ec);

    astrolabe::hal::VirtualHwImpairments imp;
    imp.rx_gain_error_db = -2.5;
    imp.rx_gain_nonlinear_db_per_10db = -0.8;
    imp.rx_saturation_gain_db = 50.0;
    imp.tx_gain_error_db = -3.0;
    imp.tx_gain_nonlinear_db_per_10db = -1.2;
    imp.tx_saturation_gain_db = 60.0;
    imp.lo_freq_error_ppm = 1.5;
    imp.noise_floor_dbm_hz = -165.0;

    auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::B200, "SIM-B200-GAINSAT", imp);
    dev->set_virtual_dut_tones({astrolabe::hal::VirtualRfTone{5.180001e9, -30.0, 0.2}});
    auto* dev_raw = dev.get();

    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path.string());
    EXPECT_TRUE(store->initialize().has_value());
    astrolabe::HostEngine engine(std::move(dev), store);
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    EXPECT_TRUE(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter scpi(engine);
    const auto hw_cap = scpi.execute_line("HW:CAP?");
    ASSERT_TRUE(hw_cap.has_value());
    EXPECT_NE(hw_cap->find("rx_gain_db=0.00..76.00"), std::string::npos);
    EXPECT_NE(hw_cap->find("tx_gain_db=0.00..89.75"), std::string::npos);

    (void)scpi.execute_line("VSA:FREQ 5.18e9; :VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL -20; :VSA:TIME 0.001");
    (void)scpi.execute_line("VSG:FREQ 5.18e9; :VSG:POW -10.0; :CAL:CLE");

    run_vsa_and_vsg_gain_sweeps(dev_raw, scpi);
    EXPECT_NE(scpi.execute_line("CAL:FREQ:MEAS? 1000.0"), std::optional<std::string>("ERROR"));
    EXPECT_EQ(scpi.execute_line("CAL:COMM?"), std::optional<std::string>{"1"});
    EXPECT_NE(scpi.execute_line("CAL:STAT?")->find("vsa_pts=5,vsg_pts=4"), std::string::npos);

    dev_raw->set_tx_loopback(true);
    (void)scpi.execute_line("VSA:REFL -15.0; :VSG:POW -10.0; :VSG:PLAY:STAT ON,GPRF; :GPRF:INIT");
    EXPECT_LT(std::abs(dev_raw->effective_tx_power_dbm(0) - (-10.0)), 0.02);
    EXPECT_LT(std::abs(ASTROLABE_EXPECT_METRIC(engine.last_result("GPRF"), "POWER_RMS") - (-10.0)), 0.05);

    verify_manual_gain_and_overdrive_guidance(engine, dev_raw, scpi);
    fs::remove(db_path, ec);
}

} // namespace
