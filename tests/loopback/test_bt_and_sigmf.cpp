#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/core/host_engine.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/standards/bluetooth/bt_module.hpp>
#include <astrolabe/waveform/sigmf.hpp>

#include <cmath>
#include <filesystem>
#include <iostream>
#include <numbers>

namespace {

int g_failures = 0;

void check(bool cond, const char* expr, const char* file, int line) {
    if (!cond) {
        std::cerr << "[FAIL] " << file << ":" << line << " -> " << expr << "\n";
        ++g_failures;
    }
}

#define CHECK(expr) check((expr), #expr, __FILE__, __LINE__)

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

void test_sigmf_roundtrip() {
    namespace fs = std::filesystem;
    const auto dir = fs::temp_directory_path() / "astrolabe_sigmf_test";
    std::error_code ec;
    fs::remove_all(dir, ec);

    auto bt = astrolabe::standards::create_bluetooth_module();
    auto gen = bt->create_waveform_generator();
    auto wf = gen->generate({{"mode", "ble1m"}, {"payload", "prbs9"}, {"len", "37"}, {"srate", "8e6"}, {"idle_us", "100"}});
    CHECK(wf.has_value());

    // 1. cf32_le roundtrip
    const auto cf32_stem = (dir / "ble1m_cf32").string();
    auto saved_cf32 = astrolabe::waveform::SigMfCodec::save(
        cf32_stem, *wf, astrolabe::waveform::SampleEncoding::Cf32Le);
    CHECK(saved_cf32.has_value());
    auto loaded_cf32 = astrolabe::waveform::SigMfCodec::load(*saved_cf32);
    CHECK(loaded_cf32.has_value());
    CHECK(loaded_cf32->samples.size() == wf->samples.size());
    CHECK(loaded_cf32->packet_samples == wf->packet_samples);
    CHECK(loaded_cf32->idle_samples == wf->idle_samples);
    CHECK(std::abs(loaded_cf32->sample_rate_hz - 8e6) < 1.0);
    CHECK(std::abs(loaded_cf32->samples[100] - wf->samples[100]) < 1e-6f);

    // 2. ci16_le roundtrip
    const auto ci16_stem = (dir / "ble1m_ci16").string();
    auto saved_ci16 = astrolabe::waveform::SigMfCodec::save(
        ci16_stem, *wf, astrolabe::waveform::SampleEncoding::Ci16Le);
    CHECK(saved_ci16.has_value());
    auto loaded_ci16 = astrolabe::waveform::SigMfCodec::load(ci16_stem);
    CHECK(loaded_ci16.has_value());
    CHECK(loaded_ci16->samples.size() == wf->samples.size());
    CHECK(std::abs(loaded_ci16->samples[100] - wf->samples[100]) < 5e-4f);

    // 3. Raw export/import
    const auto raw_path = (dir / "ble1m.cf32").string();
    CHECK(astrolabe::waveform::SigMfCodec::export_raw(raw_path, *wf).has_value());
    auto raw_loaded = astrolabe::waveform::SigMfCodec::import_raw(raw_path, 8e6);
    CHECK(raw_loaded.has_value() && raw_loaded->samples.size() == wf->samples.size());

    fs::remove_all(dir, ec);
}

void test_bt_gfsk_br_and_ble() {
    auto bt = astrolabe::standards::create_bluetooth_module();
    auto gen = bt->create_waveform_generator();
    auto demod = bt->create_demodulator();

    // ---- 1. Classic BT BR (1M GFSK, h=0.32 -> nominal df1 = 160 kHz) ----
    {
        auto wf_f1 = gen->generate({{"mode", "br"}, {"payload", "11110000"}, {"len", "40"}, {"srate", "8e6"}, {"idle_us", "80"}});
        CHECK(wf_f1.has_value());
        auto res = demod->analyze(make_burst(*wf_f1, -5.0, 8500.0), {{"mode", "br"}});
        CHECK(res.has_value());
        const double pwr = res->find_metric("POWER_AVG")->value;
        const double df1 = res->find_metric("DELTA_F1_AVG")->value;
        const double bw20 = res->find_metric("BW_20DB")->value;
        const double cfo = res->find_metric("FREQ_OFFSET")->value;
        std::cout << "[BT BR   F1] Power=" << pwr << " dBm, df1=" << df1 / 1e3
                  << " kHz, BW20=" << bw20 / 1e3 << " kHz, CFO=" << cfo / 1e3 << " kHz, pass="
                  << res->pass << "\n";
        CHECK(std::abs(pwr - (-5.0)) < 0.25);
        CHECK(df1 >= 145e3 && df1 <= 172e3);
        CHECK(bw20 > 400e3 && bw20 <= 1150e3);
        CHECK(std::abs(cfo - 8500.0) < 2500.0);
        CHECK(res->pass);

        auto wf_f2 = gen->generate({{"mode", "br"}, {"payload", "10101010"}, {"len", "40"}, {"srate", "8e6"}, {"idle_us", "80"}});
        CHECK(wf_f2.has_value());
        auto res2 = demod->analyze(make_burst(*wf_f2, -5.0, 4000.0), {{"mode", "br"}});
        CHECK(res2.has_value());
        const double df2 = res2->find_metric("DELTA_F2_AVG")->value;
        const double pct = res2->find_metric("DELTA_F2_PASS_PCT")->value;
        std::cout << "[BT BR   F2] df2=" << df2 / 1e3 << " kHz, f2/f1=" << (df2 / df1)
                  << ", f2_pass=" << pct << "%\n";
        CHECK(df2 >= 125e3);
        CHECK(df2 / df1 >= 0.80);
        CHECK(pct >= 98.0);
    }

    // ---- 2. BLE 1M (GFSK h=0.50 -> nominal df1 = 250 kHz) ----
    {
        auto wf_f1 = gen->generate({{"mode", "ble1m"}, {"payload", "11110000"}, {"len", "37"}, {"srate", "8e6"}, {"idle_us", "100"}});
        CHECK(wf_f1.has_value());
        auto res = demod->analyze(make_burst(*wf_f1, -12.0, 15000.0), {{"mode", "ble1m"}});
        CHECK(res.has_value());
        const double pwr = res->find_metric("POWER_AVG")->value;
        const double df1 = res->find_metric("DELTA_F1_AVG")->value;
        const double cfo = res->find_metric("FREQ_OFFSET")->value;
        const double drift = res->find_metric("FREQ_DRIFT")->value;
        std::cout << "[BLE 1M  F1] Power=" << pwr << " dBm, df1=" << df1 / 1e3
                  << " kHz, CFO=" << cfo / 1e3 << " kHz, drift=" << drift / 1e3 << " kHz, pass="
                  << res->pass << "\n";
        CHECK(std::abs(pwr - (-12.0)) < 0.25);
        CHECK(df1 >= 230e3 && df1 <= 270e3);
        CHECK(std::abs(cfo - 15000.0) < 3500.0);
        CHECK(std::abs(drift) < 10e3);
        CHECK(res->pass);

        auto wf_f2 = gen->generate({{"mode", "ble1m"}, {"payload", "10101010"}, {"len", "37"}, {"srate", "8e6"}, {"idle_us", "100"}});
        CHECK(wf_f2.has_value());
        auto res2 = demod->analyze(make_burst(*wf_f2, -12.0, -7000.0), {{"mode", "ble1m"}});
        CHECK(res2.has_value());
        const double df2 = res2->find_metric("DELTA_F2_AVG")->value;
        std::cout << "[BLE 1M  F2] df2=" << df2 / 1e3 << " kHz, f2/f1=" << (df2 / df1) << "\n";
        CHECK(df2 >= 200e3);
        CHECK(df2 / df1 >= 0.80);
    }

    // ---- 3. BLE 2M (GFSK h=0.50 -> nominal df1 = 500 kHz) ----
    {
        auto wf_f1 = gen->generate({{"mode", "ble2m"}, {"payload", "11110000"}, {"len", "50"}, {"srate", "16e6"}, {"idle_us", "100"}});
        CHECK(wf_f1.has_value());
        auto res = demod->analyze(make_burst(*wf_f1, -8.0, 22000.0), {{"mode", "ble2m"}});
        CHECK(res.has_value());
        const double pwr = res->find_metric("POWER_AVG")->value;
        const double df1 = res->find_metric("DELTA_F1_AVG")->value;
        std::cout << "[BLE 2M  F1] Power=" << pwr << " dBm, df1=" << df1 / 1e3
                  << " kHz, pass=" << res->pass << "\n";
        CHECK(std::abs(pwr - (-8.0)) < 0.25);
        CHECK(df1 >= 460e3 && df1 <= 540e3);
        CHECK(res->pass);

        auto wf_f2 = gen->generate({{"mode", "ble2m"}, {"payload", "10101010"}, {"len", "50"}, {"srate", "16e6"}, {"idle_us", "100"}});
        CHECK(wf_f2.has_value());
        auto res2 = demod->analyze(make_burst(*wf_f2, -8.0, 0.0), {{"mode", "ble2m"}});
        CHECK(res2.has_value());
        const double df2 = res2->find_metric("DELTA_F2_AVG")->value;
        std::cout << "[BLE 2M  F2] df2=" << df2 / 1e3 << " kHz, f2/f1=" << (df2 / df1) << "\n";
        CHECK(df2 >= 400e3);
        CHECK(df2 / df1 >= 0.80);
    }
}

void test_bt_edr2_and_edr3_via_scpi_loopback() {
    namespace fs = std::filesystem;
    const auto tmp = fs::temp_directory_path() / "astrolabe_bt_edr_loopback";
    std::error_code ec;
    fs::remove_all(tmp, ec);
    fs::create_directories(tmp, ec);

    astrolabe::hal::VirtualHwImpairments imp;
    imp.rx_gain_error_db = 0.0;
    imp.lo_freq_error_ppm = 0.0;
    imp.noise_floor_dbm_hz = -155.0; // Realistic clean RF bench

    auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-BT", imp);
    dev->set_tx_loopback(true);

    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>((tmp / "bt.db").string());
    CHECK(store->initialize().has_value());

    astrolabe::HostEngine engine(std::move(dev), store);
    CHECK(engine.standards().register_module(astrolabe::standards::create_bluetooth_module()).has_value());
    CHECK(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter scpi(engine);
    CHECK(scpi.execute_line("VSA:FREQ 2.441e9; :VSA:SRAT 8e6; :VSA:BW 8e6; :VSA:REFL 0; :VSA:TIME 0.0012") == std::nullopt);
    CHECK(scpi.execute_line("VSG:FREQ 2.441005e9; :VSG:POW -10.0; :VSG:PLAY:COUN 100") == std::nullopt);

    // ---- Test EDR 2M (pi/4-DQPSK) end-to-end via SigMF generate -> load -> play -> demod ----
    {
        const std::string wf_path = (tmp / "edr2_prbs9").string();
        const auto saved = scpi.execute_line(
            "VSG:WAVE:GEN? \"" + wf_path + "\", BT, \"mode=edr2;payload=prbs9;len=120;srate=8e6;idle_us=100\"");
        CHECK(saved.has_value() && saved->find(".sigmf-meta") != std::string::npos);

        (void)scpi.execute_line("VSG:WAVE:LOAD \"" + wf_path + "\"");
        (void)scpi.execute_line("VSG:PLAY:STAT ON");
        (void)scpi.execute_line("BT:MODE EDR2; :BT:INIT");

        const auto err = scpi.execute_line("SYST:ERR?");
        CHECK(err.has_value() && err->rfind("0,", 0) == 0);

        const auto last = engine.last_result("BT");
        CHECK(last.has_value());
        const double devm_rms = last->find_metric("DEVM_RMS_PCT")->value;
        const double devm_peak = last->find_metric("DEVM_PEAK_PCT")->value;
        const double devm_99 = last->find_metric("DEVM_99_PCT")->value;
        const double rel_pwr = last->find_metric("EDR_REL_POWER")->value;
        const double omega_tot = last->find_metric("OMEGA_TOTAL")->value;
        std::cout << "[BT EDR2   ] DEVM RMS=" << devm_rms << "%, Peak=" << devm_peak
                  << "%, 99%=" << devm_99 << "%, RelPwr=" << rel_pwr
                  << " dB, OmegaTot=" << omega_tot << " Hz, pass=" << last->pass << "\n";
        CHECK(devm_rms < 2.5);
        CHECK(devm_peak < 6.0);
        CHECK(devm_99 < 5.0);
        CHECK(std::abs(rel_pwr) < 0.8);
        CHECK(std::abs(omega_tot - 5000.0) < 1500.0);
        CHECK(last->pass);
        CHECK(!last->constellation.empty());

        const auto cons_blk = scpi.execute_line("FETC:BT:TRAC:CONS?");
        CHECK(cons_blk.has_value() && !cons_blk->empty() && (*cons_blk)[0] == '#');
    }

    // ---- Test EDR 3M (8DPSK) end-to-end via SigMF generate -> play -> demod ----
    {
        const std::string wf_path = (tmp / "edr3_prbs9").string();
        (void)scpi.execute_line(
            "VSG:WAVE:GEN \"" + wf_path + "\", BT, \"mode=edr3;payload=prbs9;len=150;srate=8e6;idle_us=100\"");
        (void)scpi.execute_line("VSG:PLAY:STAT ON");
        (void)scpi.execute_line("BT:MODE EDR3; :BT:INIT");

        const auto last = engine.last_result("BT");
        CHECK(last.has_value());
        const double devm_rms = last->find_metric("DEVM_RMS_PCT")->value;
        const double devm_peak = last->find_metric("DEVM_PEAK_PCT")->value;
        const double devm_99 = last->find_metric("DEVM_99_PCT")->value;
        std::cout << "[BT EDR3   ] DEVM RMS=" << devm_rms << "%, Peak=" << devm_peak
                  << "%, 99%=" << devm_99 << "%, pass=" << last->pass << "\n";
        CHECK(devm_rms < 2.5);
        CHECK(devm_peak < 6.0);
        CHECK(devm_99 < 5.0);
        CHECK(last->pass);
    }

    (void)scpi.execute_line("VSG:PLAY:STAT OFF");
    fs::remove_all(tmp, ec);
}

} // namespace

int main() {
    test_sigmf_roundtrip();
    test_bt_gfsk_br_and_ble();
    test_bt_edr2_and_edr3_via_scpi_loopback();

    if (g_failures == 0) {
        std::cout << "[PASS] All loopback_bt_and_sigmf tests passed!\n";
        return 0;
    }
    std::cerr << "[FAIL] " << g_failures << " BT/SigMF test check(s) failed.\n";
    return 1;
}
