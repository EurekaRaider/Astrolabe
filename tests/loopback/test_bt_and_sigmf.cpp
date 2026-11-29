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

int g_failures = 0;

void check(bool cond, const char* expr, const char* file, int line) {
    if (!cond) {
        std::cerr << "[FAIL] " << file << ":" << line << " -> " << expr << "\n";
        ++g_failures;
    }
}

#define CHECK(expr) check((expr), #expr, __FILE__, __LINE__)
#define METRIC(res, name) ASTROLABE_METRIC((res), (name), g_failures)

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
    const auto dir = astrolabe::test::unique_temp_path("astrolabe_sigmf_test");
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

    // 3. Raw export/import (both cf32_le and ci16_le must preserve unit-RMS!)
    const auto raw_path = (dir / "ble1m.cf32").string();
    CHECK(astrolabe::waveform::SigMfCodec::export_raw(raw_path, *wf).has_value());
    auto raw_loaded = astrolabe::waveform::SigMfCodec::import_raw(raw_path, 8e6);
    CHECK(raw_loaded.has_value() && raw_loaded->samples.size() == wf->samples.size());

    const auto raw_i16 = (dir / "ble1m.ci16").string();
    CHECK(astrolabe::waveform::SigMfCodec::export_raw(
              raw_i16, *wf, astrolabe::waveform::SampleEncoding::Ci16Le)
              .has_value());
    auto raw_i16_loaded = astrolabe::waveform::SigMfCodec::import_raw(
        raw_i16, 8e6, astrolabe::waveform::SampleEncoding::Ci16Le);
    CHECK(raw_i16_loaded.has_value());
    CHECK(std::abs(astrolabe::dsp::compute_power_stats_mw(raw_i16_loaded->samples).mean_mw - 1.0) < 1e-2);

    // 4. 2-channel MIMO SigMF roundtrip + corrupt SigMF negative checks
    astrolabe::IdealBasebandWaveform mimo_wf = *wf;
    mimo_wf.num_channels = 2;
    mimo_wf.samples.insert(mimo_wf.samples.end(), wf->samples.begin(), wf->samples.end());
    const auto mimo_stem = (dir / "mimo2ch").string();
    CHECK(astrolabe::waveform::SigMfCodec::save(mimo_stem, mimo_wf).has_value());
    auto mimo_loaded = astrolabe::waveform::SigMfCodec::load(mimo_stem);
    CHECK(mimo_loaded.has_value() && mimo_loaded->num_channels == 2 &&
          mimo_loaded->samples.size() == mimo_wf.samples.size());

    const auto bad_stem = (dir / "corrupt").string();
    {
        std::ofstream m(bad_stem + ".sigmf-meta");
        m << R"({"global":{"core:datatype":"cf32_le","core:sample_rate":8e6,"astrolabe:num_channels":2}})";
        std::ofstream d(bad_stem + ".sigmf-data", std::ios::binary);
        d.write("abc", 3); // non-multiple of sizeof(ComplexF)
    }
    CHECK(!astrolabe::waveform::SigMfCodec::load(bad_stem).has_value());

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
        const double pwr = METRIC(res, "POWER_AVG");
        const double df1 = METRIC(res, "DELTA_F1_AVG");
        const double bw20 = METRIC(res, "BW_20DB");
        const double cfo = METRIC(res, "FREQ_OFFSET");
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
        const double df2 = METRIC(res2, "DELTA_F2_AVG");
        const double pct = METRIC(res2, "DELTA_F2_PASS_PCT");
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
        const double pwr = METRIC(res, "POWER_AVG");
        const double df1 = METRIC(res, "DELTA_F1_AVG");
        const double cfo = METRIC(res, "FREQ_OFFSET");
        const double drift = METRIC(res, "FREQ_DRIFT");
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
        const double df2 = METRIC(res2, "DELTA_F2_AVG");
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
        const double pwr = METRIC(res, "POWER_AVG");
        const double df1 = METRIC(res, "DELTA_F1_AVG");
        std::cout << "[BLE 2M  F1] Power=" << pwr << " dBm, df1=" << df1 / 1e3
                  << " kHz, pass=" << res->pass << "\n";
        CHECK(std::abs(pwr - (-8.0)) < 0.25);
        CHECK(df1 >= 460e3 && df1 <= 540e3);
        CHECK(res->pass);

        auto wf_f2 = gen->generate({{"mode", "ble2m"}, {"payload", "10101010"}, {"len", "50"}, {"srate", "16e6"}, {"idle_us", "100"}});
        CHECK(wf_f2.has_value());
        auto res2 = demod->analyze(make_burst(*wf_f2, -8.0, 0.0), {{"mode", "ble2m"}});
        CHECK(res2.has_value());
        const double df2 = METRIC(res2, "DELTA_F2_AVG");
        std::cout << "[BLE 2M  F2] df2=" << df2 / 1e3 << " kHz, f2/f1=" << (df2 / df1) << "\n";
        CHECK(df2 >= 400e3);
        CHECK(df2 / df1 >= 0.80);
    }
}

void test_bt_edr2_and_edr3_via_scpi_loopback() {
    namespace fs = std::filesystem;
    const auto tmp = astrolabe::test::unique_temp_path("astrolabe_bt_edr_loopback");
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
        const double devm_rms = METRIC(last, "DEVM_RMS_PCT");
        const double devm_peak = METRIC(last, "DEVM_PEAK_PCT");
        const double devm_99 = METRIC(last, "DEVM_99_PCT");
        const double rel_pwr = METRIC(last, "EDR_REL_POWER");
        const double omega_tot = METRIC(last, "OMEGA_TOTAL");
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
        const double devm_rms = METRIC(last, "DEVM_RMS_PCT");
        const double devm_peak = METRIC(last, "DEVM_PEAK_PCT");
        const double devm_99 = METRIC(last, "DEVM_99_PCT");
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

void test_bt_fractional_srate_coded_phy_whitening_and_limits() {
    auto bt = astrolabe::standards::create_bluetooth_module();
    auto gen = bt->create_waveform_generator();
    auto demod = bt->create_demodulator();

    // 1. Cellular fractional sample rates (15.36 MSps & 30.72 MSps) + whitening=1 on long packets
    for (const char* fs_str : {"15.36e6", "30.72e6"}) {
        auto wf_edr = gen->generate({{"mode", "edr3"}, {"payload", "prbs9"}, {"len", "250"},
                                     {"whiten", "1"}, {"srate", fs_str}, {"idle_us", "60"}});
        CHECK(wf_edr.has_value());
        auto res_edr = demod->analyze(make_burst(*wf_edr, -8.0, 4200.0), {{"mode", "edr3"}});
        CHECK(res_edr.has_value() && res_edr->pass);
        CHECK(METRIC(res_edr, "DEVM_RMS_PCT") < 4.0);

        auto wf_ble = gen->generate({{"mode", "ble2m"}, {"payload", "11110000"}, {"len", "180"},
                                     {"whiten", "1"}, {"srate", fs_str}, {"idle_us", "60"}});
        CHECK(wf_ble.has_value());
        auto res_ble = demod->analyze(make_burst(*wf_ble, -10.0, -6000.0), {{"mode", "ble2m"}});
        CHECK(res_ble.has_value() && res_ble->pass);
    }

    // 2. Bluetooth 5 LE Coded PHY (S=2 and S=8) — real FEC Block 1 Viterbi CI decoding!
    for (const auto& [mstr, s_val] :
         std::vector<std::pair<std::string, double>>{{"ble_coded_s2", 2.0}, {"ble_coded_s8", 8.0}}) {
        auto wf_c = gen->generate({{"mode", mstr}, {"payload", "prbs9"}, {"len", "32"},
                                   {"whiten", "1"}, {"srate", "8e6"}, {"idle_us", "80"}});
        CHECK(wf_c.has_value());
        auto res_c = demod->analyze(make_burst(*wf_c, -9.0, 11000.0), {{"mode", mstr}});
        CHECK(res_c.has_value());
        CHECK(res_c->pass);
        CHECK(std::abs(METRIC(res_c, "CODING_SCHEME") - s_val) < 1e-6);
        CHECK(std::abs(METRIC(res_c, "FREQ_OFFSET") - 11000.0) < 3500.0);
    }

    // Negative LE Coded PHY checks:
    //   a) Feeding uncoded BLE 1M into ble_coded_s8 MUST fail FEC Block 1 CI decode (CODING_SCHEME == 0, !pass)!
    //   b) Feeding real ble_coded_s2 into ble_coded_s8 decodes CI -> S=2 != expected S=8, so !pass!
    {
        auto wf_uncoded = gen->generate({{"mode", "ble1m"}, {"payload", "prbs9"}, {"len", "37"}, {"srate", "8e6"}});
        CHECK(wf_uncoded.has_value());
        auto res_uncoded = demod->analyze(make_burst(*wf_uncoded, -9.0, 2000.0), {{"mode", "ble_coded_s8"}});
        CHECK(res_uncoded.has_value());
        CHECK(METRIC(res_uncoded, "CODING_SCHEME") == 0.0);
        CHECK(!res_uncoded->pass);

        auto wf_s2 = gen->generate({{"mode", "ble_coded_s2"}, {"payload", "prbs9"}, {"len", "24"}, {"srate", "8e6"}});
        CHECK(wf_s2.has_value());
        auto res_mismatch = demod->analyze(make_burst(*wf_s2, -9.0, 2000.0), {{"mode", "ble_coded_s8"}});
        CHECK(res_mismatch.has_value());
        CHECK(std::abs(METRIC(res_mismatch, "CODING_SCHEME") - 2.0) < 1e-6);
        CHECK(!res_mismatch->pass);
    }

    // 3. Out-of-spec CFO (+220 kHz > 150 kHz limit) MUST fail pass/fail verdict!
    auto wf_bad = gen->generate({{"mode", "ble1m"}, {"payload", "11110000"}, {"len", "37"}, {"srate", "8e6"}});
    CHECK(wf_bad.has_value());
    auto res_bad = demod->analyze(make_burst(*wf_bad, -10.0, 220000.0), {{"mode", "ble1m"}});
    CHECK(res_bad.has_value() && !res_bad->pass);

    // 4. Phase 1 regressions: BLE len > 255 rejected; SigMF rejects NaN, trailing bytes,
    //    and JSON key-name injection inside core:description.
    CHECK(!gen->generate({{"mode", "ble1m"}, {"len", "300"}}).has_value());
    {
        namespace fs = std::filesystem;
        const auto tmp = astrolabe::test::unique_temp_path("astrolabe_sigmf_phase1_reg");
        std::error_code ec;
        fs::remove_all(tmp, ec);
        fs::create_directories(tmp, ec);

        astrolabe::IdealBasebandWaveform wf;
        wf.standard_name = "TEST";
        wf.description = "trick \"core:sample_rate\": 999999 inside description";
        wf.sample_rate_hz = 8.0e6;
        wf.samples = {{1.0f, 0.0f}, {0.0f, 1.0f}};
        auto saved = astrolabe::waveform::SigMfCodec::save((tmp / "inj").string(), wf);
        CHECK(saved.has_value());
        auto loaded = astrolabe::waveform::SigMfCodec::load((tmp / "inj").string());
        CHECK(loaded.has_value());
        if (loaded) {
            CHECK(std::abs(loaded->sample_rate_hz - 8.0e6) < 1.0);
        }

        // NaN sample rejected on save
        wf.samples[0] = {std::numeric_limits<float>::quiet_NaN(), 0.0f};
        CHECK(!astrolabe::waveform::SigMfCodec::save((tmp / "nan").string(), wf).has_value());

        // Truncated raw IQ rejected on import
        const auto trunc_raw = tmp / "trunc.cf32";
        {
            std::ofstream ofs(trunc_raw, std::ios::binary);
            const char junk[5] = {1, 2, 3, 4, 5};
            ofs.write(junk, sizeof(junk));
        }
        CHECK(!astrolabe::waveform::SigMfCodec::import_raw(trunc_raw.string(), 8e6).has_value());

        // Control chars in description round-trip cleanly; ci16_scale overflow & malformed JSON rejected
        wf.samples = {{0.5f, -0.25f}, {-0.5f, 0.25f}};
        wf.description = std::string("ctrl_") + '\b' + '\f' + '\x01' + "_ok";
        CHECK(astrolabe::waveform::SigMfCodec::save((tmp / "ctrl").string(), wf).has_value());
        auto ctrl_loaded = astrolabe::waveform::SigMfCodec::load((tmp / "ctrl").string());
        CHECK(ctrl_loaded.has_value() && ctrl_loaded->description == wf.description);

        {
            std::ofstream meta(tmp / "scale_ovf.sigmf-meta");
            meta << R"({"global":{"core:datatype":"ci16_le","core:sample_rate":8000000,"astrolabe:ci16_scale":1e38}})";
            std::ofstream data(tmp / "scale_ovf.sigmf-data", std::ios::binary);
            const std::int16_t z[2] = {1000, -1000};
            data.write(reinterpret_cast<const char*>(z), sizeof(z));
        }
        CHECK(!astrolabe::waveform::SigMfCodec::load((tmp / "scale_ovf").string()).has_value());
        {
            std::ofstream meta(tmp / "trunc_json.sigmf-meta");
            meta << R"({"global":{"core:datatype":"cf32_le","core:sample_rate":8000000},)";
            std::ofstream data(tmp / "trunc_json.sigmf-data", std::ios::binary);
            const float z[2] = {0.0f, 0.0f};
            data.write(reinterpret_cast<const char*>(z), sizeof(z));
        }
        CHECK(!astrolabe::waveform::SigMfCodec::load((tmp / "trunc_json").string()).has_value());

        fs::remove_all(tmp, ec);
    }

    // 5. BT demod rejects NaN IQ & all-zero bursts cleanly (no std::sort NaN UB)
    {
        astrolabe::CalibratedIqBurst nan_burst;
        nan_burst.meta.num_channels = 1;
        nan_burst.meta.samples_per_channel = 512;
        nan_burst.meta.sample_rate_hz = 8e6;
        nan_burst.samples.assign(512, {0.1f, 0.0f});
        nan_burst.samples[100] = {std::numeric_limits<float>::quiet_NaN(), 0.0f};
        CHECK(!demod->analyze(nan_burst, {{"mode", "ble1m"}}).has_value());

        astrolabe::CalibratedIqBurst zero_burst = nan_burst;
        zero_burst.samples.assign(512, {0.0f, 0.0f});
        CHECK(!demod->analyze(zero_burst, {{"mode", "ble1m"}}).has_value());
    }
}

} // namespace

int main() {
    test_sigmf_roundtrip();
    test_bt_gfsk_br_and_ble();
    test_bt_edr2_and_edr3_via_scpi_loopback();
    test_bt_fractional_srate_coded_phy_whitening_and_limits();

    if (g_failures == 0) {
        std::cout << "[PASS] All loopback_bt_and_sigmf tests passed!\n";
        return 0;
    }
    std::cerr << "[FAIL] " << g_failures << " BT/SigMF test check(s) failed.\n";
    return 1;
}
