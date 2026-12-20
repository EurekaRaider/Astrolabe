#include "../test_utils.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/core/async_logger.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/plugin/standard_module.hpp>
#include <astrolabe/waveform/sigmf.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <numbers>
#include <string>
#include <vector>

namespace astrolabe::test {
namespace {

using namespace astrolabe::waveform;

IdealBasebandWaveform make_mimo_test_waveform(std::size_t per_ch = 256) {
    IdealBasebandWaveform wf;
    wf.standard_name = "UNIT_MIMO";
    wf.description = "2ch SigMF test \"quoted\"";
    wf.sample_rate_hz = 20e6;
    wf.occupied_bw_hz = 18e6;
    wf.papr_db = 3.01;
    wf.num_channels = 2;
    wf.packet_samples = per_ch - 32;
    wf.idle_samples = 32;
    wf.samples.resize(per_ch * 2, ComplexF{0.0f, 0.0f});
    for (std::size_t i = 0; i < wf.packet_samples; ++i) {
        const float ph = static_cast<float>(2.0 * std::numbers::pi * static_cast<double>(i) / 16.0);
        wf.samples[i] = ComplexF{std::cos(ph), std::sin(ph)};
        wf.samples[per_ch + i] = ComplexF{std::sin(ph), -std::cos(ph)};
    }
    return wf;
}

TEST(SigMfCodecUnitTest, RoundtripsCf32Ci16RawAndRejectsMalformedOrAllZeroInputs) {
    const auto tmp = std::filesystem::temp_directory_path() / "astrolabe_unit_sigmf";
    std::filesystem::create_directories(tmp);

    EXPECT_EQ(SigMfCodec::strip_sigmf_suffix("foo/bar.sigmf-meta"), "foo/bar");
    EXPECT_EQ(SigMfCodec::strip_sigmf_suffix("foo/bar.sigmf-data"), "foo/bar");
    EXPECT_EQ(SigMfCodec::strip_sigmf_suffix("foo/bar"), "foo/bar");

    const auto wf = make_mimo_test_waveform(256);

    // 1. cf32_le & ci16_le SigMF save/load roundtrips (including .sigmf-data suffix stripping)
    const auto cf32_stem = (tmp / "mimo_cf32").string();
    ASSERT_TRUE(SigMfCodec::save(cf32_stem, wf, SampleEncoding::Cf32Le).has_value());
    const auto loaded_cf32 = SigMfCodec::load(cf32_stem + ".sigmf-data");
    ASSERT_TRUE(loaded_cf32.has_value());
    EXPECT_EQ(loaded_cf32->num_channels, 2u);
    EXPECT_EQ(loaded_cf32->packet_samples, 224u);
    EXPECT_EQ(loaded_cf32->idle_samples, 32u);
    EXPECT_EQ(loaded_cf32->description, wf.description);
    EXPECT_NEAR(loaded_cf32->samples[10].real(), wf.samples[10].real(), 1e-6f);

    const auto ci16_stem = (tmp / "mimo_ci16").string();
    ASSERT_TRUE(SigMfCodec::save(ci16_stem + ".sigmf-meta", wf, SampleEncoding::Ci16Le).has_value());
    const auto loaded_ci16 = SigMfCodec::load(ci16_stem);
    ASSERT_TRUE(loaded_ci16.has_value());
    EXPECT_NEAR(loaded_ci16->samples[10].real(), wf.samples[10].real(), 2e-4f);

    // 2. Raw IQ export + import (Cf32Le & Ci16Le) normalizes to unit-RMS
    IdealBasebandWaveform scaled = wf;
    for (auto& s : scaled.samples) s *= 4.0f;
    const auto raw_cf32 = (tmp / "raw.cf32").string();
    const auto raw_ci16 = (tmp / "raw.ci16").string();
    ASSERT_TRUE(SigMfCodec::export_raw(raw_cf32, scaled, SampleEncoding::Cf32Le).has_value());
    ASSERT_TRUE(SigMfCodec::export_raw(raw_ci16, scaled, SampleEncoding::Ci16Le).has_value());

    const auto imp_cf32 = SigMfCodec::import_raw(raw_cf32, 20e6, SampleEncoding::Cf32Le);
    const auto imp_ci16 = SigMfCodec::import_raw(raw_ci16, 20e6, SampleEncoding::Ci16Le);
    ASSERT_TRUE(imp_cf32.has_value());
    ASSERT_TRUE(imp_ci16.has_value());
    double mean_p = 0.0;
    for (const auto& s : imp_cf32->samples) {
        mean_p += static_cast<double>(s.real()) * s.real() + static_cast<double>(s.imag()) * s.imag();
    }
    mean_p /= static_cast<double>(imp_cf32->samples.size());
    EXPECT_NEAR(mean_p, 1.0, 1e-5);
    EXPECT_GT(imp_cf32->papr_db, 0.4);

    // 3. S6 regression: all-zero raw IQ MUST fail import_raw instead of violating unit-RMS contract!
    IdealBasebandWaveform zeros_wf = wf;
    std::fill(zeros_wf.samples.begin(), zeros_wf.samples.end(), ComplexF{0.0f, 0.0f});
    const auto zero_raw = (tmp / "zeros.cf32").string();
    ASSERT_TRUE(SigMfCodec::export_raw(zero_raw, zeros_wf, SampleEncoding::Cf32Le).has_value());
    const auto zero_imp = SigMfCodec::import_raw(zero_raw, 20e6, SampleEncoding::Cf32Le);
    ASSERT_FALSE(zero_imp.has_value());
    EXPECT_EQ(zero_imp.error().code, ErrorCode::InvalidArgument);
    std::filesystem::remove_all(tmp);
}

TEST(SigMfCodecUnitTest, RejectsMalformedMetadataNanAndCorruptLengths) {
    const auto tmp = std::filesystem::temp_directory_path() / "astrolabe_unit_sigmf_neg";
    std::filesystem::create_directories(tmp);
    const auto wf = make_mimo_test_waveform(256);
    const auto raw_cf32 = (tmp / "raw.cf32").string();
    ASSERT_TRUE(SigMfCodec::export_raw(raw_cf32, wf, SampleEncoding::Cf32Le).has_value());

    EXPECT_FALSE(SigMfCodec::save("", wf).has_value());
    IdealBasebandWaveform nan_wf = wf;
    nan_wf.samples[0] = ComplexF{std::numeric_limits<float>::quiet_NaN(), 0.0f};
    EXPECT_FALSE(SigMfCodec::save((tmp / "nan").string(), nan_wf).has_value());
    EXPECT_FALSE(SigMfCodec::export_raw((tmp / "nan.raw").string(), nan_wf).has_value());
    EXPECT_FALSE(SigMfCodec::import_raw(raw_cf32, -1.0).has_value());

    const auto bad_stem = (tmp / "bad_meta").string();
    { std::ofstream m(bad_stem + ".sigmf-meta"); m << "{broken json"; }
    EXPECT_FALSE(SigMfCodec::load(bad_stem).has_value());

    {
        std::ofstream m(bad_stem + ".sigmf-meta", std::ios::trunc);
        m << R"({"global":{"core:datatype":"ci8","core:sample_rate":1000000}})";
    }
    const auto unsup = SigMfCodec::load(bad_stem);
    ASSERT_FALSE(unsup.has_value());
    EXPECT_EQ(unsup.error().code, ErrorCode::NotSupported);

    {
        std::ofstream m(bad_stem + ".sigmf-meta", std::ios::trunc);
        m << R"({"global":{"core:datatype":"cf32_le","core:sample_rate":1000000,"astrolabe:packet_samples":999}})";
        std::ofstream d(bad_stem + ".sigmf-data", std::ios::binary | std::ios::trunc);
        const ComplexF one{1.0f, 0.0f};
        d.write(reinterpret_cast<const char*>(&one), sizeof(one));
    }
    EXPECT_FALSE(SigMfCodec::load(bad_stem).has_value());
    {
        std::ofstream d(bad_stem + ".sigmf-data", std::ios::binary | std::ios::trunc);
        d.write("abc", 3);
    }
    EXPECT_FALSE(SigMfCodec::import_raw(bad_stem + ".sigmf-data", 1e6).has_value());
    std::filesystem::remove_all(tmp);
}

TEST(PluginLoaderUnitTest, HandlesInvalidDirsCorruptLibrariesAndZigbeePluginEdgeCases) {
    const auto tmp = std::filesystem::temp_directory_path() / "astrolabe_unit_plugin";
    std::filesystem::create_directories(tmp);

    StandardRegistry reg;
    const auto missing = reg.load_external_plugins_from_dir((tmp / "does_not_exist").string());
    ASSERT_TRUE(missing.has_value());
    EXPECT_EQ(*missing, 0u);

    // Passing a regular file as directory -> PluginLoadError
    const auto reg_file = tmp / "not_a_dir.txt";
    {
        std::ofstream out(reg_file);
        out << "x";
    }
    const auto not_dir = reg.load_external_plugins_from_dir(reg_file.string());
    ASSERT_FALSE(not_dir.has_value());
    EXPECT_EQ(not_dir.error().code, ErrorCode::PluginLoadError);

    // Corrupt shared library file with platform extension -> PluginLoadError
#ifdef _WIN32
    const char* ext = ".dll";
#elif defined(__APPLE__)
    const char* ext = ".dylib";
#else
    const char* ext = ".so";
#endif
    const auto bad_dir = tmp / "bad_plugins";
    std::filesystem::create_directories(bad_dir);
    {
        std::ofstream out(bad_dir / (std::string("corrupt") + ext), std::ios::binary);
        out << "not a shared library";
    }
    const auto corrupt_res = reg.load_external_plugins_from_dir(bad_dir.string());
    ASSERT_FALSE(corrupt_res.has_value());
    EXPECT_EQ(corrupt_res.error().code, ErrorCode::PluginLoadError);
    std::filesystem::remove_all(tmp);
}

TEST(PluginLoaderUnitTest, ZigbeePluginDemodAndExtremeParamValidation) {
    StandardRegistry reg;
#ifdef ASTROLABE_PLUGINS_DIR
    const auto loaded = reg.load_external_plugins_from_dir(ASTROLABE_PLUGINS_DIR);
    ASSERT_TRUE(loaded.has_value()) << loaded.error().message;
    EXPECT_GE(*loaded, 1u);
    auto zigb = reg.find_by_prefix("ZIGB");
    ASSERT_NE(zigb, nullptr);
    EXPECT_FALSE(zigb->supports_waveform_generation());
    EXPECT_EQ(zigb->create_waveform_generator(), nullptr);

    VsaConfig vcfg;
    vcfg.bandwidth_hz = 4e6;
    EXPECT_GT(zigb->signal_characteristics(vcfg, {}).occupied_bw_hz, 0.0);

    auto demod = zigb->create_demodulator();
    ASSERT_NE(demod, nullptr);
    CalibratedIqBurst truncated;
    truncated.meta.num_channels = 1;
    truncated.meta.samples_per_channel = 64;
    EXPECT_FALSE(demod->analyze(truncated, {}).has_value());

    CalibratedIqBurst valid_burst;
    valid_burst.meta.num_channels = 1;
    valid_burst.meta.samples_per_channel = 512;
    valid_burst.meta.center_freq_hz = 2.405e9;
    valid_burst.meta.sample_rate_hz = 8e6;
    valid_burst.meta.bandwidth_hz = 4e6;
    valid_burst.samples.assign(512, ComplexF{0.1f, 0.0f});
    EXPECT_TRUE(demod->analyze(valid_burst, {{"chan", "11"}}).has_value());

    // Extreme sample_rate_hz = 1e26 (C11 size_t cast UB / OOM) & malformed max_evm_pct rejected cleanly!
    CalibratedIqBurst huge_fs = valid_burst;
    huge_fs.meta.sample_rate_hz = 1.0e26;
    EXPECT_FALSE(demod->analyze(huge_fs, {{"chan", "11"}}).has_value());
    EXPECT_FALSE(demod->analyze(valid_burst, {{"max_evm_pct", "not_a_num"}}).has_value());
    EXPECT_FALSE(demod->analyze(valid_burst, {{"max_evm_pct", "-5.0"}}).has_value());
#endif
}

TEST(PluginLoaderUnitTest, ZigbeePluginNoiseRejectionAndMultiBurstIsolation) {
    StandardRegistry reg;
#ifdef ASTROLABE_PLUGINS_DIR
    ASSERT_TRUE(reg.load_external_plugins_from_dir(ASTROLABE_PLUGINS_DIR).has_value());
    auto demod = reg.find_by_prefix("ZIGB")->create_demodulator();

    CalibratedIqBurst noise_burst;
    noise_burst.meta = {.center_freq_hz = 2.405e9, .sample_rate_hz = 8e6, .bandwidth_hz = 4e6,
                        .num_channels = 1, .samples_per_channel = 2048};
    noise_burst.samples.resize(2048);
    std::uint32_t lfsr = 0x5A179C3Du;
    for (auto& s : noise_burst.samples) {
        lfsr = lfsr * 1664525u + 1013904223u;
        const float re = (static_cast<float>((lfsr >> 8) & 0xFFFFu) / 32768.0f - 1.0f) * 0.05f;
        lfsr = lfsr * 1664525u + 1013904223u;
        s = ComplexF{re, (static_cast<float>((lfsr >> 8) & 0xFFFFu) / 32768.0f - 1.0f) * 0.05f};
    }
    const auto noise_res = demod->analyze(noise_burst, {{"chan", "11"}});
    ASSERT_TRUE(noise_res.has_value());
    EXPECT_FALSE(noise_res->pass);

    static constexpr int kPn0[32] = {1,  1,  -1, 1,  1,  -1, -1, 1,  1,  1, -1, -1, -1, -1, 1,  1,
                                     -1, 1,  -1, 1,  -1, -1, 1,  -1, -1, -1, 1, -1, 1,  1,  1, -1};
    constexpr std::size_t kSyms = 24, kSps2Tc = 16;
    const std::size_t n_iq = kSyms * 16 * kSps2Tc + 64;
    CalibratedIqBurst oqpsk = noise_burst;
    oqpsk.meta.samples_per_channel = n_iq;
    oqpsk.meta.sample_rate_hz = 16.0e6;
    oqpsk.samples.assign(n_iq, ComplexF{0.0f, 0.0f});
    for (std::size_t sym = 0; sym < kSyms; ++sym) {
        for (std::size_t m = 0; m < 16; ++m) {
            const float a = static_cast<float>(kPn0[2 * m]) * 0.2f, b = static_cast<float>(kPn0[2 * m + 1]) * 0.2f;
            const std::size_t i0 = 16 + (sym * 16 + m) * kSps2Tc;
            for (std::size_t k = 0; k < kSps2Tc; ++k) {
                const float hs = static_cast<float>(std::sin(std::numbers::pi * (k + 0.5) / kSps2Tc));
                oqpsk.samples[i0 + k] += ComplexF{a * hs, 0.0f};
                oqpsk.samples[i0 + (kSps2Tc / 2) + k] += ComplexF{0.0f, b * hs};
            }
        }
    }
    const auto oq_res = demod->analyze(oqpsk, {{"chan", "11"}, {"require_mod", "1"}});
    ASSERT_TRUE(oq_res && oq_res->pass);

    oqpsk.samples.insert(oqpsk.samples.end(), 2000, ComplexF{0.0f, 0.0f});
    oqpsk.samples.insert(oqpsk.samples.end(), oqpsk.samples.begin(), oqpsk.samples.begin() + static_cast<std::ptrdiff_t>(n_iq));
    oqpsk.meta.samples_per_channel = oqpsk.samples.size();
    const auto moq_res = demod->analyze(oqpsk, {{"chan", "11"}, {"require_mod", "1"}});
    ASSERT_TRUE(moq_res && moq_res->pass);
    EXPECT_LT(ASTROLABE_EXPECT_METRIC(moq_res, "EVM_RMS_PCT"), 5.0);
#endif
}

TEST(CalibrationAndLoggerUnitTest, CoversSqliteStoreVersionsSaturationCeilingsAndLogLevels) {
    const auto tmp = std::filesystem::temp_directory_path() / "astrolabe_unit_cal_store";
    std::filesystem::create_directories(tmp);
    const auto db_path = (tmp / "unit_cal.db").string();
    std::filesystem::remove(db_path);

    // 1. Uninitialized SqliteCalibrationStore rejects operations with StorageError
    SqliteCalibrationStore store(db_path);
    EXPECT_FALSE(store.save_and_activate("virtual_usrp", "S1", "m1", "kv_v1", "freq_ppm=1").has_value());
    EXPECT_FALSE(store.load_active("virtual_usrp", "S1").has_value());
    EXPECT_FALSE(store.list_versions("virtual_usrp", "S1").has_value());
    EXPECT_FALSE(store.list_records("virtual_usrp", "S1").has_value());
    EXPECT_FALSE(store.activate_version("virtual_usrp", "S1", 1).has_value());

    // 2. Multi-version lifecycle: save_and_activate -> list_versions -> list_records -> activate_version
    ASSERT_TRUE(store.initialize().has_value());
    const auto v1 = store.save_and_activate("virtual_usrp", "S1", "m1", "kv_v1", "freq_ppm=1.0");
    const auto v2 = store.save_and_activate("virtual_usrp", "S1", "m1", "kv_v1", "freq_ppm=2.5");
    ASSERT_TRUE(v1.has_value() && v2.has_value());
    EXPECT_EQ(*v1, 1u);
    EXPECT_EQ(*v2, 2u);

    const auto vers = store.list_versions("virtual_usrp", "S1");
    ASSERT_TRUE(vers.has_value());
    ASSERT_EQ(vers->size(), 2u);
    EXPECT_EQ((*vers)[0], 1u);
    EXPECT_EQ((*vers)[1], 2u);

    const auto recs = store.list_records("virtual_usrp", "S1");
    ASSERT_TRUE(recs.has_value());
    ASSERT_EQ(recs->size(), 2u);
    EXPECT_EQ((*recs)[0].version, 2u);
    EXPECT_TRUE((*recs)[0].is_active);
    EXPECT_EQ((*recs)[1].version, 1u);
    EXPECT_FALSE((*recs)[1].is_active);

    const auto act1 = store.activate_version("virtual_usrp", "S1", 1);
    ASSERT_TRUE(act1.has_value());
    EXPECT_EQ(act1->version, 1u);
    EXPECT_TRUE(act1->is_active);
    EXPECT_FALSE(store.activate_version("virtual_usrp", "S1", 999).has_value());
    std::filesystem::remove_all(tmp);
}

TEST(CalibrationAndLoggerUnitTest, VirtualCalibratorSaturationCeilingsIqDcAndLogLevels) {
    hal::VirtualHardwareCalibrator cal("virtual_usrp");
    const CalibrationPoint p1{.type = CalEntryType::RxPower, .channel = 0, .freq_hz = 5.18e9,
                              .gain_db = 20.0, .reference_value = 0.0, .measured_value = -3.0};
    const CalibrationPoint p2{.type = CalEntryType::RxPower, .channel = 0, .freq_hz = 5.18e9,
                              .gain_db = 30.0, .reference_value = 0.0, .measured_value = -3.1};
    const CalibrationPoint p3{.type = CalEntryType::RxPower, .channel = 0, .freq_hz = 5.18e9,
                              .gain_db = 40.0, .reference_value = 0.0, .measured_value = -9.1};
    ASSERT_TRUE(cal.record_point_with_status(p1).has_value());
    ASSERT_TRUE(cal.record_point_with_status(p2).has_value());
    const auto st3 = cal.record_point_with_status(p3);
    ASSERT_TRUE(st3 && !st3->recorded && st3->gain_saturated && st3->max_linear_gain_db.has_value());
    EXPECT_NEAR(*st3->max_linear_gain_db, 30.0, 1e-6);

    ASSERT_TRUE(cal.record_point(CalibrationPoint{.type = CalEntryType::TxPower, .channel = 0, .freq_hz = 5.18e9,
                                                  .gain_db = 50.0, .reference_value = 0.0, .measured_value = -1.0}).has_value());
    const auto tx_ceil = cal.mark_gain_saturated(RfDirection::Tx, 0, 5.18e9, 60.0);
    ASSERT_TRUE(tx_ceil.has_value());
    EXPECT_NEAR(*tx_ceil, 50.0, 1e-6);

    ASSERT_TRUE(cal.record_point(CalibrationPoint{.type = CalEntryType::RxIqDc, .channel = 1, .freq_hz = 5.18e9,
                                                  .reference_value = 0.001, .measured_value = -0.002,
                                                  .extra_a = 0.01, .extra_b = 0.02}).has_value());
    ASSERT_TRUE(cal.record_point(CalibrationPoint{.type = CalEntryType::TxIqDc, .channel = 1, .freq_hz = 5.18e9,
                                                  .reference_value = -0.001, .measured_value = 0.002,
                                                  .extra_a = -0.01, .extra_b = 0.03}).has_value());

    const auto blob = cal.serialize_payload();
    ASSERT_TRUE(blob.has_value());
    hal::VirtualHardwareCalibrator cal2("virtual_usrp");
    ASSERT_TRUE(cal2.load_baseline_payload(*blob).has_value());
    const auto snap = cal2.compile_snapshot(7, *blob, {}, "DEFAULT");
    ASSERT_TRUE(snap.has_value());
    EXPECT_NE((*snap)->summary().find("ver=7,backend=virtual_usrp"), std::string::npos);
    EXPECT_FALSE(cal2.load_baseline_payload("corrupt_line_without_equals").has_value());

    EXPECT_EQ(*AsyncLogger::parse_level("debug"), LogLevel::Debug);
    EXPECT_EQ(*AsyncLogger::parse_level("INFO"), LogLevel::Info);
    EXPECT_EQ(*AsyncLogger::parse_level("warning"), LogLevel::Warn);
    EXPECT_EQ(*AsyncLogger::parse_level("ERR"), LogLevel::Error);
    EXPECT_FALSE(AsyncLogger::parse_level("VERBOSE").has_value());
    EXPECT_EQ(AsyncLogger::level_to_string(LogLevel::Warn), "WARN");
}

} // namespace
} // namespace astrolabe::test
