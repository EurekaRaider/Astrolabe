#include "../test_utils.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/core/fixture_loss.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/fir_filter.hpp>
#include <astrolabe/dsp/rational_resampler.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/dsp/spectrum_stitcher.hpp>
#include <astrolabe/plugin/scpi_param_rule.hpp>
#include <astrolabe/hal/hal_common.hpp>
#include <astrolabe/hal/linear_cal_codec.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <limits>
#include <memory>
#include <numbers>
#include <span>
#include <string>
#include <vector>

namespace {

TEST(DspAndCalTablesTest, FftBackendsPowerOfTwoAndBluestein) {
    constexpr std::size_t kN = 1024;
    std::vector<astrolabe::ComplexF> iq(kN);
    for (std::size_t i = 0; i < kN; ++i) {
        const double ph = 2.0 * std::numbers::pi * 17.0 * static_cast<double>(i) / kN;
        iq[i] = astrolabe::ComplexF(static_cast<float>(2.0 * std::cos(ph)),
                                    static_cast<float>(2.0 * std::sin(ph)));
    }
    const auto stats = astrolabe::dsp::compute_power_stats_mw(iq);
    EXPECT_NEAR(stats.mean_mw, 4.0, 1e-3);
    EXPECT_NEAR(stats.peak_mw, 4.0, 1e-3);

    auto fft = astrolabe::dsp::create_default_fft_backend();
#if defined(ASTROLABE_HAS_FFTW3)
    EXPECT_EQ(astrolabe::dsp::default_fft_backend_name(), "FFTW3-Single-SIMD");
    EXPECT_EQ(fft->name(), "FFTW3-Single-SIMD");
#elif defined(__APPLE__)
    EXPECT_EQ(astrolabe::dsp::default_fft_backend_name(), "Apple-Accelerate-vDSP");
    EXPECT_EQ(fft->name(), "Apple-Accelerate-vDSP");
#else
    EXPECT_EQ(astrolabe::dsp::default_fft_backend_name(), "Native-Radix2-Bluestein");
    EXPECT_EQ(fft->name(), "Native-Radix2-Bluestein");
#endif
    std::vector<astrolabe::ComplexF> spec(kN), recon(kN);
    ASSERT_TRUE(fft->forward(iq, spec).has_value());
    EXPECT_GT(std::abs(spec[17]), 2000.0f);
    ASSERT_TRUE(fft->inverse(spec, recon).has_value());
    EXPECT_LT(std::abs(recon[10] - iq[10]), 1e-3f);

    std::vector<astrolabe::ComplexF> np2(120, {1.0f, 0.0f}), np2_out(120);
    ASSERT_TRUE(fft->forward(np2, np2_out).has_value());
    EXPECT_NEAR(np2_out[0].real(), 120.0f, 1e-2f);

    auto native_fft = astrolabe::dsp::create_fft_backend_by_name("native");
    ASSERT_NE(native_fft, nullptr);
    EXPECT_FALSE(native_fft->forward({}, np2_out).has_value());
    for (const char* bname : {"vdsp", "fftw3"}) {
        auto cand = astrolabe::dsp::create_fft_backend_by_name(bname);
        if (!cand) continue;
        for (std::size_t len : {std::size_t{256}, std::size_t{73}}) {
            std::vector<astrolabe::ComplexF> x(len), y_nat(len), y_cand(len), inv_cand(len);
            for (std::size_t i = 0; i < len; ++i) {
                x[i] = {std::cos(0.31f * static_cast<float>(i)),
                        std::sin(0.17f * static_cast<float>(i))};
            }
            ASSERT_TRUE(native_fft->forward(x, y_nat).has_value());
            ASSERT_TRUE(cand->forward(x, y_cand).has_value());
            ASSERT_TRUE(cand->inverse(y_cand, inv_cand).has_value());
            for (std::size_t i = 0; i < len; ++i) {
                EXPECT_LT(std::abs(y_nat[i] - y_cand[i]), 2e-3f);
                EXPECT_LT(std::abs(inv_cand[i] - x[i]), 2e-3f);
            }
        }
    }
}

TEST(DspAndCalTablesTest, SimdKernelsFirRrcAnd32xResampler) {
    for (std::size_t len : {std::size_t{0}, std::size_t{1}, std::size_t{3}, std::size_t{5},
                            std::size_t{7}, std::size_t{15}, std::size_t{1027}}) {
        std::vector<astrolabe::ComplexF> v_simd(len);
        std::vector<float> win(len);
        for (std::size_t i = 0; i < len; ++i) {
            v_simd[i] = {0.7f * static_cast<float>(static_cast<int>(i % 11) - 5),
                         -0.4f * static_cast<float>(static_cast<int>(i % 7) - 3)};
            win[i] = 0.25f + 0.05f * static_cast<float>(i % 9);
        }
        auto v_scal = v_simd;
        EXPECT_NEAR(astrolabe::dsp::compute_power_stats_mw(v_simd).mean_mw,
                    astrolabe::dsp::compute_power_stats_mw_scalar(v_scal).mean_mw, 1e-4);
        std::vector<astrolabe::ComplexF> w_simd(len), w_scal(len);
        astrolabe::dsp::apply_real_window(v_simd, win, w_simd);
        astrolabe::dsp::apply_real_window_scalar(v_scal, win, w_scal);
        astrolabe::dsp::apply_rx_linear_cal_inplace(v_simd, {0.12f, -0.09f}, 1.03f, -0.15f, 0.22f, 0.97f);
        astrolabe::dsp::apply_rx_linear_cal_inplace_scalar(v_scal, {0.12f, -0.09f}, 1.03f, -0.15f, 0.22f, 0.97f);
        for (std::size_t i = 0; i < len; ++i) {
            EXPECT_LT(std::abs(w_simd[i] - w_scal[i]), 1e-5f);
            EXPECT_LT(std::abs(v_simd[i] - v_scal[i]), 1e-5f);
        }
    }

    for (float t : astrolabe::dsp::build_rrc_taps(4, 0.0, 6)) EXPECT_TRUE(std::isfinite(t));
    for (float t : astrolabe::dsp::build_rrc_taps(4, 0.25, 8)) EXPECT_TRUE(std::isfinite(t));
    EXPECT_FALSE(astrolabe::dsp::build_rrc_taps(0, 0.5, 0).empty());

    std::vector<astrolabe::ComplexF> impulse(5, {0.0f, 0.0f});
    impulse[2] = {1.0f, 0.0f};
    auto y = astrolabe::dsp::convolve_same_real_fir(impulse, std::vector<float>{1.0f, 2.0f, 3.0f});
    ASSERT_EQ(y.size(), 5u);
    EXPECT_NEAR(y[1].real(), 1.0f, 1e-6f);
    EXPECT_NEAR(y[3].real(), 3.0f, 1e-6f);

    std::vector<astrolabe::ComplexF> in(32768);
    for (std::size_t i = 0; i < in.size(); ++i) {
        const double ph = 2.0 * std::numbers::pi * 300.0e3 * static_cast<double>(i) / 61.44e6;
        in[i] = {static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph))};
    }
    auto out = astrolabe::dsp::resample_iq(in, 61.44e6, 1.92e6);
    ASSERT_TRUE(out.has_value() && out->size() > 512u);
    const auto mid = std::span<const astrolabe::ComplexF>(*out).subspan(128, out->size() - 256);
    EXPECT_NEAR(10.0 * std::log10(astrolabe::dsp::compute_power_stats_mw(mid).mean_mw), 0.0, 0.10);
}

TEST(DspAndCalTablesTest, SegmentedSpectrumPlannerBinCenterAndNanGuards) {
    auto p2 = astrolabe::dsp::SegmentedSpectrumStitcher::plan_segments(5.210e9, 80e6, 40e6, 61.44e6, 100e3);
    ASSERT_TRUE(p2.has_value());
    ASSERT_EQ(p2->segments.size(), 2u);
    EXPECT_LT(p2->segments[0].center_freq_hz, 5.210e9);
    EXPECT_GT(p2->segments[1].center_freq_hz, 5.210e9);

    auto p6 = astrolabe::dsp::SegmentedSpectrumStitcher::plan_segments(5.210e9, 240e6, 40e6, 61.44e6, 100e3);
    ASSERT_TRUE(p6.has_value());
    EXPECT_EQ(p6->segments.size(), 6u);

    auto fft = astrolabe::dsp::create_default_fft_backend();
    std::vector<astrolabe::ComplexF> nan_iq(64, {0.1f, 0.0f});
    nan_iq[10] = {std::numeric_limits<float>::quiet_NaN(), 0.0f};
    EXPECT_FALSE(astrolabe::dsp::SegmentedSpectrumStitcher::compute_segment_psd_dbm(
                     nan_iq, 5.18e9, 20e6, 64, *fft)
                     .has_value());

    constexpr double kFcHz = 5.18e9, kFsHz = 20.0e6;
    constexpr std::size_t kN = 1024;
    const double df_hz = kFsHz / static_cast<double>(kN);
    const double tone_off_hz = 100.0 * df_hz;
    std::vector<astrolabe::ComplexF> tone(kN);
    for (std::size_t i = 0; i < kN; ++i) {
        const double ph = 2.0 * std::numbers::pi * tone_off_hz * static_cast<double>(i) / kFsHz;
        tone[i] = {static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph))};
    }
    auto plan = astrolabe::dsp::SegmentedSpectrumStitcher::plan_segments(kFcHz, kFsHz, kFsHz, kFsHz, 1.5 * df_hz);
    ASSERT_TRUE(plan.has_value());
    auto psd = astrolabe::dsp::SegmentedSpectrumStitcher::compute_segment_psd_dbm(tone, kFcHz, kFsHz, plan->fft_size, *fft);
    ASSERT_TRUE(psd.has_value());
    auto stitched = astrolabe::dsp::SegmentedSpectrumStitcher::stitch(*plan, {*psd});
    ASSERT_TRUE(stitched.has_value());
    const auto max_it = std::max_element(stitched->power_dbm.begin(), stitched->power_dbm.end());
    const auto pk_idx = static_cast<std::size_t>(max_it - stitched->power_dbm.begin());
    EXPECT_NEAR(stitched->start_freq_hz + static_cast<double>(pk_idx) * stitched->bin_spacing_hz,
                kFcHz + tone_off_hz, 0.25 * stitched->bin_spacing_hz);
}

TEST(DspAndCalTablesTest, SqliteCalibrationStoreVersionsAndFixtureIsolation) {
    const astrolabe::test::ScopedTempPath tmp_guard("astrolabe_unit_cal.db");
    astrolabe::SqliteCalibrationStore store(tmp_guard.string());
    ASSERT_TRUE(store.initialize().has_value());
    ASSERT_EQ(*store.save_and_activate("virtual_x410", "SN001", "m", "kv", "rx=5e9,30,1.5"), 1u);
    ASSERT_EQ(*store.save_and_activate("virtual_x410", "SN001", "m", "kv", "rx=5e9,30,2.5"), 2u);
    EXPECT_EQ((*store.load_active("virtual_x410", "SN001"))->version, 2u);
    EXPECT_EQ(store.activate_version("virtual_x410", "SN001", 1)->version, 1u);

    ASSERT_TRUE(store.upsert_fixture_loss({"PORT1", "DEFAULT", 5.18e9, 1.75}).has_value());
    const std::vector<astrolabe::FixturePathLossPoint> jig_a_pts{
        {"PORT1", "JIG_A", 2.4e9, 1.0}, {"PORT1", "JIG_A", 5.0e9, 2.0}, {"PORT1", "JIG_A", 6.0e9, 4.0}};
    ASSERT_TRUE(store.replace_fixture_losses("PORT1", "JIG_A", jig_a_pts).has_value());
    const std::vector<astrolabe::FixturePathLossPoint> jig_b_pts{{"VSG1", "JIG_B", 5.0e9, 3.5}};
    ASSERT_TRUE(store.upsert_fixture_losses(jig_b_pts).has_value());
    ASSERT_TRUE(store.set_active_fixture("JIG_A").has_value());
    EXPECT_EQ(*store.get_active_fixture(), "JIG_A");
    EXPECT_EQ(store.list_fixtures()->size(), 3u);

    const auto ja = *store.load_fixture_losses("", "JIG_A");
    EXPECT_NEAR(astrolabe::interpolate_channel_fixture_loss_db(ja, 5.5e9, 0, astrolabe::RfDirection::Rx), 3.0, 1e-6);
    const auto jb = *store.load_fixture_losses("", "JIG_B");
    EXPECT_NEAR(astrolabe::interpolate_channel_fixture_loss_db(jb, 5.0e9, 0, astrolabe::RfDirection::Tx), 3.5, 1e-6);
    EXPECT_NEAR(astrolabe::interpolate_channel_fixture_loss_db(jb, 5.0e9, 0, astrolabe::RfDirection::Rx), 0.0, 1e-6);

    EXPECT_FALSE(store.upsert_fixture_loss({"PORT1", "DEFAULT", -1.0, 1.0}).has_value());
    const std::vector<astrolabe::FixturePathLossPoint> mismatch_pts{{"PORT2", "DEFAULT", 2.4e9, 1.0}};
    EXPECT_FALSE(store.replace_fixture_losses("PORT1", "DEFAULT", mismatch_pts).has_value());
}

TEST(DspAndCalTablesTest, LinearCalCodecRagged2dBisectionAndOrderIndependentIqDc) {
    using namespace astrolabe::hal;
    LinearIqCalState cal_st;
    (void)apply_cal_point_to_state(
        cal_st, {.type = astrolabe::CalEntryType::RxPower, .channel = 0, .freq_hz = 2.4e9,
                 .gain_db = 20.0, .reference_value = -10.0, .measured_value = -11.0});
    (void)apply_cal_point_to_state(
        cal_st, {.type = astrolabe::CalEntryType::RxPower, .channel = 0, .freq_hz = 2.4e9,
                 .gain_db = 40.0, .reference_value = -10.0, .measured_value = -13.0});
    (void)apply_cal_point_to_state(
        cal_st, {.type = astrolabe::CalEntryType::RxPower, .channel = 1, .freq_hz = 2.4e9,
                 .gain_db = 20.0, .reference_value = -10.0, .measured_value = -15.0});
    const auto parsed = parse_linear_iq_cal_state(serialize_linear_iq_cal_state(cal_st));
    ASSERT_TRUE(parsed.has_value());
    EXPECT_NEAR(interpolate_cal_table_2d(parsed->rx_table, 2.4e9, 30.0, 0), 2.0, 1e-6);
    EXPECT_NEAR(interpolate_cal_table_2d(parsed->rx_table, 2.4e9, 20.0, 1), 5.0, 1e-6);
    EXPECT_FALSE(parse_linear_iq_cal_state("rx=corrupt_not_a_number\n").has_value());

    std::vector<CalPoint2D> ragged = {
        {2.4e9, 30.0, 1.0, 0}, {2.4e9, 50.0, 1.0, 0}, {2.4e9, 60.0, 1.0, 0},
        {5.8e9, 30.0, 4.0, 0}, {5.8e9, 50.0, 4.0, 0},
    };
    const auto r_idx = IndexedCalTable2D::build(ragged);
    EXPECT_NEAR(r_idx.interpolate(5.8e9, 60.0, 0), 4.0, 1e-9);
    EXPECT_NEAR(r_idx.interpolate(4.1e9, 55.0, 0), 2.5, 1e-9);

    std::vector<CalPoint2D> steep = {{5.18e9, 50.0, +0.6, 0}, {5.18e9, 50.5, -0.6, 0}};
    const double eff_off = resolve_calibrated_tx_gain_offset_db(steep, 5.18e9, 50.2, 0.0, 89.75, 0);
    const double g_star = 50.2 + eff_off;
    EXPECT_LT(std::abs(g_star - 50.2 - interpolate_cal_table_2d(steep, 5.18e9, g_star, 0)), 1e-4);

    std::vector<CalPoint2D> pts;
    std::vector<CalGainCeiling> ceils;
    EXPECT_FALSE(check_and_upsert_cal_gain_point(pts, ceils, {5.18e9, 30.0, 2.0, 0}).gain_saturated);
    EXPECT_FALSE(check_and_upsert_cal_gain_point(pts, ceils, {5.18e9, 40.0, 2.0, 0}).gain_saturated);
    const auto sat = check_and_upsert_cal_gain_point(pts, ceils, {5.18e9, 50.0, 7.0, 0});
    ASSERT_TRUE(sat.gain_saturated && sat.max_linear_gain_db.has_value());
    EXPECT_NEAR(*IndexedGainCeilingTable::build(ceils).lookup(5.18e9, 0), 40.0, 1e-9);
    EXPECT_FALSE(check_and_upsert_cal_gain_point(pts, ceils, {5.18e9, 50.0, 2.1, 0}).gain_saturated);
    EXPECT_FALSE(lookup_linear_max_gain_db(ceils, 5.18e9, 0).has_value());
}

TEST(DspAndCalTablesTest, SegmentedSpectrumEvenFftMultiSegmentEdgeBins) {
    auto plan = astrolabe::dsp::SegmentedSpectrumStitcher::plan_segments(
        1.0e9, 200.0e6, 50.0e6, 50.0e6, 300.0e3);
    ASSERT_TRUE(plan.has_value()) << plan.error().message;
    ASSERT_EQ(plan->segments.size(), 4u);

    auto fft = astrolabe::dsp::create_default_fft_backend();
    std::vector<astrolabe::dsp::SegmentPsd> psds;
    psds.reserve(plan->segments.size());
    const std::vector<astrolabe::ComplexF> iq(plan->fft_size, {0.25f, 0.0f});
    for (const auto& seg : plan->segments) {
        auto psd = astrolabe::dsp::SegmentedSpectrumStitcher::compute_segment_psd_dbm(
            iq, seg.center_freq_hz, seg.sample_rate_hz, plan->fft_size, *fft);
        ASSERT_TRUE(psd.has_value()) << psd.error().message;
        psds.push_back(std::move(*psd));
    }
    auto stitched = astrolabe::dsp::SegmentedSpectrumStitcher::stitch(*plan, psds);
    ASSERT_TRUE(stitched.has_value()) << stitched.error().message;
    EXPECT_EQ(stitched->stitched_segments, 4u);
    EXPECT_EQ(stitched->power_dbm.size(), 1024u);
}

TEST(DspAndCalTablesTest, MultiBandCeilingIsolationChannel0IsolationAndFixtureDedup) {
    using namespace astrolabe::hal;
    const std::vector<CalPoint2D> multi_band = {
        {2.4e9, 30.0, 1.0, 0}, {2.4e9, 40.0, 1.0, 0},
        {3.6e9, 30.0, 1.5, 0}, {3.6e9, 50.0, 1.5, 0},
        {5.8e9, 30.0, 2.0, 0}, {5.8e9, 60.0, 2.0, 0},
    };
    const auto cal_idx = IndexedCalTable2D::build(multi_band);
    const std::vector<CalGainCeiling> ceils = {{2.4e9, 40.0, 0}, {3.6e9, 50.0, 0}};
    const auto ceil_tbl = IndexedGainCeilingTable::build(ceils, &cal_idx);

    ASSERT_TRUE(ceil_tbl.lookup(2.4e9, 0).has_value());
    EXPECT_NEAR(*ceil_tbl.lookup(2.4e9, 0), 40.0, 1e-9);
    ASSERT_TRUE(ceil_tbl.lookup(3.0e9, 0).has_value());
    EXPECT_NEAR(*ceil_tbl.lookup(3.0e9, 0), 45.0, 1e-9);
    ASSERT_TRUE(ceil_tbl.lookup(3.7e9, 0).has_value());
    EXPECT_NEAR(*ceil_tbl.lookup(3.7e9, 0), 50.0, 1e-9);
    EXPECT_FALSE(ceil_tbl.lookup(5.8e9, 0).has_value());
    EXPECT_FALSE(ceil_tbl.lookup(5.75e9, 0).has_value());
    EXPECT_FALSE(ceil_tbl.lookup(6.2e9, 0).has_value());

    // Channel 1+ calibration must NEVER cross-contaminate uncalibrated channel 0.
    const auto ch1_only = IndexedCalTable2D::build({{5.18e9, 30.0, 5.0, 1}});
    EXPECT_NEAR(ch1_only.interpolate(5.18e9, 30.0, 1), 5.0, 1e-9);
    EXPECT_NEAR(ch1_only.interpolate(5.18e9, 30.0, 0), 0.0, 1e-9);
    EXPECT_NEAR(ch1_only.interpolate(5.18e9, 30.0, 2), 0.0, 1e-9);

    // Duplicate fixture loss frequencies must deterministically resolve last-wins.
    const std::vector<astrolabe::FixturePathLossPoint> dup_fix = {
        {"PORT1", "DEFAULT", 5.0e9, 1.0},
        {"PORT1", "DEFAULT", 5.0e9, 3.5},
        {"PORT1", "DEFAULT", 6.0e9, 5.5},
    };
    const astrolabe::IndexedFixtureLossTable fix_tbl(dup_fix);
    EXPECT_NEAR(fix_tbl.lookup_port_db(5.0e9, "PORT1", "DEFAULT"), 3.5, 1e-9);
    EXPECT_NEAR(fix_tbl.lookup_port_db(5.5e9, "PORT1", "DEFAULT"), 4.5, 1e-9);
}

TEST(DspAndCalTablesTest, CommonVsgConfigRejectsNonFiniteOrOutOfRangeSampleRate) {
    astrolabe::HardwareCapabilities caps;
    caps.model_name = "Virtual USRP B200";
    caps.num_tx_channels = 1;
    caps.min_freq_hz = 70e6;
    caps.max_freq_hz = 6.0e9;
    caps.max_sample_rate_hz = 61.44e6;

    astrolabe::VsgConfig cfg;
    cfg.center_freq_hz = 2.4e9;
    cfg.power_dbm = -10.0;

    auto make_wf = [](double srate_hz) {
        auto wf = std::make_shared<astrolabe::IdealBasebandWaveform>();
        wf->num_channels = 1;
        wf->sample_rate_hz = srate_hz;
        wf->samples.assign(64, {1.0f, 0.0f});
        return wf;
    };

    for (double bad_fs : {std::numeric_limits<double>::quiet_NaN(),
                          std::numeric_limits<double>::infinity(),
                          -std::numeric_limits<double>::infinity(), -1.0, 1.1e11}) {
        const auto res = astrolabe::hal::validate_common_vsg_config(caps, make_wf(bad_fs), cfg, false);
        ASSERT_FALSE(res.has_value());
        EXPECT_EQ(res.error().code, astrolabe::ErrorCode::InvalidArgument);
    }
    EXPECT_TRUE(astrolabe::hal::validate_common_vsg_config(caps, make_wf(0.0), cfg, false).has_value());
    EXPECT_TRUE(astrolabe::hal::validate_common_vsg_config(caps, make_wf(160e6), cfg, false).has_value());
    const auto uhd_over = astrolabe::hal::validate_common_vsg_config(caps, make_wf(160e6), cfg, true);
    ASSERT_FALSE(uhd_over.has_value());
    EXPECT_EQ(uhd_over.error().code, astrolabe::ErrorCode::HardwareCapabilityExceeded);

    // Non-finite TX IQ samples must be rejected before scaling or DAC streaming.
    for (float bad_iq : {std::numeric_limits<float>::quiet_NaN(),
                         std::numeric_limits<float>::infinity()}) {
        auto wf_bad = make_wf(20e6);
        wf_bad->samples[17] = {bad_iq, 0.0f};
        const auto iq_res = astrolabe::hal::validate_common_vsg_config(caps, wf_bad, cfg, true);
        ASSERT_FALSE(iq_res.has_value());
        EXPECT_EQ(iq_res.error().code, astrolabe::ErrorCode::InvalidArgument);
    }
}

TEST(DspAndCalTablesTest, SimdPowerOverflowFallbackAndBurstBounds) {
    // 1. SIMD float32 chunk-sum overflow must fall back to scalar double accumulation.
    const std::vector<astrolabe::ComplexF> huge_iq(64, {1e19f, 0.0f});
    const auto p_simd = astrolabe::dsp::compute_power_stats_mw(huge_iq);
    const auto p_scal = astrolabe::dsp::compute_power_stats_mw_scalar(huge_iq);
    EXPECT_TRUE(std::isfinite(p_simd.mean_mw) && std::isfinite(p_simd.peak_mw));
    EXPECT_NEAR(p_simd.mean_mw, p_scal.mean_mw, p_scal.mean_mw * 1e-5);
    EXPECT_NEAR(p_simd.peak_mw, p_scal.peak_mw, p_scal.peak_mw * 1e-5);

    const std::vector<astrolabe::ComplexF> huge_iq2(32, {1e18f, 1e18f});
    const auto p2_simd = astrolabe::dsp::compute_power_stats_mw(huge_iq2);
    const auto p2_scal = astrolabe::dsp::compute_power_stats_mw_scalar(huge_iq2);
    EXPECT_TRUE(std::isfinite(p2_simd.mean_mw) && std::isfinite(p2_simd.peak_mw));
    EXPECT_NEAR(p2_simd.mean_mw, p2_scal.mean_mw, p2_scal.mean_mw * 1e-5);

    // 2. detect_power_burst must sanitize NaN rel_threshold and avoid post_margin wraparound.
    std::vector<astrolabe::ComplexF> burst(128, {0.0f, 0.0f});
    for (std::size_t i = 40; i < 80; ++i) burst[i] = {1.0f, 0.0f};
    for (std::size_t pm : {std::numeric_limits<std::size_t>::max() - 4,
                           std::numeric_limits<std::size_t>::max() - 60}) {
        const auto b_ovf = astrolabe::dsp::detect_power_burst(
            burst, 8, std::numeric_limits<double>::quiet_NaN(), 0, pm);
        EXPECT_EQ(b_ovf.start, 33u);
        EXPECT_EQ(b_ovf.start + b_ovf.count, burst.size());
    }

    // 3. LinearHardwareCalibrator must filter NaN fixture rows before sorting.
    const astrolabe::hal::LinearHardwareCalibrator cal("virtual", "virtual:x410");
    const std::vector<astrolabe::FixturePathLossPoint> dirty_losses = {
        {"PORT1", "DEFAULT", std::numeric_limits<double>::quiet_NaN(), 2.0},
        {"PORT1", "DEFAULT", 2.4e9, 4.5},
        {"PORT1", "DEFAULT", 5.0e9, std::numeric_limits<double>::quiet_NaN()},
    };
    const auto snap = cal.make_default_snapshot(dirty_losses, "DEFAULT");
    ASSERT_NE(snap, nullptr);
    EXPECT_NEAR(snap->lookup_port_fixture_loss_db(2.4e9, "PORT1", "DEFAULT"), 4.5, 1e-9);
}

TEST(DspAndCalTablesTest, FixtureDupParityOddStitchAndParamRuleQuery) {
    // 3. interpolate_port_fixture_loss_db must match IndexedFixtureLossTable last-wins on duplicates.
    const std::vector<astrolabe::FixturePathLossPoint> dups = {
        {"PORT1", "DEFAULT", 2.0e9, 1.0}, {"PORT1", "DEFAULT", 2.0e9, 3.0},
        {"PORT1", "DEFAULT", 4.0e9, 2.0}, {"PORT1", "DEFAULT", 4.0e9, 5.0},
    };
    const astrolabe::IndexedFixtureLossTable idx(dups);
    for (double f : {1.5e9, 2.0e9, 3.0e9, 4.0e9, 5.0e9}) {
        EXPECT_NEAR(astrolabe::interpolate_port_fixture_loss_db(dups, f, "PORT1", "DEFAULT"),
                    idx.lookup_port_db(f, "PORT1", "DEFAULT"), 1e-9);
    }

    // 4. Odd fft_size spectrum stitching aligns bin 0 at center - (fft_size / 2) * df.
    astrolabe::dsp::SpectrumSegmentPlan plan;
    plan.center_freq_hz = 1.0e9;
    plan.total_span_hz = 4.0e6;
    plan.start_freq_hz = 1.0e9 - 2.0e6;
    plan.bin_spacing_hz = 100e3;
    plan.rbw_hz = 150e3;
    plan.fft_size = 101;
    plan.segments.push_back({1.0e9, 10.1e6, 1.0e9 - 2.0e6, 1.0e9 + 2.0e6, false});
    astrolabe::dsp::SegmentPsd spsd{1.0e9, 10.1e6, 100e3, 150e3, std::vector<float>(101, -90.0f)};
    spsd.power_dbm[50] = -10.0f; // exact DC bin for odd 101-pt fftshift
    const auto stitched = astrolabe::dsp::SegmentedSpectrumStitcher::stitch(plan, {spsd});
    ASSERT_TRUE(stitched.has_value());
    const std::size_t dc_idx = static_cast<std::size_t>(
        std::llround((1.0e9 - stitched->start_freq_hz) / stitched->bin_spacing_hz));
    ASSERT_LT(dc_idx, stitched->power_dbm.size());
    EXPECT_NEAR(stitched->power_dbm[dc_idx], -10.0f, 1e-4f);

    // 5. apply_scpi_param_rules query prioritizes explicit key over cc0. alias & normalizes case.
    const std::array<astrolabe::ScpiParamRule, 1> rules{{{"BW", " BW ", "", "5"}}};
    const std::vector<std::string> sub{"BW"};
    std::optional<std::string> qout;
    astrolabe::ParameterMap pm = {{"bw", "10"}, {"cc0.bw", "20"}};
    ASSERT_TRUE(astrolabe::apply_scpi_param_rules(rules, sub, {}, true, pm, qout).value_or(false));
    EXPECT_EQ(qout, std::optional<std::string>("10"));
    astrolabe::ParameterMap pm_cc0 = {{"cc0.bw", "20"}};
    qout.reset();
    ASSERT_TRUE(astrolabe::apply_scpi_param_rules(rules, sub, {}, true, pm_cc0, qout).value_or(false));
    EXPECT_EQ(qout, std::optional<std::string>("20"));
}

} // namespace
