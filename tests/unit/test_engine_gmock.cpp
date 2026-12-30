#include "../test_utils.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/hal/rf_device.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <thread>
#include <vector>

namespace astrolabe::test {
namespace {

using ::testing::_;
using ::testing::Invoke;
using ::testing::NiceMock;
using ::testing::Return;
using ::testing::ReturnRef;

class DummyCalSnapshot final : public ICalibrationSnapshot {
public:
    explicit DummyCalSnapshot(std::uint64_t ver = 0) : ver_(ver) {}
    [[nodiscard]] std::uint64_t version() const noexcept override { return ver_; }
    [[nodiscard]] std::string backend_type() const override { return "mock_rf"; }
    [[nodiscard]] std::string model_type() const override { return "MockRF"; }
    [[nodiscard]] std::string summary() const override { return "mock_cal"; }
    [[nodiscard]] double freq_offset_ppm() const noexcept override { return 0.0; }

private:
    std::uint64_t ver_{0};
};

class MockHardwareCalibrator : public IHardwareCalibrator {
public:
    MOCK_METHOD(std::string, backend_type, (), (const, override));
    MOCK_METHOD(std::string, model_type, (), (const, override));
    MOCK_METHOD(Result<void>, record_point, (const CalibrationPoint& pt), (override));
    MOCK_METHOD(Result<void>, clear_staged, (), (override));
    MOCK_METHOD(Result<std::string>, serialize_payload, (), (const, override));
    MOCK_METHOD(Result<std::unique_ptr<const ICalibrationSnapshot>>, compile_snapshot,
                (std::uint64_t, const std::string&, const std::vector<FixturePathLossPoint>&,
                 const std::string&), (const, override));
    MOCK_METHOD(std::unique_ptr<const ICalibrationSnapshot>, make_default_snapshot,
                (const std::vector<FixturePathLossPoint>&, const std::string&), (const, override));
};

class MockRfDevice : public IRfDevice {
public:
    MockRfDevice() {
        caps_.backend_type = "mock_rf";
        caps_.model_name = "MockSDR-2x2";
        caps_.serial = "MOCK-001";
        caps_.num_rx_channels = caps_.num_tx_channels = 2;
        caps_.min_freq_hz = 70e6;
        caps_.max_freq_hz = 7.2e9;
        caps_.max_instantaneous_bw_hz = 100e6;
        caps_.usable_flat_bw_hz = 80e6;
        caps_.max_sample_rate_hz = 122.88e6;
        ON_CALL(calibrator_, backend_type()).WillByDefault(Return("mock_rf"));
        ON_CALL(calibrator_, model_type()).WillByDefault(Return("MockRF"));
        ON_CALL(calibrator_, record_point(_)).WillByDefault(Return(Result<void>{}));
        ON_CALL(calibrator_, clear_staged()).WillByDefault(Return(Result<void>{}));
        ON_CALL(calibrator_, serialize_payload()).WillByDefault(Return(std::string("k=v")));
        ON_CALL(calibrator_, compile_snapshot(_, _, _, _))
            .WillByDefault(Invoke([](std::uint64_t v, const std::string&,
                                     const std::vector<FixturePathLossPoint>&, const std::string&) {
                return Result<std::unique_ptr<const ICalibrationSnapshot>>(std::make_unique<DummyCalSnapshot>(v));
            }));
        ON_CALL(calibrator_, make_default_snapshot(_, _))
            .WillByDefault(Invoke([](const std::vector<FixturePathLossPoint>&, const std::string&) {
                return std::make_unique<DummyCalSnapshot>(0);
            }));
        ON_CALL(*this, capabilities()).WillByDefault(ReturnRef(caps_));
        ON_CALL(*this, calibrator()).WillByDefault(ReturnRef(calibrator_));
        ON_CALL(*this, validate_vsa_config(_)).WillByDefault(Return(Result<void>{}));
        ON_CALL(*this, active_calibration_version()).WillByDefault(Return(0));
        ON_CALL(*this, active_calibration_summary()).WillByDefault(Return("mock"));
    }

    MOCK_METHOD(const HardwareCapabilities&, capabilities, (), (const, noexcept, override));
    MOCK_METHOD(IHardwareCalibrator&, calibrator, (), (noexcept, override));
    MOCK_METHOD(void, publish_calibration_snapshot,
                (std::unique_ptr<const ICalibrationSnapshot>), (override));
    MOCK_METHOD(std::uint64_t, active_calibration_version, (), (const, noexcept, override));
    MOCK_METHOD(std::string, active_calibration_summary, (), (const, override));
    MOCK_METHOD(Result<void>, validate_vsa_config, (const VsaConfig&), (const, override));
    MOCK_METHOD(Result<CalibratedIqBurst>, capture_raw_uncalibrated_burst, (const VsaConfig&), (override));
    MOCK_METHOD(Result<CalibratedIqBurst>, capture_calibrated_burst, (const VsaConfig&), (override));
    MOCK_METHOD(Result<void>, start_tx_waveform, (const IdealBasebandWaveform&, const VsgConfig&), (override));
    MOCK_METHOD(Result<void>, start_tx_waveform_shared,
                (std::shared_ptr<const IdealBasebandWaveform>, const VsgConfig&), (override));
    MOCK_METHOD(Result<void>, stop_tx, (), (override));
    MOCK_METHOD(Result<void>, stop_tx_channels, (std::span<const std::size_t>), (override));
    MOCK_METHOD(bool, is_tx_active, (), (const, noexcept, override));
    MOCK_METHOD(bool, is_tx_active_on_channels, (std::span<const std::size_t>), (const, noexcept, override));

    HardwareCapabilities caps_;
    NiceMock<MockHardwareCalibrator> calibrator_;
};

class MockCalibrationStore : public ICalibrationStore {
public:
    MockCalibrationStore() {
        ON_CALL(*this, load_active(_, _)).WillByDefault(Return(std::optional<CalibrationRecord>{}));
        ON_CALL(*this, load_fixture_losses(_, _)).WillByDefault(Return(std::vector<FixturePathLossPoint>{}));
        ON_CALL(*this, get_active_fixture()).WillByDefault(Return(std::string("DEFAULT")));
        ON_CALL(*this, set_active_fixture(_)).WillByDefault(Return(Result<void>{}));
        ON_CALL(*this, list_fixtures()).WillByDefault(Return(std::vector<std::string>{"DEFAULT"}));
        ON_CALL(*this, list_versions(_, _)).WillByDefault(Return(std::vector<std::uint64_t>{}));
    }

    MOCK_METHOD(Result<std::uint64_t>, save_and_activate,
                (const std::string&, const std::string&, const std::string&,
                 const std::string&, const std::string&), (override));
    MOCK_METHOD(Result<std::optional<CalibrationRecord>>, load_active,
                (const std::string&, const std::string&), (const, override));
    MOCK_METHOD(Result<std::vector<std::uint64_t>>, list_versions,
                (const std::string&, const std::string&), (const, override));
    MOCK_METHOD(Result<CalibrationRecord>, activate_version,
                (const std::string&, const std::string&, std::uint64_t), (override));
    MOCK_METHOD(Result<void>, upsert_fixture_loss, (const FixturePathLossPoint&), (override));
    MOCK_METHOD(Result<void>, upsert_fixture_losses, (std::span<const FixturePathLossPoint>), (override));
    MOCK_METHOD(Result<void>, replace_fixture_losses,
                (const std::string&, const std::string&, std::span<const FixturePathLossPoint>), (override));
    MOCK_METHOD(Result<void>, clear_fixture_losses, (const std::string&, const std::string&), (override));
    MOCK_METHOD(Result<std::vector<FixturePathLossPoint>>, load_fixture_losses,
                (const std::string&, const std::string&), (const, override));
    MOCK_METHOD(Result<std::vector<std::string>>, list_fixtures, (), (const, override));
    MOCK_METHOD(Result<void>, set_active_fixture, (const std::string&), (override));
    MOCK_METHOD(Result<std::string>, get_active_fixture, (), (const, override));
};

class VariableOrderTestDemod final : public IDemodulator {
public:
    VariableOrderTestDemod(std::shared_ptr<std::atomic<int>> seq,
                           std::shared_ptr<std::atomic<int>> cur_in,
                           std::shared_ptr<std::atomic<int>> max_in,
                           int sleep_ms)
        : seq_(std::move(seq)), cur_in_(std::move(cur_in)), max_in_(std::move(max_in)),
          sleep_ms_(sleep_ms) {}

    [[nodiscard]] Result<MeasurementResult> analyze(const CalibratedIqBurst& burst,
                                                    const ParameterMap&) override {
        const int now_in = cur_in_->fetch_add(1, std::memory_order_acq_rel) + 1;
        int prev_max = max_in_->load(std::memory_order_relaxed);
        while (now_in > prev_max &&
               !max_in_->compare_exchange_weak(prev_max, now_in, std::memory_order_relaxed)) {}
        if (sleep_ms_ > 0) std::this_thread::sleep_for(std::chrono::milliseconds(sleep_ms_));
        const int idx = seq_->fetch_add(1, std::memory_order_acq_rel);
        cur_in_->fetch_sub(1, std::memory_order_acq_rel);

        MeasurementResult r;
        r.standard = "MOCKSTD";
        r.pass = true;
        r.center_freq_hz = burst.meta.center_freq_hz;
        if ((idx % 2) == 0) {
            r.metrics = {{"POWER_RMS", -10.0, "dBm"}, {"EVM_RMS_PCT", 1.0, "%"}, {"CRC_PASS", 1.0, ""}};
        } else {
            r.metrics = {{"EVM_RMS_PCT", 3.0, "%"}, {"POWER_RMS", -10.0, "dBm"},
                         {"MASK_MARGIN", 5.5, "dB"}, {"CRC_PASS", 0.0, ""}};
        }
        return r;
    }

private:
    std::shared_ptr<std::atomic<int>> seq_, cur_in_, max_in_;
    int sleep_ms_{0};
};

class VariableOrderStandard final : public IStandardModule {
public:
    VariableOrderStandard(std::shared_ptr<std::atomic<int>> seq,
                          std::shared_ptr<std::atomic<int>> cur_in,
                          std::shared_ptr<std::atomic<int>> max_in,
                          int sleep_ms)
        : seq_(std::move(seq)), cur_in_(std::move(cur_in)), max_in_(std::move(max_in)),
          sleep_ms_(sleep_ms) {}
    std::string name() const override { return "MOCKSTD"; }
    std::string scpi_prefix() const override { return "MOCKSTD"; }
    std::string version() const override { return "1.0.0"; }
    std::unique_ptr<IDemodulator> create_demodulator() const override {
        return std::make_unique<VariableOrderTestDemod>(seq_, cur_in_, max_in_, sleep_ms_);
    }
    std::unique_ptr<IWaveformGenerator> create_waveform_generator() const override { return nullptr; }

private:
    std::shared_ptr<std::atomic<int>> seq_, cur_in_, max_in_;
    int sleep_ms_{0};
};

class BlockingWaveGen final : public IWaveformGenerator {
public:
    BlockingWaveGen(std::promise<void>& e, std::shared_future<void> r) : entered_(e), release_(std::move(r)) {}
    Result<IdealBasebandWaveform> generate(const ParameterMap&) override {
        entered_.set_value();
        release_.wait();
        IdealBasebandWaveform wf;
        wf.sample_rate_hz = 4e6;
        wf.samples.assign(64, {1.0f, 0.0f});
        return wf;
    }

private:
    std::promise<void>& entered_;
    std::shared_future<void> release_;
};

class BlockingGenStandard final : public IStandardModule {
public:
    BlockingGenStandard(std::promise<void>& e, std::shared_future<void> r) : entered_(e), release_(std::move(r)) {}
    std::string name() const override { return "SLOWGEN"; }
    std::string scpi_prefix() const override { return "SLOWGEN"; }
    std::string version() const override { return "1.0"; }
    std::unique_ptr<IDemodulator> create_demodulator() const override { return nullptr; }
    std::unique_ptr<IWaveformGenerator> create_waveform_generator() const override {
        return std::make_unique<BlockingWaveGen>(entered_, release_);
    }

private:
    std::promise<void>& entered_;
    std::shared_future<void> release_;
};

CalibratedIqBurst make_tone_burst(std::size_t samples = 512, double power_dbm = -10.0) {
    CalibratedIqBurst b;
    b.meta = {.center_freq_hz = 2.4e9, .sample_rate_hz = 10e6, .bandwidth_hz = 10e6,
              .num_channels = 1, .samples_per_channel = samples, .adc_full_scale_dbm = 6.0};
    b.samples.assign(samples, ComplexF{static_cast<float>(std::pow(10.0, power_dbm / 20.0)), 0.0f});
    return b;
}

TEST(HostEngineGMockTest, EmergencyStopTxDoesNotBlockBehindSlowTxStartAndReStopsOnRace) {
    auto dev_uptr = std::make_unique<NiceMock<MockRfDevice>>();
    auto* dev = dev_uptr.get();
    auto store = std::make_shared<NiceMock<MockCalibrationStore>>();

    std::atomic<bool> hw_tx_on{false};
    std::promise<void> entered_start, release_start;
    auto entered_fut = entered_start.get_future();
    std::shared_future<void> release_fut = release_start.get_future().share();

    EXPECT_CALL(*dev, start_tx_waveform_shared(_, _))
        .WillOnce(Invoke([&](std::shared_ptr<const IdealBasebandWaveform>, const VsgConfig&) {
            entered_start.set_value();
            release_fut.wait();
            hw_tx_on.store(true, std::memory_order_release);
            return Result<void>{};
        }));
    EXPECT_CALL(*dev, stop_tx()).WillRepeatedly(Invoke([&]() {
        hw_tx_on.store(false, std::memory_order_release);
        return Result<void>{};
    }));
    ON_CALL(*dev, is_tx_active()).WillByDefault(Invoke([&]() {
        return hw_tx_on.load(std::memory_order_acquire);
    }));

    HostEngine engine(std::move(dev_uptr), store, 2);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ASSERT_TRUE(engine.initialize().has_value());

    auto start_fut = std::async(std::launch::async, [&]() {
        return engine.generate_and_play("GPRF", {{"mode", "cw"}, {"srate", "4e6"}});
    });
    entered_fut.wait();

    // Emergency stop_tx() completes deterministically WHILE start_tx_waveform_shared is blocked!
    ASSERT_TRUE(engine.stop_tx().has_value());
    release_start.set_value();

    ASSERT_TRUE(start_fut.get().has_value());
    EXPECT_FALSE(hw_tx_on.load(std::memory_order_acquire));
    EXPECT_FALSE(engine.vsg_config().playing);
}

TEST(HostEngineGMockTest, SingleWorkerMultiBurstBoundedBackpressureAndNameKeyedAggregation) {
    auto dev_uptr = std::make_unique<NiceMock<MockRfDevice>>();
    auto* dev = dev_uptr.get();
    auto store = std::make_shared<NiceMock<MockCalibrationStore>>();

    std::atomic<int> captured{0};
    auto seq = std::make_shared<std::atomic<int>>(0);
    auto cur_in = std::make_shared<std::atomic<int>>(0);
    auto max_in = std::make_shared<std::atomic<int>>(0);

    EXPECT_CALL(*dev, capture_calibrated_burst(_))
        .WillRepeatedly(Invoke([&](const VsaConfig&) -> Result<CalibratedIqBurst> {
            captured.fetch_add(1, std::memory_order_relaxed);
            return make_tone_burst(256, -10.0);
        }));

    // Single worker thread (worker_threads = 1): verifies C2 fix never starves or unboundedly queues!
    HostEngine engine(std::move(dev_uptr), store, 1);
    ASSERT_TRUE(engine.standards()
                    .register_module(std::make_shared<VariableOrderStandard>(seq, cur_in, max_in, 2))
                    .has_value());

    VsaConfig cfg;
    cfg.center_freq_hz = 2.4e9;
    cfg.sample_rate_hz = 10e6;
    cfg.bandwidth_hz = 10e6;
    cfg.ref_level_dbm = 0.0;
    cfg.capture_time_s = 1e-4;
    cfg.capture_count = 16;

    auto res = engine.initiate_measurement_with_config(cfg, "MOCKSTD", {});
    ASSERT_TRUE(res.has_value()) << res.error().message;
    EXPECT_EQ(captured.load(), 16);
    EXPECT_EQ(max_in->load(), 1);

    // RMS of eight 1.0% bursts and eight 3.0% bursts = sqrt((1^2 + 3^2)/2) = sqrt(5) ≈ 2.236068%
    ASSERT_NE(res->find_metric("EVM_RMS_PCT"), nullptr);
    EXPECT_NEAR(res->find_metric("EVM_RMS_PCT")->value, std::sqrt(5.0), 1e-5);
    ASSERT_NE(res->find_metric("POWER_RMS"), nullptr);
    EXPECT_NEAR(res->find_metric("POWER_RMS")->value, -10.0, 1e-5);
    ASSERT_NE(res->find_metric("MASK_MARGIN"), nullptr);
    EXPECT_NEAR(res->find_metric("MASK_MARGIN")->value, 5.5, 1e-5);
    ASSERT_NE(res->find_metric("CRC_PASS"), nullptr);
    EXPECT_DOUBLE_EQ(res->find_metric("CRC_PASS")->value, 0.0);
}

TEST(HostEngineGMockTest, ResetClearsLoadedWaveformAndCalStoreErrorsPropagateCleanly) {
    auto dev_uptr = std::make_unique<NiceMock<MockRfDevice>>();
    auto* dev = dev_uptr.get();
    auto store = std::make_shared<NiceMock<MockCalibrationStore>>();

    ON_CALL(*dev, start_tx_waveform_shared(_, _)).WillByDefault(Return(Result<void>{}));
    ON_CALL(*dev, stop_tx()).WillByDefault(Return(Result<void>{}));

    HostEngine engine(std::move(dev_uptr), store, 2);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());

    ASSERT_TRUE(engine.generate_and_play("GPRF", {{"mode", "cw"}}).has_value());
    EXPECT_TRUE(engine.has_loaded_waveform());
    EXPECT_TRUE(engine.loaded_waveform().has_value());

    // Verify start_tx_with_config & start_vsg_cal_cw_with_config entry points
    auto wf_ptr = engine.loaded_waveform_ptr();
    ASSERT_NE(wf_ptr, nullptr);
    EXPECT_TRUE(engine.start_tx_with_config(wf_ptr, engine.vsg_config(), {}).has_value());
    EXPECT_FALSE(engine.start_tx_with_config(nullptr, engine.vsg_config(), {}).has_value());
    EXPECT_TRUE(engine.start_vsg_cal_cw_with_config(engine.vsg_config(), 10e3, 45.0).has_value());

    engine.reset();
    EXPECT_FALSE(engine.has_loaded_waveform());
    EXPECT_FALSE(engine.loaded_waveform().has_value());

    // Simulate SQLite store failure during commit_calibration()
    CalibrationPoint pt;
    pt.type = CalEntryType::FreqPpm;
    pt.freq_hz = 1e9;
    pt.reference_value = 1.5;
    ASSERT_TRUE(engine.record_calibration_point(pt).has_value());
    EXPECT_CALL(*store, save_and_activate(_, _, _, _, _))
        .WillOnce(Return(make_error(ErrorCode::InternalError, "disk I/O error")));
    const auto commit_res = engine.commit_calibration();
    ASSERT_FALSE(commit_res.has_value());
    EXPECT_EQ(commit_res.error().code, ErrorCode::InternalError);
}

TEST(HostEngineGMockTest, RfBurstLateTriggerUnder64SamplesReturnsTriggerTimeout) {
    auto dev_uptr = std::make_unique<NiceMock<MockRfDevice>>();
    auto* dev = dev_uptr.get();
    auto store = std::make_shared<NiceMock<MockCalibrationStore>>();

    EXPECT_CALL(*dev, capture_calibrated_burst(_))
        .WillOnce(Invoke([](const VsaConfig&) -> Result<CalibratedIqBurst> {
            auto b = make_tone_burst(200, -80.0);
            // Trigger fires at the very end (sample 190 -> start = 174 -> avail = 26 < 64)
            for (std::size_t i = 190; i < 200; ++i) {
                b.samples[i] = ComplexF{1.0f, 0.0f};
            }
            return b;
        }));

    HostEngine engine(std::move(dev_uptr), store, 1);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());

    VsaConfig cfg;
    cfg.center_freq_hz = 2.4e9;
    cfg.sample_rate_hz = cfg.bandwidth_hz = 1e6;
    cfg.ref_level_dbm = 10.0;
    cfg.capture_time_s = 1e-4;
    cfg.trigger_source = TriggerSource::RfBurst;
    cfg.trigger_level_dbm = -10.0;

    const auto res = engine.initiate_measurement_with_config(cfg, "GPRF", {});
    ASSERT_FALSE(res.has_value());
    EXPECT_EQ(res.error().code, ErrorCode::TriggerTimeout);
}

TEST(HostEngineGMockTest, StitchedSpectrumHonorsFixtureLossReferencePlaneAndSampleRateCoercion) {
    auto dev_uptr = std::make_unique<NiceMock<MockRfDevice>>();
    auto* dev = dev_uptr.get();
    dev->caps_.rx_max_peak_input_dbm = 0.0;
    auto store = std::make_shared<NiceMock<MockCalibrationStore>>();
    bool force_sat = false;
    EXPECT_CALL(*dev, capture_calibrated_burst(_))
        .WillRepeatedly(Invoke([&](const VsaConfig& seg_cfg) -> Result<CalibratedIqBurst> {
            auto b = make_tone_burst(8192, force_sat ? -15.0 : 5.0);
            b.meta.center_freq_hz = seg_cfg.center_freq_hz;
            b.meta.sample_rate_hz = 40.0e6;
            b.meta.is_saturated = force_sat;
            b.meta.adc_full_scale_dbm = 0.0;
            b.meta.applied_fixture_loss_db = 25.0;
            b.meta.channel_fixture_loss_db = {25.0};
            return b;
        }));
    HostEngine engine(std::move(dev_uptr), store, 1);
    VsaConfig cfg = engine.vsa_config();
    cfg.center_freq_hz = 2.44e9;
    cfg.stitch_mode = StitchMode::Auto;
    cfg.mask_auto_gain = false;
    const auto trace = engine.capture_stitched_spectrum_with_config(cfg, 2.44e9, 70e6, 200e3, 25.0);
    ASSERT_TRUE(trace.has_value()) << trace.error().message;
    EXPECT_TRUE(!trace->power_dbm.empty() && trace->stitched_segments >= 2u);
    force_sat = true;
    const auto sat_err = engine.capture_stitched_spectrum_with_config(cfg, 2.44e9, 70e6, 200e3, 25.0);
    ASSERT_TRUE(!sat_err.has_value() && sat_err.error().code == ErrorCode::DynamicRangeOverload);
}

TEST(HostEngineGMockTest, StopTxDuringGenerateAbortsBeforeHardwareAndChannelStopPreservesGlobal) {
    auto dev_uptr = std::make_unique<NiceMock<MockRfDevice>>();
    auto* dev = dev_uptr.get();
    auto store = std::make_shared<NiceMock<MockCalibrationStore>>();
    std::promise<void> entered_gen, release_gen;
    auto entered_fut = entered_gen.get_future();
    auto release_fut = release_gen.get_future().share();
    int stop_tx_calls = 0;

    EXPECT_CALL(*dev, start_tx_waveform_shared(_, _)).Times(0);
    EXPECT_CALL(*dev, stop_tx()).WillRepeatedly(Invoke([&]() {
        ++stop_tx_calls;
        return Result<void>{};
    }));
    EXPECT_CALL(*dev, stop_tx_channels(_)).WillOnce(Return(Result<void>{}));
    ON_CALL(*dev, is_tx_active()).WillByDefault(Return(true));

    HostEngine engine(std::move(dev_uptr), store, 1);
    ASSERT_TRUE(engine.standards()
                    .register_module(std::make_shared<BlockingGenStandard>(entered_gen, release_fut))
                    .has_value());
    auto fut = std::async(std::launch::async, [&]() { return engine.generate_and_play("SLOWGEN", {}); });
    entered_fut.wait();
    ASSERT_TRUE(engine.stop_tx_channels({}).has_value()); // Empty span delegates to stop_tx()
    EXPECT_EQ(stop_tx_calls, 1);
    release_gen.set_value();
    ASSERT_TRUE(fut.get().has_value());
    EXPECT_FALSE(engine.has_loaded_waveform());
    EXPECT_FALSE(engine.vsg_config().playing);

    const std::size_t ch0[] = {0};
    ASSERT_TRUE(engine.stop_tx_channels(ch0).has_value());
    EXPECT_FALSE(engine.vsg_config().playing);
}

TEST(HostEngineGMockTest, StitchedSpectrumOuterOverloadFallsBackToUnboostedIncludingRecapture) {
    auto dev_uptr = std::make_unique<NiceMock<MockRfDevice>>();
    auto* dev = dev_uptr.get();
    auto store = std::make_shared<NiceMock<MockCalibrationStore>>();

    int overload_fallbacks = 0;
    int recap_boost_attempts = 0;
    EXPECT_CALL(*dev, capture_calibrated_burst(_))
        .WillRepeatedly(Invoke([&](const VsaConfig& seg_cfg) -> Result<CalibratedIqBurst> {
            if (seg_cfg.ref_level_dbm < -15.0) {
                ++overload_fallbacks;
                if (seg_cfg.center_freq_hz < 5.18e9 - 130e6) ++recap_boost_attempts;
                return make_error(ErrorCode::DynamicRangeOverload, "boosted ceiling exceeded");
            }
            auto b = make_tone_burst(8192, -30.0);
            b.meta.center_freq_hz = seg_cfg.center_freq_hz;
            b.meta.sample_rate_hz = 60.0e6; // Coerces from 122.88 MS/s -> triggers seg 0 recapture
            return b;
        }));

    HostEngine engine(std::move(dev_uptr), store, 1);
    VsaConfig cfg = engine.vsa_config();
    cfg.center_freq_hz = 5.18e9;
    cfg.ref_level_dbm = -10.0;
    cfg.stitch_mode = StitchMode::Auto;
    cfg.mask_auto_gain = true;

    const auto trace = engine.capture_stitched_spectrum_with_config(cfg, 5.18e9, 320e6, 200e3);
    ASSERT_TRUE(trace.has_value()) << trace.error().message;
    EXPECT_GE(overload_fallbacks, 4);
    EXPECT_GE(recap_boost_attempts, 1);
    EXPECT_GE(trace->stitched_segments, 6u);
}

} // namespace
} // namespace astrolabe::test
