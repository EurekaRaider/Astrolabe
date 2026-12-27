#include "../test_utils.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/hal/rf_device.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <cmath>
#include <future>
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace astrolabe::test {
namespace {

using ::testing::_;
using ::testing::Invoke;
using ::testing::NiceMock;
using ::testing::Return;
using ::testing::ReturnRef;

class StubSnap final : public ICalibrationSnapshot {
public:
    [[nodiscard]] std::uint64_t version() const noexcept override { return 0; }
    [[nodiscard]] std::string backend_type() const override { return "mock_coerced"; }
    [[nodiscard]] std::string model_type() const override { return "MockCoerced"; }
    [[nodiscard]] std::string summary() const override { return "mock"; }
    [[nodiscard]] double freq_offset_ppm() const noexcept override { return 0.0; }
};

class StubCal final : public IHardwareCalibrator {
public:
    [[nodiscard]] std::string backend_type() const override { return "mock_coerced"; }
    [[nodiscard]] std::string model_type() const override { return "MockCoerced"; }
    [[nodiscard]] Result<void> record_point(const CalibrationPoint&) override { return {}; }
    [[nodiscard]] Result<void> clear_staged() override { return {}; }
    [[nodiscard]] Result<std::string> serialize_payload() const override { return std::string{}; }
    [[nodiscard]] Result<std::unique_ptr<const ICalibrationSnapshot>> compile_snapshot(
        std::uint64_t, const std::string&, const std::vector<FixturePathLossPoint>&,
        const std::string&) const override {
        return std::make_unique<StubSnap>();
    }
    [[nodiscard]] std::unique_ptr<const ICalibrationSnapshot> make_default_snapshot(
        const std::vector<FixturePathLossPoint>&, const std::string&) const override {
        return std::make_unique<StubSnap>();
    }
};

class CoercingMockDevice : public IRfDevice {
public:
    CoercingMockDevice() {
        caps_.backend_type = "mock_coerced";
        caps_.model_name = "MockCoerced";
        caps_.serial = "COERCE-01";
        caps_.num_rx_channels = caps_.num_tx_channels = 1;
        caps_.min_freq_hz = 70e6;
        caps_.max_freq_hz = 6.0e9;
        caps_.max_instantaneous_bw_hz = 100e6;
        caps_.usable_flat_bw_hz = 80e6;
        caps_.max_sample_rate_hz = 122.88e6;
        ON_CALL(*this, capabilities()).WillByDefault(ReturnRef(caps_));
        ON_CALL(*this, calibrator()).WillByDefault(ReturnRef(cal_));
        ON_CALL(*this, validate_vsa_config(_)).WillByDefault(Return(Result<void>{}));
        ON_CALL(*this, active_calibration_version()).WillByDefault(Return(0));
        ON_CALL(*this, active_calibration_summary()).WillByDefault(Return("mock"));
        ON_CALL(*this, stop_tx()).WillByDefault(Return(Result<void>{}));
        ON_CALL(*this, is_tx_active()).WillByDefault(Return(false));
    }

    MOCK_METHOD(const HardwareCapabilities&, capabilities, (), (const, noexcept, override));
    MOCK_METHOD(IHardwareCalibrator&, calibrator, (), (noexcept, override));
    MOCK_METHOD(void, publish_calibration_snapshot,
                (std::unique_ptr<const ICalibrationSnapshot>), (override));
    MOCK_METHOD(std::uint64_t, active_calibration_version, (), (const, noexcept, override));
    MOCK_METHOD(std::string, active_calibration_summary, (), (const, override));
    MOCK_METHOD(Result<void>, validate_vsa_config, (const VsaConfig&), (const, override));
    MOCK_METHOD(Result<CalibratedIqBurst>, capture_raw_uncalibrated_burst, (const VsaConfig&),
                (override));
    MOCK_METHOD(Result<CalibratedIqBurst>, capture_calibrated_burst, (const VsaConfig&),
                (override));
    MOCK_METHOD(Result<void>, start_tx_waveform,
                (const IdealBasebandWaveform&, const VsgConfig&), (override));
    MOCK_METHOD(Result<void>, start_tx_waveform_shared,
                (std::shared_ptr<const IdealBasebandWaveform>, const VsgConfig&), (override));
    MOCK_METHOD(Result<void>, stop_tx, (), (override));
    MOCK_METHOD(Result<void>, stop_tx_channels, (std::span<const std::size_t>), (override));
    MOCK_METHOD(bool, is_tx_active, (), (const, noexcept, override));
    MOCK_METHOD(bool, is_tx_active_on_channels, (std::span<const std::size_t>),
                (const, noexcept, override));

    HardwareCapabilities caps_;
    StubCal cal_;
};

class BlockingTxGenStd final : public IStandardModule {
public:
    BlockingTxGenStd(std::promise<void>& entered, std::shared_future<void> release)
        : entered_(entered), release_(std::move(release)) {}
    [[nodiscard]] std::string name() const override { return "SLOWTX"; }
    [[nodiscard]] std::string scpi_prefix() const override { return "SLOWTX"; }
    [[nodiscard]] std::string version() const override { return "1.0.0"; }
    [[nodiscard]] std::unique_ptr<IDemodulator> create_demodulator() const override { return nullptr; }
    [[nodiscard]] std::unique_ptr<IWaveformGenerator> create_waveform_generator() const override {
        struct Gen final : IWaveformGenerator {
            std::promise<void>& ent;
            std::shared_future<void> rel;
            Gen(std::promise<void>& e, std::shared_future<void> r) : ent(e), rel(std::move(r)) {}
            Result<IdealBasebandWaveform> generate(const ParameterMap&) override {
                ent.set_value();
                rel.wait();
                IdealBasebandWaveform wf;
                wf.standard_name = "SLOWTX";
                wf.sample_rate_hz = 10e6;
                wf.occupied_bw_hz = 1e6;
                wf.num_channels = 1;
                wf.samples.assign(256, {1.0f, 0.0f});
                return wf;
            }
        };
        return std::make_unique<Gen>(entered_, release_);
    }
private:
    std::promise<void>& entered_;
    std::shared_future<void> release_;
};

TEST(HostEngineStitchCoercionTest, UpwardRateCoercionReplansWithLockedRate) {
    const ScopedTempPath db("astrolabe_engine_coerce_up.db");
    auto store = std::make_shared<SqliteCalibrationStore>(db.string());
    ASSERT_TRUE(store->initialize().has_value());

    auto mock_up = std::make_unique<NiceMock<CoercingMockDevice>>();
    mock_up->caps_.usable_flat_bw_hz = 40e6;
    mock_up->caps_.max_sample_rate_hz = 122.88e6;
    std::vector<double> seen_fs;
    ON_CALL(*mock_up, capture_calibrated_burst(_)).WillByDefault(Invoke([&](const VsaConfig& c) {
        seen_fs.push_back(c.sample_rate_hz);
        const double actual_fs = std::max(c.sample_rate_hz, 98.304e6);
        const std::size_t n = std::max<std::size_t>(
            4096, static_cast<std::size_t>(std::llround(actual_fs * c.capture_time_s)));
        CalibratedIqBurst b;
        b.meta = {.center_freq_hz = c.center_freq_hz,
                  .sample_rate_hz = actual_fs,
                  .bandwidth_hz = c.bandwidth_hz,
                  .num_channels = 1,
                  .samples_per_channel = n};
        b.samples.assign(n, {0.1f, 0.0f});
        return Result<CalibratedIqBurst>(std::move(b));
    }));
    HostEngine eng_up(std::move(mock_up), store, 1);
    ASSERT_TRUE(eng_up.initialize().has_value());
    VsaConfig vc = eng_up.vsa_config();
    vc.center_freq_hz = 2.45e9;
    vc.sample_rate_hz = 30.72e6;
    vc.bandwidth_hz = 20e6;
    vc.stitch_mode = StitchMode::Auto;
    const auto st_up = eng_up.capture_stitched_spectrum_with_config(vc, 2.45e9, 70e6, 100e3);
    ASSERT_TRUE(st_up.has_value()) << st_up.error().message;
    ASSERT_GE(seen_fs.size(), 2u);
    EXPECT_NEAR(seen_fs.back(), 98.304e6, 1.0);
}

TEST(HostEngineStitchCoercionTest, DownwardRateCoercionUnderStitchOffRejects) {
    const ScopedTempPath db("astrolabe_engine_coerce_dn.db");
    auto store = std::make_shared<SqliteCalibrationStore>(db.string());
    ASSERT_TRUE(store->initialize().has_value());

    auto mock_dn = std::make_unique<NiceMock<CoercingMockDevice>>();
    ON_CALL(*mock_dn, capture_calibrated_burst(_)).WillByDefault(Invoke([&](const VsaConfig& c) {
        const double actual_fs = std::min(c.sample_rate_hz, 20e6);
        const std::size_t n = 4096;
        CalibratedIqBurst b;
        b.meta = {.center_freq_hz = c.center_freq_hz,
                  .sample_rate_hz = actual_fs,
                  .bandwidth_hz = c.bandwidth_hz,
                  .num_channels = 1,
                  .samples_per_channel = n};
        b.samples.assign(n, {0.1f, 0.0f});
        return Result<CalibratedIqBurst>(std::move(b));
    }));
    HostEngine eng_dn(std::move(mock_dn), store, 1);
    ASSERT_TRUE(eng_dn.initialize().has_value());
    VsaConfig vc = eng_dn.vsa_config();
    vc.center_freq_hz = 2.45e9;
    vc.sample_rate_hz = 30.72e6;
    vc.bandwidth_hz = 20e6;
    vc.stitch_mode = StitchMode::Off;
    const auto st_dn = eng_dn.capture_stitched_spectrum_with_config(vc, 2.45e9, 60e6, 100e3);
    ASSERT_FALSE(st_dn.has_value());
    EXPECT_EQ(st_dn.error().code, ErrorCode::HardwareCapabilityExceeded);
}

TEST(HostEngineStitchCoercionTest, StalePreStartEpochAndChannelScopedGlobalPlayingIsolation) {
    const ScopedTempPath db("astrolabe_engine_tx_isolation.db");
    auto store = std::make_shared<SqliteCalibrationStore>(db.string());
    ASSERT_TRUE(store->initialize().has_value());
    auto mock_dev = std::make_unique<NiceMock<CoercingMockDevice>>();
    auto* dev = mock_dev.get();
    dev->caps_.num_tx_channels = 2;
    std::promise<void> entered_gen, release_gen;
    auto entered_fut = entered_gen.get_future();
    auto release_fut = release_gen.get_future().share();
    bool ch0_active = false, ch1_active = true;

    ON_CALL(*dev, is_tx_active()).WillByDefault(Invoke([&]() { return ch0_active || ch1_active; }));
    ON_CALL(*dev, is_tx_active_on_channels(_))
        .WillByDefault(Invoke([&](std::span<const std::size_t> chs) {
            for (std::size_t c : chs) if ((c == 0 && ch0_active) || (c == 1 && ch1_active)) return true;
            return false;
        }));
    ON_CALL(*dev, stop_tx()).WillByDefault(Invoke([&]() { ch0_active = false; return Result<void>{}; }));
    ON_CALL(*dev, stop_tx_channels(_)).WillByDefault(Invoke([&](std::span<const std::size_t> chs) {
        for (std::size_t c : chs) if (c == 0) ch0_active = false;
        return Result<void>{};
    }));
    int start_calls = 0;
    ON_CALL(*dev, start_tx_waveform_shared(_, _))
        .WillByDefault(Invoke([&](const auto&, const VsgConfig&) -> Result<void> {
            if (++start_calls <= 2) { ch0_active = true; return Result<void>{}; }
            return make_error(ErrorCode::DynamicRangeOverload, "overdrive");
        }));

    HostEngine engine(std::move(mock_dev), store, 1);
    ASSERT_TRUE(engine.standards()
                    .register_module(std::make_shared<BlockingTxGenStd>(entered_gen, release_fut))
                    .has_value());
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());

    // 1. Stalled pre-start epoch must NOT clobber newer active GLOBAL playing=true.
    auto stale_fut = std::async(std::launch::async, [&]() { return engine.generate_and_play("SLOWTX", {}); });
    entered_fut.wait();
    ASSERT_TRUE(engine.stop_tx().has_value());
    ASSERT_TRUE(engine.generate_and_play("GPRF", {}).has_value());
    ASSERT_TRUE(engine.vsg_config().playing);
    release_gen.set_value();
    ASSERT_TRUE(stale_fut.get().has_value());
    EXPECT_TRUE(engine.vsg_config().playing);

    // 2. Finite completion on ch0 while ch1 stays active reports playing=false.
    ch0_active = false;
    EXPECT_FALSE(engine.vsg_config().playing);
    // 3. Explicit ch0 stop while ch1 remains active clears playing; failed start preserves false.
    ASSERT_TRUE(engine.generate_and_play("GPRF", {}).has_value());
    const std::size_t ch0[] = {0};
    ASSERT_TRUE(engine.stop_tx_channels(ch0).has_value());
    EXPECT_FALSE(engine.vsg_config().playing);
    EXPECT_FALSE(engine.generate_and_play("GPRF", {}).has_value());
    EXPECT_FALSE(engine.vsg_config().playing);
}

TEST(HostEngineStitchCoercionTest, FailedCrossChannelGlobalStartPreservesLiveChannelAndNonGlobalTakeoverPrunesGlobal) {
    const ScopedTempPath db("astrolabe_engine_xch_takeover.db");
    auto store = std::make_shared<SqliteCalibrationStore>(db.string());
    ASSERT_TRUE(store->initialize().has_value());
    auto mock_dev = std::make_unique<NiceMock<CoercingMockDevice>>();
    auto* dev = mock_dev.get();
    dev->caps_.num_tx_channels = 2;
    bool ch_active[2] = {false, false};
    ON_CALL(*dev, is_tx_active()).WillByDefault(Invoke([&]() { return ch_active[0] || ch_active[1]; }));
    ON_CALL(*dev, is_tx_active_on_channels(_)).WillByDefault(Invoke([&](std::span<const std::size_t> chs) {
        for (std::size_t c : chs) if (c < 2 && ch_active[c]) return true;
        return false;
    }));
    ON_CALL(*dev, stop_tx()).WillByDefault(Invoke([&]() { ch_active[0] = ch_active[1] = false; return Result<void>{}; }));
    ON_CALL(*dev, stop_tx_channels(_)).WillByDefault(Invoke([&](std::span<const std::size_t> chs) {
        for (std::size_t c : chs) if (c < 2) ch_active[c] = false;
        return Result<void>{};
    }));
    ON_CALL(*dev, start_tx_waveform_shared(_, _)).WillByDefault(Invoke([&](const auto&, const VsgConfig& cfg) -> Result<void> {
        if (cfg.power_dbm > 20.0) return make_error(ErrorCode::DynamicRangeOverload, "overdrive");
        for (std::size_t c : cfg.channels) if (c < 2) ch_active[c] = true;
        return Result<void>{};
    }));

    HostEngine engine(std::move(mock_dev), store, 1);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ASSERT_TRUE(engine.initialize().has_value());

    VsgConfigPatch g0; g0.channels = std::vector<std::size_t>{0}; g0.channels_explicit = true; g0.power_dbm = -15.0;
    engine.patch_vsg_config(g0);
    ASSERT_TRUE(engine.generate_and_play("GPRF", {}).has_value());
    EXPECT_TRUE(engine.vsg_config().playing);
    EXPECT_EQ(engine.global_active_tx_channels(), (std::vector<std::size_t>{0}));

    // Failed global overdrive on ch1 must NOT clear live global ch0 ownership.
    VsgConfigPatch g1; g1.channels = std::vector<std::size_t>{1}; g1.power_dbm = 35.0;
    engine.patch_vsg_config(g1);
    EXPECT_FALSE(engine.generate_and_play("GPRF", {}).has_value());
    EXPECT_TRUE(engine.vsg_config().playing);
    EXPECT_EQ(engine.global_active_tx_channels(), (std::vector<std::size_t>{0}));

    // Non-global channel takeover of ch0 must prune ch0 from global active channels & playing.
    VsgConfig iso_cfg; iso_cfg.channels = {0}; iso_cfg.channels_explicit = true; iso_cfg.power_dbm = -12.0;
    ASSERT_TRUE(engine.generate_and_play_with_config(iso_cfg, "GPRF", {}).has_value());
    EXPECT_TRUE(engine.global_active_tx_channels().empty());
    EXPECT_FALSE(engine.vsg_config().playing);
    EXPECT_TRUE(engine.device().is_tx_active());
    ASSERT_TRUE(engine.stop_tx().has_value());
}

struct CoupledRunnerMockState {
    std::mutex mu;
    bool ch_active[4]{false, false, false, false};
    bool runner_01_coupled{false};
    std::promise<void> stop0_entered;
    std::promise<void> stop0_release;
    std::shared_future<void> stop0_release_fut{stop0_release.get_future().share()};
    std::atomic<bool> block_stop0{false};
};

void wire_coupled_runner_mock(CoercingMockDevice& dev, CoupledRunnerMockState& st) {
    dev.caps_.num_tx_channels = 4;
    ON_CALL(dev, is_tx_active()).WillByDefault(Invoke([&]() {
        std::lock_guard<std::mutex> lk(st.mu);
        return st.ch_active[0] || st.ch_active[1] || st.ch_active[2] || st.ch_active[3];
    }));
    ON_CALL(dev, is_tx_active_on_channels(_)).WillByDefault(Invoke([&](std::span<const std::size_t> chs) {
        std::lock_guard<std::mutex> lk(st.mu);
        for (std::size_t c : chs) if (c < 4 && st.ch_active[c]) return true;
        return false;
    }));
    ON_CALL(dev, stop_tx()).WillByDefault(Invoke([&]() {
        std::lock_guard<std::mutex> lk(st.mu);
        for (bool& b : st.ch_active) b = false;
        st.runner_01_coupled = false;
        return Result<void>{};
    }));
    ON_CALL(dev, stop_tx_channels(_)).WillByDefault(Invoke([&](std::span<const std::size_t> chs) {
        if (st.block_stop0.load() && chs.size() == 1 && chs[0] == 0) {
            st.stop0_entered.set_value();
            st.stop0_release_fut.wait();
        }
        std::lock_guard<std::mutex> lk(st.mu);
        for (std::size_t c : chs) {
            if (c < 4) st.ch_active[c] = false;
            if (st.runner_01_coupled && (c == 0 || c == 1)) {
                st.ch_active[0] = st.ch_active[1] = false;
                st.runner_01_coupled = false;
            }
        }
        return Result<void>{};
    }));
    ON_CALL(dev, start_tx_waveform_shared(_, _)).WillByDefault(Invoke([&](const auto&, const VsgConfig& cfg) -> Result<void> {
        std::lock_guard<std::mutex> lk(st.mu);
        if (st.runner_01_coupled &&
            (std::find(cfg.channels.begin(), cfg.channels.end(), 0u) != cfg.channels.end() ||
             std::find(cfg.channels.begin(), cfg.channels.end(), 1u) != cfg.channels.end())) {
            st.ch_active[0] = st.ch_active[1] = false;
            st.runner_01_coupled = false;
        }
        for (std::size_t c : cfg.channels) if (c < 4) st.ch_active[c] = true;
        if (cfg.channels.size() == 2 && cfg.channels[0] == 0 && cfg.channels[1] == 1) st.runner_01_coupled = true;
        return Result<void>{};
    }));
}

TEST(HostEngineStitchCoercionTest, SharedRunnerTakeoverAndConcurrentStopDoNotLeaveStaleGlobalPlaying) {
    const ScopedTempPath db("astrolabe_engine_shared_runner_liveness.db");
    auto store = std::make_shared<SqliteCalibrationStore>(db.string());
    ASSERT_TRUE(store->initialize().has_value());
    auto mock_dev = std::make_unique<NiceMock<CoercingMockDevice>>();
    CoupledRunnerMockState st;
    wire_coupled_runner_mock(*mock_dev, st);

    HostEngine engine(std::move(mock_dev), store, 1);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ASSERT_TRUE(engine.initialize().has_value());

    VsgConfigPatch g01; g01.channels = std::vector<std::size_t>{0, 1}; g01.channels_explicit = true;
    engine.patch_vsg_config(g01);
    ASSERT_TRUE(engine.generate_and_play("GPRF", {}).has_value());
    VsgConfig iso0; iso0.channels = {0}; iso0.channels_explicit = true;
    ASSERT_TRUE(engine.generate_and_play_with_config(iso0, "GPRF", {}).has_value());
    EXPECT_TRUE(engine.global_active_tx_channels().empty());
    EXPECT_FALSE(engine.vsg_config_snapshot().playing);

    ASSERT_TRUE(engine.generate_and_play("GPRF", {}).has_value());
    st.block_stop0.store(true);
    auto stop0_fut = std::async(std::launch::async, [&]() {
        const std::size_t ch0[] = {0};
        return engine.stop_tx_channels(ch0);
    });
    st.stop0_entered.get_future().wait();
    const std::size_t ch2[] = {2};
    ASSERT_TRUE(engine.stop_tx_channels(ch2).has_value());
    st.stop0_release.set_value();
    ASSERT_TRUE(stop0_fut.get().has_value());
    EXPECT_FALSE(engine.vsg_config_snapshot().playing);
    EXPECT_TRUE(engine.global_active_tx_channels().empty());
}

} // namespace
} // namespace astrolabe::test
