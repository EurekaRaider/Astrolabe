#pragma once

#include "../test_utils.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/plugin/standard_module.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>
#include <astrolabe/standards/wifi/wifi_module.hpp>

#include <future>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe::test {

class BarrierTxWrapperDevice final : public IRfDevice {
public:
    explicit BarrierTxWrapperDevice(std::unique_ptr<IRfDevice> inner)
        : inner_(std::move(inner)) {}

    void arm_tx_start_barrier(std::size_t min_ch_count) {
        std::lock_guard<std::mutex> lk(mu_);
        entered_ = std::promise<void>();
        entered_fut_ = entered_.get_future();
        release_ = std::promise<void>();
        release_fut_ = release_.get_future().share();
        min_ch_barrier_ = min_ch_count;
        armed_ = true;
        released_ = false;
    }
    void wait_tx_start_entered() { entered_fut_.wait(); }
    void release_tx_start() {
        std::lock_guard<std::mutex> lk(mu_);
        if (!released_) {
            released_ = true;
            release_.set_value();
        }
    }

    void arm_active_check_barrier(std::size_t min_ch_count) {
        std::lock_guard<std::mutex> lk(mu_);
        active_entered_ = std::promise<void>();
        active_entered_fut_ = active_entered_.get_future();
        active_release_ = std::promise<void>();
        active_release_fut_ = active_release_.get_future().share();
        active_min_ch_ = min_ch_count;
        active_armed_ = true;
        active_released_ = false;
    }
    void wait_active_check_entered() { active_entered_fut_.wait(); }
    void release_active_check() {
        std::lock_guard<std::mutex> lk(mu_);
        if (!active_released_) {
            active_released_ = true;
            active_release_.set_value();
        }
    }

    void arm_capabilities_barrier() {
        std::lock_guard<std::mutex> lk(mu_);
        caps_entered_ = std::promise<void>();
        caps_entered_fut_ = caps_entered_.get_future();
        caps_release_ = std::promise<void>();
        caps_release_fut_ = caps_release_.get_future().share();
        caps_armed_ = true;
        caps_released_ = false;
    }
    void wait_capabilities_entered() { caps_entered_fut_.wait(); }
    void release_capabilities() {
        std::lock_guard<std::mutex> lk(mu_);
        if (!caps_released_) {
            caps_released_ = true;
            caps_release_.set_value();
        }
    }
    VsgConfig last_tx_cfg() const {
        std::lock_guard<std::mutex> lk(mu_);
        return last_tx_cfg_;
    }

    const HardwareCapabilities& capabilities() const noexcept override {
        std::shared_future<void> wait_fut;
        try {
            {
                std::lock_guard<std::mutex> lk(mu_);
                if (caps_armed_) {
                    caps_armed_ = false;
                    caps_entered_.set_value();
                    wait_fut = caps_release_fut_;
                }
            }
            if (wait_fut.valid()) wait_fut.wait();
        } catch (...) {}
        return inner_->capabilities();
    }
    IHardwareCalibrator& calibrator() noexcept override { return inner_->calibrator(); }
    void publish_calibration_snapshot(std::unique_ptr<const ICalibrationSnapshot> s) override {
        inner_->publish_calibration_snapshot(std::move(s));
    }
    std::uint64_t active_calibration_version() const noexcept override {
        return inner_->active_calibration_version();
    }
    std::string active_calibration_summary() const override {
        return inner_->active_calibration_summary();
    }
    double lookup_fixture_loss_db(double f, std::size_t ch, RfDirection d,
                                  std::string_view fid = "") const override {
        return inner_->lookup_fixture_loss_db(f, ch, d, fid);
    }
    double lookup_port_fixture_loss_db(double f, std::string_view pid,
                                       std::string_view fid = "") const override {
        return inner_->lookup_port_fixture_loss_db(f, pid, fid);
    }
    Result<void> validate_vsa_config(const VsaConfig& c) const override {
        return inner_->validate_vsa_config(c);
    }
    double nominal_rx_gain_db(double p) const noexcept override { return inner_->nominal_rx_gain_db(p); }
    double nominal_tx_gain_db(double p) const noexcept override { return inner_->nominal_tx_gain_db(p); }
    double nominal_tx_power_dbm_for_gain(double g) const noexcept override {
        return inner_->nominal_tx_power_dbm_for_gain(g);
    }
    Result<CalibratedIqBurst> capture_calibrated_burst(const VsaConfig& c) override {
        return inner_->capture_calibrated_burst(c);
    }
    Result<CalibratedIqBurst> capture_raw_uncalibrated_burst(const VsaConfig& c) override {
        return inner_->capture_raw_uncalibrated_burst(c);
    }
    Result<void> start_tx_waveform(const IdealBasebandWaveform& w, const VsgConfig& c) override {
        return inner_->start_tx_waveform(w, c);
    }
    Result<void> start_tx_waveform_shared(std::shared_ptr<const IdealBasebandWaveform> w,
                                          const VsgConfig& c) override {
        auto res = inner_->start_tx_waveform_shared(std::move(w), c);
        std::shared_future<void> wait_fut;
        {
            std::lock_guard<std::mutex> lk(mu_);
            if (res) last_tx_cfg_ = c;
            if (armed_ && c.channels.size() >= min_ch_barrier_) {
                armed_ = false;
                entered_.set_value();
                wait_fut = release_fut_;
            }
        }
        if (wait_fut.valid()) wait_fut.wait();
        return res;
    }
    Result<void> stop_tx() override { return inner_->stop_tx(); }
    Result<void> stop_tx_channels(std::span<const std::size_t> chs) override {
        return inner_->stop_tx_channels(chs);
    }
    bool is_tx_active() const noexcept override { return inner_->is_tx_active(); }
    bool is_tx_active_on_channels(std::span<const std::size_t> chs) const noexcept override {
        const bool active = inner_->is_tx_active_on_channels(chs);
        std::shared_future<void> wait_fut;
        try {
            {
                std::lock_guard<std::mutex> lk(mu_);
                if (active_armed_ && chs.size() >= active_min_ch_) {
                    active_armed_ = false;
                    active_entered_.set_value();
                    wait_fut = active_release_fut_;
                }
            }
            if (wait_fut.valid()) wait_fut.wait();
        } catch (...) {}
        return active;
    }

private:
    std::unique_ptr<IRfDevice> inner_;
    mutable std::mutex mu_;
    bool armed_{false};
    bool released_{true};
    std::size_t min_ch_barrier_{2};
    std::promise<void> entered_;
    std::future<void> entered_fut_;
    std::promise<void> release_;
    std::shared_future<void> release_fut_;
    mutable bool active_armed_{false};
    bool active_released_{true};
    std::size_t active_min_ch_{2};
    mutable std::promise<void> active_entered_;
    std::future<void> active_entered_fut_;
    std::promise<void> active_release_;
    std::shared_future<void> active_release_fut_;
    mutable bool caps_armed_{false};
    bool caps_released_{true};
    mutable std::promise<void> caps_entered_;
    std::future<void> caps_entered_fut_;
    std::promise<void> caps_release_;
    std::shared_future<void> caps_release_fut_;
    VsgConfig last_tx_cfg_;
};

struct ScopedPromiseRelease {
    std::promise<void>* p{nullptr};
    bool done{false};
    void release() {
        if (p && !done) {
            done = true;
            p->set_value();
        }
    }
    ~ScopedPromiseRelease() { release(); }
};

struct ScopedBarrierRelease {
    BarrierTxWrapperDevice* dev{nullptr};
    int kind{0}; // 0=tx_start, 1=active_check, 2=capabilities
    ~ScopedBarrierRelease() {
        if (!dev) return;
        if (kind == 1) dev->release_active_check();
        else if (kind == 2) dev->release_capabilities();
        else dev->release_tx_start();
    }
};

class BlockingWaveformGenerator final : public IWaveformGenerator {
public:
    BlockingWaveformGenerator(std::promise<void>& entered, std::shared_future<void> release)
        : entered_(entered), release_(std::move(release)) {}
    Result<IdealBasebandWaveform> generate(const ParameterMap& params) override {
        entered_.set_value();
        release_.wait();
        if (params.contains("fail")) {
            return make_error(ErrorCode::InvalidArgument, "simulated generation failure");
        }
        IdealBasebandWaveform wf;
        wf.standard_name = "SLOWTX";
        wf.sample_rate_hz = 10e6;
        wf.occupied_bw_hz = 1e6;
        wf.num_channels = 1;
        wf.packet_samples = 256;
        wf.samples.assign(256, ComplexF{1.0f, 0.0f});
        return wf;
    }
private:
    std::promise<void>& entered_;
    std::shared_future<void> release_;
};

class BlockingStandardModule final : public IStandardModule {
public:
    BlockingStandardModule(std::promise<void>& entered,
                           std::shared_future<void> release,
                           std::string pfx = "SLOWTX")
        : entered_(entered), release_(std::move(release)), pfx_(std::move(pfx)) {}
    std::string name() const override { return pfx_; }
    std::string scpi_prefix() const override { return pfx_; }
    std::string version() const override { return "1.0.0"; }
    std::unique_ptr<IWaveformGenerator> create_waveform_generator() const override {
        return std::make_unique<BlockingWaveformGenerator>(entered_, release_);
    }
    std::unique_ptr<IDemodulator> create_demodulator() const override { return nullptr; }
private:
    std::promise<void>& entered_;
    std::shared_future<void> release_;
    std::string pfx_;
};

struct TxTestEnv {
    ScopedTempPath db;
    BarrierTxWrapperDevice* barrier_dev{nullptr};
    std::shared_ptr<SqliteCalibrationStore> store;
    std::unique_ptr<HostEngine> engine;
    std::unique_ptr<scpi::ScpiRouter> router;

    explicit TxTestEnv(const std::string& db_name, const std::string& serial, bool with_wifi = false)
        : db(db_name) {
        auto wrapper = std::make_unique<BarrierTxWrapperDevice>(
            std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::X410, serial));
        barrier_dev = wrapper.get();
        store = std::make_shared<SqliteCalibrationStore>(db.string());
        EXPECT_TRUE(store->initialize().has_value());
        engine = std::make_unique<HostEngine>(std::move(wrapper), store, 2);
        EXPECT_TRUE(engine->standards().register_module(standards::create_gprf_module()).has_value());
        if (with_wifi) {
            EXPECT_TRUE(engine->standards().register_module(standards::create_wifi_module()).has_value());
        }
        EXPECT_TRUE(engine->initialize().has_value());
        router = std::make_unique<scpi::ScpiRouter>(*engine);
        EXPECT_TRUE(router->register_inst({"INST1", {0}, 0}).has_value() &&
                    router->register_inst({"INST2", {0, 1}, 0}).has_value() &&
                    router->register_inst({"INST3", {1}, 0}).has_value());
    }
};

} // namespace astrolabe::test
