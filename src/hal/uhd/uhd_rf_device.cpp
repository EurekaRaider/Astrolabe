#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/hal/uhd/uhd_rf_device.hpp>

#include <uhd/types/tune_request.hpp>
#include <uhd/usrp/multi_usrp.hpp>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <numbers>
#include <sstream>
#include <thread>

namespace astrolabe::hal {

namespace {

struct UhdCalPoint {
    double freq_hz{0.0};
    double gain_db{0.0};
    double offset_db{0.0};
};

class UhdCalibrationSnapshot final : public ICalibrationSnapshot {
public:
    std::uint64_t ver{0};
    std::string backend{"uhd"};
    std::string model{"uhd_linear_iq_v1"};
    double freq_ppm{0.0};
    ComplexF dc_offset{0.0f, 0.0f};
    float iq_m00{1.0f};
    float iq_m01{0.0f};
    float iq_m10{0.0f};
    float iq_m11{1.0f};
    std::vector<UhdCalPoint> rx_table;
    std::vector<FixturePathLossPoint> fixture_losses;

    std::uint64_t version() const noexcept override { return ver; }
    std::string backend_type() const override { return backend; }
    std::string model_type() const override { return model; }
    double freq_offset_ppm() const noexcept override { return freq_ppm; }
    std::string summary() const override {
        std::ostringstream oss;
        oss << "ver=" << ver << ",backend=" << backend << ",rx_pts=" << rx_table.size()
            << ",freq_ppm=" << freq_ppm;
        return oss.str();
    }

    double lookup_rx_offset_db(double freq_hz) const noexcept {
        if (rx_table.empty()) return 0.0;
        if (rx_table.size() == 1 || freq_hz <= rx_table.front().freq_hz) {
            return rx_table.front().offset_db;
        }
        if (freq_hz >= rx_table.back().freq_hz) return rx_table.back().offset_db;
        for (std::size_t i = 0; i + 1 < rx_table.size(); ++i) {
            if (freq_hz >= rx_table[i].freq_hz && freq_hz <= rx_table[i + 1].freq_hz) {
                const double t = (freq_hz - rx_table[i].freq_hz) /
                                 std::max(1.0, rx_table[i + 1].freq_hz - rx_table[i].freq_hz);
                return rx_table[i].offset_db +
                       t * (rx_table[i + 1].offset_db - rx_table[i].offset_db);
            }
        }
        return rx_table.back().offset_db;
    }

    double lookup_fixture_loss_db(double freq_hz) const noexcept {
        if (fixture_losses.empty()) return 0.0;
        if (fixture_losses.size() == 1 || freq_hz <= fixture_losses.front().freq_hz) {
            return fixture_losses.front().loss_db;
        }
        if (freq_hz >= fixture_losses.back().freq_hz) return fixture_losses.back().loss_db;
        for (std::size_t i = 0; i + 1 < fixture_losses.size(); ++i) {
            if (freq_hz >= fixture_losses[i].freq_hz &&
                freq_hz <= fixture_losses[i + 1].freq_hz) {
                const double t = (freq_hz - fixture_losses[i].freq_hz) /
                                 std::max(1.0, fixture_losses[i + 1].freq_hz -
                                                   fixture_losses[i].freq_hz);
                return fixture_losses[i].loss_db +
                       t * (fixture_losses[i + 1].loss_db - fixture_losses[i].loss_db);
            }
        }
        return fixture_losses.back().loss_db;
    }
};

class UhdHardwareCalibrator final : public IHardwareCalibrator {
public:
    explicit UhdHardwareCalibrator(std::string backend) : backend_(std::move(backend)) {}

    std::string backend_type() const override { return backend_; }
    std::string model_type() const override { return "uhd_linear_iq_v1"; }

    Result<void> record_point(const CalibrationPoint& pt) override {
        std::lock_guard<std::mutex> lock(mu_);
        if (pt.type == CalEntryType::RxPower) {
            rx_pts_.push_back(UhdCalPoint{pt.freq_hz, pt.gain_db,
                                          pt.reference_value - pt.measured_value});
        } else if (pt.type == CalEntryType::FreqPpm) {
            freq_ppm_ = pt.reference_value;
        }
        return {};
    }

    Result<void> clear_staged() override {
        std::lock_guard<std::mutex> lock(mu_);
        rx_pts_.clear();
        freq_ppm_ = 0.0;
        return {};
    }

    Result<std::string> serialize_payload() const override {
        std::lock_guard<std::mutex> lock(mu_);
        std::ostringstream oss;
        oss << std::setprecision(12) << "freq_ppm=" << freq_ppm_ << "\n";
        for (const auto& p : rx_pts_) {
            oss << "rx=" << p.freq_hz << "," << p.gain_db << "," << p.offset_db << "\n";
        }
        return oss.str();
    }

    Result<std::unique_ptr<const ICalibrationSnapshot>> compile_snapshot(
        std::uint64_t version,
        const std::string& payload_blob,
        const std::vector<FixturePathLossPoint>& fixture_losses) const override {
        auto snap = std::make_unique<UhdCalibrationSnapshot>();
        snap->ver = version;
        snap->backend = backend_;
        snap->fixture_losses = fixture_losses;
        std::istringstream iss(payload_blob);
        std::string line;
        while (std::getline(iss, line)) {
            const auto eq = line.find('=');
            if (eq == std::string::npos) continue;
            const auto k = line.substr(0, eq);
            const auto v = line.substr(eq + 1);
            if (k == "freq_ppm") {
                snap->freq_ppm = std::stod(v);
            } else if (k == "rx") {
                std::istringstream csv(v);
                std::string f_s, g_s, o_s;
                if (std::getline(csv, f_s, ',') && std::getline(csv, g_s, ',') &&
                    std::getline(csv, o_s, ',')) {
                    snap->rx_table.push_back(
                        UhdCalPoint{std::stod(f_s), std::stod(g_s), std::stod(o_s)});
                }
            }
        }
        std::sort(snap->rx_table.begin(), snap->rx_table.end(),
                  [](const auto& a, const auto& b) { return a.freq_hz < b.freq_hz; });
        return std::unique_ptr<const ICalibrationSnapshot>(std::move(snap));
    }

    std::unique_ptr<const ICalibrationSnapshot> make_default_snapshot(
        const std::vector<FixturePathLossPoint>& fixture_losses) const override {
        auto snap = std::make_unique<UhdCalibrationSnapshot>();
        snap->backend = backend_;
        snap->fixture_losses = fixture_losses;
        return snap;
    }

private:
    std::string backend_;
    mutable std::mutex mu_;
    std::vector<UhdCalPoint> rx_pts_;
    double freq_ppm_{0.0};
};

} // namespace

struct UhdRfDevice::Impl {
    uhd::usrp::multi_usrp::sptr usrp;
    HardwareCapabilities caps;
    std::unique_ptr<UhdHardwareCalibrator> calibrator;
    AtomicSnapshot<ICalibrationSnapshot> active_cal;
    std::atomic<bool> tx_active{false};
    std::thread tx_thread;
};

UhdRfDevice::UhdRfDevice(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}

UhdRfDevice::~UhdRfDevice() {
    (void)stop_tx();
}

Result<std::unique_ptr<UhdRfDevice>> UhdRfDevice::open(const std::string& uhd_args) {
    try {
        auto impl = std::make_unique<Impl>();
        impl->usrp = uhd::usrp::multi_usrp::make(uhd_args);
        const std::string mboard = impl->usrp->get_mboard_name(0);
        auto info = impl->usrp->get_usrp_rx_info(0);

        impl->caps.model_name = "Ettus USRP " + mboard;
        impl->caps.serial = info.has_key("mboard_serial") ? info["mboard_serial"] : "UNKNOWN";
        impl->caps.num_rx_channels = impl->usrp->get_rx_num_channels();
        impl->caps.num_tx_channels = impl->usrp->get_tx_num_channels();

        auto freq_range = impl->usrp->get_fe_rx_freq_range(0);
        impl->caps.min_freq_hz = freq_range.start();
        impl->caps.max_freq_hz = freq_range.stop();

        if (mboard.find("X410") != std::string::npos || mboard.find("x410") != std::string::npos) {
            impl->caps.backend_type = "uhd_x410";
            impl->caps.max_instantaneous_bw_hz = 400e6;
            impl->caps.usable_flat_bw_hz = 320e6;
            impl->caps.max_sample_rate_hz = 491.52e6;
            impl->caps.supports_mimo_coherent = (impl->caps.num_rx_channels >= 2);
            impl->caps.supports_multi_dut = (impl->caps.num_rx_channels >= 2);
            impl->caps.supports_hw_replay = true;
            impl->caps.typical_evm_floor_db = -50.0;
        } else {
            impl->caps.backend_type = "uhd_b200";
            impl->caps.max_instantaneous_bw_hz = 56e6;
            impl->caps.usable_flat_bw_hz = 40e6;
            impl->caps.max_sample_rate_hz = 61.44e6;
            impl->caps.supports_mimo_coherent = false;
            impl->caps.supports_multi_dut = false;
            impl->caps.supports_hw_replay = false;
            impl->caps.typical_evm_floor_db = -38.0;
        }

        impl->calibrator = std::make_unique<UhdHardwareCalibrator>(impl->caps.backend_type);
        impl->active_cal.publish(impl->calibrator->make_default_snapshot({}));
        return std::unique_ptr<UhdRfDevice>(new UhdRfDevice(std::move(impl)));
    } catch (const std::exception& ex) {
        return make_error(ErrorCode::HardwareIoError,
                          std::string("Failed to open UHD USRP: ") + ex.what());
    }
}

const HardwareCapabilities& UhdRfDevice::capabilities() const noexcept { return impl_->caps; }
IHardwareCalibrator& UhdRfDevice::calibrator() noexcept { return *impl_->calibrator; }

void UhdRfDevice::publish_calibration_snapshot(
    std::unique_ptr<const ICalibrationSnapshot> snapshot) {
    impl_->active_cal.publish(std::move(snapshot));
}

std::uint64_t UhdRfDevice::active_calibration_version() const noexcept {
    auto g = impl_->active_cal.acquire();
    return g ? g->version() : 0;
}

std::string UhdRfDevice::active_calibration_summary() const {
    auto g = impl_->active_cal.acquire();
    return g ? g->summary() : "uncalibrated";
}

Result<void> UhdRfDevice::validate_vsa_config(const VsaConfig& cfg) const {
    if (cfg.center_freq_hz < impl_->caps.min_freq_hz ||
        cfg.center_freq_hz > impl_->caps.max_freq_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Frequency out of USRP tuning range");
    }
    if (cfg.bandwidth_hz > impl_->caps.max_instantaneous_bw_hz) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Bandwidth exceeds USRP single-shot limit");
    }
    return {};
}

Result<CalibratedIqBurst> UhdRfDevice::capture_calibrated_burst(const VsaConfig& cfg) {
    if (auto v = validate_vsa_config(cfg); !v) {
        return std::unexpected(v.error());
    }
    try {
        const auto num_ch = cfg.channels.size();
        const auto n_samp = static_cast<std::size_t>(
            std::max<double>(64.0, std::round(cfg.sample_rate_hz * cfg.capture_time_s)));

        for (std::size_t ch : cfg.channels) {
            impl_->usrp->set_rx_rate(cfg.sample_rate_hz, ch);
            impl_->usrp->set_rx_freq(uhd::tune_request_t(cfg.center_freq_hz), ch);
            impl_->usrp->set_rx_bandwidth(cfg.bandwidth_hz, ch);
        }

        uhd::stream_args_t stream_args("fc32", "sc16");
        stream_args.channels = cfg.channels;
        auto rx_stream = impl_->usrp->get_rx_stream(stream_args);

        CalibratedIqBurst burst;
        burst.meta.center_freq_hz = cfg.center_freq_hz;
        burst.meta.sample_rate_hz = impl_->usrp->get_rx_rate(cfg.channels[0]);
        burst.meta.bandwidth_hz = cfg.bandwidth_hz;
        burst.meta.num_channels = num_ch;
        burst.meta.samples_per_channel = n_samp;
        burst.samples.resize(num_ch * n_samp);

        uhd::stream_cmd_t cmd(uhd::stream_cmd_t::STREAM_MODE_NUM_SAMPS_AND_DONE);
        cmd.num_samps = n_samp;
        cmd.stream_now = (num_ch == 1);
        if (!cmd.stream_now) {
            cmd.time_spec = impl_->usrp->get_time_now() + uhd::time_spec_t(0.05);
        }
        rx_stream->issue_stream_cmd(cmd);

        std::size_t received = 0;
        uhd::rx_metadata_t md;
        std::vector<ComplexF*> ptrs(num_ch);
        while (received < n_samp) {
            for (std::size_t c = 0; c < num_ch; ++c) {
                ptrs[c] = burst.samples.data() + c * n_samp + received;
            }
            const std::size_t got = rx_stream->recv(ptrs, n_samp - received, md, 2.0);
            if (md.error_code != uhd::rx_metadata_t::ERROR_CODE_NONE) {
                return make_error(ErrorCode::HardwareIoError,
                                  "UHD RX error: " + md.strerror());
            }
            received += got;
        }

        // Apply active RCU calibration snapshot via fused SIMD kernel
        auto cal_guard = impl_->active_cal.acquire();
        if (const auto* ucal =
                cal_guard ? dynamic_cast<const UhdCalibrationSnapshot*>(cal_guard.get())
                          : nullptr) {
            burst.meta.calibration_version = ucal->version();
            const double total_db = ucal->lookup_rx_offset_db(cfg.center_freq_hz) +
                                    ucal->lookup_fixture_loss_db(cfg.center_freq_hz);
            const float scale = static_cast<float>(std::pow(10.0, total_db / 20.0));
            for (std::size_t c = 0; c < num_ch; ++c) {
                dsp::apply_rx_linear_cal_inplace(burst.channel_mutable_view(c), ucal->dc_offset,
                                                 scale * ucal->iq_m00, scale * ucal->iq_m01,
                                                 scale * ucal->iq_m10, scale * ucal->iq_m11);
            }
        }
        return burst;
    } catch (const std::exception& ex) {
        return make_error(ErrorCode::HardwareIoError,
                          std::string("UHD capture exception: ") + ex.what());
    }
}

Result<void> UhdRfDevice::start_tx_waveform(const IdealBasebandWaveform& waveform,
                                            const VsgConfig& cfg) {
    (void)stop_tx();
    if (waveform.samples.empty()) {
        return make_error(ErrorCode::InvalidArgument, "Empty TX waveform");
    }
    impl_->tx_active.store(true, std::memory_order_release);
    impl_->tx_thread = std::thread([this, wf = waveform, cfg]() {
        try {
            for (std::size_t ch : cfg.channels) {
                impl_->usrp->set_tx_rate(wf.sample_rate_hz, ch);
                impl_->usrp->set_tx_freq(uhd::tune_request_t(cfg.center_freq_hz), ch);
            }
            uhd::stream_args_t args("fc32", "sc16");
            args.channels = cfg.channels;
            auto tx_stream = impl_->usrp->get_tx_stream(args);
            uhd::tx_metadata_t md;
            md.start_of_burst = true;
            md.end_of_burst = false;
            std::uint64_t loops = 0;
            while (impl_->tx_active.load(std::memory_order_acquire)) {
                tx_stream->send(wf.samples.data(), wf.samples.size(), md);
                md.start_of_burst = false;
                if (cfg.repeat_count > 0 && ++loops >= cfg.repeat_count) {
                    break;
                }
            }
            md.end_of_burst = true;
            tx_stream->send("", 0, md);
        } catch (...) {
        }
        impl_->tx_active.store(false, std::memory_order_release);
    });
    return {};
}

Result<void> UhdRfDevice::stop_tx() {
    impl_->tx_active.store(false, std::memory_order_release);
    if (impl_->tx_thread.joinable()) {
        impl_->tx_thread.join();
    }
    return {};
}

bool UhdRfDevice::is_tx_active() const noexcept {
    return impl_->tx_active.load(std::memory_order_acquire);
}

} // namespace astrolabe::hal
