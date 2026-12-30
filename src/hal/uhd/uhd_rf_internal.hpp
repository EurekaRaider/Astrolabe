#pragma once

#include "uhd_cal_internal.hpp"

#include <astrolabe/core/atomic_snapshot.hpp>
#include <astrolabe/hal/uhd/uhd_rf_device.hpp>

#include <uhd/stream.hpp>
#include <uhd/types/metadata.hpp>
#include <uhd/types/stream_cmd.hpp>
#include <uhd/usrp/multi_usrp.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace astrolabe::hal {

// Automatic zero-IF digital LO offset is restricted strictly to direct-conversion AD9361 B200
// boards and bounded by BOTH analog front-end headroom and digital Nyquist headroom so the shifted
// passband [lo_off - bw/2, lo_off + bw/2] never clips against +/-0.5 * sample_rate_hz.
[[nodiscard]] inline double compute_uhd_auto_lo_offset_hz(const HardwareCapabilities& caps,
                                                          double sample_rate_hz,
                                                          double bw_hz) noexcept {
    if (caps.backend_type != "uhd_b200" || !std::isfinite(sample_rate_hz) ||
        !std::isfinite(bw_hz) || sample_rate_hz <= bw_hz ||
        bw_hz > 0.5 * caps.max_instantaneous_bw_hz) {
        return 0.0;
    }
    const double analog_headroom_hz =
        0.5 * std::max(0.0, caps.max_instantaneous_bw_hz - bw_hz);
    const double digital_headroom_hz = 0.5 * std::max(0.0, sample_rate_hz - bw_hz);
    const double max_lo_off_hz = std::min(analog_headroom_hz, digital_headroom_hz);
    return std::min(0.25 * sample_rate_hz, max_lo_off_hz);
}

inline void populate_uhd_profile_caps(const std::string& mboard, HardwareCapabilities& caps) {
    if (mboard.find("X410") != std::string::npos || mboard.find("x410") != std::string::npos) {
        caps.backend_type = "uhd_x410";
        caps.max_instantaneous_bw_hz = 400e6;
        caps.usable_flat_bw_hz = 320e6;
        caps.max_sample_rate_hz = 491.52e6;
        caps.supports_mimo_coherent = (caps.num_rx_channels >= 2);
        caps.supports_multi_dut = (caps.num_rx_channels >= 2);
        // Software host-side chunked streaming is used until RFNoC Replay block is wired.
        caps.supports_hw_replay = false;
        caps.typical_evm_floor_db = -50.0;
        caps.rx_min_ref_level_dbm = -75.0;
        caps.rx_max_ref_level_dbm = -5.0;
        caps.rx_max_peak_input_dbm = 0.0;
        caps.rx_zero_dbfs_gain_db = 0.0;
        caps.rx_noise_figure_db = 6.0;
        caps.rx_instantaneous_dr_db = 76.0;
    } else {
        caps.backend_type = "uhd_b200";
        caps.max_instantaneous_bw_hz = 56e6;
        caps.usable_flat_bw_hz = 40e6;
        caps.max_sample_rate_hz = 61.44e6;
        caps.supports_mimo_coherent = false;
        caps.supports_multi_dut = false;
        caps.supports_hw_replay = false;
        caps.typical_evm_floor_db = -38.0;
        caps.rx_min_ref_level_dbm = -70.0;
        caps.rx_max_ref_level_dbm = -5.0;
        caps.rx_max_peak_input_dbm = 0.0;
        caps.rx_zero_dbfs_gain_db = 16.0;
        caps.rx_noise_figure_db = 8.0;
        caps.rx_instantaneous_dr_db = 62.0;
    }
}

[[nodiscard]] inline Result<void> init_uhd_device_capabilities(uhd::usrp::multi_usrp& usrp,
                                                               HardwareCapabilities& caps) {
    const std::string mboard = usrp.get_mboard_name(0);
    auto info = usrp.get_usrp_rx_info(0);
    caps.model_name = "Ettus USRP " + mboard;
    caps.serial = info.has_key("mboard_serial") ? info["mboard_serial"] : "UNKNOWN";
    caps.num_rx_channels = usrp.get_rx_num_channels();
    caps.num_tx_channels = usrp.get_tx_num_channels();
    if (caps.num_rx_channels == 0 || caps.num_tx_channels == 0) {
        return make_error(ErrorCode::HardwareIoError,
                          "UHD device reports zero RX or TX channels");
    }
    const auto freq_range = usrp.get_fe_rx_freq_range(0);
    caps.min_freq_hz = freq_range.start();
    caps.max_freq_hz = freq_range.stop();
    const auto rx_gain_range = usrp.get_rx_gain_range(0);
    caps.rx_min_gain_db = rx_gain_range.start();
    caps.rx_max_gain_db = rx_gain_range.stop();
    const auto tx_gain_range = usrp.get_tx_gain_range(0);
    caps.tx_min_gain_db = tx_gain_range.start();
    caps.tx_max_gain_db = tx_gain_range.stop();
    caps.tx_zero_dbm_gain_db = std::clamp(caps.tx_max_gain_db - 20.0, caps.tx_min_gain_db,
                                          std::max(caps.tx_min_gain_db, 70.0));
    populate_uhd_profile_caps(mboard, caps);
    return {};
}

inline void abort_and_drain_rx_stream(const uhd::rx_streamer::sptr& rx_stream,
                                      std::size_t num_ch) noexcept {
    if (!rx_stream || num_ch == 0) return;
    try {
        uhd::stream_cmd_t stop_cmd(uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS);
        stop_cmd.stream_now = true;
        rx_stream->issue_stream_cmd(stop_cmd);

        constexpr std::size_t kDrainChunk = 2048;
        std::vector<ComplexF> scratch(num_ch * kDrainChunk);
        std::vector<void*> drain_ptrs(num_ch);
        for (std::size_t c = 0; c < num_ch; ++c) {
            drain_ptrs[c] = static_cast<void*>(scratch.data() + c * kDrainChunk);
        }
        uhd::rx_metadata_t drain_md;
        for (int iter = 0; iter < 64; ++iter) {
            const std::size_t drained = rx_stream->recv(drain_ptrs, kDrainChunk, drain_md, 0.02);
            if (drained == 0 && drain_md.error_code == uhd::rx_metadata_t::ERROR_CODE_TIMEOUT) {
                break;
            }
        }
    } catch (...) {
        // Best-effort hardware FIFO drain on mid-burst RX failure.
    }
}

namespace detail {

struct UhdRfDeviceImpl {
    struct TxRunner {
        std::vector<std::size_t> channels;
        double tuned_freq_hz{0.0};
        double req_sample_rate_hz{0.0};
        double actual_sample_rate_hz{0.0};
        double est_analog_bw_hz{0.0};
        double actual_analog_bw_hz{0.0};
        std::atomic<bool> active{false};
        std::thread worker;

        ~TxRunner() { stop(); }

        void stop() noexcept {
            active.store(false, std::memory_order_release);
            if (worker.joinable()) {
                worker.join();
            }
        }
    };

    struct TunedRxChannelState {
        bool valid{false};
        double req_rate_hz{0.0};
        double actual_rate_hz{0.0};
        double center_freq_hz{0.0};
        double lo_offset_hz{0.0};
        double analog_bw_hz{0.0};
        double req_gain_db{0.0};
        double actual_gain_db{0.0};
    };

    // Guarded concurrency invariants & strict lock hierarchy:
    // - rx_stream_mu -> hw_mu: serializes RX tune + recv() + cached_rx_stream across concurrent RX
    //   callers without blocking TX control/stop.
    // - tx_start_mu -> {hw_mu, tx_ctrl_mu}: serializes concurrent start_tx_waveform_shared calls;
    //   stop_tx* NEVER acquires tx_start_mu (bumps per-channel ch_stop_epoch under tx_ctrl_mu).
    // - tx_ctrl_mu: guards tx_runners and ch_stop_epoch; NEVER held across worker.join().
    // - hw_mu: serializes UHD multi_usrp control/stream setup and rx_tuned_state; NEVER held across
    //   recv/send.
    // Note: usrp MUST be declared before cached_rx_stream and tx_runners so streamers tear down
    // before multi_usrp closes the underlying transport.
    std::mutex rx_stream_mu;
    std::mutex tx_start_mu;
    std::mutex tx_ctrl_mu;
    std::mutex hw_mu;
    uhd::usrp::multi_usrp::sptr usrp;
    uhd::rx_streamer::sptr cached_rx_stream;
    std::vector<std::size_t> cached_rx_channels;
    std::vector<TunedRxChannelState> rx_tuned_state;
    HardwareCapabilities caps;
    std::unique_ptr<detail::UhdHardwareCalibrator> calibrator;
    AtomicSnapshot<ICalibrationSnapshot> active_cal;
    std::vector<std::unique_ptr<TxRunner>> tx_runners;
    std::vector<std::uint64_t> ch_stop_epoch;
    std::vector<std::size_t> ch_stopping_count;
    std::condition_variable tx_teardown_cv;

    [[nodiscard]] static bool channels_overlap(const std::vector<std::size_t>& a,
                                               std::span<const std::size_t> b) noexcept {
        for (std::size_t ca : a) {
            for (std::size_t cb : b) {
                if (ca == cb) return true;
            }
        }
        return false;
    }

    // Checks while holding tx_ctrl_mu whether any non-overlapping active TxRunner shares a
    // 2-channel daughterboard/RFIC bank (ch / 2) with incompatible LO, sample rate, or bandwidth.
    [[nodiscard]] Result<void> check_tx_bank_conflict_locked(
        std::span<const std::size_t> req_chs,
        double tuned_freq_hz,
        double req_rate_hz,
        double analog_bw_hz) const {
        for (const auto& r : tx_runners) {
            if (!r || !r->active.load(std::memory_order_acquire) ||
                channels_overlap(r->channels, req_chs)) {
                continue;
            }
            const bool freq_ok = std::abs(tuned_freq_hz - r->tuned_freq_hz) <= 1.0;
            const bool rate_ok = std::abs(req_rate_hz - r->req_sample_rate_hz) <= 1.0 ||
                                 std::abs(req_rate_hz - r->actual_sample_rate_hz) <= 1.0;
            const bool bw_ok = std::abs(analog_bw_hz - r->est_analog_bw_hz) <= 1.0 ||
                               std::abs(analog_bw_hz - r->actual_analog_bw_hz) <= 1.0;
            if (freq_ok && rate_ok && bw_ok) {
                continue;
            }
            for (std::size_t req_ch : req_chs) {
                for (std::size_t act_ch : r->channels) {
                    if ((req_ch / 2) == (act_ch / 2)) {
                        return make_error(
                            ErrorCode::HardwareCapabilityExceeded,
                            "Daughterboard TX bank conflict: channel " + std::to_string(req_ch) +
                                " shares TX LO/clock bank with active channel " +
                                std::to_string(act_ch));
                    }
                }
            }
        }
        return {};
    }

    // Extracts runners to stop while holding tx_ctrl_mu; caller MUST call
    // teardown_extracted_runners() AFTER unlocking tx_ctrl_mu.
    [[nodiscard]] std::vector<std::unique_ptr<TxRunner>> extract_overlapping_locked(
        std::span<const std::size_t> channels) {
        std::vector<std::unique_ptr<TxRunner>> to_stop;
        auto it = tx_runners.begin();
        while (it != tx_runners.end()) {
            const bool hit = channels.empty() || channels_overlap((*it)->channels, channels);
            if (hit) {
                for (std::size_t ch : (*it)->channels) {
                    if (ch < ch_stopping_count.size()) ++ch_stopping_count[ch];
                }
                to_stop.push_back(std::move(*it));
                it = tx_runners.erase(it);
            } else {
                ++it;
            }
        }
        return to_stop;
    }

    [[nodiscard]] bool any_channel_stopping_locked(std::span<const std::size_t> tx_chs) const noexcept {
        for (std::size_t ch : tx_chs) {
            if (ch < ch_stopping_count.size() && ch_stopping_count[ch] > 0) return true;
            const std::size_t sib = ch ^ 1u;
            if (sib < ch_stopping_count.size() && ch_stopping_count[sib] > 0) return true;
        }
        return false;
    }

    [[nodiscard]] bool bank_has_live_sibling_locked(std::size_t ch) const noexcept {
        const std::size_t sib = ch ^ 1u;
        for (const auto& r : tx_runners) {
            if (!r || !r->active.load(std::memory_order_acquire)) continue;
            if (std::find(r->channels.begin(), r->channels.end(), sib) != r->channels.end()) {
                return true;
            }
        }
        return false;
    }

    void teardown_extracted_runners(std::vector<std::unique_ptr<TxRunner>>& to_stop) noexcept {
        if (to_stop.empty()) return;
        std::vector<std::size_t> stopped_chs;
        for (const auto& r : to_stop) {
            if (r) stopped_chs.insert(stopped_chs.end(), r->channels.begin(), r->channels.end());
        }
        stop_runners(to_stop);
        to_stop.clear(); // Destroys captured uhd::tx_streamer::sptr outside tx_ctrl_mu
        {
            std::lock_guard<std::mutex> ctrl_lock(tx_ctrl_mu);
            for (std::size_t ch : stopped_chs) {
                if (ch < ch_stopping_count.size() && ch_stopping_count[ch] > 0) {
                    --ch_stopping_count[ch];
                }
            }
        }
        tx_teardown_cv.notify_all();
    }

    [[nodiscard]] Result<std::vector<std::uint64_t>> prepare_tx_start_channels(
        std::span<const std::size_t> tx_chs,
        double tuned_freq_hz,
        double req_rate_hz,
        double analog_bw_hz,
        std::vector<bool>& live_sibling_banks_out) {
        std::vector<std::uint64_t> start_epochs(tx_chs.size(), 0);
        std::vector<std::unique_ptr<TxRunner>> to_stop;
        {
            std::lock_guard<std::mutex> ctrl_lock(tx_ctrl_mu);
            if (auto bank_ok = check_tx_bank_conflict_locked(tx_chs, tuned_freq_hz, req_rate_hz,
                                                             analog_bw_hz);
                !bank_ok) {
                return std::unexpected(bank_ok.error());
            }
            for (std::size_t c = 0; c < tx_chs.size(); ++c) {
                if (tx_chs[c] < ch_stop_epoch.size()) start_epochs[c] = ch_stop_epoch[tx_chs[c]];
            }
            to_stop = extract_overlapping_locked(tx_chs);
        }
        teardown_extracted_runners(to_stop);
        std::unique_lock<std::mutex> ctrl_lock(tx_ctrl_mu);
        tx_teardown_cv.wait(ctrl_lock, [&]() { return !any_channel_stopping_locked(tx_chs); });
        live_sibling_banks_out.assign(tx_chs.size(), false);
        for (std::size_t c = 0; c < tx_chs.size(); ++c) {
            live_sibling_banks_out[c] = bank_has_live_sibling_locked(tx_chs[c]);
        }
        return start_epochs;
    }

    static void stop_runners(std::vector<std::unique_ptr<TxRunner>>& runners) noexcept {
        for (auto& r : runners) {
            if (r) {
                r->active.store(false, std::memory_order_release);
            }
        }
        for (auto& r : runners) {
            if (r) {
                r->stop();
            }
        }
    }
};

} // namespace detail

} // namespace astrolabe::hal
