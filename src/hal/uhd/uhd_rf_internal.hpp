#pragma once

#include "uhd_cal_internal.hpp"

#include <astrolabe/core/atomic_snapshot.hpp>
#include <astrolabe/hal/uhd/uhd_rf_device.hpp>

#include <uhd/usrp/multi_usrp.hpp>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <span>
#include <thread>
#include <vector>

namespace astrolabe::hal {

struct UhdRfDevice::Impl {
    struct TxRunner {
        std::vector<std::size_t> channels;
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

    // Guarded concurrency invariants & strict lock hierarchy:
    // - rx_stream_mu -> hw_mu: serializes RX tune + recv() across concurrent RX callers without
    //   blocking TX control/stop.
    // - tx_start_mu -> {hw_mu, tx_ctrl_mu}: serializes concurrent start_tx_waveform_shared calls;
    //   stop_tx* NEVER acquires tx_start_mu (bumps per-channel ch_stop_epoch under tx_ctrl_mu).
    // - tx_ctrl_mu: guards tx_runners and ch_stop_epoch; NEVER held across worker.join().
    // - hw_mu: serializes UHD multi_usrp control/stream setup; NEVER held across recv/send.
    std::mutex rx_stream_mu;
    std::mutex tx_start_mu;
    std::mutex tx_ctrl_mu;
    std::mutex hw_mu;
    uhd::usrp::multi_usrp::sptr usrp;
    HardwareCapabilities caps;
    std::unique_ptr<detail::UhdHardwareCalibrator> calibrator;
    AtomicSnapshot<ICalibrationSnapshot> active_cal;
    std::vector<std::unique_ptr<TxRunner>> tx_runners;
    std::vector<std::uint64_t> ch_stop_epoch;

    [[nodiscard]] static bool channels_overlap(const std::vector<std::size_t>& a,
                                               std::span<const std::size_t> b) noexcept {
        for (std::size_t ca : a) {
            for (std::size_t cb : b) {
                if (ca == cb) return true;
            }
        }
        return false;
    }

    // Extracts runners to stop while holding tx_ctrl_mu; caller MUST stop/join AFTER unlocking.
    [[nodiscard]] std::vector<std::unique_ptr<TxRunner>> extract_overlapping_locked(
        std::span<const std::size_t> channels) {
        std::vector<std::unique_ptr<TxRunner>> to_stop;
        auto it = tx_runners.begin();
        while (it != tx_runners.end()) {
            const bool done = !(*it)->active.load(std::memory_order_acquire);
            const bool hit = channels.empty() || channels_overlap((*it)->channels, channels);
            if (done || hit) {
                to_stop.push_back(std::move(*it));
                it = tx_runners.erase(it);
            } else {
                ++it;
            }
        }
        return to_stop;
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

} // namespace astrolabe::hal
