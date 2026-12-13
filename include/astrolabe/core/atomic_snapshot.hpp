#pragma once

#include <array>
#include <atomic>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <vector>

namespace astrolabe {

// Cross-platform lock-free Epoch-RCU immutable snapshot container.
//
// Guarantees:
//   - Lock-free, zero-allocation fast-path readers up to kMaxReaderSlots concurrent guards
//   - Deadlock-free overflow reader slots for arbitrarily deep nesting or >128 concurrent guards
//   - Atomic zero-restart writer publish (used by CAL:COMMIT hot-reload)
//   - Deterministic memory reclamation once all active readers advance past a retired epoch
template <typename T>
class AtomicSnapshot {
public:
    static constexpr std::size_t kMaxReaderSlots = 128;
    static constexpr std::uint64_t kInactiveEpoch = std::numeric_limits<std::uint64_t>::max();

    class ReadGuard {
    public:
        ReadGuard() = default;
        ReadGuard(const T* ptr, std::atomic<std::uint64_t>* slot_epoch) noexcept
            : ptr_(ptr), slot_epoch_(slot_epoch) {}

        ~ReadGuard() { release(); }

        ReadGuard(const ReadGuard&) = delete;
        ReadGuard& operator=(const ReadGuard&) = delete;

        ReadGuard(ReadGuard&& other) noexcept
            : ptr_(other.ptr_), slot_epoch_(other.slot_epoch_) {
            other.ptr_ = nullptr;
            other.slot_epoch_ = nullptr;
        }

        ReadGuard& operator=(ReadGuard&& other) noexcept {
            if (this != &other) {
                release();
                ptr_ = other.ptr_;
                slot_epoch_ = other.slot_epoch_;
                other.ptr_ = nullptr;
                other.slot_epoch_ = nullptr;
            }
            return *this;
        }

        [[nodiscard]] const T* get() const noexcept { return ptr_; }
        [[nodiscard]] const T* operator->() const noexcept {
            assert(ptr_ != nullptr);
            return ptr_;
        }
        [[nodiscard]] const T& operator*() const noexcept {
            assert(ptr_ != nullptr);
            return *ptr_;
        }
        [[nodiscard]] explicit operator bool() const noexcept { return ptr_ != nullptr; }

        void release() noexcept {
            if (slot_epoch_) {
                slot_epoch_->store(kInactiveEpoch, std::memory_order_release);
                slot_epoch_ = nullptr;
            }
            ptr_ = nullptr;
        }

    private:
        const T* ptr_{nullptr};
        std::atomic<std::uint64_t>* slot_epoch_{nullptr};
    };

    explicit AtomicSnapshot(std::unique_ptr<const T> initial = nullptr)
        : current_(initial.release()) {
        for (auto& slot : slots_) {
            slot.epoch.store(kInactiveEpoch, std::memory_order_relaxed);
        }
    }

    ~AtomicSnapshot() {
#ifndef NDEBUG
        for (const auto& slot : slots_) {
            assert(slot.epoch.load(std::memory_order_acquire) == kInactiveEpoch &&
                   "AtomicSnapshot destroyed while a ReadGuard is still active");
        }
#endif
        OverflowSlot* ov = overflow_head_.exchange(nullptr, std::memory_order_acq_rel);
        while (ov) {
            assert(ov->epoch.load(std::memory_order_acquire) == kInactiveEpoch &&
                   "AtomicSnapshot destroyed while an overflow ReadGuard is still active");
            OverflowSlot* next = ov->next.load(std::memory_order_relaxed);
            delete ov;
            ov = next;
        }
        const T* cur = current_.exchange(nullptr, std::memory_order_acq_rel);
        delete cur;
        for (const auto& r : retired_) {
            delete r.ptr;
        }
        retired_.clear();
    }

    AtomicSnapshot(const AtomicSnapshot&) = delete;
    AtomicSnapshot& operator=(const AtomicSnapshot&) = delete;

    // Lock-free reader pin: atomically claims a reader slot with the current global epoch,
    // then loads the active snapshot pointer under sequential consistency.
    [[nodiscard]] ReadGuard acquire() const {
        std::atomic<std::uint64_t>* slot_epoch = claim_reader_slot();
        const T* ptr = current_.load(std::memory_order_seq_cst);
        return ReadGuard(ptr, slot_epoch);
    }

    // Atomic hot-swap publisher: publishes new snapshot and reclaims safe old ones outside lock.
    void publish(std::unique_ptr<const T> next) {
        std::vector<const T*> to_delete;
        {
            std::lock_guard<std::mutex> lock(writer_mu_);
            // Reserve before swapping current_ so std::bad_alloc can never leak old_ptr.
            retired_.reserve(retired_.size() + 1);
            const T* old_ptr = current_.exchange(next.release(), std::memory_order_seq_cst);
            const std::uint64_t retire_epoch =
                global_epoch_.fetch_add(1, std::memory_order_seq_cst) + 1;

            if (old_ptr) {
                retired_.push_back(RetiredEntry{old_ptr, retire_epoch});
            }
            to_delete = collect_reclaimable_locked();
        }
        for (const T* ptr : to_delete) {
            delete ptr;
        }
    }

    [[nodiscard]] std::size_t retired_count() const {
        std::lock_guard<std::mutex> lock(writer_mu_);
        return retired_.size();
    }

    void try_reclaim() {
        std::vector<const T*> to_delete;
        {
            std::lock_guard<std::mutex> lock(writer_mu_);
            to_delete = collect_reclaimable_locked();
        }
        for (const T* ptr : to_delete) {
            delete ptr;
        }
    }

private:
    struct alignas(64) ReaderSlot {
        std::atomic<std::uint64_t> epoch{kInactiveEpoch};
    };

    // Append-only lock-free overflow slot list (freed only in ~AtomicSnapshot).
    struct alignas(64) OverflowSlot {
        std::atomic<std::uint64_t> epoch{kInactiveEpoch};
        std::atomic<OverflowSlot*> next{nullptr};
    };

    struct RetiredEntry {
        const T* ptr{nullptr};
        std::uint64_t retire_epoch{0};
    };

    // Atomically claims an inactive slot by transitioning kInactiveEpoch -> current epoch.
    // Falls back to the lock-free overflow list when all 128 static slots are occupied so
    // deeply nested guards or >128 concurrent readers can never deadlock or livelock.
    [[nodiscard]] std::atomic<std::uint64_t>* claim_reader_slot() const {
        thread_local std::size_t hint =
            reinterpret_cast<std::uintptr_t>(&hint) / 64 % kMaxReaderSlots;
        const std::uint64_t e = global_epoch_.load(std::memory_order_seq_cst);
        for (std::size_t i = 0; i < kMaxReaderSlots; ++i) {
            const std::size_t idx = (hint + i) % kMaxReaderSlots;
            std::uint64_t expected = kInactiveEpoch;
            if (slots_[idx].epoch.compare_exchange_strong(
                    expected, e, std::memory_order_seq_cst, std::memory_order_relaxed)) {
                hint = (idx + 1) % kMaxReaderSlots;
                return &slots_[idx].epoch;
            }
        }
        return claim_overflow_slot(e);
    }

    [[nodiscard]] std::atomic<std::uint64_t>* claim_overflow_slot(std::uint64_t e) const {
        for (OverflowSlot* node = overflow_head_.load(std::memory_order_acquire); node != nullptr;
             node = node->next.load(std::memory_order_acquire)) {
            std::uint64_t expected = kInactiveEpoch;
            if (node->epoch.compare_exchange_strong(
                    expected, e, std::memory_order_seq_cst, std::memory_order_relaxed)) {
                return &node->epoch;
            }
        }
        auto* fresh = new OverflowSlot();
        fresh->epoch.store(e, std::memory_order_relaxed);
        OverflowSlot* head = overflow_head_.load(std::memory_order_relaxed);
        do {
            fresh->next.store(head, std::memory_order_relaxed);
        } while (!overflow_head_.compare_exchange_weak(
            head, fresh, std::memory_order_seq_cst, std::memory_order_relaxed));
        return &fresh->epoch;
    }

    [[nodiscard]] std::vector<const T*> collect_reclaimable_locked() {
        std::uint64_t min_active = kInactiveEpoch;
        for (const auto& slot : slots_) {
            const std::uint64_t se = slot.epoch.load(std::memory_order_seq_cst);
            if (se < min_active) {
                min_active = se;
            }
        }
        for (const OverflowSlot* node = overflow_head_.load(std::memory_order_seq_cst);
             node != nullptr;
             node = node->next.load(std::memory_order_acquire)) {
            const std::uint64_t se = node->epoch.load(std::memory_order_seq_cst);
            if (se < min_active) {
                min_active = se;
            }
        }

        std::vector<const T*> reclaimable;
        std::vector<RetiredEntry> remaining;
        remaining.reserve(retired_.size());
        for (const auto& entry : retired_) {
            if (entry.retire_epoch <= min_active) {
                reclaimable.push_back(entry.ptr);
            } else {
                remaining.push_back(entry);
            }
        }
        retired_.swap(remaining);
        return reclaimable;
    }

    // Active published snapshot pointer; swapped under writer_mu_, read via seq_cst.
    std::atomic<const T*> current_{nullptr};
    // Monotonic epoch counter; incremented under writer_mu_ after current_ exchange.
    alignas(64) std::atomic<std::uint64_t> global_epoch_{1};
    // Lock-free reader pin arrays (fast-path fixed slots + append-only overflow list).
    mutable std::array<ReaderSlot, kMaxReaderSlots> slots_{};
    mutable std::atomic<OverflowSlot*> overflow_head_{nullptr};
    // Guards publish(), try_reclaim(), and retired_.
    mutable std::mutex writer_mu_;
    std::vector<RetiredEntry> retired_;
};

} // namespace astrolabe
