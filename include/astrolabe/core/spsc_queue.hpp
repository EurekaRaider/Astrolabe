#pragma once

#include <atomic>
#include <bit>
#include <cstddef>
#include <limits>
#include <memory>
#include <new>
#include <optional>
#include <utility>

namespace astrolabe {

// Lock-free Single-Producer Single-Consumer (SPSC) bounded ring buffer
// with cache-line padding to eliminate false sharing between I/O & DSP threads.
// Uses uninitialized raw byte slots so T does not need to be default-constructible
// and popped elements are destroyed immediately rather than lingering until wraparound.
template <typename T>
class SpscRingBuffer {
public:
    explicit SpscRingBuffer(std::size_t min_capacity)
        : capacity_(compute_power_of_two_capacity(min_capacity)),
          mask_(capacity_ - 1),
          storage_(std::make_unique_for_overwrite<Slot[]>(capacity_)) {}

    ~SpscRingBuffer() {
        std::size_t tail = tail_.load(std::memory_order_acquire);
        const std::size_t head = head_.load(std::memory_order_acquire);
        while (tail != head) {
            T* elem = std::launder(reinterpret_cast<T*>(storage_[tail].raw_bytes));
            std::destroy_at(elem);
            tail = (tail + 1) & mask_;
        }
    }

    SpscRingBuffer(const SpscRingBuffer&) = delete;
    SpscRingBuffer& operator=(const SpscRingBuffer&) = delete;

    // Move overload: leaves `item` untouched if the ring buffer is full so retry loops
    // (`while (!q.try_push(std::move(x)))`) never push a moved-from object.
    [[nodiscard]] bool try_push(T&& item) {
        const std::size_t head = head_.load(std::memory_order_relaxed);
        const std::size_t next = (head + 1) & mask_;
        if (next == tail_.load(std::memory_order_acquire)) {
            return false; // full
        }
        std::construct_at(reinterpret_cast<T*>(storage_[head].raw_bytes), std::move(item));
        head_.store(next, std::memory_order_release);
        return true;
    }

    [[nodiscard]] bool try_push(const T& item) {
        const std::size_t head = head_.load(std::memory_order_relaxed);
        const std::size_t next = (head + 1) & mask_;
        if (next == tail_.load(std::memory_order_acquire)) {
            return false; // full
        }
        std::construct_at(reinterpret_cast<T*>(storage_[head].raw_bytes), item);
        head_.store(next, std::memory_order_release);
        return true;
    }

    [[nodiscard]] std::optional<T> try_pop() {
        const std::size_t tail = tail_.load(std::memory_order_relaxed);
        if (tail == head_.load(std::memory_order_acquire)) {
            return std::nullopt; // empty
        }
        T* elem = std::launder(reinterpret_cast<T*>(storage_[tail].raw_bytes));
        struct PopCleanupGuard {
            T* ptr;
            std::atomic<std::size_t>& tail_atom;
            std::size_t next_tail;
            ~PopCleanupGuard() noexcept {
                std::destroy_at(ptr);
                tail_atom.store(next_tail, std::memory_order_release);
            }
        } cleanup{elem, tail_, (tail + 1) & mask_};
        return std::optional<T>(std::in_place, std::move(*elem));
    }

    [[nodiscard]] std::size_t capacity() const noexcept { return capacity_ - 1; }

    [[nodiscard]] std::size_t size_approx() const noexcept {
        const std::size_t h = head_.load(std::memory_order_acquire);
        const std::size_t t = tail_.load(std::memory_order_acquire);
        return (h - t) & mask_;
    }

private:
    struct Slot {
        alignas(T) std::byte raw_bytes[sizeof(T)];
    };

    [[nodiscard]] static std::size_t compute_power_of_two_capacity(std::size_t min_capacity) {
        constexpr std::size_t kMaxPowerOfTwo =
            std::size_t{1} << (std::numeric_limits<std::size_t>::digits - 1);
        const std::size_t clamped = (min_capacity < 1) ? std::size_t{1} : min_capacity;
        // One extra sentinel slot distinguishes full from empty without a separate counter.
        if (clamped >= kMaxPowerOfTwo) {
            throw std::bad_array_new_length{};
        }
        return std::bit_ceil(clamped + 1);
    }

    std::size_t capacity_{0};
    std::size_t mask_{0};
    // Ring slots: producer constructs [head_] before releasing head_; consumer moves & destroys
    // [tail_] after acquiring head_ and before releasing tail_.
    std::unique_ptr<Slot[]> storage_;

    // Written exclusively by producer (release), read by consumer (acquire).
    alignas(64) std::atomic<std::size_t> head_{0};
    // Written exclusively by consumer (release), read by producer (acquire).
    alignas(64) std::atomic<std::size_t> tail_{0};
};

} // namespace astrolabe
