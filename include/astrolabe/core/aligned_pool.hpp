#pragma once

#include <cassert>
#include <cstddef>
#include <limits>
#include <mutex>
#include <new>
#include <span>
#include <type_traits>
#include <vector>

namespace astrolabe {

inline constexpr std::size_t kCacheLineAlignment = 64;

// 64-byte cache-line aligned heap allocation helper (portable C++23).
// Restricted at compile time to trivially copyable sample/POD types so raw
// aligned slabs never violate non-trivial object lifetime rules.
template <typename T>
class AlignedSlabPool {
    static_assert(std::is_trivially_copyable_v<T>,
                  "AlignedSlabPool<T> requires T to be trivially copyable");
    static_assert(alignof(T) <= kCacheLineAlignment,
                  "AlignedSlabPool<T> cannot satisfy alignment stricter than kCacheLineAlignment");

public:
    class Lease {
    public:
        Lease() = default;
        Lease(AlignedSlabPool* pool, T* ptr, std::size_t capacity) noexcept
            : pool_(pool), ptr_(ptr), capacity_(capacity) {}

        ~Lease() { release(); }

        Lease(const Lease&) = delete;
        Lease& operator=(const Lease&) = delete;

        Lease(Lease&& other) noexcept
            : pool_(other.pool_), ptr_(other.ptr_), capacity_(other.capacity_) {
            other.pool_ = nullptr;
            other.ptr_ = nullptr;
            other.capacity_ = 0;
        }

        Lease& operator=(Lease&& other) noexcept {
            if (this != &other) {
                release();
                pool_ = other.pool_;
                ptr_ = other.ptr_;
                capacity_ = other.capacity_;
                other.pool_ = nullptr;
                other.ptr_ = nullptr;
                other.capacity_ = 0;
            }
            return *this;
        }

        [[nodiscard]] T* data() noexcept { return ptr_; }
        [[nodiscard]] const T* data() const noexcept { return ptr_; }
        [[nodiscard]] std::size_t capacity() const noexcept { return capacity_; }
        [[nodiscard]] explicit operator bool() const noexcept { return ptr_ != nullptr; }

        [[nodiscard]] std::span<T> span(std::size_t count) noexcept {
            return std::span<T>(ptr_, count <= capacity_ ? count : capacity_);
        }

        [[nodiscard]] std::span<const T> span(std::size_t count) const noexcept {
            return std::span<const T>(ptr_, count <= capacity_ ? count : capacity_);
        }

        void release() noexcept {
            if (pool_ && ptr_) {
                pool_->return_slab(ptr_);
                pool_ = nullptr;
                ptr_ = nullptr;
                capacity_ = 0;
            }
        }

    private:
        AlignedSlabPool* pool_{nullptr};
        T* ptr_{nullptr};
        std::size_t capacity_{0};
    };

    AlignedSlabPool(std::size_t slab_count, std::size_t elements_per_slab)
        : slab_count_(slab_count), elements_per_slab_(elements_per_slab) {
        if (slab_count == 0 || elements_per_slab == 0) {
            return;
        }
        if (elements_per_slab > (std::numeric_limits<std::size_t>::max() - kCacheLineAlignment) / sizeof(T)) {
            throw std::bad_array_new_length{};
        }
        const std::size_t bytes_per_slab =
            ((elements_per_slab * sizeof(T) + kCacheLineAlignment - 1) / kCacheLineAlignment) *
            kCacheLineAlignment;
        if (slab_count > std::numeric_limits<std::size_t>::max() / bytes_per_slab) {
            throw std::bad_array_new_length{};
        }
        stride_bytes_ = bytes_per_slab;
        total_bytes_ = slab_count * stride_bytes_;
        // Reserve free_list_ before ::operator new so std::bad_alloc never leaks raw_memory_.
        free_list_.reserve(slab_count);
        raw_memory_ = static_cast<std::byte*>(
            ::operator new(total_bytes_, std::align_val_t{kCacheLineAlignment}));

        for (std::size_t i = 0; i < slab_count; ++i) {
            auto* ptr = reinterpret_cast<T*>(raw_memory_ + i * stride_bytes_);
            free_list_.push_back(ptr);
        }
    }

    ~AlignedSlabPool() {
#ifndef NDEBUG
        assert((!raw_memory_ || free_list_.size() == slab_count_) &&
               "AlignedSlabPool destroyed while a Lease is still active");
#endif
        if (raw_memory_) {
            ::operator delete(raw_memory_, std::align_val_t{kCacheLineAlignment});
        }
    }

    AlignedSlabPool(const AlignedSlabPool&) = delete;
    AlignedSlabPool& operator=(const AlignedSlabPool&) = delete;

    [[nodiscard]] Lease acquire() {
        std::lock_guard<std::mutex> lock(mu_);
        if (free_list_.empty()) {
            return {};
        }
        T* ptr = free_list_.back();
        free_list_.pop_back();
        return Lease(this, ptr, elements_per_slab_);
    }

    [[nodiscard]] std::size_t available() const {
        std::lock_guard<std::mutex> lock(mu_);
        return free_list_.size();
    }

    [[nodiscard]] std::size_t slab_capacity() const noexcept { return elements_per_slab_; }
    [[nodiscard]] std::size_t total_slabs() const noexcept { return slab_count_; }

private:
    void return_slab(T* ptr) noexcept {
        std::lock_guard<std::mutex> lock(mu_);
        free_list_.push_back(ptr);
    }

    std::size_t slab_count_{0};
    std::size_t elements_per_slab_{0};
    std::size_t stride_bytes_{0};
    std::size_t total_bytes_{0};
    std::byte* raw_memory_{nullptr};
    mutable std::mutex mu_; // Guards free_list_ across concurrent acquire()/return_slab() calls.
    std::vector<T*> free_list_;
};

} // namespace astrolabe
