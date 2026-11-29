#include "wifi_coding.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace astrolabe::standards::wifi {

namespace {

inline int gray_to_pam(std::uint32_t g, int bits_per_axis) noexcept {
    std::uint32_t bin = g;
    for (std::uint32_t mask = bin >> 1; mask != 0; mask >>= 1) {
        bin ^= mask;
    }
    const int levels = 1 << bits_per_axis;
    return 2 * static_cast<int>(bin) - (levels - 1);
}

inline float slice_pam_axis(float val, int max_odd) noexcept {
    const float q = 2.0f * std::floor(val * 0.5f) + 1.0f;
    return std::clamp(q, static_cast<float>(-max_odd), static_cast<float>(max_odd));
}

inline std::uint32_t pam_to_gray(float axis_scaled, int bits_per_axis) noexcept {
    const int levels = 1 << bits_per_axis;
    const float max_odd_f = static_cast<float>(levels - 1);
    const float safe_val = std::isfinite(axis_scaled) ? axis_scaled : 0.0f;
    // Clamp in float BEFORE static_cast<int> to prevent float-to-int UB on extreme/NaN inputs.
    const float odd_f = std::clamp(2.0f * std::floor(safe_val * 0.5f) + 1.0f, -max_odd_f, max_odd_f);
    const int odd = std::clamp(static_cast<int>(odd_f), -(levels - 1), levels - 1);
    const auto bin = static_cast<std::uint32_t>((odd + (levels - 1)) / 2);
    return bin ^ (bin >> 1);
}


} // namespace

ComplexF map_qam_symbol(WifiModulation mod, std::uint32_t bit_group) noexcept {
    switch (mod) {
    case WifiModulation::Bpsk:
        return ComplexF((bit_group & 1u) ? 1.0f : -1.0f, 0.0f);
    case WifiModulation::Qpsk: {
        constexpr float kNorm = 0.70710678118f;
        return ComplexF((bit_group & 1u) ? kNorm : -kNorm,
                        ((bit_group >> 1) & 1u) ? kNorm : -kNorm);
    }
    case WifiModulation::Qam16: {
        constexpr float kNorm = 0.31622776601f;
        return ComplexF(static_cast<float>(gray_to_pam(bit_group & 0x3u, 2)) * kNorm,
                        static_cast<float>(gray_to_pam((bit_group >> 2) & 0x3u, 2)) * kNorm);
    }
    case WifiModulation::Qam64: {
        constexpr float kNorm = 0.15430334996f;
        return ComplexF(static_cast<float>(gray_to_pam(bit_group & 0x7u, 3)) * kNorm,
                        static_cast<float>(gray_to_pam((bit_group >> 3) & 0x7u, 3)) * kNorm);
    }
    case WifiModulation::Qam256: {
        constexpr float kNorm = 0.07669649888f;
        return ComplexF(static_cast<float>(gray_to_pam(bit_group & 0xFu, 4)) * kNorm,
                        static_cast<float>(gray_to_pam((bit_group >> 4) & 0xFu, 4)) * kNorm);
    }
    case WifiModulation::Qam1024: {
        constexpr float kNorm = 0.03829197905f;
        return ComplexF(static_cast<float>(gray_to_pam(bit_group & 0x1Fu, 5)) * kNorm,
                        static_cast<float>(gray_to_pam((bit_group >> 5) & 0x1Fu, 5)) * kNorm);
    }
    case WifiModulation::Qam4096: {
        constexpr float kNorm = 0.01913897505f;
        return ComplexF(static_cast<float>(gray_to_pam(bit_group & 0x3Fu, 6)) * kNorm,
                        static_cast<float>(gray_to_pam((bit_group >> 6) & 0x3Fu, 6)) * kNorm);
    }
    }
    return ComplexF(1.0f, 0.0f);
}

ComplexF slice_qam_symbol(WifiModulation mod, ComplexF rx_sym) noexcept {
    switch (mod) {
    case WifiModulation::Bpsk:
        return ComplexF(rx_sym.real() >= 0.0f ? 1.0f : -1.0f, 0.0f);
    case WifiModulation::Qpsk: {
        constexpr float kNorm = 0.70710678118f;
        return ComplexF(rx_sym.real() >= 0.0f ? kNorm : -kNorm,
                        rx_sym.imag() >= 0.0f ? kNorm : -kNorm);
    }
    case WifiModulation::Qam16: {
        constexpr float kNorm = 0.31622776601f;
        constexpr float kInv = 3.16227766017f;
        return ComplexF(slice_pam_axis(rx_sym.real() * kInv, 3) * kNorm,
                        slice_pam_axis(rx_sym.imag() * kInv, 3) * kNorm);
    }
    case WifiModulation::Qam64: {
        constexpr float kNorm = 0.15430334996f;
        constexpr float kInv = 6.48074069841f;
        return ComplexF(slice_pam_axis(rx_sym.real() * kInv, 7) * kNorm,
                        slice_pam_axis(rx_sym.imag() * kInv, 7) * kNorm);
    }
    case WifiModulation::Qam256: {
        constexpr float kNorm = 0.07669649888f;
        constexpr float kInv = 13.0384048104f;
        return ComplexF(slice_pam_axis(rx_sym.real() * kInv, 15) * kNorm,
                        slice_pam_axis(rx_sym.imag() * kInv, 15) * kNorm);
    }
    case WifiModulation::Qam1024: {
        constexpr float kNorm = 0.03829197905f;
        constexpr float kInv = 26.1151297144f;
        return ComplexF(slice_pam_axis(rx_sym.real() * kInv, 31) * kNorm,
                        slice_pam_axis(rx_sym.imag() * kInv, 31) * kNorm);
    }
    case WifiModulation::Qam4096: {
        constexpr float kNorm = 0.01913897505f;
        constexpr float kInv = 52.2494019105f;
        return ComplexF(slice_pam_axis(rx_sym.real() * kInv, 63) * kNorm,
                        slice_pam_axis(rx_sym.imag() * kInv, 63) * kNorm);
    }
    }
    return rx_sym;
}

std::uint32_t demap_qam_bits(WifiModulation mod, ComplexF rx_sym) noexcept {
    switch (mod) {
    case WifiModulation::Bpsk:
        return rx_sym.real() >= 0.0f ? 1u : 0u;
    case WifiModulation::Qpsk:
        return (rx_sym.real() >= 0.0f ? 1u : 0u) |
               ((rx_sym.imag() >= 0.0f ? 1u : 0u) << 1);
    case WifiModulation::Qam16: {
        constexpr float kInv = 3.16227766017f;
        return pam_to_gray(rx_sym.real() * kInv, 2) |
               (pam_to_gray(rx_sym.imag() * kInv, 2) << 2);
    }
    case WifiModulation::Qam64: {
        constexpr float kInv = 6.48074069841f;
        return pam_to_gray(rx_sym.real() * kInv, 3) |
               (pam_to_gray(rx_sym.imag() * kInv, 3) << 3);
    }
    case WifiModulation::Qam256: {
        constexpr float kInv = 13.0384048104f;
        return pam_to_gray(rx_sym.real() * kInv, 4) |
               (pam_to_gray(rx_sym.imag() * kInv, 4) << 4);
    }
    case WifiModulation::Qam1024: {
        constexpr float kInv = 26.1151297144f;
        return pam_to_gray(rx_sym.real() * kInv, 5) |
               (pam_to_gray(rx_sym.imag() * kInv, 5) << 5);
    }
    case WifiModulation::Qam4096: {
        constexpr float kInv = 52.2494019105f;
        return pam_to_gray(rx_sym.real() * kInv, 6) |
               (pam_to_gray(rx_sym.imag() * kInv, 6) << 6);
    }
    }
    return 0u;
}

} // namespace astrolabe::standards::wifi
