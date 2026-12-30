#include "wifi_qam.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace astrolabe::standards::wifi {

namespace {

struct QamAxisScale {
    int bits_per_axis;
    int max_odd;
    float norm;
    float inv_norm;
};

constexpr QamAxisScale lookup_qam_axis_scale(WifiModulation mod) noexcept {
    switch (mod) {
    case WifiModulation::Qam16:
        return {2, 3, 0.31622776601f, 3.16227766017f};
    case WifiModulation::Qam64:
        return {3, 7, 0.15430334996f, 6.48074069841f};
    case WifiModulation::Qam256:
        return {4, 15, 0.07669649888f, 13.0384048104f};
    case WifiModulation::Qam1024:
        return {5, 31, 0.03829197905f, 26.1151297144f};
    case WifiModulation::Qam4096:
        return {6, 63, 0.01913897505f, 52.2494019105f};
    case WifiModulation::Bpsk:
    case WifiModulation::Qpsk:
        break;
    }
    return {1, 1, 0.70710678118f, 1.41421356237f};
}

// IEEE Std 802.11-2020 Tables 17-15..17-16 / 21-20 / 27-43 / 36-70 assign bit 0 of each
// PAM axis subword as the MSB (sign bit) of the reflected binary Gray code.
constexpr std::uint32_t reverse_axis_bits(std::uint32_t val, int bits_per_axis) noexcept {
    std::uint32_t rev = 0;
    for (int i = 0; i < bits_per_axis; ++i) {
        rev = (rev << 1) | ((val >> i) & 1u);
    }
    return rev;
}

inline int gray_to_pam(std::uint32_t g, int bits_per_axis) noexcept {
    std::uint32_t bin = reverse_axis_bits(g, bits_per_axis);
    for (std::uint32_t mask = bin >> 1; mask != 0; mask >>= 1) {
        bin ^= mask;
    }
    const int levels = 1 << bits_per_axis;
    return 2 * static_cast<int>(bin) - (levels - 1);
}

inline float slice_pam_axis(float val, int max_odd) noexcept {
    if (!std::isfinite(val)) return 1.0f;
    const float q = 2.0f * std::floor(val * 0.5f) + 1.0f;
    return std::clamp(q, static_cast<float>(-max_odd), static_cast<float>(max_odd));
}

inline std::uint32_t pam_to_gray(float axis_scaled, int bits_per_axis) noexcept {
    const int levels = 1 << bits_per_axis;
    const float max_odd_f = static_cast<float>(levels - 1);
    const float safe_val = std::isfinite(axis_scaled) ? axis_scaled : 0.0f;
    // Clamp in float BEFORE static_cast<int> to prevent float-to-int UB on extreme/NaN inputs.
    const float odd_f =
        std::clamp(2.0f * std::floor(safe_val * 0.5f) + 1.0f, -max_odd_f, max_odd_f);
    const int odd = std::clamp(static_cast<int>(odd_f), -(levels - 1), levels - 1);
    const auto bin = static_cast<std::uint32_t>((odd + (levels - 1)) / 2);
    const std::uint32_t gray_msb = bin ^ (bin >> 1);
    return reverse_axis_bits(gray_msb, bits_per_axis);
}

} // namespace

ComplexF map_qam_symbol(WifiModulation mod, std::uint32_t bit_group) noexcept {
    if (mod == WifiModulation::Bpsk) {
        return ComplexF((bit_group & 1u) ? 1.0f : -1.0f, 0.0f);
    }
    if (mod == WifiModulation::Qpsk) {
        constexpr float kNorm = 0.70710678118f;
        return ComplexF((bit_group & 1u) ? kNorm : -kNorm,
                        ((bit_group >> 1) & 1u) ? kNorm : -kNorm);
    }
    const auto sc = lookup_qam_axis_scale(mod);
    const std::uint32_t mask = (1u << sc.bits_per_axis) - 1u;
    const int i_lvl = gray_to_pam(bit_group & mask, sc.bits_per_axis);
    const int q_lvl = gray_to_pam((bit_group >> sc.bits_per_axis) & mask, sc.bits_per_axis);
    return ComplexF(static_cast<float>(i_lvl) * sc.norm, static_cast<float>(q_lvl) * sc.norm);
}

ComplexF slice_qam_symbol(WifiModulation mod, ComplexF rx_sym) noexcept {
    if (mod == WifiModulation::Bpsk) {
        return ComplexF(rx_sym.real() >= 0.0f ? 1.0f : -1.0f, 0.0f);
    }
    if (mod == WifiModulation::Qpsk) {
        constexpr float kNorm = 0.70710678118f;
        return ComplexF(rx_sym.real() >= 0.0f ? kNorm : -kNorm,
                        rx_sym.imag() >= 0.0f ? kNorm : -kNorm);
    }
    const auto sc = lookup_qam_axis_scale(mod);
    return ComplexF(slice_pam_axis(rx_sym.real() * sc.inv_norm, sc.max_odd) * sc.norm,
                    slice_pam_axis(rx_sym.imag() * sc.inv_norm, sc.max_odd) * sc.norm);
}

std::uint32_t demap_qam_bits(WifiModulation mod, ComplexF rx_sym) noexcept {
    if (mod == WifiModulation::Bpsk) {
        return rx_sym.real() >= 0.0f ? 1u : 0u;
    }
    if (mod == WifiModulation::Qpsk) {
        return (rx_sym.real() >= 0.0f ? 1u : 0u) |
               ((rx_sym.imag() >= 0.0f ? 1u : 0u) << 1);
    }
    const auto sc = lookup_qam_axis_scale(mod);
    return pam_to_gray(rx_sym.real() * sc.inv_norm, sc.bits_per_axis) |
           (pam_to_gray(rx_sym.imag() * sc.inv_norm, sc.bits_per_axis) << sc.bits_per_axis);
}

} // namespace astrolabe::standards::wifi
