#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/standards/3gpp/modulation_llr.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace astrolabe::standards::threegpp {

namespace {

struct ModAlias {
    std::string_view alias;
    ModScheme scheme;
};

constexpr std::array<ModAlias, 14> kModAliases{{
    {"PI2BPSK", ModScheme::Pi2Bpsk},
    {"PI/2-BPSK", ModScheme::Pi2Bpsk},
    {"PI2-BPSK", ModScheme::Pi2Bpsk},
    {"BPSK", ModScheme::Bpsk},
    {"QPSK", ModScheme::Qpsk},
    {"4QAM", ModScheme::Qpsk},
    {"16QAM", ModScheme::Qam16},
    {"QAM16", ModScheme::Qam16},
    {"64QAM", ModScheme::Qam64},
    {"QAM64", ModScheme::Qam64},
    {"256QAM", ModScheme::Qam256},
    {"QAM256", ModScheme::Qam256},
    {"1", ModScheme::Pi2Bpsk},
    {"2", ModScheme::Qpsk},
}};

// Compile-time 1D Gray-coded PAM tables per 3GPP TS 36.211 / TS 38.211 §5.1.3..5.1.6.
consteval float compute_pam_level_ce(std::uint8_t axis_bits, std::size_t bits_per_axis) {
    auto s = [&](std::size_t idx) -> float {
        return ((axis_bits >> (bits_per_axis - 1 - idx)) & 1u) ? -1.0f : 1.0f;
    };
    if (bits_per_axis == 1) return s(0) * 0.7071067811865475f;
    if (bits_per_axis == 2) return s(0) * (2.0f - s(1)) * 0.31622776601683794f;
    if (bits_per_axis == 3) return s(0) * (4.0f - s(1) * (2.0f - s(2))) * 0.1543033499620919f;
    return s(0) * (8.0f - s(1) * (4.0f - s(2) * (2.0f - s(3)))) * 0.07669649888473704f;
}

template <std::size_t BitsPerAxis>
consteval std::array<float, (1u << BitsPerAxis)> build_pam_table() {
    std::array<float, (1u << BitsPerAxis)> tbl{};
    for (std::size_t b = 0; b < tbl.size(); ++b) {
        tbl[b] = compute_pam_level_ce(static_cast<std::uint8_t>(b), BitsPerAxis);
    }
    return tbl;
}

constexpr auto kPam1 = build_pam_table<1>();
constexpr auto kPam2 = build_pam_table<2>();
constexpr auto kPam3 = build_pam_table<3>();
constexpr auto kPam4 = build_pam_table<4>();

[[nodiscard]] std::span<const float> pam_table_for(std::size_t bits_per_axis) noexcept {
    if (bits_per_axis == 1) return kPam1;
    if (bits_per_axis == 2) return kPam2;
    if (bits_per_axis == 3) return kPam3;
    return kPam4;
}

void slice_axis_pam(float x,
                    std::size_t bits_per_axis,
                    float& best_lvl,
                    std::uint8_t& best_bits) noexcept {
    const auto tbl = pam_table_for(bits_per_axis);
    best_lvl = tbl[0];
    best_bits = 0u;
    if (!std::isfinite(x)) return;
    double best_d = std::abs(static_cast<double>(x) - static_cast<double>(tbl[0]));
    for (std::size_t b = 1; b < tbl.size(); ++b) {
        const double d = std::abs(static_cast<double>(x) - static_cast<double>(tbl[b]));
        if (d < best_d) {
            best_d = d;
            best_lvl = tbl[b];
            best_bits = static_cast<std::uint8_t>(b);
        }
    }
}

void demap_axis_llrs(float x,
                     std::size_t bits_per_axis,
                     float inv_sigma2,
                     float* out_axis_llrs) noexcept {
    if (!std::isfinite(x)) {
        std::fill_n(out_axis_llrs, bits_per_axis, 0.0f);
        return;
    }
    const auto tbl = pam_table_for(bits_per_axis);
    const double xd = static_cast<double>(x);
    std::array<double, 16> d2_buf{};
    for (std::size_t b = 0; b < tbl.size(); ++b) {
        const double diff = xd - static_cast<double>(tbl[b]);
        d2_buf[b] = diff * diff;
    }
    for (std::size_t bit_pos = 0; bit_pos < bits_per_axis; ++bit_pos) {
        const auto mask = static_cast<std::size_t>(1u << (bits_per_axis - 1 - bit_pos));
        double min_d0 = std::numeric_limits<double>::infinity();
        double min_d1 = std::numeric_limits<double>::infinity();
        for (std::size_t b = 0; b < tbl.size(); ++b) {
            if ((b & mask) == 0u) {
                min_d0 = std::min(min_d0, d2_buf[b]);
            } else {
                min_d1 = std::min(min_d1, d2_buf[b]);
            }
        }
        const double val = (min_d1 - min_d0) * static_cast<double>(inv_sigma2);
        out_axis_llrs[bit_pos] =
            std::isfinite(val) ? static_cast<float>(std::clamp(val, -40.0, 40.0)) : 0.0f;
    }
}

} // namespace

std::size_t bits_per_symbol(ModScheme scheme) noexcept {
    switch (scheme) {
    case ModScheme::Pi2Bpsk:
    case ModScheme::Bpsk:
        return 1;
    case ModScheme::Qpsk:
        return 2;
    case ModScheme::Qam16:
        return 4;
    case ModScheme::Qam64:
        return 6;
    case ModScheme::Qam256:
        return 8;
    }
    return 2;
}

std::string_view mod_scheme_name(ModScheme scheme) noexcept {
    switch (scheme) {
    case ModScheme::Pi2Bpsk:
        return "PI2BPSK";
    case ModScheme::Bpsk:
        return "BPSK";
    case ModScheme::Qpsk:
        return "QPSK";
    case ModScheme::Qam16:
        return "16QAM";
    case ModScheme::Qam64:
        return "64QAM";
    case ModScheme::Qam256:
        return "256QAM";
    }
    return "QPSK";
}

Result<ModScheme> parse_mod_scheme(std::string_view token) {
    const std::string key = to_upper(trim(token));
    for (const auto& entry : kModAliases) {
        if (key == entry.alias) {
            return entry.scheme;
        }
    }
    return make_error(ErrorCode::InvalidArgument, "Unsupported 3GPP modulation: '" + key + "'");
}

Result<std::vector<ComplexF>> modulate_3gpp_bits(std::span<const std::uint8_t> bits,
                                                 ModScheme scheme) {
    const std::size_t qm = bits_per_symbol(scheme);
    if (bits.empty() || (bits.size() % qm) != 0) {
        return make_error(ErrorCode::InvalidArgument,
                          "Bit count must be a positive multiple of bits_per_symbol");
    }
    const std::size_t num_syms = bits.size() / qm;
    std::vector<ComplexF> out(num_syms);
    constexpr float kInvSqrt2 = 0.7071067811865475f;

    if (scheme == ModScheme::Bpsk || scheme == ModScheme::Pi2Bpsk) {
        for (std::size_t i = 0; i < num_syms; ++i) {
            const float v = (bits[i] & 1u) ? -kInvSqrt2 : kInvSqrt2;
            const ComplexF bpsk(v, v);
            out[i] = (scheme == ModScheme::Pi2Bpsk && (i & 1u) != 0)
                         ? ComplexF(-bpsk.imag(), bpsk.real())
                         : bpsk;
        }
        return out;
    }

    const std::size_t axis_bits = qm / 2;
    const auto tbl = pam_table_for(axis_bits);
    for (std::size_t i = 0; i < num_syms; ++i) {
        std::size_t bi = 0;
        std::size_t bq = 0;
        for (std::size_t k = 0; k < axis_bits; ++k) {
            bi = (bi << 1u) | (bits[i * qm + 2 * k] & 1u);
            bq = (bq << 1u) | (bits[i * qm + 2 * k + 1] & 1u);
        }
        out[i] = ComplexF(tbl[bi], tbl[bq]);
    }
    return out;
}

SlicedSymbol slice_3gpp_symbol(ComplexF sym, ModScheme scheme, std::size_t sym_idx) noexcept {
    SlicedSymbol res;
    res.num_bits = bits_per_symbol(scheme);
    constexpr float kInvSqrt2 = 0.7071067811865475f;

    if (scheme == ModScheme::Bpsk || scheme == ModScheme::Pi2Bpsk) {
        const ComplexF derot =
            (scheme == ModScheme::Pi2Bpsk && (sym_idx & 1u) != 0)
                ? ComplexF(sym.imag(), -sym.real())
                : sym;
        const std::uint8_t bit = (derot.real() + derot.imag() < 0.0f) ? 1u : 0u;
        res.hard_bits[0] = bit;
        const float v = bit ? -kInvSqrt2 : kInvSqrt2;
        const ComplexF base(v, v);
        res.ideal = (scheme == ModScheme::Pi2Bpsk && (sym_idx & 1u) != 0)
                        ? ComplexF(-base.imag(), base.real())
                        : base;
        return res;
    }

    const std::size_t axis_bits = res.num_bits / 2;
    float lvl_i = 0.0f;
    float lvl_q = 0.0f;
    std::uint8_t bi = 0u;
    std::uint8_t bq = 0u;
    slice_axis_pam(sym.real(), axis_bits, lvl_i, bi);
    slice_axis_pam(sym.imag(), axis_bits, lvl_q, bq);
    res.ideal = ComplexF(lvl_i, lvl_q);
    for (std::size_t k = 0; k < axis_bits; ++k) {
        const std::size_t shift = axis_bits - 1 - k;
        res.hard_bits[2 * k] = static_cast<std::uint8_t>((bi >> shift) & 1u);
        res.hard_bits[2 * k + 1] = static_cast<std::uint8_t>((bq >> shift) & 1u);
    }
    return res;
}

std::vector<float> demodulate_3gpp_llrs(std::span<const ComplexF> syms,
                                        ModScheme scheme,
                                        float noise_var) {
    const std::size_t qm = bits_per_symbol(scheme);
    std::vector<float> llrs(syms.size() * qm, 0.0f);
    const float safe_var = std::isfinite(noise_var) ? std::max(noise_var, 1e-5f) : 1.0f;
    const float inv_sigma2 = 1.0f / safe_var;
    constexpr float kSqrt2 = 1.4142135623730951f;

    if (scheme == ModScheme::Bpsk || scheme == ModScheme::Pi2Bpsk) {
        for (std::size_t i = 0; i < syms.size(); ++i) {
            const ComplexF derot =
                (scheme == ModScheme::Pi2Bpsk && (i & 1u) != 0)
                    ? ComplexF(syms[i].imag(), -syms[i].real())
                    : syms[i];
            // Match exact ||y - s_1||^2 - ||y - s_0||^2 = 2 * sqrt(2) * (y_I + y_Q) distance metric.
            if (!std::isfinite(derot.real()) || !std::isfinite(derot.imag())) {
                llrs[i] = 0.0f;
                continue;
            }
            const double proj = (static_cast<double>(derot.real()) +
                                 static_cast<double>(derot.imag())) *
                                (2.0 * static_cast<double>(kSqrt2));
            const double val = proj * static_cast<double>(inv_sigma2);
            llrs[i] = std::isfinite(val) ? static_cast<float>(std::clamp(val, -40.0, 40.0)) : 0.0f;
        }
        return llrs;
    }

    const std::size_t axis_bits = qm / 2;
    std::array<float, 4> li{};
    std::array<float, 4> lq{};
    for (std::size_t i = 0; i < syms.size(); ++i) {
        demap_axis_llrs(syms[i].real(), axis_bits, inv_sigma2, li.data());
        demap_axis_llrs(syms[i].imag(), axis_bits, inv_sigma2, lq.data());
        for (std::size_t k = 0; k < axis_bits; ++k) {
            llrs[i * qm + 2 * k] = li[k];
            llrs[i * qm + 2 * k + 1] = lq[k];
        }
    }
    return llrs;
}

} // namespace astrolabe::standards::threegpp
