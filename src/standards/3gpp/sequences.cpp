#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <numeric>

namespace astrolabe::standards::threegpp {

namespace {

// 3GPP TS 38.211 Table 5.2.2.2-2 / TS 36.211 Table 5.5.1.2-1: 30 groups of length-12 phi(n).
// Base sequence r_bar(n) = exp(j * phi(n) * pi / 4).
constexpr std::array<std::array<std::int8_t, 12>, 30> kPhiLen12{{
    {{-1, 1, 3, -3, 3, 3, 1, 1, 3, 1, -3, 3}},     {{-1, 3, 3, 3, 3, 1, 1, -3, -1, 1, -3, 3}},
    {{1, 1, -3, -3, -3, -1, -3, -3, 1, -3, 1, -1}}, {{-1, 1, 1, 1, 1, -1, -3, -3, 1, -3, 3, -1}},
    {{-1, 3, 1, -1, 1, -1, -3, -1, 1, -1, 1, 3}},  {{1, -3, 3, -1, -1, 1, 1, -1, -1, 3, -3, 1}},
    {{-1, 3, -3, -3, -3, 3, 1, -1, 3, 3, -3, 1}},  {{-3, -1, -1, -1, 1, -3, 3, -1, 1, -3, 3, 1}},
    {{1, -3, 3, 1, -1, -1, -1, 1, 1, 3, -1, 1}},   {{1, -3, -1, 3, 3, -1, -3, 1, 1, 1, 1, 1}},
    {{-1, 3, -1, 1, 1, -3, -3, -1, -3, -3, 3, -1}}, {{3, 1, -1, -1, 3, 3, -3, 1, 3, 1, 3, 3}},
    {{1, -3, 1, 1, -3, 1, 1, 1, -3, -3, -3, 1}},   {{3, 3, -3, 3, -3, 1, 1, 3, -1, -3, 3, 3}},
    {{-3, 1, -1, -3, -1, 3, 1, 3, 3, 3, -1, 1}},   {{3, -1, 1, -3, -1, -1, 1, 1, 3, 1, -1, -3}},
    {{1, 3, 1, -1, 1, 3, 3, 3, -1, -1, 3, -1}},    {{-3, 1, 1, 3, -3, 3, -3, -3, 3, 1, 3, -1}},
    {{-3, 3, 1, 1, -3, 1, -3, -3, -1, -1, 1, -3}}, {{-1, 3, 1, 3, 1, -1, -1, 3, -3, -1, -3, -1}},
    {{-1, -3, 1, 1, 1, 1, 3, 1, -1, 1, -3, -1}},   {{-1, 3, -1, 1, -3, -3, -3, -3, -3, 1, -1, -3}},
    {{1, 1, -3, -3, -3, -3, -1, 3, -3, 1, -3, 3}}, {{1, 1, -1, -3, -1, -3, 1, -1, 1, 3, -1, 1}},
    {{1, 1, 3, 1, 3, 3, -1, 1, -1, -3, -3, 1}},    {{1, -3, 3, 3, 1, 3, 3, 1, -3, -1, -1, 3}},
    {{1, 3, -3, -3, 3, -3, 1, -1, -1, 3, -1, -3}}, {{-3, -1, -3, -1, -3, 3, 1, -1, 1, 3, -3, -3}},
    {{-1, 3, -3, 3, -1, 3, 3, -3, 3, 3, -1, -1}},  {{3, -3, -3, -1, -1, -3, -1, 3, -3, 3, 1, -1}},
}};

// 3GPP TS 38.211 Table 5.2.2.2-1: 30 groups of length-6 phi(n) for half-RB sequences.
constexpr std::array<std::array<std::int8_t, 6>, 30> kPhiLen6{{
    {{-3, -1, 3, 3, -1, -3}},  {{-3, 3, -1, -1, 3, -3}},  {{-3, -3, -3, 3, 1, -3}},
    {{1, 1, 1, 3, -1, -3}},    {{1, 1, 1, -3, -1, 3}},    {{-3, 1, -1, -3, -3, -3}},
    {{-3, 1, 3, -3, -3, -3}},  {{-3, -1, 1, -3, 1, -1}},  {{-3, -1, -3, 1, -3, -3}},
    {{-3, -3, 1, -3, 3, -3}},  {{-3, 1, 3, 1, -3, -3}},   {{-3, -1, -3, 1, 1, -3}},
    {{1, 1, 3, -1, -3, 3}},    {{1, 1, 3, 3, -1, 3}},     {{1, 1, 1, -3, 3, -1}},
    {{1, 1, 1, -1, 3, -3}},    {{-3, -1, -1, -1, 3, -1}}, {{-3, -3, -1, 1, -1, -3}},
    {{-3, -3, -3, 1, -3, -1}}, {{-3, 1, 1, -3, -1, -3}},  {{-3, 3, -3, 1, 1, -3}},
    {{-3, 1, -3, -3, -3, -1}}, {{1, 1, -3, 3, 1, 3}},     {{1, 1, -3, -3, 1, -3}},
    {{1, 1, 3, -1, 3, 3}},     {{1, 1, -3, 1, 3, 3}},     {{1, 1, -1, -1, 3, -1}},
    {{1, 1, -1, 3, -1, -1}},   {{1, 1, -1, 3, -3, -1}},   {{1, 1, -3, 1, -1, -1}},
}};

bool is_prime_number(std::size_t n) noexcept {
    if (n < 2) return false;
    if (n == 2) return true;
    if ((n & 1u) == 0) return false;
    for (std::size_t d = 3; d * d <= n; d += 2) {
        if (n % d == 0) return false;
    }
    return true;
}

std::size_t largest_prime_below(std::size_t limit) noexcept {
    if (limit <= 2) return 2;
    for (std::size_t p = limit - 1; p >= 2; --p) {
        if (is_prime_number(p)) return p;
    }
    return 2;
}

void apply_cyclic_phase_ramp(std::span<ComplexF> seq, double alpha_rad) noexcept {
    if (std::abs(alpha_rad) <= 1e-15) return;
    for (std::size_t n = 0; n < seq.size(); ++n) {
        const double ang = alpha_rad * static_cast<double>(n);
        const ComplexF rot(static_cast<float>(std::cos(ang)), static_cast<float>(std::sin(ang)));
        seq[n] *= rot;
    }
}

std::vector<ComplexF> generate_table_low_papr(std::span<const std::int8_t> phi_row,
                                              double alpha_rad) {
    std::vector<ComplexF> out(phi_row.size());
    for (std::size_t n = 0; n < phi_row.size(); ++n) {
        const double ang = 0.25 * std::numbers::pi * static_cast<double>(phi_row[n]);
        out[n] = ComplexF(static_cast<float>(std::cos(ang)), static_cast<float>(std::sin(ang)));
    }
    apply_cyclic_phase_ramp(out, alpha_rad);
    return out;
}

} // namespace

std::vector<std::uint8_t> generate_gold_bits(std::uint32_t c_init, std::size_t num_bits) {
    constexpr std::size_t kNc = 1600;
    std::uint32_t x1 = 1u; // x1(0) = 1, x1(1..30) = 0
    std::uint32_t x2 = c_init & 0x7FFFFFFFu;

    auto step_x1 = [&x1]() noexcept -> std::uint32_t {
        const std::uint32_t out = x1 & 1u;
        const std::uint32_t next = ((x1 >> 3u) ^ x1) & 1u;
        x1 = (x1 >> 1u) | (next << 30u);
        return out;
    };
    auto step_x2 = [&x2]() noexcept -> std::uint32_t {
        const std::uint32_t out = x2 & 1u;
        const std::uint32_t next = ((x2 >> 3u) ^ (x2 >> 2u) ^ (x2 >> 1u) ^ x2) & 1u;
        x2 = (x2 >> 1u) | (next << 30u);
        return out;
    };

    for (std::size_t n = 0; n < kNc; ++n) {
        (void)step_x1();
        (void)step_x2();
    }
    std::vector<std::uint8_t> out(num_bits);
    for (std::size_t n = 0; n < num_bits; ++n) {
        out[n] = static_cast<std::uint8_t>((step_x1() ^ step_x2()) & 1u);
    }
    return out;
}

std::vector<std::uint8_t> scramble_bits_gold(std::span<const std::uint8_t> bits,
                                             std::uint32_t c_init) {
    auto seq = generate_gold_bits(c_init, bits.size());
    for (std::size_t i = 0; i < bits.size(); ++i) {
        seq[i] = static_cast<std::uint8_t>((bits[i] ^ seq[i]) & 1u);
    }
    return seq;
}

std::vector<float> descramble_llrs_gold(std::span<const float> llrs, std::uint32_t c_init) {
    const auto seq = generate_gold_bits(c_init, llrs.size());
    std::vector<float> out(llrs.size());
    for (std::size_t i = 0; i < llrs.size(); ++i) {
        out[i] = seq[i] ? -llrs[i] : llrs[i];
    }
    return out;
}

std::vector<ComplexF> generate_gold_qpsk(std::uint32_t c_init, std::size_t num_symbols) {
    const auto bits = generate_gold_bits(c_init, 2 * num_symbols);
    const float scale = static_cast<float>(1.0 / std::sqrt(2.0));
    std::vector<ComplexF> syms(num_symbols);
    for (std::size_t m = 0; m < num_symbols; ++m) {
        const float re = (bits[2 * m] == 0) ? scale : -scale;
        const float im = (bits[2 * m + 1] == 0) ? scale : -scale;
        syms[m] = ComplexF(re, im);
    }
    return syms;
}

Result<std::vector<ComplexF>> generate_zadoff_chu(std::size_t length_zc,
                                                  std::size_t root_u,
                                                  int cyclic_shift_samples) {
    if (length_zc == 0 || root_u == 0 || root_u >= length_zc ||
        std::gcd(root_u, length_zc) != 1) {
        return make_error(ErrorCode::InvalidArgument,
                          "Zadoff-Chu requires 0 < root_u < length_zc with gcd(root_u, length_zc)=1");
    }
    const std::uint64_t odd_parity = (length_zc & 1u);
    const std::uint64_t mod_two_l = 2ULL * static_cast<std::uint64_t>(length_zc);
    const auto len_i = static_cast<int>(length_zc);
    const int shift = ((cyclic_shift_samples % len_i) + len_i) % len_i;

    std::vector<ComplexF> out(length_zc);
    for (std::size_t n = 0; n < length_zc; ++n) {
        const auto src_n =
            static_cast<std::uint64_t>((static_cast<int>(n) + shift) % len_i);
        const std::uint64_t prod =
            ((static_cast<std::uint64_t>(root_u) * src_n) % mod_two_l *
             ((src_n + odd_parity) % mod_two_l)) %
            mod_two_l;
        const double angle =
            -std::numbers::pi * static_cast<double>(prod) / static_cast<double>(length_zc);
        out[n] = ComplexF(static_cast<float>(std::cos(angle)), static_cast<float>(std::sin(angle)));
    }
    return out;
}

Result<std::vector<ComplexF>> generate_low_papr_sequence(std::size_t seq_len,
                                                         std::size_t group_u,
                                                         std::size_t base_v,
                                                         double alpha_rad) {
    if (seq_len < 6 || (seq_len % 6) != 0) {
        return make_error(ErrorCode::InvalidArgument,
                          "3GPP low-PAPR sequence length must be a multiple of 6 >= 6");
    }
    const std::size_t u = group_u % 30;
    if (seq_len == 6) return generate_table_low_papr(kPhiLen6[u], alpha_rad);
    if (seq_len == 12) return generate_table_low_papr(kPhiLen12[u], alpha_rad);

    const std::size_t n_zc = largest_prime_below(seq_len);
    std::size_t root_q = 1;
    if (seq_len <= 24) {
        // Cyclic extension of prime-length ZC (N_ZC=17 or 23) for 3-RB / 4-RB allocations.
        root_q = std::min(1 + ((u * (n_zc - 1)) / 30), n_zc - 1);
    } else {
        // 3GPP TS 36.211 §5.5.1.1 / TS 38.211 §5.2.2.1 for M_ZC >= 30:
        const double q_bar = static_cast<double>(n_zc) * static_cast<double>(u + 1) / 31.0;
        const int sign = (static_cast<int>(std::floor(2.0 * q_bar)) % 2 == 0) ? 1 : -1;
        const int q_int = static_cast<int>(std::floor(q_bar + 0.5)) +
                          ((base_v % 2 != 0) ? -sign : sign);
        root_q = static_cast<std::size_t>(std::clamp(q_int, 1, static_cast<int>(n_zc - 1)));
    }

    auto zc = generate_zadoff_chu(n_zc, root_q, 0);
    if (!zc) return std::unexpected(zc.error());
    std::vector<ComplexF> out(seq_len);
    for (std::size_t n = 0; n < seq_len; ++n) {
        out[n] = (*zc)[n % n_zc];
    }
    apply_cyclic_phase_ramp(out, alpha_rad);
    return out;
}

} // namespace astrolabe::standards::threegpp
