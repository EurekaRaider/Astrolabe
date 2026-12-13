#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <numeric>
#include <span>
#include <vector>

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

// Advance degree-31 LFSRs x1(n+31)=x1(n+3)^x1(n) and x2(n+31)=x2(n+3)^x2(n+2)^x2(n+1)^x2(n)
// by `steps` bits in parallel (1 <= steps <= 28 because max feedback tap is 3 = 31 - 28).
[[nodiscard]] constexpr std::uint32_t advance_gold_x1(std::uint32_t x1,
                                                      std::size_t steps) noexcept {
    const std::uint32_t mask = (1u << steps) - 1u;
    const std::uint32_t keep_mask = (1u << (31u - steps)) - 1u;
    const std::uint32_t fb = ((x1 >> 3u) ^ x1) & mask;
    return ((x1 >> steps) & keep_mask) | (fb << (31u - steps));
}

[[nodiscard]] constexpr std::uint32_t advance_gold_x2(std::uint32_t x2,
                                                      std::size_t steps) noexcept {
    const std::uint32_t mask = (1u << steps) - 1u;
    const std::uint32_t keep_mask = (1u << (31u - steps)) - 1u;
    const std::uint32_t fb = ((x2 >> 3u) ^ (x2 >> 2u) ^ (x2 >> 1u) ^ x2) & mask;
    return ((x2 >> steps) & keep_mask) | (fb << (31u - steps));
}

consteval std::uint32_t compute_warmed_x1() noexcept {
    std::uint32_t x1 = 1u;
    std::size_t rem = 1600;
    while (rem > 0) {
        const std::size_t chunk = (rem > 28) ? 28 : rem;
        x1 = advance_gold_x1(x1, chunk);
        rem -= chunk;
    }
    return x1;
}

constexpr std::uint32_t kWarmedGoldX1 = compute_warmed_x1();

struct GoldWordGenerator {
    std::uint32_t x1{kWarmedGoldX1};
    std::uint32_t x2{0u};

    explicit GoldWordGenerator(std::uint32_t c_init) noexcept : x2(c_init & 0x7FFFFFFFu) {
        // N_c = 1600 = 57 * 28 + 4 parallel steps.
        for (std::size_t k = 0; k < 57; ++k) {
            x2 = advance_gold_x2(x2, 28);
        }
        x2 = advance_gold_x2(x2, 4);
    }

    // Emit `count` Gold sequence bits (1 <= count <= 28) packed LSB-first.
    [[nodiscard]] std::uint32_t next_bits(std::size_t count) noexcept {
        const std::uint32_t mask = (1u << count) - 1u;
        const std::uint32_t out = (x1 ^ x2) & mask;
        x1 = advance_gold_x1(x1, count);
        x2 = advance_gold_x2(x2, count);
        return out;
    }
};

[[nodiscard]] bool is_prime_number(std::size_t n) noexcept {
    if (n < 2) return false;
    if (n == 2) return true;
    if ((n & 1u) == 0) return false;
    for (std::size_t d = 3; d * d <= n; d += 2) {
        if (n % d == 0) return false;
    }
    return true;
}

[[nodiscard]] std::size_t largest_prime_below(std::size_t limit) noexcept {
    if (limit <= 2) return 2;
    for (std::size_t p = limit - 1; p >= 2; --p) {
        if (is_prime_number(p)) return p;
    }
    return 2;
}

void apply_cyclic_phase_ramp(std::span<ComplexF> seq, double alpha_rad) noexcept {
    if (std::abs(alpha_rad) <= 1e-15) return;
    const std::complex<double> step_phasor(std::cos(alpha_rad), std::sin(alpha_rad));
    std::complex<double> phasor{1.0, 0.0};
    for (std::size_t n = 0; n < seq.size(); ++n) {
        if ((n & 255u) == 0u) {
            const double ang_rad = alpha_rad * static_cast<double>(n);
            phasor = {std::cos(ang_rad), std::sin(ang_rad)};
        }
        seq[n] *= ComplexF(static_cast<float>(phasor.real()), static_cast<float>(phasor.imag()));
        phasor *= step_phasor;
    }
}

[[nodiscard]] std::vector<ComplexF> generate_table_low_papr(std::span<const std::int8_t> phi_row,
                                                            double alpha_rad) {
    std::vector<ComplexF> out(phi_row.size());
    for (std::size_t n = 0; n < phi_row.size(); ++n) {
        const double ang_rad = 0.25 * std::numbers::pi * static_cast<double>(phi_row[n]);
        out[n] = ComplexF(static_cast<float>(std::cos(ang_rad)),
                          static_cast<float>(std::sin(ang_rad)));
    }
    apply_cyclic_phase_ramp(out, alpha_rad);
    return out;
}

} // namespace

std::vector<std::uint8_t> generate_gold_bits(std::uint32_t c_init, std::size_t num_bits) {
    GoldWordGenerator gen(c_init);
    std::vector<std::uint8_t> out(num_bits);
    std::size_t pos = 0;
    while (pos < num_bits) {
        const std::size_t chunk = std::min<std::size_t>(28, num_bits - pos);
        const std::uint32_t word = gen.next_bits(chunk);
        for (std::size_t b = 0; b < chunk; ++b) {
            out[pos + b] = static_cast<std::uint8_t>((word >> b) & 1u);
        }
        pos += chunk;
    }
    return out;
}

std::vector<std::uint8_t> scramble_bits_gold(std::span<const std::uint8_t> bits,
                                             std::uint32_t c_init) {
    GoldWordGenerator gen(c_init);
    std::vector<std::uint8_t> out(bits.size());
    std::size_t pos = 0;
    while (pos < bits.size()) {
        const std::size_t chunk = std::min<std::size_t>(28, bits.size() - pos);
        const std::uint32_t word = gen.next_bits(chunk);
        for (std::size_t b = 0; b < chunk; ++b) {
            out[pos + b] = static_cast<std::uint8_t>((bits[pos + b] ^ (word >> b)) & 1u);
        }
        pos += chunk;
    }
    return out;
}

std::vector<float> descramble_llrs_gold(std::span<const float> llrs, std::uint32_t c_init) {
    GoldWordGenerator gen(c_init);
    std::vector<float> out(llrs.size());
    std::size_t pos = 0;
    while (pos < llrs.size()) {
        const std::size_t chunk = std::min<std::size_t>(28, llrs.size() - pos);
        const std::uint32_t word = gen.next_bits(chunk);
        for (std::size_t b = 0; b < chunk; ++b) {
            out[pos + b] = ((word >> b) & 1u) ? -llrs[pos + b] : llrs[pos + b];
        }
        pos += chunk;
    }
    return out;
}

std::vector<ComplexF> generate_gold_qpsk(std::uint32_t c_init, std::size_t num_symbols) {
    GoldWordGenerator gen(c_init);
    constexpr float kInvSqrt2 = 0.7071067811865475f;
    std::vector<ComplexF> syms(num_symbols);
    std::size_t pos = 0;
    while (pos < num_symbols) {
        const std::size_t sym_chunk = std::min<std::size_t>(14, num_symbols - pos);
        const std::uint32_t word = gen.next_bits(2 * sym_chunk);
        for (std::size_t m = 0; m < sym_chunk; ++m) {
            const float re = ((word >> (2 * m)) & 1u) ? -kInvSqrt2 : kInvSqrt2;
            const float im = ((word >> (2 * m + 1)) & 1u) ? -kInvSqrt2 : kInvSqrt2;
            syms[pos + m] = ComplexF(re, im);
        }
        pos += sym_chunk;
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
    const int shift_samples = ((cyclic_shift_samples % len_i) + len_i) % len_i;

    std::vector<ComplexF> out(length_zc);
    for (std::size_t n = 0; n < length_zc; ++n) {
        const auto src_n =
            static_cast<std::uint64_t>((static_cast<int>(n) + shift_samples) % len_i);
        const std::uint64_t prod =
            ((static_cast<std::uint64_t>(root_u) * src_n) % mod_two_l *
             ((src_n + odd_parity) % mod_two_l)) %
            mod_two_l;
        const double angle_rad =
            -std::numbers::pi * static_cast<double>(prod) / static_cast<double>(length_zc);
        out[n] = ComplexF(static_cast<float>(std::cos(angle_rad)),
                          static_cast<float>(std::sin(angle_rad)));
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
