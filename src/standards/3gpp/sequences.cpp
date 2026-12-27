#include "sequences_tables.hpp"

#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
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
        for (std::size_t k = 0; k < 57; ++k) {
            x2 = advance_gold_x2(x2, 28);
        }
        x2 = advance_gold_x2(x2, 4);
    }

    void skip_bits(std::size_t count) noexcept {
        while (count > 0) {
            const std::size_t step = std::min<std::size_t>(28, count);
            x1 = advance_gold_x1(x1, step);
            x2 = advance_gold_x2(x2, step);
            count -= step;
        }
    }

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

// 3GPP TS 38.211 §5.2.2.2 length-30 base sequence: exp(-j * pi * (u + 1)(n + 1)(n + 2) / 31).
[[nodiscard]] std::vector<ComplexF> generate_len30_low_papr(std::size_t group_u, double alpha_rad) {
    std::vector<ComplexF> out(30);
    const std::uint64_t u1 = static_cast<std::uint64_t>((group_u % 30) + 1);
    for (std::size_t n = 0; n < 30; ++n) {
        const std::uint64_t prod = (u1 * (n + 1) * (n + 2)) % 62ULL;
        const double ang_rad = -std::numbers::pi * static_cast<double>(prod) / 31.0;
        out[n] = ComplexF(static_cast<float>(std::cos(ang_rad)),
                          static_cast<float>(std::sin(ang_rad)));
    }
    apply_cyclic_phase_ramp(out, alpha_rad);
    return out;
}

} // namespace

std::vector<std::uint8_t> generate_gold_slice(std::uint32_t c_init,
                                              std::size_t bit_offset,
                                              std::size_t num_bits) {
    GoldWordGenerator gen(c_init);
    gen.skip_bits(bit_offset);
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

std::vector<std::uint8_t> generate_gold_bits(std::uint32_t c_init, std::size_t num_bits) {
    return generate_gold_slice(c_init, 0, num_bits);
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

std::vector<ComplexF> generate_gold_qpsk_slice(std::uint32_t c_init,
                                               std::size_t sym_offset,
                                               std::size_t num_symbols) {
    GoldWordGenerator gen(c_init);
    gen.skip_bits(2 * sym_offset);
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

std::vector<ComplexF> generate_gold_qpsk(std::uint32_t c_init, std::size_t num_symbols) {
    return generate_gold_qpsk_slice(c_init, 0, num_symbols);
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
                                                         double alpha_rad,
                                                         bool is_lte) {
    if (seq_len < 6 || (seq_len % 6) != 0) {
        return make_error(ErrorCode::InvalidArgument,
                          "3GPP low-PAPR sequence length must be a multiple of 6 >= 6");
    }
    const std::size_t u = group_u % 30;
    if (seq_len == 6) return generate_table_low_papr(seq_tables::kPhiLen6[u], alpha_rad);
    if (seq_len == 12) return generate_table_low_papr(seq_tables::kPhiLen12[u], alpha_rad);
    if (seq_len == 18) return generate_table_low_papr(seq_tables::kPhiLen18[u], alpha_rad);
    if (seq_len == 24) {
        return generate_table_low_papr(
            is_lte ? seq_tables::kLtePhiLen24[u] : seq_tables::kPhiLen24[u], alpha_rad);
    }
    if (seq_len == 30) return generate_len30_low_papr(u, alpha_rad);

    // 3GPP TS 36.211 §5.5.1.1 / TS 38.211 §5.2.2.1 for M_ZC >= 36:
    // q = floor(q_bar + 0.5) + v * (-1)^floor(2 * q_bar), with v = 0 for M_ZC < 72.
    const std::size_t n_zc = largest_prime_below(seq_len);
    const std::uint64_t two_num =
        2ULL * static_cast<std::uint64_t>(n_zc) * static_cast<std::uint64_t>(u + 1u);
    const int sign = (((two_num / 31ULL) & 1ULL) == 0ULL) ? 1 : -1;
    const bool use_v1 = (seq_len >= 72) && ((base_v % 2) != 0);
    const int q_int = static_cast<int>((two_num + 31ULL) / 62ULL) + (use_v1 ? sign : 0);
    const auto root_q = static_cast<std::size_t>(std::clamp(q_int, 1, static_cast<int>(n_zc - 1)));

    auto zc = generate_zadoff_chu(n_zc, root_q, 0);
    if (!zc) return std::unexpected(zc.error());
    std::vector<ComplexF> out(seq_len);
    for (std::size_t n = 0; n < seq_len; ++n) {
        out[n] = (*zc)[n % n_zc];
    }
    apply_cyclic_phase_ramp(out, alpha_rad);
    return out;
}

std::size_t lookup_3gpp_prach_physical_root(std::size_t logical_idx, std::size_t l_ra) noexcept {
    if (l_ra == 139) {
        // Exact closed-form of 3GPP TS 36.211 Table 5.7.2-5 & TS 38.211 Table 6.3.3.1-4.
        const std::size_t idx = logical_idx % 138u;
        const std::size_t m = idx / 2u;
        return ((idx & 1u) == 0u) ? (m + 1u) : (138u - m);
    }
    if (l_ra == 839) {
        return seq_tables::kPrach839RootTable[logical_idx % 838u];
    }
    if (l_ra <= 2) return 1;
    std::size_t u = 1 + (logical_idx % (l_ra - 1));
    while (std::gcd(u, l_ra) != 1) u = 1 + (u % (l_ra - 1));
    return u;
}

} // namespace astrolabe::standards::threegpp
