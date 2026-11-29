#include "wifi_ldpc_internal.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace astrolabe::standards::wifi {

namespace {

using detail::get_ldpc_spec;
using detail::LdpcSpec;
using detail::lookup_hb_shift;

} // namespace

std::size_t ldpc_info_bits_per_block(WifiCodeRate rate, std::size_t block_len) noexcept {
    const auto spec = get_ldpc_spec(rate, block_len);
    return spec.k_b * spec.z;
}

std::vector<std::uint8_t> ldpc_encode_block(std::span<const std::uint8_t> info_bits,
                                            WifiCodeRate rate,
                                            std::size_t block_len) {
    const auto spec = get_ldpc_spec(rate, block_len);
    const std::size_t z = spec.z;
    const std::size_t n = 24 * z;
    const std::size_t k_bits = spec.k_b * z;
    const std::size_t p_bits = spec.m_b * z;

    std::vector<std::uint8_t> codeword(n, 0);
    const std::size_t copy_len = std::min(k_bits, info_bits.size());
    for (std::size_t i = 0; i < copy_len; ++i) {
        codeword[i] = info_bits[i] & 1u;
    }

    std::vector<std::uint8_t> lam(p_bits, 0);
    for (std::size_t r = 0; r < spec.m_b; ++r) {
        for (std::size_t c = 0; c < spec.k_b; ++c) {
            const int sh = lookup_hb_shift(spec, rate, r, c);
            if (sh < 0) continue;
            const auto shift = static_cast<std::size_t>(sh);
            for (std::size_t j = 0; j < z; ++j) {
                lam[r * z + j] ^= codeword[c * z + ((j + shift) % z)];
            }
        }
    }

    for (std::size_t j = 0; j < z; ++j) {
        std::uint8_t acc = 0;
        for (std::size_t r = 0; r < spec.m_b; ++r) {
            acc ^= lam[r * z + j];
        }
        codeword[k_bits + j] = acc;
    }
    for (std::size_t j = 0; j < z; ++j) {
        codeword[k_bits + z + j] = lam[j] ^ codeword[k_bits + ((j + 1) % z)];
    }
    for (std::size_t r = 1; r + 1 < spec.m_b; ++r) {
        for (std::size_t j = 0; j < z; ++j) {
            std::uint8_t v = codeword[k_bits + r * z + j] ^ lam[r * z + j];
            if (r == spec.r_mid) {
                v ^= codeword[k_bits + j];
            }
            codeword[k_bits + (r + 1) * z + j] = v;
        }
    }
    return codeword;
}

bool ldpc_verify_syndrome(std::span<const std::uint8_t> codeword,
                          WifiCodeRate rate,
                          std::size_t block_len) noexcept {
    const auto spec = get_ldpc_spec(rate, block_len);
    const std::size_t z = spec.z;
    if (codeword.size() != 24 * z) {
        return false;
    }
    for (std::size_t r = 0; r < spec.m_b; ++r) {
        for (std::size_t j = 0; j < z; ++j) {
            std::uint8_t syn = 0;
            for (std::size_t c = 0; c < 24; ++c) {
                const int sh = lookup_hb_shift(spec, rate, r, c);
                if (sh < 0) continue;
                syn ^= (codeword[c * z + ((j + static_cast<std::size_t>(sh)) % z)] & 1u);
            }
            if (syn != 0) {
                return false;
            }
        }
    }
    return true;
}

std::vector<std::uint8_t> ldpc_decode_llr_block(std::span<const float> llr_codeword,
                                                WifiCodeRate rate,
                                                std::size_t block_len,
                                                std::size_t max_iters) {
    // Layered Normalized Min-Sum Belief Propagation decoder (LLR > 0 => bit 0, LLR < 0 => bit 1).
    // Handles punctured erasures (LLR == 0), shortened known zeros (LLR >> 0), and repeated bits!
    const auto spec = get_ldpc_spec(rate, block_len);
    const std::size_t z = spec.z;
    const std::size_t n = 24 * z;
    const std::size_t k_bits = spec.k_b * z;
    if (llr_codeword.size() < n) {
        return {};
    }

    std::vector<float> app(llr_codeword.begin(),
                           llr_codeword.begin() + static_cast<std::ptrdiff_t>(n));
    std::vector<float> r_msg(spec.m_b * z * 24, 0.0f);
    std::vector<std::uint8_t> hard(n, 0);

    auto snapshot_hard = [&]() {
        for (std::size_t i = 0; i < n; ++i) {
            hard[i] = (app[i] < 0.0f) ? 1u : 0u;
        }
    };
    snapshot_hard();
    if (ldpc_verify_syndrome(hard, rate, block_len)) {
        return std::vector<std::uint8_t>(hard.begin(),
                                         hard.begin() + static_cast<std::ptrdiff_t>(k_bits));
    }

    constexpr float kAlpha = 0.75f;
    std::array<std::size_t, 24> active_cols{};
    std::array<std::size_t, 24> var_idx{};
    std::array<float, 24> q_val{};

    for (std::size_t iter = 0; iter < max_iters; ++iter) {
        for (std::size_t r = 0; r < spec.m_b; ++r) {
            std::size_t deg = 0;
            for (std::size_t c = 0; c < 24; ++c) {
                if (lookup_hb_shift(spec, rate, r, c) >= 0) {
                    active_cols[deg++] = c;
                }
            }
            for (std::size_t j = 0; j < z; ++j) {
                const std::size_t row_off = (r * z + j) * 24;
                float min1 = 1e30f;
                float min2 = 1e30f;
                std::size_t min1_pos = 0;
                int prod_sign = 1;

                for (std::size_t d = 0; d < deg; ++d) {
                    const std::size_t c = active_cols[d];
                    const auto sh = static_cast<std::size_t>(lookup_hb_shift(spec, rate, r, c));
                    const std::size_t v_i = c * z + ((j + sh) % z);
                    var_idx[d] = v_i;
                    const float q = app[v_i] - r_msg[row_off + c];
                    q_val[d] = q;
                    if (q < 0.0f) prod_sign = -prod_sign;
                    const float aq = std::abs(q);
                    if (aq < min1) {
                        min2 = min1;
                        min1 = aq;
                        min1_pos = d;
                    } else if (aq < min2) {
                        min2 = aq;
                    }
                }
                for (std::size_t d = 0; d < deg; ++d) {
                    const std::size_t c = active_cols[d];
                    const int sgn = (q_val[d] < 0.0f) ? -prod_sign : prod_sign;
                    const float mag = (d == min1_pos) ? min2 : min1;
                    const float new_r = std::clamp(
                        static_cast<float>(sgn) * (kAlpha * mag), -40.0f, 40.0f);
                    r_msg[row_off + c] = new_r;
                    app[var_idx[d]] = std::clamp(q_val[d] + new_r, -80.0f, 80.0f);
                }
            }
        }
        snapshot_hard();
        if (ldpc_verify_syndrome(hard, rate, block_len)) {
            break;
        }
    }

    return std::vector<std::uint8_t>(hard.begin(),
                                     hard.begin() + static_cast<std::ptrdiff_t>(k_bits));
}

std::vector<std::uint8_t> ldpc_decode_block(std::span<const std::uint8_t> rx_codeword,
                                            WifiCodeRate rate,
                                            std::size_t block_len,
                                            std::size_t max_iters) {
    const auto spec = get_ldpc_spec(rate, block_len);
    const std::size_t n = 24 * spec.z;
    if (rx_codeword.size() < n) return {};
    std::vector<float> llr(n);
    for (std::size_t i = 0; i < n; ++i) {
        llr[i] = (rx_codeword[i] & 1u) ? -4.0f : 4.0f;
    }
    return ldpc_decode_llr_block(llr, rate, block_len, max_iters);
}


} // namespace astrolabe::standards::wifi
