#include "wifi_ldpc_internal.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace astrolabe::standards::wifi {

namespace {

using detail::CachedLdpcMatrix;
using detail::get_cached_ldpc_matrix;
using detail::LdpcDecoderWorkspace;

bool verify_syndrome_cached(std::span<const std::uint8_t> codeword,
                            const CachedLdpcMatrix& mat) noexcept {
    const std::size_t z = mat.spec.z;
    if (codeword.size() != 24 * z) return false;
    for (std::size_t r = 0; r < mat.spec.m_b; ++r) {
        const auto deg = static_cast<std::size_t>(mat.row_deg[r]);
        const auto& row_entries = mat.rows[r];
        for (std::size_t j = 0; j < z; ++j) {
            std::uint8_t syn = 0;
            for (std::size_t d = 0; d < deg; ++d) {
                const auto c = static_cast<std::size_t>(row_entries[d].col);
                const auto sh = static_cast<std::size_t>(row_entries[d].shift);
                syn ^= (codeword[c * z + ((j + sh) % z)] & 1u);
            }
            if (syn != 0) return false;
        }
    }
    return true;
}

void solve_dual_diagonal_parity(const CachedLdpcMatrix& mat,
                                const std::vector<std::uint8_t>& lam,
                                std::vector<std::uint8_t>& codeword) noexcept {
    const std::size_t z = mat.spec.z;
    const std::size_t k_bits = mat.spec.k_b * z;
    for (std::size_t j = 0; j < z; ++j) {
        std::uint8_t acc = 0;
        for (std::size_t r = 0; r < mat.spec.m_b; ++r) {
            acc ^= lam[r * z + j];
        }
        codeword[k_bits + j] = acc;
    }
    for (std::size_t j = 0; j < z; ++j) {
        codeword[k_bits + z + j] = lam[j] ^ codeword[k_bits + ((j + 1) % z)];
    }
    for (std::size_t r = 1; r + 1 < mat.spec.m_b; ++r) {
        for (std::size_t j = 0; j < z; ++j) {
            std::uint8_t v = codeword[k_bits + r * z + j] ^ lam[r * z + j];
            if (r == mat.spec.r_mid) {
                v ^= codeword[k_bits + j];
            }
            codeword[k_bits + (r + 1) * z + j] = v;
        }
    }
}

void run_min_sum_layer(const CachedLdpcMatrix& mat,
                       std::size_t r,
                       std::vector<float>& app,
                       std::vector<float>& r_msg) noexcept {
    constexpr float kAlpha = 0.75f;
    const std::size_t z = mat.spec.z;
    const auto deg = static_cast<std::size_t>(mat.row_deg[r]);
    const auto& row_entries = mat.rows[r];

    std::array<std::size_t, 24> var_idx{};
    std::array<float, 24> q_val{};

    for (std::size_t j = 0; j < z; ++j) {
        const std::size_t row_off = (r * z + j) * 24;
        float min1 = 1e30f;
        float min2 = 1e30f;
        std::size_t min1_pos = 0;
        int prod_sign = 1;

        for (std::size_t d = 0; d < deg; ++d) {
            const auto c = static_cast<std::size_t>(row_entries[d].col);
            const auto sh = static_cast<std::size_t>(row_entries[d].shift);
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
            const auto c = static_cast<std::size_t>(row_entries[d].col);
            const int sgn = (q_val[d] < 0.0f) ? -prod_sign : prod_sign;
            const float mag = (d == min1_pos) ? min2 : min1;
            const float new_r =
                std::clamp(static_cast<float>(sgn) * (kAlpha * mag), -40.0f, 40.0f);
            r_msg[row_off + c] = new_r;
            app[var_idx[d]] = std::clamp(q_val[d] + new_r, -80.0f, 80.0f);
        }
    }
}

} // namespace

namespace detail {

bool ldpc_decode_llr_with_workspace(std::span<const float> llr_codeword,
                                    WifiCodeRate rate,
                                    std::size_t block_len,
                                    std::size_t max_iters,
                                    LdpcDecoderWorkspace& ws,
                                    std::span<std::uint8_t> out_info) {
    const auto& mat = get_cached_ldpc_matrix(rate, block_len);
    const std::size_t z = mat.spec.z;
    const std::size_t n = 24 * z;
    const std::size_t k_bits = mat.spec.k_b * z;
    if (llr_codeword.size() < n || out_info.size() < k_bits) return false;

    ws.app.assign(llr_codeword.begin(), llr_codeword.begin() + static_cast<std::ptrdiff_t>(n));
    ws.hard.resize(n);
    for (std::size_t i = 0; i < n; ++i) {
        ws.hard[i] = (ws.app[i] < 0.0f) ? 1u : 0u;
    }
    if (!verify_syndrome_cached(ws.hard, mat)) {
        const std::size_t msg_len = mat.spec.m_b * z * 24;
        ws.r_msg.assign(msg_len, 0.0f);
        for (std::size_t iter = 0; iter < max_iters; ++iter) {
            for (std::size_t r = 0; r < mat.spec.m_b; ++r) {
                run_min_sum_layer(mat, r, ws.app, ws.r_msg);
            }
            for (std::size_t i = 0; i < n; ++i) {
                ws.hard[i] = (ws.app[i] < 0.0f) ? 1u : 0u;
            }
            if (verify_syndrome_cached(ws.hard, mat)) break;
        }
    }
    std::copy_n(ws.hard.begin(), k_bits, out_info.begin());
    return true;
}

} // namespace detail

std::size_t ldpc_info_bits_per_block(WifiCodeRate rate, std::size_t block_len) noexcept {
    const auto spec = detail::get_ldpc_spec(rate, block_len);
    return spec.k_b * spec.z;
}

std::vector<std::uint8_t> ldpc_encode_block(std::span<const std::uint8_t> info_bits,
                                            WifiCodeRate rate,
                                            std::size_t block_len) {
    const auto& mat = get_cached_ldpc_matrix(rate, block_len);
    const std::size_t z = mat.spec.z;
    const std::size_t n = 24 * z;
    const std::size_t k_bits = mat.spec.k_b * z;
    const std::size_t p_bits = mat.spec.m_b * z;

    std::vector<std::uint8_t> codeword(n, 0);
    const std::size_t copy_len = std::min(k_bits, info_bits.size());
    for (std::size_t i = 0; i < copy_len; ++i) {
        codeword[i] = info_bits[i] & 1u;
    }

    std::vector<std::uint8_t> lam(p_bits, 0);
    for (std::size_t r = 0; r < mat.spec.m_b; ++r) {
        const auto deg = static_cast<std::size_t>(mat.row_deg[r]);
        const auto& row_entries = mat.rows[r];
        for (std::size_t d = 0; d < deg; ++d) {
            const auto c = static_cast<std::size_t>(row_entries[d].col);
            if (c >= mat.spec.k_b) break;
            const auto shift = static_cast<std::size_t>(row_entries[d].shift);
            for (std::size_t j = 0; j < z; ++j) {
                lam[r * z + j] ^= codeword[c * z + ((j + shift) % z)];
            }
        }
    }
    solve_dual_diagonal_parity(mat, lam, codeword);
    return codeword;
}

bool ldpc_verify_syndrome(std::span<const std::uint8_t> codeword,
                          WifiCodeRate rate,
                          std::size_t block_len) noexcept {
    return verify_syndrome_cached(codeword, get_cached_ldpc_matrix(rate, block_len));
}

std::vector<std::uint8_t> ldpc_decode_llr_block(std::span<const float> llr_codeword,
                                                WifiCodeRate rate,
                                                std::size_t block_len,
                                                std::size_t max_iters) {
    const std::size_t k_bits = ldpc_info_bits_per_block(rate, block_len);
    std::vector<std::uint8_t> out(k_bits, 0);
    LdpcDecoderWorkspace ws;
    if (!detail::ldpc_decode_llr_with_workspace(llr_codeword, rate, block_len, max_iters, ws,
                                                out)) {
        return {};
    }
    return out;
}

std::vector<std::uint8_t> ldpc_decode_block(std::span<const std::uint8_t> rx_codeword,
                                            WifiCodeRate rate,
                                            std::size_t block_len,
                                            std::size_t max_iters) {
    const auto spec = detail::get_ldpc_spec(rate, block_len);
    const std::size_t n = 24 * spec.z;
    if (rx_codeword.size() < n) return {};
    std::vector<float> llr(n);
    for (std::size_t i = 0; i < n; ++i) {
        llr[i] = (rx_codeword[i] & 1u) ? -4.0f : 4.0f;
    }
    return ldpc_decode_llr_block(llr, rate, block_len, max_iters);
}

} // namespace astrolabe::standards::wifi
