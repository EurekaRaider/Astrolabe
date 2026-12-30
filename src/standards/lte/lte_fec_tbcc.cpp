#include "lte_internal.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace astrolabe::standards::lte {

namespace {

constexpr std::size_t kTbccStates = 64;

// 3GPP TS 36.212 Table 5.1.4.2.1-1: 32-column sub-block interleaver permutation for TBCC.
constexpr std::array<std::size_t, 32> kTbccColPerm{{
    1, 17, 9, 25, 5, 21, 13, 29, 3, 19, 11, 27, 7, 23, 15, 31,
    0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30,
}};

[[nodiscard]] std::array<std::uint8_t, 3> tbcc_branch_bits(std::uint8_t state,
                                                           std::uint8_t input_bit) noexcept {
    const auto reg = static_cast<std::uint8_t>(((input_bit & 1u) << 6u) | (state & 0x3Fu));
    auto parity7 = [](std::uint8_t v) noexcept -> std::uint8_t {
        v ^= static_cast<std::uint8_t>(v >> 4u);
        v ^= static_cast<std::uint8_t>(v >> 2u);
        v ^= static_cast<std::uint8_t>(v >> 1u);
        return static_cast<std::uint8_t>(v & 1u);
    };
    return {
        parity7(static_cast<std::uint8_t>(reg & 0133u)),
        parity7(static_cast<std::uint8_t>(reg & 0171u)),
        parity7(static_cast<std::uint8_t>(reg & 0165u)),
    };
}

[[nodiscard]] std::uint8_t tbcc_next_state(std::uint8_t state, std::uint8_t input_bit) noexcept {
    return static_cast<std::uint8_t>(((state >> 1u) | ((input_bit & 1u) << 5u)) & 0x3Fu);
}

[[nodiscard]] std::vector<int> build_subblock_interleaver_map(std::size_t d_len) {
    constexpr std::size_t kCols = 32;
    const std::size_t rows = (d_len + kCols - 1) / kCols;
    const std::size_t total = rows * kCols;
    const std::size_t n_dummy = total - d_len;

    std::vector<int> mat(total, -1);
    for (std::size_t k = 0; k < d_len; ++k) mat[n_dummy + k] = static_cast<int>(k);

    std::vector<int> valid_indices;
    valid_indices.reserve(d_len);
    for (std::size_t c_idx = 0; c_idx < kCols; ++c_idx) {
        const std::size_t col = kTbccColPerm[c_idx];
        for (std::size_t r = 0; r < rows; ++r) {
            const int src = mat[r * kCols + col];
            if (src >= 0) valid_indices.push_back(src);
        }
    }
    return valid_indices;
}

void wava_trellis_step(const std::array<std::vector<float>, 3>& stream_llrs,
                       std::size_t t,
                       const std::array<double, kTbccStates>& pm,
                       std::array<double, kTbccStates>& next_pm,
                       std::array<std::uint8_t, kTbccStates>& prev_st_row,
                       std::array<std::uint8_t, kTbccStates>& prev_bit_row) noexcept {
    next_pm.fill(-1e30);
    for (std::uint8_t st = 0; st < kTbccStates; ++st) {
        for (std::uint8_t b = 0; b <= 1; ++b) {
            const auto br = tbcc_branch_bits(st, b);
            const double bm = (br[0] ? -stream_llrs[0][t] : stream_llrs[0][t]) +
                              (br[1] ? -stream_llrs[1][t] : stream_llrs[1][t]) +
                              (br[2] ? -stream_llrs[2][t] : stream_llrs[2][t]);
            const std::uint8_t ns = tbcc_next_state(st, b);
            const double cand = pm[st] + bm;
            if (cand > next_pm[ns]) {
                next_pm[ns] = cand;
                prev_st_row[ns] = st;
                prev_bit_row[ns] = b;
            }
        }
    }
}

[[nodiscard]] std::uint8_t trace_tbcc_start_state(
    const std::vector<std::array<std::uint8_t, kTbccStates>>& prev_state,
    std::uint8_t end_state) noexcept {
    std::uint8_t cur = end_state;
    for (std::size_t idx = prev_state.size(); idx > 0; --idx) {
        cur = prev_state[idx - 1][cur];
    }
    return cur;
}

[[nodiscard]] std::uint8_t select_best_tbcc_end_state(
    const std::array<double, kTbccStates>& pm,
    const std::vector<std::array<std::uint8_t, kTbccStates>>& prev_state,
    bool& best_is_closed_out) noexcept {
    std::uint8_t best_any = 0u;
    std::uint8_t best_closed = 0u;
    bool found_closed = false;
    for (std::uint8_t s = 0; s < kTbccStates; ++s) {
        if (pm[s] > pm[best_any]) best_any = s;
        if (trace_tbcc_start_state(prev_state, s) == s &&
            (!found_closed || pm[s] > pm[best_closed])) {
            best_closed = s;
            found_closed = true;
        }
    }
    best_is_closed_out = found_closed && (best_closed == best_any);
    return found_closed ? best_closed : best_any;
}

} // namespace

Result<std::vector<std::uint8_t>> lte_tbcc_encode_ratematch(
    std::span<const std::uint8_t> info_bits,
    std::size_t out_coded_bits) {
    const std::size_t k_len = info_bits.size();
    if (k_len < 6 || out_coded_bits == 0) {
        return make_error(ErrorCode::InvalidArgument,
                          "LTE TBCC requires >= 6 input bits and non-zero output length");
    }

    // Tail-biting initial state equals the final state after shifting the last 6 info bits.
    std::uint8_t state = 0u;
    for (std::size_t i = 0; i < 6; ++i) {
        state = tbcc_next_state(state, info_bits[k_len - 6 + i]);
    }

    std::array<std::vector<std::uint8_t>, 3> streams;
    for (auto& s : streams) s.resize(k_len);
    for (std::size_t i = 0; i < k_len; ++i) {
        const auto br = tbcc_branch_bits(state, info_bits[i]);
        streams[0][i] = br[0];
        streams[1][i] = br[1];
        streams[2][i] = br[2];
        state = tbcc_next_state(state, info_bits[i]);
    }

    const auto perm = build_subblock_interleaver_map(k_len);
    std::vector<std::uint8_t> kw_buf;
    kw_buf.reserve(3 * k_len);
    for (std::size_t s = 0; s < 3; ++s) {
        for (int idx : perm) kw_buf.push_back(streams[s][static_cast<std::size_t>(idx)]);
    }

    std::vector<std::uint8_t> out(out_coded_bits);
    for (std::size_t i = 0; i < out_coded_bits; ++i) out[i] = kw_buf[i % kw_buf.size()];
    return out;
}

Result<std::vector<std::uint8_t>> lte_tbcc_deratematch_decode(
    std::span<const float> coded_llrs,
    std::size_t num_info_bits) {
    if (num_info_bits < 6 || coded_llrs.empty()) {
        return make_error(ErrorCode::InvalidArgument,
                          "LTE TBCC decoder requires >= 6 info bits and non-empty LLRs");
    }
    for (float v : coded_llrs) {
        if (!std::isfinite(v)) {
            return make_error(ErrorCode::InvalidArgument, "Non-finite LLR in LTE TBCC decoder");
        }
    }

    const auto perm = build_subblock_interleaver_map(num_info_bits);
    const std::size_t kw_len = 3 * num_info_bits;
    std::vector<float> kw_llrs(kw_len, 0.0f);
    for (std::size_t i = 0; i < coded_llrs.size(); ++i) {
        const float v = std::clamp(coded_llrs[i], -1e4f, 1e4f);
        kw_llrs[i % kw_len] = std::clamp(kw_llrs[i % kw_len] + v, -1e6f, 1e6f);
    }

    std::array<std::vector<float>, 3> stream_llrs;
    for (std::size_t s = 0; s < 3; ++s) {
        stream_llrs[s].assign(num_info_bits, 0.0f);
        for (std::size_t j = 0; j < num_info_bits; ++j) {
            stream_llrs[s][static_cast<std::size_t>(perm[j])] = kw_llrs[s * num_info_bits + j];
        }
    }

    std::array<double, kTbccStates> pm{};
    std::array<double, kTbccStates> next_pm{};
    std::vector<std::array<std::uint8_t, kTbccStates>> prev_state(num_info_bits);
    std::vector<std::array<std::uint8_t, kTbccStates>> prev_bit(num_info_bits);
    std::uint8_t cur = 0u;
    for (int pass = 0; pass < 4; ++pass) {
        for (std::size_t t = 0; t < num_info_bits; ++t) {
            wava_trellis_step(stream_llrs, t, pm, next_pm, prev_state[t], prev_bit[t]);
            pm = next_pm;
        }
        const double max_pm = *std::max_element(pm.begin(), pm.end());
        for (double& m : pm) m -= max_pm;
        bool best_closed = false;
        cur = select_best_tbcc_end_state(pm, prev_state, best_closed);
        if (pass >= 1 && best_closed) break;
    }

    std::vector<std::uint8_t> decoded(num_info_bits);
    for (std::size_t idx = num_info_bits; idx > 0; --idx) {
        decoded[idx - 1] = prev_bit[idx - 1][cur];
        cur = prev_state[idx - 1][cur];
    }
    return decoded;
}

} // namespace astrolabe::standards::lte
