#include "nr_internal.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <numeric>
#include <vector>

namespace astrolabe::standards::nr {

namespace {

// Compute 5G Polar channel reliability ordering for mother block size N = 2^n (32..1024) via
// Arikan/3GPP beta-expansion W(i) = sum_{b=0}^{n-1} i_b * 2^(b * 0.25) (beta = 2^(1/4) ~= 1.189207).
std::vector<std::size_t> build_polar_reliability_order(std::size_t n_mother) {
    const std::size_t log2_n = static_cast<std::size_t>(std::countr_zero(n_mother));
    std::vector<std::pair<double, std::size_t>> weights(n_mother);
    for (std::size_t idx = 0; idx < n_mother; ++idx) {
        double w = 0.0;
        for (std::size_t b = 0; b < log2_n; ++b) {
            if ((idx >> b) & 1u) {
                w += std::pow(2.0, 0.25 * static_cast<double>(b));
            }
        }
        weights[idx] = {w, idx};
    }
    std::sort(weights.begin(), weights.end(), [](const auto& a, const auto& b) {
        if (std::abs(a.first - b.first) > 1e-12) return a.first < b.first;
        return a.second < b.second;
    });
    std::vector<std::size_t> order(n_mother);
    for (std::size_t i = 0; i < n_mother; ++i) order[i] = weights[i].second;
    return order;
}

std::size_t select_polar_mother_n(std::size_t k_total, std::size_t e_out) noexcept {
    const std::size_t min_n = std::bit_ceil(std::max<std::size_t>(32, k_total * 2));
    const std::size_t target_n = std::bit_ceil(std::max(min_n, e_out));
    return std::clamp<std::size_t>(target_n, 32, 1024);
}

// Fast O(N log N) Polar Kronecker transform x = u * F^{\otimes n} over GF(2).
void polar_butterfly_inplace(std::span<std::uint8_t> u) noexcept {
    const std::size_t n = u.size();
    for (std::size_t step = 1; step < n; step <<= 1u) {
        for (std::size_t base = 0; base < n; base += (step << 1u)) {
            for (std::size_t j = 0; j < step; ++j) {
                u[base + j] = static_cast<std::uint8_t>((u[base + j] ^ u[base + j + step]) & 1u);
            }
        }
    }
}

struct SclPath {
    double metric{0.0};
    std::vector<std::vector<float>> llr_tree;
    std::vector<std::vector<std::uint8_t>> bit_tree;
    std::vector<std::uint8_t> u_decisions;
};

float f_min_sum(float a, float b) noexcept {
    const float sign = ((a < 0.0f) != (b < 0.0f)) ? -1.0f : 1.0f;
    return sign * std::min(std::abs(a), std::abs(b));
}

float g_combine(float a, float b, std::uint8_t u_left) noexcept {
    return u_left ? (b - a) : (b + a);
}

void scl_compute_llr(SclPath& path, std::size_t level, std::size_t leaf_idx) {
    if (level == path.llr_tree.size() - 1) return;
    const std::size_t step = 1u << level;
    const bool is_right = ((leaf_idx & step) != 0);
    if (!is_right) {
        scl_compute_llr(path, level + 1, leaf_idx);
        const auto& parent = path.llr_tree[level + 1];
        auto& cur = path.llr_tree[level];
        for (std::size_t j = 0; j < step; ++j) {
            cur[j] = f_min_sum(parent[j], parent[j + step]);
        }
    } else {
        const auto& parent = path.llr_tree[level + 1];
        const auto& left_bits = path.bit_tree[level + 1];
        auto& cur = path.llr_tree[level];
        for (std::size_t j = 0; j < step; ++j) {
            cur[j] = g_combine(parent[j], parent[j + step], left_bits[j]);
        }
    }
}

void scl_store_leaf_bit(SclPath& path, std::size_t leaf_idx, std::uint8_t bit) {
    path.u_decisions[leaf_idx] = bit;
    path.bit_tree[0][0] = bit;
    for (std::size_t lvl = 0; lvl + 1 < path.bit_tree.size(); ++lvl) {
        const std::size_t step = 1u << lvl;
        if ((leaf_idx & step) == 0) {
            // Left child just finished: stash its partial sum in parent[0..step-1] and stop!
            for (std::size_t j = 0; j < step; ++j) {
                path.bit_tree[lvl + 1][j] = path.bit_tree[lvl][j];
            }
            break;
        }
        // Right child finished: combine stashed left child with right child and continue up!
        for (std::size_t j = 0; j < step; ++j) {
            const std::uint8_t u_left = path.bit_tree[lvl + 1][j];
            const std::uint8_t u_right = path.bit_tree[lvl][j];
            path.bit_tree[lvl + 1][j] = static_cast<std::uint8_t>((u_left ^ u_right) & 1u);
            path.bit_tree[lvl + 1][j + step] = u_right;
        }
    }
}

double branch_penalty(float llr, std::uint8_t bit) noexcept {
    const bool disagree = (bit == 0 && llr < 0.0f) || (bit == 1 && llr > 0.0f);
    return disagree ? static_cast<double>(std::abs(llr)) : 0.0;
}

SclPath make_initial_scl_path(std::span<const float> ch_llrs) {
    const std::size_t n = ch_llrs.size();
    const std::size_t log2_n = static_cast<std::size_t>(std::countr_zero(n));
    SclPath p;
    p.llr_tree.resize(log2_n + 1);
    p.bit_tree.resize(log2_n + 1);
    for (std::size_t lvl = 0; lvl <= log2_n; ++lvl) {
        p.llr_tree[lvl].assign(1u << lvl, 0.0f);
        p.bit_tree[lvl].assign(1u << lvl, 0u);
    }
    std::copy(ch_llrs.begin(), ch_llrs.end(), p.llr_tree[log2_n].begin());
    p.u_decisions.assign(n, 0u);
    return p;
}

void scl_advance_leaf(std::vector<SclPath>& paths,
                      std::size_t leaf,
                      bool is_info_leaf,
                      std::size_t list_size) {
    for (auto& p : paths) scl_compute_llr(p, 0, leaf);
    if (!is_info_leaf) {
        for (auto& p : paths) {
            p.metric += branch_penalty(p.llr_tree[0][0], 0u);
            scl_store_leaf_bit(p, leaf, 0u);
        }
        return;
    }
    std::vector<SclPath> candidates;
    candidates.reserve(paths.size() * 2);
    for (const auto& p : paths) {
        const float l0 = p.llr_tree[0][0];
        for (std::uint8_t b = 0; b <= 1; ++b) {
            SclPath fork = p;
            fork.metric += branch_penalty(l0, b);
            scl_store_leaf_bit(fork, leaf, b);
            candidates.push_back(std::move(fork));
        }
    }
    std::sort(candidates.begin(), candidates.end(),
              [](const SclPath& a, const SclPath& b) { return a.metric < b.metric; });
    if (candidates.size() > list_size) candidates.resize(list_size);
    paths = std::move(candidates);
}

} // namespace

Result<std::vector<std::uint8_t>> nr_polar_encode_with_crc(
    std::span<const std::uint8_t> payload_bits,
    threegpp::CrcType crc_type,
    std::size_t out_coded_bits,
    std::uint32_t rnti_mask) {
    if (payload_bits.empty() || payload_bits.size() > 480 || out_coded_bits == 0) {
        return make_error(ErrorCode::InvalidArgument, "Invalid payload/output size for NR Polar");
    }
    const auto info_crc = threegpp::append_crc_bits(payload_bits, crc_type, rnti_mask);
    const std::size_t k_tot = info_crc.size();
    if (k_tot > out_coded_bits || k_tot > 512) {
        return make_error(ErrorCode::InvalidArgument,
                          "NR Polar code rate exceeds 1.0 or max Polar info block size");
    }
    const std::size_t n_mother = select_polar_mother_n(k_tot, out_coded_bits);
    const auto rel = build_polar_reliability_order(n_mother);

    // When shortening (out_coded_bits < n_mother), freeze all u[pos] with pos >= out_coded_bits to 0.
    // Because polar_butterfly_inplace is upper-triangular (x[i] depends only on u[m] with m >= i),
    // freezing u[out_coded_bits..n_mother-1] = 0 guarantees coded x[out_coded_bits..n_mother-1] == 0.
    std::vector<std::size_t> info_positions;
    info_positions.reserve(k_tot);
    for (auto it = rel.rbegin(); it != rel.rend() && info_positions.size() < k_tot; ++it) {
        if (*it < out_coded_bits) {
            info_positions.push_back(*it);
        }
    }
    std::sort(info_positions.begin(), info_positions.end());

    std::vector<std::uint8_t> u(n_mother, 0u);
    for (std::size_t i = 0; i < k_tot; ++i) {
        u[info_positions[i]] = info_crc[i] & 1u;
    }
    polar_butterfly_inplace(u);

    std::vector<std::uint8_t> out(out_coded_bits);
    for (std::size_t i = 0; i < out_coded_bits; ++i) {
        out[i] = u[i % n_mother];
    }
    return out;
}

Result<NrPolarDecodeOutput> nr_polar_decode_with_crc(
    std::span<const float> coded_llrs,
    std::size_t payload_bits_len,
    threegpp::CrcType crc_type,
    std::uint32_t rnti_mask) {
    if (payload_bits_len == 0 || payload_bits_len > 480 || coded_llrs.empty()) {
        return make_error(ErrorCode::InvalidArgument, "Invalid input for NR Polar CA-SCL decoder");
    }
    const std::size_t k_tot = payload_bits_len + threegpp::crc_bit_width(crc_type);
    const std::size_t e_len = coded_llrs.size();
    if (k_tot > e_len || k_tot > 512) {
        return make_error(ErrorCode::InvalidArgument,
                          "NR Polar CA-SCL code rate exceeds 1.0 or max Polar info block size");
    }
    float max_abs_llr = 1.0f;
    for (float v : coded_llrs) {
        if (!std::isfinite(v)) {
            return make_error(ErrorCode::InvalidArgument, "Non-finite LLR in NR Polar decoder");
        }
        max_abs_llr = std::max(max_abs_llr, std::abs(v));
    }

    const std::size_t n_mother = select_polar_mother_n(k_tot, e_len);
    const auto rel = build_polar_reliability_order(n_mother);

    std::vector<bool> is_info(n_mother, false);
    std::vector<std::size_t> info_positions;
    info_positions.reserve(k_tot);
    for (auto it = rel.rbegin(); it != rel.rend() && info_positions.size() < k_tot; ++it) {
        if (*it < e_len) {
            info_positions.push_back(*it);
        }
    }
    std::sort(info_positions.begin(), info_positions.end());
    for (std::size_t pos : info_positions) is_info[pos] = true;

    std::vector<float> ch_llrs(n_mother, 0.0f);
    for (std::size_t i = 0; i < e_len; ++i) ch_llrs[i % n_mother] += coded_llrs[i];
    if (e_len < n_mother) {
        // Shortened positions [e_len, n_mother) carry deterministic zero coded bits (+infinity LLR),
        // so f_min_sum(L_j, +known_zero) == L_j preserves full sub-channel polarization.
        const float known_zero_llr = std::min(1e20f, std::max(1e4f, 8.0f * max_abs_llr));
        for (std::size_t i = e_len; i < n_mother; ++i) {
            ch_llrs[i] = known_zero_llr;
        }
    }

    constexpr std::size_t kListSize = 8;
    std::vector<SclPath> paths{make_initial_scl_path(ch_llrs)};
    for (std::size_t leaf = 0; leaf < n_mother; ++leaf) {
        scl_advance_leaf(paths, leaf, is_info[leaf], kListSize);
    }

    for (const auto& p : paths) {
        std::vector<std::uint8_t> cand_bits(k_tot);
        for (std::size_t i = 0; i < k_tot; ++i) cand_bits[i] = p.u_decisions[info_positions[i]];
        if (threegpp::verify_crc_bits(cand_bits, crc_type, rnti_mask)) {
            NrPolarDecodeOutput ok;
            ok.crc_pass = true;
            ok.payload_bits.assign(cand_bits.begin(),
                                   cand_bits.begin() + static_cast<std::ptrdiff_t>(payload_bits_len));
            return ok;
        }
    }

    NrPolarDecodeOutput fail;
    fail.crc_pass = false;
    fail.payload_bits.resize(payload_bits_len, 0u);
    for (std::size_t i = 0; i < payload_bits_len; ++i) {
        fail.payload_bits[i] = paths.front().u_decisions[info_positions[i]];
    }
    return fail;
}

} // namespace astrolabe::standards::nr
