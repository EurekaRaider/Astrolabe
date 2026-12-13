#include "nr_internal.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <utility>
#include <vector>

namespace astrolabe::standards::nr {

namespace {

constexpr std::size_t kMaxPolarMotherN = 1024;
constexpr std::size_t kSclListSize = 8;

// Compute 5G Polar channel reliability ordering for mother block size N = 2^n (32..1024) via
// Arikan/3GPP beta-expansion W(i) = sum_{b=0}^{n-1} i_b * 2^(b * 0.25) (beta = 2^(1/4) ~= 1.189207).
[[nodiscard]] std::array<std::size_t, kMaxPolarMotherN> build_polar_reliability_order(
    std::size_t n_mother) noexcept {
    const std::size_t log2_n = static_cast<std::size_t>(std::countr_zero(n_mother));
    std::array<std::pair<double, std::size_t>, kMaxPolarMotherN> weights{};
    for (std::size_t idx = 0; idx < n_mother; ++idx) {
        double w = 0.0;
        for (std::size_t b = 0; b < log2_n; ++b) {
            if (((idx >> b) & 1u) != 0u) {
                w += std::pow(2.0, 0.25 * static_cast<double>(b));
            }
        }
        weights[idx] = {w, idx};
    }
    std::sort(weights.begin(), weights.begin() + static_cast<std::ptrdiff_t>(n_mother),
              [](const auto& a, const auto& b) {
                  if (std::abs(a.first - b.first) > 1e-12) return a.first < b.first;
                  return a.second < b.second;
              });
    std::array<std::size_t, kMaxPolarMotherN> order{};
    for (std::size_t i = 0; i < n_mother; ++i) order[i] = weights[i].second;
    return order;
}

[[nodiscard]] std::size_t select_polar_mother_n(std::size_t k_total, std::size_t e_out) noexcept {
    const std::size_t min_n = std::bit_ceil(std::max<std::size_t>(32, k_total * 2));
    const std::size_t target_n = std::bit_ceil(std::max(min_n, e_out));
    return std::clamp<std::size_t>(target_n, 32, kMaxPolarMotherN);
}

// When shortening (e_len < n_mother), freeze all u[pos] with pos >= e_len to 0.
// Because polar_butterfly_inplace is upper-triangular (x[i] depends only on u[m] with m >= i),
// freezing u[e_len..n_mother-1] = 0 guarantees coded x[e_len..n_mother-1] == 0.
[[nodiscard]] std::vector<std::size_t> select_polar_info_positions(std::size_t n_mother,
                                                                   std::size_t k_tot,
                                                                   std::size_t e_len) {
    const auto rel = build_polar_reliability_order(n_mother);
    std::vector<std::size_t> info_positions;
    info_positions.reserve(k_tot);
    for (std::size_t i = n_mother; i > 0 && info_positions.size() < k_tot; --i) {
        const std::size_t pos = rel[i - 1];
        if (pos < e_len) info_positions.push_back(pos);
    }
    std::sort(info_positions.begin(), info_positions.end());
    return info_positions;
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

// Level `lvl` of size (1 << lvl) occupies indices [(1 << lvl) .. (2 << lvl)) in flat 2048-entry arrays.
struct SclPath {
    double metric{0.0};
    std::array<float, 2048> llr_tree{};
    std::array<std::uint8_t, 2048> bit_tree{};
    std::array<std::uint8_t, 1024> u_decisions{};
};

struct SclPingPong {
    std::array<std::array<SclPath, kSclListSize>, 2> banks{};
};

struct SclForkCandidate {
    double metric{0.0};
    std::size_t parent_idx{0};
    std::uint8_t bit{0};
};

[[nodiscard]] float f_min_sum(float a, float b) noexcept {
    const float sign = ((a < 0.0f) != (b < 0.0f)) ? -1.0f : 1.0f;
    return sign * std::min(std::abs(a), std::abs(b));
}

[[nodiscard]] float g_combine(float a, float b, std::uint8_t u_left) noexcept {
    return (u_left != 0u) ? (b - a) : (b + a);
}

[[nodiscard]] double branch_penalty(float llr, std::uint8_t bit) noexcept {
    const bool disagree = (bit == 0u && llr < 0.0f) || (bit == 1u && llr > 0.0f);
    return disagree ? static_cast<double>(std::abs(llr)) : 0.0;
}

void scl_compute_llr(SclPath& path,
                     std::size_t log2_n,
                     std::size_t level,
                     std::size_t leaf_idx) noexcept {
    if (level == log2_n) return;
    const std::size_t step = std::size_t{1} << level;
    const std::size_t parent_off = step << 1u;
    if ((leaf_idx & step) == 0u) {
        scl_compute_llr(path, log2_n, level + 1, leaf_idx);
        for (std::size_t j = 0; j < step; ++j) {
            path.llr_tree[step + j] =
                f_min_sum(path.llr_tree[parent_off + j], path.llr_tree[parent_off + step + j]);
        }
        return;
    }
    for (std::size_t j = 0; j < step; ++j) {
        path.llr_tree[step + j] = g_combine(path.llr_tree[parent_off + j],
                                            path.llr_tree[parent_off + step + j],
                                            path.bit_tree[parent_off + j]);
    }
}

void scl_store_leaf_bit(SclPath& path,
                        std::size_t log2_n,
                        std::size_t leaf_idx,
                        std::uint8_t bit) noexcept {
    path.u_decisions[leaf_idx] = bit;
    path.bit_tree[1] = bit;
    for (std::size_t lvl = 0; lvl < log2_n; ++lvl) {
        const std::size_t step = std::size_t{1} << lvl;
        const std::size_t parent_off = step << 1u;
        if ((leaf_idx & step) == 0u) {
            // Left child finished: stash partial sum in parent[0..step-1] and stop.
            for (std::size_t j = 0; j < step; ++j) {
                path.bit_tree[parent_off + j] = path.bit_tree[step + j];
            }
            break;
        }
        // Right child finished: combine stashed left child with right child and ascend.
        for (std::size_t j = 0; j < step; ++j) {
            const std::uint8_t u_left = path.bit_tree[parent_off + j];
            const std::uint8_t u_right = path.bit_tree[step + j];
            path.bit_tree[parent_off + j] = static_cast<std::uint8_t>((u_left ^ u_right) & 1u);
            path.bit_tree[parent_off + step + j] = u_right;
        }
    }
}

void copy_scl_path_active(SclPath& dst,
                          const SclPath& src,
                          std::size_t n_mother,
                          std::size_t leaf) noexcept {
    const std::size_t tree_end = n_mother << 1u;
    dst.metric = src.metric;
    std::copy_n(src.llr_tree.begin(), tree_end, dst.llr_tree.begin());
    std::copy_n(src.bit_tree.begin(), tree_end, dst.bit_tree.begin());
    std::copy_n(src.u_decisions.begin(), leaf, dst.u_decisions.begin());
}

void scl_advance_leaf(SclPingPong& pool,
                      std::size_t& active_bank,
                      std::size_t& active_cnt,
                      std::size_t n_mother,
                      std::size_t log2_n,
                      std::size_t leaf,
                      bool is_info_leaf) noexcept {
    auto& cur_paths = pool.banks[active_bank];
    for (std::size_t p = 0; p < active_cnt; ++p) {
        scl_compute_llr(cur_paths[p], log2_n, 0, leaf);
    }
    if (!is_info_leaf) {
        for (std::size_t p = 0; p < active_cnt; ++p) {
            cur_paths[p].metric += branch_penalty(cur_paths[p].llr_tree[1], 0u);
            scl_store_leaf_bit(cur_paths[p], log2_n, leaf, 0u);
        }
        return;
    }

    std::array<SclForkCandidate, kSclListSize * 2> cands{};
    std::size_t cand_cnt = 0;
    for (std::size_t p = 0; p < active_cnt; ++p) {
        const float l0 = cur_paths[p].llr_tree[1];
        for (std::uint8_t b = 0; b <= 1; ++b) {
            cands[cand_cnt++] = {cur_paths[p].metric + branch_penalty(l0, b), p, b};
        }
    }
    std::sort(cands.begin(), cands.begin() + static_cast<std::ptrdiff_t>(cand_cnt),
              [](const SclForkCandidate& a, const SclForkCandidate& b) {
                  return a.metric < b.metric;
              });

    const std::size_t next_bank = active_bank ^ 1u;
    const std::size_t next_cnt = std::min(cand_cnt, kSclListSize);
    auto& next_paths = pool.banks[next_bank];
    for (std::size_t i = 0; i < next_cnt; ++i) {
        copy_scl_path_active(next_paths[i], cur_paths[cands[i].parent_idx], n_mother, leaf);
        next_paths[i].metric = cands[i].metric;
        scl_store_leaf_bit(next_paths[i], log2_n, leaf, cands[i].bit);
    }
    active_bank = next_bank;
    active_cnt = next_cnt;
}

void init_polar_root_path(SclPath& root,
                          std::span<const float> coded_llrs,
                          std::size_t n_mother,
                          float max_abs_llr) noexcept {
    root.metric = 0.0;
    std::fill_n(root.llr_tree.begin(), n_mother << 1u, 0.0f);
    std::fill_n(root.bit_tree.begin(), n_mother << 1u, std::uint8_t{0});
    std::fill_n(root.u_decisions.begin(), n_mother, std::uint8_t{0});

    float* ch_llrs = root.llr_tree.data() + n_mother;
    for (std::size_t i = 0; i < coded_llrs.size(); ++i) {
        ch_llrs[i % n_mother] += coded_llrs[i];
    }
    if (coded_llrs.size() < n_mother) {
        // Shortened positions [e_len, n_mother) carry deterministic zero coded bits (+infinity LLR),
        // so f_min_sum(L_j, +known_zero) == L_j preserves full sub-channel polarization.
        const float known_zero_llr = std::min(1e20f, std::max(1e4f, 8.0f * max_abs_llr));
        for (std::size_t i = coded_llrs.size(); i < n_mother; ++i) {
            ch_llrs[i] = known_zero_llr;
        }
    }
}

[[nodiscard]] NrPolarDecodeOutput select_polar_crc_output(
    const std::array<SclPath, kSclListSize>& paths,
    std::size_t active_cnt,
    std::span<const std::size_t> info_positions,
    std::size_t payload_bits_len,
    threegpp::CrcType crc_type,
    std::uint32_t rnti_mask) {
    const std::size_t k_tot = info_positions.size();
    std::array<std::uint8_t, 512> cand_bits{};
    for (std::size_t p = 0; p < active_cnt; ++p) {
        for (std::size_t i = 0; i < k_tot; ++i) {
            cand_bits[i] = paths[p].u_decisions[info_positions[i]];
        }
        if (threegpp::verify_crc_bits(std::span<const std::uint8_t>(cand_bits.data(), k_tot),
                                      crc_type, rnti_mask)) {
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
        fail.payload_bits[i] = paths[0].u_decisions[info_positions[i]];
    }
    return fail;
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
    const auto info_positions = select_polar_info_positions(n_mother, k_tot, out_coded_bits);

    std::array<std::uint8_t, kMaxPolarMotherN> u{};
    for (std::size_t i = 0; i < k_tot; ++i) u[info_positions[i]] = info_crc[i] & 1u;
    polar_butterfly_inplace(std::span<std::uint8_t>(u.data(), n_mother));

    std::vector<std::uint8_t> out(out_coded_bits);
    for (std::size_t i = 0; i < out_coded_bits; ++i) out[i] = u[i % n_mother];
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
    const std::size_t log2_n = static_cast<std::size_t>(std::countr_zero(n_mother));
    const auto info_positions = select_polar_info_positions(n_mother, k_tot, e_len);
    std::array<std::uint8_t, kMaxPolarMotherN> is_info{};
    for (std::size_t pos : info_positions) is_info[pos] = 1u;

    auto pool = std::make_unique<SclPingPong>();
    std::size_t active_bank = 0;
    std::size_t active_cnt = 1;
    init_polar_root_path(pool->banks[0][0], coded_llrs, n_mother, max_abs_llr);
    for (std::size_t leaf = 0; leaf < n_mother; ++leaf) {
        scl_advance_leaf(*pool, active_bank, active_cnt, n_mother, log2_n, leaf,
                         is_info[leaf] != 0u);
    }
    return select_polar_crc_output(pool->banks[active_bank], active_cnt, info_positions,
                                   payload_bits_len, crc_type, rnti_mask);
}

} // namespace astrolabe::standards::nr
