#include "nr_internal.hpp"

#include "nr_polar_tables.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

namespace astrolabe::standards::nr {

namespace {

constexpr std::size_t kMaxPolarMotherN = 1024;
constexpr std::size_t kSclListSize = 8;

enum class PolarLeaf : std::uint8_t { Frozen = 0, ParityCheck = 1, Info = 2 };

struct PolarChannelPlan {
    std::size_t n_mother{32};
    std::vector<std::size_t> info_positions;
    std::array<PolarLeaf, kMaxPolarMotherN> leaf_types{};
};

[[nodiscard]] constexpr std::size_t polar_subblock_j(std::size_t n, std::size_t n_mother) noexcept {
    const std::size_t blk = n_mother / 32u;
    return polar_tables::kPolarSubBlockPerm[(32u * n) / n_mother] * blk + (n % blk);
}

// 3GPP TS 38.212 §5.3.1.2 Table 5.3.1.2-1 Polar reliability ordering Q_0^{N-1}.
[[nodiscard]] std::array<std::size_t, kMaxPolarMotherN> build_polar_reliability_order(
    std::size_t n_mother) noexcept {
    std::array<std::size_t, kMaxPolarMotherN> order{};
    std::size_t out_i = 0;
    for (std::uint16_t q : polar_tables::kPolarQ1024) {
        if (q < n_mother) order[out_i++] = q;
    }
    return order;
}

// 3GPP TS 38.212 §5.3.1.1 Table 5.3.1.1-1 Downlink input bit interleaver Pi(k), K <= 164.
[[nodiscard]] std::vector<std::size_t> build_dl_input_il_perm(std::size_t k_info) {
    std::vector<std::size_t> pi;
    pi.reserve(k_info);
    const std::size_t thresh = polar_tables::kPolarPilMax164.size() - k_info;
    for (std::uint8_t p : polar_tables::kPolarPilMax164) {
        if (p >= thresh) pi.push_back(static_cast<std::size_t>(p) - thresh);
    }
    return pi;
}

// 3GPP TS 38.212 §5.3.1 mother code length N = 2^n selection (n_max = 9 for DL, 10 for UL).
[[nodiscard]] std::size_t select_polar_mother_n(std::size_t k_crc,
                                                std::size_t k_tot,
                                                std::size_t e_out,
                                                bool is_downlink) noexcept {
    const std::size_t n_max = is_downlink ? 9u : 10u;
    const std::size_t ceil_pow2_e = std::bit_ceil(std::max<std::size_t>(32, e_out));
    const std::size_t ceil_log2_e = static_cast<std::size_t>(std::countr_zero(ceil_pow2_e));
    const std::size_t half_pow = std::size_t{1} << (ceil_log2_e - 1u);
    const std::size_t n1 =
        (8u * e_out <= 9u * half_pow && 16u * k_crc < 9u * e_out) ? (ceil_log2_e - 1u)
                                                                  : ceil_log2_e;
    const std::size_t n2 = static_cast<std::size_t>(
        std::countr_zero(std::bit_ceil(std::max<std::size_t>(32, 8u * k_crc))));
    const std::size_t n = std::max<std::size_t>(5u, std::min({n1, n2, n_max}));
    return std::max(std::size_t{1} << n, std::bit_ceil(k_tot));
}

void mark_polar_rate_frozen(std::size_t n_mother,
                            std::size_t k_crc,
                            std::size_t k_tot,
                            std::size_t e_len,
                            std::array<std::uint8_t, kMaxPolarMotherN>& rate_frozen) noexcept {
    if (e_len >= n_mother) return;
    if (16u * k_crc > 7u * e_len) {
        for (std::size_t n = e_len; n < n_mother; ++n) {
            rate_frozen[polar_subblock_j(n, n_mother)] = 1u;
        }
        return;
    }
    for (std::size_t n = 0; n < n_mother - e_len; ++n) {
        rate_frozen[polar_subblock_j(n, n_mother)] = 1u;
    }
    const std::size_t extra = (4u * e_len >= 3u * n_mother)
                                  ? ((3u * n_mother - 2u * e_len + 3u) / 4u)
                                  : ((9u * n_mother - 4u * e_len + 15u) / 16u);
    std::size_t unfrozen_cnt = 0;
    for (std::size_t i = 0; i < n_mother; ++i) unfrozen_cnt += (rate_frozen[i] == 0u);
    for (std::size_t i = 0; i < extra && i < n_mother && unfrozen_cnt > k_tot; ++i) {
        if (rate_frozen[i] == 0u) {
            rate_frozen[i] = 1u;
            --unfrozen_cnt;
        }
    }
}

// 3GPP TS 38.212 §5.3.1.2 / §5.4.1.1-2 sub-channel allocation for Q_I^N and Q_PC^N.
[[nodiscard]] PolarChannelPlan build_polar_channel_plan(std::size_t k_crc,
                                                        std::size_t n_pc,
                                                        std::size_t e_len,
                                                        bool is_downlink) {
    const std::size_t k_tot = k_crc + n_pc;
    PolarChannelPlan plan;
    plan.n_mother = select_polar_mother_n(k_crc, k_tot, e_len, is_downlink);
    std::array<std::uint8_t, kMaxPolarMotherN> rate_frozen{};
    mark_polar_rate_frozen(plan.n_mother, k_crc, k_tot, e_len, rate_frozen);

    const auto rel = build_polar_reliability_order(plan.n_mother);
    std::vector<std::size_t> unfrozen_asc;
    unfrozen_asc.reserve(k_tot);
    for (std::size_t i = plan.n_mother; i > 0 && unfrozen_asc.size() < k_tot; --i) {
        const std::size_t pos = rel[i - 1];
        if (rate_frozen[pos] == 0u) unfrozen_asc.push_back(pos);
    }
    std::reverse(unfrozen_asc.begin(), unfrozen_asc.end());

    for (std::size_t pos : unfrozen_asc) plan.leaf_types[pos] = PolarLeaf::Info;
    if (n_pc == 3u && unfrozen_asc.size() >= 3u) {
        // 3GPP TS 38.212 §6.3.1.2.1: n_PC^wm = 1 iff E - K + 1 > 192 (K = A + L = k_crc).
        const std::size_t n_pc_wm = (e_len + 1u > k_crc + 192u) ? 1u : 0u;
        plan.leaf_types[unfrozen_asc[0]] = PolarLeaf::ParityCheck;
        plan.leaf_types[unfrozen_asc[1]] = PolarLeaf::ParityCheck;
        std::size_t third_idx = 2u;
        if (n_pc_wm == 1u) {
            int best_wt = 64;
            for (std::size_t idx = 2u; idx < unfrozen_asc.size(); ++idx) {
                const int wt = std::popcount(unfrozen_asc[idx]);
                if (wt <= best_wt) {
                    best_wt = wt;
                    third_idx = idx;
                }
            }
        }
        plan.leaf_types[unfrozen_asc[third_idx]] = PolarLeaf::ParityCheck;
    }

    plan.info_positions.reserve(k_crc);
    for (std::size_t n = 0; n < plan.n_mother; ++n) {
        if (plan.leaf_types[n] == PolarLeaf::Info) plan.info_positions.push_back(n);
    }
    return plan;
}

[[nodiscard]] constexpr std::size_t polar_ul_pc_bits(std::size_t payload_len,
                                                     threegpp::CrcType crc_type,
                                                     bool is_downlink) noexcept {
    return (!is_downlink && crc_type == threegpp::CrcType::Crc6 && payload_len >= 12 &&
            payload_len <= 19)
               ? 3u
               : 0u;
}

// 3GPP TS 38.212 §5.4.1.3 triangular coded-bit interleaver (I_BIL = 1 for UL).
[[nodiscard]] std::vector<std::size_t> build_polar_bil_map(std::size_t e_len) {
    std::size_t t = 1;
    while ((t * (t + 1)) / 2 < e_len) ++t;
    std::vector<int> tri(t * t, -1);
    std::size_t k = 0;
    for (std::size_t i = 0; i < t && k < e_len; ++i) {
        for (std::size_t j = 0; j < t - i && k < e_len; ++j) {
            tri[i * t + j] = static_cast<int>(k++);
        }
    }
    std::vector<std::size_t> perm;
    perm.reserve(e_len);
    for (std::size_t j = 0; j < t; ++j) {
        for (std::size_t i = 0; i < t - j; ++i) {
            if (tri[i * t + j] >= 0) perm.push_back(static_cast<std::size_t>(tri[i * t + j]));
        }
    }
    return perm;
}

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
    std::array<float, 2048> llr_tree{};
    std::array<std::uint8_t, 2048> bit_tree{};
    std::array<std::uint8_t, 1024> u_decisions{};
    std::array<std::uint8_t, 5> pc_reg{};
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
    return (((a < 0.0f) != (b < 0.0f)) ? -1.0f : 1.0f) * std::min(std::abs(a), std::abs(b));
}

[[nodiscard]] float g_combine(float a, float b, std::uint8_t u_left) noexcept {
    return (u_left != 0u) ? (b - a) : (b + a);
}

[[nodiscard]] double branch_penalty(float llr, std::uint8_t bit) noexcept {
    return ((bit == 0u && llr < 0.0f) || (bit == 1u && llr > 0.0f))
               ? static_cast<double>(std::abs(llr))
               : 0.0;
}

void scl_compute_llr(SclPath& path, std::size_t log2_n, std::size_t level,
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

void scl_store_leaf_bit(SclPath& path, std::size_t log2_n, std::size_t leaf_idx,
                        std::uint8_t bit) noexcept {
    path.u_decisions[leaf_idx] = bit;
    path.bit_tree[1] = bit;
    for (std::size_t lvl = 0; lvl < log2_n; ++lvl) {
        const std::size_t step = std::size_t{1} << lvl;
        const std::size_t parent_off = step << 1u;
        if ((leaf_idx & step) == 0u) {
            for (std::size_t j = 0; j < step; ++j) {
                path.bit_tree[parent_off + j] = path.bit_tree[step + j];
            }
            break;
        }
        for (std::size_t j = 0; j < step; ++j) {
            const std::uint8_t u_left = path.bit_tree[parent_off + j];
            const std::uint8_t u_right = path.bit_tree[step + j];
            path.bit_tree[parent_off + j] = static_cast<std::uint8_t>((u_left ^ u_right) & 1u);
            path.bit_tree[parent_off + step + j] = u_right;
        }
    }
}

void copy_scl_path_active(SclPath& dst, const SclPath& src, std::size_t n_mother,
                          std::size_t leaf) noexcept {
    const std::size_t tree_end = n_mother << 1u;
    dst.metric = src.metric;
    std::copy_n(src.llr_tree.begin(), tree_end, dst.llr_tree.begin());
    std::copy_n(src.bit_tree.begin(), tree_end, dst.bit_tree.begin());
    std::copy_n(src.u_decisions.begin(), leaf, dst.u_decisions.begin());
    dst.pc_reg = src.pc_reg;
}

void scl_advance_leaf(SclPingPong& pool,
                      std::size_t& active_bank,
                      std::size_t& active_cnt,
                      std::size_t n_mother,
                      std::size_t log2_n,
                      std::size_t leaf,
                      PolarLeaf leaf_type) noexcept {
    auto& cur_paths = pool.banks[active_bank];
    for (std::size_t p = 0; p < active_cnt; ++p) {
        scl_compute_llr(cur_paths[p], log2_n, 0, leaf);
    }
    if (leaf_type != PolarLeaf::Info) {
        for (std::size_t p = 0; p < active_cnt; ++p) {
            const std::uint8_t fixed_b =
                (leaf_type == PolarLeaf::ParityCheck) ? cur_paths[p].pc_reg[leaf % 5u] : 0u;
            cur_paths[p].metric += branch_penalty(cur_paths[p].llr_tree[1], fixed_b);
            scl_store_leaf_bit(cur_paths[p], log2_n, leaf, fixed_b);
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
        next_paths[i].pc_reg[leaf % 5u] ^= cands[i].bit;
        scl_store_leaf_bit(next_paths[i], log2_n, leaf, cands[i].bit);
    }
    active_bank = next_bank;
    active_cnt = next_cnt;
}

void init_polar_root_path(SclPath& root, std::span<const float> rm_llrs, std::size_t k_crc,
                          std::size_t n_mother, float max_abs_llr) noexcept {
    root.metric = 0.0;
    std::fill_n(root.llr_tree.begin(), n_mother << 1u, 0.0f);
    std::fill_n(root.bit_tree.begin(), n_mother << 1u, std::uint8_t{0});
    std::fill_n(root.u_decisions.begin(), n_mother, std::uint8_t{0});
    root.pc_reg = {};

    std::array<float, kMaxPolarMotherN> y_llrs{};
    const std::size_t e_len = rm_llrs.size();
    if (e_len >= n_mother) {
        for (std::size_t k = 0; k < e_len; ++k) {
            y_llrs[k % n_mother] = std::clamp(y_llrs[k % n_mother] + rm_llrs[k], -1e6f, 1e6f);
        }
    } else if (16u * k_crc > 7u * e_len) {
        const float known_zero_llr = std::min(1e20f, std::max(1e4f, 8.0f * max_abs_llr));
        for (std::size_t k = 0; k < e_len; ++k) y_llrs[k] = rm_llrs[k];
        for (std::size_t k = e_len; k < n_mother; ++k) y_llrs[k] = known_zero_llr;
    } else {
        const std::size_t punc = n_mother - e_len;
        for (std::size_t k = 0; k < e_len; ++k) y_llrs[punc + k] = rm_llrs[k];
    }
    float* ch_llrs = root.llr_tree.data() + n_mother;
    for (std::size_t n = 0; n < n_mother; ++n) ch_llrs[polar_subblock_j(n, n_mother)] = y_llrs[n];
}

[[nodiscard]] bool verify_polar_crc(std::span<const std::uint8_t> bits, threegpp::CrcType crc_type,
                                    std::uint32_t rnti_mask, bool crc_ones_init) {
    if (!crc_ones_init) return threegpp::verify_crc_bits(bits, crc_type, rnti_mask);
    std::vector<std::uint8_t> pref(threegpp::crc_bit_width(crc_type), 1u);
    pref.insert(pref.end(), bits.begin(), bits.end());
    return threegpp::verify_crc_bits(pref, crc_type, rnti_mask);
}

[[nodiscard]] NrPolarDecodeOutput select_polar_crc_output(
    const std::array<SclPath, kSclListSize>& paths, std::size_t active_cnt,
    std::span<const std::size_t> info_positions, std::size_t payload_bits_len,
    threegpp::CrcType crc_type, std::uint32_t rnti_mask, bool is_downlink, bool crc_ones_init) {
    const std::size_t k_crc = info_positions.size();
    const bool use_il = is_downlink && k_crc <= polar_tables::kPolarPilMax164.size();
    const auto il_perm = use_il ? build_dl_input_il_perm(k_crc) : std::vector<std::size_t>{};

    std::array<std::uint8_t, 512> cand_bits{};
    auto extract_path = [&](std::size_t p) {
        for (std::size_t i = 0; i < k_crc; ++i) {
            cand_bits[use_il ? il_perm[i] : i] = paths[p].u_decisions[info_positions[i]];
        }
    };
    for (std::size_t p = 0; p < active_cnt; ++p) {
        extract_path(p);
        if (verify_polar_crc(std::span<const std::uint8_t>(cand_bits.data(), k_crc), crc_type,
                             rnti_mask, crc_ones_init)) {
            return NrPolarDecodeOutput{
                {cand_bits.begin(), cand_bits.begin() + static_cast<std::ptrdiff_t>(payload_bits_len)},
                true};
        }
    }
    extract_path(0);
    return NrPolarDecodeOutput{
        {cand_bits.begin(), cand_bits.begin() + static_cast<std::ptrdiff_t>(payload_bits_len)},
        false};
}

} // namespace

Result<std::vector<std::uint8_t>> nr_polar_encode_with_crc(
    std::span<const std::uint8_t> payload_bits, threegpp::CrcType crc_type,
    std::size_t out_coded_bits, std::uint32_t rnti_mask, bool is_downlink, bool crc_ones_init) {
    if (payload_bits.empty() || payload_bits.size() > 480 || out_coded_bits == 0) {
        return make_error(ErrorCode::InvalidArgument, "Invalid payload/output size for NR Polar");
    }
    std::vector<std::uint8_t> raw_crc;
    if (crc_ones_init) {
        std::vector<std::uint8_t> pref(threegpp::crc_bit_width(crc_type), 1u);
        pref.insert(pref.end(), payload_bits.begin(), payload_bits.end());
        const auto parity = threegpp::compute_crc_bits(pref, crc_type, rnti_mask);
        raw_crc.assign(payload_bits.begin(), payload_bits.end());
        raw_crc.insert(raw_crc.end(), parity.begin(), parity.end());
    } else {
        raw_crc = threegpp::append_crc_bits(payload_bits, crc_type, rnti_mask);
    }
    const std::size_t k_crc = raw_crc.size();
    const std::size_t n_pc = polar_ul_pc_bits(payload_bits.size(), crc_type, is_downlink);
    const std::size_t k_tot = k_crc + n_pc;
    if (k_tot > out_coded_bits || k_tot > 512) {
        return make_error(ErrorCode::InvalidArgument,
                          "NR Polar code rate exceeds 1.0 or max Polar info block size");
    }

    std::vector<std::uint8_t> info_crc = raw_crc;
    if (is_downlink && k_crc <= polar_tables::kPolarPilMax164.size()) {
        const auto pi = build_dl_input_il_perm(k_crc);
        for (std::size_t m = 0; m < k_crc; ++m) info_crc[m] = raw_crc[pi[m]];
    }
    const auto plan = build_polar_channel_plan(k_crc, n_pc, out_coded_bits, is_downlink);

    std::array<std::uint8_t, kMaxPolarMotherN> u{};
    std::array<std::uint8_t, 5> pc_reg{};
    std::size_t k_idx = 0;
    for (std::size_t n = 0; n < plan.n_mother; ++n) {
        if (plan.leaf_types[n] == PolarLeaf::ParityCheck) {
            u[n] = pc_reg[n % 5u];
        } else if (plan.leaf_types[n] == PolarLeaf::Info) {
            const std::uint8_t b = info_crc[k_idx++] & 1u;
            u[n] = b;
            pc_reg[n % 5u] ^= b;
        }
    }
    polar_butterfly_inplace(std::span<std::uint8_t>(u.data(), plan.n_mother));

    std::array<std::uint8_t, kMaxPolarMotherN> y{};
    for (std::size_t n = 0; n < plan.n_mother; ++n) y[n] = u[polar_subblock_j(n, plan.n_mother)];

    std::vector<std::uint8_t> e_bits(out_coded_bits);
    if (out_coded_bits >= plan.n_mother || 16u * k_crc > 7u * out_coded_bits) {
        for (std::size_t k = 0; k < out_coded_bits; ++k) e_bits[k] = y[k % plan.n_mother];
    } else {
        const std::size_t punc = plan.n_mother - out_coded_bits;
        for (std::size_t k = 0; k < out_coded_bits; ++k) e_bits[k] = y[punc + k];
    }
    if (is_downlink) return e_bits;

    const auto bil = build_polar_bil_map(out_coded_bits);
    std::vector<std::uint8_t> out(out_coded_bits);
    for (std::size_t m = 0; m < out_coded_bits; ++m) out[m] = e_bits[bil[m]];
    return out;
}

Result<NrPolarDecodeOutput> nr_polar_decode_with_crc(
    std::span<const float> coded_llrs, std::size_t payload_bits_len, threegpp::CrcType crc_type,
    std::uint32_t rnti_mask, bool is_downlink, bool crc_ones_init) {
    if (payload_bits_len == 0 || payload_bits_len > 480 || coded_llrs.empty()) {
        return make_error(ErrorCode::InvalidArgument, "Invalid input for NR Polar CA-SCL decoder");
    }
    const std::size_t k_crc = payload_bits_len + threegpp::crc_bit_width(crc_type);
    const std::size_t n_pc = polar_ul_pc_bits(payload_bits_len, crc_type, is_downlink);
    const std::size_t k_tot = k_crc + n_pc;
    const std::size_t e_len = coded_llrs.size();
    if (k_tot > e_len || k_tot > 512) {
        return make_error(ErrorCode::InvalidArgument,
                          "NR Polar CA-SCL code rate exceeds 1.0 or max Polar info block size");
    }
    float max_abs_llr = 1.0f;
    std::vector<float> rm_buf(e_len, 0.0f);
    for (std::size_t i = 0; i < e_len; ++i) {
        if (!std::isfinite(coded_llrs[i])) {
            return make_error(ErrorCode::InvalidArgument, "Non-finite LLR in NR Polar decoder");
        }
        const float clamped = std::clamp(coded_llrs[i], -1e4f, 1e4f);
        rm_buf[i] = clamped;
        max_abs_llr = std::max(max_abs_llr, std::abs(clamped));
    }
    if (!is_downlink) {
        const auto bil = build_polar_bil_map(e_len);
        std::vector<float> deint_buf(e_len, 0.0f);
        for (std::size_t m = 0; m < e_len; ++m) deint_buf[bil[m]] = rm_buf[m];
        rm_buf = std::move(deint_buf);
    }
    const std::span<const float> rm_llrs = rm_buf;

    const auto plan = build_polar_channel_plan(k_crc, n_pc, e_len, is_downlink);
    const std::size_t log2_n = static_cast<std::size_t>(std::countr_zero(plan.n_mother));
    auto pool = std::make_unique<SclPingPong>();
    std::size_t active_bank = 0, active_cnt = 1;
    init_polar_root_path(pool->banks[0][0], rm_llrs, k_crc, plan.n_mother, max_abs_llr);
    for (std::size_t leaf = 0; leaf < plan.n_mother; ++leaf) {
        scl_advance_leaf(*pool, active_bank, active_cnt, plan.n_mother, log2_n, leaf,
                         plan.leaf_types[leaf]);
    }
    return select_polar_crc_output(pool->banks[active_bank], active_cnt, plan.info_positions,
                                   payload_bits_len, crc_type, rnti_mask, is_downlink,
                                   crc_ones_init);
}

} // namespace astrolabe::standards::nr
