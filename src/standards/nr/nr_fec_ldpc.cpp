#include "nr_internal.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

namespace astrolabe::standards::nr {

namespace {

constexpr std::size_t kMaxCheckDegree = 32;
constexpr std::size_t kMaxLiftingZc = 384;

// Complete 51-entry 3GPP TS 38.212 Table 5.3.2-1 lifting size set Z_c = a * 2^j.
constexpr std::array<std::size_t, 51> kLiftingSizes{{
    2,   3,   4,   5,   6,   7,   8,   9,   10,  11,  12,  13,  14,  15,  16,  18,  20,
    22,  24,  26,  28,  30,  32,  36,  40,  44,  48,  52,  56,  60,  64,  72,  80,  88,
    96,  104, 112, 120, 128, 144, 160, 176, 192, 208, 224, 240, 256, 288, 320, 352, 384,
}};

[[nodiscard]] bool should_use_ldpc_bg2(std::size_t payload_bits, double code_rate) noexcept {
    // 3GPP TS 38.212 §6.2.2 / §7.2.2 BG2 selection rule.
    return payload_bits <= 292 || (payload_bits <= 3824 && code_rate <= 0.67) || code_rate <= 0.25;
}

[[nodiscard]] const NrBaseGraphView& select_base_graph_for_zc(bool use_bg2,
                                                              std::size_t zc) noexcept {
    const std::size_t i_ls = lookup_nr_ldpc_ils(zc);
    return use_bg2 ? get_nr_ldpc_bg2(i_ls) : get_nr_ldpc_bg1(i_ls);
}

[[nodiscard]] std::size_t effective_kb_for_zc(bool use_bg2,
                                              std::size_t tb_plus_crc_bits) noexcept {
    if (!use_bg2) return 22;
    // 3GPP TS 38.212 §5.2.2 BG2 K_b in {6, 8, 9, 10}.
    if (tb_plus_crc_bits > 640) return 10;
    if (tb_plus_crc_bits > 560) return 9;
    return (tb_plus_crc_bits > 192) ? 8 : 6;
}

[[nodiscard]] threegpp::CrcType select_tb_crc(std::size_t payload_bits) noexcept {
    return (payload_bits > 3824) ? threegpp::CrcType::Crc24A : threegpp::CrcType::Crc16;
}

[[nodiscard]] std::size_t select_lifting_zc(std::size_t k_bits, std::size_t kb_eff) noexcept {
    for (std::size_t zc : kLiftingSizes) {
        if (kb_eff * zc >= k_bits) return zc;
    }
    return kLiftingSizes.back();
}

// 3GPP TS 38.212 Table 5.4.2.1-2 Redundancy Version circular-buffer start offset k_0.
[[nodiscard]] std::size_t compute_ldpc_rv_k0(const NrBaseGraphView& bg,
                                             std::size_t zc,
                                             std::size_t rv_idx) noexcept {
    constexpr std::array<std::size_t, 4> kBg1Num{{0, 17, 33, 56}};
    constexpr std::array<std::size_t, 4> kBg2Num{{0, 13, 25, 43}};
    const std::size_t n_cb_cols = bg.nb - 2;
    const std::size_t rv = rv_idx & 3u;
    const std::size_t col_off =
        (bg.kb == 22) ? ((kBg1Num[rv] * n_cb_cols) / 66u) : ((kBg2Num[rv] * n_cb_cols) / 50u);
    return col_off * zc;
}

// 3GPP TS 38.212 §5.4.2.2 (E / Q_m) x Q_m bit interleaver and deinterleaver.
void interleave_ldpc_qm(std::span<const std::uint8_t> src,
                        std::size_t qm,
                        std::span<std::uint8_t> dst) noexcept {
    const std::size_t e = src.size();
    if (qm <= 1 || (e % qm) != 0) {
        std::copy(src.begin(), src.end(), dst.begin());
        return;
    }
    const std::size_t rows = e / qm;
    for (std::size_t j = 0; j < rows; ++j) {
        for (std::size_t i = 0; i < qm; ++i) dst[i + j * qm] = src[i * rows + j];
    }
}

void deinterleave_ldpc_qm(std::span<const float> src,
                          std::size_t qm,
                          std::vector<float>& dst) {
    const std::size_t e = src.size();
    dst.resize(e);
    if (qm <= 1 || (e % qm) != 0) {
        std::copy(src.begin(), src.end(), dst.begin());
        return;
    }
    const std::size_t rows = e / qm;
    for (std::size_t j = 0; j < rows; ++j) {
        for (std::size_t i = 0; i < qm; ++i) dst[i * rows + j] = src[i + j * qm];
    }
}

void xor_shifted_block(std::span<std::uint8_t> dst,
                       std::span<const std::uint8_t> src,
                       std::size_t shift,
                       std::size_t zc) noexcept {
    const std::size_t s = shift % zc;
    for (std::size_t j = 0; j < zc; ++j) {
        dst[j] ^= src[(j + s) % zc];
    }
}

[[nodiscard]] std::vector<std::uint8_t> encode_qc_ldpc_codeword(
    const NrBaseGraphView& bg,
    std::size_t zc,
    std::span<const std::uint8_t> sys_padded) {
    std::vector<std::uint8_t> cw(bg.nb * zc, 0u);
    std::copy(sys_padded.begin(), sys_padded.end(), cw.begin());
    auto col_span = [&](std::size_t c) -> std::span<std::uint8_t> {
        return std::span<std::uint8_t>(cw.data() + c * zc, zc);
    };

    std::array<std::array<std::uint8_t, kMaxLiftingZc>, 4> synd{};
    std::array<int, 4> p0_shift{-1, -1, -1, -1};
    int odd_p0_shift = 0;
    for (std::size_t r = 0; r < 4; ++r) {
        const auto synd_r = std::span<std::uint8_t>(synd[r].data(), zc);
        for (const auto& e : bg.rows[r]) {
            if (e.col < bg.kb) {
                xor_shifted_block(synd_r, col_span(e.col), e.base_shift % zc, zc);
            } else if (e.col == bg.kb) {
                p0_shift[r] = static_cast<int>(e.base_shift % zc);
                odd_p0_shift ^= p0_shift[r];
            }
        }
    }

    auto p0 = col_span(bg.kb + 0);
    auto p1 = col_span(bg.kb + 1);
    auto p2 = col_span(bg.kb + 2);
    auto p3 = col_span(bg.kb + 3);
    const auto u_shift = static_cast<std::size_t>(odd_p0_shift) % zc;
    for (std::size_t j = 0; j < zc; ++j) {
        p0[(j + u_shift) % zc] =
            static_cast<std::uint8_t>(synd[0][j] ^ synd[1][j] ^ synd[2][j] ^ synd[3][j]);
    }
    for (std::size_t r = 0; r < 4; ++r) {
        if (p0_shift[r] >= 0) {
            xor_shifted_block(std::span<std::uint8_t>(synd[r].data(), zc), p0,
                              static_cast<std::size_t>(p0_shift[r]), zc);
        }
    }
    for (std::size_t j = 0; j < zc; ++j) {
        p1[j] = synd[0][j];
        p3[j] = synd[3][j];
        p2[j] = static_cast<std::uint8_t>(synd[2][j] ^ p3[j]);
    }
    for (std::size_t r = 4; r < bg.mb; ++r) {
        auto pr = col_span(bg.kb + r);
        for (const auto& e : bg.rows[r]) {
            if (e.col < bg.kb + r) xor_shifted_block(pr, col_span(e.col), e.base_shift % zc, zc);
        }
    }
    return cw;
}

[[nodiscard]] bool check_ldpc_syndrome(const NrBaseGraphView& bg,
                                       std::size_t zc,
                                       std::span<const std::uint8_t> row_active,
                                       std::span<const float> app_llr) noexcept {
    for (std::size_t r = 0; r < bg.mb; ++r) {
        if (!row_active[r]) continue;
        for (std::size_t j = 0; j < zc; ++j) {
            std::uint8_t parity = 0u;
            for (const auto& e : bg.rows[r]) {
                const std::size_t idx = e.col * zc + ((j + (e.base_shift % zc)) % zc);
                if (app_llr[idx] < 0.0f) parity ^= 1u;
            }
            if (parity != 0u) return false;
        }
    }
    return true;
}

void update_ldpc_check_node(std::span<const NrQcShiftEdge> row,
                            std::size_t zc,
                            std::size_t j,
                            std::span<float> app_llr,
                            std::span<float> row_c2v,
                            std::array<float, kMaxCheckDegree>& v2c) noexcept {
    constexpr float kNormAlpha = 0.75f;
    const std::size_t deg = row.size();
    if (deg > v2c.size()) return;
    float min1 = std::numeric_limits<float>::infinity();
    float min2 = std::numeric_limits<float>::infinity();
    std::size_t min1_idx = 0;
    int total_sign = 1;

    for (std::size_t d = 0; d < deg; ++d) {
        const std::size_t var_idx = row[d].col * zc + ((j + (row[d].base_shift % zc)) % zc);
        const float msg = app_llr[var_idx] - row_c2v[d * zc + j];
        v2c[d] = msg;
        if (msg < 0.0f) total_sign = -total_sign;
        const float am = std::abs(msg);
        if (am < min1) {
            min2 = min1;
            min1 = am;
            min1_idx = d;
        } else if (am < min2) {
            min2 = am;
        }
    }
    for (std::size_t d = 0; d < deg; ++d) {
        const int edge_sign = (v2c[d] < 0.0f) ? -total_sign : total_sign;
        const float mag = (d == min1_idx) ? min2 : min1;
        const float new_c2v =
            std::clamp(static_cast<float>(edge_sign) * kNormAlpha * mag, -36.0f, 36.0f);
        row_c2v[d * zc + j] = new_c2v;
        const std::size_t var_idx = row[d].col * zc + ((j + (row[d].base_shift % zc)) % zc);
        app_llr[var_idx] = std::clamp(v2c[d] + new_c2v, -64.0f, 64.0f);
    }
}

void run_layered_min_sum_iteration(const NrBaseGraphView& bg,
                                   std::size_t zc,
                                   std::span<const std::uint8_t> row_active,
                                   std::span<float> app_llr,
                                   std::span<float> flat_c2v) noexcept {
    std::array<float, kMaxCheckDegree> v2c{};
    std::size_t row_off = 0;
    for (std::size_t r = 0; r < bg.mb; ++r) {
        const auto row = bg.rows[r];
        const std::size_t row_len = row.size() * zc;
        if (row_active[r]) {
            const auto row_c2v = flat_c2v.subspan(row_off, row_len);
            for (std::size_t j = 0; j < zc; ++j) {
                update_ldpc_check_node(row, zc, j, app_llr, row_c2v, v2c);
            }
        }
        row_off += row_len;
    }
}

[[nodiscard]] std::vector<float> build_initial_ldpc_app_llrs(
    const NrBaseGraphView& bg,
    std::size_t zc,
    std::size_t k_prime,
    std::span<const float> deint_llrs,
    std::size_t rv_idx,
    std::vector<std::uint8_t>& row_active_out) {
    const std::size_t k_full = bg.kb * zc;
    const std::size_t n_cb = (bg.nb - 2) * zc;
    const std::size_t filler_lo = (k_prime > 2 * zc) ? (k_prime - 2 * zc) : 0;
    const std::size_t filler_hi = k_full - 2 * zc;
    std::vector<float> w_llr(n_cb, 0.0f);
    std::vector<std::uint8_t> col_observed(bg.nb, 0u);
    std::size_t pos = compute_ldpc_rv_k0(bg, zc, rv_idx) % n_cb;
    std::size_t k = 0;
    while (k < deint_llrs.size()) {
        if (!(pos >= filler_lo && pos < filler_hi)) {
            const float v = std::clamp(deint_llrs[k++], -1e4f, 1e4f);
            w_llr[pos] = std::clamp(w_llr[pos] + v, -1e6f, 1e6f);
            col_observed[2u + (pos / zc)] = 1u;
        }
        pos = (pos + 1 == n_cb) ? 0 : (pos + 1);
    }

    row_active_out.assign(bg.mb, 1u);
    for (std::size_t r = 4; r < bg.mb; ++r) {
        row_active_out[r] = col_observed[bg.kb + r];
    }

    std::vector<float> app_llr(bg.nb * zc, 0.0f);
    for (std::size_t i = 2 * zc; i < bg.nb * zc; ++i) {
        app_llr[i] = (i >= k_prime && i < k_full)
                         ? 48.0f
                         : std::clamp(w_llr[i - 2 * zc], -48.0f, 48.0f);
    }
    return app_llr;
}

[[nodiscard]] std::vector<std::uint8_t> encode_single_ldpc_cb(
    bool use_bg2,
    std::size_t zc,
    std::span<const std::uint8_t> cb_bits,
    std::size_t e_r,
    std::size_t rv_idx,
    std::size_t qm) {
    const std::size_t k_prime = cb_bits.size();
    const auto& bg = select_base_graph_for_zc(use_bg2, zc);
    const std::size_t k_full = bg.kb * zc;
    std::vector<std::uint8_t> sys_padded(k_full, 0u);
    std::copy(cb_bits.begin(), cb_bits.end(), sys_padded.begin());
    const auto cw = encode_qc_ldpc_codeword(bg, zc, sys_padded);

    const std::size_t n_cb = (bg.nb - 2) * zc;
    const std::size_t filler_lo = (k_prime > 2 * zc) ? (k_prime - 2 * zc) : 0;
    const std::size_t filler_hi = k_full - 2 * zc;
    std::vector<std::uint8_t> rm_bits(e_r, 0u);
    std::size_t pos = compute_ldpc_rv_k0(bg, zc, rv_idx) % n_cb;
    std::size_t k = 0;
    while (k < e_r) {
        if (!(pos >= filler_lo && pos < filler_hi)) rm_bits[k++] = cw[2 * zc + pos];
        pos = (pos + 1 == n_cb) ? 0 : (pos + 1);
    }

    std::vector<std::uint8_t> out(e_r, 0u);
    interleave_ldpc_qm(rm_bits, qm, out);
    return out;
}

[[nodiscard]] bool decode_single_ldpc_cb(bool use_bg2,
                                         std::size_t zc,
                                         std::span<const float> cb_llrs,
                                         std::size_t k_prime,
                                         threegpp::CrcType cb_crc,
                                         std::size_t rv_idx,
                                         std::size_t max_iters,
                                         std::size_t qm,
                                         std::vector<std::uint8_t>& cand_out) {
    const auto& bg = select_base_graph_for_zc(use_bg2, zc);
    std::vector<float> deint;
    deinterleave_ldpc_qm(cb_llrs, qm, deint);
    std::vector<std::uint8_t> row_active;
    auto app_llr = build_initial_ldpc_app_llrs(bg, zc, k_prime, deint, rv_idx, row_active);

    std::size_t total_edges = 0;
    for (std::size_t r = 0; r < bg.mb; ++r) total_edges += bg.rows[r].size();
    std::vector<float> flat_c2v(total_edges * zc, 0.0f);
    cand_out.assign(k_prime, 0u);
    const std::size_t iters = std::clamp<std::size_t>(max_iters, 1, 20);
    for (std::size_t it = 0; it < iters; ++it) {
        run_layered_min_sum_iteration(bg, zc, row_active, app_llr, flat_c2v);
        for (std::size_t i = 0; i < k_prime; ++i) cand_out[i] = (app_llr[i] < 0.0f) ? 1u : 0u;
        if (check_ldpc_syndrome(bg, zc, row_active, app_llr) &&
            threegpp::verify_crc_bits(cand_out, cb_crc)) {
            return true;
        }
    }
    return false;
}

[[nodiscard]] std::size_t compute_cb_rate_match_len(std::size_t total_e,
                                                    std::size_t num_cbs,
                                                    std::size_t r,
                                                    std::size_t qm) noexcept {
    if (num_cbs <= 1) return total_e;
    const std::size_t qm_eff = std::max<std::size_t>(1, qm);
    const std::size_t total_syms = total_e / qm_eff;
    if (total_syms >= num_cbs && (total_e % qm_eff) == 0) {
        const std::size_t base_s = total_syms / num_cbs;
        const std::size_t rem_s = total_syms % num_cbs;
        return ((r + rem_s >= num_cbs) ? (base_s + 1) : base_s) * qm_eff;
    }
    const std::size_t base_b = total_e / num_cbs;
    const std::size_t rem_b = total_e % num_cbs;
    return (r + rem_b >= num_cbs) ? (base_b + 1) : base_b;
}

} // namespace

Result<std::vector<std::uint8_t>> nr_ldpc_encode_tb(std::span<const std::uint8_t> payload_bits,
                                                    std::size_t out_coded_bits,
                                                    double target_code_rate,
                                                    std::size_t rv_idx,
                                                    std::size_t qm) {
    if (payload_bits.empty() || payload_bits.size() > 131072 || out_coded_bits == 0) {
        return make_error(ErrorCode::InvalidArgument, "Invalid payload/output size for NR LDPC");
    }
    const auto tb_crc = select_tb_crc(payload_bits.size());
    const auto tb_with_crc = threegpp::append_crc_bits(payload_bits, tb_crc);
    const bool use_bg2 = should_use_ldpc_bg2(payload_bits.size(), target_code_rate);
    const std::size_t k_cb_max = use_bg2 ? 3840u : 8448u;
    if (tb_with_crc.size() <= k_cb_max) {
        if (tb_with_crc.size() > out_coded_bits) {
            return make_error(ErrorCode::InvalidArgument, "NR LDPC code rate exceeds 1.0");
        }
        const std::size_t zc =
            select_lifting_zc(tb_with_crc.size(), effective_kb_for_zc(use_bg2, tb_with_crc.size()));
        return encode_single_ldpc_cb(use_bg2, zc, tb_with_crc, out_coded_bits, rv_idx, qm);
    }

    // 3GPP TS 38.212 §5.2.2 multi-codeblock segmentation with shared Z_c and per-CB CRC-24B.
    const std::size_t b = tb_with_crc.size();
    const std::size_t num_cbs = (b + (k_cb_max - 24) - 1) / (k_cb_max - 24);
    if (out_coded_bits < num_cbs) {
        return make_error(ErrorCode::InvalidArgument, "NR LDPC output shorter than CB count");
    }
    const std::size_t k_prime_max = (b + num_cbs - 1u) / num_cbs + 24u;
    const std::size_t zc_common = select_lifting_zc(k_prime_max, effective_kb_for_zc(use_bg2, b));
    std::vector<std::uint8_t> out;
    out.reserve(out_coded_bits);
    std::size_t bit_off = 0;
    for (std::size_t r = 0; r < num_cbs; ++r) {
        const std::size_t seg_info = (b / num_cbs) + ((r < (b % num_cbs)) ? 1u : 0u);
        const auto cb_crc = threegpp::append_crc_bits(
            std::span<const std::uint8_t>(tb_with_crc.data() + bit_off, seg_info),
            threegpp::CrcType::Crc24B);
        bit_off += seg_info;
        const std::size_t e_r = compute_cb_rate_match_len(out_coded_bits, num_cbs, r, qm);
        if (cb_crc.size() > e_r) {
            return make_error(ErrorCode::InvalidArgument, "NR LDPC CB code rate exceeds 1.0");
        }
        const auto enc_cb = encode_single_ldpc_cb(use_bg2, zc_common, cb_crc, e_r, rv_idx, qm);
        out.insert(out.end(), enc_cb.begin(), enc_cb.end());
    }
    return out;
}

Result<NrLdpcDecodeOutput> nr_ldpc_decode_tb(std::span<const float> coded_llrs,
                                             std::size_t payload_bits_len,
                                             double target_code_rate,
                                             std::size_t rv_idx,
                                             std::size_t max_iters,
                                             std::size_t qm) {
    if (payload_bits_len == 0 || payload_bits_len > 131072 || coded_llrs.empty()) {
        return make_error(ErrorCode::InvalidArgument, "Invalid input for NR LDPC decoder");
    }
    for (float v : coded_llrs) {
        if (!std::isfinite(v)) {
            return make_error(ErrorCode::InvalidArgument, "Non-finite LLR in NR LDPC decoder");
        }
    }
    const auto tb_crc = select_tb_crc(payload_bits_len);
    const std::size_t b = payload_bits_len + threegpp::crc_bit_width(tb_crc);
    const bool use_bg2 = should_use_ldpc_bg2(payload_bits_len, target_code_rate);
    const std::size_t k_cb_max = use_bg2 ? 3840u : 8448u;

    NrLdpcDecodeOutput out;
    if (b <= k_cb_max) {
        if (b > coded_llrs.size()) {
            return make_error(ErrorCode::InvalidArgument, "NR LDPC code rate exceeds 1.0");
        }
        const std::size_t zc = select_lifting_zc(b, effective_kb_for_zc(use_bg2, b));
        std::vector<std::uint8_t> cand;
        out.crc_pass = decode_single_ldpc_cb(
            use_bg2, zc, coded_llrs, b, tb_crc, rv_idx, max_iters, qm, cand);
        out.payload_bits.assign(cand.begin(),
                                cand.begin() + static_cast<std::ptrdiff_t>(payload_bits_len));
        return out;
    }

    const std::size_t num_cbs = (b + (k_cb_max - 24) - 1) / (k_cb_max - 24);
    if (coded_llrs.size() < num_cbs) {
        return make_error(ErrorCode::InvalidArgument, "NR LDPC LLRs shorter than CB count");
    }
    const std::size_t k_prime_max = (b + num_cbs - 1u) / num_cbs + 24u;
    const std::size_t zc_common = select_lifting_zc(k_prime_max, effective_kb_for_zc(use_bg2, b));
    std::vector<std::uint8_t> tb_reassembled;
    tb_reassembled.reserve(b);
    bool all_cb_ok = true;
    std::size_t llr_off = 0;
    for (std::size_t r = 0; r < num_cbs; ++r) {
        const std::size_t seg_info = (b / num_cbs) + ((r < (b % num_cbs)) ? 1u : 0u);
        const std::size_t e_r = compute_cb_rate_match_len(coded_llrs.size(), num_cbs, r, qm);
        if (seg_info + 24 > e_r) {
            return make_error(ErrorCode::InvalidArgument, "NR LDPC CB code rate exceeds 1.0");
        }
        std::vector<std::uint8_t> cb_cand;
        const bool cb_ok = decode_single_ldpc_cb(
            use_bg2, zc_common, coded_llrs.subspan(llr_off, e_r), seg_info + 24,
            threegpp::CrcType::Crc24B, rv_idx, max_iters, qm, cb_cand);
        all_cb_ok = all_cb_ok && cb_ok;
        tb_reassembled.insert(tb_reassembled.end(), cb_cand.begin(),
                              cb_cand.begin() + static_cast<std::ptrdiff_t>(seg_info));
        llr_off += e_r;
    }
    out.crc_pass = all_cb_ok && threegpp::verify_crc_bits(tb_reassembled, tb_crc);
    out.payload_bits.assign(tb_reassembled.begin(),
                            tb_reassembled.begin() + static_cast<std::ptrdiff_t>(payload_bits_len));
    return out;
}

} // namespace astrolabe::standards::nr
