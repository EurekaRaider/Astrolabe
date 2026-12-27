#include "lte_internal.hpp"
#include "lte_turbo_internal.hpp"

#include <astrolabe/standards/3gpp/crc_and_rm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace astrolabe::standards::lte {

namespace {

using turbo_detail::QppEntry;
using turbo_detail::build_qpp_perm;
using turbo_detail::build_turbo_cb_layout;
using turbo_detail::select_qpp_block;
using turbo_detail::turbo_rv_start_k0;

constexpr std::uint8_t kNullBit = 0xFFu;
constexpr float kNegInf = -1e20f;

void rsc_step(std::uint8_t st,
              std::uint8_t u,
              std::uint8_t& next_st,
              std::uint8_t& z_out) noexcept {
    const std::uint8_t s0 = st & 1u;
    const std::uint8_t s1 = (st >> 1u) & 1u;
    const std::uint8_t s2 = (st >> 2u) & 1u;
    const auto fb = static_cast<std::uint8_t>((u & 1u) ^ s1 ^ s2);
    z_out = static_cast<std::uint8_t>(fb ^ s0 ^ s2);
    next_st = static_cast<std::uint8_t>(((st << 1u) & 0x6u) | fb);
}

void encode_rsc_with_tail(std::span<const std::uint8_t> x_in,
                          std::vector<std::uint8_t>& z_parity,
                          std::array<std::uint8_t, 3>& x_tail,
                          std::array<std::uint8_t, 3>& z_tail) {
    z_parity.resize(x_in.size());
    std::uint8_t st = 0u;
    for (std::size_t k = 0; k < x_in.size(); ++k) {
        std::uint8_t ns = 0u, z = 0u;
        rsc_step(st, x_in[k], ns, z);
        z_parity[k] = z;
        st = ns;
    }
    for (std::size_t t = 0; t < 3; ++t) {
        const auto term_u = static_cast<std::uint8_t>(((st >> 1u) ^ (st >> 2u)) & 1u);
        std::uint8_t ns = 0u, z = 0u;
        rsc_step(st, term_u, ns, z);
        x_tail[t] = term_u;
        z_tail[t] = z;
        st = ns;
    }
}

void pack_turbo_streams(std::span<const std::uint8_t> x1,
                        std::span<const std::uint8_t> z1,
                        std::span<const std::uint8_t> z2,
                        std::size_t n_filler,
                        const std::array<std::uint8_t, 3>& xt1,
                        const std::array<std::uint8_t, 3>& zt1,
                        const std::array<std::uint8_t, 3>& xt2,
                        const std::array<std::uint8_t, 3>& zt2,
                        std::array<std::vector<std::uint8_t>, 3>& d_streams) {
    const std::size_t k_len = x1.size();
    for (auto& ds : d_streams) ds.assign(k_len + 4, 0u);
    for (std::size_t k = 0; k < k_len; ++k) {
        d_streams[0][k] = (k < n_filler) ? kNullBit : x1[k];
        d_streams[1][k] = (k < n_filler) ? kNullBit : z1[k];
        d_streams[2][k] = z2[k];
    }
    d_streams[0][k_len + 0] = xt1[0];
    d_streams[0][k_len + 1] = zt1[1];
    d_streams[0][k_len + 2] = xt2[0];
    d_streams[0][k_len + 3] = zt2[1];
    d_streams[1][k_len + 0] = zt1[0];
    d_streams[1][k_len + 1] = xt1[2];
    d_streams[1][k_len + 2] = zt2[0];
    d_streams[1][k_len + 3] = xt2[2];
    d_streams[2][k_len + 0] = xt1[1];
    d_streams[2][k_len + 1] = zt1[2];
    d_streams[2][k_len + 2] = xt2[1];
    d_streams[2][k_len + 3] = zt2[2];
}

void siso_forward_alpha(std::span<const float> sys_llr,
                        std::span<const float> par_llr,
                        std::span<const float> apriori_llr,
                        std::span<const float> tail_sys,
                        std::span<const float> tail_par,
                        std::vector<std::array<float, 8>>& alpha) noexcept {
    const std::size_t k_len = sys_llr.size();
    const std::size_t n_tot = k_len + 3;
    for (std::size_t k = 0; k <= n_tot; ++k) alpha[k].fill(kNegInf);
    alpha[0][0] = 0.0f;
    for (std::size_t k = 0; k < n_tot; ++k) {
        const float ls = (k < k_len) ? (sys_llr[k] + apriori_llr[k]) : tail_sys[k - k_len];
        const float lp = (k < k_len) ? par_llr[k] : tail_par[k - k_len];
        for (std::uint8_t trans = 0; trans < 16; ++trans) {
            const auto st = static_cast<std::uint8_t>(trans >> 1u);
            const auto u = static_cast<std::uint8_t>(trans & 1u);
            if (alpha[k][st] <= kNegInf * 0.5f) continue;
            std::uint8_t ns = 0u, z = 0u;
            rsc_step(st, u, ns, z);
            const float g = 0.5f * ((u ? -ls : ls) + (z ? -lp : lp));
            alpha[k + 1][ns] = std::max(alpha[k + 1][ns], alpha[k][st] + g);
        }
        const float max_a = *std::max_element(alpha[k + 1].begin(), alpha[k + 1].end());
        if (std::isfinite(max_a) && max_a > kNegInf * 0.5f) {
            for (float& v : alpha[k + 1]) {
                if (v > kNegInf * 0.5f) v -= max_a;
            }
        }
    }
}

void siso_max_log_map(std::span<const float> sys_llr,
                      std::span<const float> par_llr,
                      std::span<const float> apriori_llr,
                      std::span<const float> tail_sys,
                      std::span<const float> tail_par,
                      std::vector<std::array<float, 8>>& alpha_scratch,
                      std::span<float> extrinsic_out,
                      std::span<float> app_out) noexcept {
    const std::size_t k_len = sys_llr.size();
    const std::size_t n_tot = k_len + 3;
    siso_forward_alpha(sys_llr, par_llr, apriori_llr, tail_sys, tail_par, alpha_scratch);

    std::array<float, 8> beta;
    beta.fill(kNegInf);
    beta[0] = 0.0f;
    for (std::size_t idx = n_tot; idx > 0; --idx) {
        const std::size_t k = idx - 1;
        const float ls_tot = (k < k_len) ? (sys_llr[k] + apriori_llr[k]) : tail_sys[k - k_len];
        const float lp = (k < k_len) ? par_llr[k] : tail_par[k - k_len];
        std::array<float, 8> prev_beta;
        prev_beta.fill(kNegInf);
        float max0 = kNegInf, max1 = kNegInf;
        for (std::uint8_t trans = 0; trans < 16; ++trans) {
            const auto st = static_cast<std::uint8_t>(trans >> 1u);
            const auto u = static_cast<std::uint8_t>(trans & 1u);
            std::uint8_t ns = 0u, z = 0u;
            rsc_step(st, u, ns, z);
            const float g = 0.5f * ((u ? -ls_tot : ls_tot) + (z ? -lp : lp));
            prev_beta[st] = std::max(prev_beta[st], beta[ns] + g);
            const float path_m = alpha_scratch[k][st] + g + beta[ns];
            if (u == 0) max0 = std::max(max0, path_m);
            else max1 = std::max(max1, path_m);
        }
        if (k < k_len) {
            app_out[k] = max0 - max1;
            extrinsic_out[k] =
                std::clamp(0.75f * (app_out[k] - sys_llr[k] - apriori_llr[k]), -32.0f, 32.0f);
        }
        const float max_b = *std::max_element(prev_beta.begin(), prev_beta.end());
        if (std::isfinite(max_b) && max_b > kNegInf * 0.5f) {
            for (float& v : prev_beta) {
                if (v > kNegInf * 0.5f) v -= max_b;
            }
        }
        beta = prev_beta;
    }
}

struct TurboChannelStreams {
    std::vector<float> sys1, par1, par2;
    std::array<float, 3> ts1{}, tp1{}, ts2{}, tp2{};
};

[[nodiscard]] TurboChannelStreams unpack_turbo_cb_llrs(std::span<const float> coded_llrs,
                                                       const QppEntry& qpp,
                                                       std::size_t crc_len,
                                                       std::size_t rv_idx) {
    const std::size_t n_filler = qpp.k - crc_len;
    const auto lay = build_turbo_cb_layout(qpp.k, n_filler);
    std::vector<std::uint8_t> is_null(lay.n_cb, 1u);
    for (std::size_t k = 0; k < lay.k_pi; ++k) {
        if (lay.map01[k] >= 0) {
            is_null[k] = 0u;
            is_null[lay.k_pi + 2 * k] = 0u;
        }
        if (lay.map2[k] >= 0) is_null[lay.k_pi + 2 * k + 1] = 0u;
    }

    std::vector<float> cb_llr(lay.n_cb, 0.0f);
    const std::size_t k0 = turbo_rv_start_k0(lay, rv_idx);
    std::size_t j = 0;
    for (std::size_t i = 0; i < coded_llrs.size();) {
        const std::size_t pos = (k0 + j++) % lay.n_cb;
        if (is_null[pos] != 0u) continue;
        const float raw = coded_llrs[i++];
        const float safe = std::isfinite(raw) ? std::clamp(raw, -1e4f, 1e4f) : 0.0f;
        cb_llr[pos] = std::clamp(cb_llr[pos] + safe, -1e4f, 1e4f);
    }

    std::array<std::vector<float>, 3> d_llr;
    for (auto& dl : d_llr) dl.assign(qpp.k + 4, 0.0f);
    for (std::size_t k = 0; k < lay.k_pi; ++k) {
        if (lay.map01[k] >= 0) {
            const auto d_idx = static_cast<std::size_t>(lay.map01[k]);
            d_llr[0][d_idx] = cb_llr[k];
            d_llr[1][d_idx] = cb_llr[lay.k_pi + 2 * k];
        }
        if (lay.map2[k] >= 0) {
            const auto d_idx = static_cast<std::size_t>(lay.map2[k]);
            d_llr[2][d_idx] = cb_llr[lay.k_pi + 2 * k + 1];
        }
    }

    TurboChannelStreams ch;
    ch.sys1.assign(d_llr[0].begin(), d_llr[0].begin() + static_cast<std::ptrdiff_t>(qpp.k));
    ch.par1.assign(d_llr[1].begin(), d_llr[1].begin() + static_cast<std::ptrdiff_t>(qpp.k));
    ch.par2.assign(d_llr[2].begin(), d_llr[2].begin() + static_cast<std::ptrdiff_t>(qpp.k));
    for (std::size_t f = 0; f < n_filler; ++f) ch.sys1[f] = 32.0f;
    ch.ts1 = {d_llr[0][qpp.k + 0], d_llr[2][qpp.k + 0], d_llr[1][qpp.k + 1]};
    ch.tp1 = {d_llr[1][qpp.k + 0], d_llr[0][qpp.k + 1], d_llr[2][qpp.k + 1]};
    ch.ts2 = {d_llr[0][qpp.k + 2], d_llr[2][qpp.k + 2], d_llr[1][qpp.k + 3]};
    ch.tp2 = {d_llr[1][qpp.k + 2], d_llr[0][qpp.k + 3], d_llr[2][qpp.k + 3]};
    return ch;
}

[[nodiscard]] std::vector<std::uint8_t> encode_single_turbo_cb(
    std::span<const std::uint8_t> cb_with_crc,
    std::size_t out_coded_bits,
    std::size_t rv_idx,
    std::size_t explicit_qpp_k = 0) {
    const auto& qpp = select_qpp_block(explicit_qpp_k > 0 ? explicit_qpp_k : cb_with_crc.size());
    const std::size_t n_filler = qpp.k - cb_with_crc.size();

    std::vector<std::uint8_t> x1(qpp.k, 0u);
    std::copy(cb_with_crc.begin(), cb_with_crc.end(),
              x1.begin() + static_cast<std::ptrdiff_t>(n_filler));
    const auto pi = build_qpp_perm(qpp);
    std::vector<std::uint8_t> x2(qpp.k, 0u);
    for (std::size_t i = 0; i < qpp.k; ++i) x2[i] = x1[pi[i]];

    std::vector<std::uint8_t> z1, z2;
    std::array<std::uint8_t, 3> xt1{}, zt1{}, xt2{}, zt2{};
    encode_rsc_with_tail(x1, z1, xt1, zt1);
    encode_rsc_with_tail(x2, z2, xt2, zt2);

    std::array<std::vector<std::uint8_t>, 3> d_streams;
    pack_turbo_streams(x1, z1, z2, n_filler, xt1, zt1, xt2, zt2, d_streams);

    const auto lay = build_turbo_cb_layout(qpp.k, n_filler);
    std::vector<std::uint8_t> w_buf(lay.n_cb, kNullBit);
    for (std::size_t k = 0; k < lay.k_pi; ++k) {
        if (lay.map01[k] >= 0) {
            const auto d_idx = static_cast<std::size_t>(lay.map01[k]);
            w_buf[k] = d_streams[0][d_idx];
            w_buf[lay.k_pi + 2 * k] = d_streams[1][d_idx];
        }
        if (lay.map2[k] >= 0) {
            w_buf[lay.k_pi + 2 * k + 1] = d_streams[2][static_cast<std::size_t>(lay.map2[k])];
        }
    }

    const std::size_t k0 = turbo_rv_start_k0(lay, rv_idx);
    std::vector<std::uint8_t> out(out_coded_bits);
    std::size_t j = 0;
    for (std::size_t i = 0; i < out_coded_bits;) {
        const std::uint8_t bit = w_buf[(k0 + j++) % lay.n_cb];
        if (bit == kNullBit) continue;
        out[i++] = bit;
    }
    return out;
}

[[nodiscard]] bool decode_single_turbo_cb(std::span<const float> coded_llrs,
                                          std::size_t crc_len,
                                          threegpp::CrcType crc_type,
                                          std::size_t rv_idx,
                                          std::size_t max_iters,
                                          std::vector<std::uint8_t>& cand_crc_out,
                                          std::size_t explicit_qpp_k = 0) {
    const auto& qpp = select_qpp_block(explicit_qpp_k > 0 ? explicit_qpp_k : crc_len);
    const std::size_t n_filler = qpp.k - crc_len;
    const auto ch = unpack_turbo_cb_llrs(coded_llrs, qpp, crc_len, rv_idx);
    const auto pi = build_qpp_perm(qpp);

    std::vector<float> sys2(qpp.k);
    for (std::size_t i = 0; i < qpp.k; ++i) sys2[i] = ch.sys1[pi[i]];
    std::vector<float> apr1(qpp.k, 0.0f), apr2(qpp.k, 0.0f);
    std::vector<float> ext1(qpp.k, 0.0f), ext2(qpp.k, 0.0f);
    std::vector<float> app1(qpp.k, 0.0f), app2(qpp.k, 0.0f);
    std::vector<std::array<float, 8>> alpha_scratch(qpp.k + 4);
    cand_crc_out.assign(crc_len, 0u);

    const std::size_t iters = std::clamp<std::size_t>(max_iters, 1, 12);
    for (std::size_t it = 0; it < iters; ++it) {
        siso_max_log_map(ch.sys1, ch.par1, apr1, ch.ts1, ch.tp1, alpha_scratch, ext1, app1);
        for (std::size_t i = 0; i < qpp.k; ++i) apr2[i] = ext1[pi[i]];
        siso_max_log_map(sys2, ch.par2, apr2, ch.ts2, ch.tp2, alpha_scratch, ext2, app2);
        for (std::size_t i = 0; i < qpp.k; ++i) apr1[pi[i]] = ext2[i];

        for (std::size_t i = 0; i < crc_len; ++i) {
            const float total = ch.sys1[n_filler + i] + apr1[n_filler + i] + ext1[n_filler + i];
            cand_crc_out[i] = (total < 0.0f) ? 1u : 0u;
        }
        if (threegpp::verify_crc_bits(cand_crc_out, crc_type)) return true;
    }
    return false;
}

// 3GPP TS 36.212 §5.1.2 & §5.1.4.1.2 normative multi-CB segmentation & Q_m-aligned E_r plan.
struct TurboSegmentationPlan {
    std::size_t num_cbs{1};
    std::size_t c_minus{0};
    std::size_t k_minus{0};
    std::size_t k_plus{0};
    std::size_t filler_cb0{0};
};

[[nodiscard]] TurboSegmentationPlan compute_turbo_seg_plan(std::size_t b_tb_crc) noexcept {
    TurboSegmentationPlan p;
    p.num_cbs = (b_tb_crc + 6120 - 1) / 6120;
    const std::size_t b_prime = b_tb_crc + p.num_cbs * 24;
    p.k_plus = select_qpp_block((b_prime + p.num_cbs - 1) / p.num_cbs).k;
    if (p.num_cbs > 1 && p.k_plus > 40) {
        const std::size_t step =
            (p.k_plus <= 512) ? 8 : (p.k_plus <= 1024 ? 16 : (p.k_plus <= 2048 ? 32 : 64));
        p.k_minus = select_qpp_block(p.k_plus - step).k;
        const std::size_t delta_k = p.k_plus - p.k_minus;
        p.c_minus = (p.num_cbs * p.k_plus - b_prime) / delta_k;
    }
    const std::size_t c_plus = p.num_cbs - p.c_minus;
    p.filler_cb0 = c_plus * p.k_plus + p.c_minus * p.k_minus - b_prime;
    return p;
}

[[nodiscard]] std::size_t compute_turbo_cb_er(std::size_t total_e,
                                              std::size_t num_cbs,
                                              std::size_t r,
                                              std::size_t qm) noexcept {
    const std::size_t qm_eff = std::max<std::size_t>(1, qm);
    if (total_e >= num_cbs * qm_eff && (total_e % qm_eff) == 0) {
        const std::size_t g_prime = total_e / qm_eff;
        const std::size_t gamma = g_prime % num_cbs;
        const std::size_t sym_r = (g_prime / num_cbs) + ((r + gamma >= num_cbs) ? 1u : 0u);
        return sym_r * qm_eff;
    }
    return (total_e / num_cbs) + ((r + (total_e % num_cbs) >= num_cbs) ? 1u : 0u);
}

} // namespace

Result<std::vector<std::uint8_t>> lte_turbo_encode_tb(std::span<const std::uint8_t> payload_bits,
                                                      std::size_t out_coded_bits,
                                                      std::size_t rv_idx) {
    if (payload_bits.empty() || payload_bits.size() > 6120 || out_coded_bits == 0) {
        return make_error(ErrorCode::InvalidArgument,
                          "LTE single-codeblock Turbo encoder expects 1..6120 payload bits");
    }
    const auto crc_blk = threegpp::append_crc_bits(payload_bits, threegpp::CrcType::Crc24A);
    return encode_single_turbo_cb(crc_blk, out_coded_bits, rv_idx);
}

Result<LteTurboDecodeOutput> lte_turbo_decode_tb(std::span<const float> coded_llrs,
                                                 std::size_t payload_bits_len,
                                                 std::size_t rv_idx,
                                                 std::size_t max_iters) {
    if (payload_bits_len == 0 || payload_bits_len > 6120 || coded_llrs.empty()) {
        return make_error(ErrorCode::InvalidArgument,
                          "Invalid payload length or empty LLRs for LTE Turbo decoder");
    }
    for (float v : coded_llrs) {
        if (!std::isfinite(v)) {
            return make_error(ErrorCode::InvalidArgument, "Non-finite LLR in LTE Turbo decoder");
        }
    }
    std::vector<std::uint8_t> cand_crc;
    LteTurboDecodeOutput out;
    out.crc_pass = decode_single_turbo_cb(
        coded_llrs, payload_bits_len + 24, threegpp::CrcType::Crc24A, rv_idx, max_iters, cand_crc);
    out.payload_bits.assign(cand_crc.begin(),
                            cand_crc.begin() + static_cast<std::ptrdiff_t>(payload_bits_len));
    return out;
}

Result<std::vector<std::uint8_t>> lte_turbo_encode_segmented_tb(
    std::span<const std::uint8_t> payload_bits,
    std::size_t out_coded_bits,
    std::size_t rv_idx,
    std::size_t qm) {
    if (payload_bits.empty() || payload_bits.size() > 131072 || out_coded_bits == 0) {
        return make_error(ErrorCode::InvalidArgument, "Invalid payload/output size for LTE Turbo");
    }
    if (payload_bits.size() <= 6120) {
        return lte_turbo_encode_tb(payload_bits, out_coded_bits, rv_idx);
    }
    const auto tb_crc = threegpp::append_crc_bits(payload_bits, threegpp::CrcType::Crc24A);
    const auto plan = compute_turbo_seg_plan(tb_crc.size());
    if (out_coded_bits < plan.num_cbs) {
        return make_error(ErrorCode::InvalidArgument, "LTE Turbo output shorter than CB count");
    }
    std::vector<std::uint8_t> out;
    out.reserve(out_coded_bits);
    std::size_t bit_off = 0;
    for (std::size_t r = 0; r < plan.num_cbs; ++r) {
        const std::size_t k_r = (r < plan.c_minus) ? plan.k_minus : plan.k_plus;
        const std::size_t f_r = (r == 0) ? plan.filler_cb0 : 0;
        const std::size_t seg_info = k_r - 24 - f_r;
        const auto cb_crc = threegpp::append_crc_bits(
            std::span<const std::uint8_t>(tb_crc.data() + bit_off, seg_info),
            threegpp::CrcType::Crc24B);
        bit_off += seg_info;
        const std::size_t e_r = compute_turbo_cb_er(out_coded_bits, plan.num_cbs, r, qm);
        const auto enc_cb = encode_single_turbo_cb(cb_crc, e_r, rv_idx, k_r);
        out.insert(out.end(), enc_cb.begin(), enc_cb.end());
    }
    return out;
}

Result<LteTurboDecodeOutput> lte_turbo_decode_segmented_tb(std::span<const float> coded_llrs,
                                                           std::size_t payload_bits_len,
                                                           std::size_t rv_idx,
                                                           std::size_t max_iters,
                                                           std::size_t qm) {
    if (payload_bits_len == 0 || payload_bits_len > 131072 || coded_llrs.empty()) {
        return make_error(ErrorCode::InvalidArgument, "Invalid input for LTE Turbo decoder");
    }
    if (payload_bits_len <= 6120) {
        return lte_turbo_decode_tb(coded_llrs, payload_bits_len, rv_idx, max_iters);
    }
    for (float v : coded_llrs) {
        if (!std::isfinite(v)) {
            return make_error(ErrorCode::InvalidArgument, "Non-finite LLR in LTE Turbo decoder");
        }
    }
    const std::size_t b = payload_bits_len + 24;
    const auto plan = compute_turbo_seg_plan(b);
    if (coded_llrs.size() < plan.num_cbs) {
        return make_error(ErrorCode::InvalidArgument, "LTE Turbo LLRs shorter than CB count");
    }
    std::vector<std::uint8_t> tb_reassembled;
    tb_reassembled.reserve(b);
    bool all_ok = true;
    std::size_t llr_off = 0;
    for (std::size_t r = 0; r < plan.num_cbs; ++r) {
        const std::size_t k_r = (r < plan.c_minus) ? plan.k_minus : plan.k_plus;
        const std::size_t f_r = (r == 0) ? plan.filler_cb0 : 0;
        const std::size_t seg_info = k_r - 24 - f_r;
        const std::size_t e_r = compute_turbo_cb_er(coded_llrs.size(), plan.num_cbs, r, qm);
        std::vector<std::uint8_t> cb_cand;
        const bool ok = decode_single_turbo_cb(
            coded_llrs.subspan(llr_off, e_r), seg_info + 24, threegpp::CrcType::Crc24B, rv_idx,
            max_iters, cb_cand, k_r);
        all_ok = all_ok && ok;
        tb_reassembled.insert(tb_reassembled.end(), cb_cand.begin(),
                              cb_cand.begin() + static_cast<std::ptrdiff_t>(seg_info));
        llr_off += e_r;
    }
    LteTurboDecodeOutput out;
    out.crc_pass = all_ok && threegpp::verify_crc_bits(tb_reassembled, threegpp::CrcType::Crc24A);
    out.payload_bits.assign(tb_reassembled.begin(),
                            tb_reassembled.begin() + static_cast<std::ptrdiff_t>(payload_bits_len));
    return out;
}

} // namespace astrolabe::standards::lte
