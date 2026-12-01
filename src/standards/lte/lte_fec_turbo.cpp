#include "lte_internal.hpp"

#include <astrolabe/standards/3gpp/crc_and_rm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace astrolabe::standards::lte {

namespace {

struct QppEntry {
    std::size_t k;
    std::size_t f1;
    std::size_t f2;
};

constexpr std::array<QppEntry, 44> kQppTable{{
    {40, 3, 10},     {48, 7, 12},     {56, 19, 42},    {64, 7, 16},     {72, 7, 18},
    {80, 11, 20},    {96, 11, 24},    {112, 41, 84},   {128, 15, 32},   {144, 17, 108},
    {160, 21, 120},  {192, 23, 48},   {224, 27, 56},   {256, 15, 32},   {288, 19, 36},
    {320, 21, 120},  {384, 23, 48},   {448, 29, 168},  {512, 15, 32},   {576, 43, 72},
    {640, 39, 80},   {768, 17, 48},   {896, 29, 112},  {1024, 31, 64},  {1152, 35, 72},
    {1280, 19, 80},  {1536, 35, 96},  {1792, 29, 112}, {2048, 31, 64},  {2304, 37, 144},
    {2560, 39, 80},  {2816, 43, 176}, {3072, 47, 96},  {3328, 51, 208}, {3584, 55, 112},
    {3840, 59, 240}, {4096, 31, 64},  {4352, 47, 272}, {4608, 37, 144}, {4864, 53, 304},
    {5120, 39, 80},  {5504, 21, 86},  {5888, 43, 184}, {6144, 263, 480},
}};

const QppEntry& select_qpp_block(std::size_t min_k) noexcept {
    for (const auto& e : kQppTable) {
        if (e.k >= min_k) return e;
    }
    return kQppTable.back();
}

std::vector<std::size_t> build_qpp_perm(const QppEntry& qpp) {
    std::vector<std::size_t> pi(qpp.k);
    const auto f1 = static_cast<std::uint64_t>(qpp.f1);
    const auto f2 = static_cast<std::uint64_t>(qpp.f2);
    const auto k64 = static_cast<std::uint64_t>(qpp.k);
    for (std::size_t i = 0; i < qpp.k; ++i) {
        const auto ii = static_cast<std::uint64_t>(i);
        pi[i] = static_cast<std::size_t>(((f1 * ii) % k64 + (((f2 * ii) % k64) * ii) % k64) % k64);
    }
    return pi;
}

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

constexpr float kNegInf = -1e20f;

void siso_forward_alpha(std::span<const float> sys_llr,
                        std::span<const float> par_llr,
                        std::span<const float> apriori_llr,
                        std::span<const float> tail_sys,
                        std::span<const float> tail_par,
                        std::vector<std::array<float, 8>>& alpha) noexcept {
    const std::size_t k_len = sys_llr.size();
    const std::size_t n_tot = k_len + 3;
    for (auto& a : alpha) a.fill(kNegInf);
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
    }
}

void siso_max_log_map(std::span<const float> sys_llr,
                      std::span<const float> par_llr,
                      std::span<const float> apriori_llr,
                      std::span<const float> tail_sys,
                      std::span<const float> tail_par,
                      std::span<float> extrinsic_out,
                      std::span<float> app_out) {
    const std::size_t k_len = sys_llr.size();
    const std::size_t n_tot = k_len + 3;
    std::vector<std::array<float, 8>> alpha(n_tot + 1);
    siso_forward_alpha(sys_llr, par_llr, apriori_llr, tail_sys, tail_par, alpha);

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
            const float path_m = alpha[k][st] + g + beta[ns];
            if (u == 0) max0 = std::max(max0, path_m);
            else max1 = std::max(max1, path_m);
        }
        if (k < k_len) {
            app_out[k] = max0 - max1;
            extrinsic_out[k] =
                std::clamp(0.75f * (app_out[k] - sys_llr[k] - apriori_llr[k]), -32.0f, 32.0f);
        }
        beta = prev_beta;
    }
}

struct TurboChannelStreams {
    std::vector<float> sys1, par1, par2;
    std::array<float, 3> ts1{}, tp1{}, ts2{}, tp2{};
};

TurboChannelStreams unpack_turbo_cb_llrs(std::span<const float> coded_llrs,
                                         const QppEntry& qpp,
                                         std::size_t crc_len,
                                         std::size_t rv_idx) {
    const std::size_t n_filler = qpp.k - crc_len;
    const std::size_t cb_size = 2 * crc_len + qpp.k + 12;
    std::vector<float> cb_llr(cb_size, 0.0f);
    const std::size_t start = ((rv_idx & 3u) * cb_size) / 4;
    for (std::size_t i = 0; i < coded_llrs.size(); ++i) {
        cb_llr[(start + i) % cb_size] += coded_llrs[i];
    }

    TurboChannelStreams ch;
    ch.sys1.assign(qpp.k, 32.0f);
    ch.par1.assign(qpp.k, 0.0f);
    ch.par2.assign(qpp.k, 0.0f);
    for (std::size_t i = 0; i < crc_len; ++i) {
        ch.sys1[n_filler + i] = cb_llr[i];
        ch.par1[n_filler + i] = cb_llr[crc_len + i];
    }
    for (std::size_t i = 0; i < qpp.k; ++i) ch.par2[i] = cb_llr[2 * crc_len + i];
    const std::size_t tail_base = 2 * crc_len + qpp.k;
    for (std::size_t t = 0; t < 3; ++t) {
        ch.ts1[t] = cb_llr[tail_base + 4 * t + 0];
        ch.tp1[t] = cb_llr[tail_base + 4 * t + 1];
        ch.ts2[t] = cb_llr[tail_base + 4 * t + 2];
        ch.tp2[t] = cb_llr[tail_base + 4 * t + 3];
    }
    return ch;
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
    const auto& qpp = select_qpp_block(crc_blk.size());
    const std::size_t n_filler = qpp.k - crc_blk.size();

    std::vector<std::uint8_t> x1(qpp.k, 0u);
    std::copy(crc_blk.begin(), crc_blk.end(), x1.begin() + static_cast<std::ptrdiff_t>(n_filler));
    const auto pi = build_qpp_perm(qpp);
    std::vector<std::uint8_t> x2(qpp.k, 0u);
    for (std::size_t i = 0; i < qpp.k; ++i) x2[i] = x1[pi[i]];

    std::vector<std::uint8_t> z1, z2;
    std::array<std::uint8_t, 3> xt1{}, zt1{}, xt2{}, zt2{};
    encode_rsc_with_tail(x1, z1, xt1, zt1);
    encode_rsc_with_tail(x2, z2, xt2, zt2);

    std::vector<std::uint8_t> cb;
    cb.reserve(3 * qpp.k + 12);
    for (std::size_t i = n_filler; i < qpp.k; ++i) cb.push_back(x1[i]);
    for (std::size_t i = n_filler; i < qpp.k; ++i) cb.push_back(z1[i]);
    for (std::size_t i = 0; i < qpp.k; ++i) cb.push_back(z2[i]);
    for (std::size_t t = 0; t < 3; ++t) {
        cb.insert(cb.end(), {xt1[t], zt1[t], xt2[t], zt2[t]});
    }

    const std::size_t start = ((rv_idx & 3u) * cb.size()) / 4;
    std::vector<std::uint8_t> out(out_coded_bits);
    for (std::size_t i = 0; i < out_coded_bits; ++i) out[i] = cb[(start + i) % cb.size()];
    return out;
}

Result<LteTurboDecodeOutput> lte_turbo_decode_tb(std::span<const float> coded_llrs,
                                                 std::size_t payload_bits_len,
                                                 std::size_t rv_idx,
                                                 std::size_t max_iters) {
    if (payload_bits_len == 0 || payload_bits_len > 6120 || coded_llrs.empty()) {
        return make_error(ErrorCode::InvalidArgument,
                          "Invalid payload length or empty LLRs for LTE Turbo decoder");
    }
    const std::size_t crc_len = payload_bits_len + 24;
    const auto& qpp = select_qpp_block(crc_len);
    const std::size_t n_filler = qpp.k - crc_len;
    const auto ch = unpack_turbo_cb_llrs(coded_llrs, qpp, crc_len, rv_idx);
    const auto pi = build_qpp_perm(qpp);

    std::vector<float> sys2(qpp.k);
    for (std::size_t i = 0; i < qpp.k; ++i) sys2[i] = ch.sys1[pi[i]];
    std::vector<float> apr1(qpp.k, 0.0f), apr2(qpp.k, 0.0f);
    std::vector<float> ext1(qpp.k, 0.0f), ext2(qpp.k, 0.0f);
    std::vector<float> app1(qpp.k, 0.0f), app2(qpp.k, 0.0f);
    std::vector<std::uint8_t> cand_crc(crc_len, 0u);

    const std::size_t iters = std::clamp<std::size_t>(max_iters, 1, 12);
    bool crc_ok = false;
    for (std::size_t it = 0; it < iters; ++it) {
        siso_max_log_map(ch.sys1, ch.par1, apr1, ch.ts1, ch.tp1, ext1, app1);
        for (std::size_t i = 0; i < qpp.k; ++i) apr2[i] = ext1[pi[i]];
        siso_max_log_map(sys2, ch.par2, apr2, ch.ts2, ch.tp2, ext2, app2);
        for (std::size_t i = 0; i < qpp.k; ++i) apr1[pi[i]] = ext2[i];

        for (std::size_t i = 0; i < crc_len; ++i) {
            const float total = ch.sys1[n_filler + i] + apr1[n_filler + i] + ext1[n_filler + i];
            cand_crc[i] = (total < 0.0f) ? 1u : 0u;
        }
        if (threegpp::verify_crc_bits(cand_crc, threegpp::CrcType::Crc24A)) {
            crc_ok = true;
            break;
        }
    }

    LteTurboDecodeOutput out;
    out.crc_pass = crc_ok;
    out.payload_bits.assign(cand_crc.begin(),
                            cand_crc.begin() + static_cast<std::ptrdiff_t>(payload_bits_len));
    return out;
}

} // namespace astrolabe::standards::lte
