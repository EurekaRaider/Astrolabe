#include "lte_internal.hpp"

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

struct QppEntry {
    std::size_t k;
    std::size_t f1;
    std::size_t f2;
};

// Complete 188-entry 3GPP TS 36.212 Table 5.1.3-3 Turbo internal interleaver parameters.
constexpr std::array<QppEntry, 188> kQppTable{{
    {40, 3, 10},      {48, 7, 12},      {56, 19, 42},     {64, 7, 16},      {72, 7, 18},      {80, 11, 20},
    {88, 5, 22},      {96, 11, 24},     {104, 7, 26},     {112, 41, 84},    {120, 103, 90},   {128, 15, 32},
    {136, 9, 34},     {144, 17, 108},   {152, 9, 38},     {160, 21, 120},   {168, 101, 84},   {176, 21, 44},
    {184, 57, 46},    {192, 23, 48},    {200, 13, 50},    {208, 27, 52},    {216, 11, 36},    {224, 27, 56},
    {232, 85, 58},    {240, 29, 60},    {248, 33, 62},    {256, 15, 32},    {264, 17, 198},   {272, 33, 68},
    {280, 103, 210},  {288, 19, 36},    {296, 19, 74},    {304, 37, 76},    {312, 19, 78},    {320, 21, 120},
    {328, 21, 82},    {336, 115, 84},   {344, 193, 86},   {352, 21, 44},    {360, 133, 90},   {368, 81, 46},
    {376, 45, 94},    {384, 23, 48},    {392, 243, 98},   {400, 151, 40},   {408, 155, 102},  {416, 25, 52},
    {424, 51, 106},   {432, 47, 72},    {440, 91, 110},   {448, 29, 168},   {456, 29, 114},   {464, 247, 58},
    {472, 29, 118},   {480, 89, 180},   {488, 91, 122},   {496, 157, 62},   {504, 55, 84},    {512, 31, 64},
    {528, 17, 66},    {544, 35, 68},    {560, 227, 420},  {576, 65, 96},    {592, 19, 74},    {608, 37, 76},
    {624, 41, 234},   {640, 39, 80},    {656, 185, 82},   {672, 43, 252},   {688, 21, 86},    {704, 155, 44},
    {720, 79, 120},   {736, 139, 92},   {752, 23, 94},    {768, 217, 48},   {784, 25, 98},    {800, 17, 80},
    {816, 127, 102},  {832, 25, 52},    {848, 239, 106},  {864, 17, 48},    {880, 137, 110},  {896, 215, 112},
    {912, 29, 114},   {928, 15, 58},    {944, 147, 118},  {960, 29, 60},    {976, 59, 122},   {992, 65, 124},
    {1008, 55, 84},   {1024, 31, 64},   {1056, 17, 66},   {1088, 171, 204}, {1120, 67, 140},  {1152, 35, 72},
    {1184, 19, 74},   {1216, 39, 76},   {1248, 19, 78},   {1280, 199, 240}, {1312, 21, 82},   {1344, 211, 252},
    {1376, 21, 86},   {1408, 43, 88},   {1440, 149, 60},  {1472, 45, 92},   {1504, 49, 846},  {1536, 71, 48},
    {1568, 13, 28},   {1600, 17, 80},   {1632, 25, 102},  {1664, 183, 104}, {1696, 55, 954},  {1728, 127, 96},
    {1760, 27, 110},  {1792, 29, 112},  {1824, 29, 114},  {1856, 57, 116},  {1888, 45, 354},  {1920, 31, 120},
    {1952, 59, 610},  {1984, 185, 124}, {2016, 113, 420}, {2048, 31, 64},   {2112, 17, 66},   {2176, 171, 136},
    {2240, 209, 420}, {2304, 253, 216}, {2368, 367, 444}, {2432, 265, 456}, {2496, 181, 468}, {2560, 39, 80},
    {2624, 27, 164},  {2688, 127, 504}, {2752, 143, 172}, {2816, 43, 88},   {2880, 29, 300},  {2944, 45, 92},
    {3008, 157, 188}, {3072, 47, 96},   {3136, 13, 28},   {3200, 111, 240}, {3264, 443, 204}, {3328, 51, 104},
    {3392, 51, 212},  {3456, 451, 192}, {3520, 257, 220}, {3584, 57, 336},  {3648, 313, 228}, {3712, 271, 232},
    {3776, 179, 236}, {3840, 331, 120}, {3904, 363, 244}, {3968, 375, 248}, {4032, 127, 168}, {4096, 31, 64},
    {4160, 33, 130},  {4224, 43, 264},  {4288, 33, 134},  {4352, 477, 408}, {4416, 35, 138},  {4480, 233, 280},
    {4544, 357, 142}, {4608, 337, 480}, {4672, 37, 146},  {4736, 71, 444},  {4800, 71, 120},  {4864, 37, 152},
    {4928, 39, 462},  {4992, 127, 234}, {5056, 39, 158},  {5120, 39, 80},   {5184, 31, 96},   {5248, 113, 902},
    {5312, 41, 166},  {5376, 251, 336}, {5440, 43, 170},  {5504, 21, 86},   {5568, 43, 174},  {5632, 45, 176},
    {5696, 45, 178},  {5760, 161, 120}, {5824, 89, 182},  {5888, 323, 184}, {5952, 47, 186},  {6016, 23, 94},
    {6080, 47, 190},  {6144, 263, 480},
}};

// 3GPP TS 36.212 Table 5.1.4-1: 32-column sub-block interleaver permutation for Turbo code.
constexpr std::array<std::size_t, 32> kTurboColPerm{{
    0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30,
    1, 17, 9, 25, 5, 21, 13, 29, 3, 19, 11, 27, 7, 23, 15, 31,
}};

constexpr std::uint8_t kNullBit = 0xFFu;
constexpr float kNegInf = -1e20f;

[[nodiscard]] const QppEntry& select_qpp_block(std::size_t min_k) noexcept {
    for (const auto& e : kQppTable) {
        if (e.k >= min_k) return e;
    }
    return kQppTable.back();
}

[[nodiscard]] std::vector<std::size_t> build_qpp_perm(const QppEntry& qpp) {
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

// Build TS 36.212 §5.1.4.1.1 sub-block permutation: v[k] reads stream index map[k] (-1 => <NULL>).
[[nodiscard]] std::vector<int> build_subblock_index_map(std::size_t d_len,
                                                        std::size_t n_filler,
                                                        bool is_stream2) {
    constexpr std::size_t kCols = 32;
    const std::size_t rows = (d_len + kCols - 1) / kCols;
    const std::size_t k_pi = rows * kCols;
    const std::size_t n_dummy = k_pi - d_len;
    std::vector<int> out(k_pi, -1);

    for (std::size_t k = 0; k < k_pi; ++k) {
        const std::size_t col = kTurboColPerm[k / rows];
        const std::size_t row = k % rows;
        const std::size_t y_idx =
            is_stream2 ? ((col + kCols * row + 1) % k_pi) : (row * kCols + col);
        if (y_idx < n_dummy) continue;
        const std::size_t d_idx = y_idx - n_dummy;
        // TS 36.212 §5.1.3.2.1: filler bits at 0..F-1 are <NULL> in d^(0) and d^(1), never in d^(2).
        if (!is_stream2 && d_idx < n_filler) continue;
        out[k] = static_cast<int>(d_idx);
    }
    return out;
}

struct TurboCircularBufferLayout {
    std::size_t rows{0};
    std::size_t k_pi{0};
    std::size_t n_cb{0};
    std::vector<int> map01; // Maps v_k^(0) and v_k^(1) -> d_idx in [0, K+4) or -1 (<NULL>)
    std::vector<int> map2;  // Maps v_k^(2) -> d_idx in [0, K+4) or -1 (<NULL>)
};

[[nodiscard]] TurboCircularBufferLayout build_turbo_cb_layout(std::size_t k_len,
                                                              std::size_t n_filler) {
    const std::size_t d_len = k_len + 4;
    const std::size_t rows = (d_len + 31) / 32;
    TurboCircularBufferLayout lay;
    lay.rows = rows;
    lay.k_pi = rows * 32;
    lay.n_cb = 3 * lay.k_pi;
    lay.map01 = build_subblock_index_map(d_len, n_filler, false);
    lay.map2 = build_subblock_index_map(d_len, n_filler, true);
    return lay;
}

[[nodiscard]] std::size_t turbo_rv_start_k0(const TurboCircularBufferLayout& lay,
                                            std::size_t rv_idx) noexcept {
    // TS 36.212 §5.1.4.1.2: k_0 = R * (2 * ceil(N_cb / (8 * R)) * rv_idx + 2).
    const std::size_t step_cols = 2 * ((lay.n_cb + 8 * lay.rows - 1) / (8 * lay.rows));
    return lay.rows * (step_cols * (rv_idx & 3u) + 2);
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
    // TS 36.212 §5.1.3.2.2 trellis termination stream mapping.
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
    for (std::size_t i = 0; i < coded_llrs.size(); ) {
        const std::size_t pos = (k0 + j++) % lay.n_cb;
        if (is_null[pos] != 0u) continue;
        cb_llr[pos] += coded_llrs[i++];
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
    for (std::size_t i = 0; i < out_coded_bits; ) {
        const std::uint8_t bit = w_buf[(k0 + j++) % lay.n_cb];
        if (bit == kNullBit) continue;
        out[i++] = bit;
    }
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
    std::vector<std::array<float, 8>> alpha_scratch(qpp.k + 4);
    std::vector<std::uint8_t> cand_crc(crc_len, 0u);

    const std::size_t iters = std::clamp<std::size_t>(max_iters, 1, 12);
    bool crc_ok = false;
    for (std::size_t it = 0; it < iters; ++it) {
        siso_max_log_map(ch.sys1, ch.par1, apr1, ch.ts1, ch.tp1, alpha_scratch, ext1, app1);
        for (std::size_t i = 0; i < qpp.k; ++i) apr2[i] = ext1[pi[i]];
        siso_max_log_map(sys2, ch.par2, apr2, ch.ts2, ch.tp2, alpha_scratch, ext2, app2);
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
