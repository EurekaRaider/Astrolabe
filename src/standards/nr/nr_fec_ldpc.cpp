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

// Standard 3GPP TS 38.212 Table 5.3.2-1 lifting sizes Zc.
constexpr std::array<std::size_t, 26> kLiftingSizes{{
    8,   10,  12,  14,  16,  20,  24,  28,  32,  36,  40,  48,  56,
    64,  72,  80,  96,  112, 128, 144, 160, 192, 224, 256, 320, 384,
}};

[[nodiscard]] const NrBaseGraphView& select_base_graph(std::size_t payload_bits,
                                                       double code_rate) noexcept {
    // 3GPP TS 38.212 §6.2.2 / §7.2.2 BG2 selection rule.
    if (payload_bits <= 292 || (payload_bits <= 3824 && code_rate <= 0.67) || code_rate <= 0.25) {
        if (payload_bits + 16 <= 10 * kLiftingSizes.back()) {
            return get_nr_ldpc_bg2();
        }
    }
    return get_nr_ldpc_bg1();
}

[[nodiscard]] threegpp::CrcType select_tb_crc(std::size_t payload_bits) noexcept {
    return (payload_bits > 3824) ? threegpp::CrcType::Crc24A : threegpp::CrcType::Crc16;
}

[[nodiscard]] std::size_t select_lifting_zc(std::size_t k_bits, std::size_t kb) noexcept {
    for (std::size_t zc : kLiftingSizes) {
        if (kb * zc >= k_bits) return zc;
    }
    return kLiftingSizes.back();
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
    for (std::size_t r = 0; r < 4; ++r) {
        const auto synd_r = std::span<std::uint8_t>(synd[r].data(), zc);
        for (const auto& e : bg.rows[r]) {
            if (e.col < bg.kb) xor_shifted_block(synd_r, col_span(e.col), e.base_shift % zc, zc);
        }
    }

    auto p0 = col_span(bg.kb + 0);
    auto p1 = col_span(bg.kb + 1);
    auto p2 = col_span(bg.kb + 2);
    auto p3 = col_span(bg.kb + 3);
    for (std::size_t j = 0; j < zc; ++j) {
        p0[j] = static_cast<std::uint8_t>(synd[0][j] ^ synd[1][j] ^ synd[2][j] ^ synd[3][j]);
    }
    std::array<std::uint8_t, kMaxLiftingZc> p0_shift1{};
    xor_shifted_block(std::span<std::uint8_t>(p0_shift1.data(), zc), p0, 1 % zc, zc);
    for (std::size_t j = 0; j < zc; ++j) {
        p1[j] = static_cast<std::uint8_t>(synd[0][j] ^ p0_shift1[j]);
        p3[j] = static_cast<std::uint8_t>(synd[3][j] ^ p0_shift1[j]);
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
                                       std::span<const float> app_llr) noexcept {
    for (std::size_t r = 0; r < bg.mb; ++r) {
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
                                   std::span<float> app_llr,
                                   std::span<float> flat_c2v) noexcept {
    std::array<float, kMaxCheckDegree> v2c{};
    std::size_t row_off = 0;
    for (std::size_t r = 0; r < bg.mb; ++r) {
        const auto row = bg.rows[r];
        const std::size_t row_len = row.size() * zc;
        const auto row_c2v = flat_c2v.subspan(row_off, row_len);
        for (std::size_t j = 0; j < zc; ++j) {
            update_ldpc_check_node(row, zc, j, app_llr, row_c2v, v2c);
        }
        row_off += row_len;
    }
}

[[nodiscard]] std::vector<float> build_initial_ldpc_app_llrs(const NrBaseGraphView& bg,
                                                             std::size_t zc,
                                                             std::size_t crc_len,
                                                             std::span<const float> coded_llrs,
                                                             std::size_t rv_idx) {
    const std::size_t k_full = bg.kb * zc;
    const std::size_t cb_size = (bg.nb - 2) * zc - (k_full - crc_len);
    std::vector<float> cb_llr(cb_size, 0.0f);
    const std::size_t start = ((rv_idx & 3u) * cb_size) / 4;
    for (std::size_t i = 0; i < coded_llrs.size(); ++i) {
        cb_llr[(start + i) % cb_size] += coded_llrs[i];
    }

    std::vector<float> app_llr(bg.nb * zc, 0.0f);
    std::size_t cb_pos = 0;
    for (std::size_t i = 2 * zc; i < bg.nb * zc; ++i) {
        app_llr[i] = (i >= crc_len && i < k_full) ? 48.0f
                                                  : std::clamp(cb_llr[cb_pos++], -48.0f, 48.0f);
    }
    return app_llr;
}

} // namespace

Result<std::vector<std::uint8_t>> nr_ldpc_encode_tb(std::span<const std::uint8_t> payload_bits,
                                                    std::size_t out_coded_bits,
                                                    double target_code_rate,
                                                    std::size_t rv_idx) {
    if (payload_bits.empty() || payload_bits.size() > 7936 || out_coded_bits == 0) {
        return make_error(ErrorCode::InvalidArgument, "Invalid payload/output size for NR LDPC");
    }
    const auto crc_type = select_tb_crc(payload_bits.size());
    const auto info_crc = threegpp::append_crc_bits(payload_bits, crc_type);
    const auto& bg = select_base_graph(payload_bits.size(), target_code_rate);
    const std::size_t zc = select_lifting_zc(info_crc.size(), bg.kb);
    const std::size_t k_full = bg.kb * zc;

    // Pad [info_crc.size() .. k_full) with known 0 filler bits per 3GPP TS 38.212 §5.2.2.
    std::vector<std::uint8_t> sys_padded(k_full, 0u);
    std::copy(info_crc.begin(), info_crc.end(), sys_padded.begin());
    const auto cw = encode_qc_ldpc_codeword(bg, zc, sys_padded);

    // 3GPP TS 38.212 §5.4.2.1 circular buffer: puncture first 2*Zc systematic bits AND skip filler.
    std::vector<std::uint8_t> cb;
    cb.reserve((bg.nb - 2) * zc);
    for (std::size_t i = 2 * zc; i < cw.size(); ++i) {
        if (!(i >= info_crc.size() && i < k_full)) cb.push_back(cw[i]);
    }

    const std::size_t start = ((rv_idx & 3u) * cb.size()) / 4;
    std::vector<std::uint8_t> out(out_coded_bits);
    for (std::size_t i = 0; i < out_coded_bits; ++i) out[i] = cb[(start + i) % cb.size()];
    return out;
}

Result<NrLdpcDecodeOutput> nr_ldpc_decode_tb(std::span<const float> coded_llrs,
                                             std::size_t payload_bits_len,
                                             double target_code_rate,
                                             std::size_t rv_idx,
                                             std::size_t max_iters) {
    if (payload_bits_len == 0 || payload_bits_len > 7936 || coded_llrs.empty()) {
        return make_error(ErrorCode::InvalidArgument, "Invalid input for NR LDPC decoder");
    }
    const auto crc_type = select_tb_crc(payload_bits_len);
    const std::size_t crc_len = payload_bits_len + threegpp::crc_bit_width(crc_type);
    const auto& bg = select_base_graph(payload_bits_len, target_code_rate);
    const std::size_t zc = select_lifting_zc(crc_len, bg.kb);

    auto app_llr = build_initial_ldpc_app_llrs(bg, zc, crc_len, coded_llrs, rv_idx);
    std::size_t total_edges = 0;
    for (std::size_t r = 0; r < bg.mb; ++r) total_edges += bg.rows[r].size();
    std::vector<float> flat_c2v(total_edges * zc, 0.0f);

    std::vector<std::uint8_t> cand(crc_len, 0u);
    const std::size_t iters = std::clamp<std::size_t>(max_iters, 1, 20);
    bool crc_ok = false;
    for (std::size_t it = 0; it < iters; ++it) {
        run_layered_min_sum_iteration(bg, zc, app_llr, flat_c2v);
        for (std::size_t i = 0; i < crc_len; ++i) cand[i] = (app_llr[i] < 0.0f) ? 1u : 0u;
        if (check_ldpc_syndrome(bg, zc, app_llr) && threegpp::verify_crc_bits(cand, crc_type)) {
            crc_ok = true;
            break;
        }
    }

    NrLdpcDecodeOutput out;
    out.crc_pass = crc_ok || threegpp::verify_crc_bits(cand, crc_type);
    out.payload_bits.assign(cand.begin(),
                            cand.begin() + static_cast<std::ptrdiff_t>(payload_bits_len));
    return out;
}

} // namespace astrolabe::standards::nr
