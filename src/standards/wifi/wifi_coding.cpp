#include "wifi_coding.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

namespace astrolabe::standards::wifi {

namespace {

// IEEE Std 802.11-2020 §17.3.5.6 Fig 17-8: K=7 BCC generator polynomials g0 = 133_8, g1 = 171_8.
// Because our shift register shifts newest input bits into bit 0 (`reg = ((reg << 1) | bit) & 0x7F`),
// bit k holds D^k, yielding bit-reversed tap masks 0b1101101 (0x6D) and 0b1001111 (0x4F).
constexpr unsigned kBccTapG0 = 0x6Du;
constexpr unsigned kBccTapG1 = 0x4Fu;
constexpr int kViterbiStates = 64;
constexpr int kViterbiInf = std::numeric_limits<int>::max() / 4;

std::size_t select_bcc_ncol(std::size_t n_sd) noexcept {
    // IEEE 802.11-2020 Table 19-7 / Table 21-15 & IEEE 802.11ax-2021 Table 27-32
    static constexpr std::array<std::pair<std::size_t, std::size_t>, 6> kNcolTable{{
        {24, 8}, {48, 16}, {52, 13}, {102, 17}, {108, 18}, {234, 26},
    }};
    for (const auto& [sd, ncol] : kNcolTable) {
        if (n_sd == sd) return ncol;
    }
    for (std::size_t d = 26; d >= 2; --d) {
        if (n_sd % d == 0) return d;
    }
    return 1;
}

std::size_t bcc_interleave_index(std::size_t k,
                                 std::size_t n_sd,
                                 std::size_t n_bpsc,
                                 std::size_t n_col,
                                 std::size_t stream_idx) noexcept {
    const std::size_t n_cbps = n_sd * n_bpsc;
    const std::size_t s = std::max<std::size_t>(1, n_bpsc / 2);
    const std::size_t i = (n_cbps / n_col) * (k % n_col) + (k / n_col);
    const std::size_t j = s * (i / s) + (i + n_cbps - (n_col * i) / n_cbps) % s;
    if (stream_idx == 0) {
        return j;
    }
    const std::size_t n_rot =
        (n_sd == 24) ? 2 : (n_sd <= 64 ? 11 : (n_sd <= 128 ? 29 : 58));
    const std::size_t rot_mul = ((stream_idx * 2) % 3) + 3 * (stream_idx / 3);
    const std::size_t rot_bits = (rot_mul * n_rot * n_bpsc) % n_cbps;
    return (j + n_cbps - rot_bits) % n_cbps;
}

std::vector<std::uint8_t> puncture_bcc_bits(const std::vector<std::uint8_t>& raw,
                                            WifiCodeRate rate) {
    std::vector<std::uint8_t> out;
    out.reserve(raw.size());
    for (std::size_t i = 0; i < raw.size(); ++i) {
        bool keep = true;
        if (rate == WifiCodeRate::R2_3) {
            keep = ((i % 4) != 3);
        } else if (rate == WifiCodeRate::R3_4) {
            const std::size_t m = i % 6;
            keep = (m == 0 || m == 1 || m == 2 || m == 5);
        } else if (rate == WifiCodeRate::R5_6) {
            const std::size_t m = i % 10;
            keep = (m == 0 || m == 1 || m == 2 || m == 5 || m == 6 || m == 9);
        }
        if (keep) out.push_back(raw[i]);
    }
    return out;
}

// Depuncture coded bits into tri-state soft symbols {-1, 0 (erasure), +1}.
std::vector<std::int8_t> depuncture_bcc_soft_pairs(std::span<const std::uint8_t> coded_bits,
                                                   WifiCodeRate rate) {
    const auto to_pm1 = [](std::uint8_t b) noexcept -> std::int8_t {
        return (b & 1u) ? std::int8_t{1} : std::int8_t{-1};
    };
    std::vector<std::int8_t> depunc;
    if (rate == WifiCodeRate::R1_2) {
        const std::size_t even_len = (coded_bits.size() / 2) * 2;
        depunc.resize(even_len);
        for (std::size_t i = 0; i < even_len; ++i) depunc[i] = to_pm1(coded_bits[i]);
        return depunc;
    }
    if (rate == WifiCodeRate::R2_3) {
        depunc.reserve((coded_bits.size() / 3) * 4);
        for (std::size_t i = 0; i + 3 <= coded_bits.size(); i += 3) {
            depunc.insert(depunc.end(),
                          {to_pm1(coded_bits[i]), to_pm1(coded_bits[i + 1]),
                           to_pm1(coded_bits[i + 2]), std::int8_t{0}});
        }
        return depunc;
    }
    if (rate == WifiCodeRate::R3_4) {
        depunc.reserve((coded_bits.size() / 4) * 6);
        for (std::size_t i = 0; i + 4 <= coded_bits.size(); i += 4) {
            depunc.insert(depunc.end(),
                          {to_pm1(coded_bits[i]), to_pm1(coded_bits[i + 1]),
                           to_pm1(coded_bits[i + 2]), std::int8_t{0}, std::int8_t{0},
                           to_pm1(coded_bits[i + 3])});
        }
        return depunc;
    }
    depunc.reserve((coded_bits.size() / 6) * 10);
    for (std::size_t i = 0; i + 6 <= coded_bits.size(); i += 6) {
        depunc.insert(depunc.end(),
                      {to_pm1(coded_bits[i]), to_pm1(coded_bits[i + 1]),
                       to_pm1(coded_bits[i + 2]), std::int8_t{0}, std::int8_t{0},
                       to_pm1(coded_bits[i + 3]), to_pm1(coded_bits[i + 4]), std::int8_t{0},
                       std::int8_t{0}, to_pm1(coded_bits[i + 5])});
    }
    return depunc;
}

void viterbi_step_64(int r0,
                     int r1,
                     const std::array<int, kViterbiStates>& prev_metric,
                     std::array<int, kViterbiStates>& next_metric,
                     std::array<std::uint8_t, kViterbiStates>& step_prev,
                     std::array<std::uint8_t, kViterbiStates>& step_bit) noexcept {
    next_metric.fill(kViterbiInf);
    for (int s = 0; s < kViterbiStates; ++s) {
        const int base_m = prev_metric[static_cast<std::size_t>(s)];
        if (base_m >= kViterbiInf) continue;
        for (std::uint8_t b = 0; b <= 1; ++b) {
            const auto reg = static_cast<unsigned>(((s << 1) | b) & 0x7Fu);
            const int e0 = (std::popcount(reg & kBccTapG0) & 1) ? 1 : -1;
            const int e1 = (std::popcount(reg & kBccTapG1) & 1) ? 1 : -1;
            const int d0 = (r0 != 0 && r0 != e0) ? 1 : 0;
            const int d1 = (r1 != 0 && r1 != e1) ? 1 : 0;
            const auto ns = static_cast<std::size_t>(reg & 0x3Fu);
            const int cand = base_m + d0 + d1;
            if (cand < next_metric[ns]) {
                next_metric[ns] = cand;
                step_prev[ns] = static_cast<std::uint8_t>(s);
                step_bit[ns] = b;
            }
        }
    }
}

std::vector<std::uint8_t> viterbi_decode_soft_pairs(std::span<const std::int8_t> soft_pairs) {
    const std::size_t n_steps = soft_pairs.size() / 2;
    if (n_steps == 0) return {};

    std::array<int, kViterbiStates> prev_metric{};
    std::array<int, kViterbiStates> next_metric{};
    prev_metric.fill(kViterbiInf);
    prev_metric[0] = 0;

    std::vector<std::array<std::uint8_t, kViterbiStates>> prev_state(n_steps);
    std::vector<std::array<std::uint8_t, kViterbiStates>> dec_bit(n_steps);

    for (std::size_t t = 0; t < n_steps; ++t) {
        viterbi_step_64(soft_pairs[2 * t], soft_pairs[2 * t + 1], prev_metric, next_metric,
                        prev_state[t], dec_bit[t]);
        prev_metric = next_metric;
        if ((t & 255u) == 255u) {
            const int min_m = *std::min_element(prev_metric.begin(), prev_metric.end());
            if (min_m > 0 && min_m < kViterbiInf) {
                for (int& m : prev_metric) {
                    if (m < kViterbiInf) m -= min_m;
                }
            }
        }
    }

    auto best_it = std::min_element(prev_metric.begin(), prev_metric.end());
    auto cur = static_cast<std::size_t>(best_it - prev_metric.begin());
    std::vector<std::uint8_t> out(n_steps);
    for (std::size_t t = n_steps; t-- > 0;) {
        out[t] = dec_bit[t][cur];
        cur = prev_state[t][cur];
    }
    return out;
}

} // namespace

std::uint32_t compute_fcs32(std::span<const std::uint8_t> bytes) noexcept {
    std::uint32_t crc = 0xFFFFFFFFu;
    for (std::uint8_t b : bytes) {
        crc ^= b;
        for (int i = 0; i < 8; ++i) {
            crc = (crc >> 1) ^ ((crc & 1u) ? 0xEDB88320u : 0u);
        }
    }
    return ~crc;
}

std::uint8_t compute_sig_crc8(std::span<const std::uint8_t> bits) noexcept {
    std::uint8_t c = 0xFFu;
    for (std::uint8_t bit : bits) {
        const auto fb = static_cast<std::uint8_t>(((c >> 7) ^ (bit & 1u)) & 1u);
        c = static_cast<std::uint8_t>(c << 1);
        if (fb) c ^= 0x07u;
    }
    return static_cast<std::uint8_t>(~c);
}

std::uint8_t compute_sig_crc4(std::span<const std::uint8_t> bits) noexcept {
    return static_cast<std::uint8_t>((compute_sig_crc8(bits) >> 4) & 0x0Fu);
}

std::uint16_t compute_11b_crc16(std::span<const std::uint8_t> bits) noexcept {
    std::uint16_t crc = 0xFFFFu;
    for (std::uint8_t bit : bits) {
        const auto fb = static_cast<std::uint16_t>(((crc >> 15) ^ (bit & 1u)) & 1u);
        crc = static_cast<std::uint16_t>(crc << 1);
        if (fb) crc ^= 0x1021u;
    }
    return static_cast<std::uint16_t>(~crc);
}

void scramble_ofdm_bits(std::vector<std::uint8_t>& bits, std::uint8_t seed) noexcept {
    std::uint8_t st = (seed & 0x7Fu) ? static_cast<std::uint8_t>(seed & 0x7Fu) : 0x5Du;
    for (auto& b : bits) {
        const auto out = static_cast<std::uint8_t>(((st >> 6) ^ (st >> 3)) & 1u);
        st = static_cast<std::uint8_t>(((st << 1) | out) & 0x7Fu);
        b ^= out;
    }
}

std::vector<std::uint8_t> bcc_encode(std::span<const std::uint8_t> bits, WifiCodeRate rate) {
    std::vector<std::uint8_t> raw;
    raw.reserve(bits.size() * 2);
    unsigned reg = 0;
    for (std::uint8_t bit : bits) {
        reg = ((reg << 1) | (bit & 1u)) & 0x7Fu;
        raw.push_back(static_cast<std::uint8_t>(std::popcount(reg & kBccTapG0) & 1));
        raw.push_back(static_cast<std::uint8_t>(std::popcount(reg & kBccTapG1) & 1));
    }
    if (rate == WifiCodeRate::R1_2) {
        return raw;
    }
    return puncture_bcc_bits(raw, rate);
}

std::vector<std::uint8_t> bcc_viterbi_decode_r12(std::span<const std::uint8_t> coded_bits) {
    const auto soft = depuncture_bcc_soft_pairs(coded_bits, WifiCodeRate::R1_2);
    return viterbi_decode_soft_pairs(soft);
}

std::vector<std::uint8_t> bcc_viterbi_decode(std::span<const std::uint8_t> coded_bits,
                                             WifiCodeRate rate) {
    const auto soft = depuncture_bcc_soft_pairs(coded_bits, rate);
    return viterbi_decode_soft_pairs(soft);
}

void bcc_interleave_symbol_into(std::span<const std::uint8_t> in_bits,
                                std::size_t n_sd,
                                std::size_t n_bpsc,
                                std::size_t stream_idx,
                                std::vector<std::uint8_t>& out) {
    const std::size_t n_cbps = n_sd * n_bpsc;
    if (n_sd == 0 || n_bpsc == 0 || in_bits.size() != n_cbps) {
        out.assign(in_bits.begin(), in_bits.end());
        return;
    }
    // IEEE 802.11ac-2013 §21.3.10.8: VHT 160 MHz BCC interleaves two 234-tone 80 MHz segments.
    const std::size_t seg_sd = (n_sd == 468) ? 234 : n_sd;
    const std::size_t n_segs = n_sd / seg_sd;
    const std::size_t seg_cbps = seg_sd * n_bpsc;
    const std::size_t n_col = select_bcc_ncol(seg_sd);
    out.resize(n_cbps);
    for (std::size_t seg = 0; seg < n_segs; ++seg) {
        const std::size_t base = seg * seg_cbps;
        for (std::size_t k = 0; k < seg_cbps; ++k) {
            const std::size_t r = bcc_interleave_index(k, seg_sd, n_bpsc, n_col, stream_idx);
            out[base + r] = in_bits[base + k] & 1u;
        }
    }
}

std::vector<std::uint8_t> bcc_interleave_symbol(std::span<const std::uint8_t> in_bits,
                                                std::size_t n_sd,
                                                std::size_t n_bpsc,
                                                std::size_t stream_idx) {
    std::vector<std::uint8_t> out;
    bcc_interleave_symbol_into(in_bits, n_sd, n_bpsc, stream_idx, out);
    return out;
}

void bcc_deinterleave_symbol_into(std::span<const std::uint8_t> in_bits,
                                  std::size_t n_sd,
                                  std::size_t n_bpsc,
                                  std::size_t stream_idx,
                                  std::vector<std::uint8_t>& out) {
    const std::size_t n_cbps = n_sd * n_bpsc;
    if (n_sd == 0 || n_bpsc == 0 || in_bits.size() != n_cbps) {
        out.assign(in_bits.begin(), in_bits.end());
        return;
    }
    const std::size_t seg_sd = (n_sd == 468) ? 234 : n_sd;
    const std::size_t n_segs = n_sd / seg_sd;
    const std::size_t seg_cbps = seg_sd * n_bpsc;
    const std::size_t n_col = select_bcc_ncol(seg_sd);
    out.resize(n_cbps);
    for (std::size_t seg = 0; seg < n_segs; ++seg) {
        const std::size_t base = seg * seg_cbps;
        for (std::size_t k = 0; k < seg_cbps; ++k) {
            const std::size_t r = bcc_interleave_index(k, seg_sd, n_bpsc, n_col, stream_idx);
            out[base + k] = in_bits[base + r] & 1u;
        }
    }
}

std::vector<std::uint8_t> bcc_deinterleave_symbol(std::span<const std::uint8_t> in_bits,
                                                  std::size_t n_sd,
                                                  std::size_t n_bpsc,
                                                  std::size_t stream_idx) {
    std::vector<std::uint8_t> out;
    bcc_deinterleave_symbol_into(in_bits, n_sd, n_bpsc, stream_idx, out);
    return out;
}

void segment_parse_stream_bits(std::span<const std::uint8_t> in_bits,
                               std::size_t n_sd,
                               std::size_t n_bpsc,
                               std::vector<std::uint8_t>& out_bits,
                               bool is_vht) {
    const std::size_t n_segs =
        (n_sd == 3920) ? 4u : (((is_vht && n_sd == 468) || n_sd == 1960) ? 2u : 1u);
    const std::size_t n_cbps = n_sd * n_bpsc;
    if (n_segs <= 1 || n_bpsc == 0 || in_bits.size() != n_cbps) {
        out_bits.assign(in_bits.begin(), in_bits.end());
        return;
    }
    const std::size_t s_blk = std::max<std::size_t>(1, n_bpsc / 2);
    const std::size_t seg_cbps = n_cbps / n_segs;
    const std::size_t n_blks = seg_cbps / s_blk;
    out_bits.resize(n_cbps);
    for (std::size_t blk = 0; blk < n_blks; ++blk) {
        for (std::size_t seg = 0; seg < n_segs; ++seg) {
            const std::size_t src = (blk * n_segs + seg) * s_blk;
            const std::size_t dst = seg * seg_cbps + blk * s_blk;
            for (std::size_t b = 0; b < s_blk; ++b) out_bits[dst + b] = in_bits[src + b] & 1u;
        }
    }
}

void segment_deparse_stream_bits(std::span<const std::uint8_t> in_bits,
                                 std::size_t n_sd,
                                 std::size_t n_bpsc,
                                 std::vector<std::uint8_t>& out_bits,
                                 bool is_vht) {
    const std::size_t n_segs =
        (n_sd == 3920) ? 4u : (((is_vht && n_sd == 468) || n_sd == 1960) ? 2u : 1u);
    const std::size_t n_cbps = n_sd * n_bpsc;
    if (n_segs <= 1 || n_bpsc == 0 || in_bits.size() != n_cbps) {
        out_bits.assign(in_bits.begin(), in_bits.end());
        return;
    }
    const std::size_t s_blk = std::max<std::size_t>(1, n_bpsc / 2);
    const std::size_t seg_cbps = n_cbps / n_segs;
    const std::size_t n_blks = seg_cbps / s_blk;
    out_bits.resize(n_cbps);
    for (std::size_t blk = 0; blk < n_blks; ++blk) {
        for (std::size_t seg = 0; seg < n_segs; ++seg) {
            const std::size_t src = seg * seg_cbps + blk * s_blk;
            const std::size_t dst = (blk * n_segs + seg) * s_blk;
            for (std::size_t b = 0; b < s_blk; ++b) out_bits[dst + b] = in_bits[src + b] & 1u;
        }
    }
}

std::array<std::vector<std::uint8_t>, 4> stream_parse_symbol(
    std::span<const std::uint8_t> sym_coded_bits,
    std::size_t n_sts,
    std::size_t n_sd,
    std::size_t n_bpsc) {
    std::array<std::vector<std::uint8_t>, 4> out;
    const std::size_t stream_bits = n_sd * n_bpsc;
    for (std::size_t ss = 0; ss < n_sts && ss < 4; ++ss) {
        out[ss].assign(stream_bits, 0);
    }
    if (n_sts == 0 || n_sts > 4 || stream_bits == 0 ||
        sym_coded_bits.size() < stream_bits * n_sts) {
        return out;
    }
    if (n_sts == 1) {
        std::copy_n(sym_coded_bits.begin(), stream_bits, out[0].begin());
        return out;
    }
    // IEEE 802.11 §19.3.11.7.2: consecutive s = max(1, N_BPSC / 2) bit groups assigned round-robin
    const std::size_t s_blk = std::max<std::size_t>(1, n_bpsc / 2);
    const std::size_t n_blocks = stream_bits / s_blk;
    for (std::size_t blk = 0; blk < n_blocks; ++blk) {
        for (std::size_t ss = 0; ss < n_sts; ++ss) {
            const std::size_t src_base = (blk * n_sts + ss) * s_blk;
            const std::size_t dst_base = blk * s_blk;
            for (std::size_t b = 0; b < s_blk; ++b) {
                out[ss][dst_base + b] = sym_coded_bits[src_base + b] & 1u;
            }
        }
    }
    return out;
}

void stream_deparse_symbol(
    const std::array<std::vector<std::uint8_t>, 4>& stream_bits,
    std::size_t n_sts,
    std::size_t n_sd,
    std::size_t n_bpsc,
    std::span<std::uint8_t> out_sym_coded_bits) {
    const std::size_t per_stream = n_sd * n_bpsc;
    if (n_sts == 0 || n_sts > 4 || per_stream == 0 ||
        out_sym_coded_bits.size() < per_stream * n_sts) {
        return;
    }
    for (std::size_t ss = 0; ss < n_sts; ++ss) {
        if (stream_bits[ss].size() < per_stream) return;
    }
    if (n_sts == 1) {
        std::copy_n(stream_bits[0].begin(), per_stream, out_sym_coded_bits.begin());
        return;
    }
    const std::size_t s_blk = std::max<std::size_t>(1, n_bpsc / 2);
    const std::size_t n_blocks = per_stream / s_blk;
    for (std::size_t blk = 0; blk < n_blocks; ++blk) {
        for (std::size_t ss = 0; ss < n_sts; ++ss) {
            const std::size_t dst_base = (blk * n_sts + ss) * s_blk;
            const std::size_t src_base = blk * s_blk;
            for (std::size_t b = 0; b < s_blk; ++b) {
                out_sym_coded_bits[dst_base + b] = stream_bits[ss][src_base + b] & 1u;
            }
        }
    }
}

} // namespace astrolabe::standards::wifi
