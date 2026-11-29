#include "wifi_coding.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>

namespace astrolabe::standards::wifi {

namespace {

std::size_t select_bcc_ncol(std::size_t n_sd) noexcept {
    // IEEE 802.11-2020 Table 19-7 / Table 21-15 & IEEE 802.11ax-2021 Table 27-32
    if (n_sd == 24) return 8;   // RU26 (24 data + 2 pilot tones)
    if (n_sd == 48) return 16;  // Legacy 20 MHz / RU52
    if (n_sd == 52) return 13;  // HT/VHT 20 MHz & HE-SIG-A / U-SIG / EHT-SIG
    if (n_sd == 102) return 17; // RU106
    if (n_sd == 108) return 18; // HT/VHT 40 MHz
    if (n_sd == 234) return 26; // VHT 80 MHz / HE 20 MHz (RU242)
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
        if (fb) {
            c ^= 0x07u;
        }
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
        if (fb) {
            crc ^= 0x1021u;
        }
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
    std::uint8_t reg = 0;
    for (std::uint8_t bit : bits) {
        reg = static_cast<std::uint8_t>(((reg << 1) | (bit & 1u)) & 0x7Fu);
        const auto a =
            static_cast<std::uint8_t>(std::popcount(static_cast<unsigned>(reg & 0x5Bu)) & 1u);
        const auto b =
            static_cast<std::uint8_t>(std::popcount(static_cast<unsigned>(reg & 0x79u)) & 1u);
        raw.push_back(a);
        raw.push_back(b);
    }

    if (rate == WifiCodeRate::R1_2) {
        return raw;
    }

    std::vector<std::uint8_t> out;
    out.reserve(raw.size());
    if (rate == WifiCodeRate::R2_3) {
        for (std::size_t i = 0; i < raw.size(); ++i) {
            if ((i % 4) != 3) out.push_back(raw[i]);
        }
    } else if (rate == WifiCodeRate::R3_4) {
        for (std::size_t i = 0; i < raw.size(); ++i) {
            const std::size_t m = i % 6;
            if (m == 0 || m == 1 || m == 2 || m == 5) out.push_back(raw[i]);
        }
    } else {
        for (std::size_t i = 0; i < raw.size(); ++i) {
            const std::size_t m = i % 10;
            if (m == 0 || m == 1 || m == 2 || m == 5 || m == 6 || m == 9) out.push_back(raw[i]);
        }
    }
    return out;
}

std::vector<std::uint8_t> bcc_viterbi_decode_r12(std::span<const std::uint8_t> coded_bits) {
    const std::size_t n_steps = coded_bits.size() / 2;
    if (n_steps == 0) return {};

    constexpr int kNumStates = 64;
    constexpr int kInf = 1000000;
    std::array<int, kNumStates> prev_metric{};
    std::array<int, kNumStates> next_metric{};
    prev_metric.fill(kInf);
    prev_metric[0] = 0;

    std::vector<std::array<std::uint8_t, kNumStates>> prev_state(n_steps);
    std::vector<std::array<std::uint8_t, kNumStates>> dec_bit(n_steps);

    for (std::size_t t = 0; t < n_steps; ++t) {
        const std::uint8_t r0 = coded_bits[2 * t] & 1u;
        const std::uint8_t r1 = coded_bits[2 * t + 1] & 1u;
        next_metric.fill(kInf);

        for (int s = 0; s < kNumStates; ++s) {
            if (prev_metric[static_cast<std::size_t>(s)] >= kInf) continue;
            for (std::uint8_t b = 0; b <= 1; ++b) {
                const auto reg = static_cast<std::uint8_t>(((s << 1) | b) & 0x7Fu);
                const auto e0 = static_cast<std::uint8_t>(
                    std::popcount(static_cast<unsigned>(reg & 0x5Bu)) & 1u);
                const auto e1 = static_cast<std::uint8_t>(
                    std::popcount(static_cast<unsigned>(reg & 0x79u)) & 1u);
                const int dist = (r0 != e0 ? 1 : 0) + (r1 != e1 ? 1 : 0);
                const int ns = reg & 0x3Fu;
                const int cand = prev_metric[static_cast<std::size_t>(s)] + dist;
                if (cand < next_metric[static_cast<std::size_t>(ns)]) {
                    next_metric[static_cast<std::size_t>(ns)] = cand;
                    prev_state[t][static_cast<std::size_t>(ns)] = static_cast<std::uint8_t>(s);
                    dec_bit[t][static_cast<std::size_t>(ns)] = b;
                }
            }
        }
        prev_metric = next_metric;
    }

    const int best_s = static_cast<int>(
        std::min_element(prev_metric.begin(), prev_metric.end()) - prev_metric.begin());
    std::vector<std::uint8_t> out(n_steps);
    int cur = best_s;
    for (std::size_t t = n_steps; t-- > 0; ) {
        out[t] = dec_bit[t][static_cast<std::size_t>(cur)];
        cur = prev_state[t][static_cast<std::size_t>(cur)];
    }
    return out;
}

std::vector<std::uint8_t> bcc_viterbi_decode(std::span<const std::uint8_t> coded_bits,
                                             WifiCodeRate rate) {
    if (rate == WifiCodeRate::R1_2) {
        return bcc_viterbi_decode_r12(coded_bits);
    }

    // Depuncture into tri-state soft symbols {-1, 0 (erasure), +1} matching bcc_encode() patterns
    std::vector<int> depunc;
    const auto to_pm1 = [](std::uint8_t b) noexcept { return (b & 1u) ? 1 : -1; };
    if (rate == WifiCodeRate::R2_3) {
        depunc.reserve((coded_bits.size() / 3) * 4);
        for (std::size_t i = 0; i + 3 <= coded_bits.size(); i += 3) {
            depunc.push_back(to_pm1(coded_bits[i]));
            depunc.push_back(to_pm1(coded_bits[i + 1]));
            depunc.push_back(to_pm1(coded_bits[i + 2]));
            depunc.push_back(0);
        }
    } else if (rate == WifiCodeRate::R3_4) {
        depunc.reserve((coded_bits.size() / 4) * 6);
        for (std::size_t i = 0; i + 4 <= coded_bits.size(); i += 4) {
            depunc.push_back(to_pm1(coded_bits[i]));
            depunc.push_back(to_pm1(coded_bits[i + 1]));
            depunc.push_back(to_pm1(coded_bits[i + 2]));
            depunc.push_back(0);
            depunc.push_back(0);
            depunc.push_back(to_pm1(coded_bits[i + 3]));
        }
    } else {
        depunc.reserve((coded_bits.size() / 6) * 10);
        for (std::size_t i = 0; i + 6 <= coded_bits.size(); i += 6) {
            depunc.push_back(to_pm1(coded_bits[i]));
            depunc.push_back(to_pm1(coded_bits[i + 1]));
            depunc.push_back(to_pm1(coded_bits[i + 2]));
            depunc.push_back(0);
            depunc.push_back(0);
            depunc.push_back(to_pm1(coded_bits[i + 3]));
            depunc.push_back(to_pm1(coded_bits[i + 4]));
            depunc.push_back(0);
            depunc.push_back(0);
            depunc.push_back(to_pm1(coded_bits[i + 5]));
        }
    }

    const std::size_t n_steps = depunc.size() / 2;
    if (n_steps == 0) return {};

    constexpr int kNumStates = 64;
    constexpr int kInf = 1000000;
    std::array<int, kNumStates> prev_metric{};
    std::array<int, kNumStates> next_metric{};
    prev_metric.fill(kInf);
    prev_metric[0] = 0;

    std::vector<std::array<std::uint8_t, kNumStates>> prev_state(n_steps);
    std::vector<std::array<std::uint8_t, kNumStates>> dec_bit(n_steps);

    for (std::size_t t = 0; t < n_steps; ++t) {
        const int r0 = depunc[2 * t];
        const int r1 = depunc[2 * t + 1];
        next_metric.fill(kInf);

        for (int s = 0; s < kNumStates; ++s) {
            if (prev_metric[static_cast<std::size_t>(s)] >= kInf) continue;
            for (std::uint8_t b = 0; b <= 1; ++b) {
                const auto reg = static_cast<std::uint8_t>(((s << 1) | b) & 0x7Fu);
                const int e0 =
                    (std::popcount(static_cast<unsigned>(reg & 0x5Bu)) & 1u) ? 1 : -1;
                const int e1 =
                    (std::popcount(static_cast<unsigned>(reg & 0x79u)) & 1u) ? 1 : -1;
                const int d0 = (r0 != 0 && r0 != e0) ? 1 : 0;
                const int d1 = (r1 != 0 && r1 != e1) ? 1 : 0;
                const int ns = reg & 0x3Fu;
                const int cand = prev_metric[static_cast<std::size_t>(s)] + d0 + d1;
                if (cand < next_metric[static_cast<std::size_t>(ns)]) {
                    next_metric[static_cast<std::size_t>(ns)] = cand;
                    prev_state[t][static_cast<std::size_t>(ns)] = static_cast<std::uint8_t>(s);
                    dec_bit[t][static_cast<std::size_t>(ns)] = b;
                }
            }
        }
        prev_metric = next_metric;
    }

    const int best_s = static_cast<int>(
        std::min_element(prev_metric.begin(), prev_metric.end()) - prev_metric.begin());
    std::vector<std::uint8_t> out(n_steps);
    int cur = best_s;
    for (std::size_t t = n_steps; t-- > 0; ) {
        out[t] = dec_bit[t][static_cast<std::size_t>(cur)];
        cur = prev_state[t][static_cast<std::size_t>(cur)];
    }
    return out;
}

std::vector<std::uint8_t> bcc_interleave_symbol(std::span<const std::uint8_t> in_bits,
                                                std::size_t n_sd,
                                                std::size_t n_bpsc,
                                                std::size_t stream_idx) {
    const std::size_t n_cbps = n_sd * n_bpsc;
    if (n_sd == 0 || n_bpsc == 0 || in_bits.size() != n_cbps) {
        return std::vector<std::uint8_t>(in_bits.begin(), in_bits.end());
    }
    const std::size_t n_col = select_bcc_ncol(n_sd);
    std::vector<std::uint8_t> out(n_cbps, 0);
    for (std::size_t k = 0; k < n_cbps; ++k) {
        const std::size_t r = bcc_interleave_index(k, n_sd, n_bpsc, n_col, stream_idx);
        out[r] = in_bits[k] & 1u;
    }
    return out;
}

std::vector<std::uint8_t> bcc_deinterleave_symbol(std::span<const std::uint8_t> in_bits,
                                                  std::size_t n_sd,
                                                  std::size_t n_bpsc,
                                                  std::size_t stream_idx) {
    const std::size_t n_cbps = n_sd * n_bpsc;
    if (n_sd == 0 || n_bpsc == 0 || in_bits.size() != n_cbps) {
        return std::vector<std::uint8_t>(in_bits.begin(), in_bits.end());
    }
    const std::size_t n_col = select_bcc_ncol(n_sd);
    std::vector<std::uint8_t> out(n_cbps, 0);
    for (std::size_t k = 0; k < n_cbps; ++k) {
        const std::size_t r = bcc_interleave_index(k, n_sd, n_bpsc, n_col, stream_idx);
        out[k] = in_bits[r] & 1u;
    }
    return out;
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
        if (stream_bits[ss].size() < per_stream) {
            return;
        }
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
