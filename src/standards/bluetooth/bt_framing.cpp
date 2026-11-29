#include "bt_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fir_filter.hpp>
#include <astrolabe/dsp/spectrum_stitcher.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <numbers>

namespace astrolabe::standards::bt_detail {

BtPayloadPattern parse_payload_pattern(std::string_view s) {
    const std::string up = to_upper(s);
    if (up == "1010" || up == "10101010" || up == "ALT" || up == "F2") {
        return BtPayloadPattern::Alt1010;
    }
    if (up == "11110000" || up == "0F" || up == "F0" || up == "F1") {
        return BtPayloadPattern::Rep11110000;
    }
    return BtPayloadPattern::Prbs9;
}

std::vector<std::uint8_t> generate_payload_bits(BtPayloadPattern pat, std::size_t num_bytes) {
    std::vector<std::uint8_t> bits;
    bits.reserve(num_bytes * 8);
    if (pat == BtPayloadPattern::Alt1010) {
        for (std::size_t i = 0; i < num_bytes * 8; ++i) {
            bits.push_back(static_cast<std::uint8_t>((i & 1u) == 0 ? 1 : 0));
        }
        return bits;
    }
    if (pat == BtPayloadPattern::Rep11110000) {
        for (std::size_t i = 0; i < num_bytes * 8; ++i) {
            bits.push_back(static_cast<std::uint8_t>(((i / 4) & 1u) == 0 ? 1 : 0));
        }
        return bits;
    }

    std::uint16_t lfsr = 0x1FFu;
    for (std::size_t i = 0; i < num_bytes * 8; ++i) {
        const auto out_bit = static_cast<std::uint8_t>(lfsr & 1u);
        bits.push_back(out_bit);
        const std::uint16_t fb = ((lfsr >> 0) ^ (lfsr >> 4)) & 1u;
        lfsr = static_cast<std::uint16_t>((lfsr >> 1) | (fb << 8));
    }
    return bits;
}

void append_bits_lsb(std::vector<std::uint8_t>& dst, std::uint64_t val, std::size_t nbits) {
    for (std::size_t i = 0; i < nbits; ++i) {
        dst.push_back(static_cast<std::uint8_t>((val >> i) & 1u));
    }
}

std::uint32_t compute_ble_crc24(const std::vector<std::uint8_t>& pdu_bits, std::uint32_t init) {
    std::uint32_t state = init & 0xFFFFFFu;
    constexpr std::uint32_t kPoly = 0x00065Bu;
    for (std::uint8_t bit : pdu_bits) {
        const std::uint32_t msb = (state >> 23) & 1u;
        state = (state << 1) & 0xFFFFFFu;
        if ((msb ^ (bit & 1u)) != 0u) {
            state ^= kPoly;
        }
    }
    return state;
}

std::uint16_t compute_bt_crc16(const std::vector<std::uint8_t>& bits, std::uint16_t init) {
    std::uint16_t crc = init;
    for (std::uint8_t b : bits) {
        const auto msb = static_cast<std::uint16_t>((crc >> 15) & 1u);
        crc = static_cast<std::uint16_t>(crc << 1);
        if ((msb ^ (b & 1u)) != 0u) {
            crc ^= 0x1021u;
        }
    }
    return crc;
}

void apply_bt_whitening(std::vector<std::uint8_t>& bits, std::uint8_t channel_idx) {
    auto lfsr = static_cast<std::uint8_t>((channel_idx & 0x3Fu) | 0x40u);
    for (auto& b : bits) {
        const auto out = static_cast<std::uint8_t>((lfsr >> 6) & 1u);
        b ^= out;
        lfsr = static_cast<std::uint8_t>(((lfsr << 1) & 0x7Eu) | out);
        if (out) {
            lfsr ^= 0x10u;
        }
    }
}

std::vector<double> build_gfsk_gaussian_pulse(std::size_t sps, double bt) {
    const int span_syms = 3;
    const int half_len = static_cast<int>(sps) * span_syms / 2;
    const int len = 2 * half_len + 1;
    const double alpha = std::numbers::pi * bt * std::sqrt(2.0 / std::log(2.0));

    std::vector<double> g(static_cast<std::size_t>(len));
    double sum = 0.0;
    for (int i = 0; i < len; ++i) {
        const double t_norm = static_cast<double>(i - half_len) / static_cast<double>(sps);
        const double val =
            0.5 * (std::erf(alpha * (t_norm + 0.5)) - std::erf(alpha * (t_norm - 0.5)));
        g[static_cast<std::size_t>(i)] = val;
        sum += val;
    }
    if (sum > 1e-12) {
        for (double& v : g) v /= sum;
    }
    return g;
}

std::vector<ComplexF> modulate_gfsk(const std::vector<std::uint8_t>& bits,
                                    double sym_rate_hz,
                                    double sample_rate_hz,
                                    double mod_index_h,
                                    double bt) {
    const auto sps = static_cast<std::size_t>(std::max(2.0, std::round(sample_rate_hz / sym_rate_hz)));
    const std::size_t total_samples = bits.size() * sps;
    const auto pulse = build_gfsk_gaussian_pulse(sps, bt);
    const std::size_t half = pulse.size() / 2;

    std::vector<double> freq_inst(total_samples, 0.0);
    const double peak_dev_hz = 0.5 * mod_index_h * sym_rate_hz;

    for (std::size_t b = 0; b < bits.size(); ++b) {
        const double sym = (bits[b] != 0) ? 1.0 : -1.0;
        const std::size_t center = b * sps + sps / 2;
        for (std::size_t k = 0; k < pulse.size(); ++k) {
            const std::int64_t idx =
                static_cast<std::int64_t>(center + k) - static_cast<std::int64_t>(half);
            if (idx >= 0 && static_cast<std::size_t>(idx) < total_samples) {
                freq_inst[static_cast<std::size_t>(idx)] +=
                    sym * peak_dev_hz * pulse[k] * static_cast<double>(sps);
            }
        }
    }

    std::vector<ComplexF> out(total_samples);
    double phase = 0.0;
    const double scale = 2.0 * std::numbers::pi / sample_rate_hz;
    for (std::size_t n = 0; n < total_samples; ++n) {
        phase = wrap_pi(phase + scale * freq_inst[n]);
        out[n] = ComplexF(static_cast<float>(std::cos(phase)),
                          static_cast<float>(std::sin(phase)));
    }
    return out;
}

std::vector<ComplexF> resample_iq_cubic(std::span<const ComplexF> in,
                                        double fs_in_hz,
                                        double fs_out_hz) {
    if (in.empty() || fs_in_hz <= 0.0 || fs_out_hz <= 0.0) {
        return {};
    }
    if (std::abs(fs_in_hz - fs_out_hz) <= 1e-5 * fs_out_hz) {
        return std::vector<ComplexF>(in.begin(), in.end());
    }

    std::vector<ComplexF> prefiltered;
    std::span<const ComplexF> src = in;
    if (fs_out_hz < fs_in_hz) {
        const double cutoff = std::min(0.45, 0.45 * (fs_out_hz / fs_in_hz));
        const auto taps = dsp::build_lowpass_fir(cutoff, 31);
        prefiltered = dsp::convolve_same_real_fir(in, taps);
        src = prefiltered;
    }

    const double step = fs_in_hz / fs_out_hz;
    const auto out_len = static_cast<std::size_t>(
        std::max<double>(1.0, std::round(static_cast<double>(src.size()) * fs_out_hz / fs_in_hz)));
    std::vector<ComplexF> out(out_len);
    const auto max_idx = static_cast<std::int64_t>(src.size() - 1);

    const auto sample_clamped = [&](std::int64_t idx) noexcept -> ComplexF {
        const auto c = static_cast<std::size_t>(std::clamp<std::int64_t>(idx, 0, max_idx));
        return src[c];
    };

    for (std::size_t k = 0; k < out_len; ++k) {
        const double pos = static_cast<double>(k) * step;
        const auto i1 = static_cast<std::int64_t>(std::floor(pos));
        const auto mu = static_cast<float>(pos - static_cast<double>(i1));
        const ComplexF y0 = sample_clamped(i1 - 1);
        const ComplexF y1 = sample_clamped(i1);
        const ComplexF y2 = sample_clamped(i1 + 1);
        const ComplexF y3 = sample_clamped(i1 + 2);

        // Catmull-Rom 4-point cubic Hermite interpolation
        const ComplexF a0 = -0.5f * y0 + 1.5f * y1 - 1.5f * y2 + 0.5f * y3;
        const ComplexF a1 = y0 - 2.5f * y1 + 2.0f * y2 - 0.5f * y3;
        const ComplexF a2 = -0.5f * y0 + 0.5f * y2;
        const ComplexF a3 = y1;
        out[k] = ((a0 * mu + a1) * mu + a2) * mu + a3;
    }
    return out;
}

namespace {

void append_fec_coded_block(std::vector<std::uint8_t>& out_syms,
                            const std::vector<std::uint8_t>& in_bits,
                            bool map_s8) {
    // Bluetooth Core v5.4 Vol 6 Part B §3.3.1: non-systematic rate-1/2 K=4 (17, 15)_8 encoder:
    //   G0(D) = 1 + D + D^2 + D^3, G1(D) = 1 + D^2 + D^3
    std::uint8_t s0 = 0;
    std::uint8_t s1 = 0;
    std::uint8_t s2 = 0;
    auto emit_coded_bit = [&](std::uint8_t c) {
        if (!map_s8) {
            out_syms.push_back(c & 1u);
        } else if ((c & 1u) == 0u) {
            // S=8 pattern mapper: 0 -> 0011
            out_syms.insert(out_syms.end(), {0u, 0u, 1u, 1u});
        } else {
            // S=8 pattern mapper: 1 -> 1100
            out_syms.insert(out_syms.end(), {1u, 1u, 0u, 0u});
        }
    };

    for (std::uint8_t raw_b : in_bits) {
        const std::uint8_t b = raw_b & 1u;
        const std::uint8_t c0 = b ^ s0 ^ s1 ^ s2;
        const std::uint8_t c1 = b ^ s1 ^ s2;
        s2 = s1;
        s1 = s0;
        s0 = b;
        emit_coded_bit(c0);
        emit_coded_bit(c1);
    }
}

} // namespace

std::vector<std::uint8_t> encode_ble_coded_symbols(
    const std::vector<std::uint8_t>& pdu_and_crc_bits,
    bool is_s8) {
    std::vector<std::uint8_t> syms;
    syms.reserve(80 + 296 + (pdu_and_crc_bits.size() + 3) * (is_s8 ? 8u : 2u));

    // 1. Preamble: 10 repetitions of '00111100' (80 symbols at 1 MSym/s)
    static constexpr std::array<std::uint8_t, 8> kCodedPreamble = {0, 0, 1, 1, 1, 1, 0, 0};
    for (int rep = 0; rep < 10; ++rep) {
        syms.insert(syms.end(), kCodedPreamble.begin(), kCodedPreamble.end());
    }

    // 2. FEC Block 1 (always S=8): Access Address (32b) + CI (2b: 00=S8, 01=S2) + TERM1 (3b '000')
    std::vector<std::uint8_t> blk1;
    blk1.reserve(37);
    append_bits_lsb(blk1, 0x71764129u, 32);
    if (is_s8) {
        blk1.push_back(0u);
        blk1.push_back(0u);
    } else {
        blk1.push_back(1u);
        blk1.push_back(0u);
    }
    blk1.insert(blk1.end(), {0u, 0u, 0u});
    append_fec_coded_block(syms, blk1, /*map_s8=*/true);

    // 3. FEC Block 2 (S=8 or S=2): PDU + CRC24 + TERM2 (3b '000')
    std::vector<std::uint8_t> blk2 = pdu_and_crc_bits;
    blk2.insert(blk2.end(), {0u, 0u, 0u});
    append_fec_coded_block(syms, blk2, is_s8);
    return syms;
}

std::optional<int> decode_ble_coded_ci(std::span<const double> sym_freq, double cfo_hz) {
    // Require at least 48 coded preamble symbols ('00111100' x 6) + 296 FEC Block 1 symbols
    constexpr std::size_t kPreCheck = 48;
    constexpr std::size_t kBlk1Syms = 296; // 37 bits * 2 coded * 4 S=8 pattern
    if (sym_freq.size() < kPreCheck + kBlk1Syms) {
        return std::nullopt;
    }

    // Build known reference pattern: 48 preamble symbols + first 256 symbols (32-bit Access Addr)
    std::vector<double> ref_pat;
    ref_pat.reserve(kPreCheck + 256);
    static constexpr std::array<double, 8> kPre8 = {-1.0, -1.0, +1.0, +1.0, +1.0, +1.0, -1.0, -1.0};
    for (std::size_t r = 0; r < kPreCheck / 8; ++r) {
        ref_pat.insert(ref_pat.end(), kPre8.begin(), kPre8.end());
    }
    std::vector<std::uint8_t> aa_bits;
    append_bits_lsb(aa_bits, 0x71764129u, 32);
    std::vector<std::uint8_t> aa_syms;
    append_fec_coded_block(aa_syms, aa_bits, /*map_s8=*/true);
    for (std::size_t i = 0; i < 256 && i < aa_syms.size(); ++i) {
        ref_pat.push_back(aa_syms[i] ? 1.0 : -1.0);
    }

    const std::size_t max_off = std::min<std::size_t>(48, sym_freq.size() - (kPreCheck + kBlk1Syms));
    std::size_t best_off = 0;
    double best_corr = -1.0;
    for (std::size_t off = 0; off <= max_off; ++off) {
        double dot = 0.0;
        double e_rx = 0.0;
        for (std::size_t k = 0; k < ref_pat.size(); ++k) {
            const double x = sym_freq[off + k] - cfo_hz;
            dot += x * ref_pat[k];
            e_rx += x * x;
        }
        const double norm_c = dot / std::sqrt(std::max(1e-18, e_rx * static_cast<double>(ref_pat.size())));
        if (norm_c > best_corr) {
            best_corr = norm_c;
            best_off = off;
        }
    }
    // Reject non-Coded (e.g. BLE 1M '01010101' preamble + uncoded AA) bursts
    if (best_corr < 0.65) {
        return std::nullopt;
    }

    // Soft-despread S=8 pattern (0 -> 0011, 1 -> 1100) and run 8-state K=4 Viterbi over 37 bits
    const std::size_t blk1_start = best_off + kPreCheck;
    std::array<double, 74> soft_c{};
    for (std::size_t i = 0; i < 74; ++i) {
        const std::size_t base = blk1_start + i * 4;
        // Positive metric favors coded bit 1 ('1100'), negative favors coded bit 0 ('0011')
        soft_c[i] = (sym_freq[base + 0] - cfo_hz) + (sym_freq[base + 1] - cfo_hz) -
                    (sym_freq[base + 2] - cfo_hz) - (sym_freq[base + 3] - cfo_hz);
    }

    constexpr int kStates = 8;
    std::array<double, kStates> pm{};
    pm.fill(-1e30);
    pm[0] = 0.0;
    std::array<std::array<std::uint8_t, kStates>, 37> prev_st{};
    std::array<std::array<std::uint8_t, kStates>, 37> dec_b{};

    for (std::size_t t = 0; t < 37; ++t) {
        std::array<double, kStates> next_pm{};
        next_pm.fill(-1e30);
        const double r0 = soft_c[2 * t];
        const double r1 = soft_c[2 * t + 1];
        for (int st = 0; st < kStates; ++st) {
            if (pm[static_cast<std::size_t>(st)] <= -1e29) continue;
            const std::uint8_t s0 = (st >> 0) & 1u;
            const std::uint8_t s1 = (st >> 1) & 1u;
            const std::uint8_t s2 = (st >> 2) & 1u;
            for (std::uint8_t b = 0; b <= 1; ++b) {
                const std::uint8_t c0 = b ^ s0 ^ s1 ^ s2;
                const std::uint8_t c1 = b ^ s1 ^ s2;
                const double bm = (c0 ? r0 : -r0) + (c1 ? r1 : -r1);
                const auto next_s = static_cast<std::size_t>((s1 << 2) | (s0 << 1) | b);
                const double cand = pm[static_cast<std::size_t>(st)] + bm;
                if (cand > next_pm[next_s]) {
                    next_pm[next_s] = cand;
                    prev_st[t][next_s] = static_cast<std::uint8_t>(st);
                    dec_b[t][next_s] = b;
                }
            }
        }
        pm = next_pm;
    }

    // TERM1 ('000') returns encoder to state 0
    std::array<std::uint8_t, 37> bits{};
    std::size_t cur = 0;
    for (std::size_t t = 37; t-- > 0; ) {
        bits[t] = dec_b[t][cur];
        cur = prev_st[t][cur];
    }

    std::uint32_t rx_aa = 0;
    for (std::size_t i = 0; i < 32; ++i) {
        rx_aa |= (static_cast<std::uint32_t>(bits[i] & 1u) << i);
    }
    if (rx_aa != 0x71764129u || bits[34] != 0 || bits[35] != 0 || bits[36] != 0) {
        return std::nullopt;
    }
    // CI (2 bits): 00 = S=8, b0=1,b1=0 (01 binary value 1) = S=2
    if (bits[32] == 0 && bits[33] == 0) return 8;
    if (bits[32] == 1 && bits[33] == 0) return 2;
    return std::nullopt;
}


} // namespace astrolabe::standards::bt_detail
