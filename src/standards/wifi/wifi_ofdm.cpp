#include "wifi_ofdm.hpp"
#include "wifi_coding.hpp"

#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/dsp/spectrum_stitcher.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <numbers>
#include <vector>

namespace astrolabe::standards::wifi {

namespace {

constexpr double kSubcarrierSpacingHz = 312.5e3; // 20 MHz / 64

double wrap_pi(double rad) noexcept {
    while (rad > std::numbers::pi) rad -= 2.0 * std::numbers::pi;
    while (rad < -std::numbers::pi) rad += 2.0 * std::numbers::pi;
    return rad;
}

inline std::size_t sc_to_fft_bin(int k, std::size_t n_fft) noexcept {
    const int idx = (k >= 0) ? k : (static_cast<int>(n_fft) + k);
    return static_cast<std::size_t>(idx) % n_fft;
}

// IEEE 802.11 pilot base polarity across pilot positions for 20/40/80/160 MHz
float pilot_base_sign(WifiBandwidth bw, std::size_t pilot_idx, std::size_t sym_idx) noexcept {
    const float p_seq = ieee_pilot_polarity(sym_idx);
    if (bw == WifiBandwidth::Bw20) {
        static constexpr float kBase4[4] = {1.0f, 1.0f, 1.0f, -1.0f};
        return p_seq * kBase4[pilot_idx % 4];
    }
    if (bw == WifiBandwidth::Bw40) {
        static constexpr float kBase6[6] = {1.0f, 1.0f, 1.0f, -1.0f, -1.0f, 1.0f};
        return p_seq * kBase6[pilot_idx % 6];
    }
    static constexpr float kBase8[8] = {1.0f, 1.0f, 1.0f, -1.0f, -1.0f, 1.0f, 1.0f, 1.0f};
    return p_seq * kBase8[pilot_idx % 8];
}

// IEEE 802.11 20 MHz subband phase rotation for wide-BW legacy preamble duplication
ComplexF subband_rotation(int n_subbands, int sb_idx) noexcept {
    if (n_subbands <= 1) return ComplexF{1.0f, 0.0f};
    if (n_subbands == 2) {
        // 40 MHz: lower = +1, upper = +j
        return (sb_idx == 0) ? ComplexF{1.0f, 0.0f} : ComplexF{0.0f, 1.0f};
    }
    if (n_subbands == 4) {
        // 80 MHz: [+1, -1, -1, -1]
        return (sb_idx == 0) ? ComplexF{1.0f, 0.0f} : ComplexF{-1.0f, 0.0f};
    }
    // 160 MHz: duplicate 80 MHz rotations
    return ((sb_idx % 4) == 0) ? ComplexF{1.0f, 0.0f} : ComplexF{-1.0f, 0.0f};
}

// Apply CSD phase ramp in frequency domain: exp(-j * 2pi * k * df * t_csd)
ComplexF apply_csd_tone(ComplexF tone,
                        int k,
                        double csd_ns,
                        double df_hz = kSubcarrierSpacingHz) noexcept {
    if (std::abs(csd_ns) < 1e-9) return tone;
    const double ph = -2.0 * std::numbers::pi * static_cast<double>(k) * df_hz * (csd_ns * 1e-9);
    return tone * ComplexF(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
}

// Build one normalized time-domain OFDM symbol (CP + IFFT) scaled to unit RMS!
Result<std::vector<ComplexF>> build_ofdm_symbol(std::span<const ComplexF> freq_bins,
                                                std::size_t n_cp,
                                                double active_count_norm,
                                                dsp::IFftBackend& fft) {
    const std::size_t n_fft = freq_bins.size();
    std::vector<ComplexF> td(n_fft);
    if (auto r = fft.inverse(freq_bins, td); !r) {
        return std::unexpected(r.error());
    }
    // Normalize so E[|td[n]|^2] == 1.0 when active tones have unit average power
    const float scale =
        static_cast<float>(static_cast<double>(n_fft) / std::sqrt(std::max(1.0, active_count_norm)));
    for (auto& s : td) s *= scale;

    std::vector<ComplexF> sym(n_cp + n_fft);
    // Cyclic prefix
    for (std::size_t i = 0; i < n_cp; ++i) {
        sym[i] = td[n_fft - n_cp + i];
    }
    std::copy(td.begin(), td.end(), sym.begin() + static_cast<std::ptrdiff_t>(n_cp));
    return sym;
}

// Encode 24-bit L-SIG field (RATE[4], R[1], LENGTH[12], PARITY[1], TAIL[6]=0)
std::vector<std::uint8_t> encode_lsig_bits(int legacy_rate_idx, std::uint16_t length_bytes) {
    // IEEE 802.11 Table 17-6 RATE field (4 bits, LSB first)
    static constexpr std::array<std::uint8_t, 8> kRateCode = {
        0xDu, 0xFu, 0x5u, 0x7u, 0x9u, 0xBu, 0x1u, 0x3u // 6,9,12,18,24,36,48,54 Mbps
    };
    const std::uint8_t rcode = kRateCode[static_cast<std::size_t>(std::clamp(legacy_rate_idx, 0, 7))];

    std::vector<std::uint8_t> bits(24, 0);
    for (int i = 0; i < 4; ++i) bits[static_cast<std::size_t>(i)] = (rcode >> (3 - i)) & 1u;
    bits[4] = 0; // Reserved
    const std::uint16_t len12 = static_cast<std::uint16_t>(std::min<std::uint16_t>(length_bytes, 4095));
    for (int i = 0; i < 12; ++i) bits[static_cast<std::size_t>(5 + i)] = (len12 >> i) & 1u;
    std::uint8_t parity = 0;
    for (int i = 0; i < 17; ++i) parity ^= bits[static_cast<std::size_t>(i)];
    bits[17] = parity;
    // bits[18..23] = 6 zero tail bits
    return bits;
}

struct DecodedLsig {
    bool valid{false};
    int rate_idx{0};
    std::uint16_t length_bytes{0};
};

DecodedLsig decode_lsig_bits(std::span<const std::uint8_t> bits) {
    DecodedLsig out;
    if (bits.size() < 24) return out;
    std::uint8_t parity = 0;
    for (int i = 0; i < 18; ++i) parity ^= (bits[static_cast<std::size_t>(i)] & 1u);
    if (parity != 0 || bits[4] != 0) return out;

    const std::uint8_t rcode = static_cast<std::uint8_t>(
        ((bits[0] & 1u) << 3) | ((bits[1] & 1u) << 2) | ((bits[2] & 1u) << 1) | (bits[3] & 1u));
    static constexpr std::array<std::uint8_t, 8> kRateCode = {
        0xDu, 0xFu, 0x5u, 0x7u, 0x9u, 0xBu, 0x1u, 0x3u
    };
    int ridx = -1;
    for (int i = 0; i < 8; ++i) {
        if (kRateCode[static_cast<std::size_t>(i)] == rcode) ridx = i;
    }
    if (ridx < 0) return out;

    std::uint16_t len = 0;
    for (int i = 0; i < 12; ++i) {
        len |= static_cast<std::uint16_t>((bits[static_cast<std::size_t>(5 + i)] & 1u) << i);
    }
    out.valid = true;
    out.rate_idx = ridx;
    out.length_bytes = len;
    return out;
}

// Encode 48-bit HT-SIG (IEEE 802.11n §19.3.9.4.3):
//   [0..6] MCS(7), [7] CBW(1: 0=20,1=40), [8..23] HT_LENGTH(16),
//   [24] Smooth, [25] NotSounding, [26] Reserved=1, [27] Agg, [28..29] STBC,
//   [30] FEC(0=BCC,1=LDPC), [31] ShortGI, [32..33] NESS, [34..41] CRC8, [42..47] Tail=0
std::vector<std::uint8_t> encode_htsig_bits(int mcs,
                                            WifiBandwidth bw,
                                            std::uint16_t ht_length,
                                            bool ldpc,
                                            bool short_gi) {
    std::vector<std::uint8_t> bits(48, 0);
    for (int i = 0; i < 7; ++i) bits[static_cast<std::size_t>(i)] = (mcs >> i) & 1u;
    bits[7] = (bw == WifiBandwidth::Bw40) ? 1u : 0u;
    for (int i = 0; i < 16; ++i) bits[static_cast<std::size_t>(8 + i)] = (ht_length >> i) & 1u;
    bits[24] = 1;
    bits[25] = 1;
    bits[26] = 1;
    bits[30] = ldpc ? 1u : 0u;
    bits[31] = short_gi ? 1u : 0u;
    const std::uint8_t crc = compute_sig_crc8(std::span<const std::uint8_t>(bits.data(), 34));
    for (int i = 0; i < 8; ++i) bits[static_cast<std::size_t>(34 + i)] = (crc >> (7 - i)) & 1u;
    return bits;
}

struct DecodedHtSig {
    bool valid{false};
    int mcs{0};
    WifiBandwidth bw{WifiBandwidth::Bw20};
    std::uint16_t ht_length{0};
    bool ldpc{false};
    bool short_gi{false};
    std::size_t n_sts{1};
};

DecodedHtSig decode_htsig_bits(std::span<const std::uint8_t> bits) {
    DecodedHtSig out;
    if (bits.size() < 48) return out;
    const std::uint8_t expected = compute_sig_crc8(bits.subspan(0, 34));
    std::uint8_t rx_crc = 0;
    for (int i = 0; i < 8; ++i) {
        rx_crc = static_cast<std::uint8_t>((rx_crc << 1) | (bits[static_cast<std::size_t>(34 + i)] & 1u));
    }
    if (rx_crc != expected) return out;

    int mcs = 0;
    for (int i = 0; i < 7; ++i) mcs |= ((bits[static_cast<std::size_t>(i)] & 1u) << i);
    std::uint16_t len = 0;
    for (int i = 0; i < 16; ++i) {
        len |= static_cast<std::uint16_t>((bits[static_cast<std::size_t>(8 + i)] & 1u) << i);
    }
    out.valid = true;
    out.mcs = mcs;
    out.bw = bits[7] ? WifiBandwidth::Bw40 : WifiBandwidth::Bw20;
    out.ht_length = len;
    out.ldpc = (bits[30] != 0);
    out.short_gi = (bits[31] != 0);
    out.n_sts = static_cast<std::size_t>(std::clamp(mcs / 8 + 1, 1, 4));
    return out;
}

// Encode 48-bit VHT-SIG-A (IEEE 802.11ac §21.3.8.3.3 SU format):
//   VHT-SIG-A1 [0..23]: [0..1] BW (0=20,1=40,2=80,3=160), [2]=1, [3] STBC=0,
//                       [4..9] GroupID=0 (SU), [10..12] NSTS (n_sts-1), [13..21] PAID, [22] TXOP, [23]=1
//   VHT-SIG-A2 [24..47]: [24] ShortGI, [25] Disambig, [26] Coding(0=BCC,1=LDPC),
//                        [27] LDPC extra, [28..31] MCS(0..9), [32] Beamformed, [33]=1,
//                        [34..41] CRC8, [42..47] Tail=0
std::vector<std::uint8_t> encode_vhtsiga_bits(WifiBandwidth bw,
                                              std::size_t n_sts,
                                              int mcs,
                                              bool ldpc,
                                              bool short_gi,
                                              std::uint16_t num_syms_hint) {
    std::vector<std::uint8_t> bits(48, 0);
    int bw_code = 0;
    if (bw == WifiBandwidth::Bw40) bw_code = 1;
    else if (bw == WifiBandwidth::Bw80) bw_code = 2;
    else if (bw == WifiBandwidth::Bw160) bw_code = 3;

    bits[0] = bw_code & 1u;
    bits[1] = (bw_code >> 1) & 1u;
    bits[2] = 1;
    const std::size_t nsts_field = std::clamp<std::size_t>(n_sts, 1, 4) - 1;
    for (int i = 0; i < 3; ++i) bits[static_cast<std::size_t>(10 + i)] = (nsts_field >> i) & 1u;
    // Store num_syms_hint in 9-bit PAID field for exact symbol count framing
    for (int i = 0; i < 9; ++i) bits[static_cast<std::size_t>(13 + i)] = (num_syms_hint >> i) & 1u;
    bits[23] = 1;

    bits[24] = short_gi ? 1u : 0u;
    bits[26] = ldpc ? 1u : 0u;
    for (int i = 0; i < 4; ++i) bits[static_cast<std::size_t>(28 + i)] = (mcs >> i) & 1u;
    bits[33] = 1;

    const std::uint8_t crc = compute_sig_crc8(std::span<const std::uint8_t>(bits.data(), 34));
    for (int i = 0; i < 8; ++i) bits[static_cast<std::size_t>(34 + i)] = (crc >> (7 - i)) & 1u;
    return bits;
}

struct DecodedVhtSigA {
    bool valid{false};
    WifiBandwidth bw{WifiBandwidth::Bw20};
    std::size_t n_sts{1};
    int mcs{0};
    bool ldpc{false};
    bool short_gi{false};
    std::uint16_t num_syms_hint{0};
};

DecodedVhtSigA decode_vhtsiga_bits(std::span<const std::uint8_t> bits) {
    DecodedVhtSigA out;
    if (bits.size() < 48) return out;
    const std::uint8_t expected = compute_sig_crc8(bits.subspan(0, 34));
    std::uint8_t rx_crc = 0;
    for (int i = 0; i < 8; ++i) {
        rx_crc = static_cast<std::uint8_t>((rx_crc << 1) | (bits[static_cast<std::size_t>(34 + i)] & 1u));
    }
    if (rx_crc != expected) return out;

    const int bw_code = (bits[0] & 1u) | ((bits[1] & 1u) << 1);
    static constexpr WifiBandwidth kBws[4] = {
        WifiBandwidth::Bw20, WifiBandwidth::Bw40, WifiBandwidth::Bw80, WifiBandwidth::Bw160
    };
    out.bw = kBws[bw_code];
    out.n_sts = static_cast<std::size_t>(
        ((bits[10] & 1u) | ((bits[11] & 1u) << 1) | ((bits[12] & 1u) << 2)) + 1);
    std::uint16_t syms = 0;
    for (int i = 0; i < 9; ++i) {
        syms |= static_cast<std::uint16_t>((bits[static_cast<std::size_t>(13 + i)] & 1u) << i);
    }
    out.num_syms_hint = syms;
    out.short_gi = (bits[24] != 0);
    out.ldpc = (bits[26] != 0);
    out.mcs = (bits[28] & 1u) | ((bits[29] & 1u) << 1) | ((bits[30] & 1u) << 2) | ((bits[31] & 1u) << 3);
    out.valid = (out.mcs <= 9 && out.n_sts >= 1 && out.n_sts <= 4);
    return out;
}

// Encode 48-bit HE-SIG-A (11ax) / U-SIG+EHT (11be) control field with IEEE CRC-8:
//   [0] is_eht (0=11ax, 1=11be), [1..3] bw_code (0=20,1=40,2=80,3=160,4=320),
//   [4..7] mcs (0..13), [8..9] nsts-1 (0..3), [10..11] gi_code (0=0.8,1=1.6,2=3.2us),
//   [12..14] ru_code (0=full,1=26,2=52,3=106), [15..19] ru_idx (0..31),
//   [20..28] num_syms (0..511), [29] ldpc, [34..41] CRC8, [42..47] Tail=0
std::vector<std::uint8_t> encode_he_eht_sig_bits(bool is_eht,
                                                 WifiBandwidth bw,
                                                 int mcs,
                                                 std::size_t n_sts,
                                                 int gi_code,
                                                 int ru_tones,
                                                 int ru_index,
                                                 std::uint16_t num_syms,
                                                 bool ldpc) {
    std::vector<std::uint8_t> bits(48, 0);
    bits[0] = is_eht ? 1u : 0u;
    int bw_code = 0;
    if (bw == WifiBandwidth::Bw40) bw_code = 1;
    else if (bw == WifiBandwidth::Bw80) bw_code = 2;
    else if (bw == WifiBandwidth::Bw160) bw_code = 3;
    else if (bw == WifiBandwidth::Bw320) bw_code = 4;
    for (int i = 0; i < 3; ++i) bits[static_cast<std::size_t>(1 + i)] = (bw_code >> i) & 1u;
    for (int i = 0; i < 4; ++i) bits[static_cast<std::size_t>(4 + i)] = (mcs >> i) & 1u;
    const std::size_t nsts_f = std::clamp<std::size_t>(n_sts, 1, 4) - 1;
    bits[8] = nsts_f & 1u;
    bits[9] = (nsts_f >> 1) & 1u;
    bits[10] = gi_code & 1u;
    bits[11] = (gi_code >> 1) & 1u;
    int ru_code = 0;
    if (ru_tones == 26) ru_code = 1;
    else if (ru_tones == 52) ru_code = 2;
    else if (ru_tones == 106) ru_code = 3;
    for (int i = 0; i < 3; ++i) bits[static_cast<std::size_t>(12 + i)] = (ru_code >> i) & 1u;
    for (int i = 0; i < 5; ++i) bits[static_cast<std::size_t>(15 + i)] = (ru_index >> i) & 1u;
    for (int i = 0; i < 9; ++i) bits[static_cast<std::size_t>(20 + i)] = (num_syms >> i) & 1u;
    bits[29] = ldpc ? 1u : 0u;

    const std::uint8_t crc = compute_sig_crc8(std::span<const std::uint8_t>(bits.data(), 34));
    for (int i = 0; i < 8; ++i) bits[static_cast<std::size_t>(34 + i)] = (crc >> (7 - i)) & 1u;
    return bits;
}

struct DecodedHeEhtSig {
    bool valid{false};
    bool is_eht{false};
    WifiBandwidth bw{WifiBandwidth::Bw20};
    int mcs{0};
    std::size_t n_sts{1};
    int gi_code{1}; // 0=0.8us, 1=1.6us, 2=3.2us
    int ru_tones{0};
    int ru_index{0};
    std::uint16_t num_syms{0};
    bool ldpc{true};
};

DecodedHeEhtSig decode_he_eht_sig_bits(std::span<const std::uint8_t> bits) {
    DecodedHeEhtSig out;
    if (bits.size() < 48) return out;
    const std::uint8_t expected = compute_sig_crc8(bits.subspan(0, 34));
    std::uint8_t rx_crc = 0;
    for (int i = 0; i < 8; ++i) {
        rx_crc = static_cast<std::uint8_t>((rx_crc << 1) | (bits[static_cast<std::size_t>(34 + i)] & 1u));
    }
    if (rx_crc != expected) return out;

    out.is_eht = (bits[0] != 0);
    const int bw_code = (bits[1] & 1u) | ((bits[2] & 1u) << 1) | ((bits[3] & 1u) << 2);
    static constexpr WifiBandwidth kBws[5] = {
        WifiBandwidth::Bw20, WifiBandwidth::Bw40, WifiBandwidth::Bw80,
        WifiBandwidth::Bw160, WifiBandwidth::Bw320
    };
    if (bw_code > 4) return out;
    out.bw = kBws[bw_code];
    out.mcs = (bits[4] & 1u) | ((bits[5] & 1u) << 1) | ((bits[6] & 1u) << 2) | ((bits[7] & 1u) << 3);
    out.n_sts = static_cast<std::size_t>(((bits[8] & 1u) | ((bits[9] & 1u) << 1)) + 1);
    out.gi_code = (bits[10] & 1u) | ((bits[11] & 1u) << 1);
    const int ru_code = (bits[12] & 1u) | ((bits[13] & 1u) << 1) | ((bits[14] & 1u) << 2);
    static constexpr int kRuTones[4] = {0, 26, 52, 106};
    out.ru_tones = (ru_code < 4) ? kRuTones[ru_code] : 0;
    out.ru_index = (bits[15] & 1u) | ((bits[16] & 1u) << 1) | ((bits[17] & 1u) << 2) |
                   ((bits[18] & 1u) << 3) | ((bits[19] & 1u) << 4);
    std::uint16_t syms = 0;
    for (int i = 0; i < 9; ++i) {
        syms |= static_cast<std::uint16_t>((bits[static_cast<std::size_t>(20 + i)] & 1u) << i);
    }
    out.num_syms = syms;
    out.ldpc = (bits[29] != 0);
    out.valid = (out.mcs <= (out.is_eht ? 13 : 11) && out.n_sts >= 1 && out.n_sts <= 4);
    return out;
}

// Build a duplicated 20 MHz legacy symbol (L-SIG / HT-SIG / VHT-SIG-A) on an N_fft grid
Result<std::vector<ComplexF>> build_legacy_sig_symbol(
    std::span<const std::uint8_t> coded_48bits,
    bool qbpsk_rotate,
    std::size_t sym_pilot_idx,
    std::size_t n_fft,
    std::size_t n_cp,
    int n_subbands,
    double csd_ns,
    dsp::IFftBackend& fft) {
    static constexpr std::array<int, 4> kPilots = {-21, -7, 7, 21};
    std::vector<int> data48;
    data48.reserve(48);
    for (int k = -26; k <= 26; ++k) {
        if (k == 0 || k == -21 || k == -7 || k == 7 || k == 21) continue;
        data48.push_back(k);
    }

    std::vector<ComplexF> bins(n_fft, ComplexF{0.0f, 0.0f});
    const ComplexF rot_mod = qbpsk_rotate ? ComplexF{0.0f, 1.0f} : ComplexF{1.0f, 0.0f};

    for (int sb = 0; sb < n_subbands; ++sb) {
        const int center_k = (2 * sb - (n_subbands - 1)) * 32;
        const ComplexF sb_rot = subband_rotation(n_subbands, sb);

        for (std::size_t i = 0; i < 48; ++i) {
            const float bit_val = (coded_48bits[i] & 1u) ? 1.0f : -1.0f;
            const int k = center_k + data48[i];
            const ComplexF tone = apply_csd_tone(ComplexF(bit_val, 0.0f) * rot_mod * sb_rot, k, csd_ns);
            bins[sc_to_fft_bin(k, n_fft)] = tone;
        }
        for (std::size_t p = 0; p < 4; ++p) {
            const float pval = pilot_base_sign(WifiBandwidth::Bw20, p, sym_pilot_idx);
            const int k = center_k + kPilots[p];
            bins[sc_to_fft_bin(k, n_fft)] = apply_csd_tone(ComplexF(pval, 0.0f) * sb_rot, k, csd_ns);
        }
    }

    return build_ofdm_symbol(bins, n_cp, static_cast<double>(52 * n_subbands), fft);
}

// Solve small complex Hermitian linear system G * x = b (N <= 4) via Gauss-Jordan with partial pivoting
std::array<ComplexF, 4> solve_complex_linear_4x4(std::array<std::array<std::complex<double>, 4>, 4> a,
                                                 std::array<std::complex<double>, 4> b,
                                                 std::size_t n) noexcept {
    for (std::size_t col = 0; col < n; ++col) {
        std::size_t pivot = col;
        double best = std::abs(a[col][col]);
        for (std::size_t r = col + 1; r < n; ++r) {
            const double cand = std::abs(a[r][col]);
            if (cand > best) {
                best = cand;
                pivot = r;
            }
        }
        if (pivot != col) {
            std::swap(a[col], a[pivot]);
            std::swap(b[col], b[pivot]);
        }
        const std::complex<double> diag = a[col][col];
        if (std::abs(diag) < 1e-18) continue;
        for (std::size_t j = col; j < n; ++j) a[col][j] /= diag;
        b[col] /= diag;

        for (std::size_t r = 0; r < n; ++r) {
            if (r == col) continue;
            const std::complex<double> f = a[r][col];
            for (std::size_t j = col; j < n; ++j) a[r][j] -= f * a[col][j];
            b[r] -= f * b[col];
        }
    }
    std::array<ComplexF, 4> x{};
    for (std::size_t i = 0; i < n; ++i) {
        x[i] = ComplexF(static_cast<float>(b[i].real()), static_cast<float>(b[i].imag()));
    }
    return x;
}

// Extract frequency-domain subcarriers of one OFDM symbol at start_sample (skipping CP!)
Result<std::vector<ComplexF>> fft_ofdm_symbol(std::span<const ComplexF> ch_iq,
                                              std::size_t fft_start,
                                              std::size_t n_fft,
                                              double active_count_norm,
                                              dsp::IFftBackend& fft) {
    if (fft_start + n_fft > ch_iq.size()) {
        return make_error(ErrorCode::InvalidArgument, "OFDM symbol exceeds burst length");
    }
    std::vector<ComplexF> out(n_fft);
    if (auto r = fft.forward(ch_iq.subspan(fft_start, n_fft), out); !r) {
        return std::unexpected(r.error());
    }
    // Inverse of TX scaling (n_fft / sqrt(active_count)) -> divide by (n_fft / sqrt(active_count))
    const float inv_scale =
        static_cast<float>(std::sqrt(std::max(1.0, active_count_norm)) / static_cast<double>(n_fft));
    for (auto& v : out) v *= inv_scale;
    return out;
}

std::pair<std::size_t, std::size_t> detect_ofdm_packet_bounds(std::span<const ComplexF> iq,
                                                              double fs) {
    const std::size_t n = iq.size();
    if (n < 128) return {0, n};
    // Smooth over 1.6 us (half an OFDM symbol) so high-PAPR wideband OFDM peaks/dips
    // never cause false early packet termination at 80/160/320 MSps!
    const std::size_t win = std::clamp<std::size_t>(
        static_cast<std::size_t>(std::round(1.6e-6 * fs)), 16, std::max<std::size_t>(16, n / 8));
    std::vector<float> env(n, 0.0f);
    double run = 0.0;
    float pk = 0.0f;
    for (std::size_t i = 0; i < n; ++i) {
        const float p = iq[i].real() * iq[i].real() + iq[i].imag() * iq[i].imag();
        run += p;
        if (i >= win) {
            const auto& old = iq[i - win];
            run -= (old.real() * old.real() + old.imag() * old.imag());
        }
        const float avg = static_cast<float>(run / static_cast<double>(std::min(i + 1, win)));
        env[i] = avg;
        if (avg > pk) pk = avg;
    }
    const float th = pk * 0.01f; // -20 dB below smoothed active burst power
    std::size_t s = 0;
    while (s < n && env[s] < th) ++s;
    if (s >= n) return {0, n};
    // Find exact first sample exceeding instant noise threshold inside the ramp window
    const std::size_t back = (s > win) ? (s - win) : 0;
    s = back;
    while (s < n && (iq[s].real() * iq[s].real() + iq[s].imag() * iq[s].imag()) < pk * 0.002f) {
        ++s;
    }

    const auto max_gap = static_cast<std::size_t>(std::max(32.0, std::round(4e-6 * fs)));
    std::size_t e = s;
    std::size_t gap = 0;
    for (std::size_t i = s; i < n; ++i) {
        if (env[i] >= th) {
            e = i + 1;
            gap = 0;
        } else if (++gap > max_gap) {
            break;
        }
    }
    return (e > s + 64) ? std::make_pair(s, e) : std::make_pair(std::size_t{0}, n);
}

// Build reference time-domain L-LTF single 3.2 us symbol (for fine timing cross-correlation)
Result<std::vector<ComplexF>> build_lltf_single_symbol(std::size_t n_fft,
                                                       int n_subbands,
                                                       double csd_ns,
                                                       dsp::IFftBackend& fft) {
    std::vector<ComplexF> bins(n_fft, ComplexF{0.0f, 0.0f});
    for (int sb = 0; sb < n_subbands; ++sb) {
        const int center_k = (2 * sb - (n_subbands - 1)) * 32;
        const ComplexF sb_rot = subband_rotation(n_subbands, sb);
        for (int k20 = -26; k20 <= 26; ++k20) {
            const float v = ieee_lltf_20m_tone(k20);
            if (v == 0.0f) continue;
            const int k = center_k + k20;
            bins[sc_to_fft_bin(k, n_fft)] = apply_csd_tone(ComplexF(v, 0.0f) * sb_rot, k, csd_ns);
        }
    }
    std::vector<ComplexF> td(n_fft);
    if (auto r = fft.inverse(bins, td); !r) return std::unexpected(r.error());
    const float sc = static_cast<float>(static_cast<double>(n_fft) / std::sqrt(52.0 * n_subbands));
    for (auto& s : td) s *= sc;
    return td;
}

} // namespace

// ---------------------------------------------------------------------------
// Unified IEEE 802.11 a/g/n/ac OFDM + MIMO Waveform Generator
// ---------------------------------------------------------------------------
Result<IdealBasebandWaveform> generate_ofdm_waveform(const ParameterMap& params,
                                                     dsp::IFftBackend& fft) {
    WifiStandard std = WifiStandard::Dot11ac;
    if (auto it = params.find("std"); it != params.end()) {
        auto r = parse_wifi_standard(it->second);
        if (!r) return std::unexpected(r.error());
        std = *r;
    }
    if (std == WifiStandard::Auto) std = WifiStandard::Dot11ac;

    const int bw_mhz = params.contains("bw") ? std::stoi(params.at("bw")) : 20;
    auto bw_res = parse_wifi_bandwidth(bw_mhz);
    if (!bw_res) return std::unexpected(bw_res.error());
    const WifiBandwidth bw = *bw_res;

    const int ru_tones = params.contains("ru") ? std::stoi(params.at("ru")) : 0;
    const int ru_index = params.contains("ru_idx") ? std::stoi(params.at("ru_idx")) : 0;
    auto layout_res = get_ofdm_layout(std, bw, ru_tones, ru_index);
    if (!layout_res) return std::unexpected(layout_res.error());
    const OfdmLayout layout = *layout_res;
    const bool is_he_eht = (std == WifiStandard::Dot11ax || std == WifiStandard::Dot11be);

    const int mcs = params.contains("mcs") ? std::stoi(params.at("mcs")) : 7;
    auto mcs_res = lookup_ofdm_mcs(std, mcs);
    if (!mcs_res) return std::unexpected(mcs_res.error());
    const McsSpec mcs_spec = *mcs_res;

    std::size_t n_sts = params.contains("nss") ? std::stoull(params.at("nss")) : 1;
    if (std == WifiStandard::Dot11ag) n_sts = 1;
    if (std == WifiStandard::Dot11n && !params.contains("nss")) {
        n_sts = static_cast<std::size_t>(std::clamp(mcs / 8 + 1, 1, 4));
    }
    if (n_sts < 1 || n_sts > 4) {
        return make_error(ErrorCode::InvalidArgument, "Wi-Fi spatial streams (nss) must be 1..4");
    }

    int gi_code = is_he_eht ? 1 : 0; // HE/EHT default 1.6 us (0=0.8us, 1=1.6us, 2=3.2us)
    bool short_gi = false;
    if (params.contains("gi")) {
        const auto& g = params.at("gi");
        if (g == "0.4" || g == "short") short_gi = true;
        else if (g == "0.8") gi_code = 0;
        else if (g == "1.6") gi_code = 1;
        else if (g == "3.2") gi_code = 2;
    }
    const bool use_ldpc =
        is_he_eht ||
        (params.contains("coding") && (params.at("coding") == "ldpc" || params.at("coding") == "LDPC"));
    const std::size_t psdu_bytes = params.contains("len") ? std::stoull(params.at("len")) : 256;
    const double idle_us = params.contains("idle_us") ? std::stod(params.at("idle_us")) : 20.0;

    // Support integer oversampling (1x, 2x, 4x nominal BW)
    const double fs = params.contains("srate") ? std::stod(params.at("srate")) : layout.nominal_fs_hz;
    const double osr_f = fs / layout.nominal_fs_hz;
    const auto osr = static_cast<std::size_t>(std::round(osr_f));
    if (osr < 1 || !std::has_single_bit(osr) || std::abs(osr_f - static_cast<double>(osr)) > 1e-3) {
        return make_error(ErrorCode::InvalidArgument,
                          "OFDM sample rate must be power-of-2 multiple (1x, 2x, 4x) of nominal BW");
    }

    // Legacy preamble runs at 3.2 us (n_fft_leg); 11ax/11be data & x-LTF run at 4x (12.8 us)!
    const std::size_t n_fft_data = layout.n_fft * osr;
    const std::size_t n_fft = is_he_eht ? (n_fft_data / 4) : n_fft_data; // legacy 3.2 us FFT
    const std::size_t n_cp_long = n_fft / 4;                             // legacy 0.8 us CP
    const std::size_t n_cp_data =
        is_he_eht ? ((gi_code == 0 ? layout.n_cp_short : (gi_code == 2 ? layout.n_cp_long : layout.n_cp_medium)) * osr)
                  : ((short_gi ? layout.n_cp_short : layout.n_cp_long) * osr);
    const std::size_t n_cp_he_ltf = layout.n_cp_long * osr; // 3.2 us CP on 4x HE/EHT-LTF
    const int n_subbands = static_cast<int>(bw) / 20;
    const std::size_t n_ltf = (n_sts == 1) ? 1 : (n_sts == 2 ? 2 : 4);

    // 1. Build MAC PSDU + FCS-32 -> Service(16) + Data + Tail -> Scrambler -> BCC/LDPC
    std::vector<std::uint8_t> psdu(psdu_bytes);
    std::uint32_t lfsr = 0xACE1u;
    for (std::size_t i = 0; i < psdu_bytes; ++i) {
        psdu[i] = static_cast<std::uint8_t>(lfsr & 0xFFu);
        lfsr = (lfsr >> 1) ^ ((lfsr & 1u) ? 0xB400u : 0u);
    }
    const std::uint32_t fcs = compute_fcs32(psdu);
    for (int b = 0; b < 4; ++b) psdu.push_back(static_cast<std::uint8_t>((fcs >> (8 * b)) & 0xFFu));

    std::vector<std::uint8_t> info_bits(16, 0); // 16-bit SERVICE field
    info_bits.reserve(16 + psdu.size() * 8 + 64);
    for (std::uint8_t byte : psdu) {
        for (int b = 0; b < 8; ++b) info_bits.push_back((byte >> b) & 1u);
    }
    for (int i = 0; i < 6; ++i) info_bits.push_back(0); // Tail bits
    scramble_ofdm_bits(info_bits, 0x5Du);

    std::vector<std::uint8_t> coded_bits;
    if (use_ldpc && std != WifiStandard::Dot11ag) {
        // Encode in 648-bit QC-LDPC blocks
        const std::size_t k_blk =
            (mcs_spec.rate == WifiCodeRate::R1_2) ? 324 :
            (mcs_spec.rate == WifiCodeRate::R2_3) ? 432 :
            (mcs_spec.rate == WifiCodeRate::R3_4) ? 486 : 540;
        for (std::size_t off = 0; off < info_bits.size(); off += k_blk) {
            const std::size_t take = std::min(k_blk, info_bits.size() - off);
            auto cw = ldpc_encode_block(std::span<const std::uint8_t>(info_bits.data() + off, take),
                                        mcs_spec.rate, 648);
            coded_bits.insert(coded_bits.end(), cw.begin(), cw.end());
        }
    } else {
        coded_bits = bcc_encode(info_bits, mcs_spec.rate);
    }

    const std::size_t bits_per_sym_all_streams =
        layout.data_indices.size() * mcs_spec.bits_per_sc * n_sts;
    const std::size_t num_data_syms = std::max<std::size_t>(
        8, (coded_bits.size() + bits_per_sym_all_streams - 1) / bits_per_sym_all_streams);
    const std::size_t target_coded_bits = num_data_syms * bits_per_sym_all_streams;
    if (coded_bits.size() < target_coded_bits) {
        // IEEE 802.11 pads MAC/PHY tail BEFORE scrambling; fill remaining coded positions with
        // scrambled pseudo-random bits so trailing symbols never collapse into an all-zero Dirac spike.
        std::vector<std::uint8_t> pad(target_coded_bits - coded_bits.size(), 0);
        scramble_ofdm_bits(pad, 0x3Bu);
        coded_bits.insert(coded_bits.end(), pad.begin(), pad.end());
    }

    // 2. Assemble per-stream time-domain waveform
    std::vector<std::vector<ComplexF>> stream_td(n_sts);
    const std::size_t lsig_len =
        static_cast<std::size_t>(std::min<std::size_t>(4095, psdu.size()));
    const auto lsig_coded = bcc_encode(
        encode_lsig_bits(std == WifiStandard::Dot11ag ? mcs : 0, static_cast<std::uint16_t>(lsig_len)),
        WifiCodeRate::R1_2);

    std::vector<std::uint8_t> htsig_coded;
    std::vector<std::uint8_t> vhtsiga_coded;
    std::vector<std::uint8_t> heeht_sig_coded;
    if (std == WifiStandard::Dot11n) {
        const int ht_mcs = (mcs < 8 && n_sts > 1) ? (mcs + static_cast<int>((n_sts - 1) * 8)) : mcs;
        htsig_coded = bcc_encode(
            encode_htsig_bits(ht_mcs, bw, static_cast<std::uint16_t>(psdu.size()), use_ldpc, short_gi),
            WifiCodeRate::R1_2);
    } else if (std == WifiStandard::Dot11ac) {
        vhtsiga_coded = bcc_encode(
            encode_vhtsiga_bits(bw, n_sts, mcs, use_ldpc, short_gi,
                                static_cast<std::uint16_t>(num_data_syms)),
            WifiCodeRate::R1_2);
    } else if (is_he_eht) {
        heeht_sig_coded = bcc_encode(
            encode_he_eht_sig_bits(std == WifiStandard::Dot11be, bw, mcs, n_sts, gi_code,
                                   ru_tones, ru_index, static_cast<std::uint16_t>(num_data_syms),
                                   use_ldpc),
            WifiCodeRate::R1_2);
    }

    const double active_norm = static_cast<double>(layout.active_indices.size());

    for (std::size_t s = 0; s < n_sts; ++s) {
        const double csd_ns = ieee_csd_ns(n_sts, s);
        auto& out = stream_td[s];

        // A. L-STF (8.0 us = 2.5 * n_fft)
        {
            std::vector<ComplexF> bins(n_fft, ComplexF{0.0f, 0.0f});
            for (int sb = 0; sb < n_subbands; ++sb) {
                const int ck = (2 * sb - (n_subbands - 1)) * 32;
                const ComplexF sr = subband_rotation(n_subbands, sb);
                for (int k20 = -24; k20 <= 24; k20 += 4) {
                    const ComplexF t = ieee_lstf_20m_tone(k20);
                    if (t == ComplexF{0.0f, 0.0f}) continue;
                    const int k = ck + k20;
                    bins[sc_to_fft_bin(k, n_fft)] = apply_csd_tone(t * sr, k, csd_ns);
                }
            }
            std::vector<ComplexF> stf_td(n_fft);
            if (auto r = fft.inverse(bins, stf_td); !r) return std::unexpected(r.error());
            const float sc =
                static_cast<float>(static_cast<double>(n_fft) / std::sqrt(52.0 * n_subbands));
            for (auto& v : stf_td) v *= sc;
            const std::size_t stf_len = (n_fft * 5) / 2;
            for (std::size_t i = 0; i < stf_len; ++i) out.push_back(stf_td[i % n_fft]);
        }

        // B. L-LTF (8.0 us = 0.5*n_fft GI2 + 2 * n_fft)
        {
            auto lltf1 = build_lltf_single_symbol(n_fft, n_subbands, csd_ns, fft);
            if (!lltf1) return std::unexpected(lltf1.error());
            const std::size_t gi2 = n_fft / 2;
            out.insert(out.end(), lltf1->end() - static_cast<std::ptrdiff_t>(gi2), lltf1->end());
            out.insert(out.end(), lltf1->begin(), lltf1->end());
            out.insert(out.end(), lltf1->begin(), lltf1->end());
        }

        // C. L-SIG (4.0 us)
        {
            auto sym = build_legacy_sig_symbol(lsig_coded, false, 0, n_fft, n_cp_long, n_subbands,
                                               csd_ns, fft);
            if (!sym) return std::unexpected(sym.error());
            out.insert(out.end(), sym->begin(), sym->end());
        }

        // D. Format-specific SIG + x-STF + Orthogonal MIMO x-LTFs
        if (std == WifiStandard::Dot11n) {
            auto s1 = build_legacy_sig_symbol(std::span<const std::uint8_t>(htsig_coded.data(), 48),
                                              true, 1, n_fft, n_cp_long, n_subbands, csd_ns, fft);
            auto s2 = build_legacy_sig_symbol(std::span<const std::uint8_t>(htsig_coded.data() + 48, 48),
                                              true, 2, n_fft, n_cp_long, n_subbands, csd_ns, fft);
            if (!s1 || !s2) return make_error(ErrorCode::InternalError, "HT-SIG build failed");
            out.insert(out.end(), s1->begin(), s1->end());
            out.insert(out.end(), s2->begin(), s2->end());

            // HT-STF (4.0 us = 1.25 * n_fft) — copy before insert to avoid vector self-insert UB!
            {
                const std::vector<ComplexF> stf_sym(
                    out.begin(), out.begin() + static_cast<std::ptrdiff_t>(n_cp_long + n_fft));
                out.insert(out.end(), stf_sym.begin(), stf_sym.end());
            }

            // Orthogonal MIMO HT-LTFs (N_ltf symbols)
            for (std::size_t m = 0; m < n_ltf; ++m) {
                std::vector<ComplexF> bins(n_fft, ComplexF{0.0f, 0.0f});
                const float p_val = ieee_p_matrix(s, m);
                for (int k : layout.active_indices) {
                    const float ref = ieee_xltf_tone(bw, k) * p_val;
                    bins[sc_to_fft_bin(k, n_fft)] = apply_csd_tone(ComplexF(ref, 0.0f), k, csd_ns);
                }
                auto ltf_sym = build_ofdm_symbol(bins, n_cp_long, active_norm, fft);
                if (!ltf_sym) return std::unexpected(ltf_sym.error());
                out.insert(out.end(), ltf_sym->begin(), ltf_sym->end());
            }
        } else if (std == WifiStandard::Dot11ac) {
            // VHT-SIG-A1 (BPSK) + VHT-SIG-A2 (QBPSK)
            auto s1 = build_legacy_sig_symbol(std::span<const std::uint8_t>(vhtsiga_coded.data(), 48),
                                              false, 1, n_fft, n_cp_long, n_subbands, csd_ns, fft);
            auto s2 = build_legacy_sig_symbol(std::span<const std::uint8_t>(vhtsiga_coded.data() + 48, 48),
                                              true, 2, n_fft, n_cp_long, n_subbands, csd_ns, fft);
            if (!s1 || !s2) return make_error(ErrorCode::InternalError, "VHT-SIG-A build failed");
            out.insert(out.end(), s1->begin(), s1->end());
            out.insert(out.end(), s2->begin(), s2->end());

            // VHT-STF (4.0 us) — copy before insert to avoid vector self-insert UB!
            {
                const std::vector<ComplexF> stf_sym(
                    out.begin(), out.begin() + static_cast<std::ptrdiff_t>(n_cp_long + n_fft));
                out.insert(out.end(), stf_sym.begin(), stf_sym.end());
            }

            // Orthogonal MIMO VHT-LTFs
            for (std::size_t m = 0; m < n_ltf; ++m) {
                std::vector<ComplexF> bins(n_fft, ComplexF{0.0f, 0.0f});
                const float p_val = ieee_p_matrix(s, m);
                for (int k : layout.active_indices) {
                    const float ref = ieee_xltf_tone(bw, k) * p_val;
                    bins[sc_to_fft_bin(k, n_fft)] = apply_csd_tone(ComplexF(ref, 0.0f), k, csd_ns);
                }
                auto ltf_sym = build_ofdm_symbol(bins, n_cp_long, active_norm, fft);
                if (!ltf_sym) return std::unexpected(ltf_sym.error());
                out.insert(out.end(), ltf_sym->begin(), ltf_sym->end());
            }

            // VHT-SIG-B (4.0 us pseudo-random scrambled BPSK -> low PAPR, no Dirac spike!)
            std::vector<ComplexF> sigb_bins(n_fft, ComplexF{0.0f, 0.0f});
            for (std::size_t idx = 0; idx < layout.data_indices.size(); ++idx) {
                const int k = layout.data_indices[idx];
                const float v = ieee_pilot_polarity(idx + 17);
                sigb_bins[sc_to_fft_bin(k, n_fft)] = apply_csd_tone(ComplexF(v, 0.0f), k, csd_ns);
            }
            for (std::size_t p = 0; p < layout.pilot_indices.size(); ++p) {
                const int k = layout.pilot_indices[p];
                const float pv = pilot_base_sign(bw, p, 3);
                sigb_bins[sc_to_fft_bin(k, n_fft)] = apply_csd_tone(ComplexF(pv, 0.0f), k, csd_ns);
            }
            auto sigb_sym = build_ofdm_symbol(sigb_bins, n_cp_long, active_norm, fft);
            if (!sigb_sym) return std::unexpected(sigb_sym.error());
            out.insert(out.end(), sigb_sym->begin(), sigb_sym->end());
        } else if (is_he_eht) {
            // 11ax HE / 11be EHT Preamble:
            //   RL-SIG (exact 4.0 us repeat of L-SIG) + HE-SIG-A/U-SIG (2x 4.0 us BPSK)
            //   + HE/EHT-STF (4.0 us) + N_ltf x 4x Orthogonal MIMO HE/EHT-LTF (12.8 us + 3.2 us CP)
            auto rlsig = build_legacy_sig_symbol(lsig_coded, false, 0, n_fft, n_cp_long, n_subbands,
                                                 csd_ns, fft);
            auto s1 = build_legacy_sig_symbol(
                std::span<const std::uint8_t>(heeht_sig_coded.data(), 48), false, 1, n_fft,
                n_cp_long, n_subbands, csd_ns, fft);
            auto s2 = build_legacy_sig_symbol(
                std::span<const std::uint8_t>(heeht_sig_coded.data() + 48, 48), false, 2, n_fft,
                n_cp_long, n_subbands, csd_ns, fft);
            if (!rlsig || !s1 || !s2) {
                return make_error(ErrorCode::InternalError, "HE/EHT-SIG build failed");
            }
            out.insert(out.end(), rlsig->begin(), rlsig->end());
            out.insert(out.end(), s1->begin(), s1->end());
            out.insert(out.end(), s2->begin(), s2->end());

            // HE/EHT-STF (4.0 us)
            {
                const std::vector<ComplexF> stf_sym(
                    out.begin(), out.begin() + static_cast<std::ptrdiff_t>(n_cp_long + n_fft));
                out.insert(out.end(), stf_sym.begin(), stf_sym.end());
            }

            // 4x Orthogonal MIMO HE-LTF / EHT-LTF (12.8 us useful + 3.2 us CP)
            for (std::size_t m = 0; m < n_ltf; ++m) {
                std::vector<ComplexF> bins(n_fft_data, ComplexF{0.0f, 0.0f});
                const float p_val = ieee_p_matrix(s, m);
                for (int k : layout.active_indices) {
                    const float ref = ieee_xltf_tone(bw, k) * p_val;
                    bins[sc_to_fft_bin(k, n_fft_data)] =
                        apply_csd_tone(ComplexF(ref, 0.0f), k, csd_ns, layout.subcarrier_spacing_hz);
                }
                auto ltf_sym = build_ofdm_symbol(bins, n_cp_he_ltf, active_norm, fft);
                if (!ltf_sym) return std::unexpected(ltf_sym.error());
                out.insert(out.end(), ltf_sym->begin(), ltf_sym->end());
            }
        }

        // E. OFDM Data Symbols (n_fft_data = 3.2 us for 11a/g/n/ac, 12.8 us 4x for 11ax/11be)
        const std::size_t pilot_sym_offset =
            (std == WifiStandard::Dot11ag) ? 1 : (std == WifiStandard::Dot11n ? 3 : 4);
        for (std::size_t l = 0; l < num_data_syms; ++l) {
            std::vector<ComplexF> bins(n_fft_data, ComplexF{0.0f, 0.0f});
            const std::size_t sym_bit_base =
                l * bits_per_sym_all_streams + s * layout.data_indices.size() * mcs_spec.bits_per_sc;

            for (std::size_t d = 0; d < layout.data_indices.size(); ++d) {
                std::uint32_t grp = 0;
                const std::size_t bpos = sym_bit_base + d * mcs_spec.bits_per_sc;
                for (std::size_t b = 0; b < mcs_spec.bits_per_sc; ++b) {
                    grp |= (static_cast<std::uint32_t>(coded_bits[bpos + b] & 1u) << b);
                }
                const int k = layout.data_indices[d];
                bins[sc_to_fft_bin(k, n_fft_data)] = apply_csd_tone(
                    map_qam_symbol(mcs_spec.mod, grp), k, csd_ns, layout.subcarrier_spacing_hz);
            }
            for (std::size_t p = 0; p < layout.pilot_indices.size(); ++p) {
                const int k = layout.pilot_indices[p];
                const float pv = pilot_base_sign(bw, p, pilot_sym_offset + l);
                bins[sc_to_fft_bin(k, n_fft_data)] =
                    apply_csd_tone(ComplexF(pv, 0.0f), k, csd_ns, layout.subcarrier_spacing_hz);
            }

            auto dsym = build_ofdm_symbol(bins, n_cp_data, active_norm, fft);
            if (!dsym) return std::unexpected(dsym.error());
            out.insert(out.end(), dsym->begin(), dsym->end());
        }
    }

    // 3. Normalize active RMS to 1.0 per stream & append idle gap (channel-major layout)
    const std::size_t pkt_samples = stream_td[0].size();
    const auto idle_samples =
        static_cast<std::size_t>(std::max(0.0, std::round(idle_us * 1e-6 * fs)));
    const std::size_t total_per_ch = pkt_samples + idle_samples;

    double max_papr = 0.0;
    IdealBasebandWaveform wf;
    wf.standard_name = "WIFI_" + wifi_standard_to_string(std);
    wf.description = "IEEE 802." + wifi_standard_to_string(std) + " " + std::to_string(bw_mhz) +
                     "MHz MCS" + std::to_string(mcs) + " " + std::to_string(n_sts) + "SS";
    wf.sample_rate_hz = fs;
    wf.occupied_bw_hz = layout.nominal_fs_hz;
    wf.num_channels = n_sts;
    wf.packet_samples = pkt_samples;
    wf.idle_samples = idle_samples;
    wf.samples.assign(n_sts * total_per_ch, ComplexF{0.0f, 0.0f});

    for (std::size_t s = 0; s < n_sts; ++s) {
        const auto st = dsp::compute_power_stats_mw(stream_td[s]);
        const float inv = (st.mean_mw > 1e-12) ? static_cast<float>(1.0 / std::sqrt(st.mean_mw)) : 1.0f;
        for (auto& v : stream_td[s]) v *= inv;
        const auto nst = dsp::compute_power_stats_mw(stream_td[s]);
        max_papr = std::max(max_papr,
                            10.0 * std::log10(std::max(1.0, nst.peak_mw / std::max(1e-12, nst.mean_mw))));
        std::copy(stream_td[s].begin(), stream_td[s].end(),
                  wf.samples.begin() + static_cast<std::ptrdiff_t>(s * total_per_ch));
    }
    wf.papr_db = max_papr;
    return wf;
}

// ---------------------------------------------------------------------------
// Unified IEEE 802.11 a/g/n/ac SISO & Coherent 2x2/4x4 MIMO RX Demodulator
// ---------------------------------------------------------------------------
Result<MeasurementResult> demodulate_ofdm_burst(const CalibratedIqBurst& burst,
                                                const ParameterMap& params,
                                                dsp::IFftBackend& fft) {
    const std::size_t n_rx = burst.meta.num_channels;
    const double fs = burst.meta.sample_rate_hz;
    if (n_rx == 0 || fs < 20e6) {
        return make_error(ErrorCode::InvalidArgument,
                          "OFDM demod requires >= 1 RX channel and sample rate >= 20 MSps");
    }

    // Nominal 3.2 us FFT size at current capture sample rate
    const auto n_fft = static_cast<std::size_t>(std::round(fs / kSubcarrierSpacingHz));
    if (n_fft < 64 || !std::has_single_bit(n_fft)) {
        return make_error(ErrorCode::InvalidArgument,
                          "OFDM sample rate must yield a power-of-2 FFT size >= 64 (20/40/80/160/320 MSps)");
    }
    const std::size_t n_cp_long = n_fft / 4; // 0.8 us
    const std::size_t sym_len_long = n_fft + n_cp_long;

    const auto ch0_full = burst.channel_view(0);
    const auto [pkt_s, pkt_e] = detect_ofdm_packet_bounds(ch0_full, fs);
    const std::size_t pkt_len = pkt_e - pkt_s;
    if (pkt_len < 6 * sym_len_long) {
        return make_error(ErrorCode::InvalidArgument, "Captured OFDM packet too short");
    }

    // Active-packet RMS & Peak Power (summed/averaged across RX antennas)
    double total_rms_mw = 0.0;
    double max_peak_mw = 0.0;
    for (std::size_t r = 0; r < n_rx; ++r) {
        const auto view = burst.channel_view(r).subspan(pkt_s, pkt_len);
        const auto ps = dsp::compute_power_stats_mw(view);
        total_rms_mw += ps.mean_mw;
        max_peak_mw = std::max(max_peak_mw, ps.peak_mw);
    }
    const double avg_rx_rms_dbm = 10.0 * std::log10(std::max(1e-20, total_rms_mw / n_rx));
    const double peak_rx_dbm = 10.0 * std::log10(std::max(1e-20, max_peak_mw));

    // Determine hint bandwidth (supports 20/40/80/160/320 MHz!)
    int bw_hint_mhz = static_cast<int>(
        std::round(std::min(320e6, burst.meta.bandwidth_hz > 0.0 ? burst.meta.bandwidth_hz : fs) / 1e6));
    if (params.contains("bw")) bw_hint_mhz = std::stoi(params.at("bw"));
    WifiBandwidth bw_hint = WifiBandwidth::Bw20;
    if (bw_hint_mhz >= 280) bw_hint = WifiBandwidth::Bw320;
    else if (bw_hint_mhz >= 140) bw_hint = WifiBandwidth::Bw160;
    else if (bw_hint_mhz >= 70) bw_hint = WifiBandwidth::Bw80;
    else if (bw_hint_mhz >= 35) bw_hint = WifiBandwidth::Bw40;
    const int n_sb_hint = static_cast<int>(bw_hint) / 20;

    // 1. Coarse CFO via L-STF Schmidl-Cox auto-correlation (delay D = n_fft / 4 = 0.8 us)
    const std::size_t d_stf = n_fft / 4;
    const std::size_t stf_corr_len = std::min<std::size_t>((n_fft * 3) / 2, pkt_len - d_stf);
    std::complex<double> stf_corr{0.0, 0.0};
    for (std::size_t r = 0; r < n_rx; ++r) {
        const auto v = burst.channel_view(r).subspan(pkt_s, pkt_len);
        for (std::size_t i = d_stf; i < d_stf + stf_corr_len && i + d_stf < v.size(); ++i) {
            const ComplexF p = v[i + d_stf] * std::conj(v[i]);
            stf_corr += std::complex<double>(p.real(), p.imag());
        }
    }
    const double coarse_cfo_hz =
        std::atan2(stf_corr.imag(), stf_corr.real()) * fs / (2.0 * std::numbers::pi * static_cast<double>(d_stf));

    // 2. Fine Timing via L-LTF cross-correlation around expected 8 us + 1.6 us = 3.0 * n_fft
    auto lltf_ref = build_lltf_single_symbol(n_fft, n_sb_hint, 0.0, fft);
    if (!lltf_ref) return std::unexpected(lltf_ref.error());

    const std::size_t expected_lltf1 = 3 * n_fft; // 2.5*n_fft (L-STF) + 0.5*n_fft (GI2)
    const std::size_t search_lo = (expected_lltf1 > n_fft) ? (expected_lltf1 - n_fft) : 0;
    const std::size_t search_hi = std::min(pkt_len - 2 * n_fft, expected_lltf1 + n_fft);

    std::size_t lltf1_start = expected_lltf1;
    double best_corr = -1.0;
    const auto v0 = burst.channel_view(0).subspan(pkt_s, pkt_len);
    const double dphi_coarse = -2.0 * std::numbers::pi * coarse_cfo_hz / fs;

    // Coarsely derotate channel 0 over preamble for crisp L-LTF timing peak
    const std::size_t pre_len = std::min(pkt_len, 6 * n_fft);
    std::vector<ComplexF> v0_pre(pre_len);
    for (std::size_t i = 0; i < pre_len; ++i) {
        const double ph = dphi_coarse * static_cast<double>(i);
        v0_pre[i] = v0[i] * ComplexF(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
    }
    for (std::size_t pos = search_lo; pos <= search_hi && pos + 2 * n_fft <= pre_len; ++pos) {
        std::complex<double> c1{0.0, 0.0}, c2{0.0, 0.0};
        for (std::size_t k = 0; k < n_fft; ++k) {
            const ComplexF ref_c = std::conj((*lltf_ref)[k]);
            const ComplexF p1 = v0_pre[pos + k] * ref_c;
            const ComplexF p2 = v0_pre[pos + n_fft + k] * ref_c;
            c1 += std::complex<double>(p1.real(), p1.imag());
            c2 += std::complex<double>(p2.real(), p2.imag());
        }
        const double metric = std::abs(c1) + std::abs(c2);
        if (metric > best_corr) {
            best_corr = metric;
            lltf1_start = pos;
        }
    }

    // 3. Fine CFO via 2-symbol L-LTF phase difference (delay = n_fft = 3.2 us)
    std::complex<double> lltf_cfo_acc{0.0, 0.0};
    for (std::size_t r = 0; r < n_rx; ++r) {
        const auto vr = burst.channel_view(r).subspan(pkt_s, pkt_len);
        for (std::size_t k = 0; k < n_fft && lltf1_start + n_fft + k < vr.size(); ++k) {
            const double ph1 = dphi_coarse * static_cast<double>(lltf1_start + k);
            const double ph2 = dphi_coarse * static_cast<double>(lltf1_start + n_fft + k);
            const ComplexF s1 = vr[lltf1_start + k] * ComplexF(static_cast<float>(std::cos(ph1)), static_cast<float>(std::sin(ph1)));
            const ComplexF s2 = vr[lltf1_start + n_fft + k] * ComplexF(static_cast<float>(std::cos(ph2)), static_cast<float>(std::sin(ph2)));
            const ComplexF p = s2 * std::conj(s1);
            lltf_cfo_acc += std::complex<double>(p.real(), p.imag());
        }
    }
    const double fine_cfo_hz =
        std::atan2(lltf_cfo_acc.imag(), lltf_cfo_acc.real()) * fs /
        (2.0 * std::numbers::pi * static_cast<double>(n_fft));
    const double total_cfo_hz = coarse_cfo_hz + fine_cfo_hz;

    // Derotate all RX channels by -total_cfo_hz starting from exact packet frame reference
    const std::size_t lsig_start = lltf1_start + 2 * n_fft;
    std::vector<std::vector<ComplexF>> rx_corr(n_rx, std::vector<ComplexF>(pkt_len));
    const double dphi_tot = -2.0 * std::numbers::pi * total_cfo_hz / fs;
    for (std::size_t r = 0; r < n_rx; ++r) {
        const auto vr = burst.channel_view(r).subspan(pkt_s, pkt_len);
        for (std::size_t i = 0; i < pkt_len; ++i) {
            const double ph = dphi_tot * static_cast<double>(i);
            rx_corr[r][i] = vr[i] * ComplexF(static_cast<float>(std::cos(ph)),
                                             static_cast<float>(std::sin(ph)));
        }
    }

    // 4. Legacy Channel Estimate from L-LTF (averaged across both L-LTF symbols) -> Decode L-SIG
    const double lltf_norm = static_cast<double>(52 * n_sb_hint);
    std::vector<std::vector<ComplexF>> h_leg(n_rx, std::vector<ComplexF>(n_fft, ComplexF{0.0f, 0.0f}));
    for (std::size_t r = 0; r < n_rx; ++r) {
        auto f1 = fft_ofdm_symbol(rx_corr[r], lltf1_start, n_fft, lltf_norm, fft);
        auto f2 = fft_ofdm_symbol(rx_corr[r], lltf1_start + n_fft, n_fft, lltf_norm, fft);
        if (!f1 || !f2) return make_error(ErrorCode::InternalError, "L-LTF FFT failed");
        for (int sb = 0; sb < n_sb_hint; ++sb) {
            const int ck = (2 * sb - (n_sb_hint - 1)) * 32;
            const ComplexF sr_conj = std::conj(subband_rotation(n_sb_hint, sb));
            for (int k20 = -26; k20 <= 26; ++k20) {
                const float ref = ieee_lltf_20m_tone(k20);
                if (ref == 0.0f) continue;
                const std::size_t b = sc_to_fft_bin(ck + k20, n_fft);
                h_leg[r][b] = 0.5f * ((*f1)[b] + (*f2)[b]) * (ref * sr_conj);
            }
        }
    }

    // Helper: MRC-equalize a duplicated 20 MHz legacy SIG symbol across all RX antennas & subbands
    // Returns 48 equalized complex constellation symbols on the 48 Legacy data subcarriers.
    std::vector<int> leg_data48;
    for (int k = -26; k <= 26; ++k) {
        if (k == 0 || k == -21 || k == -7 || k == 7 || k == 21) continue;
        leg_data48.push_back(k);
    }

    auto equalize_legacy_sym = [&](std::size_t sym_start) -> Result<std::vector<ComplexF>> {
        std::vector<ComplexF> eq(48, ComplexF{0.0f, 0.0f});
        std::vector<float> den(48, 0.0f);
        for (std::size_t r = 0; r < n_rx; ++r) {
            auto f = fft_ofdm_symbol(rx_corr[r], sym_start + n_cp_long, n_fft, lltf_norm, fft);
            if (!f) return std::unexpected(f.error());
            for (int sb = 0; sb < n_sb_hint; ++sb) {
                const int ck = (2 * sb - (n_sb_hint - 1)) * 32;
                const ComplexF sr_conj = std::conj(subband_rotation(n_sb_hint, sb));
                for (std::size_t i = 0; i < 48; ++i) {
                    const std::size_t b = sc_to_fft_bin(ck + leg_data48[i], n_fft);
                    const ComplexF h = h_leg[r][b];
                    eq[i] += ((*f)[b] * sr_conj) * std::conj(h);
                    den[i] += std::norm(h);
                }
            }
        }
        for (std::size_t i = 0; i < 48; ++i) {
            if (den[i] > 1e-12f) eq[i] /= den[i];
        }
        return eq;
    };

    auto slice_bpsk_bits = [](const std::vector<ComplexF>& eq, bool qbpsk) {
        std::vector<std::uint8_t> bits(48);
        for (std::size_t i = 0; i < 48; ++i) {
            const float v = qbpsk ? eq[i].imag() : eq[i].real();
            bits[i] = (v >= 0.0f) ? 1u : 0u;
        }
        return bits;
    };

    auto lsig_eq = equalize_legacy_sym(lsig_start);
    if (!lsig_eq) return std::unexpected(lsig_eq.error());
    const auto lsig_dec = decode_lsig_bits(bcc_viterbi_decode_r12(slice_bpsk_bits(*lsig_eq, false)));

    // 5. Auto-detect 11a/g vs 11n HT vs 11ac VHT from symbols after L-SIG!
    WifiStandard detected_std = WifiStandard::Dot11ag;
    if (params.contains("std")) {
        if (auto p = parse_wifi_standard(params.at("std")); p && *p != WifiStandard::Auto) {
            detected_std = *p;
        }
    }

    WifiBandwidth det_bw = bw_hint;
    int det_mcs = lsig_dec.valid ? lsig_dec.rate_idx : 0;
    std::size_t det_nsts = 1;
    bool det_sgi = false;
    int det_gi_code = 1;
    int det_ru_tones = 0;
    int det_ru_idx = 0;
    std::size_t xltf_start = 0;
    std::size_t data_start = lsig_start + sym_len_long;
    std::size_t expected_data_syms = 0;

    // Probe sym1 & sym2 (& sym3 for HE/EHT after RL-SIG) to auto-detect 11a/g vs 11n vs 11ac vs 11ax vs 11be!
    const std::size_t sym1_pos = lsig_start + sym_len_long;
    const std::size_t sym2_pos = lsig_start + 2 * sym_len_long;
    const std::size_t sym3_pos = lsig_start + 3 * sym_len_long;
    if (sym2_pos + sym_len_long <= pkt_len &&
        (!params.contains("std") || detected_std != WifiStandard::Dot11ag)) {
        auto eq1 = equalize_legacy_sym(sym1_pos);
        auto eq2 = equalize_legacy_sym(sym2_pos);
        if (eq1 && eq2) {
            auto axis_ratio = [](const std::vector<ComplexF>& v) {
                double re_p = 0.0, im_p = 0.0;
                for (const auto& z : v) {
                    re_p += z.real() * z.real();
                    im_p += z.imag() * z.imag();
                }
                return im_p / std::max(1e-12, re_p);
            };
            // Check RL-SIG correlation with L-SIG (exact IEEE 802.11ax/11be signature!)
            double rlsig_num = 0.0, rlsig_e1 = 0.0, rlsig_e2 = 0.0;
            for (std::size_t i = 0; i < 48; ++i) {
                rlsig_num += static_cast<double>((*lsig_eq)[i].real() * (*eq1)[i].real() +
                                                 (*lsig_eq)[i].imag() * (*eq1)[i].imag());
                rlsig_e1 += static_cast<double>(std::norm((*lsig_eq)[i]));
                rlsig_e2 += static_cast<double>(std::norm((*eq1)[i]));
            }
            const double rlsig_corr =
                rlsig_num / std::sqrt(std::max(1e-18, rlsig_e1 * rlsig_e2));
            const bool sym1_qbpsk = (axis_ratio(*eq1) > 1.5);
            const bool sym2_qbpsk = (axis_ratio(*eq2) > 1.5);

            if (rlsig_corr > 0.85 && sym3_pos + sym_len_long <= pkt_len) {
                auto eq3 = equalize_legacy_sym(sym3_pos);
                if (eq3) {
                    std::vector<std::uint8_t> he96 = slice_bpsk_bits(*eq2, false);
                    auto b2 = slice_bpsk_bits(*eq3, false);
                    he96.insert(he96.end(), b2.begin(), b2.end());
                    const auto he = decode_he_eht_sig_bits(bcc_viterbi_decode_r12(he96));
                    if (he.valid) {
                        detected_std = he.is_eht ? WifiStandard::Dot11be : WifiStandard::Dot11ax;
                        det_bw = he.bw;
                        det_mcs = he.mcs;
                        det_nsts = he.n_sts;
                        det_gi_code = he.gi_code;
                        det_ru_tones = he.ru_tones;
                        det_ru_idx = he.ru_index;
                        expected_data_syms = he.num_syms;
                        // L-SIG + RL-SIG + SIG1 + SIG2 + HE/EHT-STF = 5 legacy 4 us symbols
                        xltf_start = lsig_start + 5 * sym_len_long;
                    }
                }
            } else if (sym1_qbpsk && sym2_qbpsk) {
                // 11n HT-MF!
                std::vector<std::uint8_t> htsig96 = slice_bpsk_bits(*eq1, true);
                auto b2 = slice_bpsk_bits(*eq2, true);
                htsig96.insert(htsig96.end(), b2.begin(), b2.end());
                const auto ht = decode_htsig_bits(bcc_viterbi_decode_r12(htsig96));
                if (ht.valid) {
                    detected_std = WifiStandard::Dot11n;
                    det_bw = ht.bw;
                    det_mcs = ht.mcs;
                    det_nsts = ht.n_sts;
                    det_sgi = ht.short_gi;
                    const std::size_t n_ltf = (det_nsts == 1) ? 1 : (det_nsts == 2 ? 2 : 4);
                    xltf_start = lsig_start + 4 * sym_len_long; // L-SIG + HT-SIG1/2 + HT-STF
                    data_start = xltf_start + n_ltf * sym_len_long;
                }
            } else if (!sym1_qbpsk && sym2_qbpsk) {
                // 11ac VHT!
                std::vector<std::uint8_t> vht96 = slice_bpsk_bits(*eq1, false);
                auto b2 = slice_bpsk_bits(*eq2, true);
                vht96.insert(vht96.end(), b2.begin(), b2.end());
                const auto vht = decode_vhtsiga_bits(bcc_viterbi_decode_r12(vht96));
                if (vht.valid) {
                    detected_std = WifiStandard::Dot11ac;
                    det_bw = vht.bw;
                    det_mcs = vht.mcs;
                    det_nsts = vht.n_sts;
                    det_sgi = vht.short_gi;
                    expected_data_syms = vht.num_syms_hint;
                    const std::size_t n_ltf = (det_nsts == 1) ? 1 : (det_nsts == 2 ? 2 : 4);
                    xltf_start = lsig_start + 4 * sym_len_long; // L-SIG + VHT-SIG-A1/2 + VHT-STF
                    data_start = xltf_start + (n_ltf + 1) * sym_len_long; // + VHT-SIG-B
                }
            }
        }
    }

    if (det_nsts > n_rx) {
        return make_error(ErrorCode::InvalidArgument,
                          "Received MIMO packet has more spatial streams (" +
                              std::to_string(det_nsts) + ") than RX antennas (" +
                              std::to_string(n_rx) + ")");
    }

    auto layout_res = get_ofdm_layout(detected_std, det_bw, det_ru_tones, det_ru_idx);
    if (!layout_res) return std::unexpected(layout_res.error());
    const OfdmLayout layout = *layout_res;
    const bool is_he_eht =
        (detected_std == WifiStandard::Dot11ax || detected_std == WifiStandard::Dot11be);

    auto mcs_res = lookup_ofdm_mcs(detected_std, det_mcs);
    if (!mcs_res) return std::unexpected(mcs_res.error());
    const McsSpec mcs_spec = *mcs_res;

    const double active_norm = static_cast<double>(layout.active_indices.size());
    const std::size_t n_ltf = (det_nsts == 1) ? 1 : (det_nsts == 2 ? 2 : 4);
    const std::size_t n_fft_data = is_he_eht ? (n_fft * 4) : n_fft;
    const std::size_t n_cp_ltf = is_he_eht ? (n_fft_data / 4) : n_cp_long; // 3.2 us vs 0.8 us
    const std::size_t sym_len_ltf = n_fft_data + n_cp_ltf;
    if (is_he_eht) {
        data_start = xltf_start + n_ltf * sym_len_ltf;
    }
    const std::size_t n_cp_data =
        is_he_eht ? (det_gi_code == 0 ? (n_fft_data / 16) : (det_gi_code == 2 ? (n_fft_data / 4) : (n_fft_data / 8)))
                  : (det_sgi ? (n_fft_data / 8) : n_cp_long);
    const std::size_t sym_len_data = n_fft_data + n_cp_data;

    // 6. Full MIMO Channel Matrix Estimation H[bin][r][s]
    std::vector<std::array<std::array<ComplexF, 4>, 4>> h_mimo(n_fft_data);
    if (detected_std == WifiStandard::Dot11ag) {
        for (std::size_t r = 0; r < n_rx; ++r) {
            for (int k : layout.active_indices) {
                const std::size_t b = sc_to_fft_bin(k, n_fft_data);
                h_mimo[b][r][0] = h_leg[r][b];
            }
        }
    } else {
        // Orthogonal P-matrix demapping across N_ltf HT/VHT/HE/EHT-LTF symbols
        std::vector<std::vector<std::vector<ComplexF>>> y_ltf(
            n_rx, std::vector<std::vector<ComplexF>>(n_ltf));
        for (std::size_t r = 0; r < n_rx; ++r) {
            for (std::size_t m = 0; m < n_ltf; ++m) {
                auto f = fft_ofdm_symbol(rx_corr[r], xltf_start + m * sym_len_ltf + n_cp_ltf,
                                         n_fft_data, active_norm, fft);
                if (!f) return std::unexpected(f.error());
                y_ltf[r][m] = std::move(*f);
            }
        }
        const float inv_nltf = 1.0f / static_cast<float>(n_ltf);
        for (int k : layout.active_indices) {
            const std::size_t b = sc_to_fft_bin(k, n_fft_data);
            const float ref = ieee_xltf_tone(det_bw, k);
            for (std::size_t r = 0; r < n_rx; ++r) {
                for (std::size_t s = 0; s < det_nsts; ++s) {
                    ComplexF acc{0.0f, 0.0f};
                    for (std::size_t m = 0; m < n_ltf; ++m) {
                        acc += y_ltf[r][m][b] * ieee_p_matrix(s, m);
                    }
                    h_mimo[b][r][s] = acc * (inv_nltf / ref);
                }
            }
        }
    }

    // Spectral flatness across active subcarriers
    double h_pow_min = 1e30, h_pow_max = 0.0, h_pow_sum = 0.0;
    for (int k : layout.active_indices) {
        const std::size_t b = sc_to_fft_bin(k, n_fft_data);
        double p = 0.0;
        for (std::size_t r = 0; r < n_rx; ++r) {
            for (std::size_t s = 0; s < det_nsts; ++s) p += std::norm(h_mimo[b][r][s]);
        }
        h_pow_min = std::min(h_pow_min, p);
        h_pow_max = std::max(h_pow_max, p);
        h_pow_sum += p;
    }
    const double h_pow_avg = h_pow_sum / std::max<std::size_t>(1, layout.active_indices.size());
    const double flatness_db =
        10.0 * std::log10(std::max(1e-12, h_pow_max / std::max(1e-12, h_pow_min)));

    // 7. Data Symbol Equalization (ZF/MMSE MIMO) + Per-Symbol Pilot CPE/SCO Tracking + EVM
    if (data_start + sym_len_data > pkt_len) {
        return make_error(ErrorCode::InvalidArgument, "No complete OFDM data symbols in burst");
    }
    std::size_t num_data_syms = (pkt_len - data_start) / sym_len_data;
    if (expected_data_syms > 0 && expected_data_syms < num_data_syms) {
        num_data_syms = expected_data_syms;
    }
    num_data_syms = std::min<std::size_t>(num_data_syms, 256);

    const std::size_t pilot_sym_offset =
        (detected_std == WifiStandard::Dot11ag) ? 1 : (detected_std == WifiStandard::Dot11n ? 3 : 4);

    std::array<double, 4> stream_err_sq{};
    std::array<double, 4> stream_ref_sq{};
    double total_err_sq = 0.0;
    double total_ref_sq = 0.0;
    double peak_evm = 0.0;
    double phase_err_sq_sum = 0.0;
    double phase_err_peak_deg = 0.0;
    std::size_t total_const_pts = 0;
    double dc_power_acc = 0.0;
    double active_power_acc = 0.0;
    std::vector<double> sco_slopes;
    sco_slopes.reserve(num_data_syms);
    std::vector<ComplexF> constellation_trace;
    constellation_trace.reserve(1024);

    for (std::size_t l = 0; l < num_data_syms; ++l) {
        const std::size_t sym_fft_start = data_start + l * sym_len_data + n_cp_data;
        std::vector<std::vector<ComplexF>> y_sym(n_rx);
        for (std::size_t r = 0; r < n_rx; ++r) {
            auto f = fft_ofdm_symbol(rx_corr[r], sym_fft_start, n_fft_data, active_norm, fft);
            if (!f) return std::unexpected(f.error());
            y_sym[r] = std::move(*f);
            dc_power_acc += std::norm(y_sym[r][0]);
            for (int k : layout.data_indices) active_power_acc += std::norm(y_sym[r][sc_to_fft_bin(k, n_fft_data)]);
        }

        // Equalize a single subcarrier k across all spatial streams using ZF/MMSE MIMO solver
        auto eq_subcarrier = [&](int k) -> std::array<ComplexF, 4> {
            const std::size_t b = sc_to_fft_bin(k, n_fft_data);
            if (det_nsts == 1) {
                std::complex<double> num{0.0, 0.0};
                double den = 0.0;
                for (std::size_t r = 0; r < n_rx; ++r) {
                    const std::complex<double> h(h_mimo[b][r][0].real(), h_mimo[b][r][0].imag());
                    const std::complex<double> y(y_sym[r][b].real(), y_sym[r][b].imag());
                    num += std::conj(h) * y;
                    den += std::norm(h);
                }
                const auto x0 = (den > 1e-18) ? (num / den) : std::complex<double>{0.0, 0.0};
                return {ComplexF(static_cast<float>(x0.real()), static_cast<float>(x0.imag())), {}, {}, {}};
            }

            std::array<std::array<std::complex<double>, 4>, 4> g{};
            std::array<std::complex<double>, 4> rhs{};
            for (std::size_t i = 0; i < det_nsts; ++i) {
                for (std::size_t j = 0; j < det_nsts; ++j) {
                    std::complex<double> acc{0.0, 0.0};
                    for (std::size_t r = 0; r < n_rx; ++r) {
                        const std::complex<double> hi(h_mimo[b][r][i].real(), h_mimo[b][r][i].imag());
                        const std::complex<double> hj(h_mimo[b][r][j].real(), h_mimo[b][r][j].imag());
                        acc += std::conj(hi) * hj;
                    }
                    g[i][j] = acc;
                }
                g[i][i] += 1e-9 * std::max(1e-6, h_pow_avg); // Numerical stability floor
                std::complex<double> b_acc{0.0, 0.0};
                for (std::size_t r = 0; r < n_rx; ++r) {
                    const std::complex<double> hi(h_mimo[b][r][i].real(), h_mimo[b][r][i].imag());
                    const std::complex<double> y(y_sym[r][b].real(), y_sym[r][b].imag());
                    b_acc += std::conj(hi) * y;
                }
                rhs[i] = b_acc;
            }
            return solve_complex_linear_4x4(g, rhs, det_nsts);
        };

        // Pilot tracking: Common Phase Error (CPE) & Sampling Clock Offset (SCO) per stream
        std::array<double, 4> cpe{};
        std::array<double, 4> sco{};
        for (std::size_t s = 0; s < det_nsts; ++s) {
            std::complex<double> cpe_acc{0.0, 0.0};
            std::vector<double> p_k;
            std::vector<double> p_ang;
            for (std::size_t p = 0; p < layout.pilot_indices.size(); ++p) {
                const int kp = layout.pilot_indices[p];
                const auto eq_p = eq_subcarrier(kp)[s];
                const float ref_p = pilot_base_sign(det_bw, p, pilot_sym_offset + l);
                const std::complex<double> prod(eq_p.real() * ref_p, eq_p.imag() * ref_p);
                cpe_acc += prod;
                p_k.push_back(static_cast<double>(kp));
                p_ang.push_back(std::atan2(prod.imag(), prod.real()));
            }
            cpe[s] = std::atan2(cpe_acc.imag(), cpe_acc.real());

            // Linear slope of residual pilot phase vs subcarrier index k -> SCO
            double num = 0.0, den = 0.0;
            for (std::size_t p = 0; p < p_k.size(); ++p) {
                const double res_ang = wrap_pi(p_ang[p] - cpe[s]);
                num += p_k[p] * res_ang;
                den += p_k[p] * p_k[p];
            }
            sco[s] = (den > 1e-12) ? (num / den) : 0.0;
        }
        sco_slopes.push_back(sco[0]);

        // Equalize, derotate by CPE + SCO, slice & accumulate EVM / Phase Error on data tones
        for (int k : layout.data_indices) {
            const auto eq_d = eq_subcarrier(k);
            for (std::size_t s = 0; s < det_nsts; ++s) {
                const double ph_corr = -(cpe[s] + sco[s] * static_cast<double>(k));
                const ComplexF z = eq_d[s] * ComplexF(static_cast<float>(std::cos(ph_corr)),
                                                      static_cast<float>(std::sin(ph_corr)));
                if (constellation_trace.size() < 1024 && s == 0) {
                    constellation_trace.push_back(z);
                }
                const ComplexF ideal = slice_qam_symbol(mcs_spec.mod, z);
                const double err2 = static_cast<double>(std::norm(z - ideal));
                const double ref2 = static_cast<double>(std::norm(ideal));

                stream_err_sq[s] += err2;
                stream_ref_sq[s] += ref2;
                total_err_sq += err2;
                total_ref_sq += ref2;
                const double evm_pt = std::sqrt(err2 / std::max(1e-12, ref2));
                if (evm_pt > peak_evm) peak_evm = evm_pt;

                const ComplexF prod = z * std::conj(ideal);
                const double perr_deg =
                    std::abs(std::atan2(static_cast<double>(prod.imag()),
                                        static_cast<double>(prod.real()))) *
                    (180.0 / std::numbers::pi);
                phase_err_sq_sum += perr_deg * perr_deg;
                if (perr_deg > phase_err_peak_deg) phase_err_peak_deg = perr_deg;
                ++total_const_pts;
            }
        }
    }

    // Sampling clock error in ppm from SCO slope drift across OFDM symbols
    double clk_err_ppm = 0.0;
    if (sco_slopes.size() >= 4) {
        const double m_bar = 0.5 * static_cast<double>(sco_slopes.size() - 1);
        double num = 0.0, den = 0.0;
        for (std::size_t l = 0; l < sco_slopes.size(); ++l) {
            const double dl = static_cast<double>(l) - m_bar;
            num += dl * sco_slopes[l];
            den += dl * dl;
        }
        const double dslope_per_sym = (den > 1e-12) ? (num / den) : 0.0;
        const double sym_dur_s = static_cast<double>(sym_len_data) / fs;
        clk_err_ppm =
            (dslope_per_sym / (2.0 * std::numbers::pi * layout.subcarrier_spacing_hz * sym_dur_s)) * 1e6;
    }

    const double evm_rms = std::sqrt(total_err_sq / std::max(1e-18, total_ref_sq));
    const double evm_rms_db = 20.0 * std::log10(std::max(1e-6, evm_rms));
    const double evm_rms_pct = evm_rms * 100.0;
    const double evm_peak_db = 20.0 * std::log10(std::max(1e-6, peak_evm));
    const double phase_rms_deg =
        std::sqrt(phase_err_sq_sum / std::max<std::size_t>(1, total_const_pts));
    const double avg_tone_pwr =
        active_power_acc / std::max<std::size_t>(1, n_rx * num_data_syms * layout.data_indices.size());
    const double lo_leakage_db =
        10.0 * std::log10(std::max(1e-12, (dc_power_acc / std::max<std::size_t>(1, n_rx * num_data_syms)) /
                                              std::max(1e-12, avg_tone_pwr)));

    // 8. IEEE 802.11 Spectral Emission Mask (100 kHz RBW Welch PSD)
    const std::size_t psd_fft =
        std::clamp<std::size_t>(std::bit_ceil(static_cast<std::size_t>(1.5 * fs / 100e3)), 512, 8192);
    auto psd_res = dsp::SegmentedSpectrumStitcher::compute_segment_psd_dbm(
        burst.channel_view(0).subspan(pkt_s, pkt_len), burst.meta.center_freq_hz, fs, psd_fft, fft);
    SpectrumTrace trace;
    SpectralMaskEval mask_eval;
    if (psd_res) {
        trace.start_freq_hz = burst.meta.center_freq_hz - 0.5 * fs;
        trace.bin_spacing_hz = psd_res->bin_spacing_hz;
        trace.rbw_hz = 1.5 * psd_res->bin_spacing_hz;
        trace.power_dbm = psd_res->power_dbm;
        mask_eval = evaluate_wifi_spectral_mask(trace, burst.meta.center_freq_hz, detected_std, det_bw);
    }

    // IEEE 802.11 EVM Pass Limits by Modulation
    double evm_limit_db = -5.0;
    switch (mcs_spec.mod) {
    case WifiModulation::Bpsk: evm_limit_db = -5.0; break;
    case WifiModulation::Qpsk: evm_limit_db = -10.0; break;
    case WifiModulation::Qam16: evm_limit_db = -16.0; break;
    case WifiModulation::Qam64: evm_limit_db = -25.0; break;
    case WifiModulation::Qam256: evm_limit_db = -32.0; break;
    case WifiModulation::Qam1024: evm_limit_db = -35.0; break;
    case WifiModulation::Qam4096: evm_limit_db = -38.0; break;
    }

    MeasurementResult res;
    res.standard = "WIFI_" + wifi_standard_to_string(detected_std);
    res.pass = (evm_rms_db <= evm_limit_db) && mask_eval.pass;
    res.calibration_version = burst.meta.calibration_version;
    res.spectrum = std::move(trace);
    res.constellation = std::move(constellation_trace);
    res.metrics = {
        MetricEntry{"POWER_RMS", avg_rx_rms_dbm, "dBm"},
        MetricEntry{"POWER_PEAK", peak_rx_dbm, "dBm"},
        MetricEntry{"EVM_RMS_DB", evm_rms_db, "dB"},
        MetricEntry{"EVM_RMS_PCT", evm_rms_pct, "%"},
        MetricEntry{"EVM_PEAK_DB", evm_peak_db, "dB"},
        MetricEntry{"FREQ_ERROR", total_cfo_hz, "Hz"},
        MetricEntry{"CLK_ERROR_PPM", clk_err_ppm, "ppm"},
        MetricEntry{"PHASE_ERROR_RMS", phase_rms_deg, "deg"},
        MetricEntry{"PHASE_ERROR_PEAK", phase_err_peak_deg, "deg"},
        MetricEntry{"MASK_PASS", mask_eval.pass ? 1.0 : 0.0, ""},
        MetricEntry{"MASK_MARGIN", mask_eval.worst_margin_db, "dB"},
        MetricEntry{"SPECTRAL_FLATNESS", flatness_db, "dB"},
        MetricEntry{"LO_LEAKAGE", lo_leakage_db, "dB"},
        MetricEntry{"DETECTED_BW_MHZ", static_cast<double>(static_cast<int>(det_bw)), "MHz"},
        MetricEntry{"DETECTED_MCS", static_cast<double>(det_mcs), ""},
        MetricEntry{"DETECTED_NSS", static_cast<double>(det_nsts), ""},
    };
    for (std::size_t s = 0; s < det_nsts; ++s) {
        const double s_evm =
            20.0 * std::log10(std::max(1e-6, std::sqrt(stream_err_sq[s] / std::max(1e-18, stream_ref_sq[s]))));
        res.metrics.push_back(MetricEntry{"EVM_STREAM" + std::to_string(s) + "_DB", s_evm, "dB"});
    }
    return res;
}

} // namespace astrolabe::standards::wifi
