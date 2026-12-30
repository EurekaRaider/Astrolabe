#include <astrolabe/standards/3gpp/crc_and_rm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

namespace astrolabe::standards::threegpp {

namespace {

struct CrcSpec {
    CrcType type;
    std::size_t width;
    std::uint32_t poly;
};

// 3GPP TS 36.212 §5.1.1 & TS 38.212 §5.1 generator polynomials (leading x^L term omitted).
constexpr std::array<CrcSpec, 7> kCrcSpecs{{
    {CrcType::Crc6, 6, 0x21u},
    {CrcType::Crc8, 8, 0x9Bu},
    {CrcType::Crc11, 11, 0x621u},
    {CrcType::Crc16, 16, 0x1021u},
    {CrcType::Crc24A, 24, 0x864CFBu},
    {CrcType::Crc24B, 24, 0x800063u},
    {CrcType::Crc24C, 24, 0xB2B117u},
}};

[[nodiscard]] const CrcSpec& lookup_crc_spec(CrcType type) noexcept {
    for (const auto& s : kCrcSpecs) {
        if (s.type == type) return s;
    }
    return kCrcSpecs[4];
}

[[nodiscard]] std::uint32_t compute_crc_reg(std::span<const std::uint8_t> bits,
                                            const CrcSpec& spec) noexcept {
    const std::uint32_t top_bit = 1u << (spec.width - 1);
    const std::uint32_t mask = (spec.width == 32) ? 0xFFFFFFFFu : ((1u << spec.width) - 1u);
    std::uint32_t reg = 0u;
    for (std::uint8_t raw_b : bits) {
        const std::uint32_t fb = ((reg & top_bit) != 0u ? 1u : 0u) ^ (raw_b & 1u);
        reg = (reg << 1u) & mask;
        if (fb != 0u) reg ^= spec.poly;
    }
    return reg & mask;
}

// Exact 32x11 binary rows from 3GPP TS 38.212 Table 5.3.3.3-1 / TS 36.212 Table 5.2.2.6.4-1.
constexpr std::array<std::array<std::uint8_t, 11>, 32> kRmMatrix{{
    {{1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 1}}, {{1, 1, 1, 0, 0, 0, 0, 0, 0, 1, 1}},
    {{1, 0, 0, 1, 0, 0, 1, 0, 1, 1, 1}}, {{1, 0, 1, 1, 0, 0, 0, 0, 1, 0, 1}},
    {{1, 1, 1, 1, 0, 0, 0, 1, 0, 0, 1}}, {{1, 1, 0, 0, 1, 0, 1, 1, 1, 0, 1}},
    {{1, 0, 1, 0, 1, 0, 1, 0, 1, 1, 1}}, {{1, 0, 0, 1, 1, 0, 0, 1, 1, 0, 1}},
    {{1, 1, 0, 1, 1, 0, 0, 1, 0, 1, 1}}, {{1, 0, 1, 1, 1, 0, 1, 0, 0, 1, 1}},
    {{1, 0, 1, 0, 0, 1, 1, 1, 0, 1, 1}}, {{1, 1, 1, 0, 0, 1, 1, 0, 1, 0, 1}},
    {{1, 0, 0, 1, 0, 1, 0, 1, 1, 1, 1}}, {{1, 1, 0, 1, 0, 1, 0, 1, 0, 1, 1}},
    {{1, 0, 0, 0, 1, 1, 0, 1, 0, 0, 1}}, {{1, 1, 0, 0, 1, 1, 1, 1, 0, 1, 1}},
    {{1, 1, 1, 0, 1, 1, 1, 0, 0, 1, 0}}, {{1, 0, 0, 1, 1, 1, 0, 0, 1, 0, 0}},
    {{1, 1, 0, 1, 1, 1, 1, 1, 0, 0, 0}}, {{1, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0}},
    {{1, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1}}, {{1, 1, 0, 1, 0, 0, 0, 0, 0, 1, 1}},
    {{1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 1}}, {{1, 1, 1, 0, 1, 0, 0, 0, 1, 1, 1}},
    {{1, 1, 1, 1, 1, 0, 1, 1, 1, 1, 0}}, {{1, 1, 0, 0, 0, 1, 1, 1, 0, 0, 1}},
    {{1, 0, 1, 1, 0, 1, 0, 0, 1, 1, 0}}, {{1, 1, 1, 1, 0, 1, 0, 1, 1, 1, 0}},
    {{1, 0, 1, 0, 1, 1, 1, 0, 1, 0, 0}}, {{1, 0, 1, 1, 1, 1, 1, 1, 1, 0, 0}},
    {{1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1}}, {{1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}},
}};

// Columns 11 and 12 of 3GPP TS 36.212 Table 5.2.3.3-1 extending kRmMatrix[0..19] to (20, 13).
constexpr std::array<std::array<std::uint8_t, 2>, 20> kRm20ExtraCols{{
    {{1, 0}}, {{1, 0}}, {{1, 1}}, {{1, 1}}, {{1, 1}}, {{1, 1}}, {{0, 1}},
    {{1, 1}}, {{1, 1}}, {{1, 1}}, {{1, 1}}, {{1, 1}}, {{0, 1}}, {{1, 1}},
    {{1, 1}}, {{0, 1}}, {{1, 1}}, {{1, 1}}, {{0, 0}}, {{0, 0}},
}};

// Minimum RM(32, O) output length for full GF(2) column rank on kRmMatrix[0..E-1, 0..O-1].
constexpr std::array<std::size_t, 12> kRm32MinFullRankE{{0, 1, 3, 3, 5, 6, 11, 11, 11, 11, 11, 17}};

[[nodiscard]] std::uint8_t rm_base_bit(std::uint16_t word,
                                       std::size_t num_info,
                                       std::size_t row) noexcept {
    std::uint8_t acc = 0u;
    for (std::size_t n = 0; n < num_info; ++n) {
        if (!((word >> n) & 1u)) continue;
        acc ^= (n < 11) ? kRmMatrix[row][n] : kRm20ExtraCols[row][n - 11];
    }
    return acc & 1u;
}

[[nodiscard]] std::vector<std::uint8_t> decode_simplex_2bit(std::span<const float> coded_llrs) {
    std::array<double, 3> acc{{0.0, 0.0, 0.0}};
    for (std::size_t i = 0; i < coded_llrs.size(); ++i) {
        acc[i % 3] += static_cast<double>(coded_llrs[i]);
    }
    double best_metric = -std::numeric_limits<double>::infinity();
    std::uint8_t best_word = 0;
    for (std::uint8_t w = 0; w < 4; ++w) {
        const std::uint8_t b0 = w & 1u;
        const std::uint8_t b1 = (w >> 1u) & 1u;
        const auto b2 = static_cast<std::uint8_t>(b0 ^ b1);
        const double m =
            (b0 ? -acc[0] : acc[0]) + (b1 ? -acc[1] : acc[1]) + (b2 ? -acc[2] : acc[2]);
        if (m > best_metric) {
            best_metric = m;
            best_word = w;
        }
    }
    return {static_cast<std::uint8_t>(best_word & 1u),
            static_cast<std::uint8_t>((best_word >> 1u) & 1u)};
}

} // namespace

std::size_t crc_bit_width(CrcType type) noexcept {
    return lookup_crc_spec(type).width;
}

std::vector<std::uint8_t> compute_crc_bits(std::span<const std::uint8_t> data_bits,
                                           CrcType type,
                                           std::uint32_t rnti_mask) {
    const auto& spec = lookup_crc_spec(type);
    const std::uint32_t mask = (spec.width == 32) ? 0xFFFFFFFFu : ((1u << spec.width) - 1u);
    const std::uint32_t reg = compute_crc_reg(data_bits, spec) ^ (rnti_mask & mask);
    std::vector<std::uint8_t> parity(spec.width);
    for (std::size_t i = 0; i < spec.width; ++i) {
        parity[i] = static_cast<std::uint8_t>((reg >> (spec.width - 1 - i)) & 1u);
    }
    return parity;
}

std::vector<std::uint8_t> append_crc_bits(std::span<const std::uint8_t> data_bits,
                                          CrcType type,
                                          std::uint32_t rnti_mask) {
    const auto parity = compute_crc_bits(data_bits, type, rnti_mask);
    std::vector<std::uint8_t> out;
    out.reserve(data_bits.size() + parity.size());
    out.insert(out.end(), data_bits.begin(), data_bits.end());
    out.insert(out.end(), parity.begin(), parity.end());
    return out;
}

bool verify_crc_bits(std::span<const std::uint8_t> bits_with_crc,
                     CrcType type,
                     std::uint32_t rnti_mask) noexcept {
    const auto& spec = lookup_crc_spec(type);
    if (bits_with_crc.size() < spec.width) return false;
    const std::size_t payload_len = bits_with_crc.size() - spec.width;
    const std::uint32_t mask = (spec.width == 32) ? 0xFFFFFFFFu : ((1u << spec.width) - 1u);
    const std::uint32_t expected =
        compute_crc_reg(bits_with_crc.subspan(0, payload_len), spec) ^ (rnti_mask & mask);
    std::uint32_t rx_crc = 0u;
    for (std::size_t i = 0; i < spec.width; ++i) {
        rx_crc = (rx_crc << 1u) | (bits_with_crc[payload_len + i] & 1u);
    }
    return rx_crc == expected;
}

Result<std::vector<std::uint8_t>> encode_rm32_uci_bits(std::span<const std::uint8_t> info_bits,
                                                       std::size_t out_coded_bits) {
    const std::size_t k = info_bits.size();
    if (k == 0 || k > 11 || out_coded_bits < kRm32MinFullRankE[k]) {
        return make_error(ErrorCode::InvalidArgument,
                          "RM32 UCI encoder requires 1..11 info bits and full-rank coded length");
    }
    std::uint16_t word = 0u;
    for (std::size_t n = 0; n < k; ++n) {
        if (info_bits[n] & 1u) word |= static_cast<std::uint16_t>(1u << n);
    }
    std::array<std::uint8_t, 32> base{};
    for (std::size_t r = 0; r < 32; ++r) base[r] = rm_base_bit(word, k, r);
    std::vector<std::uint8_t> out(out_coded_bits);
    for (std::size_t i = 0; i < out_coded_bits; ++i) out[i] = base[i & 31u];
    return out;
}

Result<std::vector<std::uint8_t>> decode_rm32_uci_llrs(std::span<const float> coded_llrs,
                                                       std::size_t num_info_bits) {
    if (num_info_bits == 0 || num_info_bits > 11 ||
        coded_llrs.size() < kRm32MinFullRankE[num_info_bits]) {
        return make_error(ErrorCode::InvalidArgument,
                          "RM32 UCI decoder requires 1..11 info bits and full-rank LLR length");
    }
    std::array<double, 32> folded{};
    for (std::size_t i = 0; i < coded_llrs.size(); ++i) {
        folded[i & 31u] += static_cast<double>(coded_llrs[i]);
    }
    const auto num_cw = static_cast<std::uint16_t>(1u << num_info_bits);
    double best_score = -std::numeric_limits<double>::infinity();
    std::uint16_t best_word = 0u;
    for (std::uint16_t w = 0; w < num_cw; ++w) {
        double score = 0.0;
        for (std::size_t r = 0; r < 32; ++r) {
            score += rm_base_bit(w, num_info_bits, r) ? -folded[r] : folded[r];
        }
        if (score > best_score) {
            best_score = score;
            best_word = w;
        }
    }
    std::vector<std::uint8_t> decoded(num_info_bits);
    for (std::size_t n = 0; n < num_info_bits; ++n) {
        decoded[n] = static_cast<std::uint8_t>((best_word >> n) & 1u);
    }
    return decoded;
}

Result<std::vector<std::uint8_t>> encode_small_uci_bits(std::span<const std::uint8_t> info_bits,
                                                        std::size_t out_coded_bits) {
    const std::size_t k = info_bits.size();
    if (k == 0 || k > 11 || out_coded_bits == 0) {
        return make_error(ErrorCode::InvalidArgument,
                          "Small UCI encoder requires 1..11 info bits and non-zero output length");
    }
    std::vector<std::uint8_t> out(out_coded_bits);
    if (k == 1) {
        std::fill(out.begin(), out.end(), static_cast<std::uint8_t>(info_bits[0] & 1u));
        return out;
    }
    if (k == 2) {
        if (out_coded_bits < 2) {
            return make_error(ErrorCode::InvalidArgument, "2-bit simplex UCI requires >= 2 bits");
        }
        const std::array<std::uint8_t, 3> simplex{{
            static_cast<std::uint8_t>(info_bits[0] & 1u),
            static_cast<std::uint8_t>(info_bits[1] & 1u),
            static_cast<std::uint8_t>((info_bits[0] ^ info_bits[1]) & 1u),
        }};
        for (std::size_t i = 0; i < out_coded_bits; ++i) out[i] = simplex[i % 3];
        return out;
    }
    return encode_rm32_uci_bits(info_bits, out_coded_bits);
}

Result<std::vector<std::uint8_t>> decode_small_uci_llrs(std::span<const float> coded_llrs,
                                                        std::size_t num_info_bits) {
    if (num_info_bits == 0 || num_info_bits > 11 || coded_llrs.empty()) {
        return make_error(ErrorCode::InvalidArgument,
                          "Small UCI decoder requires 1..11 info bits and non-empty LLRs");
    }
    if (num_info_bits == 1) {
        double sum = 0.0;
        for (float l : coded_llrs) sum += static_cast<double>(l);
        return std::vector<std::uint8_t>{static_cast<std::uint8_t>(sum < 0.0 ? 1u : 0u)};
    }
    if (num_info_bits == 2) {
        if (coded_llrs.size() < 2) {
            return make_error(ErrorCode::InvalidArgument, "2-bit simplex UCI requires >= 2 LLRs");
        }
        return decode_simplex_2bit(coded_llrs);
    }
    return decode_rm32_uci_llrs(coded_llrs, num_info_bits);
}

Result<std::vector<std::uint8_t>> encode_pucch_f2_rm20(std::span<const std::uint8_t> info_bits) {
    const std::size_t a = info_bits.size();
    if (a == 0 || a > 13) {
        return make_error(ErrorCode::InvalidArgument, "PUCCH Format 2 RM(20, A) expects 1..13 bits");
    }
    std::uint16_t word = 0u;
    for (std::size_t n = 0; n < a; ++n) {
        if (info_bits[n] & 1u) word |= static_cast<std::uint16_t>(1u << n);
    }
    std::vector<std::uint8_t> out(20);
    for (std::size_t r = 0; r < 20; ++r) out[r] = rm_base_bit(word, a, r);
    return out;
}

Result<std::vector<std::uint8_t>> decode_pucch_f2_rm20(std::span<const float> coded_llrs_20,
                                                       std::size_t num_info_bits) {
    if (num_info_bits == 0 || num_info_bits > 13 || coded_llrs_20.size() < 20) {
        return make_error(ErrorCode::InvalidArgument,
                          "PUCCH Format 2 RM(20, A) decoder expects 1..13 info bits and 20 LLRs");
    }
    const auto num_cw = static_cast<std::uint16_t>(1u << num_info_bits);
    double best_score = -std::numeric_limits<double>::infinity();
    std::uint16_t best_word = 0u;
    for (std::uint16_t w = 0; w < num_cw; ++w) {
        double score = 0.0;
        for (std::size_t r = 0; r < 20; ++r) {
            const auto l = static_cast<double>(coded_llrs_20[r]);
            score += rm_base_bit(w, num_info_bits, r) ? -l : l;
        }
        if (score > best_score) {
            best_score = score;
            best_word = w;
        }
    }
    std::vector<std::uint8_t> decoded(num_info_bits);
    for (std::size_t n = 0; n < num_info_bits; ++n) {
        decoded[n] = static_cast<std::uint8_t>((best_word >> n) & 1u);
    }
    return decoded;
}

std::vector<std::uint8_t> build_3gpp_uci_info_bits(std::size_t num_bits, std::uint32_t payload) {
    std::vector<std::uint8_t> out(num_bits, 0u);
    for (std::size_t i = 0; i < num_bits; ++i) {
        out[i] = (i < 32) ? static_cast<std::uint8_t>((payload >> i) & 1u)
                          : static_cast<std::uint8_t>((i + 1) & 1u);
    }
    return out;
}

bool verify_reencoded_uci_llrs(std::span<const float> coded_llrs,
                               std::span<const std::uint8_t> decoded_info_bits,
                               bool use_pucch_f2_rm20,
                               double min_mean_abs_llr,
                               double min_corr_ratio) {
    if (coded_llrs.empty() || decoded_info_bits.empty()) return false;
    auto re_enc = use_pucch_f2_rm20 ? encode_pucch_f2_rm20(decoded_info_bits)
                                    : encode_small_uci_bits(decoded_info_bits, coded_llrs.size());
    if (!re_enc || re_enc->size() != coded_llrs.size()) return false;
    double agreed_sum = 0.0;
    double abs_sum = 0.0;
    for (std::size_t i = 0; i < coded_llrs.size(); ++i) {
        const float llr = coded_llrs[i];
        if (!std::isfinite(llr)) return false;
        const double sign = (((*re_enc)[i] & 1u) != 0u) ? -1.0 : 1.0;
        agreed_sum += sign * static_cast<double>(llr);
        abs_sum += std::abs(static_cast<double>(llr));
    }
    const double mean_abs_llr = abs_sum / static_cast<double>(coded_llrs.size());
    const double norm_corr = (abs_sum > 1e-12) ? (agreed_sum / abs_sum) : 0.0;
    return (mean_abs_llr >= min_mean_abs_llr) && (norm_corr >= min_corr_ratio);
}

} // namespace astrolabe::standards::threegpp
