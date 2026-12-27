#include "wifi_11b.hpp"
#include "wifi_coding.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <utility>
#include <vector>

namespace astrolabe::standards::wifi::b11_detail {

namespace {

[[nodiscard]] std::uint8_t descramble_11b_step(std::uint8_t scr_bit, std::uint8_t& reg) noexcept {
    const std::uint8_t y = scr_bit & 1u;
    const auto out = static_cast<std::uint8_t>((y ^ (reg >> 3) ^ (reg >> 6)) & 1u);
    reg = static_cast<std::uint8_t>(((reg << 1) | y) & 0x7Fu);
    return out;
}

[[nodiscard]] ComplexF despread_barker11(std::span<const ComplexF> chips,
                                         std::size_t chip_off) noexcept {
    ComplexF acc{0.0f, 0.0f};
    for (std::size_t j = 0; j < 11; ++j) {
        acc += chips[chip_off + j] * kBarker11[j];
    }
    return acc * (1.0f / 11.0f);
}

[[nodiscard]] ComplexF normalize_phasor(ComplexF z) noexcept {
    const float m = std::abs(z);
    return (m > 1e-12f) ? (z / m) : ComplexF{1.0f, 0.0f};
}

[[nodiscard]] std::pair<std::uint8_t, std::uint8_t> demap_dqpsk_gray(ComplexF diff) noexcept {
    const double ang_rad =
        std::atan2(static_cast<double>(diff.imag()), static_cast<double>(diff.real()));
    constexpr double kPi4 = 0.25 * std::numbers::pi;
    constexpr double k3Pi4 = 0.75 * std::numbers::pi;
    if (std::abs(ang_rad) <= kPi4) return {0u, 0u};
    if (ang_rad > kPi4 && ang_rad <= k3Pi4) return {0u, 1u};
    if (ang_rad < -kPi4 && ang_rad >= -k3Pi4) return {1u, 0u};
    return {1u, 1u};
}

[[nodiscard]] const std::array<std::array<ComplexF, 8>, 64>& cck11_codebook() {
    static const auto kBook = []() {
        std::array<std::array<ComplexF, 8>, 64> book{};
        for (std::size_t i2 = 0; i2 < 4; ++i2) {
            const double p2 = map_cck_qpsk_phase_rad(
                static_cast<std::uint8_t>((i2 >> 1) & 1u), static_cast<std::uint8_t>(i2 & 1u));
            for (std::size_t i3 = 0; i3 < 4; ++i3) {
                const double p3 = map_cck_qpsk_phase_rad(
                    static_cast<std::uint8_t>((i3 >> 1) & 1u), static_cast<std::uint8_t>(i3 & 1u));
                for (std::size_t i4 = 0; i4 < 4; ++i4) {
                    const double p4 = map_cck_qpsk_phase_rad(
                        static_cast<std::uint8_t>((i4 >> 1) & 1u),
                        static_cast<std::uint8_t>(i4 & 1u));
                    book[(i2 << 4) | (i3 << 2) | i4] = build_cck_chips(0.0, p2, p3, p4);
                }
            }
        }
        return book;
    }();
    return kBook;
}

[[nodiscard]] const std::array<std::array<ComplexF, 8>, 4>& cck55_codebook() {
    static const auto kBook = []() {
        std::array<std::array<ComplexF, 8>, 4> book{};
        for (std::size_t b2 = 0; b2 < 2; ++b2) {
            for (std::size_t b3 = 0; b3 < 2; ++b3) {
                const double p2 = static_cast<double>(b2) * std::numbers::pi +
                                  0.5 * std::numbers::pi;
                const double p4 = static_cast<double>(b3) * std::numbers::pi;
                book[(b2 << 1) | b3] = build_cck_chips(0.0, p2, 0.0, p4);
            }
        }
        return book;
    }();
    return kBook;
}

[[nodiscard]] bool parse_11b_plcp_rate_and_octets(std::uint8_t sig_byte,
                                                  std::uint8_t svc_byte,
                                                  std::uint16_t len_us,
                                                  bool short_preamble,
                                                  double& out_rate_mbps,
                                                  std::size_t& out_total_octets) noexcept {
    if (sig_byte == 10 && !short_preamble) {
        out_rate_mbps = 1.0;
        out_total_octets = static_cast<std::size_t>(len_us) / 8;
    } else if (sig_byte == 20) {
        out_rate_mbps = 2.0;
        out_total_octets = (static_cast<std::size_t>(len_us) * 2) / 8;
    } else if (sig_byte == 55) {
        out_rate_mbps = 5.5;
        out_total_octets = (static_cast<std::size_t>(len_us) * 11) / 16;
    } else if (sig_byte == 110) {
        out_rate_mbps = 11.0;
        const std::size_t raw_oct = (static_cast<std::size_t>(len_us) * 11) / 8;
        const std::size_t ext = ((svc_byte & 0x80u) != 0) ? 1u : 0u;
        out_total_octets = (raw_oct > ext) ? (raw_oct - ext) : 0;
    } else {
        return false;
    }
    return out_total_octets >= 5 && out_total_octets <= 4099;
}

[[nodiscard]] bool decode_11b_plcp_header(std::span<const ComplexF> all_chips,
                                          std::size_t chip_hdr,
                                          bool short_preamble,
                                          ComplexF sfd_last_sym,
                                          std::uint8_t& dreg,
                                          ComplexF& out_last_phasor,
                                          double& out_rate_mbps,
                                          std::size_t& out_total_octets) {
    const std::size_t hdr_chips = short_preamble ? (24 * 11) : (48 * 11);
    if (chip_hdr + hdr_chips > all_chips.size()) return false;

    std::array<std::uint8_t, 48> hdr_bits{};
    ComplexF prev_phasor = normalize_phasor(sfd_last_sym);
    if (!short_preamble) {
        for (std::size_t h = 0; h < 48; ++h) {
            const ComplexF sym = despread_barker11(all_chips, chip_hdr + h * 11);
            const std::uint8_t scr = ((sym * std::conj(prev_phasor)).real() < 0.0f) ? 1u : 0u;
            prev_phasor = normalize_phasor(sym);
            hdr_bits[h] = descramble_11b_step(scr, dreg);
        }
    } else {
        for (std::size_t s = 0; s < 24; ++s) {
            const ComplexF sym = despread_barker11(all_chips, chip_hdr + s * 11);
            const auto [b0, b1] = demap_dqpsk_gray(sym * std::conj(prev_phasor));
            prev_phasor = normalize_phasor(sym);
            hdr_bits[2 * s] = descramble_11b_step(b0, dreg);
            hdr_bits[2 * s + 1] = descramble_11b_step(b1, dreg);
        }
    }
    out_last_phasor = prev_phasor;

    std::uint8_t sig_byte = 0;
    std::uint8_t svc_byte = 0;
    std::uint16_t len_us = 0;
    std::uint16_t rx_crc16 = 0;
    for (std::size_t i = 0; i < 8; ++i) {
        sig_byte = static_cast<std::uint8_t>(sig_byte | ((hdr_bits[i] & 1u) << i));
        svc_byte = static_cast<std::uint8_t>(svc_byte | ((hdr_bits[8 + i] & 1u) << i));
    }
    for (std::size_t i = 0; i < 16; ++i) {
        len_us = static_cast<std::uint16_t>(len_us | ((hdr_bits[16 + i] & 1u) << i));
        rx_crc16 = static_cast<std::uint16_t>((rx_crc16 << 1) | (hdr_bits[32 + i] & 1u));
    }
    const std::uint16_t calc_crc16 =
        compute_11b_crc16(std::span<const std::uint8_t>(hdr_bits.data(), 32));
    if (rx_crc16 != calc_crc16) return false;
    return parse_11b_plcp_rate_and_octets(sig_byte, svc_byte, len_us, short_preamble,
                                          out_rate_mbps, out_total_octets);
}

template <std::size_t CodebookSize>
[[nodiscard]] std::pair<std::size_t, ComplexF> match_cck_codeword(
    std::span<const ComplexF> rx8,
    const std::array<std::array<ComplexF, 8>, CodebookSize>& book) noexcept {
    std::size_t best_m = 0;
    float best_norm = -1.0f;
    ComplexF best_corr{1.0f, 0.0f};
    for (std::size_t m = 0; m < CodebookSize; ++m) {
        ComplexF corr{0.0f, 0.0f};
        for (std::size_t j = 0; j < 8; ++j) corr += rx8[j] * std::conj(book[m][j]);
        const float cn = std::norm(corr);
        if (cn > best_norm) {
            best_norm = cn;
            best_m = m;
            best_corr = corr;
        }
    }
    return {best_m, best_corr};
}

void demodulate_11b_cck_payload(std::span<const ComplexF> data_chips,
                                std::size_t n_syms,
                                bool is_11m,
                                ComplexF& ref_phasor,
                                std::uint8_t& dreg,
                                std::vector<std::uint8_t>& out_bits) {
    const std::size_t cw_bits = is_11m ? 6 : 2;
    for (std::size_t s = 0; s < n_syms; ++s) {
        const auto rx8 = data_chips.subspan(s * 8, 8);
        const auto [best_m, best_corr] =
            is_11m ? match_cck_codeword(rx8, cck11_codebook())
                   : match_cck_codeword(rx8, cck55_codebook());
        const ComplexF new_ph = normalize_phasor(best_corr);
        ComplexF diff = new_ph * std::conj(ref_phasor);
        if (s & 1u) diff = -diff;
        const auto [b0, b1] = demap_dqpsk_gray(diff);
        ref_phasor = new_ph;
        out_bits.push_back(descramble_11b_step(b0, dreg));
        out_bits.push_back(descramble_11b_step(b1, dreg));
        for (std::size_t b = cw_bits; b > 0; --b) {
            const auto bit = static_cast<std::uint8_t>((best_m >> (b - 1)) & 1u);
            out_bits.push_back(descramble_11b_step(bit, dreg));
        }
    }
}

[[nodiscard]] bool verify_11b_psdu_fcs(std::span<const std::uint8_t> data_bits,
                                       std::size_t total_octets) {
    if (data_bits.size() < total_octets * 8 || total_octets < 5) return false;
    std::vector<std::uint8_t> psdu(total_octets, 0);
    for (std::size_t i = 0; i < total_octets; ++i) {
        std::uint8_t byte = 0;
        for (std::size_t b = 0; b < 8; ++b) {
            byte = static_cast<std::uint8_t>(byte | ((data_bits[i * 8 + b] & 1u) << b));
        }
        psdu[i] = byte;
    }
    const std::size_t body_len = total_octets - 4;
    const std::uint32_t calc_fcs =
        compute_fcs32(std::span<const std::uint8_t>(psdu.data(), body_len));
    const std::uint32_t rx_fcs =
        static_cast<std::uint32_t>(psdu[body_len]) |
        (static_cast<std::uint32_t>(psdu[body_len + 1]) << 8) |
        (static_cast<std::uint32_t>(psdu[body_len + 2]) << 16) |
        (static_cast<std::uint32_t>(psdu[body_len + 3]) << 24);
    return calc_fcs == rx_fcs;
}

[[nodiscard]] bool demodulate_and_verify_11b_fcs(std::span<const ComplexF> all_chips,
                                                 std::size_t data_start_chip,
                                                 double rate_mbps,
                                                 std::size_t total_octets,
                                                 ComplexF ref_phasor,
                                                 std::uint8_t dreg,
                                                 std::size_t& out_data_end_chip) {
    std::vector<std::uint8_t> data_bits;
    data_bits.reserve(total_octets * 8);
    if (rate_mbps <= 1.5) {
        const std::size_t n_syms = total_octets * 8;
        out_data_end_chip = data_start_chip + n_syms * 11;
        if (out_data_end_chip > all_chips.size()) return false;
        for (std::size_t s = 0; s < n_syms; ++s) {
            const ComplexF sym = despread_barker11(all_chips, data_start_chip + s * 11);
            const std::uint8_t scr = ((sym * std::conj(ref_phasor)).real() < 0.0f) ? 1u : 0u;
            ref_phasor = normalize_phasor(sym);
            data_bits.push_back(descramble_11b_step(scr, dreg));
        }
    } else if (rate_mbps <= 2.5) {
        const std::size_t n_syms = total_octets * 4;
        out_data_end_chip = data_start_chip + n_syms * 11;
        if (out_data_end_chip > all_chips.size()) return false;
        for (std::size_t s = 0; s < n_syms; ++s) {
            const ComplexF sym = despread_barker11(all_chips, data_start_chip + s * 11);
            const auto [b0, b1] = demap_dqpsk_gray(sym * std::conj(ref_phasor));
            ref_phasor = normalize_phasor(sym);
            data_bits.push_back(descramble_11b_step(b0, dreg));
            data_bits.push_back(descramble_11b_step(b1, dreg));
        }
    } else {
        const bool is_11m = (rate_mbps > 8.0);
        const std::size_t n_syms = is_11m ? total_octets : (total_octets * 2);
        out_data_end_chip = data_start_chip + n_syms * 8;
        if (out_data_end_chip > all_chips.size()) return false;
        demodulate_11b_cck_payload(all_chips.subspan(data_start_chip, n_syms * 8), n_syms, is_11m,
                                   ref_phasor, dreg, data_bits);
    }
    return verify_11b_psdu_fcs(data_bits, total_octets);
}

[[nodiscard]] bool match_preamble_sync_run(std::span<const std::uint8_t> descr,
                                           std::size_t m_end,
                                           bool is_short) noexcept {
    const std::size_t chk_hi = m_end - 15;
    const std::size_t chk_lo = (chk_hi > 14) ? (chk_hi - 14) : 8;
    if (chk_hi <= chk_lo) return false;
    const std::size_t span = chk_hi - chk_lo;
    if (span < 6) return false;
    std::size_t sync_matches = 0;
    const std::uint8_t expected = is_short ? 0u : 1u;
    for (std::size_t i = chk_lo; i < chk_hi; ++i) {
        if (descr[i] == expected) ++sync_matches;
    }
    return sync_matches * 4 >= span * 3;
}

} // namespace

Decoded11bPacket sync_sfd_and_decode_packet(std::span<const ComplexF> all_chips,
                                            std::size_t barker_off) {
    Decoded11bPacket pkt;
    pkt.bpsk_end_chip = all_chips.size();
    const std::size_t max_pre_syms =
        std::min<std::size_t>((all_chips.size() - barker_off) / 11, 220);
    if (max_pre_syms < 36) return pkt;

    std::vector<ComplexF> pre_syms(max_pre_syms);
    for (std::size_t m = 0; m < max_pre_syms; ++m) {
        pre_syms[m] = despread_barker11(all_chips, barker_off + m * 11);
    }

    std::vector<std::uint8_t> descr(max_pre_syms, 0);
    std::vector<std::uint8_t> reg_after(max_pre_syms, 0);
    std::uint8_t dreg = 0;
    for (std::size_t m = 1; m < max_pre_syms; ++m) {
        const std::uint8_t scr =
            ((pre_syms[m] * std::conj(pre_syms[m - 1])).real() < 0.0f) ? 1u : 0u;
        descr[m] = descramble_11b_step(scr, dreg);
        reg_after[m] = dreg;
    }

    for (std::size_t m_end = 24; m_end < max_pre_syms; ++m_end) {
        std::uint16_t w = 0;
        for (std::size_t b = 0; b < 16; ++b) {
            w = static_cast<std::uint16_t>(w | ((descr[m_end - 15 + b] & 1u) << b));
        }
        if (w != kLongSfd && w != kShortSfd) continue;
        const bool is_short = (w == kShortSfd);
        if (!match_preamble_sync_run(descr, m_end, is_short)) continue;

        pkt.sfd_found = true;
        pkt.short_preamble = is_short;
        const std::size_t chip_hdr = barker_off + (m_end + 1) * 11;
        std::uint8_t hdr_reg = reg_after[m_end];
        ComplexF last_hdr_ph{};
        double rate_mbps = 0.0;
        std::size_t total_octets = 0;
        if (decode_11b_plcp_header(all_chips, chip_hdr, is_short, pre_syms[m_end], hdr_reg,
                                   last_hdr_ph, rate_mbps, total_octets)) {
            pkt.hdr_crc_ok = true;
            pkt.rate_mbps = rate_mbps;
            pkt.data_start_chip = chip_hdr + (is_short ? (24 * 11) : (48 * 11));
            pkt.payload_crc_ok = demodulate_and_verify_11b_fcs(
                all_chips, pkt.data_start_chip, rate_mbps, total_octets, last_hdr_ph, hdr_reg,
                pkt.data_end_chip);
            pkt.bpsk_end_chip = is_short ? chip_hdr
                                         : ((rate_mbps <= 1.5) ? pkt.data_end_chip
                                                               : pkt.data_start_chip);
            return pkt;
        }
        pkt.bpsk_end_chip = chip_hdr;
    }
    return pkt;
}

} // namespace astrolabe::standards::wifi::b11_detail
