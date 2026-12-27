#include "wifi_11b.hpp"
#include "wifi_coding.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fir_filter.hpp>
#include <astrolabe/dsp/simd_ops.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <string>
#include <vector>

namespace astrolabe::standards::wifi {

namespace {

using namespace b11_detail;

struct Dot11bTxConfig {
    double rate_mbps{11.0};
    std::size_t psdu_bytes{128};
    double idle_us{50.0};
    double sample_rate_hz{44.0e6};
    std::size_t sps{4};
    bool short_preamble{false};
    std::uint8_t scrambler_seed{0x6Cu};
};

void append_bits_lsb(std::vector<std::uint8_t>& dst, std::uint32_t v, std::size_t n) {
    for (std::size_t i = 0; i < n; ++i) {
        dst.push_back(static_cast<std::uint8_t>((v >> i) & 1u));
    }
}

void append_bits_msb(std::vector<std::uint8_t>& dst, std::uint32_t v, std::size_t n) {
    for (std::size_t i = 0; i < n; ++i) {
        dst.push_back(static_cast<std::uint8_t>((v >> (n - 1 - i)) & 1u));
    }
}

constexpr std::uint8_t reverse7(std::uint8_t v) noexcept {
    std::uint8_t r = 0;
    for (int i = 0; i < 7; ++i) {
        r = static_cast<std::uint8_t>((r << 1) | ((v >> i) & 1u));
    }
    return r;
}

void scramble_11b_bits(std::vector<std::uint8_t>& bits, std::uint8_t seed) noexcept {
    // IEEE Std 802.11-2020 §16.2.4 Fig 16-7 specifies initial seed in [Z1..Z7] MSB-first order
    // (0x6C Long, 0x1B Short); our shift register stores Z1 at bit 0 and Z7 at bit 6.
    const std::uint8_t s7 = (seed & 0x7Fu) ? static_cast<std::uint8_t>(seed & 0x7Fu) : 0x6Cu;
    std::uint8_t reg = reverse7(s7);
    for (auto& b : bits) {
        const auto out = static_cast<std::uint8_t>((b ^ (reg >> 3) ^ (reg >> 6)) & 1u);
        reg = static_cast<std::uint8_t>(((reg << 1) | out) & 0x7Fu);
        b = out;
    }
}

Result<double> parse_11b_tx_rate_mbps(const ParameterMap& params) {
    double rate_mbps = 11.0;
    if (auto it = params.find("rate"); it != params.end()) {
        auto r = parse_double(it->second);
        if (!r) return std::unexpected(r.error());
        rate_mbps = *r;
    } else if (auto it2 = params.find("mcs"); it2 != params.end()) {
        auto m = parse_int(it2->second);
        if (!m || *m < 0 || *m > 3) {
            return make_error(ErrorCode::InvalidArgument, "802.11b MCS index must be 0..3");
        }
        static constexpr std::array<double, 4> kRates{{1.0, 2.0, 5.5, 11.0}};
        rate_mbps = kRates[static_cast<std::size_t>(*m)];
    }
    if (!std::isfinite(rate_mbps) ||
        (std::abs(rate_mbps - 1.0) > 1e-3 && std::abs(rate_mbps - 2.0) > 1e-3 &&
         std::abs(rate_mbps - 5.5) > 1e-3 && std::abs(rate_mbps - 11.0) > 1e-3)) {
        return make_error(ErrorCode::InvalidArgument,
                          "802.11b rate must be 1, 2, 5.5, or 11 Mbps");
    }
    return rate_mbps;
}

[[nodiscard]] Result<void> parse_11b_preamble_and_scrambler(const ParameterMap& params,
                                                            Dot11bTxConfig& cfg) {
    if (auto it = params.find("preamble"); it != params.end()) {
        const std::string p = to_upper(trim(it->second));
        if (p == "SHORT") {
            if (cfg.rate_mbps < 1.5) {
                return make_error(ErrorCode::InvalidArgument,
                                  "802.11b short PLCP preamble requires rate >= 2 Mbps");
            }
            cfg.short_preamble = true;
        } else if (p != "LONG") {
            return make_error(ErrorCode::InvalidArgument,
                              "802.11b preamble must be 'long' or 'short'");
        }
    }
    cfg.scrambler_seed = cfg.short_preamble ? 0x1Bu : 0x6Cu;
    if (auto it = params.find("scrambler"); it != params.end()) {
        auto sc = parse_int(it->second);
        if (!sc || *sc < 1 || *sc > 127) {
            return make_error(ErrorCode::InvalidArgument,
                              "802.11b scrambler seed must be in 1..127");
        }
        cfg.scrambler_seed = static_cast<std::uint8_t>(*sc);
    }
    return {};
}

Result<Dot11bTxConfig> parse_11b_tx_config(const ParameterMap& params) {
    Dot11bTxConfig cfg;
    auto rate_res = parse_11b_tx_rate_mbps(params);
    if (!rate_res) return std::unexpected(rate_res.error());
    cfg.rate_mbps = *rate_res;

    const auto len_it = params.contains("len") ? params.find("len") : params.find("payload_bytes");
    if (len_it != params.end()) {
        auto r = parse_size(len_it->second);
        if (!r) return std::unexpected(r.error());
        cfg.psdu_bytes = *r;
    }
    if (cfg.psdu_bytes == 0 || cfg.psdu_bytes > 4095) {
        return make_error(ErrorCode::InvalidArgument, "802.11b PSDU length must be 1..4095 bytes");
    }
    if (auto pr = parse_11b_preamble_and_scrambler(params, cfg); !pr) {
        return std::unexpected(pr.error());
    }

    const auto idle_it = params.contains("idle_us") ? params.find("idle_us") : params.find("idle");
    if (idle_it != params.end()) {
        auto r = parse_double(idle_it->second);
        if (!r) return std::unexpected(r.error());
        cfg.idle_us = *r;
    }
    if (!std::isfinite(cfg.idle_us) || cfg.idle_us < 0.0 || cfg.idle_us > 100000.0) {
        return make_error(ErrorCode::InvalidArgument, "802.11b idle_us must be in [0, 100000]");
    }
    if (auto it = params.find("srate"); it != params.end()) {
        auto r = parse_double(it->second);
        if (!r) return std::unexpected(r.error());
        cfg.sample_rate_hz = *r;
    }
    if (!std::isfinite(cfg.sample_rate_hz) || cfg.sample_rate_hz < 22.0e6 ||
        cfg.sample_rate_hz > 176.0e6 ||
        std::abs(std::remainder(cfg.sample_rate_hz, kChipRateHz)) > 1.0) {
        return make_error(
            ErrorCode::InvalidArgument,
            "802.11b sample rate must be an integer multiple of 11 MHz in [22, 176] MHz");
    }
    cfg.sps = static_cast<std::size_t>(std::round(cfg.sample_rate_hz / kChipRateHz));
    return cfg;
}

std::vector<std::uint8_t> build_11b_plcp_and_data_bits(const Dot11bTxConfig& cfg,
                                                       std::size_t& out_preamble_bits,
                                                       std::size_t& out_plcp_total_bits) {
    std::vector<std::uint8_t> bits;
    if (cfg.short_preamble) {
        bits.assign(56, 0u);
        append_bits_lsb(bits, kShortSfd, 16);
    } else {
        bits.assign(128, 1u);
        append_bits_lsb(bits, kLongSfd, 16);
    }
    out_preamble_bits = bits.size();

    std::vector<std::uint8_t> hdr;
    hdr.reserve(48);
    const auto sig_field = static_cast<std::uint8_t>(std::round(cfg.rate_mbps * 10.0));
    const std::size_t total_bits = (cfg.psdu_bytes + 4) * 8;
    const auto len_us =
        static_cast<std::uint16_t>(std::ceil(static_cast<double>(total_bits) / cfg.rate_mbps));
    const bool len_ext =
        (cfg.rate_mbps > 8.0) && (static_cast<std::size_t>(len_us) * 11 >= total_bits + 8);
    const auto service_field = static_cast<std::uint8_t>(0x04u | (len_ext ? 0x80u : 0x00u));

    append_bits_lsb(hdr, sig_field, 8);
    append_bits_lsb(hdr, service_field, 8);
    append_bits_lsb(hdr, len_us, 16);
    // IEEE Std 802.11-2020 Fig 16-3 shifts CCITT CRC-16 out MSB (~r15) first.
    const std::uint16_t crc16 = compute_11b_crc16(hdr);
    append_bits_msb(hdr, crc16, 16);
    bits.insert(bits.end(), hdr.begin(), hdr.end());
    out_plcp_total_bits = bits.size();

    std::vector<std::uint8_t> psdu(cfg.psdu_bytes);
    std::uint16_t lfsr = 0x1A5u;
    for (std::size_t i = 0; i < cfg.psdu_bytes; ++i) {
        psdu[i] = static_cast<std::uint8_t>(lfsr & 0xFFu);
        const std::uint16_t fb = ((lfsr >> 0) ^ (lfsr >> 2) ^ (lfsr >> 3) ^ (lfsr >> 5)) & 1u;
        lfsr = static_cast<std::uint16_t>((lfsr >> 1) | (fb << 15));
    }
    const std::uint32_t fcs = compute_fcs32(psdu);
    for (int b = 0; b < 4; ++b) {
        psdu.push_back(static_cast<std::uint8_t>((fcs >> (8 * b)) & 0xFFu));
    }
    for (std::uint8_t byte : psdu) append_bits_lsb(bits, byte, 8);

    scramble_11b_bits(bits, cfg.scrambler_seed);
    return bits;
}

void push_barker_symbol(std::vector<ComplexF>& chips, double phase_rad) {
    const ComplexF sym(static_cast<float>(std::cos(phase_rad)),
                       static_cast<float>(std::sin(phase_rad)));
    for (float c : kBarker11) chips.push_back(sym * c);
}

void modulate_11b_cck_data(std::span<const std::uint8_t> data_bits,
                           bool is_11m,
                           double& cur_phase_rad,
                           std::vector<ComplexF>& chips) {
    const std::size_t step = is_11m ? 8 : 4;
    std::size_t sym_idx = 0;
    for (std::size_t idx = 0; idx + step <= data_bits.size(); idx += step, ++sym_idx) {
        double dphi1_rad = map_dqpsk_gray_phase_rad(data_bits[idx], data_bits[idx + 1]);
        if (sym_idx & 1u) dphi1_rad = wrap_pi(dphi1_rad + std::numbers::pi);
        cur_phase_rad = wrap_pi(cur_phase_rad + dphi1_rad);
        double p2_rad = 0.0;
        double p3_rad = 0.0;
        double p4_rad = 0.0;
        if (is_11m) {
            p2_rad = map_cck_qpsk_phase_rad(data_bits[idx + 2], data_bits[idx + 3]);
            p3_rad = map_cck_qpsk_phase_rad(data_bits[idx + 4], data_bits[idx + 5]);
            p4_rad = map_cck_qpsk_phase_rad(data_bits[idx + 6], data_bits[idx + 7]);
        } else {
            p2_rad = data_bits[idx + 2] * std::numbers::pi + 0.5 * std::numbers::pi;
            p4_rad = data_bits[idx + 3] * std::numbers::pi;
        }
        const auto cck = build_cck_chips(cur_phase_rad, p2_rad, p3_rad, p4_rad);
        chips.insert(chips.end(), cck.begin(), cck.end());
    }
}

std::vector<ComplexF> modulate_11b_chips(const Dot11bTxConfig& cfg,
                                         std::span<const std::uint8_t> all_bits,
                                         std::size_t preamble_bits,
                                         std::size_t plcp_total_bits) {
    std::vector<ComplexF> chips;
    chips.reserve(all_bits.size() * 11);
    double cur_phase_rad = 0.0;

    const std::size_t dbpsk_plcp_end = cfg.short_preamble ? preamble_bits : plcp_total_bits;
    for (std::size_t i = 0; i < dbpsk_plcp_end; ++i) {
        if (all_bits[i]) cur_phase_rad = wrap_pi(cur_phase_rad + std::numbers::pi);
        push_barker_symbol(chips, cur_phase_rad);
    }
    if (cfg.short_preamble) {
        for (std::size_t i = preamble_bits; i + 1 < plcp_total_bits; i += 2) {
            cur_phase_rad =
                wrap_pi(cur_phase_rad + map_dqpsk_gray_phase_rad(all_bits[i], all_bits[i + 1]));
            push_barker_symbol(chips, cur_phase_rad);
        }
    }

    const auto data_bits = all_bits.subspan(plcp_total_bits);
    if (cfg.rate_mbps <= 1.5) {
        for (std::uint8_t bit : data_bits) {
            if (bit) cur_phase_rad = wrap_pi(cur_phase_rad + std::numbers::pi);
            push_barker_symbol(chips, cur_phase_rad);
        }
    } else if (cfg.rate_mbps <= 2.5) {
        for (std::size_t i = 0; i + 1 < data_bits.size(); i += 2) {
            cur_phase_rad =
                wrap_pi(cur_phase_rad + map_dqpsk_gray_phase_rad(data_bits[i], data_bits[i + 1]));
            push_barker_symbol(chips, cur_phase_rad);
        }
    } else {
        modulate_11b_cck_data(data_bits, cfg.rate_mbps > 8.0, cur_phase_rad, chips);
    }
    return chips;
}

} // namespace

Result<IdealBasebandWaveform> generate_11b_waveform(const ParameterMap& params) {
    auto cfg_res = parse_11b_tx_config(params);
    if (!cfg_res) return std::unexpected(cfg_res.error());
    const Dot11bTxConfig cfg = *cfg_res;

    std::size_t preamble_bits = 0;
    std::size_t plcp_total_bits = 0;
    const auto all_bits = build_11b_plcp_and_data_bits(cfg, preamble_bits, plcp_total_bits);
    const auto chips = modulate_11b_chips(cfg, all_bits, preamble_bits, plcp_total_bits);

    std::vector<ComplexF> upsampled(chips.size() * cfg.sps, ComplexF{0.0f, 0.0f});
    const float g = std::sqrt(static_cast<float>(cfg.sps));
    for (std::size_t k = 0; k < chips.size(); ++k) {
        upsampled[k * cfg.sps] = chips[k] * g;
    }
    const auto rrc = dsp::build_rrc_taps(cfg.sps, 0.35, 12);
    auto active = dsp::convolve_same_real_fir(upsampled, rrc);

    const auto stats = dsp::compute_power_stats_mw(active);
    if (stats.mean_mw > 1e-12) {
        const auto inv = static_cast<float>(1.0 / std::sqrt(stats.mean_mw));
        for (auto& s : active) s *= inv;
    }
    const auto norm_stats = dsp::compute_power_stats_mw(active);
    const double papr_db =
        10.0 * std::log10(std::max(1.0, norm_stats.peak_mw / std::max(1e-12, norm_stats.mean_mw)));
    const auto idle_samples =
        static_cast<std::size_t>(std::max(0.0, std::round(cfg.idle_us * 1e-6 * cfg.sample_rate_hz)));

    IdealBasebandWaveform wf;
    wf.standard_name = "WIFI_11B";
    wf.description = "IEEE 802.11b " + std::to_string(cfg.rate_mbps) + " Mbps (" +
                     std::to_string(cfg.psdu_bytes) + "B)";
    wf.sample_rate_hz = cfg.sample_rate_hz;
    wf.occupied_bw_hz = 22.0e6;
    wf.papr_db = papr_db;
    wf.num_channels = 1;
    wf.packet_samples = active.size();
    wf.idle_samples = idle_samples;
    wf.samples = std::move(active);
    if (idle_samples > 0) {
        wf.samples.insert(wf.samples.end(), idle_samples, ComplexF{0.0f, 0.0f});
    }
    return wf;
}

} // namespace astrolabe::standards::wifi
