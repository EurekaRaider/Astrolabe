#include "bt_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fir_filter.hpp>
#include <astrolabe/dsp/simd_ops.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

namespace astrolabe::standards::bt_detail {

namespace {

struct BtTxParams {
    BtMode mode{BtMode::Ble1M};
    BtPayloadPattern pat{BtPayloadPattern::Prbs9};
    std::size_t payload_bytes{37};
    double idle_us{150.0};
    double fs_hz{8.0e6};
    double sym_rate_hz{1.0e6};
    bool whiten{false};
};

[[nodiscard]] bool is_ble_mode(BtMode mode) noexcept {
    return mode == BtMode::Ble1M || mode == BtMode::Ble2M ||
           mode == BtMode::BleCodedS2 || mode == BtMode::BleCodedS8;
}

// Bluetooth Core v5.4 Vol 2 Part B Table 6.2 & Vol 6 Part B §2.4 payload byte ceilings.
[[nodiscard]] std::size_t max_bt_payload_bytes(BtMode mode) noexcept {
    switch (mode) {
    case BtMode::Br: return 339u;
    case BtMode::Edr2: return 679u;
    case BtMode::Edr3: return 1021u;
    case BtMode::Ble1M:
    case BtMode::Ble2M:
    case BtMode::BleCodedS2:
    case BtMode::BleCodedS8:
        return 255u;
    }
    return 255u;
}

// Bluetooth Core v5.4 Vol 2 Part B Table 6.2/6.3 ACL packet type codes (DH1/3/5, 2-DH1/3/5, 3-DH1/3/5).
[[nodiscard]] std::uint8_t classic_packet_type_code(BtMode mode,
                                                    std::size_t payload_bytes) noexcept {
    if (mode == BtMode::Br) {
        return (payload_bytes <= 27u) ? 0x04u : (payload_bytes <= 183u ? 0x0Bu : 0x0Fu);
    }
    if (mode == BtMode::Edr2) {
        return (payload_bytes <= 54u) ? 0x04u : (payload_bytes <= 367u ? 0x0Au : 0x0Eu);
    }
    return (payload_bytes <= 83u) ? 0x08u : (payload_bytes <= 552u ? 0x0Bu : 0x0Fu);
}

[[nodiscard]] Result<BtTxParams> parse_bt_tx_params(const ParameterMap& params) {
    BtTxParams p;
    if (auto it = params.find("mode"); it != params.end()) {
        auto m = parse_bt_mode(it->second);
        if (!m) return std::unexpected(m.error());
        p.mode = *m;
    }
    if (auto it = params.find("payload"); it != params.end()) {
        auto pat = parse_payload_pattern(it->second);
        if (!pat) return std::unexpected(pat.error());
        p.pat = *pat;
    }
    if (auto it = params.find("len"); it != params.end()) {
        auto r = parse_size(it->second);
        if (!r) return std::unexpected(r.error());
        p.payload_bytes = *r;
    }
    const std::size_t max_bytes = max_bt_payload_bytes(p.mode);
    if (p.payload_bytes == 0 || p.payload_bytes > max_bytes) {
        return make_error(ErrorCode::InvalidArgument,
                          "Bluetooth " + bt_mode_to_string(p.mode) + " payload length must be 1.." +
                              std::to_string(max_bytes) + " bytes");
    }
    if (auto it = params.find("idle_us"); it != params.end()) {
        auto r = parse_double(it->second);
        if (!r) return std::unexpected(r.error());
        p.idle_us = *r;
    }
    if (!std::isfinite(p.idle_us) || p.idle_us < 0.0 || p.idle_us > 100000.0) {
        return make_error(ErrorCode::InvalidArgument, "Bluetooth idle_us must be in [0, 100000]");
    }
    if (auto it = params.find("whiten"); it != params.end()) {
        const std::string w = to_upper(trim_view(it->second));
        if (w == "1" || w == "TRUE" || w == "ON") {
            p.whiten = true;
        } else if (w == "0" || w == "FALSE" || w == "OFF" || w.empty()) {
            p.whiten = false;
        } else {
            return make_error(ErrorCode::InvalidArgument,
                              "Bluetooth whiten must be 0/1, OFF/ON, or FALSE/TRUE");
        }
    }
    p.sym_rate_hz = (p.mode == BtMode::Ble2M) ? 2.0e6 : 1.0e6;
    p.fs_hz = (p.mode == BtMode::Ble2M) ? 16.0e6 : 8.0e6;
    if (auto it = params.find("srate"); it != params.end()) {
        auto r = parse_double(it->second);
        if (!r) return std::unexpected(r.error());
        p.fs_hz = *r;
    }
    if (!std::isfinite(p.fs_hz) || p.fs_hz < p.sym_rate_hz * 4.0 || p.fs_hz > 128.0e6) {
        return make_error(ErrorCode::InvalidArgument,
                          "Bluetooth waveform sample rate must be in [4x symbol rate, 128 MSps]");
    }
    return p;
}

[[nodiscard]] std::vector<std::uint8_t> build_classic_access_and_header_bits(
    std::uint8_t pkt_type_code,
    bool whiten,
    std::uint8_t& whiten_lfsr) {
    // Bluetooth Core v5.4 Vol 2 Part B §6.3-6.4 & §7.1-7.3:
    // 72-bit GIAC Access Code (4-bit preamble + 64-bit sync word + 4-bit trailer)
    // + 54-bit 1/3-FEC Packet Header (10-bit header + 8-bit HEC, whitened before 1/3 repetition).
    std::vector<std::uint8_t> hdr_bits;
    hdr_bits.reserve(126);
    append_bits_lsb(hdr_bits, 0xAu, 4);
    append_bits_lsb(hdr_bits, kGiacSyncWord, 64);
    append_bits_lsb(hdr_bits, 0x5u, 4);

    std::vector<std::uint8_t> raw_hdr18;
    raw_hdr18.reserve(18);
    const std::uint16_t hdr10 = static_cast<std::uint16_t>(
        0x001u | ((pkt_type_code & 0x0Fu) << 3u) | (1u << 7u) | (1u << 8u) | (1u << 9u));
    append_bits_lsb(raw_hdr18, hdr10, 10);
    const std::uint8_t hec8 = compute_bt_hec8(raw_hdr18);
    append_bits_lsb(raw_hdr18, hec8, 8);
    if (whiten) step_bt_whitening(raw_hdr18, whiten_lfsr);
    for (std::uint8_t b : raw_hdr18) {
        hdr_bits.insert(hdr_bits.end(), {b, b, b});
    }
    return hdr_bits;
}

[[nodiscard]] std::vector<ComplexF> synthesize_ble_burst(const BtTxParams& p, double synth_fs_hz) {
    std::vector<std::uint8_t> pdu_bits;
    const std::uint8_t pkt_type =
        (p.pat == BtPayloadPattern::Prbs9)
            ? 0x00u
            : (p.pat == BtPayloadPattern::Rep11110000 ? 0x01u : 0x02u);
    append_bits_lsb(pdu_bits, pkt_type, 8);
    append_bits_lsb(pdu_bits, static_cast<std::uint8_t>(p.payload_bytes & 0xFFu), 8);
    auto pay = generate_payload_bits(p.pat, p.payload_bytes);
    pdu_bits.insert(pdu_bits.end(), pay.begin(), pay.end());
    append_bits_msb(pdu_bits, compute_ble_crc24(pdu_bits), 24);
    if (p.whiten) apply_bt_whitening(pdu_bits, 19);

    std::vector<std::uint8_t> syms;
    if (p.mode == BtMode::BleCodedS2 || p.mode == BtMode::BleCodedS8) {
        syms = encode_ble_coded_symbols(pdu_bits, p.mode == BtMode::BleCodedS8);
    } else {
        constexpr std::uint32_t kAccessAddr = 0x71764129u;
        const std::uint8_t preamble_byte = (kAccessAddr & 1u) ? 0x55u : 0xAAu;
        append_bits_lsb(syms, preamble_byte, 8);
        if (p.mode == BtMode::Ble2M) append_bits_lsb(syms, preamble_byte, 8);
        append_bits_lsb(syms, kAccessAddr, 32);
        syms.insert(syms.end(), pdu_bits.begin(), pdu_bits.end());
    }
    return modulate_gfsk(syms, p.sym_rate_hz, synth_fs_hz, 0.50, 0.5);
}

[[nodiscard]] std::vector<ComplexF> synthesize_br_burst(const BtTxParams& p, double synth_fs_hz) {
    std::uint8_t whiten_lfsr = init_bt_whitening_lfsr(10);
    const std::uint8_t pkt_type = classic_packet_type_code(BtMode::Br, p.payload_bytes);
    auto bits = build_classic_access_and_header_bits(pkt_type, p.whiten, whiten_lfsr);

    // Classic BR ACL Payload Header (1 byte for DH1, 2 bytes for DH3/DH5) + Payload + CRC-16.
    std::vector<std::uint8_t> body;
    if (p.payload_bytes <= 27) {
        const auto ph1 = static_cast<std::uint8_t>(0x06u | ((p.payload_bytes & 0x1Fu) << 3u));
        append_bits_lsb(body, ph1, 8);
    } else {
        const auto ph2 = static_cast<std::uint16_t>(0x0006u | ((p.payload_bytes & 0x3FFu) << 3u));
        append_bits_lsb(body, ph2, 16);
    }
    auto pay = generate_payload_bits(p.pat, p.payload_bytes);
    body.insert(body.end(), pay.begin(), pay.end());
    append_bits_msb(body, compute_bt_crc16(body), 16);
    if (p.whiten) step_bt_whitening(body, whiten_lfsr);
    bits.insert(bits.end(), body.begin(), body.end());
    return modulate_gfsk(bits, 1.0e6, synth_fs_hz, 0.32, 0.5);
}

[[nodiscard]] std::vector<ComplexF> build_edr_dpsk_symbols(const BtTxParams& p,
                                                           std::uint8_t& whiten_lfsr) {
    // Bluetooth Core Vol 2 Part B §6.6.2.2: 2-byte payload header + payload + CRC-16.
    std::vector<std::uint8_t> dpsk_bits;
    dpsk_bits.reserve((p.payload_bytes + 4) * 8);
    const std::uint16_t pay_hdr =
        static_cast<std::uint16_t>(0x0006u | ((p.payload_bytes & 0x3FFu) << 3u));
    append_bits_lsb(dpsk_bits, pay_hdr, 16);
    auto pay = generate_payload_bits(p.pat, p.payload_bytes);
    dpsk_bits.insert(dpsk_bits.end(), pay.begin(), pay.end());
    append_bits_msb(dpsk_bits, compute_bt_crc16(dpsk_bits), 16);
    if (p.whiten) step_bt_whitening(dpsk_bits, whiten_lfsr);

    const std::size_t bits_per_sym = (p.mode == BtMode::Edr2) ? 2 : 3;
    std::vector<ComplexF> syms;
    syms.reserve(11 + (dpsk_bits.size() + bits_per_sym - 1) / bits_per_sym + 2);
    double phase_rad = 0.0;
    syms.emplace_back(1.0f, 0.0f);
    for (int st : kEdrSyncSteps) {
        phase_rad = wrap_pi(phase_rad + static_cast<double>(st) * 0.25 * std::numbers::pi);
        syms.emplace_back(static_cast<float>(std::cos(phase_rad)),
                          static_cast<float>(std::sin(phase_rad)));
    }
    for (std::size_t i = 0; i < dpsk_bits.size(); i += bits_per_sym) {
        const std::uint8_t b0 = dpsk_bits[i];
        const std::uint8_t b1 = (i + 1 < dpsk_bits.size()) ? dpsk_bits[i + 1] : 0u;
        const std::uint8_t b2 = (i + 2 < dpsk_bits.size()) ? dpsk_bits[i + 2] : 0u;
        const double dphi_rad = (p.mode == BtMode::Edr2) ? map_edr2_dphase_rad(b0, b1)
                                                         : map_edr3_dphase_rad(b0, b1, b2);
        phase_rad = wrap_pi(phase_rad + dphi_rad);
        syms.emplace_back(static_cast<float>(std::cos(phase_rad)),
                          static_cast<float>(std::sin(phase_rad)));
    }
    // Bluetooth Core v5.4 Vol 2 Part B §6.6.3: two all-zero trailer symbols ('00' -> +pi/4 for
    // pi/4-DQPSK; '000' -> 0 rad for 8DPSK).
    const double trailer_dphi_rad =
        (p.mode == BtMode::Edr2) ? map_edr2_dphase_rad(0, 0) : map_edr3_dphase_rad(0, 0, 0);
    for (int t = 0; t < 2; ++t) {
        phase_rad = wrap_pi(phase_rad + trailer_dphi_rad);
        syms.emplace_back(static_cast<float>(std::cos(phase_rad)),
                          static_cast<float>(std::sin(phase_rad)));
    }
    return syms;
}

[[nodiscard]] std::vector<ComplexF> synthesize_edr_burst(const BtTxParams& p,
                                                         std::size_t sps,
                                                         double synth_fs_hz) {
    std::uint8_t whiten_lfsr = init_bt_whitening_lfsr(10);
    const std::uint8_t pkt_type = classic_packet_type_code(p.mode, p.payload_bytes);
    auto gfsk_hdr = modulate_gfsk(
        build_classic_access_and_header_bits(pkt_type, p.whiten, whiten_lfsr), 1.0e6, synth_fs_hz,
        0.32, 0.5);
    const auto dpsk_syms = build_edr_dpsk_symbols(p, whiten_lfsr);
    std::vector<ComplexF> upsampled(dpsk_syms.size() * sps, ComplexF{0.0f, 0.0f});
    const float gain_comp = std::sqrt(static_cast<float>(sps));
    for (std::size_t k = 0; k < dpsk_syms.size(); ++k) upsampled[k * sps] = dpsk_syms[k] * gain_comp;
    auto dpsk_iq = dsp::convolve_same_real_fir(upsampled, dsp::build_rrc_taps(sps, 0.4, 8));

    const auto dp_stats = dsp::compute_power_stats_mw(dpsk_iq);
    if (dp_stats.mean_mw > 1e-12) {
        const float inv_rms = static_cast<float>(1.0 / std::sqrt(dp_stats.mean_mw));
        for (auto& s : dpsk_iq) s *= inv_rms;
    }

    const std::size_t guard_samples = 5 * sps;
    std::vector<ComplexF> out;
    out.reserve(gfsk_hdr.size() + guard_samples + dpsk_iq.size());
    out.insert(out.end(), gfsk_hdr.begin(), gfsk_hdr.end());
    out.insert(out.end(), guard_samples, ComplexF{0.0f, 0.0f});
    out.insert(out.end(), dpsk_iq.begin(), dpsk_iq.end());
    return out;
}

} // namespace

Result<IdealBasebandWaveform> generate_bt_waveform(const ParameterMap& params) {
    auto p = parse_bt_tx_params(params);
    if (!p) return std::unexpected(p.error());

    // Synthesize on an exact integer-SPS grid first, then cubic-resample if fs is fractional.
    const auto sps = std::max<std::size_t>(
        8, static_cast<std::size_t>(std::ceil(p->fs_hz / p->sym_rate_hz - 1e-6)));
    const double synth_fs_hz = static_cast<double>(sps) * p->sym_rate_hz;

    std::vector<ComplexF> active_iq =
        is_ble_mode(p->mode)
            ? synthesize_ble_burst(*p, synth_fs_hz)
            : (p->mode == BtMode::Br ? synthesize_br_burst(*p, synth_fs_hz)
                                     : synthesize_edr_burst(*p, sps, synth_fs_hz));
    if (std::abs(p->fs_hz - synth_fs_hz) > 1.0) {
        active_iq = resample_iq_cubic(active_iq, synth_fs_hz, p->fs_hz);
    }

    const auto act_stats = dsp::compute_power_stats_mw(active_iq);
    if (act_stats.mean_mw > 1e-12) {
        const float inv_rms = static_cast<float>(1.0 / std::sqrt(act_stats.mean_mw));
        for (auto& s : active_iq) s *= inv_rms;
    }
    const auto norm_stats = dsp::compute_power_stats_mw(active_iq);
    const double papr_db =
        10.0 * std::log10(std::max(1.0, norm_stats.peak_mw / std::max(1e-12, norm_stats.mean_mw)));
    const auto idle_samples =
        static_cast<std::size_t>(std::max(0.0, std::round(p->idle_us * 1e-6 * p->fs_hz)));

    IdealBasebandWaveform wf;
    wf.standard_name = "BLUETOOTH";
    wf.description = "BT " + bt_mode_to_string(p->mode) + " compliant packet (" +
                     std::to_string(p->payload_bytes) + "B)";
    wf.sample_rate_hz = p->fs_hz;
    wf.occupied_bw_hz = (p->mode == BtMode::Ble2M) ? 2.0e6 : 1.0e6;
    wf.papr_db = papr_db;
    wf.num_channels = 1;
    wf.packet_samples = active_iq.size();
    wf.idle_samples = idle_samples;
    wf.samples = std::move(active_iq);
    if (idle_samples > 0) wf.samples.insert(wf.samples.end(), idle_samples, ComplexF{0.0f, 0.0f});
    return wf;
}

} // namespace astrolabe::standards::bt_detail
