#include "bt_internal.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fir_filter.hpp>
#include <astrolabe/dsp/simd_ops.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace astrolabe::standards::bt_detail {

Result<IdealBasebandWaveform> generate_bt_waveform(const ParameterMap& params) {
    BtMode mode = BtMode::Ble1M;
    if (auto it = params.find("mode"); it != params.end()) {
        auto m = parse_bt_mode(it->second);
        if (!m) return std::unexpected(m.error());
        mode = *m;
    }

    const BtPayloadPattern pat =
        params.contains("payload") ? parse_payload_pattern(params.at("payload"))
                                   : BtPayloadPattern::Prbs9;

    std::size_t payload_bytes = 37;
    if (auto it = params.find("len"); it != params.end()) {
        auto r = parse_size(it->second);
        if (!r) return std::unexpected(r.error());
        payload_bytes = *r;
    }
    const bool is_ble = (mode == BtMode::Ble1M || mode == BtMode::Ble2M ||
                         mode == BtMode::BleCodedS2 || mode == BtMode::BleCodedS8);
    const std::size_t max_payload = is_ble ? 255u : 4096u;
    if (payload_bytes == 0 || payload_bytes > max_payload) {
        return make_error(ErrorCode::InvalidArgument,
                          is_ble ? "BLE payload length must be 1..255 bytes"
                                 : "Bluetooth payload length must be 1..4096 bytes");
    }

    double idle_us = 150.0;
    if (auto it = params.find("idle_us"); it != params.end()) {
        auto r = parse_double(it->second);
        if (!r) return std::unexpected(r.error());
        idle_us = *r;
    }
    if (!std::isfinite(idle_us) || idle_us < 0.0 || idle_us > 100000.0) {
        return make_error(ErrorCode::InvalidArgument, "Bluetooth idle_us must be in [0, 100000]");
    }

    const bool whiten =
        params.contains("whiten") &&
        (params.at("whiten") == "1" || to_upper(params.at("whiten")) == "TRUE");

    const double default_fs = (mode == BtMode::Ble2M) ? 16e6 : 8e6;
    double fs = default_fs;
    if (auto it = params.find("srate"); it != params.end()) {
        auto r = parse_double(it->second);
        if (!r) return std::unexpected(r.error());
        fs = *r;
    }

    const double sym_rate = (mode == BtMode::Ble2M) ? 2e6 : 1e6;
    if (!std::isfinite(fs) || fs < sym_rate * 4.0 || fs > 128e6) {
        return make_error(ErrorCode::InvalidArgument,
                          "Bluetooth waveform sample rate must be in [4x symbol rate, 128 MSps]");
    }
    // Synthesize on an exact integer-SPS grid first, then cubic-resample if fs is fractional
    // (e.g. 15.36 / 30.72 / 61.44 MSps cellular-clocked USRP rates) so symbol timing never drifts.
    const auto sps = std::max<std::size_t>(
        8, static_cast<std::size_t>(std::ceil(fs / sym_rate - 1e-6)));
    const double synth_fs = static_cast<double>(sps) * sym_rate;

    std::vector<ComplexF> active_iq;
    const double occupied_bw = (mode == BtMode::Ble2M) ? 2e6 : 1e6;

    if (mode == BtMode::Ble1M || mode == BtMode::Ble2M ||
        mode == BtMode::BleCodedS2 || mode == BtMode::BleCodedS8) {
        std::vector<std::uint8_t> pdu_bits;
        const std::uint8_t pkt_type =
            (pat == BtPayloadPattern::Prbs9)
                ? 0x00u
                : (pat == BtPayloadPattern::Rep11110000 ? 0x01u : 0x02u);
        append_bits_lsb(pdu_bits, pkt_type, 8);
        append_bits_lsb(pdu_bits, static_cast<std::uint8_t>(payload_bytes & 0xFFu), 8);
        auto pay = generate_payload_bits(pat, payload_bytes);
        pdu_bits.insert(pdu_bits.end(), pay.begin(), pay.end());

        const std::uint32_t crc24 = compute_ble_crc24(pdu_bits);
        for (int b = 23; b >= 0; --b) {
            pdu_bits.push_back(static_cast<std::uint8_t>((crc24 >> b) & 1u));
        }
        if (whiten) {
            apply_bt_whitening(pdu_bits, 19);
        }

        std::vector<std::uint8_t> syms;
        if (mode == BtMode::BleCodedS2 || mode == BtMode::BleCodedS8) {
            syms = encode_ble_coded_symbols(pdu_bits, mode == BtMode::BleCodedS8);
        } else {
            const std::uint32_t access_addr = 0x71764129u;
            const std::uint8_t preamble_byte = (access_addr & 1u) ? 0x55u : 0xAAu;
            append_bits_lsb(syms, preamble_byte, 8);
            if (mode == BtMode::Ble2M) {
                append_bits_lsb(syms, preamble_byte, 8);
            }
            append_bits_lsb(syms, access_addr, 32);
            syms.insert(syms.end(), pdu_bits.begin(), pdu_bits.end());
        }

        active_iq = modulate_gfsk(syms, sym_rate, synth_fs, 0.50, 0.5);
    } else if (mode == BtMode::Br) {
        std::vector<std::uint8_t> bits;
        append_bits_lsb(bits, 0xAu, 4);
        append_bits_lsb(bits, 0x9E8B33C9A55A6B2DuLL, 64);
        append_bits_lsb(bits, 0x5u, 4);
        append_bits_lsb(bits, 0x2AAAAA55555555uLL, 54);

        auto pay = generate_payload_bits(pat, payload_bytes);
        const std::uint16_t crc16 = compute_bt_crc16(pay);
        append_bits_lsb(pay, crc16, 16);
        if (whiten) {
            apply_bt_whitening(pay, 10);
        }
        bits.insert(bits.end(), pay.begin(), pay.end());

        active_iq = modulate_gfsk(bits, 1e6, synth_fs, 0.32, 0.5);
    } else {
        std::vector<std::uint8_t> hdr_bits;
        append_bits_lsb(hdr_bits, 0xAu, 4);
        append_bits_lsb(hdr_bits, 0x9E8B33C9A55A6B2DuLL, 64);
        append_bits_lsb(hdr_bits, 0x5u, 4);
        append_bits_lsb(hdr_bits, 0x2AAAAA55555555uLL, 54);
        auto gfsk_hdr = modulate_gfsk(hdr_bits, 1e6, synth_fs, 0.32, 0.5);

        const std::size_t guard_samples = 5 * sps;
        const auto pay_bits = generate_payload_bits(pat, payload_bytes);
        const std::size_t bits_per_sym = (mode == BtMode::Edr2) ? 2 : 3;

        std::vector<ComplexF> dpsk_syms;
        dpsk_syms.reserve(11 + pay_bits.size() / bits_per_sym + 4);
        double phase = 0.0;
        dpsk_syms.emplace_back(1.0f, 0.0f);

        static constexpr std::array<int, 10> kSyncSteps = {1, -3, 3, -1, 1, 3, -3, -1, 3, -1};
        for (int st : kSyncSteps) {
            phase = wrap_pi(phase + static_cast<double>(st) * 0.25 * std::numbers::pi);
            dpsk_syms.emplace_back(static_cast<float>(std::cos(phase)),
                                   static_cast<float>(std::sin(phase)));
        }

        for (std::size_t i = 0; i < pay_bits.size(); i += bits_per_sym) {
            const std::uint8_t b0 = pay_bits[i];
            const std::uint8_t b1 = (i + 1 < pay_bits.size()) ? pay_bits[i + 1] : 0u;
            const std::uint8_t b2 = (i + 2 < pay_bits.size()) ? pay_bits[i + 2] : 0u;
            const double dphi = (mode == BtMode::Edr2) ? map_edr2_dphase(b0, b1)
                                                       : map_edr3_dphase(b0, b1, b2);
            phase = wrap_pi(phase + dphi);
            dpsk_syms.emplace_back(static_cast<float>(std::cos(phase)),
                                   static_cast<float>(std::sin(phase)));
        }

        for (int t = 0; t < 2; ++t) {
            phase = wrap_pi(phase + 0.25 * std::numbers::pi);
            dpsk_syms.emplace_back(static_cast<float>(std::cos(phase)),
                                   static_cast<float>(std::sin(phase)));
        }

        std::vector<ComplexF> upsampled(dpsk_syms.size() * sps, ComplexF{0.0f, 0.0f});
        const float gain_comp = std::sqrt(static_cast<float>(sps));
        for (std::size_t k = 0; k < dpsk_syms.size(); ++k) {
            upsampled[k * sps] = dpsk_syms[k] * gain_comp;
        }
        const auto rrc_taps = dsp::build_rrc_taps(sps, 0.4, 8);
        auto dpsk_iq = dsp::convolve_same_real_fir(upsampled, rrc_taps);

        const auto dp_stats = dsp::compute_power_stats_mw(dpsk_iq);
        if (dp_stats.mean_mw > 1e-12) {
            const float inv_rms = static_cast<float>(1.0 / std::sqrt(dp_stats.mean_mw));
            for (auto& s : dpsk_iq) s *= inv_rms;
        }

        active_iq.reserve(gfsk_hdr.size() + guard_samples + dpsk_iq.size());
        active_iq.insert(active_iq.end(), gfsk_hdr.begin(), gfsk_hdr.end());
        active_iq.insert(active_iq.end(), guard_samples, ComplexF{0.0f, 0.0f});
        active_iq.insert(active_iq.end(), dpsk_iq.begin(), dpsk_iq.end());
    }

    if (std::abs(fs - synth_fs) > 1.0) {
        active_iq = resample_iq_cubic(active_iq, synth_fs, fs);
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
        static_cast<std::size_t>(std::max(0.0, std::round(idle_us * 1e-6 * fs)));

    IdealBasebandWaveform wf;
    wf.standard_name = "BLUETOOTH";
    wf.description = "BT " + bt_mode_to_string(mode) + " compliant packet (" +
                     std::to_string(payload_bytes) + "B)";
    wf.sample_rate_hz = fs;
    wf.occupied_bw_hz = occupied_bw;
    wf.papr_db = papr_db;
    wf.num_channels = 1;
    wf.packet_samples = active_iq.size();
    wf.idle_samples = idle_samples;
    wf.samples = std::move(active_iq);
    if (idle_samples > 0) {
        wf.samples.insert(wf.samples.end(), idle_samples, ComplexF{0.0f, 0.0f});
    }
    return wf;
}

} // namespace astrolabe::standards::bt_detail
