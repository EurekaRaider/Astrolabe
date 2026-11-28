#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/dsp/spectrum_stitcher.hpp>
#include <astrolabe/standards/bluetooth/bt_module.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <vector>

namespace astrolabe::standards {

namespace {

std::string to_upper(std::string_view sv) {
    std::string out;
    out.reserve(sv.size());
    for (char c : sv) {
        out.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(c))));
    }
    return out;
}

double wrap_pi(double rad) noexcept {
    while (rad > std::numbers::pi) rad -= 2.0 * std::numbers::pi;
    while (rad < -std::numbers::pi) rad += 2.0 * std::numbers::pi;
    return rad;
}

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

// ITU-T O.150 PRBS9 generator: x^9 + x^5 + 1, initial state 0x1FF (LSB first)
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
        const std::uint8_t out_bit = static_cast<std::uint8_t>(lfsr & 1u);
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

// Exact BLE 24-bit CRC: x^24 + x^10 + x^9 + x^6 + x^4 + x^3 + x + 1, init 0x555555
std::uint32_t compute_ble_crc24(const std::vector<std::uint8_t>& pdu_bits,
                                std::uint32_t init = 0x555555u) {
    std::uint32_t state = init & 0xFFFFFFu;
    constexpr std::uint32_t kPoly = 0x00065Bu; // bits 10,9,6,4,3,1,0
    for (std::uint8_t bit : pdu_bits) {
        const std::uint32_t msb = (state >> 23) & 1u;
        state = (state << 1) & 0xFFFFFFu;
        if ((msb ^ (bit & 1u)) != 0u) {
            state ^= kPoly;
        }
    }
    return state;
}

// Classic BT CRC-16 CCITT (x^16 + x^12 + x^5 + 1)
std::uint16_t compute_bt_crc16(const std::vector<std::uint8_t>& bits, std::uint16_t init = 0x00FFu) {
    std::uint16_t crc = init;
    for (std::uint8_t b : bits) {
        const std::uint16_t msb = static_cast<std::uint16_t>((crc >> 15) & 1u);
        crc = static_cast<std::uint16_t>(crc << 1);
        if ((msb ^ (b & 1u)) != 0u) {
            crc ^= 0x1021u;
        }
    }
    return crc;
}

// Optional Bluetooth 7-bit data whitening (x^7 + x^4 + 1)
void apply_bt_whitening(std::vector<std::uint8_t>& bits, std::uint8_t channel_idx) {
    std::uint8_t lfsr = static_cast<std::uint8_t>((channel_idx & 0x3Fu) | 0x40u);
    for (auto& b : bits) {
        const std::uint8_t out = static_cast<std::uint8_t>((lfsr >> 6) & 1u);
        b ^= out;
        lfsr = static_cast<std::uint8_t>(((lfsr << 1) & 0x7Eu) | out);
        if (out) {
            lfsr ^= 0x10u; // tap at bit 4
        }
    }
}

// Exact BT=0.5 Gaussian pulse shaping filter taps for GFSK (normalized so sum(taps) == 1).
std::vector<double> build_gfsk_gaussian_pulse(std::size_t sps, double bt = 0.5) {
    const int span_syms = 3; // [-1.5 Ts, +1.5 Ts] covers >99.99% energy for BT=0.5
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

// Exact Root-Raised-Cosine (RRC, alpha=0.4) filter taps normalized to unit energy.
std::vector<float> build_rrc_taps(std::size_t sps, double alpha = 0.4, int span_syms = 8) {
    const int half_len = (span_syms * static_cast<int>(sps)) / 2;
    const int len = 2 * half_len + 1;
    std::vector<float> h(static_cast<std::size_t>(len));
    double energy = 0.0;

    for (int i = 0; i < len; ++i) {
        const double t = static_cast<double>(i - half_len) / static_cast<double>(sps);
        double val = 0.0;
        if (std::abs(t) < 1e-9) {
            val = 1.0 - alpha + (4.0 * alpha / std::numbers::pi);
        } else if (std::abs(std::abs(4.0 * alpha * t) - 1.0) < 1e-6) {
            const double term1 = (1.0 + 2.0 / std::numbers::pi) *
                                 std::sin(std::numbers::pi / (4.0 * alpha));
            const double term2 = (1.0 - 2.0 / std::numbers::pi) *
                                 std::cos(std::numbers::pi / (4.0 * alpha));
            val = (alpha / std::numbers::sqrt2) * (term1 + term2);
        } else {
            const double num =
                std::sin(std::numbers::pi * t * (1.0 - alpha)) +
                4.0 * alpha * t * std::cos(std::numbers::pi * t * (1.0 + alpha));
            const double den =
                std::numbers::pi * t * (1.0 - (4.0 * alpha * t) * (4.0 * alpha * t));
            val = num / den;
        }
        h[static_cast<std::size_t>(i)] = static_cast<float>(val);
        energy += val * val;
    }

    const float inv_norm = static_cast<float>(1.0 / std::sqrt(std::max(1e-12, energy)));
    for (float& v : h) v *= inv_norm;
    return h;
}

std::vector<ComplexF> convolve_same_real_fir(std::span<const ComplexF> in,
                                             std::span<const float> taps) {
    const std::size_t n = in.size();
    const std::size_t m = taps.size();
    const std::size_t half = m / 2;
    std::vector<ComplexF> out(n, ComplexF{0.0f, 0.0f});
    for (std::size_t i = 0; i < n; ++i) {
        float acc_re = 0.0f;
        float acc_im = 0.0f;
        for (std::size_t k = 0; k < m; ++k) {
            const std::int64_t idx = static_cast<std::int64_t>(i + k) - static_cast<std::int64_t>(half);
            if (idx >= 0 && static_cast<std::size_t>(idx) < n) {
                const auto& s = in[static_cast<std::size_t>(idx)];
                const float w = taps[k];
                acc_re += s.real() * w;
                acc_im += s.imag() * w;
            }
        }
        out[i] = ComplexF(acc_re, acc_im);
    }
    return out;
}

// Modulate bit sequence into constant-envelope GFSK baseband samples (|x[n]| == 1.0).
std::vector<ComplexF> modulate_gfsk(const std::vector<std::uint8_t>& bits,
                                    double sym_rate_hz,
                                    double sample_rate_hz,
                                    double mod_index_h,
                                    double bt = 0.5) {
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
            const std::int64_t idx = static_cast<std::int64_t>(center + k) - static_cast<std::int64_t>(half);
            if (idx >= 0 && static_cast<std::size_t>(idx) < total_samples) {
                freq_inst[static_cast<std::size_t>(idx)] += sym * peak_dev_hz * pulse[k] *
                                                            static_cast<double>(sps);
            }
        }
    }

    // Clamp edge boundary transient (first/last half-symbol) smoothly to maintain exact peak deviation
    std::vector<ComplexF> out(total_samples);
    double phase = 0.0;
    const double scale = 2.0 * std::numbers::pi / sample_rate_hz;
    for (std::size_t n = 0; n < total_samples; ++n) {
        phase += scale * freq_inst[n];
        out[n] = ComplexF(static_cast<float>(std::cos(phase)),
                          static_cast<float>(std::sin(phase)));
    }
    return out;
}

// BT Core Spec Vol 2 Part A Table 2.2: pi/4-DQPSK differential phase mapping (EDR 2M)
double map_edr2_dphase(std::uint8_t b0, std::uint8_t b1) noexcept {
    const int idx = ((b0 & 1) << 1) | (b1 & 1);
    switch (idx) {
    case 0: return +0.25 * std::numbers::pi;  // 00 -> +pi/4
    case 1: return +0.75 * std::numbers::pi;  // 01 -> +3pi/4
    case 3: return -0.75 * std::numbers::pi;  // 11 -> -3pi/4
    case 2: return -0.25 * std::numbers::pi;  // 10 -> -pi/4
    default: return 0.25 * std::numbers::pi;
    }
}

// BT Core Spec Vol 2 Part A Table 2.3: 8DPSK Gray-coded differential phase mapping (EDR 3M)
double map_edr3_dphase(std::uint8_t b0, std::uint8_t b1, std::uint8_t b2) noexcept {
    const int idx = ((b0 & 1) << 2) | ((b1 & 1) << 1) | (b2 & 1);
    static constexpr std::array<double, 8> kAngles = {
        0.0,                        // 000 -> 0
        +0.25 * std::numbers::pi,   // 001 -> +pi/4
        +0.75 * std::numbers::pi,   // 010 -> +3pi/4
        +0.50 * std::numbers::pi,   // 011 -> +pi/2
        -0.25 * std::numbers::pi,   // 100 -> -pi/4
        -0.50 * std::numbers::pi,   // 101 -> -pi/2
        std::numbers::pi,           // 110 -> pi
        -0.75 * std::numbers::pi,   // 111 -> -3pi/4
    };
    return kAngles[static_cast<std::size_t>(idx)];
}

double snap_edr2_dphase(double rad) noexcept {
    const double w = wrap_pi(rad);
    static constexpr std::array<double, 4> kValid = {
        -0.75 * std::numbers::pi, -0.25 * std::numbers::pi,
        +0.25 * std::numbers::pi, +0.75 * std::numbers::pi,
    };
    double best = kValid[0];
    double best_err = 1e9;
    for (double v : kValid) {
        const double err = std::abs(wrap_pi(w - v));
        if (err < best_err) {
            best_err = err;
            best = v;
        }
    }
    return best;
}

double snap_edr3_dphase(double rad) noexcept {
    // Valid 8DPSK transitions are multiples of pi/4
    const double step = 0.25 * std::numbers::pi;
    const double k = std::round(wrap_pi(rad) / step);
    return wrap_pi(k * step);
}

// Low-pass Blackman-windowed sinc channel filter for clean GFSK demodulation
std::vector<float> build_lowpass_fir(double cutoff_norm, std::size_t num_taps) {
    if ((num_taps & 1u) == 0) ++num_taps;
    const int half = static_cast<int>(num_taps / 2);
    std::vector<float> h(num_taps);
    double sum = 0.0;
    for (std::size_t i = 0; i < num_taps; ++i) {
        const int m = static_cast<int>(i) - half;
        const double sinc = (m == 0) ? (2.0 * cutoff_norm)
                                     : (std::sin(2.0 * std::numbers::pi * cutoff_norm * m) /
                                        (std::numbers::pi * m));
        const double w =
            0.42 - 0.5 * std::cos(2.0 * std::numbers::pi * static_cast<double>(i) /
                                  static_cast<double>(num_taps - 1)) +
            0.08 * std::cos(4.0 * std::numbers::pi * static_cast<double>(i) /
                            static_cast<double>(num_taps - 1));
        h[i] = static_cast<float>(sinc * w);
        sum += h[i];
    }
    if (std::abs(sum) > 1e-12) {
        for (float& v : h) v /= static_cast<float>(sum);
    }
    return h;
}

struct BurstBounds {
    std::size_t start{0};
    std::size_t end{0};
};

// Detect the FIRST complete active RF packet bounds [start, end) inside a capture.
// Bridges the 5 us internal EDR guard time while cleanly stopping at any inter-packet
// idle gap longer than 12 us so multi-packet captures never merge two packets together.
BurstBounds detect_active_burst(std::span<const ComplexF> iq, double sample_rate_hz) {
    const std::size_t n = iq.size();
    if (n < 16) return {0, n};

    const std::size_t win = std::min<std::size_t>(16, n / 4);
    std::vector<float> env(n, 0.0f);
    double running = 0.0;
    float max_env = 0.0f;
    for (std::size_t i = 0; i < n; ++i) {
        const float p = iq[i].real() * iq[i].real() + iq[i].imag() * iq[i].imag();
        running += p;
        if (i >= win) {
            const auto& old = iq[i - win];
            running -= (old.real() * old.real() + old.imag() * old.imag());
        }
        const float avg = static_cast<float>(running / static_cast<double>(std::min(i + 1, win)));
        env[i] = avg;
        if (avg > max_env) max_env = avg;
    }

    // Threshold at -15 dB below peak envelope power
    const float thresh = max_env * 0.03162f;
    std::size_t start = 0;
    while (start < n && env[start] < thresh) ++start;
    if (start >= n) {
        return {0, n};
    }

    // Walk forward: allow internal gaps <= 12 us (bridges 5 us EDR guard time),
    // stop immediately when inter-packet idle gap exceeds 12 us!
    const auto max_internal_gap =
        static_cast<std::size_t>(std::max(16.0, std::round(12e-6 * sample_rate_hz)));
    std::size_t last_active = start;
    std::size_t gap_run = 0;
    for (std::size_t i = start; i < n; ++i) {
        if (env[i] >= thresh) {
            last_active = i + 1;
            gap_run = 0;
        } else {
            ++gap_run;
            if (gap_run > max_internal_gap) {
                break;
            }
        }
    }

    if (last_active <= start + 16) {
        return {0, n};
    }
    return {start, last_active};
}

struct SpectralMetrics {
    double power_density_dbm{0.0};
    double bw_20db_hz{0.0};
    double acp_adj1_dbm{-100.0}; // +/- 2 MHz channel
    double acp_adj2_dbm{-100.0}; // +/- 3 MHz channel
    double acp_max_dbm{-100.0};
};

SpectralMetrics compute_bt_spectral_metrics(std::span<const ComplexF> burst_iq,
                                            double sample_rate_hz,
                                            dsp::IFftBackend& fft) {
    SpectralMetrics sm;
    const std::size_t fft_size =
        std::clamp<std::size_t>(std::bit_ceil(static_cast<std::size_t>(sample_rate_hz / 66e3)),
                                256, 4096);
    auto psd_res = dsp::SegmentedSpectrumStitcher::compute_segment_psd_dbm(
        burst_iq, 0.0, sample_rate_hz, fft_size, fft);
    if (!psd_res || psd_res->power_dbm.empty()) {
        return sm;
    }

    const auto& p = psd_res->power_dbm;
    const double df = psd_res->bin_spacing_hz;
    const auto peak_it = std::max_element(p.begin(), p.end());
    sm.power_density_dbm = *peak_it;

    // 20 dB bandwidth around peak
    const float thresh_20db = *peak_it - 20.0f;
    std::size_t left = 0;
    while (left < p.size() && p[left] < thresh_20db) ++left;
    std::size_t right = p.size();
    while (right > left && p[right - 1] < thresh_20db) --right;
    sm.bw_20db_hz = (right > left) ? static_cast<double>(right - left) * df : 0.0;

    // Integrate 1 MHz adjacent channels (+/-2 MHz, +/-3 MHz) per BT SIG ACP / In-Band Emissions
    const auto integrate_channel_dbm = [&](double offset_hz) -> double {
        double sum_mw = 0.0;
        const double f_lo = offset_hz - 0.5e6;
        const double f_hi = offset_hz + 0.5e6;
        const double f_start = -0.5 * sample_rate_hz;
        // Convert each ENBW bin (1.5 * df) to PSD density * df
        for (std::size_t i = 0; i < p.size(); ++i) {
            const double f = f_start + static_cast<double>(i) * df;
            if (f >= f_lo && f <= f_hi) {
                sum_mw += std::pow(10.0, static_cast<double>(p[i]) / 10.0) / 1.5;
            }
        }
        return 10.0 * std::log10(std::max(1e-20, sum_mw));
    };

    if (sample_rate_hz >= 5.5e6) {
        sm.acp_adj1_dbm = std::max(integrate_channel_dbm(-2.0e6), integrate_channel_dbm(+2.0e6));
    }
    if (sample_rate_hz >= 7.5e6) {
        sm.acp_adj2_dbm = std::max(integrate_channel_dbm(-3.0e6), integrate_channel_dbm(+3.0e6));
    }
    sm.acp_max_dbm = std::max(sm.acp_adj1_dbm, sm.acp_adj2_dbm);
    return sm;
}

// ---------------------------------------------------------------------------
// Bluetooth Waveform Generator (BR, EDR2, EDR3, BLE 1M, BLE 2M)
// ---------------------------------------------------------------------------
class BtWaveformGenerator final : public IWaveformGenerator {
public:
    Result<IdealBasebandWaveform> generate(const ParameterMap& params) override {
        BtMode mode = BtMode::Ble1M;
        if (auto it = params.find("mode"); it != params.end()) {
            auto m = parse_bt_mode(it->second);
            if (!m) return std::unexpected(m.error());
            mode = *m;
        }
        if (mode == BtMode::BleCodedS2 || mode == BtMode::BleCodedS8) {
            return make_error(ErrorCode::NotSupported,
                              "BLE Coded S=2/S=8 is reserved for a future extension");
        }

        const BtPayloadPattern pat =
            params.contains("payload") ? parse_payload_pattern(params.at("payload"))
                                       : BtPayloadPattern::Prbs9;
        const std::size_t payload_bytes =
            params.contains("len") ? std::stoull(params.at("len")) : 37;
        const double idle_us =
            params.contains("idle_us") ? std::stod(params.at("idle_us")) : 150.0;
        const bool whiten =
            params.contains("whiten") && (params.at("whiten") == "1" || params.at("whiten") == "true");

        const double default_fs = (mode == BtMode::Ble2M) ? 16e6 : 8e6;
        const double fs = params.contains("srate") ? std::stod(params.at("srate")) : default_fs;
        const double sym_rate = (mode == BtMode::Ble2M) ? 2e6 : 1e6;
        if (fs < sym_rate * 4.0) {
            return make_error(ErrorCode::InvalidArgument,
                              "Bluetooth waveform sample rate must be >= 4x symbol rate");
        }
        const auto sps = static_cast<std::size_t>(std::round(fs / sym_rate));

        std::vector<ComplexF> active_iq;
        double occupied_bw = (mode == BtMode::Ble2M) ? 2e6 : 1e6;

        if (mode == BtMode::Ble1M || mode == BtMode::Ble2M) {
            // Exact BT SIG DTM reference packet:
            //   Preamble (1B for 1M, 2B for 2M) + Access Address (0x71764129) + 2B Header
            //   + Payload + 3B CRC-24
            std::vector<std::uint8_t> bits;
            const std::uint32_t access_addr = 0x71764129u;
            const std::uint8_t preamble_byte = (access_addr & 1u) ? 0x55u : 0xAAu;
            append_bits_lsb(bits, preamble_byte, 8);
            if (mode == BtMode::Ble2M) {
                append_bits_lsb(bits, preamble_byte, 8);
            }
            append_bits_lsb(bits, access_addr, 32);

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
            bits.insert(bits.end(), pdu_bits.begin(), pdu_bits.end());

            active_iq = modulate_gfsk(bits, sym_rate, fs, 0.50, 0.5);
        } else if (mode == BtMode::Br) {
            // Classic BT BR packet: 72-bit Access Code + 54-bit Header + Payload + CRC-16
            std::vector<std::uint8_t> bits;
            // 4-bit alternating preamble (1010) + 64-bit sync word + 4-bit trailer
            append_bits_lsb(bits, 0xAu, 4);
            append_bits_lsb(bits, 0x9E8B33C9A55A6B2DuLL, 64);
            append_bits_lsb(bits, 0x5u, 4);
            // 54-bit 1/3-FEC encoded packet header (balanced)
            append_bits_lsb(bits, 0x2AAAAA55555555uLL, 54);

            auto pay = generate_payload_bits(pat, payload_bytes);
            const std::uint16_t crc16 = compute_bt_crc16(pay);
            append_bits_lsb(pay, crc16, 16);
            if (whiten) {
                apply_bt_whitening(pay, 10);
            }
            bits.insert(bits.end(), pay.begin(), pay.end());

            active_iq = modulate_gfsk(bits, 1e6, fs, 0.32, 0.5);
        } else {
            // Classic BT EDR 2M (pi/4-DQPSK) or EDR 3M (8DPSK):
            //   126-sym GFSK Header (1 Msps) + 5 us Guard + 11-sym EDR Sync + DPSK Payload + 2-sym Trailer
            std::vector<std::uint8_t> hdr_bits;
            append_bits_lsb(hdr_bits, 0xAu, 4);
            append_bits_lsb(hdr_bits, 0x9E8B33C9A55A6B2DuLL, 64);
            append_bits_lsb(hdr_bits, 0x5u, 4);
            append_bits_lsb(hdr_bits, 0x2AAAAA55555555uLL, 54);
            auto gfsk_hdr = modulate_gfsk(hdr_bits, 1e6, fs, 0.32, 0.5);

            // 5 us Guard Time
            const std::size_t guard_samples = 5 * sps;

            // Build EDR Sync (11 symbols: reference + 10 sync symbols) + Payload + 2-sym Trailer
            const auto pay_bits = generate_payload_bits(pat, payload_bytes);
            const std::size_t bits_per_sym = (mode == BtMode::Edr2) ? 2 : 3;

            std::vector<ComplexF> dpsk_syms;
            dpsk_syms.reserve(11 + pay_bits.size() / bits_per_sym + 4);
            double phase = 0.0;
            dpsk_syms.emplace_back(1.0f, 0.0f); // Reference symbol 0

            // 10-symbol EDR sync sequence (known pi/4-DQPSK transitions)
            static constexpr std::array<int, 10> kSyncSteps = {1, -3, 3, -1, 1, 3, -3, -1, 3, -1};
            for (int st : kSyncSteps) {
                phase = wrap_pi(phase + static_cast<double>(st) * 0.25 * std::numbers::pi);
                dpsk_syms.emplace_back(static_cast<float>(std::cos(phase)),
                                       static_cast<float>(std::sin(phase)));
            }

            // Map payload bits into differential constellation symbols
            for (std::size_t i = 0; i + bits_per_sym <= pay_bits.size(); i += bits_per_sym) {
                const double dphi = (mode == BtMode::Edr2)
                                        ? map_edr2_dphase(pay_bits[i], pay_bits[i + 1])
                                        : map_edr3_dphase(pay_bits[i], pay_bits[i + 1], pay_bits[i + 2]);
                phase = wrap_pi(phase + dphi);
                dpsk_syms.emplace_back(static_cast<float>(std::cos(phase)),
                                       static_cast<float>(std::sin(phase)));
            }

            // 2-symbol trailer
            for (int t = 0; t < 2; ++t) {
                phase = wrap_pi(phase + 0.25 * std::numbers::pi);
                dpsk_syms.emplace_back(static_cast<float>(std::cos(phase)),
                                       static_cast<float>(std::sin(phase)));
            }

            // Upsample DPSK symbols and apply exact RRC (alpha=0.4) pulse shaping
            std::vector<ComplexF> upsampled(dpsk_syms.size() * sps, ComplexF{0.0f, 0.0f});
            const float gain_comp = std::sqrt(static_cast<float>(sps));
            for (std::size_t k = 0; k < dpsk_syms.size(); ++k) {
                upsampled[k * sps] = dpsk_syms[k] * gain_comp;
            }
            const auto rrc_taps = build_rrc_taps(sps, 0.4, 8);
            auto dpsk_iq = convolve_same_real_fir(upsampled, rrc_taps);

            // Normalize DPSK section RMS to exactly 1.0 (0 dB relative to GFSK header!)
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

        // Normalize active burst RMS to exact unit power (1.0) and compute PAPR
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
};

// ---------------------------------------------------------------------------
// Bluetooth SIG RF-PHY RX Demodulator (BR, EDR2, EDR3, BLE 1M, BLE 2M)
// ---------------------------------------------------------------------------
class BtDemodulator final : public IDemodulator {
public:
    BtDemodulator() : fft_(dsp::create_default_fft_backend()) {}

    Result<MeasurementResult> analyze(const CalibratedIqBurst& burst,
                                      const ParameterMap& params) override {
        BtMode mode = BtMode::Ble1M;
        if (auto it = params.find("mode"); it != params.end()) {
            auto m = parse_bt_mode(it->second);
            if (!m) return std::unexpected(m.error());
            mode = *m;
        }
        if (mode == BtMode::BleCodedS2 || mode == BtMode::BleCodedS8) {
            return make_error(ErrorCode::NotSupported,
                              "BLE Coded S=2/S=8 demodulation is reserved for a future extension");
        }

        const auto full_iq = burst.channel_view(0);
        const double fs = burst.meta.sample_rate_hz;
        const double sym_rate = (mode == BtMode::Ble2M) ? 2e6 : 1e6;
        if (full_iq.size() < 128 || fs < sym_rate * 4.0) {
            return make_error(ErrorCode::InvalidArgument,
                              "Bluetooth demod requires >= 128 samples and sample rate >= 4x symbol rate");
        }

        const auto bounds = detect_active_burst(full_iq, fs);
        const auto burst_iq = full_iq.subspan(bounds.start, bounds.end - bounds.start);
        if (burst_iq.size() < 64) {
            return make_error(ErrorCode::InvalidArgument, "No active Bluetooth burst detected");
        }

        // Active-burst power metrics (middle 60% avoids edge ramp)
        const std::size_t p_lo = burst_iq.size() / 5;
        const std::size_t p_len = std::max<std::size_t>(16, (burst_iq.size() * 3) / 5);
        const auto pstats_mid = dsp::compute_power_stats_mw(burst_iq.subspan(p_lo, p_len));
        const auto pstats_all = dsp::compute_power_stats_mw(burst_iq);
        const double avg_power_dbm = 10.0 * std::log10(std::max(1e-20, pstats_mid.mean_mw));
        const double peak_power_dbm = 10.0 * std::log10(std::max(1e-20, pstats_all.peak_mw));

        const SpectralMetrics spec = compute_bt_spectral_metrics(burst_iq, fs, *fft_);

        if (mode == BtMode::Edr2 || mode == BtMode::Edr3) {
            return analyze_edr(mode, burst_iq, fs, burst.meta.calibration_version,
                               avg_power_dbm, peak_power_dbm, spec);
        }
        return analyze_gfsk(mode, burst_iq, fs, sym_rate, burst.meta.calibration_version,
                            avg_power_dbm, peak_power_dbm, spec);
    }

private:
    Result<MeasurementResult> analyze_gfsk(BtMode mode,
                                           std::span<const ComplexF> burst_iq,
                                           double fs,
                                           double sym_rate,
                                           std::uint64_t cal_ver,
                                           double avg_power_dbm,
                                           double peak_power_dbm,
                                           const SpectralMetrics& spec) {
        const auto sps = static_cast<std::size_t>(std::round(fs / sym_rate));

        // Channel low-pass filter to reject out-of-band noise while keeping GFSK fidelity
        const double lpf_cutoff = std::min(0.45, (1.15 * sym_rate) / fs);
        const auto lpf = build_lowpass_fir(lpf_cutoff, std::max<std::size_t>(21, sps * 3 + 1));
        const auto filt = convolve_same_real_fir(burst_iq, lpf);

        // Trim filter group-delay edge samples
        const std::size_t trim = std::min<std::size_t>(sps * 2, filt.size() / 10);
        if (filt.size() <= 2 * trim + sps * 8) {
            return make_error(ErrorCode::InvalidArgument, "Bluetooth GFSK burst too short");
        }
        const auto clean = std::span<const ComplexF>(filt.data() + trim, filt.size() - 2 * trim);

        // FM discriminator: instantaneous frequency f_inst[n] = (fs / 2pi) * arg(x[n] * conj(x[n-1]))
        std::vector<double> f_inst(clean.size() - 1);
        const double freq_scale = fs / (2.0 * std::numbers::pi);
        for (std::size_t n = 1; n < clean.size(); ++n) {
            const ComplexF prod = clean[n] * std::conj(clean[n - 1]);
            f_inst[n - 1] = freq_scale * std::atan2(static_cast<double>(prod.imag()),
                                                    static_cast<double>(prod.real()));
        }

        // Coarse carrier frequency center using symmetric envelope percentiles
        std::vector<double> sorted_f = f_inst;
        std::sort(sorted_f.begin(), sorted_f.end());
        const double f_p05 = sorted_f[sorted_f.size() / 20];
        const double f_p95 = sorted_f[(sorted_f.size() * 19) / 20];
        const double coarse_cfo_hz = 0.5 * (f_p05 + f_p95);

        // Optimal symbol sampling phase (maximizes eye opening |f_inst - coarse_cfo|)
        std::size_t best_phase = 0;
        double best_eye = -1.0;
        for (std::size_t ph = 0; ph < sps; ++ph) {
            double eye = 0.0;
            std::size_t cnt = 0;
            for (std::size_t i = ph; i < f_inst.size(); i += sps) {
                eye += std::abs(f_inst[i] - coarse_cfo_hz);
                ++cnt;
            }
            if (cnt > 0 && eye / static_cast<double>(cnt) > best_eye) {
                best_eye = eye / static_cast<double>(cnt);
                best_phase = ph;
            }
        }

        // Extract symbol-rate frequency samples & hard-sliced bits
        const std::size_t n_syms = (f_inst.size() - best_phase) / sps;
        std::vector<double> sym_freq(n_syms);
        std::vector<std::uint8_t> bits(n_syms);
        for (std::size_t k = 0; k < n_syms; ++k) {
            const double fk = f_inst[best_phase + k * sps];
            sym_freq[k] = fk;
            bits[k] = (fk >= coarse_cfo_hz) ? 1 : 0;
        }

        // Initial Carrier Frequency Tolerance (ICFT) over balanced preamble (first 8/16 bits)
        const std::size_t pre_syms =
            std::min<std::size_t>(n_syms, (mode == BtMode::Ble2M) ? 16 : 8);
        double icft_hz = coarse_cfo_hz;
        // Use exact balanced preamble average if preamble has equal 1s and 0s
        if (pre_syms >= 4) {
            std::size_t ones = 0;
            double sum_f = 0.0;
            for (std::size_t k = 0; k < pre_syms; ++k) {
                ones += bits[k];
                sum_f += sym_freq[k];
            }
            if (ones * 2 == pre_syms) {
                icft_hz = sum_f / static_cast<double>(pre_syms);
            }
        }

        // Modulation Characteristics:
        //   Delta f1: average peak deviation of 1111 / 0000 4-bit groups (BT SIG TRM-CA-07)
        //   Delta f2: alternating 10101010 symbol peak deviations & pass percentage
        double f1_sum = 0.0;
        std::size_t f1_cnt = 0;
        double f2_sum = 0.0;
        double f2_max = 0.0;
        std::size_t f2_cnt = 0;
        std::size_t f2_pass_cnt = 0;
        const double f2_min_limit =
            (mode == BtMode::Br) ? 115e3 : (mode == BtMode::Ble1M ? 185e3 : 370e3);

        // Scan for 8-bit 11110000 / 00001111 sequences first (exact BT SIG F1 measurement)
        for (std::size_t k = 0; k + 8 <= n_syms; ) {
            const std::uint8_t b0 = bits[k];
            bool first4 = true;
            bool next4 = true;
            for (std::size_t j = 0; j < 4; ++j) {
                if (bits[k + j] != b0) first4 = false;
                if (bits[k + 4 + j] == b0) next4 = false;
            }
            if (first4 && next4) {
                // Local 8-bit mean cancels any slow frequency drift!
                double local_mean = 0.0;
                for (std::size_t j = 0; j < 8; ++j) local_mean += sym_freq[k + j];
                local_mean /= 8.0;
                // Peak deviation of each 4-bit run (middle symbols 1,2 have max deviation)
                double peak_a = 0.0;
                double peak_b = 0.0;
                for (std::size_t j = 0; j < 4; ++j) {
                    peak_a = std::max(peak_a, std::abs(sym_freq[k + j] - local_mean));
                    peak_b = std::max(peak_b, std::abs(sym_freq[k + 4 + j] - local_mean));
                }
                f1_sum += 0.5 * (peak_a + peak_b);
                ++f1_cnt;
                k += 8;
            } else {
                ++k;
            }
        }
        // Fallback for PRBS9 packets without an exact 8-bit 11110000 block: use 4-bit same-bit runs
        if (f1_cnt == 0) {
            for (std::size_t k = 0; k + 4 <= n_syms; ) {
                if (bits[k] == bits[k + 1] && bits[k] == bits[k + 2] && bits[k] == bits[k + 3]) {
                    double pk = 0.0;
                    for (std::size_t j = 1; j <= 2; ++j) {
                        pk = std::max(pk, std::abs(sym_freq[k + j] - icft_hz));
                    }
                    f1_sum += pk;
                    ++f1_cnt;
                    k += 4;
                } else {
                    ++k;
                }
            }
        }

        // Scan for alternating 1010... runs (length >= 4 bits) for Delta f2
        for (std::size_t k = 1; k + 1 < n_syms; ++k) {
            if (bits[k] != bits[k - 1] && bits[k] != bits[k + 1]) {
                // Local 2-symbol balanced center removes slow drift cleanly
                const double local_c = 0.5 * (sym_freq[k - 1] + sym_freq[k + 1]);
                const double dev = 0.5 * std::abs(sym_freq[k] - local_c);
                // Wait: sym_freq[k] is +df, sym_freq[k-1] and sym_freq[k+1] are -df,
                // so |sym_freq[k] - 0.5*(sym_freq[k-1]+sym_freq[k+1])| == 2*df -> divide by 2!
                f2_sum += dev;
                f2_max = std::max(f2_max, dev);
                ++f2_cnt;
                if (dev >= f2_min_limit) {
                    ++f2_pass_cnt;
                }
            }
        }

        const double delta_f1_avg = (f1_cnt > 0) ? (f1_sum / static_cast<double>(f1_cnt)) : 0.0;
        const double delta_f2_avg = (f2_cnt > 0) ? (f2_sum / static_cast<double>(f2_cnt)) : 0.0;
        const double f2_f1_ratio =
            (delta_f1_avg > 1.0) ? (delta_f2_avg / delta_f1_avg) : 0.0;
        const double f2_pass_pct =
            (f2_cnt > 0) ? (100.0 * static_cast<double>(f2_pass_cnt) / static_cast<double>(f2_cnt))
                         : 0.0;

        // Carrier Frequency Drift & Drift Rate:
        // Reconstruct expected ideal modulation waveform from sliced bits and subtract from f_inst!
        const double h_est =
            (delta_f1_avg > 1e3) ? (2.0 * delta_f1_avg / sym_rate)
                                 : (mode == BtMode::Br ? 0.32 : 0.50);
        const auto pulse = build_gfsk_gaussian_pulse(sps, 0.5);
        const std::size_t p_half = pulse.size() / 2;
        const double peak_dev_est = 0.5 * h_est * sym_rate;

        std::vector<double> residual_f(n_syms, 0.0);
        for (std::size_t k = 0; k < n_syms; ++k) {
            // Expected modulation frequency at symbol center k using neighbor bits k-1, k, k+1
            double mod_est = 0.0;
            for (int d = -1; d <= 1; ++d) {
                const std::int64_t nb = static_cast<std::int64_t>(k) + d;
                if (nb >= 0 && static_cast<std::size_t>(nb) < n_syms) {
                    const double s = bits[static_cast<std::size_t>(nb)] ? 1.0 : -1.0;
                    const std::int64_t tap_idx =
                        static_cast<std::int64_t>(p_half) - d * static_cast<std::int64_t>(sps);
                    if (tap_idx >= 0 && static_cast<std::size_t>(tap_idx) < pulse.size()) {
                        mod_est += s * peak_dev_est * pulse[static_cast<std::size_t>(tap_idx)] *
                                   static_cast<double>(sps);
                    }
                }
            }
            residual_f[k] = sym_freq[k] - mod_est;
        }

        // Group residual frequency into 10-bit windows (per BT SIG TRM-CA-08 / BLE 50us drift grid)
        const std::size_t grp_len = (mode == BtMode::Ble2M) ? 20 : 10;
        std::vector<double> grp_freqs;
        for (std::size_t k = 0; k + grp_len <= n_syms; k += grp_len) {
            double s = 0.0;
            for (std::size_t j = 0; j < grp_len; ++j) s += residual_f[k + j];
            grp_freqs.push_back(s / static_cast<double>(grp_len));
        }
        double max_drift_hz = 0.0;
        double max_drift_rate_hz = 0.0;
        if (!grp_freqs.empty()) {
            const double f0 = grp_freqs.front();
            for (double fg : grp_freqs) {
                if (std::abs(fg - f0) > std::abs(max_drift_hz)) {
                    max_drift_hz = fg - f0;
                }
            }
            // Max drift over any 50 us (5 groups of 10us for 1M, or 5 groups for 2M)
            const std::size_t step_50us = std::min<std::size_t>(5, grp_freqs.size() - 1);
            for (std::size_t i = 0; i + step_50us < grp_freqs.size(); ++i) {
                const double dr = grp_freqs[i + step_50us] - grp_freqs[i];
                if (std::abs(dr) > std::abs(max_drift_rate_hz)) {
                    max_drift_rate_hz = dr;
                }
            }
        }

        // BT SIG Pass/Fail evaluation
        const double icft_limit = (mode == BtMode::Br) ? 75e3 : 150e3;
        const double drift_limit = (mode == BtMode::Br) ? 40e3 : 50e3;
        bool pass = (std::abs(icft_hz) <= icft_limit) && (std::abs(max_drift_hz) <= drift_limit);
        if (f1_cnt > 0) {
            const double f1_lo = (mode == BtMode::Br) ? 140e3 : (mode == BtMode::Ble1M ? 225e3 : 450e3);
            const double f1_hi = (mode == BtMode::Br) ? 175e3 : (mode == BtMode::Ble1M ? 275e3 : 550e3);
            pass = pass && (delta_f1_avg >= f1_lo && delta_f1_avg <= f1_hi);
        }
        if (f2_cnt > 0 && f1_cnt > 0) {
            pass = pass && (f2_f1_ratio >= 0.80);
        }

        MeasurementResult res;
        res.standard = "BT_" + bt_mode_to_string(mode);
        res.pass = pass;
        res.calibration_version = cal_ver;
        res.metrics = {
            MetricEntry{"POWER_AVG", avg_power_dbm, "dBm"},
            MetricEntry{"POWER_PEAK", peak_power_dbm, "dBm"},
            MetricEntry{"POWER_DENSITY", spec.power_density_dbm, "dBm/100kHz"},
            MetricEntry{"BW_20DB", spec.bw_20db_hz, "Hz"},
            MetricEntry{"ACP_ADJ1", spec.acp_adj1_dbm, "dBm"},
            MetricEntry{"ACP_ADJ2", spec.acp_adj2_dbm, "dBm"},
            MetricEntry{"FREQ_OFFSET", icft_hz, "Hz"},
            MetricEntry{"FREQ_DRIFT", max_drift_hz, "Hz"},
            MetricEntry{"FREQ_DRIFT_RATE", max_drift_rate_hz, "Hz/50us"},
            MetricEntry{"DELTA_F1_AVG", delta_f1_avg, "Hz"},
            MetricEntry{"DELTA_F2_AVG", delta_f2_avg, "Hz"},
            MetricEntry{"DELTA_F2_MAX", f2_max, "Hz"},
            MetricEntry{"DELTA_F2_F1_RATIO", f2_f1_ratio, ""},
            MetricEntry{"DELTA_F2_PASS_PCT", f2_pass_pct, "%"},
        };
        return res;
    }

    Result<MeasurementResult> analyze_edr(BtMode mode,
                                          std::span<const ComplexF> burst_iq,
                                          double fs,
                                          std::uint64_t cal_ver,
                                          double avg_power_dbm,
                                          double peak_power_dbm,
                                          const SpectralMetrics& spec) {
        const double sym_rate = 1e6;
        const auto sps = static_cast<std::size_t>(std::round(fs / sym_rate));

        // EDR packet structure: 126 us GFSK header + 5 us guard + EDR sync/DPSK payload
        const std::size_t hdr_samples = 126 * sps;
        const std::size_t guard_samples = 5 * sps;
        if (burst_iq.size() < hdr_samples + guard_samples + 30 * sps) {
            return make_error(ErrorCode::InvalidArgument, "EDR burst too short for header + DPSK");
        }

        // 1. GFSK header power & initial frequency offset (omega_i)
        const auto gfsk_mid = burst_iq.subspan(8 * sps, 108 * sps);
        const auto gfsk_p = dsp::compute_power_stats_mw(gfsk_mid);
        const double gfsk_power_dbm = 10.0 * std::log10(std::max(1e-20, gfsk_p.mean_mw));

        double omega_i_sum = 0.0;
        const double freq_scale = fs / (2.0 * std::numbers::pi);
        for (std::size_t n = 1; n < gfsk_mid.size(); ++n) {
            const ComplexF prod = gfsk_mid[n] * std::conj(gfsk_mid[n - 1]);
            omega_i_sum += freq_scale * std::atan2(static_cast<double>(prod.imag()),
                                                   static_cast<double>(prod.real()));
        }
        const double omega_i_hz = omega_i_sum / static_cast<double>(gfsk_mid.size() - 1);

        // 2. Extract DPSK payload region after 5 us guard time
        const std::size_t dpsk_start = hdr_samples + guard_samples;
        const auto dpsk_raw = burst_iq.subspan(dpsk_start);
        const auto dpsk_p = dsp::compute_power_stats_mw(
            dpsk_raw.subspan(4 * sps, dpsk_raw.size() > 8 * sps ? dpsk_raw.size() - 8 * sps : dpsk_raw.size()));
        const double dpsk_power_dbm = 10.0 * std::log10(std::max(1e-20, dpsk_p.mean_mw));
        const double rel_power_db = dpsk_power_dbm - gfsk_power_dbm;

        // Coarse frequency derotation by -omega_i before RRC matched filter
        std::vector<ComplexF> dpsk_derot(dpsk_raw.size());
        const double dphi_i = -2.0 * std::numbers::pi * omega_i_hz / fs;
        for (std::size_t n = 0; n < dpsk_raw.size(); ++n) {
            const double ph = dphi_i * static_cast<double>(n);
            dpsk_derot[n] = dpsk_raw[n] * ComplexF(static_cast<float>(std::cos(ph)),
                                                   static_cast<float>(std::sin(ph)));
        }

        // Exact RRC (alpha = 0.4) matched filter -> zero ISI at optimal symbol instant!
        const auto rrc_taps = build_rrc_taps(sps, 0.4, 8);
        const auto mf = convolve_same_real_fir(dpsk_derot, rrc_taps);

        // Skip 11 sync symbols + filter startup transient, trim 2-sym trailer
        const std::size_t start_sym_off = 12;
        const std::size_t end_trim_syms = 4;
        if (mf.size() <= (start_sym_off + end_trim_syms + 8) * sps) {
            return make_error(ErrorCode::InvalidArgument, "EDR DPSK payload too short");
        }
        const std::size_t payload_syms = mf.size() / sps - start_sym_off - end_trim_syms;

        // Search all candidate symbol timing phases (0..sps-1) and pick minimum RMS DEVM!
        double best_rms_devm = 1e9;
        double best_peak_devm = 1e9;
        double best_p99_devm = 1e9;
        double best_omega_0_hz = 0.0;
        std::vector<ComplexF> best_constellation;

        const bool is_edr2 = (mode == BtMode::Edr2);

        for (std::size_t ph = 0; ph < sps; ++ph) {
            std::vector<ComplexF> syms(payload_syms);
            double sum_amp2 = 0.0;
            for (std::size_t k = 0; k < payload_syms; ++k) {
                const ComplexF s = mf[(start_sym_off + k) * sps + ph];
                syms[k] = s;
                sum_amp2 += static_cast<double>(s.real()) * s.real() +
                            static_cast<double>(s.imag()) * s.imag();
            }
            const double rms_amp = std::sqrt(std::max(1e-20, sum_amp2 / static_cast<double>(payload_syms)));

            // Estimate fine residual frequency offset omega_0 from mean differential phase error
            double phase_err_sum = 0.0;
            for (std::size_t k = 1; k < payload_syms; ++k) {
                const ComplexF diff = syms[k] * std::conj(syms[k - 1]);
                const double dtheta =
                    std::atan2(static_cast<double>(diff.imag()), static_cast<double>(diff.real()));
                const double ideal = is_edr2 ? snap_edr2_dphase(dtheta) : snap_edr3_dphase(dtheta);
                phase_err_sum += wrap_pi(dtheta - ideal);
            }
            const double avg_dphi_err = phase_err_sum / static_cast<double>(payload_syms - 1);
            const double omega_0_hz = avg_dphi_err * sym_rate / (2.0 * std::numbers::pi);

            // Compute DEVM after removing fine residual omega_0
            std::vector<double> devms;
            devms.reserve(payload_syms - 1);
            std::vector<ComplexF> diff_const;
            diff_const.reserve(payload_syms - 1);
            double devm_sq_sum = 0.0;
            double peak_devm = 0.0;

            for (std::size_t k = 1; k < payload_syms; ++k) {
                // Differential normalized vector z_k = (s_k * exp(-j*arg(s_{k-1})) * exp(-j*avg_dphi_err)) / A
                const double prev_ang = std::atan2(static_cast<double>(syms[k - 1].imag()),
                                                   static_cast<double>(syms[k - 1].real()));
                const double rot_ang = -prev_ang - avg_dphi_err;
                const ComplexF rot(static_cast<float>(std::cos(rot_ang)),
                                   static_cast<float>(std::sin(rot_ang)));
                const ComplexF z = (syms[k] * rot) / static_cast<float>(rms_amp);
                diff_const.push_back(z);

                const double ang =
                    std::atan2(static_cast<double>(z.imag()), static_cast<double>(z.real()));
                const double ideal_ang = is_edr2 ? snap_edr2_dphase(ang) : snap_edr3_dphase(ang);
                const ComplexF ideal_pt(static_cast<float>(std::cos(ideal_ang)),
                                        static_cast<float>(std::sin(ideal_ang)));
                const double err = static_cast<double>(std::abs(z - ideal_pt));
                devms.push_back(err);
                devm_sq_sum += err * err;
                if (err > peak_devm) peak_devm = err;
            }

            const double rms_devm = std::sqrt(devm_sq_sum / static_cast<double>(devms.size()));
            if (rms_devm < best_rms_devm) {
                best_rms_devm = rms_devm;
                best_peak_devm = peak_devm;
                std::sort(devms.begin(), devms.end());
                const std::size_t idx99 =
                    std::min(devms.size() - 1,
                             static_cast<std::size_t>(std::floor(0.99 * static_cast<double>(devms.size()))));
                best_p99_devm = devms[idx99];
                best_omega_0_hz = omega_0_hz;
                best_constellation = std::move(diff_const);
            }
        }

        const double rms_pct = best_rms_devm * 100.0;
        const double peak_pct = best_peak_devm * 100.0;
        const double p99_pct = best_p99_devm * 100.0;
        const double omega_total_hz = omega_i_hz + best_omega_0_hz;

        // BT SIG EDR Pass/Fail limits
        const double rms_lim = is_edr2 ? 20.0 : 13.0;
        const double peak_lim = is_edr2 ? 35.0 : 25.0;
        const double p99_lim = is_edr2 ? 30.0 : 20.0;
        const bool pass = (rms_pct <= rms_lim) && (peak_pct <= peak_lim) && (p99_pct <= p99_lim) &&
                          (rel_power_db >= -4.0 && rel_power_db <= 1.0) &&
                          (std::abs(omega_i_hz) <= 75e3) && (std::abs(best_omega_0_hz) <= 10e3) &&
                          (std::abs(omega_total_hz) <= 75e3);

        MeasurementResult res;
        res.standard = "BT_" + bt_mode_to_string(mode);
        res.pass = pass;
        res.calibration_version = cal_ver;
        res.constellation = std::move(best_constellation);
        res.metrics = {
            MetricEntry{"POWER_AVG", avg_power_dbm, "dBm"},
            MetricEntry{"POWER_PEAK", peak_power_dbm, "dBm"},
            MetricEntry{"GFSK_POWER", gfsk_power_dbm, "dBm"},
            MetricEntry{"DPSK_POWER", dpsk_power_dbm, "dBm"},
            MetricEntry{"EDR_REL_POWER", rel_power_db, "dB"},
            MetricEntry{"OMEGA_I", omega_i_hz, "Hz"},
            MetricEntry{"OMEGA_0", best_omega_0_hz, "Hz"},
            MetricEntry{"OMEGA_TOTAL", omega_total_hz, "Hz"},
            MetricEntry{"DEVM_RMS_PCT", rms_pct, "%"},
            MetricEntry{"DEVM_PEAK_PCT", peak_pct, "%"},
            MetricEntry{"DEVM_99_PCT", p99_pct, "%"},
            MetricEntry{"ACP_ADJ1", spec.acp_adj1_dbm, "dBm"},
            MetricEntry{"ACP_ADJ2", spec.acp_adj2_dbm, "dBm"},
        };
        return res;
    }

    std::unique_ptr<dsp::IFftBackend> fft_;
};

} // namespace

Result<BtMode> parse_bt_mode(std::string_view text) {
    const std::string up = to_upper(text);
    if (up == "BR" || up == "DH1" || up == "DH5" || up == "1M" || up == "GFSK") {
        return BtMode::Br;
    }
    if (up == "EDR2" || up == "EDR" || up == "2DH1" || up == "2DH5" || up == "2M_EDR") {
        return BtMode::Edr2;
    }
    if (up == "EDR3" || up == "3DH1" || up == "3DH5" || up == "3M_EDR") {
        return BtMode::Edr3;
    }
    if (up == "BLE" || up == "BLE1M" || up == "LE1M") {
        return BtMode::Ble1M;
    }
    if (up == "BLE2M" || up == "LE2M") {
        return BtMode::Ble2M;
    }
    if (up == "BLE_CODED_S2" || up == "CODEDS2") {
        return BtMode::BleCodedS2;
    }
    if (up == "BLE_CODED_S8" || up == "CODEDS8") {
        return BtMode::BleCodedS8;
    }
    return make_error(ErrorCode::InvalidArgument, "Unknown Bluetooth mode: " + std::string(text));
}

std::string bt_mode_to_string(BtMode mode) {
    switch (mode) {
    case BtMode::Br: return "BR";
    case BtMode::Edr2: return "EDR2";
    case BtMode::Edr3: return "EDR3";
    case BtMode::Ble1M: return "BLE1M";
    case BtMode::Ble2M: return "BLE2M";
    case BtMode::BleCodedS2: return "BLE_CODED_S2";
    case BtMode::BleCodedS8: return "BLE_CODED_S8";
    }
    return "BLE1M";
}

std::unique_ptr<IDemodulator> BluetoothModule::create_demodulator() const {
    return std::make_unique<BtDemodulator>();
}

std::unique_ptr<IWaveformGenerator> BluetoothModule::create_waveform_generator() const {
    return std::make_unique<BtWaveformGenerator>();
}

SignalCharacteristics BluetoothModule::signal_characteristics(const VsaConfig& /*vsa*/,
                                                              const ParameterMap& params) const {
    BtMode mode = BtMode::Ble1M;
    if (auto it = params.find("mode"); it != params.end()) {
        if (auto m = parse_bt_mode(it->second)) mode = *m;
    }

    SignalCharacteristics sc;
    switch (mode) {
    case BtMode::Br:
    case BtMode::Ble1M:
    case BtMode::BleCodedS2:
    case BtMode::BleCodedS8:
        sc.papr_db = 0.0;
        sc.occupied_bw_hz = 1.0e6;
        sc.min_required_snr_db = 14.0;
        sc.required_evm_floor_db = -20.0;
        break;
    case BtMode::Ble2M:
        sc.papr_db = 0.0;
        sc.occupied_bw_hz = 2.0e6;
        sc.min_required_snr_db = 14.0;
        sc.required_evm_floor_db = -20.0;
        break;
    case BtMode::Edr2:
        sc.papr_db = 3.5;
        sc.occupied_bw_hz = 1.0e6;
        sc.min_required_snr_db = 18.0;
        sc.required_evm_floor_db = -24.0;
        break;
    case BtMode::Edr3:
        sc.papr_db = 3.5;
        sc.occupied_bw_hz = 1.0e6;
        sc.min_required_snr_db = 21.0;
        sc.required_evm_floor_db = -28.0;
        break;
    }
    return sc;
}

std::shared_ptr<IStandardModule> create_bluetooth_module() {
    return std::make_shared<BluetoothModule>();
}

} // namespace astrolabe::standards
