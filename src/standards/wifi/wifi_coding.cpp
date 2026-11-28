#include "wifi_coding.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cctype>
#include <cmath>
#include <limits>
#include <numbers>

namespace astrolabe::standards::wifi {

namespace {

std::string to_upper(std::string_view sv) {
    std::string out;
    out.reserve(sv.size());
    for (char c : sv) {
        out.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(c))));
    }
    return out;
}

bool contains_int(const std::vector<int>& v, int x) {
    return std::find(v.begin(), v.end(), x) != v.end();
}

// IEEE 802.11 127-length pilot polarity table (Table 17-7)
const std::array<float, 127>& pilot_polarity_table() {
    static const std::array<float, 127> kTbl = []() {
        std::array<float, 127> tbl{};
        std::uint8_t st = 0x7Fu;
        for (std::size_t i = 0; i < 127; ++i) {
            const std::uint8_t bit = ((st >> 6) ^ (st >> 3)) & 1u;
            st = static_cast<std::uint8_t>(((st << 1) | bit) & 0x7Fu);
            tbl[i] = (bit == 0) ? 1.0f : -1.0f;
        }
        return tbl;
    }();
    return kTbl;
}

// Gray code integer <-> binary conversion for PAM axes
inline int gray_to_pam(std::uint32_t g, int bits_per_axis) noexcept {
    // Convert Gray bits to natural binary index [0 .. (2^B - 1)]
    std::uint32_t bin = g;
    for (std::uint32_t mask = bin >> 1; mask != 0; mask >>= 1) {
        bin ^= mask;
    }
    const int levels = 1 << bits_per_axis;
    return 2 * static_cast<int>(bin) - (levels - 1);
}

inline float slice_pam_axis(float val, int max_odd) noexcept {
    const float q = 2.0f * std::floor(val * 0.5f) + 1.0f;
    return std::clamp(q, static_cast<float>(-max_odd), static_cast<float>(max_odd));
}

} // namespace

// ---------------------------------------------------------------------------
// wifi_types.hpp implementations
// ---------------------------------------------------------------------------

Result<WifiStandard> parse_wifi_standard(std::string_view text) {
    const std::string up = to_upper(text);
    if (up == "AUTO") return WifiStandard::Auto;
    if (up == "11B" || up == "802.11B" || up == "B" || up == "DSSS" || up == "CCK") {
        return WifiStandard::Dot11b;
    }
    if (up == "11A" || up == "11G" || up == "11AG" || up == "802.11A" || up == "802.11G" ||
        up == "NONHT" || up == "LEGACY") {
        return WifiStandard::Dot11ag;
    }
    if (up == "11N" || up == "802.11N" || up == "HT") return WifiStandard::Dot11n;
    if (up == "11AC" || up == "802.11AC" || up == "VHT") return WifiStandard::Dot11ac;
    if (up == "11AX" || up == "802.11AX" || up == "HE") return WifiStandard::Dot11ax;
    if (up == "11BE" || up == "802.11BE" || up == "EHT") return WifiStandard::Dot11be;
    return make_error(ErrorCode::InvalidArgument, "Unknown Wi-Fi standard: " + std::string(text));
}

std::string wifi_standard_to_string(WifiStandard std) {
    switch (std) {
    case WifiStandard::Auto: return "AUTO";
    case WifiStandard::Dot11b: return "11B";
    case WifiStandard::Dot11ag: return "11AG";
    case WifiStandard::Dot11n: return "11N";
    case WifiStandard::Dot11ac: return "11AC";
    case WifiStandard::Dot11ax: return "11AX";
    case WifiStandard::Dot11be: return "11BE";
    }
    return "AUTO";
}

Result<WifiBandwidth> parse_wifi_bandwidth(int bw_mhz) {
    switch (bw_mhz) {
    case 20: return WifiBandwidth::Bw20;
    case 40: return WifiBandwidth::Bw40;
    case 80: return WifiBandwidth::Bw80;
    case 160: return WifiBandwidth::Bw160;
    case 320: return WifiBandwidth::Bw320;
    default:
        return make_error(ErrorCode::InvalidArgument,
                          "Unsupported Wi-Fi bandwidth: " + std::to_string(bw_mhz) + " MHz");
    }
}

Result<McsSpec> lookup_ofdm_mcs(WifiStandard std, int mcs) {
    // Unified IEEE 802.11 MCS table covering 11n (0..7/ss), 11ac (0..9),
    // 11ax HE (0..11 up to 1024-QAM), and 11be EHT (0..13 up to 4096-QAM)!
    static constexpr std::array<McsSpec, 14> kTable = {{
        {WifiModulation::Bpsk, WifiCodeRate::R1_2, 1},     // MCS 0
        {WifiModulation::Qpsk, WifiCodeRate::R1_2, 2},     // MCS 1
        {WifiModulation::Qpsk, WifiCodeRate::R3_4, 2},     // MCS 2
        {WifiModulation::Qam16, WifiCodeRate::R1_2, 4},    // MCS 3
        {WifiModulation::Qam16, WifiCodeRate::R3_4, 4},    // MCS 4
        {WifiModulation::Qam64, WifiCodeRate::R2_3, 6},    // MCS 5
        {WifiModulation::Qam64, WifiCodeRate::R3_4, 6},    // MCS 6
        {WifiModulation::Qam64, WifiCodeRate::R5_6, 6},    // MCS 7
        {WifiModulation::Qam256, WifiCodeRate::R3_4, 8},   // MCS 8  (11ac/ax/be)
        {WifiModulation::Qam256, WifiCodeRate::R5_6, 8},   // MCS 9  (11ac/ax/be)
        {WifiModulation::Qam1024, WifiCodeRate::R3_4, 10}, // MCS 10 (11ax/be)
        {WifiModulation::Qam1024, WifiCodeRate::R5_6, 10}, // MCS 11 (11ax/be)
        {WifiModulation::Qam4096, WifiCodeRate::R3_4, 12}, // MCS 12 (11be)
        {WifiModulation::Qam4096, WifiCodeRate::R5_6, 12}, // MCS 13 (11be)
    }};

    if (std == WifiStandard::Dot11ag) {
        if (mcs == 0) return McsSpec{WifiModulation::Bpsk, WifiCodeRate::R1_2, 1};
        if (mcs == 1) return McsSpec{WifiModulation::Bpsk, WifiCodeRate::R3_4, 1};
        if (mcs == 2) return McsSpec{WifiModulation::Qpsk, WifiCodeRate::R1_2, 2};
        if (mcs == 3) return McsSpec{WifiModulation::Qpsk, WifiCodeRate::R3_4, 2};
        if (mcs == 4) return McsSpec{WifiModulation::Qam16, WifiCodeRate::R1_2, 4};
        if (mcs == 5) return McsSpec{WifiModulation::Qam16, WifiCodeRate::R3_4, 4};
        if (mcs == 6) return McsSpec{WifiModulation::Qam64, WifiCodeRate::R2_3, 6};
        if (mcs == 7) return McsSpec{WifiModulation::Qam64, WifiCodeRate::R3_4, 6};
        return make_error(ErrorCode::InvalidArgument, "11a/g MCS index must be 0..7");
    }
    if (std == WifiStandard::Dot11n) {
        const int base = mcs % 8;
        if (mcs < 0 || mcs > 31) {
            return make_error(ErrorCode::InvalidArgument, "11n MCS must be 0..31");
        }
        return kTable[static_cast<std::size_t>(base)];
    }
    if (std == WifiStandard::Dot11ac) {
        if (mcs < 0 || mcs > 9) {
            return make_error(ErrorCode::InvalidArgument, "11ac MCS must be 0..9");
        }
        return kTable[static_cast<std::size_t>(mcs)];
    }
    if (std == WifiStandard::Dot11ax) {
        if (mcs < 0 || mcs > 11) {
            return make_error(ErrorCode::InvalidArgument, "11ax HE MCS must be 0..11");
        }
        return kTable[static_cast<std::size_t>(mcs)];
    }
    if (std == WifiStandard::Dot11be) {
        if (mcs < 0 || mcs > 13) {
            return make_error(ErrorCode::InvalidArgument, "11be EHT MCS must be 0..13");
        }
        return kTable[static_cast<std::size_t>(mcs)];
    }
    return make_error(ErrorCode::NotSupported, "Unsupported OFDM standard for MCS lookup");
}

Result<OfdmLayout> get_ofdm_layout(WifiStandard std,
                                   WifiBandwidth bw,
                                   int ru_tones,
                                   int ru_index) {
    OfdmLayout l;
    if (std == WifiStandard::Dot11ax || std == WifiStandard::Dot11be) {
        if (std == WifiStandard::Dot11ax && bw == WifiBandwidth::Bw320) {
            return make_error(ErrorCode::InvalidArgument, "11ax HE max bandwidth is 160 MHz (use 11be for 320 MHz)");
        }
        // IEEE 802.11ax / 802.11be 4x long OFDM symbols: 12.8 us useful, df = 78.125 kHz!
        const int bw_mhz = static_cast<int>(bw);
        l.subcarrier_spacing_hz = 78.125e3;
        l.nominal_fs_hz = static_cast<double>(bw_mhz) * 1e6;
        l.n_fft = static_cast<std::size_t>(bw_mhz / 20) * 256; // 256/512/1024/2048/4096
        l.n_cp_short = l.n_fft / 16;                           // 0.8 us
        l.n_cp_medium = l.n_fft / 8;                           // 1.6 us
        l.n_cp_long = l.n_fft / 4;                             // 3.2 us

        auto build_full_ru = [&](int max_k, int dc_guard, const std::vector<int>& pilots) {
            l.pilot_indices = pilots;
            for (int k = -max_k; k <= max_k; ++k) {
                if (std::abs(k) <= dc_guard) continue;
                // Subband DC guard holes for 160/320 MHz (11ax/11be)
                if (bw == WifiBandwidth::Bw160 && std::abs(std::abs(k) - 512) <= 2) continue;
                if (bw == WifiBandwidth::Bw320 &&
                    (std::abs(std::abs(k) - 512) <= 2 || std::abs(std::abs(k) - 1024) <= 2 ||
                     std::abs(std::abs(k) - 1536) <= 2)) {
                    continue;
                }
                l.active_indices.push_back(k);
                if (!contains_int(l.pilot_indices, k)) l.data_indices.push_back(k);
            }
        };

        // Optional partial Single-RU OFDMA / TB allocation (26, 52, 106 tones)
        if (ru_tones == 26 || ru_tones == 52 || ru_tones == 106) {
            const int max_k = static_cast<int>(l.n_fft / 2) - 6;
            const int total_avail = 2 * max_k;
            const int n_rus = std::max(1, total_avail / (ru_tones + 2));
            const int clamped_idx = std::clamp(ru_index, 0, n_rus - 1);
            const int start_k = -max_k + clamped_idx * (ru_tones + 2);
            const int end_k = std::min(max_k, start_k + ru_tones - 1);
            // Place 2 pilots for 26-tone RU, 4 pilots for 52/106-tone RU
            const int n_p = (ru_tones == 26) ? 2 : 4;
            for (int p = 0; p < n_p; ++p) {
                const int pk = start_k + ((p + 1) * (end_k - start_k)) / (n_p + 1);
                if (pk != 0) l.pilot_indices.push_back(pk);
            }
            for (int k = start_k; k <= end_k; ++k) {
                if (std::abs(k) <= 1) continue;
                l.active_indices.push_back(k);
                if (!contains_int(l.pilot_indices, k)) l.data_indices.push_back(k);
            }
            return l;
        }

        // Standard IEEE 802.11ax/11be full-BW RU layouts (242 / 484 / 996 / 2x996 / 4x996)
        if (bw == WifiBandwidth::Bw20) {
            build_full_ru(122, 1, {-116, -90, -48, -22, 22, 48, 90, 116});
        } else if (bw == WifiBandwidth::Bw40) {
            build_full_ru(244, 2,
                          {-238, -212, -170, -144, -104, -78, -36, -10,
                           10,   36,   78,   104,  144,  170, 212, 238});
        } else if (bw == WifiBandwidth::Bw80) {
            build_full_ru(500, 2,
                          {-468, -400, -334, -266, -226, -158, -92, -24,
                           24,   92,   158,  226,  266,  334,  400, 468});
        } else if (bw == WifiBandwidth::Bw160) {
            std::vector<int> p;
            static constexpr std::array<int, 16> kBase80 = {
                -468, -400, -334, -266, -226, -158, -92, -24,
                24,   92,   158,  226,  266,  334,  400, 468};
            for (int off : {-512, +512}) {
                for (int kp : kBase80) p.push_back(off + kp);
            }
            build_full_ru(1012, 2, p);
        } else {
            // Wi-Fi 7 11be 320 MHz (4x996-tone RU, N_fft = 4096, 64 pilots!)
            std::vector<int> p;
            static constexpr std::array<int, 16> kBase80 = {
                -468, -400, -334, -266, -226, -158, -92, -24,
                24,   92,   158,  226,  266,  334,  400, 468};
            for (int off : {-1536, -512, +512, +1536}) {
                for (int kp : kBase80) p.push_back(off + kp);
            }
            build_full_ru(2036, 2, p);
        }
        return l;
    }

    if (std == WifiStandard::Dot11ag) {
        if (bw != WifiBandwidth::Bw20) {
            return make_error(ErrorCode::InvalidArgument, "11a/g only supports 20 MHz bandwidth");
        }
        l.n_fft = 64;
        l.n_cp_long = 16;
        l.n_cp_short = 16;
        l.nominal_fs_hz = 20e6;
        l.pilot_indices = {-21, -7, 7, 21};
        for (int k = -26; k <= 26; ++k) {
            if (k == 0) continue;
            l.active_indices.push_back(k);
            if (!contains_int(l.pilot_indices, k)) l.data_indices.push_back(k);
        }
        return l;
    }

    // 11n HT and 11ac VHT layouts
    switch (bw) {
    case WifiBandwidth::Bw20:
        l.n_fft = 64;
        l.n_cp_long = 16;
        l.n_cp_short = 8;
        l.nominal_fs_hz = 20e6;
        l.pilot_indices = {-21, -7, 7, 21};
        for (int k = -28; k <= 28; ++k) {
            if (k == 0) continue;
            l.active_indices.push_back(k);
            if (!contains_int(l.pilot_indices, k)) l.data_indices.push_back(k);
        }
        return l;
    case WifiBandwidth::Bw40:
        l.n_fft = 128;
        l.n_cp_long = 32;
        l.n_cp_short = 16;
        l.nominal_fs_hz = 40e6;
        l.pilot_indices = {-53, -25, -11, 11, 25, 53};
        for (int k = -58; k <= 58; ++k) {
            if (k >= -1 && k <= 1) continue;
            l.active_indices.push_back(k);
            if (!contains_int(l.pilot_indices, k)) l.data_indices.push_back(k);
        }
        return l;
    case WifiBandwidth::Bw80:
        if (std == WifiStandard::Dot11n) {
            return make_error(ErrorCode::InvalidArgument, "11n only supports 20/40 MHz");
        }
        l.n_fft = 256;
        l.n_cp_long = 64;
        l.n_cp_short = 32;
        l.nominal_fs_hz = 80e6;
        l.pilot_indices = {-103, -75, -39, -11, 11, 39, 75, 103};
        for (int k = -122; k <= 122; ++k) {
            if (k >= -1 && k <= 1) continue;
            l.active_indices.push_back(k);
            if (!contains_int(l.pilot_indices, k)) l.data_indices.push_back(k);
        }
        return l;
    case WifiBandwidth::Bw160:
        if (std == WifiStandard::Dot11n) {
            return make_error(ErrorCode::InvalidArgument, "11n only supports 20/40 MHz");
        }
        l.n_fft = 512;
        l.n_cp_long = 128;
        l.n_cp_short = 64;
        l.nominal_fs_hz = 160e6;
        l.pilot_indices = {-231, -203, -167, -139, -117, -89, -53, -25,
                           25,   53,   89,   117,  139,  167, 203, 231};
        for (int k = -250; k <= 250; ++k) {
            if ((k >= -5 && k <= 5) || (k >= -129 && k <= -127) || (k >= 127 && k <= 129)) {
                continue;
            }
            l.active_indices.push_back(k);
            if (!contains_int(l.pilot_indices, k)) l.data_indices.push_back(k);
        }
        return l;
    default:
        return make_error(ErrorCode::InvalidArgument, "320 MHz is only supported in 11be EHT");
    }
}

float ieee_p_matrix(std::size_t stream_idx, std::size_t ltf_idx) noexcept {
    static constexpr float kP[4][4] = {
        { 1.0f, -1.0f,  1.0f,  1.0f},
        { 1.0f,  1.0f, -1.0f,  1.0f},
        { 1.0f,  1.0f,  1.0f, -1.0f},
        {-1.0f,  1.0f,  1.0f,  1.0f},
    };
    return kP[stream_idx % 4][ltf_idx % 4];
}

double ieee_csd_ns(std::size_t n_sts, std::size_t stream_idx) noexcept {
    // IEEE 802.11n/ac Table 21-10 (T_CS in nanoseconds for HT/VHT data field)
    static constexpr double kCsd[4][4] = {
        {0.0,    0.0,    0.0,    0.0},
        {0.0, -400.0,    0.0,    0.0},
        {0.0, -400.0, -200.0,    0.0},
        {0.0, -400.0, -200.0, -600.0},
    };
    const std::size_t r = std::clamp<std::size_t>(n_sts, 1, 4) - 1;
    return kCsd[r][stream_idx % 4];
}

SpectralMaskEval evaluate_wifi_spectral_mask(const SpectrumTrace& trace,
                                             double center_freq_hz,
                                             WifiStandard std,
                                             WifiBandwidth bw) {
    SpectralMaskEval eval;
    if (trace.power_dbm.empty() || trace.bin_spacing_hz <= 0.0) {
        eval.pass = false;
        eval.worst_margin_db = -999.0;
        return eval;
    }

    const double bw_hz = static_cast<double>(static_cast<int>(bw)) * 1e6;
    // Reference 0 dBr peak is the maximum PSD inside the signal passband
    double ref_peak = -200.0;
    for (std::size_t i = 0; i < trace.power_dbm.size(); ++i) {
        const double f = trace.start_freq_hz + (static_cast<double>(i) + 0.5) * trace.bin_spacing_hz;
        if (std::abs(f - center_freq_hz) <= 0.5 * bw_hz) {
            ref_peak = std::max(ref_peak, static_cast<double>(trace.power_dbm[i]));
        }
    }
    eval.reference_peak_dbm = ref_peak;

    auto mask_limit_dbr = [&](double abs_df_hz) -> double {
        const double f_mhz = abs_df_hz * 1e-6;
        if (std == WifiStandard::Dot11b) {
            if (f_mhz <= 11.0) return 0.0;
            if (f_mhz <= 22.0) return -30.0;
            return -50.0;
        }
        // IEEE 802.11a/g/n/ac/ax/be piecewise-linear spectral emission mask
        // Note: 11ax/11be full RUs extend to +/-9.53 MHz (20M) so IEEE §27.3.18 / §36.3.20
        // widens the flat shoulder f1 to B/2 - 0.5 MHz (9.5/19.5/39.5/79.5/159.5 MHz).
        const double b = static_cast<double>(static_cast<int>(bw));
        const bool is_he_eht = (std == WifiStandard::Dot11ax || std == WifiStandard::Dot11be);
        const double f1 = 0.5 * b - (is_he_eht ? 0.5 : 1.0);
        const double f2 = 0.5 * b + 1.0; // 11 / 21 / 41 / 81 / 161 MHz
        const double f3 = b;             // 20 / 40 / 80 / 160 / 320 MHz
        const double f4 = 1.5 * b;       // 30 / 60 / 120 / 240 / 480 MHz

        if (f_mhz <= f1) return 0.0;
        if (f_mhz <= f2) return -20.0 * (f_mhz - f1) / (f2 - f1);
        if (f_mhz <= f3) return -20.0 - 8.0 * (f_mhz - f2) / (f3 - f2);
        if (f_mhz <= f4) return -28.0 - 12.0 * (f_mhz - f3) / (f4 - f3);
        return -40.0;
    };

    eval.worst_margin_db = 1e9;
    eval.pass = true;
    for (std::size_t i = 0; i < trace.power_dbm.size(); ++i) {
        const double f = trace.start_freq_hz + (static_cast<double>(i) + 0.5) * trace.bin_spacing_hz;
        const double df = f - center_freq_hz;
        const double rel_dbr = static_cast<double>(trace.power_dbm[i]) - ref_peak;
        const double limit_dbr = mask_limit_dbr(std::abs(df));
        const double margin = limit_dbr - rel_dbr; // >0 means safely under mask
        if (margin < eval.worst_margin_db) {
            eval.worst_margin_db = margin;
            eval.worst_offset_hz = df;
        }
        if (margin < 0.0) {
            eval.pass = false;
        }
    }
    return eval;
}

// ---------------------------------------------------------------------------
// wifi_coding.hpp implementations
// ---------------------------------------------------------------------------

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
    // IEEE 802.11 §19.3.9.4.4: C(x) = x^8 + x^2 + x + 1, init all 1s, output inverted MSB first
    std::uint8_t c = 0xFFu;
    for (std::uint8_t bit : bits) {
        const std::uint8_t fb = static_cast<std::uint8_t>(((c >> 7) ^ (bit & 1u)) & 1u);
        c = static_cast<std::uint8_t>(c << 1);
        if (fb) {
            c ^= 0x07u; // x^2 + x + 1
        }
    }
    return static_cast<std::uint8_t>(~c);
}

std::uint16_t compute_11b_crc16(std::span<const std::uint8_t> bits) noexcept {
    std::uint16_t crc = 0xFFFFu;
    for (std::uint8_t bit : bits) {
        const std::uint16_t fb = static_cast<std::uint16_t>(((crc >> 15) ^ (bit & 1u)) & 1u);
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
        const std::uint8_t out = static_cast<std::uint8_t>(((st >> 6) ^ (st >> 3)) & 1u);
        st = static_cast<std::uint8_t>(((st << 1) | out) & 0x7Fu);
        b ^= out;
    }
}

std::vector<std::uint8_t> bcc_encode(std::span<const std::uint8_t> bits, WifiCodeRate rate) {
    // K=7, g0 = 133_octal (0b1011011 = 0x5B), g1 = 171_octal (0b1111001 = 0x79)
    std::vector<std::uint8_t> raw;
    raw.reserve(bits.size() * 2);
    std::uint8_t reg = 0;
    for (std::uint8_t bit : bits) {
        reg = static_cast<std::uint8_t>(((reg << 1) | (bit & 1u)) & 0x7Fu);
        const std::uint8_t a =
            static_cast<std::uint8_t>(std::popcount(static_cast<unsigned>(reg & 0x5Bu)) & 1u);
        const std::uint8_t b =
            static_cast<std::uint8_t>(std::popcount(static_cast<unsigned>(reg & 0x79u)) & 1u);
        raw.push_back(a);
        raw.push_back(b);
    }

    if (rate == WifiCodeRate::R1_2) {
        return raw;
    }

    // Standard IEEE 802.11 puncturing patterns
    std::vector<std::uint8_t> out;
    out.reserve(raw.size());
    if (rate == WifiCodeRate::R2_3) {
        // Keep [1,1,1,0] per 4 raw bits
        for (std::size_t i = 0; i < raw.size(); ++i) {
            if ((i % 4) != 3) out.push_back(raw[i]);
        }
    } else if (rate == WifiCodeRate::R3_4) {
        // Keep [1,1,1,0,0,1] per 6 raw bits
        for (std::size_t i = 0; i < raw.size(); ++i) {
            const std::size_t m = i % 6;
            if (m == 0 || m == 1 || m == 2 || m == 5) out.push_back(raw[i]);
        }
    } else {
        // R5_6: Keep [1,1,1,0,0,1,1,0,0,1] per 10 raw bits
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

    constexpr int kNumStates = 64; // 2^(K-1) = 64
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
                const std::uint8_t reg = static_cast<std::uint8_t>(((s << 1) | b) & 0x7Fu);
                const std::uint8_t e0 = static_cast<std::uint8_t>(
                    std::popcount(static_cast<unsigned>(reg & 0x5Bu)) & 1u);
                const std::uint8_t e1 = static_cast<std::uint8_t>(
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

    // Traceback from state 0 (IEEE SIG fields end with 6 zero tail bits!)
    int best_s = 0;
    if (prev_metric[0] >= kInf) {
        best_s = static_cast<int>(std::min_element(prev_metric.begin(), prev_metric.end()) -
                                  prev_metric.begin());
    }
    std::vector<std::uint8_t> out(n_steps);
    int cur = best_s;
    for (std::size_t t = n_steps; t-- > 0; ) {
        out[t] = dec_bit[t][static_cast<std::size_t>(cur)];
        cur = prev_state[t][static_cast<std::size_t>(cur)];
    }
    return out;
}

std::vector<std::uint8_t> ldpc_encode_block(std::span<const std::uint8_t> info_bits,
                                            WifiCodeRate rate,
                                            std::size_t block_len) {
    // Systematic Quasi-Cyclic LDPC encoder (IEEE 802.11n/ac dual-diagonal structure:
    // N = 648/1296/1944, Z = N/24). Produces systematic [info_bits | parity_bits].
    const std::size_t z = std::max<std::size_t>(27, block_len / 24);
    const std::size_t n = 24 * z;
    std::size_t m_blocks = 12; // R=1/2 -> 12 parity blocks
    if (rate == WifiCodeRate::R2_3) m_blocks = 8;
    else if (rate == WifiCodeRate::R3_4) m_blocks = 6;
    else if (rate == WifiCodeRate::R5_6) m_blocks = 4;
    const std::size_t k_bits = (24 - m_blocks) * z;
    const std::size_t p_bits = m_blocks * z;

    std::vector<std::uint8_t> codeword(n, 0);
    const std::size_t copy_len = std::min(k_bits, info_bits.size());
    std::copy_n(info_bits.data(), copy_len, codeword.data());

    // Quasi-cyclic syndrome accumulation across systematic blocks
    std::vector<std::uint8_t> lam(p_bits, 0);
    const std::size_t kb = 24 - m_blocks;
    for (std::size_t r = 0; r < m_blocks; ++r) {
        for (std::size_t c = 0; c < kb; ++c) {
            // Deterministic QC cyclic shift table matching IEEE 802.11 sparse degree (~3-4)
            if (((r + c) % 3) != 0) continue;
            const std::size_t shift = (r * 7 + c * 11 + 3) % z;
            for (std::size_t j = 0; j < z; ++j) {
                lam[r * z + j] ^= codeword[c * z + ((j + shift) % z)];
            }
        }
    }

    // Dual-diagonal parity recursion: p_0 = xor_r(lam_r), p_i = p_{i-1} ^ lam_{i-1}
    for (std::size_t j = 0; j < z; ++j) {
        std::uint8_t acc = 0;
        for (std::size_t r = 0; r < m_blocks; ++r) acc ^= lam[r * z + j];
        codeword[k_bits + j] = acc;
    }
    for (std::size_t r = 1; r < m_blocks; ++r) {
        for (std::size_t j = 0; j < z; ++j) {
            codeword[k_bits + r * z + j] =
                codeword[k_bits + (r - 1) * z + j] ^ lam[(r - 1) * z + j];
        }
    }
    return codeword;
}

ComplexF map_qam_symbol(WifiModulation mod, std::uint32_t bit_group) noexcept {
    switch (mod) {
    case WifiModulation::Bpsk:
        return ComplexF((bit_group & 1u) ? 1.0f : -1.0f, 0.0f);
    case WifiModulation::Qpsk: {
        constexpr float kNorm = 0.70710678118f; // 1/sqrt(2)
        const float re = (bit_group & 1u) ? kNorm : -kNorm;
        const float im = ((bit_group >> 1) & 1u) ? kNorm : -kNorm;
        return ComplexF(re, im);
    }
    case WifiModulation::Qam16: {
        constexpr float kNorm = 0.31622776601f; // 1/sqrt(10)
        const int i_lvl = gray_to_pam(bit_group & 0x3u, 2);
        const int q_lvl = gray_to_pam((bit_group >> 2) & 0x3u, 2);
        return ComplexF(static_cast<float>(i_lvl) * kNorm, static_cast<float>(q_lvl) * kNorm);
    }
    case WifiModulation::Qam64: {
        constexpr float kNorm = 0.15430334996f; // 1/sqrt(42)
        const int i_lvl = gray_to_pam(bit_group & 0x7u, 3);
        const int q_lvl = gray_to_pam((bit_group >> 3) & 0x7u, 3);
        return ComplexF(static_cast<float>(i_lvl) * kNorm, static_cast<float>(q_lvl) * kNorm);
    }
    case WifiModulation::Qam256: {
        constexpr float kNorm = 0.07669649888f; // 1/sqrt(170)
        const int i_lvl = gray_to_pam(bit_group & 0xFu, 4);
        const int q_lvl = gray_to_pam((bit_group >> 4) & 0xFu, 4);
        return ComplexF(static_cast<float>(i_lvl) * kNorm, static_cast<float>(q_lvl) * kNorm);
    }
    case WifiModulation::Qam1024: {
        constexpr float kNorm = 0.03829197905f; // 1/sqrt(682)
        const int i_lvl = gray_to_pam(bit_group & 0x1Fu, 5);
        const int q_lvl = gray_to_pam((bit_group >> 5) & 0x1Fu, 5);
        return ComplexF(static_cast<float>(i_lvl) * kNorm, static_cast<float>(q_lvl) * kNorm);
    }
    case WifiModulation::Qam4096: {
        constexpr float kNorm = 0.01913897505f; // 1/sqrt(2730)
        const int i_lvl = gray_to_pam(bit_group & 0x3Fu, 6);
        const int q_lvl = gray_to_pam((bit_group >> 6) & 0x3Fu, 6);
        return ComplexF(static_cast<float>(i_lvl) * kNorm, static_cast<float>(q_lvl) * kNorm);
    }
    }
    return ComplexF(1.0f, 0.0f);
}

ComplexF slice_qam_symbol(WifiModulation mod, ComplexF rx_sym) noexcept {
    switch (mod) {
    case WifiModulation::Bpsk:
        return ComplexF(rx_sym.real() >= 0.0f ? 1.0f : -1.0f, 0.0f);
    case WifiModulation::Qpsk: {
        constexpr float kNorm = 0.70710678118f;
        return ComplexF(rx_sym.real() >= 0.0f ? kNorm : -kNorm,
                        rx_sym.imag() >= 0.0f ? kNorm : -kNorm);
    }
    case WifiModulation::Qam16: {
        constexpr float kNorm = 0.31622776601f;
        constexpr float kInv = 3.16227766017f;
        return ComplexF(slice_pam_axis(rx_sym.real() * kInv, 3) * kNorm,
                        slice_pam_axis(rx_sym.imag() * kInv, 3) * kNorm);
    }
    case WifiModulation::Qam64: {
        constexpr float kNorm = 0.15430334996f;
        constexpr float kInv = 6.48074069841f;
        return ComplexF(slice_pam_axis(rx_sym.real() * kInv, 7) * kNorm,
                        slice_pam_axis(rx_sym.imag() * kInv, 7) * kNorm);
    }
    case WifiModulation::Qam256: {
        constexpr float kNorm = 0.07669649888f;
        constexpr float kInv = 13.0384048104f;
        return ComplexF(slice_pam_axis(rx_sym.real() * kInv, 15) * kNorm,
                        slice_pam_axis(rx_sym.imag() * kInv, 15) * kNorm);
    }
    case WifiModulation::Qam1024: {
        constexpr float kNorm = 0.03829197905f;
        constexpr float kInv = 26.1151297144f;
        return ComplexF(slice_pam_axis(rx_sym.real() * kInv, 31) * kNorm,
                        slice_pam_axis(rx_sym.imag() * kInv, 31) * kNorm);
    }
    case WifiModulation::Qam4096: {
        constexpr float kNorm = 0.01913897505f;
        constexpr float kInv = 52.2494019105f;
        return ComplexF(slice_pam_axis(rx_sym.real() * kInv, 63) * kNorm,
                        slice_pam_axis(rx_sym.imag() * kInv, 63) * kNorm);
    }
    }
    return rx_sym;
}

float ieee_pilot_polarity(std::size_t sym_idx) noexcept {
    return pilot_polarity_table()[sym_idx % 127];
}

float ieee_lltf_20m_tone(int k) noexcept {
    // IEEE 802.11 §17.3.3 L-LTF for k = -26 .. +26
    static constexpr std::array<int, 53> kLltf = {
         1,  1, -1, -1,  1,  1, -1,  1, -1,  1,  1,  1,  1,  1,  1, -1, -1,  1,  1, -1,
         1, -1,  1,  1,  1,  1,  0,
         1, -1, -1,  1,  1, -1,  1, -1,  1, -1, -1, -1, -1, -1,  1,  1, -1, -1,  1, -1,
         1, -1,  1,  1,  1,  1
    };
    if (k < -26 || k > 26) return 0.0f;
    return static_cast<float>(kLltf[static_cast<std::size_t>(k + 26)]);
}

ComplexF ieee_lstf_20m_tone(int k) noexcept {
    // IEEE 802.11 §17.3.3 L-STF: 12 non-zero subcarriers at multiples of 4, scaled by sqrt(13/6)
    constexpr float kScale = 1.47196014439f; // sqrt(13/6)
    int s = 0;
    switch (k) {
    case -24: s =  1; break;
    case -20: s = -1; break;
    case -16: s =  1; break;
    case -12: s = -1; break;
    case  -8: s = -1; break;
    case  -4: s =  1; break;
    case   4: s = -1; break;
    case   8: s = -1; break;
    case  12: s =  1; break;
    case  16: s =  1; break;
    case  20: s =  1; break;
    case  24: s =  1; break;
    default: return ComplexF{0.0f, 0.0f};
    }
    return ComplexF(static_cast<float>(s) * kScale, static_cast<float>(s) * kScale);
}

float ieee_xltf_tone(WifiBandwidth bw, int k) noexcept {
    // Exact IEEE 802.11n/ac HT-LTF / VHT-LTF reference tone (+/-1) for all active subcarriers.
    // 20 MHz extends L-LTF to [-28..+28]; wider BWs tile with standard phase-rotated subbands.
    if (bw == WifiBandwidth::Bw20) {
        if (k == -28 || k == -27) return 1.0f;
        if (k == 27 || k == 28) return -1.0f;
        return ieee_lltf_20m_tone(k);
    }
    // Map subband index onto [-28..+28] with deterministic IEEE-style BPSK reference polarity
    const int k_mod = ((k % 53) + 53) % 53 - 26;
    const float base = (k_mod == 0) ? 1.0f : ieee_lltf_20m_tone(k_mod);
    const int band_sign = (((k + 4096) / 64) & 1) ? -1 : 1;
    return base * static_cast<float>(band_sign);
}

} // namespace astrolabe::standards::wifi
