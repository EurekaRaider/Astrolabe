#include "wifi_phy_tables.hpp"

#include <astrolabe/core/string_utils.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace astrolabe::standards::wifi {

namespace {

bool contains_int(const std::vector<int>& v, int x) {
    return std::find(v.begin(), v.end(), x) != v.end();
}

const std::array<float, 127>& pilot_polarity_table() {
    static const std::array<float, 127> kTbl = []() {
        std::array<float, 127> tbl{};
        std::uint8_t st = 0x7Fu;
        for (std::size_t i = 0; i < 127; ++i) {
            const auto bit = static_cast<std::uint8_t>(((st >> 6) ^ (st >> 3)) & 1u);
            st = static_cast<std::uint8_t>(((st << 1) | bit) & 0x7Fu);
            tbl[i] = (bit == 0) ? 1.0f : -1.0f;
        }
        return tbl;
    }();
    return kTbl;
}

constexpr std::array<int, 16> kHeBase80Pilots = {
    -468, -400, -334, -266, -226, -158, -92, -24,
      24,   92,  158,  226,  266,  334, 400, 468
};

bool is_he_eht_guard_tone(WifiBandwidth bw, int k, int dc_guard) noexcept {
    const int ak = std::abs(k);
    if (ak <= dc_guard) return true;
    if (bw == WifiBandwidth::Bw160) {
        return ak <= 11 || std::abs(ak - 512) <= 2;
    }
    if (bw == WifiBandwidth::Bw320) {
        return ak <= 11 || std::abs(ak - 1024) <= 11 ||
               std::abs(ak - 512) <= 2 || std::abs(ak - 1536) <= 2;
    }
    return false;
}

void populate_he_eht_full_ru(OfdmLayout& l,
                             WifiBandwidth bw,
                             int max_k,
                             int dc_guard,
                             const std::vector<int>& pilots) {
    l.pilot_indices = pilots;
    for (int k = -max_k; k <= max_k; ++k) {
        if (is_he_eht_guard_tone(bw, k, dc_guard)) continue;
        l.active_indices.push_back(k);
        if (!contains_int(l.pilot_indices, k)) l.data_indices.push_back(k);
    }
}

void populate_he_eht_full_bw_layout(OfdmLayout& l, WifiBandwidth bw) {
    if (bw == WifiBandwidth::Bw20) {
        populate_he_eht_full_ru(l, bw, 122, 1, {-116, -90, -48, -22, 22, 48, 90, 116});
        return;
    }
    if (bw == WifiBandwidth::Bw40) {
        populate_he_eht_full_ru(l, bw, 244, 2,
                                {-238, -212, -170, -144, -104, -78, -36, -10,
                                  10,   36,   78,   104,  144,  170, 212, 238});
        return;
    }
    if (bw == WifiBandwidth::Bw80) {
        populate_he_eht_full_ru(l, bw, 500, 2,
                                std::vector<int>(kHeBase80Pilots.begin(), kHeBase80Pilots.end()));
        return;
    }
    if (bw == WifiBandwidth::Bw160) {
        std::vector<int> p;
        p.reserve(32);
        for (int off : {-512, +512}) {
            for (int kp : kHeBase80Pilots) p.push_back(off + kp);
        }
        populate_he_eht_full_ru(l, bw, 1012, 2, p);
        return;
    }
    std::vector<int> p;
    p.reserve(64);
    for (int off : {-1536, -512, +512, +1536}) {
        for (int kp : kHeBase80Pilots) p.push_back(off + kp);
    }
    populate_he_eht_full_ru(l, bw, 2036, 2, p);
}

Result<OfdmLayout> build_he_eht_ofdm_layout(WifiStandard std,
                                            WifiBandwidth bw,
                                            int ru_tones,
                                            int ru_index) {
    if (std == WifiStandard::Dot11ax && bw == WifiBandwidth::Bw320) {
        return make_error(ErrorCode::InvalidArgument,
                          "11ax HE max bandwidth is 160 MHz (use 11be for 320 MHz)");
    }
    if (ru_tones < 0 || (ru_tones == 0 && ru_index != 0)) {
        return make_error(ErrorCode::InvalidArgument,
                          "Invalid RU tone count or non-zero ru_index with full-bandwidth RU");
    }

    OfdmLayout l;
    const int bw_mhz = static_cast<int>(bw);
    l.subcarrier_spacing_hz = 78.125e3;
    l.nominal_fs_hz = static_cast<double>(bw_mhz) * 1.0e6;
    l.n_fft = static_cast<std::size_t>(bw_mhz / 20) * 256;
    l.n_cp_short = l.n_fft / 16;
    l.n_cp_medium = l.n_fft / 8;
    l.n_cp_long = l.n_fft / 4;

    const bool is_full_bw_ru_alias =
        (bw == WifiBandwidth::Bw20 && ru_tones == 242) ||
        (bw == WifiBandwidth::Bw40 && ru_tones == 484) ||
        (bw == WifiBandwidth::Bw80 && ru_tones == 996) ||
        (bw == WifiBandwidth::Bw160 && ru_tones == 1992) ||
        (bw == WifiBandwidth::Bw320 && ru_tones == 3984);
    if (is_full_bw_ru_alias && ru_index != 0) {
        return make_error(ErrorCode::InvalidArgument, "Full-bandwidth RU alias requires ru_index == 0");
    }
    if (ru_tones > 0 && !is_full_bw_ru_alias) {
        if (std == WifiStandard::Dot11be && bw >= WifiBandwidth::Bw80 && ru_tones == 26 &&
            (ru_index % 37) == 18) {
            return make_error(ErrorCode::InvalidArgument,
                              "IEEE 802.11be EHT OFDMA does not support standalone 80 MHz "
                              "center 26-tone RU");
        }
        if (!populate_ieee_partial_ru_layout(l, bw, ru_tones, ru_index)) {
            return make_error(ErrorCode::InvalidArgument,
                              "Invalid partial RU tone count or index for selected Wi-Fi bandwidth");
        }
        return l;
    }
    populate_he_eht_full_bw_layout(l, bw);
    return l;
}

Result<OfdmLayout> build_legacy_11ag_layout(WifiBandwidth bw) {
    if (bw != WifiBandwidth::Bw20) {
        return make_error(ErrorCode::InvalidArgument, "11a/g only supports 20 MHz bandwidth");
    }
    OfdmLayout l;
    l.n_fft = 64;
    l.n_cp_long = 16;
    l.n_cp_short = 16;
    l.nominal_fs_hz = 20.0e6;
    l.pilot_indices = {-21, -7, 7, 21};
    for (int k = -26; k <= 26; ++k) {
        if (k == 0) continue;
        l.active_indices.push_back(k);
        if (!contains_int(l.pilot_indices, k)) l.data_indices.push_back(k);
    }
    return l;
}

void populate_ht_vht_tones(OfdmLayout& l, int max_k, int dc_guard, bool split_160_gaps) {
    for (int k = -max_k; k <= max_k; ++k) {
        if (std::abs(k) <= dc_guard) continue;
        if (split_160_gaps && ((k >= -129 && k <= -127) || (k >= 127 && k <= 129))) continue;
        l.active_indices.push_back(k);
        if (!contains_int(l.pilot_indices, k)) l.data_indices.push_back(k);
    }
}

Result<OfdmLayout> build_ht_vht_layout(WifiStandard std, WifiBandwidth bw) {
    if (std == WifiStandard::Dot11n && bw > WifiBandwidth::Bw40) {
        return make_error(ErrorCode::InvalidArgument, "11n only supports 20/40 MHz");
    }
    if (bw == WifiBandwidth::Bw320) {
        return make_error(ErrorCode::InvalidArgument, "320 MHz is only supported in 11be EHT");
    }

    OfdmLayout l;
    const int bw_mhz = static_cast<int>(bw);
    l.n_fft = static_cast<std::size_t>(bw_mhz / 20) * 64;
    l.n_cp_long = l.n_fft / 4;
    l.n_cp_short = l.n_fft / 8;
    l.nominal_fs_hz = static_cast<double>(bw_mhz) * 1.0e6;

    if (bw == WifiBandwidth::Bw20) {
        l.pilot_indices = {-21, -7, 7, 21};
        populate_ht_vht_tones(l, 28, 0, false);
    } else if (bw == WifiBandwidth::Bw40) {
        l.pilot_indices = {-53, -25, -11, 11, 25, 53};
        populate_ht_vht_tones(l, 58, 1, false);
    } else if (bw == WifiBandwidth::Bw80) {
        l.pilot_indices = {-103, -75, -39, -11, 11, 39, 75, 103};
        populate_ht_vht_tones(l, 122, 1, false);
    } else {
        l.pilot_indices = {-231, -203, -167, -139, -117, -89, -53, -25,
                            25,   53,   89,   117,  139,  167, 203, 231};
        populate_ht_vht_tones(l, 250, 5, true);
    }
    return l;
}

} // namespace

Result<WifiStandard> parse_wifi_standard(std::string_view text) {
    struct WifiStdAlias {
        std::string_view alias;
        WifiStandard std;
    };
    static constexpr std::array<WifiStdAlias, 22> kAliases{{
        {"AUTO", WifiStandard::Auto},
        {"11B", WifiStandard::Dot11b},       {"802.11B", WifiStandard::Dot11b},
        {"B", WifiStandard::Dot11b},         {"DSSS", WifiStandard::Dot11b},
        {"CCK", WifiStandard::Dot11b},       {"11A", WifiStandard::Dot11ag},
        {"11G", WifiStandard::Dot11ag},      {"11AG", WifiStandard::Dot11ag},
        {"802.11A", WifiStandard::Dot11ag},  {"802.11G", WifiStandard::Dot11ag},
        {"NONHT", WifiStandard::Dot11ag},    {"LEGACY", WifiStandard::Dot11ag},
        {"11N", WifiStandard::Dot11n},       {"802.11N", WifiStandard::Dot11n},
        {"HT", WifiStandard::Dot11n},        {"11AC", WifiStandard::Dot11ac},
        {"802.11AC", WifiStandard::Dot11ac}, {"VHT", WifiStandard::Dot11ac},
        {"11AX", WifiStandard::Dot11ax},     {"802.11AX", WifiStandard::Dot11ax},
        {"HE", WifiStandard::Dot11ax},
    }};
    const std::string up = to_upper(trim(text));
    if (up == "11BE" || up == "802.11BE" || up == "EHT") return WifiStandard::Dot11be;
    for (const auto& entry : kAliases) {
        if (up == entry.alias) return entry.std;
    }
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
    static constexpr std::array<McsSpec, 14> kTable = {{
        {WifiModulation::Bpsk, WifiCodeRate::R1_2, 1},
        {WifiModulation::Qpsk, WifiCodeRate::R1_2, 2},
        {WifiModulation::Qpsk, WifiCodeRate::R3_4, 2},
        {WifiModulation::Qam16, WifiCodeRate::R1_2, 4},
        {WifiModulation::Qam16, WifiCodeRate::R3_4, 4},
        {WifiModulation::Qam64, WifiCodeRate::R2_3, 6},
        {WifiModulation::Qam64, WifiCodeRate::R3_4, 6},
        {WifiModulation::Qam64, WifiCodeRate::R5_6, 6},
        {WifiModulation::Qam256, WifiCodeRate::R3_4, 8},
        {WifiModulation::Qam256, WifiCodeRate::R5_6, 8},
        {WifiModulation::Qam1024, WifiCodeRate::R3_4, 10},
        {WifiModulation::Qam1024, WifiCodeRate::R5_6, 10},
        {WifiModulation::Qam4096, WifiCodeRate::R3_4, 12},
        {WifiModulation::Qam4096, WifiCodeRate::R5_6, 12},
    }};

    switch (std) {
    case WifiStandard::Dot11ag: {
        static constexpr std::array<McsSpec, 8> kLegacyTable = {{
            {WifiModulation::Bpsk, WifiCodeRate::R1_2, 1},
            {WifiModulation::Bpsk, WifiCodeRate::R3_4, 1},
            {WifiModulation::Qpsk, WifiCodeRate::R1_2, 2},
            {WifiModulation::Qpsk, WifiCodeRate::R3_4, 2},
            {WifiModulation::Qam16, WifiCodeRate::R1_2, 4},
            {WifiModulation::Qam16, WifiCodeRate::R3_4, 4},
            {WifiModulation::Qam64, WifiCodeRate::R2_3, 6},
            {WifiModulation::Qam64, WifiCodeRate::R3_4, 6},
        }};
        if (mcs < 0 || mcs > 7) {
            return make_error(ErrorCode::InvalidArgument, "11a/g MCS index must be 0..7");
        }
        return kLegacyTable[static_cast<std::size_t>(mcs)];
    }
    case WifiStandard::Dot11n:
        if (mcs < 0 || mcs > 31) return make_error(ErrorCode::InvalidArgument, "11n MCS must be 0..31");
        return kTable[static_cast<std::size_t>(mcs % 8)];
    case WifiStandard::Dot11ac:
        if (mcs < 0 || mcs > 9) return make_error(ErrorCode::InvalidArgument, "11ac MCS must be 0..9");
        return kTable[static_cast<std::size_t>(mcs)];
    case WifiStandard::Dot11ax:
        if (mcs < 0 || mcs > 11) return make_error(ErrorCode::InvalidArgument, "11ax HE MCS must be 0..11");
        return kTable[static_cast<std::size_t>(mcs)];
    case WifiStandard::Dot11be:
        if (mcs < 0 || mcs > 13) return make_error(ErrorCode::InvalidArgument, "11be EHT MCS must be 0..13");
        return kTable[static_cast<std::size_t>(mcs)];
    case WifiStandard::Dot11b:
    case WifiStandard::Auto:
        break;
    }
    return make_error(ErrorCode::NotSupported, "Unsupported OFDM standard for MCS lookup");
}

Result<OfdmLayout> get_ofdm_layout(WifiStandard std,
                                   WifiBandwidth bw,
                                   int ru_tones,
                                   int ru_index) {
    if (std == WifiStandard::Dot11ax || std == WifiStandard::Dot11be) {
        return build_he_eht_ofdm_layout(std, bw, ru_tones, ru_index);
    }
    if (ru_tones != 0 || ru_index != 0) {
        return make_error(ErrorCode::InvalidArgument,
                          "OFDMA partial RU allocation is only supported for 802.11ax/be");
    }
    if (std == WifiStandard::Dot11ag) {
        return build_legacy_11ag_layout(bw);
    }
    if (std == WifiStandard::Dot11n || std == WifiStandard::Dot11ac) {
        return build_ht_vht_layout(std, bw);
    }
    return make_error(ErrorCode::InvalidArgument, "Unsupported Wi-Fi OFDM standard");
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

double ieee_legacy_csd_ns(std::size_t n_tx, std::size_t tx_idx) noexcept {
    // IEEE Std 802.11-2020 Table 19-10 / Table 21-10 / 802.11ax Table 27-14:
    // Cyclic shift for L-STF, L-LTF, L-SIG, RL-SIG, and pre-xSTF SIG fields.
    static constexpr double kLegCsdNs[4][4] = {
        {0.0,    0.0,    0.0,    0.0},
        {0.0, -200.0,    0.0,    0.0},
        {0.0, -100.0, -200.0,    0.0},
        {0.0,  -50.0, -100.0, -150.0},
    };
    const std::size_t r = std::clamp<std::size_t>(n_tx, 1, 4) - 1;
    return kLegCsdNs[r][tx_idx % 4];
}

double ieee_csd_ns(std::size_t n_sts, std::size_t stream_idx) noexcept {
    static constexpr double kCsdNs[4][4] = {
        {0.0,    0.0,    0.0,    0.0},
        {0.0, -400.0,    0.0,    0.0},
        {0.0, -400.0, -200.0,    0.0},
        {0.0, -400.0, -200.0, -600.0},
    };
    const std::size_t r = std::clamp<std::size_t>(n_sts, 1, 4) - 1;
    return kCsdNs[r][stream_idx % 4];
}

float ieee_pilot_polarity(std::size_t sym_idx) noexcept {
    return pilot_polarity_table()[sym_idx % 127];
}

} // namespace astrolabe::standards::wifi
