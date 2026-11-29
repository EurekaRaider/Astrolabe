#include "wifi_coding.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace astrolabe::standards::wifi {

namespace {

constexpr std::array<int, 26> kLltfLeft = {
     1,  1, -1, -1,  1,  1, -1,  1, -1,  1,  1,  1,  1,
     1,  1, -1, -1,  1,  1, -1,  1, -1,  1,  1,  1,  1
};

constexpr std::array<int, 26> kLltfRight = {
     1, -1, -1,  1,  1, -1,  1, -1,  1, -1, -1, -1, -1,
    -1,  1,  1, -1, -1,  1, -1,  1, -1,  1,  1,  1,  1
};

// IEEE Std 802.11ax-2021 §27.3.11.10 4x HE-LTF 242-tone sequence ([-122..-2] and [+2..+122])
constexpr std::array<int, 242> kHeLtf242 = {
    // Lower 121 active subcarriers (-122 .. -2)
     1, -1,  1, -1,  1, -1,  1,  1,  1, -1,  1,  1,  1, -1, -1,
     1, -1, -1, -1, -1, -1,  1,  1, -1, -1, -1, -1, -1,  1,  1,
     1,  1, -1,  1,  1,  1,  1, -1,  1,  1, -1,  1,  1, -1, -1,
    -1, -1, -1,  1,  1,  1,  1,  1,  1, -1, -1, -1, -1, -1, -1,
    -1,  1,  1,  1,  1,  1, -1,  1, -1, -1, -1,  1,  1, -1,  1,
    -1, -1,  1, -1,  1,  1,  1,  1,  1,  1,  1, -1, -1,  1,  1,
     1,  1,  1, -1, -1, -1, -1,  1, -1, -1, -1,  1, -1,  1,  1,
     1,  1,  1,  1, -1, -1,  1, -1,  1, -1, -1, -1, -1,  1,  1,
    -1,
    // Upper 121 active subcarriers (+2 .. +122)
     1,  1,  1,  1,  1, -1, -1,  1,  1, -1,  1,  1,  1,  1, -1,
     1,  1,  1, -1,  1, -1, -1, -1, -1,  1, -1,  1, -1,  1,  1,
     1,  1, -1, -1, -1, -1, -1,  1,  1,  1,  1,  1, -1, -1, -1,
     1,  1,  1,  1, -1, -1, -1, -1, -1, -1,  1,  1,  1,  1,  1,
     1, -1,  1,  1,  1, -1, -1,  1, -1,  1,  1, -1,  1,  1,  1,
     1,  1, -1,  1,  1, -1, -1, -1,  1,  1,  1, -1,  1, -1, -1,
    -1, -1,  1,  1,  1,  1, -1, -1,  1,  1,  1, -1,  1, -1, -1,
    -1,  1,  1,  1, -1,  1,  1, -1,  1,  1,  1, -1,  1, -1, -1,
     1
};

// IEEE 802.11 Golay complementary base pair (Ga32, Gb32) and recursive Rudin-Shapiro / Golay
// expansion: A_{2N} = [A_N, B_N], B_{2N} = [A_N, -B_N]. By Golay's identity
// |A(e^{jw})|^2 + |B(e^{jw})|^2 = 2*N, every expanded sequence has provably <= 3.01 dB PAPR!
// Note: HT-LTF (20/40M), VHT-LTF (20/40/80/160M), and 20 MHz 4x HE-LTF (kHeLtf242) use verbatim
// IEEE tables; 2x HE/EHT-LTF and >=40 MHz 4x HE/EHT-LTF use standalone Golay complementary
// sequences (TODO(wifi-ota): drop in paywalled Eq. 27-70..27-74 literal arrays if bench-testing
// against third-party 40/80MHz 11ax silicon).
constexpr std::array<int, 32> kGolayGa32 = {
     1,  1,  1, -1,  1,  1, -1,  1,  1,  1,  1, -1, -1,  1, -1,  1,
     1,  1,  1, -1,  1,  1, -1,  1, -1, -1, -1,  1, -1,  1, -1,  1
};
constexpr std::array<int, 32> kGolayGb32 = {
     1,  1,  1, -1,  1,  1, -1,  1, -1, -1, -1,  1,  1, -1,  1, -1,
     1,  1,  1, -1,  1,  1, -1,  1,  1,  1,  1, -1,  1, -1,  1, -1
};

constexpr int golay_seq(std::size_t len, std::size_t idx, bool is_b = false) noexcept {
    if (len <= 32) {
        return is_b ? kGolayGb32[idx & 31u] : kGolayGa32[idx & 31u];
    }
    const std::size_t half = len / 2;
    if (idx < half) {
        return golay_seq(half, idx, false);
    }
    const int v = golay_seq(half, idx - half, true);
    return is_b ? -v : v;
}

float ht_vht_ltf_20m(int k) noexcept {
    // IEEE Std 802.11-2020 Eq. 19-22: HTLTF_{-28,28}
    if (k == -28 || k == -27) return 1.0f;
    if (k >= -26 && k <= -1) return static_cast<float>(kLltfLeft[static_cast<std::size_t>(k + 26)]);
    if (k >= 1 && k <= 26) return static_cast<float>(kLltfRight[static_cast<std::size_t>(k - 1)]);
    if (k == 27 || k == 28) return -1.0f;
    return 1.0f;
}

float ht_vht_ltf_40m(int k) noexcept {
    // IEEE Std 802.11-2020 Eq. 19-23: HTLTF_{-58,58}
    static constexpr std::array<int, 4> kNegInner = {-1, -1, -1, 1};
    static constexpr std::array<int, 4> kPosInner = {-1,  1,  1, -1};
    if (k >= -58 && k <= -33) return static_cast<float>(kLltfLeft[static_cast<std::size_t>(k + 58)]);
    if (k == -32) return 1.0f;
    if (k >= -31 && k <= -6) return static_cast<float>(kLltfRight[static_cast<std::size_t>(k + 31)]);
    if (k >= -5 && k <= -2) return static_cast<float>(kNegInner[static_cast<std::size_t>(k + 5)]);
    if (k >= 2 && k <= 5) return static_cast<float>(kPosInner[static_cast<std::size_t>(k - 2)]);
    if (k >= 6 && k <= 31) return static_cast<float>(kLltfLeft[static_cast<std::size_t>(k - 6)]);
    if (k == 32) return 1.0f;
    if (k >= 33 && k <= 58) return static_cast<float>(kLltfRight[static_cast<std::size_t>(k - 33)]);
    return 1.0f;
}

float vht_ltf_80m(int k) noexcept {
    // IEEE Std 802.11-2020 Eq. 21-26: VHTLTF_{-122,122}
    static constexpr std::array<int, 11> kNegBridge = {-1, -1, -1, 1, 1, -1, 1, -1, 1, 1, -1};
    static constexpr std::array<int, 4> kNegDcAdj = {1, -1, 1, -1};
    static constexpr std::array<int, 4> kPosDcAdj = {-1, 1, -1, 1};
    static constexpr std::array<int, 11> kPosBridge = {1, 1, -1, 1, -1, 1, -1, 1, -1, 1, 1};

    if (k >= -122 && k <= -97) return static_cast<float>(kLltfLeft[static_cast<std::size_t>(k + 122)]);
    if (k == -96) return 1.0f;
    if (k >= -95 && k <= -70) return static_cast<float>(kLltfRight[static_cast<std::size_t>(k + 95)]);
    if (k >= -69 && k <= -59) return static_cast<float>(kNegBridge[static_cast<std::size_t>(k + 69)]);
    if (k >= -58 && k <= -33) return static_cast<float>(kLltfLeft[static_cast<std::size_t>(k + 58)]);
    if (k == -32) return 1.0f;
    if (k >= -31 && k <= -6) return static_cast<float>(kLltfRight[static_cast<std::size_t>(k + 31)]);
    if (k >= -5 && k <= -2) return static_cast<float>(kNegDcAdj[static_cast<std::size_t>(k + 5)]);
    if (k >= 2 && k <= 5) return static_cast<float>(kPosDcAdj[static_cast<std::size_t>(k - 2)]);
    if (k >= 6 && k <= 31) return static_cast<float>(kLltfLeft[static_cast<std::size_t>(k - 6)]);
    if (k == 32) return 1.0f;
    if (k >= 33 && k <= 58) return static_cast<float>(kLltfRight[static_cast<std::size_t>(k - 33)]);
    if (k >= 59 && k <= 69) return static_cast<float>(kPosBridge[static_cast<std::size_t>(k - 59)]);
    if (k >= 70 && k <= 95) return static_cast<float>(kLltfLeft[static_cast<std::size_t>(k - 70)]);
    if (k == 96) return 1.0f;
    if (k >= 97 && k <= 122) return static_cast<float>(kLltfRight[static_cast<std::size_t>(k - 97)]);
    return 1.0f;
}

float he_ltf_484_4x(int k) noexcept {
    if (k >= -244 && k <= -3) {
        return static_cast<float>(golay_seq(512, static_cast<std::size_t>(k + 244), false));
    }
    if (k >= 3 && k <= 244) {
        return static_cast<float>(golay_seq(512, static_cast<std::size_t>(256 + (k - 3)), false));
    }
    return 1.0f;
}

float he_ltf_996_4x(int k) noexcept {
    if (k >= -500 && k <= -3) {
        return static_cast<float>(golay_seq(1024, static_cast<std::size_t>(k + 500), false));
    }
    if (k >= 3 && k <= 500) {
        return static_cast<float>(golay_seq(1024, static_cast<std::size_t>(512 + (k - 3)), false));
    }
    return 1.0f;
}

float he_ltf_996_2x(int k) noexcept {
    if ((k & 1) != 0) return 0.0f;
    if (k >= -500 && k <= -4) {
        return static_cast<float>(golay_seq(512, static_cast<std::size_t>((k + 500) / 2), true));
    }
    if (k >= 4 && k <= 500) {
        return static_cast<float>(
            golay_seq(512, static_cast<std::size_t>(256 + (k - 4) / 2), true));
    }
    return 1.0f;
}

float he_eht_ltf_tone(WifiBandwidth bw, int k, int ltf_mult) noexcept {
    if (ltf_mult == 1) {
        if ((k & 3) != 0) return 0.0f;
        const auto idx = static_cast<std::size_t>((k + 2048) / 4) & 511u;
        return static_cast<float>(golay_seq(512, idx, false));
    }
    if (ltf_mult == 2) {
        if ((k & 1) != 0) return 0.0f;
        if (bw == WifiBandwidth::Bw20) {
            if (k >= -122 && k <= -2) {
                return static_cast<float>(golay_seq(128, static_cast<std::size_t>((k + 122) / 2), false));
            }
            if (k >= 2 && k <= 122) {
                return static_cast<float>(
                    golay_seq(128, static_cast<std::size_t>(64 + (k - 2) / 2), false));
            }
            return 1.0f;
        }
        if (bw == WifiBandwidth::Bw40) {
            if (k >= -244 && k <= -4) {
                return static_cast<float>(golay_seq(256, static_cast<std::size_t>((k + 244) / 2), true));
            }
            if (k >= 4 && k <= 244) {
                return static_cast<float>(
                    golay_seq(256, static_cast<std::size_t>(128 + (k - 4) / 2), true));
            }
            return 1.0f;
        }
        if (bw == WifiBandwidth::Bw80) return he_ltf_996_2x(k);
        if (bw == WifiBandwidth::Bw160) {
            return (k < 0) ? he_ltf_996_2x(k + 512) : -he_ltf_996_2x(k - 512);
        }
        if (k < -1024) return he_ltf_996_2x(k + 1536);
        if (k < 0) return -he_ltf_996_2x(k + 512);
        if (k < 1024) return -he_ltf_996_2x(k - 512);
        return -he_ltf_996_2x(k - 1536);
    }

    // 4x HE-LTF / 4x EHT-LTF
    if (bw == WifiBandwidth::Bw20) {
        if (k >= -122 && k <= -2) {
            return static_cast<float>(kHeLtf242[static_cast<std::size_t>(k + 122)]);
        }
        if (k >= 2 && k <= 122) {
            return static_cast<float>(kHeLtf242[static_cast<std::size_t>(121 + (k - 2))]);
        }
        return 1.0f;
    }
    if (bw == WifiBandwidth::Bw40) return he_ltf_484_4x(k);
    if (bw == WifiBandwidth::Bw80) return he_ltf_996_4x(k);
    if (bw == WifiBandwidth::Bw160) {
        return (k < 0) ? he_ltf_996_4x(k + 512) : -he_ltf_996_4x(k - 512);
    }
    if (k < -1024) return he_ltf_996_4x(k + 1536);
    if (k < 0) return -he_ltf_996_4x(k + 512);
    if (k < 1024) return -he_ltf_996_4x(k - 512);
    return -he_ltf_996_4x(k - 1536);
}
} // namespace


float ieee_lltf_20m_tone(int k) noexcept {
    if (k >= -26 && k <= -1) return static_cast<float>(kLltfLeft[static_cast<std::size_t>(k + 26)]);
    if (k >= 1 && k <= 26) return static_cast<float>(kLltfRight[static_cast<std::size_t>(k - 1)]);
    return 0.0f;
}

ComplexF ieee_lstf_20m_tone(int k) noexcept {
    constexpr float kScale = 1.47196014439f;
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

float ieee_xltf_tone(WifiStandard std, WifiBandwidth bw, int k, int ltf_mult) noexcept {
    if (std == WifiStandard::Dot11ax || std == WifiStandard::Dot11be) {
        return he_eht_ltf_tone(bw, k, ltf_mult);
    }
    if (bw == WifiBandwidth::Bw20) return ht_vht_ltf_20m(k);
    if (bw == WifiBandwidth::Bw40) return ht_vht_ltf_40m(k);
    if (bw == WifiBandwidth::Bw80) return vht_ltf_80m(k);
    return (k < 0) ? vht_ltf_80m(k + 128) : vht_ltf_80m(k - 128);
}

float ieee_xltf_tone(WifiBandwidth bw, int k) noexcept {
    return ieee_xltf_tone(WifiStandard::Dot11ac, bw, k, 4);
}


} // namespace astrolabe::standards::wifi
