#include "wifi_coding.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace astrolabe::standards::wifi {

namespace {

bool contains_tone(const std::vector<int>& v, int x) {
    return std::find(v.begin(), v.end(), x) != v.end();
}

void append_ru_span(OfdmLayout& l, int k0, int k1, const std::vector<int>& pilots) {
    for (int p : pilots) {
        if (!contains_tone(l.pilot_indices, p)) l.pilot_indices.push_back(p);
    }
    for (int k = k0; k <= k1; ++k) {
        l.active_indices.push_back(k);
        if (!contains_tone(l.pilot_indices, k)) l.data_indices.push_back(k);
    }
}

// IEEE Std 802.11ax-2021 Table 27-8 40 MHz / 484-tone half-block RU descriptors (18xRU26, 8xRU52, 4xRU106)
struct RuSpan {
    int k0;
    int k1;
    std::array<int, 4> pilots;
    int n_pilots;
};

constexpr std::array<RuSpan, 9> kHalf484Ru26 = {{
    {  4,  29, { 10,  24, 0, 0}, 2},
    { 30,  55, { 36,  50, 0, 0}, 2},
    { 58,  83, { 64,  78, 0, 0}, 2},
    { 84, 109, { 90, 104, 0, 0}, 2},
    {111, 136, {116, 130, 0, 0}, 2},
    {138, 163, {144, 158, 0, 0}, 2},
    {164, 189, {170, 184, 0, 0}, 2},
    {192, 217, {198, 212, 0, 0}, 2},
    {218, 243, {224, 238, 0, 0}, 2},
}};

constexpr std::array<RuSpan, 4> kHalf484Ru52 = {{
    {  4,  55, { 10,  24,  36,  50}, 4},
    { 58, 109, { 64,  78,  90, 104}, 4},
    {138, 189, {144, 158, 170, 184}, 4},
    {192, 243, {198, 212, 224, 238}, 4},
}};

constexpr std::array<RuSpan, 2> kHalf484Ru106 = {{
    {  4, 109, { 10,  36,  78, 104}, 4},
    {138, 243, {144, 170, 212, 238}, 4},
}};

void emit_mirrored_span(OfdmLayout& l, const RuSpan& sp, int center_off, bool negative_half) {
    if (!negative_half) {
        std::vector<int> p;
        for (int i = 0; i < sp.n_pilots; ++i) {
            p.push_back(center_off + sp.pilots[static_cast<std::size_t>(i)]);
        }
        append_ru_span(l, center_off + sp.k0, center_off + sp.k1, p);
    } else {
        std::vector<int> p;
        for (int i = sp.n_pilots - 1; i >= 0; --i) {
            p.push_back(center_off - sp.pilots[static_cast<std::size_t>(i)]);
        }
        append_ru_span(l, center_off - sp.k1, center_off - sp.k0, p);
    }
}

void build_ru_in_80m_segment(OfdmLayout& l, int seg_center, int ru_tones, int local_idx) {
    // IEEE Std 802.11ax-2021 Table 27-9: 80 MHz segment [-500..+500] around seg_center:
    // Four 240-tone quarters sit at [-499..-260], [-258..-19], [+19..+258], [+260..+499],
    // with center 26-tone RU #18 split across [-16..-4] and [+4..+16], keeping all pilots even!
    static constexpr int kSubOff[4] = {-256, -262, +262, +256};
    if (ru_tones == 26) {
        const int idx = std::clamp(local_idx, 0, 36);
        if (idx == 18) {
            append_ru_span(l, seg_center - 16, seg_center - 4, {seg_center - 10});
            append_ru_span(l, seg_center + 4, seg_center + 16, {seg_center + 10});
            return;
        }
        if (idx < 9) {
            emit_mirrored_span(l, kHalf484Ru26[static_cast<std::size_t>(8 - idx)], seg_center + kSubOff[0], true);
        } else if (idx < 18) {
            emit_mirrored_span(l, kHalf484Ru26[static_cast<std::size_t>(idx - 9)], seg_center + kSubOff[1], false);
        } else if (idx < 28) {
            emit_mirrored_span(l, kHalf484Ru26[static_cast<std::size_t>(27 - idx)], seg_center + kSubOff[2], true);
        } else {
            emit_mirrored_span(l, kHalf484Ru26[static_cast<std::size_t>(idx - 28)], seg_center + kSubOff[3], false);
        }
        return;
    }
    if (ru_tones == 52) {
        const int idx = std::clamp(local_idx, 0, 15);
        const int q = idx / 4;
        const int rem = idx % 4;
        const int sub_c = seg_center + kSubOff[q];
        if ((q % 2) == 0) {
            emit_mirrored_span(l, kHalf484Ru52[static_cast<std::size_t>(3 - rem)], sub_c, true);
        } else {
            emit_mirrored_span(l, kHalf484Ru52[static_cast<std::size_t>(rem)], sub_c, false);
        }
        return;
    }
    if (ru_tones == 106) {
        const int idx = std::clamp(local_idx, 0, 7);
        const int q = idx / 2;
        const int rem = idx % 2;
        const int sub_c = seg_center + kSubOff[q];
        if ((q % 2) == 0) {
            emit_mirrored_span(l, kHalf484Ru106[static_cast<std::size_t>(1 - rem)], sub_c, true);
        } else {
            emit_mirrored_span(l, kHalf484Ru106[static_cast<std::size_t>(rem)], sub_c, false);
        }
        return;
    }
    if (ru_tones == 242) {
        const int idx = std::clamp(local_idx, 0, 3);
        static constexpr std::array<int, 8> kOff242 = {6, 32, 74, 100, 140, 166, 208, 234};
        if (idx < 2) {
            const int k0 = seg_center + ((idx == 0) ? -500 : -258);
            std::vector<int> p;
            for (int off : kOff242) p.push_back(k0 + off);
            append_ru_span(l, k0, k0 + 241, p);
        } else {
            const int k1 = seg_center + ((idx == 2) ? 258 : 500);
            std::vector<int> p;
            for (int i = 7; i >= 0; --i) p.push_back(k1 - kOff242[static_cast<std::size_t>(i)]);
            append_ru_span(l, k1 - 241, k1, p);
        }
        return;
    }
    if (ru_tones == 484) {
        // IEEE Table 27-9: 484-tone RU has 468 data + 16 pilot = 484 active subcarriers!
        const int idx = std::clamp(local_idx, 0, 1);
        static constexpr std::array<int, 16> kOff484 = {
            6, 32, 74, 100, 140, 166, 208, 234, 248, 274, 316, 342, 382, 408, 450, 476
        };
        if (idx == 0) {
            const int k0 = seg_center - 500;
            std::vector<int> p;
            for (int off : kOff484) p.push_back(k0 + off);
            append_ru_span(l, k0, k0 + 483, p);
        } else {
            const int k1 = seg_center + 500;
            std::vector<int> p;
            for (int i = 15; i >= 0; --i) p.push_back(k1 - kOff484[static_cast<std::size_t>(i)]);
            append_ru_span(l, k1 - 483, k1, p);
        }
        return;
    }
    // 996-tone full 80 MHz segment (980 data + 16 pilot = 996 active)
    static constexpr std::array<int, 16> kP80 = {
        -468, -400, -334, -266, -226, -158, -92, -24,
          24,   92,  158,  226,  266,  334, 400, 468
    };
    for (int kp : kP80) l.pilot_indices.push_back(seg_center + kp);
    for (int k = seg_center - 500; k <= seg_center + 500; ++k) {
        if (std::abs(k - seg_center) <= 2) continue;
        l.active_indices.push_back(k);
        if (!contains_tone(l.pilot_indices, k)) l.data_indices.push_back(k);
    }
}

} // namespace

bool populate_ieee_partial_ru_layout(OfdmLayout& l,
                                     WifiBandwidth bw,
                                     int ru_tones,
                                     int ru_index) {
    if (ru_tones != 26 && ru_tones != 52 && ru_tones != 106 &&
        ru_tones != 242 && ru_tones != 484 && ru_tones != 996) {
        return false;
    }

    if (bw == WifiBandwidth::Bw20) {
        // IEEE Std 802.11ax-2021 Table 27-7: 20 MHz HE/EHT PPDU RU Subcarrier & Pilot Indices
        if (ru_tones >= 242) return false;
        if (ru_tones == 26) {
            const int idx = std::clamp(ru_index, 0, 8);
            static constexpr std::array<RuSpan, 4> k20Pos26 = {{
                {17,  42, { 22,  36, 0, 0}, 2},
                {43,  68, { 48,  62, 0, 0}, 2},
                {70,  95, { 76,  90, 0, 0}, 2},
                {96, 121, {102, 116, 0, 0}, 2},
            }};
            if (idx == 4) {
                append_ru_span(l, -16, -4, {-10});
                append_ru_span(l, 4, 16, {10});
            } else if (idx < 4) {
                emit_mirrored_span(l, k20Pos26[static_cast<std::size_t>(3 - idx)], 0, true);
            } else {
                emit_mirrored_span(l, k20Pos26[static_cast<std::size_t>(idx - 5)], 0, false);
            }
            return true;
        }
        if (ru_tones == 52) {
            const int idx = std::clamp(ru_index, 0, 3);
            static constexpr std::array<RuSpan, 2> k20Pos52 = {{
                {17,  68, {22, 36,  48,  62}, 4},
                {70, 121, {76, 90, 102, 116}, 4},
            }};
            if (idx < 2) {
                emit_mirrored_span(l, k20Pos52[static_cast<std::size_t>(1 - idx)], 0, true);
            } else {
                emit_mirrored_span(l, k20Pos52[static_cast<std::size_t>(idx - 2)], 0, false);
            }
            return true;
        }
        // ru_tones == 106
        const int idx = std::clamp(ru_index, 0, 1);
        static constexpr RuSpan k20Pos106{17, 122, {22, 48, 90, 116}, 4};
        emit_mirrored_span(l, k20Pos106, 0, idx == 0);
        return true;
    }

    if (bw == WifiBandwidth::Bw40) {
        // IEEE Std 802.11ax-2021 Table 27-8: 40 MHz HE/EHT PPDU RU Subcarrier & Pilot Indices
        if (ru_tones >= 484) return false;
        if (ru_tones == 26) {
            const int idx = std::clamp(ru_index, 0, 17);
            if (idx < 9) emit_mirrored_span(l, kHalf484Ru26[static_cast<std::size_t>(8 - idx)], 0, true);
            else emit_mirrored_span(l, kHalf484Ru26[static_cast<std::size_t>(idx - 9)], 0, false);
            return true;
        }
        if (ru_tones == 52) {
            const int idx = std::clamp(ru_index, 0, 7);
            if (idx < 4) emit_mirrored_span(l, kHalf484Ru52[static_cast<std::size_t>(3 - idx)], 0, true);
            else emit_mirrored_span(l, kHalf484Ru52[static_cast<std::size_t>(idx - 4)], 0, false);
            return true;
        }
        if (ru_tones == 106) {
            const int idx = std::clamp(ru_index, 0, 3);
            if (idx < 2) emit_mirrored_span(l, kHalf484Ru106[static_cast<std::size_t>(1 - idx)], 0, true);
            else emit_mirrored_span(l, kHalf484Ru106[static_cast<std::size_t>(idx - 2)], 0, false);
            return true;
        }
        // ru_tones == 242 in 40 MHz
        const int idx = std::clamp(ru_index, 0, 1);
        if (idx == 0) {
            append_ru_span(l, -244, -3, {-238, -212, -170, -144, -104, -78, -36, -10});
        } else {
            append_ru_span(l, 3, 244, {10, 36, 78, 104, 144, 170, 212, 238});
        }
        return true;
    }

    if (bw == WifiBandwidth::Bw80) {
        if (ru_tones >= 996) return false;
        build_ru_in_80m_segment(l, 0, ru_tones, ru_index);
        return true;
    }

    const int n_seg80 = (bw == WifiBandwidth::Bw160) ? 2 : 4;
    const int per_seg = (ru_tones == 26)  ? 37
                        : (ru_tones == 52)  ? 16
                        : (ru_tones == 106) ? 8
                        : (ru_tones == 242) ? 4
                        : (ru_tones == 484) ? 2
                                            : 1;
    if (bw == WifiBandwidth::Bw160 && ru_tones > 996) return false;
    const int clamped_global = std::clamp(ru_index, 0, n_seg80 * per_seg - 1);
    const int seg_idx = clamped_global / per_seg;
    const int local_idx = clamped_global % per_seg;
    static constexpr int kCenters160[2] = {-512, 512};
    static constexpr int kCenters320[4] = {-1536, -512, 512, 1536};
    const int seg_c = (n_seg80 == 2) ? kCenters160[seg_idx] : kCenters320[seg_idx];
    build_ru_in_80m_segment(l, seg_c, ru_tones, local_idx);
    return true;
}

} // namespace astrolabe::standards::wifi
