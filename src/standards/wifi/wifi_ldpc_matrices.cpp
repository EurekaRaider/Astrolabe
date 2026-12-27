#include "wifi_ldpc_internal.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace astrolabe::standards::wifi::detail {

namespace {

// IEEE Std 802.11-2020 Annex F Table F-1 (L_LDPC = 648, Z = 27)
constexpr int kHb648R12[12][12] = {
    { 0, -1, -1, -1,  0,  0, -1, -1,  0, -1, -1,  0},
    {22,  0, -1, -1, 17, -1,  0,  0, 12, -1, -1, -1},
    { 6, -1,  0, -1, 10, -1, -1, -1, 24, -1,  0, -1},
    { 2, -1, -1,  0, 20, -1, -1, -1, 25,  0, -1, -1},
    {23, -1, -1, -1,  3, -1, -1, -1,  0, -1,  9, 11},
    {24, -1, 23,  1, 17, -1,  3, -1, 10, -1, -1, -1},
    {25, -1, -1, -1,  8, -1, -1, -1,  7, 18, -1, -1},
    {13, 24, -1, -1,  0, -1,  8, -1,  6, -1, -1, -1},
    { 7, 20, -1, 16, 22, 10, -1, -1, 23, -1, -1, -1},
    {11, -1, -1, -1, 19, -1, -1, -1, 13, -1,  3, 17},
    {25, -1,  8, -1, 23, 18, -1, 14,  9, -1, -1, -1},
    { 3, -1, -1, -1, 16, -1, -1,  2, 25,  5, -1, -1},
};

constexpr int kHb648R23[8][16] = {
    {25, 26, 14, -1, 20, -1,  2, -1,  4, -1, -1,  8, -1, 16, -1, 18},
    {10,  9, 15, 11, -1,  0, -1,  1, -1, -1, 18, -1,  8, -1, 10, -1},
    {16,  2, 20, 26, 21, -1,  6, -1,  1, 26, -1,  7, -1, -1, -1, -1},
    {10, 13,  5,  0, -1,  3, -1,  7, -1, -1, 26, -1, -1, 13, -1, 16},
    {23, 14, 24, -1, 12, -1, 19, -1, 17, -1, -1, -1, 20, -1, 21, -1},
    { 6, 22,  9, 20, -1, 25, -1, 17, -1,  8, -1, 14, -1, 18, -1, -1},
    {14, 23, 21, 11, 20, -1, 24, -1, 18, -1, 19, -1, -1, -1, -1, 22},
    {17, 11, 11, 20, -1, 21, -1, 26, -1,  3, -1, -1, 18, -1, 26, -1},
};

constexpr int kHb648R34[6][18] = {
    {16, 17, 22, 24,  9,  3, 14, -1,  4,  2,  7, -1, 26, -1,  2, -1, 21, -1},
    {25, 12, 12,  3,  3, 26,  6, 21, -1, 15, 22, -1, 15, -1,  4, -1, -1, 16},
    {25, 18, 26, 16, 22, 23,  9, -1,  0, -1,  4, -1,  4, -1,  8, 23, 11, -1},
    { 9,  7,  0,  1, 17, -1, -1,  7,  3, -1,  3, 23, -1, 16, -1, -1, 21, -1},
    {24,  5, 26,  7,  1, -1, -1, 15, 24, 15, -1,  8, -1, 13, -1, 13, -1, 11},
    { 2,  2, 19, 14, 24,  1, 15, 19, -1, 21, -1,  2, -1, 24, -1,  3, -1,  2},
};

constexpr int kHb648R56[4][20] = {
    {17, 13,  8, 21,  9,  3, 18, 12, 10,  0,  4, 15, 19,  2,  5, 10, 26, 19, 13, 13},
    { 3, 12, 11, 14, 11, 25,  5, 18,  0,  9,  2, 26, 26, 10, 24,  7, 14, 20,  4,  2},
    {22, 16,  4,  3, 10, 21, 12,  5, 21, 14, 19,  5, -1,  8,  5, 18, 11,  5,  5, 15},
    { 7,  7, 14, 14,  4, 16, 16, 24, 24, 10,  1,  7, 15,  6, 10, 26,  8, 18, 21, 14},
};

// IEEE Std 802.11-2020 Annex F Table F-2 (L_LDPC = 1296, Z = 54)
constexpr int kHb1296R12[12][12] = {
    {40, -1, -1, -1, 22, -1, 49, 23, 43, -1, -1, -1},
    {50,  1, -1, -1, 48, 35, -1, -1, 13, -1, 30, -1},
    {39, 50, -1, -1,  4, -1,  2, -1, -1, -1, -1, 49},
    {33, -1, -1, 38, 37, -1, -1,  4,  1, -1, -1, -1},
    {45, -1, -1, -1,  0, 22, -1, -1, 20, 42, -1, -1},
    {51, -1, -1, 48, 35, -1, -1, -1, 44, -1, 18, -1},
    {47, 11, -1, -1, -1, 17, -1, -1, 51, -1, -1, -1},
    { 5, -1, 25, -1,  6, -1, 45, -1, 13, 40, -1, -1},
    {33, -1, -1, 34, 24, -1, -1, -1, 23, -1, -1, 46},
    { 1, -1, 27, -1,  1, -1, -1, -1, 38, -1, 44, -1},
    {-1, 18, -1, -1, 23, -1, -1,  8,  0, 35, -1, -1},
    {49, -1, 17, -1, 30, -1, -1, -1, 34, -1, -1, 19},
};

constexpr int kHb1296R23[8][16] = {
    {39, 31, 22, 43, -1, 40,  4, -1, 11, -1, -1, 50, -1, -1, -1,  6},
    {25, 52, 41,  2,  6, -1, 14, -1, 34, -1, -1, -1, 24, -1, 37, -1},
    {43, 31, 29,  0, 21, -1, 28, -1, -1,  2, -1, -1,  7, -1, 17, -1},
    {20, 33, 48, -1,  4, 13, -1, 26, -1, -1, 22, -1, -1, 46, 42, -1},
    {45,  7, 18, 51, 12, 25, -1, -1, -1, 50, -1, -1,  5, -1, -1, -1},
    {35, 40, 32, 16,  5, -1, -1, 18, -1, -1, 43, 51, -1, 32, -1, -1},
    { 9, 24, 13, 22, 28, -1, -1, 37, -1, -1, 25, -1, -1, 52, -1, 13},
    {32, 22,  4, 21, 16, -1, -1, -1, 27, 28, -1, 38, -1, -1, -1,  8},
};

constexpr int kHb1296R34[6][18] = {
    {39, 40, 51, 41,  3, 29,  8, 36, -1, 14, -1,  6, -1, 33, -1, 11, -1,  4},
    {48, 21, 47,  9, 48, 35, 51, -1, 38, -1, 28, -1, 34, -1, 50, -1, 50, -1},
    {30, 39, 28, 42, 50, 39,  5, 17, -1,  6, -1, 18, -1, 20, -1, 15, -1, 40},
    {29,  0,  1, 43, 36, 30, 47, -1, 49, -1, 47, -1,  3, -1, 35, -1, 34, -1},
    { 1, 32, 11, 23, 10, 44, 12,  7, -1, 48, -1,  4, -1,  9, -1, 17, -1, 16},
    {13,  7, 15, 47, 23, 16, 47, -1, 43, -1, 29, -1, 52, -1,  2, -1, 53, -1},
};

constexpr int kHb1296R56[4][20] = {
    {48, 29, 37, 52,  2, 16,  6, 14, 53, 31, 34,  5, 18, 42, 53, 31, 45, -1, 46, 52},
    {17,  4, 30,  7, 43, 11, 24,  6, 14, 21,  6, 39, 17, 40, 47,  7, 15, 41, 19, -1},
    { 7,  2, 51, 31, 46, 23, 16, 11, 53, 40, 10,  7, 46, 53, 33, 35, -1, 25, 35, 38},
    {19, 48, 41,  1, 10,  7, 36, 47,  5, 29, 52, 52, 31, 10, 26,  6,  3,  2, -1, 51},
};

// IEEE Std 802.11-2020 Annex F Table F-3 (L_LDPC = 1944, Z = 81)
constexpr int kHb1944R12[12][12] = {
    {57, -1, -1, -1, 50, -1, 11, -1, 50, -1, 79, -1},
    { 3, -1, 28, -1,  0, -1, -1, -1, 55,  7, -1, -1},
    {30, -1, -1, -1, 24, 37, -1, -1, 56, 14, -1, -1},
    {62, 53, -1, -1, 53, -1, -1,  3, 35, -1, -1, -1},
    {40, -1, -1, 20, 66, -1, -1, 22, 28, -1, -1, -1},
    { 0, -1, -1, -1,  8, -1, 42, -1, 50, -1, -1,  8},
    {69, 79, 79, -1, -1, -1, 56, -1, 52, -1, -1, -1},
    {65, -1, -1, -1, 38, 57, -1, -1, 72, -1, 27, -1},
    {64, -1, -1, -1, 14, 52, -1, -1, 30, -1, -1, 32},
    {-1, 45, -1, 70,  0, -1, -1, -1, 77,  9, -1, -1},
    { 2, 56, -1, 57, 35, -1, -1, -1, -1, -1, 12, -1},
    {24, -1, 61, -1, 60, -1, -1, 27, 51, -1, -1, 16},
};

constexpr int kHb1944R23[8][16] = {
    {61, 75,  4, 63, 56, -1, -1, -1, -1, -1, -1,  8, -1,  2, 17, 25},
    {56, 74, 77, 20, -1, -1, -1, 64, 24,  4, 67, -1,  7, -1, -1, -1},
    {28, 21, 68, 10,  7, 14, 65, -1, -1, -1, 23, -1, -1, -1, 75, -1},
    {48, 38, 43, 78, 76, -1, -1, -1, -1,  5, 36, -1, 15, 72, -1, -1},
    {40,  2, 53, 25, -1, 52, 62, -1, 20, -1, -1, 44, -1, -1, -1, -1},
    {69, 23, 64, 10, 22, -1, 21, -1, -1, -1, -1, -1, 68, 23, 29, -1},
    {12,  0, 68, 20, 55, 61, -1, 40, -1, -1, -1, 52, -1, -1, -1, 44},
    {58,  8, 34, 64, 78, -1, -1, 11, 78, 24, -1, -1, -1, -1, -1, 58},
};

constexpr int kHb1944R34[6][18] = {
    {48, 29, 28, 39,  9, 61, -1, -1, -1, 63, 45, 80, -1, -1, -1, 37, 32, 22},
    { 4, 49, 42, 48, 11, 30, -1, -1, -1, 49, 17, 41, 37, 15, -1, 54, -1, -1},
    {35, 76, 78, 51, 37, 35, 21, -1, 17, 64, -1, -1, -1, 59,  7, -1, -1, 32},
    { 9, 65, 44,  9, 54, 56, 73, 34, 42, -1, -1, -1, 35, -1, -1, -1, 46, 39},
    { 3, 62,  7, 80, 68, 26, -1, 80, 55, -1, 36, -1, 26, -1,  9, -1, 72, -1},
    {26, 75, 33, 21, 69, 59,  3, 38, -1, -1, -1, 35, -1, 62, 36, 26, -1, -1},
};

constexpr int kHb1944R56[4][20] = {
    {13, 48, 80, 66,  4, 74,  7, 30, 76, 52, 37, 60, -1, 49, 73, 31, 74, 73, 23, -1},
    {69, 63, 74, 56, 64, 77, 57, 65,  6, 16, 51, -1, 64, -1, 68,  9, 48, 62, 54, 27},
    {51, 15,  0, 80, 24, 25, 42, 54, 44, 71, 71,  9, 67, 35, -1, 58, -1, 29, -1, 53},
    {16, 29, 36, 41, 44, 56, 59, 37, 50, 24, -1, 65,  4, 65, 52, -1,  4, -1, 73, 52},
};

constexpr LdpcSpec make_ldpc_spec_constexpr(WifiCodeRate rate, std::size_t block_len) noexcept {
    LdpcSpec s;
    s.z = (block_len >= 1944) ? 81 : ((block_len >= 1296) ? 54 : 27);
    if (rate == WifiCodeRate::R2_3) {
        s.m_b = 8;
        s.k_b = 16;
        s.r_mid = 4;
    } else if (rate == WifiCodeRate::R3_4) {
        s.m_b = 6;
        s.k_b = 18;
        s.r_mid = 3;
    } else if (rate == WifiCodeRate::R5_6) {
        s.m_b = 4;
        s.k_b = 20;
        s.r_mid = 2;
    } else {
        s.m_b = 12;
        s.k_b = 12;
        s.r_mid = 6;
    }
    return s;
}

constexpr int lookup_hb_shift_constexpr(const LdpcSpec& spec,
                                        WifiCodeRate rate,
                                        std::size_t r,
                                        std::size_t c) noexcept {
    if (r >= spec.m_b || c >= 24) return -1;
    if (c < spec.k_b) {
        if (spec.z == 81) {
            switch (rate) {
            case WifiCodeRate::R1_2: return kHb1944R12[r][c];
            case WifiCodeRate::R2_3: return kHb1944R23[r][c];
            case WifiCodeRate::R3_4: return kHb1944R34[r][c];
            case WifiCodeRate::R5_6: return kHb1944R56[r][c];
            }
        } else if (spec.z == 54) {
            switch (rate) {
            case WifiCodeRate::R1_2: return kHb1296R12[r][c];
            case WifiCodeRate::R2_3: return kHb1296R23[r][c];
            case WifiCodeRate::R3_4: return kHb1296R34[r][c];
            case WifiCodeRate::R5_6: return kHb1296R56[r][c];
            }
        } else {
            switch (rate) {
            case WifiCodeRate::R1_2: return kHb648R12[r][c];
            case WifiCodeRate::R2_3: return kHb648R23[r][c];
            case WifiCodeRate::R3_4: return kHb648R34[r][c];
            case WifiCodeRate::R5_6: return kHb648R56[r][c];
            }
        }
        return -1;
    }
    // Dual-diagonal IEEE 802.11 Annex F parity submatrix H_p (columns k_b .. 23):
    const std::size_t p_col = c - spec.k_b;
    if (p_col == 0) {
        if (r == 0 || r + 1 == spec.m_b) return 1;
        if (r == spec.r_mid) return 0;
        return -1;
    }
    return (r + 1 == p_col || r == p_col) ? 0 : -1;
}

constexpr CachedLdpcMatrix build_cached_matrix(WifiCodeRate rate,
                                               std::size_t block_len) noexcept {
    CachedLdpcMatrix mat;
    mat.spec = make_ldpc_spec_constexpr(rate, block_len);
    for (std::size_t r = 0; r < mat.spec.m_b; ++r) {
        std::uint8_t deg = 0;
        for (std::size_t c = 0; c < 24; ++c) {
            const int sh = lookup_hb_shift_constexpr(mat.spec, rate, r, c);
            if (sh >= 0) {
                mat.rows[r][deg++] =
                    LdpcRowEntry{static_cast<std::uint8_t>(c), static_cast<std::uint8_t>(sh)};
            }
        }
        mat.row_deg[r] = deg;
    }
    return mat;
}

constexpr std::array<std::array<CachedLdpcMatrix, 4>, 3> build_all_cached_matrices() noexcept {
    constexpr std::array<std::size_t, 3> kBlockLens{{648, 1296, 1944}};
    constexpr std::array<WifiCodeRate, 4> kRates{{
        WifiCodeRate::R1_2, WifiCodeRate::R2_3, WifiCodeRate::R3_4, WifiCodeRate::R5_6
    }};
    std::array<std::array<CachedLdpcMatrix, 4>, 3> all{};
    for (std::size_t b = 0; b < 3; ++b) {
        for (std::size_t r = 0; r < 4; ++r) {
            all[b][r] = build_cached_matrix(kRates[r], kBlockLens[b]);
        }
    }
    return all;
}

constexpr auto kAllCachedMatrices = build_all_cached_matrices();

} // namespace

LdpcSpec get_ldpc_spec(WifiCodeRate rate, std::size_t block_len) noexcept {
    return make_ldpc_spec_constexpr(rate, block_len);
}

int lookup_hb_shift(const LdpcSpec& spec, WifiCodeRate rate, std::size_t r, std::size_t c) noexcept {
    return lookup_hb_shift_constexpr(spec, rate, r, c);
}

const CachedLdpcMatrix& get_cached_ldpc_matrix(WifiCodeRate rate,
                                               std::size_t block_len) noexcept {
    const std::size_t b_idx = (block_len >= 1944) ? 2 : ((block_len >= 1296) ? 1 : 0);
    std::size_t r_idx = 0;
    switch (rate) {
    case WifiCodeRate::R1_2: r_idx = 0; break;
    case WifiCodeRate::R2_3: r_idx = 1; break;
    case WifiCodeRate::R3_4: r_idx = 2; break;
    case WifiCodeRate::R5_6: r_idx = 3; break;
    }
    return kAllCachedMatrices[b_idx][r_idx];
}

} // namespace astrolabe::standards::wifi::detail
