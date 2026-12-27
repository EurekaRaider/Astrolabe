#include "../test_utils.hpp"

#include "bt_internal.hpp"
#include "lte_internal.hpp"
#include "nr_internal.hpp"
#include "wifi_coding.hpp"
#include "wifi_ldpc_internal.hpp"
#include "wifi_ofdma_ru_plan.hpp"

#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/standards/3gpp/crc_and_rm.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>
#include <astrolabe/standards/wifi/wifi_module.hpp>

#include <gtest/gtest.h>

#include <array>
#include <bit>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <set>
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe::test {
namespace {

std::vector<std::uint8_t> bitstr_to_vec(std::string_view s) {
    std::vector<std::uint8_t> out;
    out.reserve(s.size());
    for (char c : s) {
        if (c == '0' || c == '1') out.push_back(static_cast<std::uint8_t>(c - '0'));
    }
    return out;
}

std::uint32_t bits_msb_to_u32(std::span<const std::uint8_t> bits) noexcept {
    std::uint32_t v = 0;
    for (std::uint8_t b : bits) v = (v << 1u) | static_cast<std::uint32_t>(b & 1u);
    return v;
}

TEST(SpecTruthTablesTest, Ieee80211AnnexIFcs32LstfLsigAndScramblerBitExact) {
    using namespace astrolabe::standards;

    // 1. IEEE 802.3 / 802.11 FCS-32 canonical check value on ASCII "123456789" == 0xCBF43926
    const std::array<std::uint8_t, 9> kAscii123456789{{'1', '2', '3', '4', '5', '6', '7', '8', '9'}};
    EXPECT_EQ(wifi::compute_fcs32(kAscii123456789), 0xCBF43926u);
    auto mutated_ascii = kAscii123456789;
    mutated_ascii[4] ^= 0x01u;
    EXPECT_NE(wifi::compute_fcs32(mutated_ascii), 0xCBF43926u);

    // 2. IEEE 802.11-2020 Annex I Table I-8 / I-9 / I-10: L-SIG (RATE=36 Mb/s, LENGTH=100)
    const auto lsig24 = bitstr_to_vec("101100010011000000000000");
    const auto exp_coded48 = bitstr_to_vec("110100011010000100000010001111100111000000000000");
    const auto exp_intl48 = bitstr_to_vec("100101001101000000010100100000110010010010010100");
    const auto coded48 = wifi::bcc_encode(lsig24, wifi::WifiCodeRate::R1_2);
    ASSERT_EQ(coded48, exp_coded48);
    const auto intl48 = wifi::bcc_interleave_symbol(coded48, 48, 1, 0);
    ASSERT_EQ(intl48, exp_intl48);
    EXPECT_EQ(wifi::bcc_deinterleave_symbol(intl48, 48, 1, 0), coded48);
    EXPECT_EQ(wifi::bcc_viterbi_decode_r12(coded48), lsig24);

    // 3. IEEE 802.11-2020 Annex I Fig I-4 / Table I-13: 127-bit scrambler sequence (seed 0x5D)
    std::vector<std::uint8_t> scr_seq(254, 0u);
    wifi::scramble_ofdm_bits(scr_seq, 0x5Du);
    const auto exp_scr32 = bitstr_to_vec("01101100000110011010100111001111");
    EXPECT_TRUE(std::equal(exp_scr32.begin(), exp_scr32.end(), scr_seq.begin()));
    for (std::size_t i = 0; i < 127; ++i) EXPECT_EQ(scr_seq[i], scr_seq[i + 127]);
}

TEST(SpecTruthTablesTest, Ieee80211AnnexITableI4PrintedLstfSamples) {
    using namespace astrolabe::standards;
    static constexpr std::array<std::pair<double, double>, 17> kPrintedLstf{{
        {0.046, 0.046},   {-0.132, 0.002}, {-0.013, -0.079}, {0.143, -0.013}, {0.092, 0.000},
        {0.143, -0.013},  {-0.013, -0.079}, {-0.132, 0.002}, {0.046, 0.046},  {0.002, -0.132},
        {-0.079, -0.013}, {-0.013, 0.143},  {0.000, 0.092},  {-0.013, 0.143}, {-0.079, -0.013},
        {0.002, -0.132},  {0.046, 0.046},
    }};
    auto gen = create_wifi_module()->create_waveform_generator();
    auto wf = gen->generate({{"mode", "11AG"}, {"mcs", "0"}, {"len", "100"}, {"idle_us", "0"}});
    ASSERT_TRUE(wf.has_value());
    ASSERT_GT(wf->samples.size(), 320u);
    const double scale_to_ieee = 0.0917517095 / static_cast<double>(wf->samples[20].real());
    for (std::size_t n = 1; n <= 16; ++n) {
        const ComplexF s = wf->samples[16 + (n % 16)];
        EXPECT_NEAR(static_cast<double>(s.real()) * scale_to_ieee, kPrintedLstf[n].first, 1.0e-3);
        EXPECT_NEAR(static_cast<double>(s.imag()) * scale_to_ieee, kPrintedLstf[n].second, 1.0e-3);
    }
    for (std::size_t n = 16; n < 156; ++n) {
        EXPECT_NEAR(wf->samples[n].real(), wf->samples[16 + (n % 16)].real(), 1e-5f);
        EXPECT_NEAR(wf->samples[n].imag(), wf->samples[16 + (n % 16)].imag(), 1e-5f);
    }
}

TEST(SpecTruthTablesTest, BluetoothCoreVol2AndVol6GiacBchWhiteningCrc24AndLeCoded) {
    using namespace astrolabe::standards::bt_detail;

    // 1. Bluetooth Core v5.4 Vol 2 Part B §6.3.3.1 & Vol 2 Part G §1: GIAC LAP=0x9E8B33
    // Bits [57:34] carry LAP (0x9E8B33), bits [63:58] carry Barker (0x13), bit 0 = s_0 transmitted first!
    const std::uint32_t lap = static_cast<std::uint32_t>((kGiacSyncWord >> 34u) & 0xFFFFFFu);
    const std::uint32_t barker6 = static_cast<std::uint32_t>((kGiacSyncWord >> 58u) & 0x3Fu);
    EXPECT_EQ(lap, 0x9E8B33u);
    EXPECT_EQ(barker6, 0x13u);

    // Algebraic (64, 30) expurgated BCH divisibility: c(D) = s(D) ^ p(D) MUST have remainder 0 mod g(D)!
    constexpr std::uint64_t kPnOverlay = 0x83848D96BBCC54FCULL;
    constexpr std::uint64_t kBchGen35 = 0260534236651ULL;
    EXPECT_EQ(std::popcount(kBchGen35), 18);
    std::uint64_t rem = kGiacSyncWord ^ kPnOverlay;
    for (int bit = 63; bit >= 34; --bit) {
        if (((rem >> bit) & 1ULL) != 0ULL) rem ^= (kBchGen35 << (bit - 34));
    }
    EXPECT_EQ(rem, 0ULL) << "GIAC sync word failed (64,30) BCH generator divisibility!";

    // On-air left-to-right bit order (s_0..s_63) matches Vol 2 Part G §1 printed hex 0x475C58CC73345E72
    std::vector<std::uint8_t> air_bits;
    append_bits_lsb(air_bits, kGiacSyncWord, 64);
    std::uint64_t on_air_msb_hex = 0;
    for (std::uint8_t b : air_bits) on_air_msb_hex = (on_air_msb_hex << 1u) | (b & 1u);
    EXPECT_EQ(on_air_msb_hex, 0x475C58CC73345E72ULL);
}

TEST(SpecTruthTablesTest, BluetoothVol6BleWhiteningCrc24AndLeCoded) {
    using namespace astrolabe::standards::bt_detail;

    // Vol 6 Part B §3.2 / Part C §1: BLE Advertising Ch 37 whitening sequence (127-bit m-sequence)
    std::vector<std::uint8_t> w_seq(254, 0u);
    std::uint8_t lfsr = init_bt_whitening_lfsr(37);
    step_bt_whitening(w_seq, lfsr);
    int ones_127 = 0;
    for (std::size_t i = 0; i < 127; ++i) {
        ones_127 += w_seq[i];
        EXPECT_EQ(w_seq[i], w_seq[i + 127]) << "BLE whitening period != 127 at " << i;
    }
    EXPECT_EQ(ones_127, 64); // Maximal-length 7-bit LFSR has exactly 2^(7-1) = 64 ones per 127-bit period!

    // 3. Vol 6 Part B §3.1.1: BLE CRC-24 (0x00065B, init 0x555555) zero-residue division & 1-bit flip trap
    std::vector<std::uint8_t> pdu;
    append_bits_lsb(pdu, 0x02u, 8); // ADV_NONCONN_IND
    append_bits_lsb(pdu, 0x06u, 8); // Length = 6
    append_bits_lsb(pdu, 0x112233445566ULL, 48);
    const std::uint32_t crc24 = compute_ble_crc24(pdu, 0x555555u);
    auto pdu_plus_crc = pdu;
    append_bits_msb(pdu_plus_crc, crc24, 24);
    EXPECT_EQ(compute_ble_crc24(pdu_plus_crc, 0x555555u), 0u);
    pdu_plus_crc[19] ^= 1u;
    EXPECT_NE(compute_ble_crc24(pdu_plus_crc, 0x555555u), 0u);

    // 4. Vol 6 Part B §3.3: LE Coded PHY frame (376-sym FEC Block 1 + K=4 FEC Block 2 & S=8 mapper)
    const std::vector<std::uint8_t> in2{1u, 0u};
    const auto s2 = encode_ble_coded_symbols(in2, /*is_s8=*/false);
    const auto s8 = encode_ble_coded_symbols(in2, /*is_s8=*/true);
    ASSERT_EQ(s2.size(), 386u); // 80 pre + 256 AA + 16 CI + 24 TERM1 + (2 + 3)*2 Block 2
    ASSERT_EQ(s8.size(), 416u); // 80 pre + 256 AA + 16 CI + 24 TERM1 + (2 + 3)*8 Block 2
    EXPECT_EQ(std::vector<std::uint8_t>(s2.begin() + 376, s2.begin() + 380),
              (std::vector<std::uint8_t>{1u, 1u, 1u, 0u}));
    EXPECT_EQ(std::vector<std::uint8_t>(s8.begin() + 376, s8.begin() + 392),
              bitstr_to_vec("1100110011000011"));
}

TEST(SpecTruthTablesTest, ThreeGppAllSevenCrcPolynomialsGoldAndCazacPrachBijection) {
    using namespace astrolabe::standards;

    // 1. TS 38.212 §5.1 / TS 36.212 §5.1.1: GF(2) impulse {1} -> exact printed generator polynomial low L bits!
    struct CrcSpecRow {
        threegpp::CrcType type;
        std::size_t width;
        std::uint32_t expected_poly_low_bits;
    };
    static constexpr std::array<CrcSpecRow, 7> kCrcSpecs{{
        {threegpp::CrcType::Crc6, 6, 0x21u},         // D^6 + D^5 + 1
        {threegpp::CrcType::Crc8, 8, 0x9Bu},         // D^8 + D^7 + D^4 + D^3 + D + 1
        {threegpp::CrcType::Crc11, 11, 0x621u},      // D^11 + D^10 + D^9 + D^5 + 1
        {threegpp::CrcType::Crc16, 16, 0x1021u},     // D^16 + D^12 + D^5 + 1
        {threegpp::CrcType::Crc24A, 24, 0x864CFBu},  // TS 38.212 §5.1 g_CRC24A(D)
        {threegpp::CrcType::Crc24B, 24, 0x800063u},  // TS 38.212 §5.1 g_CRC24B(D)
        {threegpp::CrcType::Crc24C, 24, 0xB2B117u},  // TS 38.212 §5.1 g_CRC24C(D)
    }};
    const std::array<std::uint8_t, 1> kOne{{1u}};
    const auto msg = threegpp::generate_gold_bits(0x12345u, 73);
    for (const auto& row : kCrcSpecs) {
        EXPECT_EQ(threegpp::crc_bit_width(row.type), row.width);
        const auto imp_crc = threegpp::compute_crc_bits(kOne, row.type);
        EXPECT_EQ(bits_msb_to_u32(imp_crc), row.expected_poly_low_bits);

        auto with_crc = threegpp::append_crc_bits(msg, row.type, 0xBEEFu);
        EXPECT_TRUE(threegpp::verify_crc_bits(with_crc, row.type, 0xBEEFu));
        EXPECT_FALSE(threegpp::verify_crc_bits(with_crc, row.type, 0xBEE0u));
        with_crc[31] ^= 1u;
        EXPECT_FALSE(threegpp::verify_crc_bits(with_crc, row.type, 0xBEEFu));
    }
}

TEST(SpecTruthTablesTest, ThreeGppGoldCazacLteLen24AndNormativePrachRootTable) {
    using namespace astrolabe::standards;

    // TS 38.211 §5.2.1 Gold slice equivalence & Zadoff-Chu CAZAC zero-autocorrelation property
    const auto full_gold = threegpp::generate_gold_bits(0x5A5A5u, 500);
    const auto slice_gold = threegpp::generate_gold_slice(0x5A5A5u, 137, 200);
    EXPECT_TRUE(std::equal(slice_gold.begin(), slice_gold.end(), full_gold.begin() + 137));

    for (std::size_t u = 1; u <= 17; ++u) {
        auto zc = threegpp::generate_zadoff_chu(139, u, 0);
        ASSERT_TRUE(zc.has_value());
        for (std::size_t tau : {1u, 7u, 69u, 138u}) {
            std::complex<double> ac{0.0, 0.0};
            for (std::size_t n = 0; n < 139; ++n) {
                ac += std::complex<double>((*zc)[n].real(), (*zc)[n].imag()) *
                      std::conj(std::complex<double>((*zc)[(n + tau) % 139].real(),
                                                     (*zc)[(n + tau) % 139].imag()));
            }
            EXPECT_LT(std::abs(ac) / 139.0, 1e-5) << "CAZAC autocorrelation broken for u=" << u;
        }
    }

    // 3. TS 36.211 Table 5.7.2-4 / TS 38.211 Table 6.3.3.1-3 exact interior roots + Table 5.5.1.2-2 len-24
    constexpr std::array<std::size_t, 8> kRoots76To83{{95, 744, 202, 637, 190, 649, 181, 658}};
    for (std::size_t k = 0; k < kRoots76To83.size(); ++k) {
        EXPECT_EQ(threegpp::lookup_3gpp_prach_physical_root(76 + k, 839), kRoots76To83[k]);
    }
    auto lte24 = threegpp::generate_low_papr_sequence(24, 0, 0, 0.0, true);
    auto nr24 = threegpp::generate_low_papr_sequence(24, 0, 0, 0.0, false);
    ASSERT_TRUE(lte24 && nr24);
    EXPECT_NE(*lte24, *nr24);
    std::set<std::size_t> roots839, roots139;
    for (std::size_t i = 0; i < 838; ++i) roots839.insert(threegpp::lookup_3gpp_prach_physical_root(i, 839));
    for (std::size_t i = 0; i < 138; ++i) roots139.insert(threegpp::lookup_3gpp_prach_physical_root(i, 139));
    EXPECT_EQ(roots839.size(), 838u);
    EXPECT_EQ(roots139.size(), 138u);
}

TEST(SpecTruthTablesTest, ThreeGppNrQcLdpcFullGraphsAllLiftingSetsAndPolarSpecs) {
    using namespace astrolabe::standards;

    const auto& bg1 = nr::get_nr_ldpc_bg1();
    const auto& bg2 = nr::get_nr_ldpc_bg2();
    EXPECT_EQ(bg1.kb, 22u);
    EXPECT_EQ(bg1.mb, 46u);
    EXPECT_EQ(bg1.nb, 68u);
    EXPECT_EQ(bg2.kb, 10u);
    EXPECT_EQ(bg2.mb, 42u);
    EXPECT_EQ(bg2.nb, 52u);

    // Exercise distinct lifting sets i_LS in {0, 1, 3, 6, 7} across BG2 and BG1 + RV0..3
    for (std::size_t pay : {73u, 176u, 204u, 212u, 224u, 1100u}) {
        const auto m = threegpp::generate_gold_bits(static_cast<std::uint32_t>(0x1230u + pay), pay);
        const std::size_t e_bits = pay * 3;
        auto cw = nr::nr_ldpc_encode_tb(m, e_bits, 0.35, pay % 4u, 4);
        ASSERT_TRUE(cw.has_value());
        std::vector<float> llrs(cw->size());
        for (std::size_t i = 0; i < cw->size(); ++i) llrs[i] = (*cw)[i] ? -5.0f : 5.0f;
        auto dec = nr::nr_ldpc_decode_tb(llrs, m.size(), 0.35, pay % 4u, 15, 4);
        ASSERT_TRUE(dec.has_value() && dec->crc_pass);
        EXPECT_EQ(dec->payload_bits, m);
    }

    // DL Polar I_IL input interleaver (TS 38.212 Table 5.3.1.1-1) + UL PC-Polar (12 <= A <= 19, Crc6)
    const auto dci32 = threegpp::generate_gold_bits(0xDC1u, 32);
    auto dl_pol = nr::nr_polar_encode_with_crc(dci32, threegpp::CrcType::Crc24C, 256, 0x4601u, true);
    ASSERT_TRUE(dl_pol.has_value());
    std::vector<float> dl_llr(dl_pol->size());
    for (std::size_t i = 0; i < dl_pol->size(); ++i) dl_llr[i] = (*dl_pol)[i] ? -5.0f : 5.0f;
    auto dl_dec = nr::nr_polar_decode_with_crc(dl_llr, 32, threegpp::CrcType::Crc24C, 0x4601u, true);
    ASSERT_TRUE(dl_dec.has_value() && dl_dec->crc_pass);
    EXPECT_EQ(dl_dec->payload_bits, dci32);

    const auto uci16 = threegpp::generate_gold_bits(0x777u, 16);
    for (std::size_t e_pc : {64u, 256u}) {
        auto pc_pol = nr::nr_polar_encode_with_crc(uci16, threegpp::CrcType::Crc6, e_pc, 0, false);
        ASSERT_TRUE(pc_pol.has_value());
        std::vector<float> pllr(pc_pol->size());
        for (std::size_t i = 0; i < pc_pol->size(); ++i) pllr[i] = (*pc_pol)[i] ? -4.5f : 4.5f;
        auto pdec = nr::nr_polar_decode_with_crc(pllr, uci16.size(), threegpp::CrcType::Crc6, 0, false);
        ASSERT_TRUE(pdec.has_value() && pdec->crc_pass);
        EXPECT_EQ(pdec->payload_bits, uci16);
    }
}

TEST(SpecTruthTablesTest, WifiAnnexFLdpcSpotsAndOfdmaSigRules) {
    using namespace astrolabe::standards;
    EXPECT_EQ(wifi::detail::get_ldpc_spec(wifi::WifiCodeRate::R2_3, 648).r_mid, 4u);
    EXPECT_EQ(wifi::detail::get_ldpc_spec(wifi::WifiCodeRate::R3_4, 648).r_mid, 3u);
    EXPECT_EQ(wifi::detail::lookup_hb_shift(wifi::detail::get_ldpc_spec(wifi::WifiCodeRate::R2_3, 648), wifi::WifiCodeRate::R2_3, 1, 0), 10);
    EXPECT_EQ(wifi::detail::lookup_hb_shift(wifi::detail::get_ldpc_spec(wifi::WifiCodeRate::R3_4, 648), wifi::WifiCodeRate::R3_4, 0, 0), 16);
    EXPECT_EQ(wifi::detail::lookup_hb_shift(wifi::detail::get_ldpc_spec(wifi::WifiCodeRate::R2_3, 1296), wifi::WifiCodeRate::R2_3, 4, 4), 12);
    EXPECT_EQ(wifi::detail::lookup_hb_shift(wifi::detail::get_ldpc_spec(wifi::WifiCodeRate::R2_3, 1944), wifi::WifiCodeRate::R2_3, 7, 0), 58);
    EXPECT_EQ(wifi::detail::lookup_hb_shift(wifi::detail::get_ldpc_spec(wifi::WifiCodeRate::R3_4, 1944), wifi::WifiCodeRate::R3_4, 5, 0), 26);

    using namespace wifi::detail::sig_util;
    EXPECT_EQ(build_ieee_ofdma_ru_plan(wifi::WifiBandwidth::Bw20, 52, 0, false).subblock_codes[0], 15u);
    EXPECT_EQ(build_ieee_ofdma_ru_plan(wifi::WifiBandwidth::Bw20, 106, 0, false).subblock_codes[0], 128u);
    EXPECT_EQ(build_ieee_ofdma_ru_plan(wifi::WifiBandwidth::Bw20, 52, 0, true).subblock_codes[0], 15u);
    EXPECT_EQ(build_ieee_ofdma_ru_plan(wifi::WifiBandwidth::Bw20, 106, 0, true).subblock_codes[0], 25u);
    EXPECT_EQ(build_ieee_ofdma_ru_plan(wifi::WifiBandwidth::Bw80, 242, 0, true).subblock_codes[0], 64u);
    EXPECT_EQ(build_ieee_ofdma_ru_plan(wifi::WifiBandwidth::Bw80, 484, 0, true).subblock_codes[0], 72u);
    EXPECT_EQ(build_ieee_ofdma_ru_plan(wifi::WifiBandwidth::Bw160, 996, 0, true).subblock_codes[0], 80u);
    EXPECT_EQ(build_ieee_ofdma_ru_plan(wifi::WifiBandwidth::Bw160, 996, 0, true).subblock_codes[1], 30u);
    EXPECT_EQ(build_ieee_ofdma_ru_plan(wifi::WifiBandwidth::Bw160, 996, 0, false).subblock_codes[1], 115u);
    const auto he_pe = wifi::detail::decode_hesiga_bits(
        wifi::detail::encode_hesiga_su_bits(wifi::WifiBandwidth::Bw20, 7, 1, 0, true, false, 4, 2, true), false);
    EXPECT_TRUE(he_pe.valid && he_pe.pe_disambig);
    const std::size_t n_no_pe = wifi::detail::recover_ppdu_num_data_syms(
        wifi::WifiStandard::Dot11ax, 25, 1, false, false, 0, 0, false, 2);
    const std::size_t n_with_pe = wifi::detail::recover_ppdu_num_data_syms(
        wifi::WifiStandard::Dot11ax, 25, 1, false, true, 0, 0, false, 2);
    EXPECT_EQ(n_with_pe + 1, n_no_pe);
    EXPECT_EQ(wifi::detail::ht_vht_subband_gamma(wifi::WifiStandard::Dot11ac, wifi::WifiBandwidth::Bw40, 10),
              astrolabe::ComplexF(0.0f, 1.0f));
}

TEST(SpecTruthTablesTest, WifiAnnexFQcLdpcAllTwelveMatricesAndLteTurboTbccRvs) {
    using namespace astrolabe::standards;

    // 1. IEEE 802.11-2020 Annex F: all 12 QC-LDPC base matrices (3 block lengths x 4 rates)
    static constexpr std::array<std::size_t, 3> kBlockLens{{648, 1296, 1944}};
    static constexpr std::array<wifi::WifiCodeRate, 4> kRates{{
        wifi::WifiCodeRate::R1_2, wifi::WifiCodeRate::R2_3,
        wifi::WifiCodeRate::R3_4, wifi::WifiCodeRate::R5_6,
    }};
    for (std::size_t L : kBlockLens) {
        for (wifi::WifiCodeRate r : kRates) {
            const std::size_t k = wifi::ldpc_info_bits_per_block(r, L);
            const auto info = threegpp::generate_gold_bits(static_cast<std::uint32_t>(L + k), k);
            auto cw = wifi::ldpc_encode_block(info, r, L);
            ASSERT_EQ(cw.size(), L);
            EXPECT_TRUE(wifi::ldpc_verify_syndrome(cw, r, L));
            cw[L / 3] ^= 1u;
            EXPECT_FALSE(wifi::ldpc_verify_syndrome(cw, r, L));
            EXPECT_EQ(wifi::ldpc_decode_block(cw, r, L, 15), info);
        }
    }

    // 2. TS 36.212 §5.1.3.1 LTE TBCC (K=7, G=[133,171,165]_8) & §5.1.3.2 QPP Turbo RV0..3 + segmented CBs
    const auto dci28 = threegpp::generate_gold_bits(0x31415u, 28);
    auto tbcc_cw = lte::lte_tbcc_encode_ratematch(dci28, 108);
    ASSERT_TRUE(tbcc_cw.has_value());
    std::vector<float> tbcc_llr(tbcc_cw->size());
    for (std::size_t i = 0; i < tbcc_cw->size(); ++i) tbcc_llr[i] = (*tbcc_cw)[i] ? -4.0f : 4.0f;
    auto tbcc_dec = lte::lte_tbcc_deratematch_decode(tbcc_llr, dci28.size());
    ASSERT_TRUE(tbcc_dec.has_value());
    EXPECT_EQ(*tbcc_dec, dci28);

    const auto tb104 = threegpp::generate_gold_bits(0x27182u, 104);
    for (std::size_t rv = 0; rv < 4; ++rv) {
        auto tcw = lte::lte_turbo_encode_tb(tb104, 384, rv);
        ASSERT_TRUE(tcw.has_value());
        std::vector<float> tllr(tcw->size());
        for (std::size_t i = 0; i < tcw->size(); ++i) tllr[i] = (*tcw)[i] ? -5.0f : 5.0f;
        auto tdec = lte::lte_turbo_decode_tb(tllr, tb104.size(), rv, 6);
        ASSERT_TRUE(tdec.has_value() && tdec->crc_pass);
        EXPECT_EQ(tdec->payload_bits, tb104);
    }

    const auto seg_tb = threegpp::generate_gold_bits(0x99AAu, 6400); // > 6144 -> 2 CBs with CRC24A + CRC24B!
    auto scw = lte::lte_turbo_encode_segmented_tb(seg_tb, 16000, 0);
    ASSERT_TRUE(scw.has_value());
    std::vector<float> sllr(scw->size());
    for (std::size_t i = 0; i < scw->size(); ++i) sllr[i] = (*scw)[i] ? -5.0f : 5.0f;
    auto sdec = lte::lte_turbo_decode_segmented_tb(sllr, seg_tb.size(), 0, 6);
    ASSERT_TRUE(sdec.has_value() && sdec->crc_pass);
    EXPECT_EQ(sdec->payload_bits, seg_tb);
}

TEST(SpecTruthTablesTest, BluetoothClassicHec8InitAndAirBitOrder) {
    using namespace astrolabe::standards;

    // Bluetooth Core v5.4 Vol 2 Part B §7.1.1 HEC-8: LFSR initializes with UAP (LSB at pos 0)
    // and shifts out MSB-first (bit-reversed into LSB-first transmission order). Verify both
    // all-zero header (0xE7) and a non-palindromic non-zero header (LFSR 0x2C -> air 0x34).
    auto ref_hec8 = [](const std::array<std::uint8_t, 10>& hdr, std::uint8_t uap) {
        std::uint8_t lfsr = uap;
        for (std::uint8_t b : hdr) {
            const std::uint8_t fb = static_cast<std::uint8_t>(((lfsr >> 7) ^ b) & 1u);
            lfsr = static_cast<std::uint8_t>((lfsr << 1) & 0xFFu);
            if (fb) lfsr ^= 0xA7u;
        }
        std::uint8_t rev = 0;
        for (int i = 0; i < 8; ++i) rev |= static_cast<std::uint8_t>(((lfsr >> (7 - i)) & 1u) << i);
        return std::pair{lfsr, rev};
    };
    const std::array<std::uint8_t, 10> zero_hdr{};
    EXPECT_EQ(bt_detail::compute_bt_hec8(zero_hdr, 0x47u), ref_hec8(zero_hdr, 0x47u).second);
    const std::array<std::uint8_t, 10> non_pal_hdr{1, 0, 0, 0, 1, 0, 0, 1, 1, 1};
    const auto [raw_lfsr, air_hec] = ref_hec8(non_pal_hdr, 0x47u);
    EXPECT_EQ(raw_lfsr, 0x2Cu);
    EXPECT_EQ(air_hec, 0x34u);
    EXPECT_NE(raw_lfsr, air_hec);
    EXPECT_EQ(bt_detail::compute_bt_hec8(non_pal_hdr, 0x47u), air_hec);
}

} // namespace
} // namespace astrolabe::test
