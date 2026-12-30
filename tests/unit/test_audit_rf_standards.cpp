#include "../test_utils.hpp"

#include "lte_internal.hpp"
#include "nr_internal.hpp"
#include "wifi_coding.hpp"

#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/ca_combiner.hpp>
#include <astrolabe/standards/3gpp/crc_and_rm.hpp>
#include <astrolabe/standards/3gpp/phy_common.hpp>
#include <astrolabe/standards/3gpp/rf_spectrum_time.hpp>
#include <astrolabe/standards/bluetooth/bt_module.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>
#include <astrolabe/standards/lte/lte_module.hpp>
#include <astrolabe/standards/nr/nr_module.hpp>
#include <astrolabe/standards/wifi/wifi_ldpc.hpp>
#include <astrolabe/standards/wifi/wifi_module.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace astrolabe::test {
namespace {

CalibratedIqBurst make_scaled_burst(const IdealBasebandWaveform& wf,
                                    double power_dbm = -10.0,
                                    double fc_hz = 3.5e9) {
    CalibratedIqBurst b;
    b.meta.center_freq_hz = fc_hz;
    b.meta.sample_rate_hz = wf.sample_rate_hz;
    b.meta.bandwidth_hz = std::max(wf.occupied_bw_hz, wf.sample_rate_hz * 0.8);
    b.meta.num_channels = std::max<std::size_t>(1, wf.num_channels);
    b.meta.samples_per_channel = wf.samples.size() / b.meta.num_channels;
    const float gain = static_cast<float>(std::pow(10.0, power_dbm / 20.0));
    b.samples.resize(wf.samples.size());
    for (std::size_t i = 0; i < wf.samples.size(); ++i) b.samples[i] = wf.samples[i] * gain;
    return b;
}

TEST(AuditRfStandardsTest, GprfGateBoundsAndBluetoothStrictParamsAndShortBr) {
    auto gprf = standards::create_gprf_module();
    auto gdemod = gprf->create_demodulator();
    CalibratedIqBurst gb;
    gb.meta = {.center_freq_hz = 2.4e9, .sample_rate_hz = 10e6, .bandwidth_hz = 5e6,
               .num_channels = 1, .samples_per_channel = 1024};
    gb.samples.assign(1024, ComplexF{0.1f, 0.0f});
    EXPECT_FALSE(gdemod->analyze(gb, {{"mode", "GATED"}, {"gate_dbm", "-250"}}).has_value());
    EXPECT_FALSE(gdemod->analyze(gb, {{"mode", "GATED"}, {"gate_dbm", "150"}}).has_value());

    auto bt = standards::create_bluetooth_module();
    auto bt_gen = bt->create_waveform_generator();
    auto bt_dem = bt->create_demodulator();
    EXPECT_FALSE(bt_gen->generate({{"mode", "BLE1M"}, {"payload", "BOGUS"}}).has_value());
    EXPECT_FALSE(bt_gen->generate({{"mode", "BLE1M"}, {"whiten", "MAYBE"}}).has_value());
    EXPECT_TRUE(bt_gen->generate({{"mode", "BLE1M"}, {"whiten", "ON"}}).has_value());
    EXPECT_TRUE(bt_gen->generate({{"mode", "BLE1M"}, {"whiten", "FALSE"}}).has_value());

    // Classic BR DH3 28-30 byte packets previously fell under the old 400-bit 2-byte header cutoff.
    for (const char* len_s : {"28", "30"}) {
        const ParameterMap pm{{"mode", "BR"}, {"len", len_s}, {"payload", "11110000"}, {"whiten", "0"}, {"srate", "8e6"}};
        auto wf = bt_gen->generate(pm);
        ASSERT_TRUE(wf.has_value()) << wf.error().message;
        auto res = bt_dem->analyze(make_scaled_burst(*wf, -10.0, 2.441e9), pm);
        ASSERT_TRUE(res.has_value()) << res.error().message;
        EXPECT_TRUE(res->pass);
        const double df1 = ASTROLABE_EXPECT_METRIC(res, "DELTA_F1_AVG");
        EXPECT_GE(df1, 140e3);
        EXPECT_LE(df1, 175e3);
    }
}

TEST(AuditRfStandardsTest, WifiPpduTimeCapVhtSigBMultiEsBccLdpcRationalAndHeTb) {
    using namespace astrolabe::standards::wifi;
    auto mod = standards::create_wifi_module();
    auto gen = mod->create_waveform_generator();
    auto dem = mod->create_demodulator();

    // 11a MCS 0 (6 Mbps) with 4095B exceeds IEEE 802.11 aPPDUMaxTime (5484 us).
    EXPECT_FALSE(gen->generate({{"mode", "11AG"}, {"mcs", "0"}, {"len", "4095"}}).has_value());
    // Invalid VHT MCS/NSS combinations per IEEE 802.11ac Tables 21-38 & 21-42.
    EXPECT_FALSE(gen->generate({{"mode", "11AC"}, {"bw", "80"}, {"mcs", "6"}, {"nss", "3"}}).has_value());
    EXPECT_FALSE(gen->generate({{"mode", "11AC"}, {"bw", "160"}, {"mcs", "9"}, {"nss", "3"}}).has_value());

    // Multi-encoder BCC (N_ES = 2 for VHT 160 MHz MCS 8 NSS 1) round-trips bit-exact.
    EXPECT_EQ(compute_ieee_bcc_nes(WifiStandard::Dot11ac, 468, 8, 1, WifiCodeRate::R3_4), 2u);
    std::vector<std::uint8_t> info(240, 0u);
    for (std::size_t i = 0; i < 228; ++i) info[i] = static_cast<std::uint8_t>((i * 7 + 3) & 1u);
    const auto enc = bcc_encode_multi_es(info, WifiCodeRate::R3_4, 2, 4);
    const auto dec = bcc_viterbi_decode_multi_es(enc, WifiCodeRate::R3_4, 2, 4);
    ASSERT_EQ(dec.size(), info.size());
    EXPECT_EQ(dec, info);

    // End-to-end VHT 160 MHz MCS 8 BCC loopback exercises 117->234 VHT-SIG-B and N_ES=2 BCC tailing.
    const ParameterMap vht_pm{
        {"mode", "11AC"}, {"bw", "160"}, {"mcs", "8"}, {"coding", "BCC"}, {"len", "128"}};
    auto wf_vht = gen->generate(vht_pm);
    ASSERT_TRUE(wf_vht.has_value()) << wf_vht.error().message;
    auto res_vht = dem->analyze(make_scaled_burst(*wf_vht, -10.0, 5.25e9), vht_pm);
    ASSERT_TRUE(res_vht.has_value()) << res_vht.error().message;
    EXPECT_DOUBLE_EQ(ASTROLABE_EXPECT_METRIC(res_vht, "PAYLOAD_CRC_PASS"), 1.0);

    // 996-tone MCS 9 (1024-QAM R=5/6) exact rational N_DBPS pre-FEC padding round-trip.
    int a_init = 4;
    std::size_t n_sym_init = 0;
    const std::size_t n_pld = compute_pre_fec_padded_bits(
        4096, 980, 10, 1, WifiCodeRate::R5_6, true, a_init, n_sym_init);
    const std::size_t rec_pld =
        recover_pre_fec_n_pld(n_sym_init, a_init, 980, 10, 1, WifiCodeRate::R5_6, true);
    EXPECT_EQ(rec_pld, n_pld);

    // HE-TB RX rejects invalid params (ru=999 / mcs=99) and matches full-BW default when ru is omitted.
    const ParameterMap tb_pm{{"mode", "11AX"}, {"ppdu", "HE_TB"}, {"bw", "20"}, {"mcs", "4"}, {"len", "64"}};
    auto wf_tb = gen->generate(tb_pm);
    ASSERT_TRUE(wf_tb.has_value()) << wf_tb.error().message;
    const auto tb_burst = make_scaled_burst(*wf_tb, -10.0, 5.18e9);
    EXPECT_FALSE(dem->analyze(tb_burst, {{"mode", "11AX"}, {"ppdu", "HE_TB"}, {"ru", "999"}}).has_value());
    EXPECT_FALSE(dem->analyze(tb_burst, {{"mode", "11AX"}, {"ppdu", "HE_TB"}, {"mcs", "99"}}).has_value());
    auto res_tb = dem->analyze(tb_burst, tb_pm);
    ASSERT_TRUE(res_tb.has_value()) << res_tb.error().message;
    EXPECT_DOUBLE_EQ(ASTROLABE_EXPECT_METRIC(res_tb, "PAYLOAD_CRC_PASS"), 1.0);
}

TEST(AuditRfStandardsTest, ThreeGppRm32RankPuschUciScalingIbeScsAndAclrNan) {
    using namespace astrolabe::standards::threegpp;
    const std::vector<std::uint8_t> u11{1, 0, 1, 1, 0, 1, 0, 0, 1, 1, 1};
    EXPECT_FALSE(encode_rm32_uci_bits(u11, 16).has_value());
    EXPECT_FALSE(decode_rm32_uci_llrs(std::vector<float>(16, 1.0f), 11).has_value());
    auto enc17 = encode_rm32_uci_bits(u11, 17);
    ASSERT_TRUE(enc17.has_value());
    std::vector<float> llr17(17);
    for (std::size_t i = 0; i < 17; ++i) llr17[i] = (*enc17)[i] ? -5.0f : 5.0f;
    auto dec17 = decode_rm32_uci_llrs(llr17, 11);
    ASSERT_TRUE(dec17.has_value());
    EXPECT_EQ(*dec17, u11);

    // LTE PUSCH 1-RB QPSK with 11-bit muxed UCI now scales uci_syms for full-rank RM(32,11).
    auto lte = standards::create_lte_module();
    const ParameterMap lte_pm{{"dir", "UL"}, {"bw", "5"}, {"ch", "PUSCH"}, {"rb_num", "1"},
                              {"mod", "QPSK"}, {"mux_uci", "1"}, {"uci_bits", "11"}};
    auto wf_lte = lte->create_waveform_generator()->generate(lte_pm);
    ASSERT_TRUE(wf_lte.has_value()) << wf_lte.error().message;
    auto res_lte = lte->create_demodulator()->analyze(make_scaled_burst(*wf_lte, -10.0, 1.95e9), lte_pm);
    ASSERT_TRUE(res_lte.has_value()) << res_lte.error().message;
    EXPECT_DOUBLE_EQ(ASTROLABE_EXPECT_METRIC(res_lte, "UCI_PASS"), 1.0);

    // NR PUSCH dynamically scales UCI symbols for 64-bit Polar UCI and rejects impossible 1-RB 128b PI2BPSK.
    auto nr = standards::create_nr_module();
    const ParameterMap nr_ok{{"dir", "UL"}, {"bw", "20"}, {"scs", "30"}, {"ch", "PUSCH"},
                             {"rb_num", "10"}, {"mod", "QPSK"}, {"mux_uci", "1"}, {"uci_bits", "64"}};
    auto wf_nr = nr->create_waveform_generator()->generate(nr_ok);
    ASSERT_TRUE(wf_nr.has_value()) << wf_nr.error().message;
    auto res_nr = nr->create_demodulator()->analyze(make_scaled_burst(*wf_nr, -10.0, 3.5e9), nr_ok);
    ASSERT_TRUE(res_nr.has_value()) << res_nr.error().message;
    EXPECT_DOUBLE_EQ(ASTROLABE_EXPECT_METRIC(res_nr, "UCI_PASS"), 1.0);
    EXPECT_FALSE(nr->create_waveform_generator()
                     ->generate({{"dir", "UL"}, {"bw", "20"}, {"scs", "30"}, {"ch", "PUSCH"},
                                 {"rb_num", "1"}, {"mod", "PI2BPSK"}, {"mux_uci", "1"}, {"uci_bits", "128"}})
                     .has_value());

    // NR IBE: zero-energy grid must fail; 60 kHz SCS loosens -57 dBm floor by +6 dB vs 15 kHz
    // on non-DC / non-IQ-image unallocated RB (rb=3 out of 10 RBs).
    ResourceGrid zero_g(14, 120);
    EXPECT_FALSE(evaluate_inband_emissions(zero_g, 0, 4).pass);
    ResourceGrid scs_g(14, 120);
    for (std::size_t l = 0; l < 14; ++l) {
        auto row = scs_g.symbol_row(l);
        for (std::size_t k = 0; k < 24; ++k) row[k] = ComplexF{1.0f, 0.0f};
        for (std::size_t k = 36; k < 48; ++k) row[k] = ComplexF{0.08f, 0.0f};
    }
    const auto ibe15 = evaluate_inband_emissions(scs_g, 0, 2, ModScheme::Qam64, 8.0, false, {}, -35.0, 15.0);
    const auto ibe60 = evaluate_inband_emissions(scs_g, 0, 2, ModScheme::Qam64, 8.0, false, {}, -35.0, 60.0);
    EXPECT_NEAR(ibe60.worst_margin_db - ibe15.worst_margin_db, 6.0206, 0.25);

    // ACLR NaN must never be masked by std::max.
    AclrResult bad_aclr;
    bad_aclr.available = true;
    bad_aclr.worst_adj_dbc = -40.0;
    bad_aclr.utra1_available = true;
    bad_aclr.utra1_lower_dbc = -40.0;
    bad_aclr.utra1_upper_dbc = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(check_3gpp_aclr_pass(bad_aclr, -30.0, -33.0, -36.0));
}

TEST(AuditRfStandardsTest, TwoCcShortBurstActiveDcPucchCropAndFecClamping) {
    using namespace astrolabe::standards;
    auto nr = create_nr_module();
    auto nr_gen = nr->create_waveform_generator();
    auto nr_dem = nr->create_demodulator();
    auto fft = dsp::create_default_fft_backend();

    // 2CC short-burst SRS combine must normalize ON-burst RMS to ~0 dBm (not +11 dB).
    const ParameterMap srs_pm{{"ch", "SRS"}, {"bw", "20"}, {"scs", "30"}, {"srs_symbols", "1"}};
    auto wf_srs = nr_gen->generate(srs_pm);
    ASSERT_TRUE(wf_srs.has_value());
    auto wf_2cc = threegpp::combine_2cc_waveforms(*wf_srs, *wf_srs, -10e6, 10e6, 61.44e6, 40e6);
    ASSERT_TRUE(wf_2cc.has_value());
    const std::size_t tail = wf_2cc->samples.size() / 14u;
    const auto p_tail = dsp::compute_power_stats_mw(
        std::span<const ComplexF>(wf_2cc->samples.data() + wf_2cc->samples.size() - tail, tail));
    EXPECT_NEAR(10.0 * std::log10(std::max(1e-20, p_tail.mean_mw)), 0.0, 1.0);

    // Burst-gated LO DC injected ONLY on active SRS symbol 13 must be cleanly removed (EVM < 2%).
    auto srs_b = make_scaled_burst(*wf_srs, -10.0, 3.5e9);
    const std::size_t act_start = srs_b.samples.size() - (srs_b.samples.size() / 14u);
    for (std::size_t i = act_start; i < srs_b.samples.size(); ++i) srs_b.samples[i] += ComplexF{0.05f, -0.04f};
    auto res_dc = nr_dem->analyze(srs_b, srs_pm);
    ASSERT_TRUE(res_dc.has_value()) << res_dc.error().message;
    EXPECT_LT(ASTROLABE_EXPECT_METRIC(res_dc, "EVM_RMS_PCT"), 2.0);

    // NR SRS Comb-4 rejects rb_num=1 directly in generate_nr_srs.
    nr::NrResolvedConfig bad_srs;
    bad_srs.ul_ch = nr::NrUlChannel::Srs;
    bad_srs.srs_ktc = 4;
    bad_srs.rb_num = 1;
    EXPECT_FALSE(nr::generate_nr_srs(bad_srs, *fft).has_value());

    // Burst-triggered short captures (< slot_len) for NR PUCCH F0 & F2 sync and pass UCI_PASS.
    for (const char* fmt : {"0", "2"}) {
        const ParameterMap pm{{"ch", "PUCCH"}, {"bw", "20"}, {"scs", "30"}, {"pucch_fmt", fmt},
                              {"uci_bits", (fmt[0] == '0') ? "2" : "12"}};
        auto wf_p = nr_gen->generate(pm);
        ASSERT_TRUE(wf_p.has_value()) << wf_p.error().message;
        auto full_b = make_scaled_burst(*wf_p, -10.0, 3.5e9);
        const std::size_t keep = (full_b.samples.size() * 3u) / 14u;
        full_b.samples.erase(full_b.samples.begin(),
                             full_b.samples.end() - static_cast<std::ptrdiff_t>(keep));
        full_b.meta.samples_per_channel = full_b.samples.size();
        auto res_p = nr_dem->analyze(full_b, pm);
        ASSERT_TRUE(res_p.has_value()) << res_p.error().message;
        EXPECT_DOUBLE_EQ(ASTROLABE_EXPECT_METRIC(res_p, "UCI_PASS"), 1.0);
    }
}

TEST(AuditRfStandardsTest, ThreeGppFecExtremeLlrClampingAndMultiCbCommonZc) {
    using namespace astrolabe::standards;
    // Extreme finite LLRs (+/-1e30f) never overflow Polar, NR LDPC (multi-CB common Zc), or LTE TBCC.
    const std::vector<std::uint8_t> p_bits(24, 1u);
    auto pol_enc = nr::nr_polar_encode_with_crc(p_bits, threegpp::CrcType::Crc11, 128, 0, false);
    ASSERT_TRUE(pol_enc.has_value());
    std::vector<float> huge_llrs(pol_enc->size());
    for (std::size_t i = 0; i < pol_enc->size(); ++i) huge_llrs[i] = (*pol_enc)[i] ? -1e30f : 1e30f;
    auto pol_dec = nr::nr_polar_decode_with_crc(huge_llrs, 24, threegpp::CrcType::Crc11, 0, false);
    ASSERT_TRUE(pol_dec.has_value() && pol_dec->crc_pass);

    const std::vector<std::uint8_t> tb_big(9000, 0u);
    auto ldpc_enc = nr::nr_ldpc_encode_tb(tb_big, 18000, 0.5, 0, 4);
    ASSERT_TRUE(ldpc_enc.has_value());
    std::vector<float> ldpc_llrs(ldpc_enc->size());
    for (std::size_t i = 0; i < ldpc_enc->size(); ++i) ldpc_llrs[i] = (*ldpc_enc)[i] ? -1e30f : 1e30f;
    auto ldpc_dec = nr::nr_ldpc_decode_tb(ldpc_llrs, 9000, 0.5, 0, 12, 4);
    ASSERT_TRUE(ldpc_dec.has_value() && ldpc_dec->crc_pass);

    const auto tbcc_in = threegpp::append_crc_bits(p_bits, threegpp::CrcType::Crc8);
    auto tbcc_enc = lte::lte_tbcc_encode_ratematch(tbcc_in, 192);
    ASSERT_TRUE(tbcc_enc.has_value());
    std::vector<float> tbcc_llrs(tbcc_enc->size());
    for (std::size_t i = 0; i < tbcc_enc->size(); ++i) tbcc_llrs[i] = (*tbcc_enc)[i] ? -1e30f : 1e30f;
    auto tbcc_dec = lte::lte_tbcc_deratematch_decode(tbcc_llrs, tbcc_in.size());
    ASSERT_TRUE(tbcc_dec.has_value() && *tbcc_dec == tbcc_in);
}

} // namespace
} // namespace astrolabe::test
