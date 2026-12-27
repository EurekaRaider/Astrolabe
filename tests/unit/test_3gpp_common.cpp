#include "../test_utils.hpp"

#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/rational_resampler.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/plugin/scpi_param_rule.hpp>
#include <astrolabe/standards/3gpp/annex_f_evm.hpp>
#include <astrolabe/standards/3gpp/ca_combiner.hpp>
#include <astrolabe/standards/3gpp/crc_and_rm.hpp>
#include <astrolabe/standards/3gpp/modulation_llr.hpp>
#include <astrolabe/standards/3gpp/ofdm_grid.hpp>
#include <astrolabe/standards/3gpp/param_merge.hpp>
#include <astrolabe/standards/3gpp/phy_common.hpp>
#include <astrolabe/standards/3gpp/rf_spectrum_time.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <random>
#include <span>
#include <vector>

namespace {

using namespace astrolabe;
using namespace astrolabe::standards::threegpp;

TEST(ThreeGppCommonTest, RationalResamplerAndScpiRules) {
    constexpr double fs_3gpp = 30.72e6;
    constexpr double fs_x310 = 100.0e6;
    constexpr double tone_hz = 2.4e6;
    std::vector<ComplexF> src(4096);
    for (std::size_t n = 0; n < src.size(); ++n) {
        const double ph = 2.0 * std::numbers::pi * tone_hz * static_cast<double>(n) / fs_3gpp;
        src[n] = ComplexF(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
    }

    auto up = dsp::resample_iq(src, fs_3gpp, fs_x310);
    ASSERT_TRUE(up.has_value());
    auto back = dsp::resample_iq(*up, fs_x310, fs_3gpp);
    ASSERT_TRUE(back.has_value());
    ASSERT_GE(back->size(), 4000u);

    // Exclude filter edge transients and verify power & waveform fidelity (< -50 dB error).
    const auto mid_orig = std::span<const ComplexF>(src.data() + 128, 3500);
    const auto mid_back = std::span<const ComplexF>(back->data() + 128, 3500);
    const double p_orig = dsp::compute_power_stats_mw(mid_orig).mean_mw;
    const double p_back = dsp::compute_power_stats_mw(mid_back).mean_mw;
    EXPECT_LT(std::abs(10.0 * std::log10(p_back / p_orig)), 0.05);

    double err2 = 0.0;
    for (std::size_t i = 0; i < mid_orig.size(); ++i) {
        err2 += static_cast<double>(std::norm(mid_back[i] - mid_orig[i]));
    }
    const double evm_pct = 100.0 * std::sqrt(err2 / static_cast<double>(mid_orig.size()));
    EXPECT_LT(evm_pct, 0.35);

    constexpr std::array<ScpiParamRule, 3> rules{{
        {"PRESet", "preset", "", "NONE", "", ScpiParamArity::Single},
        {"CC#:BW", "cc#.bw", "", "20", "", ScpiParamArity::Single},
        {"CC#:PUSCh:RB", "cc#.rb_start", "cc#.rb_num", "0", "100", ScpiParamArity::PairCsv},
    }};
    ParameterMap pm;
    std::optional<std::string> qout;
    const std::vector<std::string> sub_rb{"CC1", "PUSC", "RB"};
    EXPECT_TRUE(matches_scpi_param_rule(rules, sub_rb));
    auto r1 = apply_scpi_param_rules(rules, sub_rb, std::vector<std::string>{"10", "50"}, false, pm, qout);
    ASSERT_TRUE(r1 && *r1);
    EXPECT_EQ(pm["cc1.rb_start"], "10");
    EXPECT_EQ(pm["cc1.rb_num"], "50");
    auto r2 = apply_scpi_param_rules(rules, sub_rb, {}, true, pm, qout);
    ASSERT_TRUE(r2 && *r2 && qout.has_value());
    EXPECT_EQ(*qout, "10,50");
}

TEST(ThreeGppCommonTest, SequencesCrcRateMatchAndModulation) {
    const auto g1 = generate_gold_bits(0x12345u, 128);
    std::vector<std::uint8_t> msg(96);
    for (std::size_t i = 0; i < msg.size(); ++i) msg[i] = static_cast<std::uint8_t>((i * 7 + 3) & 1u);
    const auto scr = scramble_bits_gold(msg, 0x55AAu);
    std::vector<float> llrs(scr.size());
    for (std::size_t i = 0; i < scr.size(); ++i) llrs[i] = scr[i] ? -6.0f : 6.0f;
    const auto descr = descramble_llrs_gold(llrs, 0x55AAu);
    for (std::size_t i = 0; i < msg.size(); ++i) {
        EXPECT_EQ((descr[i] < 0.0f ? 1u : 0u), msg[i]);
    }
    EXPECT_EQ(g1.size(), 128u);

    auto zc0 = generate_zadoff_chu(139, 25, 0);
    auto zc5 = generate_zadoff_chu(139, 25, 5);
    ASSERT_TRUE(zc0 && zc5);
    ComplexF corr0{0.0f, 0.0f};
    ComplexF corr5{0.0f, 0.0f};
    for (std::size_t n = 0; n < 139; ++n) {
        corr0 += (*zc0)[n] * std::conj((*zc0)[n]);
        corr5 += (*zc0)[n] * std::conj((*zc5)[n]);
    }
    EXPECT_NEAR(corr0.real(), 139.0f, 1e-3f);
    EXPECT_LT(std::abs(corr5), 1e-3f);

    for (std::size_t len : {6u, 12u, 18u, 24u, 36u, 120u}) {
        auto lp = generate_low_papr_sequence(len, 3, 0, 0.2);
        ASSERT_TRUE(lp.has_value());
        EXPECT_EQ(lp->size(), len);
    }
}

TEST(ThreeGppCommonTest, CrcSmallUciAndModulationLlrRoundtrip) {
    const auto g1 = generate_gold_bits(0x12345u, 128);
    std::vector<std::uint8_t> msg(96);
    for (std::size_t i = 0; i < msg.size(); ++i) msg[i] = static_cast<std::uint8_t>((i * 7 + 3) & 1u);

    for (CrcType ct : {CrcType::Crc6, CrcType::Crc8, CrcType::Crc11, CrcType::Crc16,
                       CrcType::Crc24A, CrcType::Crc24B, CrcType::Crc24C}) {
        auto with_crc = append_crc_bits(msg, ct, 0xBEEFu);
        EXPECT_TRUE(verify_crc_bits(with_crc, ct, 0xBEEFu));
        with_crc[10] ^= 1u;
        EXPECT_FALSE(verify_crc_bits(with_crc, ct, 0xBEEFu));
    }

    for (std::size_t k = 1; k <= 11; ++k) {
        std::vector<std::uint8_t> uci(k);
        for (std::size_t i = 0; i < k; ++i) uci[i] = static_cast<std::uint8_t>((i + 1) & 1u);
        auto enc = encode_small_uci_bits(uci, 48);
        ASSERT_TRUE(enc.has_value());
        std::vector<float> uci_llrs(48);
        for (std::size_t i = 0; i < 48; ++i) uci_llrs[i] = (*enc)[i] ? -4.5f : 4.5f;
        auto dec = decode_small_uci_llrs(uci_llrs, k);
        ASSERT_TRUE(dec.has_value());
        EXPECT_EQ(*dec, uci);
    }

    for (ModScheme ms : {ModScheme::Bpsk, ModScheme::Pi2Bpsk, ModScheme::Qpsk, ModScheme::Qam16,
                         ModScheme::Qam64, ModScheme::Qam256}) {
        const std::size_t qm = bits_per_symbol(ms);
        std::vector<std::uint8_t> bits(qm * 64);
        for (std::size_t i = 0; i < bits.size(); ++i) bits[i] = g1[i % g1.size()];
        auto syms = modulate_3gpp_bits(bits, ms);
        ASSERT_TRUE(syms.has_value());
        const auto soft = demodulate_3gpp_llrs(*syms, ms, 0.005f);
        ASSERT_EQ(soft.size(), bits.size());
        for (std::size_t i = 0; i < bits.size(); ++i) {
            EXPECT_EQ((soft[i] < 0.0f ? 1u : 0u), bits[i]);
        }
    }
}

TEST(ThreeGppCommonTest, OfdmDftsOfdmAnnexFAndCarrierSpacing) {
    auto fft = dsp::create_default_fft_backend();
    SlotGridSpec spec{.n_fft = 512, .scs_hz = 15000.0, .total_rb = 25, .symbols_per_slot = 14, .mu = 0};
    ResourceGrid grid(14, spec.total_sc());
    constexpr std::size_t alloc_sc_start = 24, alloc_sc_count = 120;
    const auto dmrs_seq = generate_low_papr_sequence(alloc_sc_count, 5, 0, 0.0);
    ASSERT_TRUE(dmrs_seq.has_value());

    AnnexFEvmConfig evm_cfg;
    evm_cfg.alloc_sc_start = alloc_sc_start;
    evm_cfg.alloc_sc_count = alloc_sc_count;
    evm_cfg.mod_scheme = ModScheme::Qam64;
    evm_cfg.transform_precoding = true;
    evm_cfg.dmrs_pilots = {DmrsSymbolPilot{3, 0, 1, *dmrs_seq}, DmrsSymbolPilot{10, 0, 1, *dmrs_seq}};

    const auto gold_bits = generate_gold_bits(0x42u, alloc_sc_count * 6 * 12);
    std::size_t bit_off = 0;
    for (std::size_t l = 0; l < 14; ++l) {
        auto row = grid.symbol_row(l);
        if (l == 3 || l == 10) {
            std::copy(dmrs_seq->begin(), dmrs_seq->end(), row.begin() + alloc_sc_start);
            continue;
        }
        evm_cfg.data_symbol_indices.push_back(l);
        const auto mod_syms = modulate_3gpp_bits(
            std::span<const std::uint8_t>(gold_bits.data() + bit_off, alloc_sc_count * 6), ModScheme::Qam64);
        bit_off += alloc_sc_count * 6;
        const auto prec = transform_precode(*mod_syms, *fft);
        ASSERT_TRUE(prec.has_value());
        std::copy(prec->begin(), prec->end(), row.begin() + alloc_sc_start);
    }

    const auto slot_iq = modulate_slot_grid(spec, grid, 0, *fft);
    ASSERT_TRUE(slot_iq.has_value());
    std::vector<ComplexF> burst_iq(1200 + slot_iq->size() + 1200, ComplexF{0.0f, 0.0f});
    std::copy(slot_iq->begin(), slot_iq->end(), burst_iq.begin() + 1200);
    dsp::frequency_shift_inplace(burst_iq, 2.0 * std::numbers::pi * 1800.0 / spec.sample_rate_hz(), 0.35);

    const auto sync = acquire_slot_sync(burst_iq, spec, 0, alloc_sc_start, alloc_sc_count, evm_cfg.dmrs_pilots, *fft);
    ASSERT_TRUE(sync.has_value());
    EXPECT_NEAR(sync->freq_error_hz, 1800.0, 60.0);

    const auto evm = evaluate_slot_annex_f(spec, sync->cfo_corrected_slot, evm_cfg, *fft);
    ASSERT_TRUE(evm.has_value());
    EXPECT_LT(evm->evm_annex_f_rms_pct, 0.25);
    EXPECT_LT(evm->dmrs_evm_rms_pct, 0.20);
    EXPECT_TRUE(evaluate_inband_emissions(evm->center_raw_grid, 2, 10).pass);
    const auto tdd = evaluate_tdd_on_off_mask(burst_iq, spec.sample_rate_hz(), -50.0);
    EXPECT_TRUE(tdd.is_bursty && tdd.pass);
    EXPECT_NEAR(compute_lte_2cc_spacing_hz(20.0, 20.0), 19.8e6, 1.0);
    EXPECT_NEAR(compute_nr_fr1_2cc_spacing_hz(100.0, 100.0, 30.0), 99.99e6, 1.0);
}

TEST(ThreeGppCommonTest, SemFailClosedNanAndExtremeBounds) {
    const SemLimitSegment segs[] = {
        {0.0, 1.0e6, -15.0, -15.0, 30e3},
        {1.0e6, 5.0e6, -10.0, -10.0, 1.0e6},
        {5.0e6, 20.0e6, -13.0, -25.0, 1.0e6},
    };

    // 1. Empty spectrum trace -> zero evaluated points
    SpectrumTrace empty_spec;
    const auto sem_empty = evaluate_3gpp_sem(empty_spec, 1950e6, 20.0e6, segs);
    EXPECT_EQ(sem_empty.evaluated_points, 0u);

    // 2. Narrow trace strictly inside +-BW/2 -> zero OOB bins evaluated
    SpectrumTrace narrow_spec{1945e6, 100e3, 100e3, std::vector<float>(100, -20.0f), 1, {}};
    EXPECT_EQ(evaluate_3gpp_sem(narrow_spec, 1950e6, 20.0e6, segs).evaluated_points, 0u);

    // 3. NaN bin inside OOB zone must fail closed (never pass)
    SpectrumTrace nan_spec{1920e6, 100e3, 100e3, std::vector<float>(601, -70.0f), 1, {}};
    nan_spec.power_dbm[100] = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(evaluate_3gpp_sem(nan_spec, 1950e6, 20.0e6, segs).pass);

    // 4. Extreme frequency bounds must clamp safely without float-to-int UB
    SpectrumTrace extreme_spec{-1.0e18, 1.0e15, 100e3, std::vector<float>(64, -80.0f), 1, {}};
    EXPECT_EQ(evaluate_3gpp_sem(extreme_spec, 1.0e18, 20.0e6, segs).evaluated_points, 0u);
    AclrSpec aclr_spec{};
    EXPECT_FALSE(evaluate_3gpp_aclr(extreme_spec, 1.0e18, aclr_spec).available);
}

TEST(ThreeGppCommonTest, AclrFailClosedAndSemOverlayGeometry) {
    const SemLimitSegment segs[] = {
        {0.0, 1.0e6, -15.0, -15.0, 30e3},
        {1.0e6, 5.0e6, -10.0, -10.0, 1.0e6},
        {5.0e6, 20.0e6, -13.0, -25.0, 1.0e6},
    };
    AclrSpec aclr_spec{};
    SpectrumTrace narrow_30m{1950e6 - 15.36e6, 15e3, 22.5e3, std::vector<float>(2049, -60.0f), 1, {}};
    EXPECT_FALSE(evaluate_3gpp_aclr(narrow_30m, 1950e6, aclr_spec).available);

    SpectrumTrace aclr_nan_spec{1910e6, 100e3, 100e3, std::vector<float>(801, -70.0f), 1, {}};
    for (std::size_t i = 310; i <= 490; ++i) aclr_nan_spec.power_dbm[i] = -25.0f;
    aclr_nan_spec.power_dbm[600] = std::numeric_limits<float>::quiet_NaN();
    const auto aclr_nan = evaluate_3gpp_aclr(aclr_nan_spec, 1950e6, aclr_spec);
    EXPECT_TRUE(aclr_nan.available && aclr_nan.worst_adj_dbc > 0.0);

    SpectrumTrace ref_spec{3400e6, 100e3, 100e3, std::vector<float>(2000, -60.0f), 1, {}};
    const auto mask_segs = build_3gpp_sem_mask_overlay(ref_spec, 3500e6, 100.0e6, segs);
    ASSERT_EQ(mask_segs.size(), 6u);
    const double lo_edge_hz = 3450e6, hi_edge_hz = 3550e6;
    for (const auto& s : mask_segs) {
        EXPECT_TRUE(std::isfinite(s.start_freq_hz) && std::isfinite(s.stop_freq_hz));
        EXPECT_TRUE(std::isfinite(s.start_limit_dbm) && std::isfinite(s.stop_limit_dbm));
        EXPECT_LT(s.start_freq_hz, s.stop_freq_hz);
        EXPECT_TRUE(s.stop_freq_hz <= lo_edge_hz + 1.0 || s.start_freq_hz >= hi_edge_hz - 1.0);
    }
    EXPECT_DOUBLE_EQ(mask_segs[2].stop_freq_hz, lo_edge_hz);
    EXPECT_DOUBLE_EQ(mask_segs[3].start_freq_hz, hi_edge_hz);
    EXPECT_GE(mask_segs[3].start_limit_dbm, mask_segs[4].start_limit_dbm);
    EXPECT_GE(mask_segs[4].start_limit_dbm, mask_segs[5].start_limit_dbm);
}

TEST(ThreeGppCommonTest, SlotSyncNanRejectionAndTwoCcCombiner) {
    auto fft = dsp::create_default_fft_backend();
    SlotGridSpec spec{.n_fft = 256, .scs_hz = 30000.0, .total_rb = 11, .symbols_per_slot = 14, .mu = 1};
    const std::size_t slot_len = slot_total_samples(spec, 0);
    std::vector<ComplexF> short_iq(slot_len - 1, ComplexF{0.1f, 0.0f});
    EXPECT_FALSE(acquire_slot_sync(short_iq, spec, 0, 0, 12, {}, *fft).has_value());

    std::vector<ComplexF> nan_iq(slot_len + 128, ComplexF{0.1f, -0.05f});
    nan_iq[slot_len / 2] = ComplexF{std::numeric_limits<float>::quiet_NaN(), 0.0f};
    EXPECT_FALSE(acquire_slot_sync(nan_iq, spec, 0, 0, 12, {}, *fft).has_value());

    ResourceGrid g(14, 12 * 10);
    for (std::size_t l : {12u, 13u}) {
        auto row = g.symbol_row(l);
        for (std::size_t k = 24; k < 72; ++k) row[k] = ComplexF{1.0f, 0.0f};
    }
    constexpr std::array<std::size_t, 2> kActiveSyms{{12, 13}};
    const auto rb_prof = build_rb_power_profile(g, 2, 4, 30.0, kActiveSyms);
    EXPECT_EQ(rb_prof.total_rb, 10u);
    EXPECT_NEAR(rb_prof.rb_power_dbc[2], 0.0f, 0.05f);
    EXPECT_LT(rb_prof.rb_power_dbc[0], -70.0f);

    IdealBasebandWaveform cc0{"LTE", "CC0", 7.68e6, 4.5e6, 0.0, 1, 1024, 0,
                              std::vector<ComplexF>(1024, ComplexF{0.70710678f, 0.70710678f})};
    IdealBasebandWaveform cc1 = cc0;
    cc1.description = "CC1";
    const double sp = compute_lte_2cc_spacing_hz(5.0, 5.0);
    const auto [off0, off1] = compute_2cc_center_offsets_hz(5.0e6, 5.0e6, sp);
    auto comb = combine_2cc_waveforms(cc0, cc1, off0, off1, 30.72e6, sp + 5.0e6);
    ASSERT_TRUE(comb.has_value());
    EXPECT_NEAR(dsp::compute_power_stats_mw(comb->samples).mean_mw, 1.0, 0.02);

    CalibratedIqBurst wide;
    wide.meta = {.center_freq_hz = 1950e6, .sample_rate_hz = 30.72e6, .num_channels = 1, .samples_per_channel = comb->samples.size()};
    wide.samples = comb->samples;
    ASSERT_TRUE(extract_cc_subburst(wide, off0, 7.68e6, 5.0e6).has_value());
    EXPECT_FALSE(extract_cc_subburst(wide, 20.0e6, 7.68e6, 5.0e6).has_value());
    auto tr = build_burst_spectrum_trace(wide.samples, 1950e6, 30.72e6, *fft, 1024);
    ASSERT_TRUE(tr.has_value());
    EXPECT_GT(compute_obw_99_hz(*tr, 1950e6, 8.0e6), 4.0e6);
}

TEST(ThreeGppCommonTest, TwoCcMergeAndLooPilotNoiseRejection) {
    auto fft = dsp::create_default_fft_backend();
    SlotGridSpec spec{.n_fft = 256, .scs_hz = 30000.0, .total_rb = 11, .symbols_per_slot = 14, .mu = 1};
    const std::size_t slot_len = slot_total_samples(spec, 0);

    ResourceGrid g(14, 12 * 10);
    for (std::size_t l : {12u, 13u}) {
        auto row = g.symbol_row(l);
        for (std::size_t k = 24; k < 72; ++k) row[k] = ComplexF{1.0f, 0.0f};
    }
    constexpr std::array<std::size_t, 2> kActiveSyms{{12, 13}};
    const auto rb_prof = build_rb_power_profile(g, 2, 4, 30.0, kActiveSyms);

    const double sp = compute_lte_2cc_spacing_hz(5.0, 5.0);
    CalibratedIqBurst wide;
    wide.meta = {.center_freq_hz = 1950e6, .sample_rate_hz = 30.72e6, .num_channels = 1, .samples_per_channel = 4096};
    wide.samples.assign(4096, ComplexF{0.70710678f, 0.0f});

    MeasurementResult r0;
    r0.pass = true;
    r0.rb_profile = rb_prof;
    r0.metrics = {{"POWER_RMS", -3.0, "dBm"}, {"EVM_RMS_PCT", 1.0, "%"}, {"CRC_PASS", 1.0, ""}};
    const SemLimitSegment wide_seg[] = {{0.0, 2.0e6, 10.0, 10.0, 30e3}};
    const auto merged = merge_2cc_results("LTE_CA_2CC", wide, r0, r0, sp + 5.0e6, wide_seg, *fft, -30.0);
    ASSERT_TRUE(merged.has_value());
    EXPECT_TRUE(merged->pass);
    EXPECT_EQ(merged->rb_profile.total_rb, 20u);

    const auto merged_narrow = merge_2cc_results("LTE_CA_2CC", wide, r0, r0, 40.0e6, wide_seg, *fft, -30.0);
    ASSERT_TRUE(merged_narrow.has_value());
    EXPECT_FALSE(merged_narrow->pass);

    std::mt19937 rng(0xCAFEBABEu);
    std::normal_distribution<float> gauss(0.0f, 0.1f);
    std::vector<ComplexF> noise_slot(slot_len);
    for (auto& s : noise_slot) s = {gauss(rng), gauss(rng)};

    const auto pseq = generate_low_papr_sequence(48, 0, 0, 0.0);
    ASSERT_TRUE(pseq.has_value());
    AnnexFEvmConfig ecfg;
    ecfg.alloc_sc_count = 48;
    ecfg.mod_scheme = ModScheme::Qpsk;
    ecfg.data_symbol_indices = {0, 1, 3, 4, 5, 6, 7, 8, 9, 10, 12, 13};
    ecfg.dmrs_pilots = {DmrsSymbolPilot{2, 0, 1, *pseq}, DmrsSymbolPilot{11, 0, 1, *pseq}};
    const auto ev = evaluate_slot_annex_f(spec, noise_slot, ecfg, *fft);
    ASSERT_TRUE(ev.has_value());
    EXPECT_GT(ev->dmrs_evm_rms_pct, 50.0);
}

TEST(ThreeGppCommonTest, NormativeSequencesPrachRootsPucchRm20AndAnnexFWindows) {
    // 1. Low-PAPR length-18, length-24, length-30, and ZC base_v=0 vs base_v=1 roots
    for (std::size_t len : {18u, 24u, 30u}) {
        auto seq = generate_low_papr_sequence(len, 7, 0, 0.0);
        ASSERT_TRUE(seq.has_value());
        EXPECT_EQ(seq->size(), len);
    }
    auto zc_v0 = generate_low_papr_sequence(72, 1, 0, 0.0);
    auto zc_v1 = generate_low_papr_sequence(72, 1, 1, 0.0);
    ASSERT_TRUE(zc_v0 && zc_v1);
    EXPECT_NE((*zc_v0)[3], (*zc_v1)[3]);

    // 2. Normative PRACH logical -> physical Zadoff-Chu root tables (TS 36.211 / TS 38.211)
    EXPECT_EQ(lookup_3gpp_prach_physical_root(0, 839), 129u);
    EXPECT_EQ(lookup_3gpp_prach_physical_root(22, 839), 1u);
    EXPECT_EQ(lookup_3gpp_prach_physical_root(0, 139), 1u);
    EXPECT_EQ(lookup_3gpp_prach_physical_root(1, 139), 138u);

    // 3. TS 36.212 Table 5.2.3.3-1 PUCCH Format 2 (20, A) Reed-Muller codec for A = 1..13
    for (std::size_t a = 1; a <= 13; ++a) {
        const auto info = build_3gpp_uci_info_bits(a, 0x1A5Bu);
        auto enc = encode_pucch_f2_rm20(info);
        ASSERT_TRUE(enc.has_value());
        ASSERT_EQ(enc->size(), 20u);
        std::vector<float> llrs(20);
        for (std::size_t i = 0; i < 20; ++i) llrs[i] = (*enc)[i] ? -5.0f : 5.0f;
        auto dec = decode_pucch_f2_rm20(llrs, a);
        ASSERT_TRUE(dec.has_value());
        EXPECT_EQ(*dec, info);
    }

    // 4. LTE TS 36.101 Table F.5.3-1 vs NR TS 38.101-1 Annex F EVM windows + asymmetric 2CC spacing
    SlotGridSpec s2048;
    s2048.n_fft = 2048;
    s2048.scs_hz = 15000.0;
    s2048.total_rb = 100;
    EXPECT_EQ(annex_f_evm_window_samples(s2048, false), 72u);
    EXPECT_EQ(annex_f_evm_window_samples(s2048, true), 136u);
    EXPECT_LT(compute_nr_fr1_2cc_spacing_hz(100.0, 20.0, 30.0, 30.0, 15.0),
              compute_nr_fr1_2cc_spacing_hz(100.0, 20.0, 30.0, 30.0, 30.0));
}

TEST(ThreeGppCommonTest, TddOnOffMaskCatchesHighOffLeakageBehindHighPowerBurst) {
    constexpr double fs_hz = 30.72e6;
    const float on_amp = std::pow(10.0f, 23.0f / 20.0f);   // +23 dBm ON burst
    const float off_amp = std::pow(10.0f, -30.0f / 20.0f); // -30 dBm OFF leakage (> -50 dBm limit!)
    std::vector<ComplexF> iq(30720, ComplexF{off_amp, 0.0f});
    for (std::size_t i = 8000; i < 20000; ++i) iq[i] = ComplexF{on_amp, 0.0f};
    const auto tdd = evaluate_tdd_on_off_mask(iq, fs_hz, -50.0);
    EXPECT_TRUE(tdd.is_bursty);
    EXPECT_FALSE(tdd.pass);
    EXPECT_NEAR(tdd.off_power_dbm, -30.0, 0.5);

    EXPECT_FALSE(evaluate_tdd_on_off_mask(iq, std::numeric_limits<double>::quiet_NaN(), -50.0).pass);
    EXPECT_FALSE(evaluate_tdd_on_off_mask(iq, fs_hz, std::numeric_limits<double>::infinity()).pass);
    iq[100] = ComplexF{std::numeric_limits<float>::quiet_NaN(), 0.0f};
    EXPECT_FALSE(evaluate_tdd_on_off_mask(iq, fs_hz, -50.0).pass);
}

TEST(ThreeGppCommonTest, AnnexFCarrierLeakageIbeThresholdsAndWindowScaling) {
    auto fft = dsp::create_default_fft_backend();
    SlotGridSpec spec{.n_fft = 512, .scs_hz = 30000.0, .total_rb = 24, .symbols_per_slot = 14, .mu = 1};
    ResourceGrid grid(14, spec.total_sc());
    const auto dmrs = generate_gold_qpsk(0x1122u, 144);
    const auto bits = generate_gold_bits(0x3344u, 288 * 6 * 12);
    auto syms = modulate_3gpp_bits(bits, ModScheme::Qam64);
    ASSERT_TRUE(syms.has_value());
    std::size_t off = 0;
    AnnexFEvmConfig cfg{0, 0, 288, ModScheme::Qam64, false, false,
                        {DmrsSymbolPilot{2, 0, 2, dmrs}, DmrsSymbolPilot{11, 0, 2, dmrs}}, {}, {}};
    for (std::size_t l = 0; l < 14; ++l) {
        auto row = grid.symbol_row(l);
        if (l == 2 || l == 11) {
            for (std::size_t k = 0; k < 144; ++k) row[2 * k] = dmrs[k];
            continue;
        }
        cfg.data_symbol_indices.push_back(l);
        std::copy_n(syms->data() + off, 288, row.data());
        off += 288;
    }
    auto slot_iq = modulate_slot_grid(spec, grid, 0, *fft);
    ASSERT_TRUE(slot_iq.has_value());
    const float dc = static_cast<float>(
        std::sqrt(dsp::compute_power_stats_mw(*slot_iq).mean_mw) * std::pow(10.0, -15.0 / 20.0));
    for (auto& s : *slot_iq) s += ComplexF{dc, 0.0f};
    auto ev = evaluate_slot_annex_f(spec, *slot_iq, cfg, *fft);
    ASSERT_TRUE(ev.has_value());
    EXPECT_LT(ev->evm_annex_f_rms_pct, 0.5);
    EXPECT_NEAR(ev->iq_origin_offset_dbc, -15.0, 1.5);
    ComplexF raw_dc_sum{0.0f, 0.0f};
    for (std::size_t l = 0; l < 14; ++l) raw_dc_sum += ev->center_raw_grid.symbol_row(l)[144];
    EXPECT_GT(std::abs(raw_dc_sum) / 14.0f, dc * 15.0f);

    ResourceGrid ibe_g(14, 24 * 12);
    const float sp_a = static_cast<float>(std::pow(10.0, -15.5 / 20.0) * std::sqrt(12.0));
    for (std::size_t l = 0; l < 14; ++l) {
        for (std::size_t k = 0; k < 10 * 12; ++k) ibe_g.symbol_row(l)[k] = {1.0f, 0.0f};
        ibe_g.symbol_row(l)[12 * 12] = {sp_a, 0.0f}; // -15.5 dBc rel 1 RB (-25.5 dBc rel 10-RB carrier)
    }
    EXPECT_FALSE(evaluate_inband_emissions(ibe_g, 0, 10, ModScheme::Qam64, 8.0, false, {}, 20.0).pass);
    EXPECT_TRUE(evaluate_inband_emissions(ibe_g, 0, 10, ModScheme::Qam64, 8.0, false, {}, 5.0).pass);

    EXPECT_EQ(annex_f_evm_window_samples({2048, 15000.0, 6, 14, 0}, true), 80u);
    EXPECT_EQ(annex_f_evm_window_samples({2048, 15000.0, 15, 14, 0}, true), 96u);
    EXPECT_EQ(annex_f_evm_window_samples({2048, 15000.0, 25, 14, 0}, true), 128u);
    EXPECT_EQ(annex_f_evm_window_samples({2048, 15000.0, 50, 14, 0}, true), 132u);
    EXPECT_FALSE(is_valid_slot_grid_spec({2048, 15000.0, 200, 14, 0}));
    EXPECT_FALSE(is_valid_slot_grid_spec({131072, 15000.0, 100, 14, 0}));
}

TEST(ThreeGppCommonTest, SemExtremeOffsetsLowPaprLlrNanParamMergeAndPrachGuards) {
    SpectrumTrace tr{1940e6, 100e3, 100e3, std::vector<float>(201, -70.0f), 1, {}};
    const SemLimitSegment ext_seg[] = {{1.0e17, 1.0e17 + 1.0e6, -10.0, -10.0, 1.0}};
    EXPECT_EQ(evaluate_3gpp_sem(tr, 1950e6, 10.0e6, ext_seg).evaluated_points, 0u);
    const SemLimitSegment nan_seg[] = {{0.0, std::numeric_limits<double>::quiet_NaN(), -10.0, -10.0, 30e3}};
    EXPECT_FALSE(evaluate_3gpp_sem(tr, 1950e6, 10.0e6, nan_seg).pass);

    auto lp0 = generate_low_papr_sequence(36, 5, 0, 0.0);
    auto lp1 = generate_low_papr_sequence(36, 5, 1, 0.0);
    ASSERT_TRUE(lp0 && lp1);
    EXPECT_EQ(*lp0, *lp1);

    const std::vector<ComplexF> syms{{0.707f, 0.707f}, {-0.707f, -0.707f}};
    for (float v : demodulate_3gpp_llrs(syms, ModScheme::Qpsk, std::numeric_limits<float>::quiet_NaN())) {
        EXPECT_TRUE(std::isfinite(v));
    }
    IdealBasebandWaveform cc{"LTE", "CC", 7.68e6, 4.5e6, 0.0, 1, 128, 0, std::vector<ComplexF>(128, {1.0f, 0.0f})};
    EXPECT_FALSE(combine_2cc_waveforms(cc, cc, -10.0e6, 10.0e6, 15.36e6, 25.0e6).has_value());
    EXPECT_FALSE(combine_2cc_waveforms(cc, cc, std::numeric_limits<double>::quiet_NaN(), 0.0, 30.72e6, 10.0e6).has_value());

    ParameterMap pm{{"dmrs_type", "2"}, {"dual_dmrs", "0"}, {"tbs", "4096"}, {"prach_root", "5"},
                    {"prach_ncs", "13"}, {"uci_payload", "99"}, {"srs_comb_off", "1"}};
    merge_3gpp_param_entry(pm, "ca", "2CC");
    for (const char* k : {"dmrs_type", "dual_dmrs", "tbs", "prach_root", "prach_ncs", "uci_payload", "srs_comb_off"}) {
        EXPECT_FALSE(pm.contains(k));
    }
    auto fft = dsp::create_default_fft_backend();
    std::vector<ComplexF> bad_sub(139, {1.0f, 0.0f});
    EXPECT_FALSE(correlate_3gpp_prach_pdp(bad_sub, 0, 139, 30000.0, *fft).has_value());
    bad_sub[0] = {std::numeric_limits<float>::quiet_NaN(), 0.0f};
    EXPECT_FALSE(correlate_3gpp_prach_pdp(bad_sub, 0, 13, 30000.0, *fft).has_value());
}

} // namespace
