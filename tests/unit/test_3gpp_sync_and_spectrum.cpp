#include "../test_utils.hpp"

#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/standards/3gpp/annex_f_evm.hpp>
#include <astrolabe/standards/3gpp/ca_combiner.hpp>
#include <astrolabe/standards/3gpp/modulation_llr.hpp>
#include <astrolabe/standards/3gpp/ofdm_grid.hpp>
#include <astrolabe/standards/3gpp/phy_common.hpp>
#include <astrolabe/standards/3gpp/rf_spectrum_time.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>

#include <cmath>
#include <limits>
#include <numbers>
#include <vector>

namespace {

using namespace astrolabe;
using namespace astrolabe::standards::threegpp;

TEST(ThreeGppSyncAndSpectrumTest, PrachHugeFiniteAndTddOneRbPass) {
    auto fft = dsp::create_default_fft_backend();
    ASSERT_NE(fft, nullptr);

    // 1. Huge finite PRACH samples (1e18f -> PDP ~1e21f, overflowing float norm) must not crash.
    const std::vector<ComplexF> huge_prach(139, ComplexF{1e18f, 0.0f});
    const auto pdp = correlate_3gpp_prach_pdp(huge_prach, 0, 13, 30e3, *fft);
    ASSERT_TRUE(pdp.has_value());
    EXPECT_TRUE(std::isfinite(pdp->evm_pct) && std::isfinite(pdp->peak_to_mean));

    // 2. Clean 1-RB CP-OFDM TDD burst (high PAPR) must pass TDD ON/OFF mask (-17 dB gate).
    const SlotGridSpec spec{2048, 15e3, 100, 14, 0, false, false};
    ResourceGrid grid(14, spec.total_sc());
    const auto qpsk = generate_gold_qpsk_slice(0x2026u, 0, 14 * 12);
    for (std::size_t l = 0; l < 14; ++l) {
        auto row = grid.symbol_row(l);
        for (std::size_t k = 0; k < 12; ++k) row[k] = qpsk[l * 12 + k];
    }
    auto td = modulate_slot_grid(spec, grid, 0, *fft);
    ASSERT_TRUE(td.has_value());
    std::vector<ComplexF> tdd_iq(6000, {0.0f, 0.0f});
    tdd_iq.insert(tdd_iq.end(), td->begin(), td->end());
    tdd_iq.insert(tdd_iq.end(), 6000, {0.0f, 0.0f});
    const auto tdd = evaluate_tdd_on_off_mask(tdd_iq, spec.sample_rate_hz(), -50.0);
    EXPECT_TRUE(tdd.is_bursty);
    EXPECT_TRUE(tdd.pass);
    EXPECT_LT(tdd.off_power_dbm, -60.0);
}

TEST(ThreeGppSyncAndSpectrumTest, DmrsIntegerCfoLargeCpAndAnnexFNanGuard) {
    auto fft = dsp::create_default_fft_backend();
    ASSERT_NE(fft, nullptr);
    const SlotGridSpec spec{512, 15e3, 25, 14, 0, false, false};
    ResourceGrid grid(14, spec.total_sc());
    const auto dmrs0 = generate_gold_qpsk_slice(0x111u, 0, 120);
    const auto dmrs1 = generate_gold_qpsk_slice(0x222u, 0, 120);
    const auto data = generate_gold_qpsk_slice(0x333u, 0, 12 * 120);
    std::size_t d_i = 0;
    for (std::size_t l = 0; l < 14; ++l) {
        auto row = grid.symbol_row(l);
        for (std::size_t k = 0; k < 120; ++k) {
            row[60 + k] = (l == 2) ? dmrs0[k] : ((l == 11) ? dmrs1[k] : data[d_i++]);
        }
    }
    auto td = modulate_slot_grid(spec, grid, 0, *fft);
    ASSERT_TRUE(td.has_value());

    // 1. Integer + fractional CFO (+18 kHz @ 15 kHz SCS = +1 bin + 3 kHz) must lock accurately.
    std::vector<ComplexF> rx(100, {0.0f, 0.0f});
    rx.insert(rx.end(), td->begin(), td->end());
    rx.insert(rx.end(), 100, {0.0f, 0.0f});
    dsp::frequency_shift_inplace(rx, 2.0 * std::numbers::pi * 18000.0 / spec.sample_rate_hz(), 0.0);
    const std::vector<DmrsSymbolPilot> pilots{{2, 0, 1, dmrs0}, {11, 0, 1, dmrs1}};
    const auto sync = acquire_slot_sync(rx, spec, 0, 60, 120, pilots, *fft);
    ASSERT_TRUE(sync.has_value()) << sync.error().message;
    EXPECT_NEAR(sync->freq_error_hz, 18000.0, 200.0);

    // 2. Large finite samples (1e19f) must not overflow CP prefix energy to Inf.
    std::vector<ComplexF> big = *td;
    for (auto& s : big) s *= 1e19f;
    const auto big_sync = acquire_slot_sync(big, spec, 0, 60, 120, pilots, *fft);
    ASSERT_TRUE(big_sync.has_value());
    EXPECT_TRUE(std::isfinite(big_sync->freq_error_hz));

    // 3. Annex F EVM rejects NaN IQ cleanly.
    auto bad_slot = *td;
    bad_slot[10] = {std::numeric_limits<float>::quiet_NaN(), 0.0f};
    AnnexFEvmConfig evm_cfg{};
    evm_cfg.slot_in_subframe = 0;
    evm_cfg.alloc_sc_start = 60;
    evm_cfg.alloc_sc_count = 120;
    evm_cfg.mod_scheme = ModScheme::Qpsk;
    evm_cfg.dmrs_pilots = pilots;
    evm_cfg.data_symbol_indices = {0, 1, 3, 4};
    EXPECT_FALSE(evaluate_slot_annex_f(spec, bad_slot, evm_cfg, *fft).has_value());
}

TEST(ThreeGppSyncAndSpectrumTest, SpectrumBoundsAclrSemSlopeAndLlrOverflow) {
    // 1. Out-of-span integrate_band_power_dbm must not fabricate power; ACLR unavailable if main uncovered.
    SpectrumTrace tr;
    tr.start_freq_hz = 1.0e9;
    tr.bin_spacing_hz = 100e3;
    tr.rbw_hz = 150e3;
    tr.power_dbm.assign(100, -10.0f); // covers [1.00, 1.01) GHz
    EXPECT_LE(integrate_band_power_dbm(tr, 2.0e9, 2.01e9), -190.0);
    const AclrSpec aspec{10e6, 10e6, 20e6, 10e6, 0.0, 0.0, 0.0};
    EXPECT_FALSE(evaluate_3gpp_aclr(tr, 2.0e9, aspec).available);
    const auto aclr_zero_utra = evaluate_3gpp_aclr(tr, 1.005e9, AclrSpec{2e6, 2e6, 3e6, 2e6, 0.0, 0.0, 0.0});
    EXPECT_FALSE(aclr_zero_utra.utra1_available);
    EXPECT_FALSE(aclr_zero_utra.utra2_available);

    // 2. SEM wide-segment coarse-RBW must not spill past stop_offset_hz; outer segments stay active.
    SpectrumTrace wide;
    wide.start_freq_hz = 980e6;
    wide.bin_spacing_hz = 100e3;
    wide.rbw_hz = 1.0e6; // coarse RBW shifts eval_lo right on inner segment; slope anchor stays at start+MBW/2
    wide.power_dbm.assign(401, -90.0f);
    // Place a -15 dBm spur just outside stop_offset_hz = 10 MHz (at +10.2 MHz from edge = 1015.2 MHz).
    const std::size_t spur_bin = static_cast<std::size_t>(std::llround((1015.2e6 - wide.start_freq_hz) / 100e3));
    wide.power_dbm[spur_bin] = -15.0f;
    const std::array<SemLimitSegment, 1> segs{{SemLimitSegment{0.0, 10.0e6, -10.0, -30.0, 1.0e6}}};
    const auto sem_coarse = evaluate_3gpp_sem(wide, 1000e6, 10.0e6, segs);
    EXPECT_TRUE(sem_coarse.pass);

    // Outer narrow 1 MHz segment [5, 6] MHz must still evaluate when trace.rbw_hz = 500 kHz (> 333 kHz).
    SpectrumTrace outer = wide;
    outer.rbw_hz = 500e3;
    outer.power_dbm.assign(401, -90.0f);
    const std::size_t outer_bin = static_cast<std::size_t>(std::llround((1010.5e6 - outer.start_freq_hz) / 100e3));
    outer.power_dbm[outer_bin] = -10.0f;
    const std::array<SemLimitSegment, 1> outer_segs{{SemLimitSegment{5.0e6, 6.0e6, -25.0, -25.0, 1.0e6}}};
    const auto sem_outer = evaluate_3gpp_sem(outer, 1000e6, 10.0e6, outer_segs);
    EXPECT_GT(sem_outer.evaluated_points, 0u);
    EXPECT_FALSE(sem_outer.pass);

    wide.power_dbm[spur_bin] = -90.0f;
    const std::size_t mid_bin = static_cast<std::size_t>(std::llround((1010.0e6 - wide.start_freq_hz) / 100e3));
    wide.power_dbm[mid_bin] = -25.0f; // at +5 MHz offset from edge (midpoint of [0.5, 9.5] MHz -> -20 dBm)
    const auto sem_rbw_1m = evaluate_3gpp_sem(wide, 1000e6, 10.0e6, segs);
    wide.rbw_hz = 150e3;
    // Preserve constant physical integrated spur power when scaling RBW from 1.0 MHz to 150 kHz.
    wide.power_dbm[mid_bin] = static_cast<float>(-25.0 + 10.0 * std::log10(150e3 / 1.0e6));
    const auto sem_rbw_150k = evaluate_3gpp_sem(wide, 1000e6, 10.0e6, segs);
    EXPECT_NEAR(sem_rbw_1m.worst_margin_db, sem_rbw_150k.worst_margin_db, 0.05);

    // 3. Extreme finite & NaN inputs to slice_3gpp_symbol & demodulate_3gpp_llrs stay finite.
    const std::vector<ComplexF> ext{{1e20f, -1e20f}, {std::numeric_limits<float>::quiet_NaN(), 0.0f}};
    for (ModScheme m : {ModScheme::Bpsk, ModScheme::Qpsk, ModScheme::Qam16, ModScheme::Qam64, ModScheme::Qam256}) {
        const auto s = slice_3gpp_symbol(ext[0], m, 0);
        EXPECT_TRUE(std::isfinite(s.ideal.real()) && std::isfinite(s.ideal.imag()));
        const auto llrs = demodulate_3gpp_llrs(ext, m, 0.01);
        for (float v : llrs) EXPECT_TRUE(std::isfinite(v));
    }
}

TEST(ThreeGppSyncAndSpectrumTest, OddIntCfoLteDmrsNonCoherentTimingAnd2ccChannelSelect) {
    auto fft = dsp::create_default_fft_backend();

    // 1. LTE {3,10} DMRS under +18 kHz CFO (+1 bin = exact 180 deg inter-symbol phase): non-coherent
    //    PDP must lock timing cleanly instead of suffering 180 deg destructive cancellation.
    const SlotGridSpec lte_spec{2048, 15e3, 100, 14, 0, true, false};
    ResourceGrid lte_grid(14, lte_spec.total_sc());
    const auto d3 = generate_gold_qpsk_slice(0x1357u, 0, 1200);
    const auto d10 = generate_gold_qpsk_slice(0x2468u, 0, 1200);
    const auto data = generate_gold_qpsk_slice(0x3579u, 0, 12 * 1200);
    std::size_t di = 0;
    for (std::size_t l = 0; l < 14; ++l) {
        auto row = lte_grid.symbol_row(l);
        for (std::size_t k = 0; k < 1200; ++k) {
            row[k] = (l == 3) ? d3[k] : ((l == 10) ? d10[k] : data[di++]);
        }
    }
    auto slot = modulate_slot_grid(lte_spec, lte_grid, 0, *fft);
    ASSERT_TRUE(slot.has_value());
    std::vector<ComplexF> rx(400, {0.0f, 0.0f});
    rx.insert(rx.end(), slot->begin(), slot->end());
    rx.insert(rx.end(), 400, {0.0f, 0.0f});
    dsp::frequency_shift_inplace(rx, 2.0 * std::numbers::pi * 18000.0 / lte_spec.sample_rate_hz(), 0.0);
    const std::vector<DmrsSymbolPilot> pilots{{3, 0, 1, d3}, {10, 0, 1, d10}};
    auto sr = acquire_slot_sync(rx, lte_spec, 0, 0, 1200, pilots, *fft);
    ASSERT_TRUE(sr.has_value()) << sr.error().message;
    EXPECT_NEAR(static_cast<double>(sr->slot_start_sample), 400.0, 2.0);
    EXPECT_NEAR(sr->freq_error_hz, 18000.0, 250.0);

    // 2. extract_cc_subburst channel-select filter rejects adjacent CC on exact-rate 100+10 MHz.
    constexpr double kFs = 122.88e6;
    constexpr std::size_t kN = 16384;
    CalibratedIqBurst wide;
    wide.meta = {.center_freq_hz = 3.5e9, .sample_rate_hz = kFs, .bandwidth_hz = 110e6,
                 .num_channels = 1, .samples_per_channel = kN};
    wide.samples.resize(kN);
    for (std::size_t n = 0; n < kN; ++n) {
        const double t = static_cast<double>(n) / kFs;
        // CC0 tone at +20 MHz (inside 100 MHz), CC1 tone at +54.81 MHz (outside CC0 50 MHz half-BW).
        const double p0 = 2.0 * std::numbers::pi * 20.0e6 * t;
        const double p1 = 2.0 * std::numbers::pi * 54.81e6 * t;
        wide.samples[n] = ComplexF(static_cast<float>(std::cos(p0) + std::cos(p1)),
                                   static_cast<float>(std::sin(p0) + std::sin(p1)));
    }
    auto sub0 = extract_cc_subburst(wide, 0.0, kFs, 100.0e6);
    ASSERT_TRUE(sub0.has_value()) << sub0.error().message;
    const double pwr_dbm = 10.0 * std::log10(dsp::compute_power_stats_mw(sub0->samples).mean_mw);
    EXPECT_NEAR(pwr_dbm, 0.0, 0.05); // Only CC0 unit-amplitude tone (0 dBm), NOT +3.01 dBm!
}

} // namespace
