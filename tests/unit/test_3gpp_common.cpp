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
#include <astrolabe/standards/3gpp/rf_spectrum_time.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>

#include <array>
#include <cmath>
#include <iostream>
#include <numbers>
#include <thread>
#include <vector>

namespace {

int g_failures = 0;

void check(bool cond, const char* expr, const char* file, int line) {
    if (!cond) {
        std::cerr << "[FAIL] " << file << ":" << line << " -> " << expr << "\n";
        ++g_failures;
    }
}

#define CHECK(expr) check((expr), #expr, __FILE__, __LINE__)

using namespace astrolabe;
using namespace astrolabe::standards::threegpp;

void test_rational_resampler_and_scpi_rules() {
    constexpr double fs_3gpp = 30.72e6;
    constexpr double fs_x310 = 100.0e6;
    constexpr double tone_hz = 2.4e6;
    std::vector<ComplexF> src(4096);
    for (std::size_t n = 0; n < src.size(); ++n) {
        const double ph = 2.0 * std::numbers::pi * tone_hz * static_cast<double>(n) / fs_3gpp;
        src[n] = ComplexF(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
    }

    auto up = dsp::resample_iq(src, fs_3gpp, fs_x310);
    CHECK(up.has_value());
    auto back = dsp::resample_iq(*up, fs_x310, fs_3gpp);
    CHECK(back.has_value());
    CHECK(back->size() >= 4000);

    // Exclude filter edge transients and verify power & waveform fidelity (< -50 dB error).
    const auto mid_orig = std::span<const ComplexF>(src.data() + 128, 3500);
    const auto mid_back = std::span<const ComplexF>(back->data() + 128, 3500);
    const double p_orig = dsp::compute_power_stats_mw(mid_orig).mean_mw;
    const double p_back = dsp::compute_power_stats_mw(mid_back).mean_mw;
    CHECK(std::abs(10.0 * std::log10(p_back / p_orig)) < 0.05);

    double err2 = 0.0;
    for (std::size_t i = 0; i < mid_orig.size(); ++i) {
        err2 += static_cast<double>(std::norm(mid_back[i] - mid_orig[i]));
    }
    const double evm_pct = 100.0 * std::sqrt(err2 / static_cast<double>(mid_orig.size()));
    CHECK(evm_pct < 0.35);

    constexpr std::array<ScpiParamRule, 3> rules{{
        {"PRESet", "preset", "", "NONE", "", ScpiParamArity::Single},
        {"CC#:BW", "cc#.bw", "", "20", "", ScpiParamArity::Single},
        {"CC#:PUSCh:RB", "cc#.rb_start", "cc#.rb_num", "0", "100", ScpiParamArity::PairCsv},
    }};
    ParameterMap pm;
    std::optional<std::string> qout;
    const std::vector<std::string> sub_rb{"CC1", "PUSC", "RB"};
    CHECK(matches_scpi_param_rule(rules, sub_rb));
    auto r1 = apply_scpi_param_rules(rules, sub_rb, std::vector<std::string>{"10", "50"}, false, pm, qout);
    CHECK(r1 && *r1);
    CHECK(pm["cc1.rb_start"] == "10" && pm["cc1.rb_num"] == "50");
    auto r2 = apply_scpi_param_rules(rules, sub_rb, {}, true, pm, qout);
    CHECK(r2 && *r2 && qout.has_value() && *qout == "10,50");
}

void test_sequences_crc_rm_and_mod() {
    const auto g1 = generate_gold_bits(0x12345u, 128);
    std::vector<std::uint8_t> msg(96);
    for (std::size_t i = 0; i < msg.size(); ++i) msg[i] = static_cast<std::uint8_t>((i * 7 + 3) & 1u);
    const auto scr = scramble_bits_gold(msg, 0x55AAu);
    std::vector<float> llrs(scr.size());
    for (std::size_t i = 0; i < scr.size(); ++i) llrs[i] = scr[i] ? -6.0f : 6.0f;
    const auto descr = descramble_llrs_gold(llrs, 0x55AAu);
    for (std::size_t i = 0; i < msg.size(); ++i) {
        CHECK((descr[i] < 0.0f ? 1u : 0u) == msg[i]);
    }
    CHECK(g1.size() == 128);

    auto zc0 = generate_zadoff_chu(139, 25, 0);
    auto zc5 = generate_zadoff_chu(139, 25, 5);
    CHECK(zc0 && zc5);
    ComplexF corr0{0.0f, 0.0f};
    ComplexF corr5{0.0f, 0.0f};
    for (std::size_t n = 0; n < 139; ++n) {
        corr0 += (*zc0)[n] * std::conj((*zc0)[n]);
        corr5 += (*zc0)[n] * std::conj((*zc5)[n]);
    }
    CHECK(std::abs(corr0.real() - 139.0f) < 1e-3f);
    CHECK(std::abs(corr5) < 1e-3f);

    for (std::size_t len : {6u, 12u, 18u, 24u, 36u, 120u}) {
        auto lp = generate_low_papr_sequence(len, 3, 0, 0.2);
        CHECK(lp && lp->size() == len);
    }

    for (CrcType ct : {CrcType::Crc6, CrcType::Crc8, CrcType::Crc11, CrcType::Crc16,
                       CrcType::Crc24A, CrcType::Crc24B, CrcType::Crc24C}) {
        auto with_crc = append_crc_bits(msg, ct, 0xBEEFu);
        CHECK(verify_crc_bits(with_crc, ct, 0xBEEFu));
        with_crc[10] ^= 1u;
        CHECK(!verify_crc_bits(with_crc, ct, 0xBEEFu));
    }

    for (std::size_t k = 1; k <= 11; ++k) {
        std::vector<std::uint8_t> uci(k);
        for (std::size_t i = 0; i < k; ++i) uci[i] = static_cast<std::uint8_t>((i + 1) & 1u);
        auto enc = encode_small_uci_bits(uci, 48);
        CHECK(enc.has_value());
        std::vector<float> uci_llrs(48);
        for (std::size_t i = 0; i < 48; ++i) uci_llrs[i] = (*enc)[i] ? -4.5f : 4.5f;
        auto dec = decode_small_uci_llrs(uci_llrs, k);
        CHECK(dec && *dec == uci);
    }

    for (ModScheme ms : {ModScheme::Pi2Bpsk, ModScheme::Qpsk, ModScheme::Qam16,
                         ModScheme::Qam64, ModScheme::Qam256}) {
        const std::size_t qm = bits_per_symbol(ms);
        std::vector<std::uint8_t> bits(qm * 64);
        for (std::size_t i = 0; i < bits.size(); ++i) bits[i] = g1[i % g1.size()];
        auto syms = modulate_3gpp_bits(bits, ms);
        CHECK(syms.has_value());
        const auto soft = demodulate_3gpp_llrs(*syms, ms, 0.005f);
        CHECK(soft.size() == bits.size());
        for (std::size_t i = 0; i < bits.size(); ++i) {
            CHECK((soft[i] < 0.0f ? 1u : 0u) == bits[i]);
        }
    }
}

void test_ofdm_dft_s_ofdm_annex_f_and_ca() {
    auto fft = dsp::create_default_fft_backend();
    SlotGridSpec spec;
    spec.n_fft = 512;
    spec.scs_hz = 15000.0;
    spec.total_rb = 25;
    spec.symbols_per_slot = 14;
    spec.mu = 0;

    ResourceGrid grid(14, spec.total_sc());
    const std::size_t alloc_sc_start = 24;
    const std::size_t alloc_sc_count = 120; // 10 RBs
    auto dmrs_seq = generate_low_papr_sequence(alloc_sc_count, 5, 0, 0.0);
    CHECK(dmrs_seq.has_value());

    AnnexFEvmConfig evm_cfg;
    evm_cfg.alloc_sc_start = alloc_sc_start;
    evm_cfg.alloc_sc_count = alloc_sc_count;
    evm_cfg.mod_scheme = ModScheme::Qam64;
    evm_cfg.transform_precoding = true;
    evm_cfg.dmrs_pilots = {
        DmrsSymbolpilot{3, 0, 1, *dmrs_seq},
        DmrsSymbolpilot{10, 0, 1, *dmrs_seq},
    };

    const auto gold_bits = generate_gold_bits(0x42u, alloc_sc_count * 6 * 12);
    std::size_t bit_off = 0;
    for (std::size_t l = 0; l < 14; ++l) {
        auto row = grid.symbol_row(l);
        if (l == 3 || l == 10) {
            for (std::size_t k = 0; k < alloc_sc_count; ++k) row[alloc_sc_start + k] = (*dmrs_seq)[k];
            continue;
        }
        evm_cfg.data_symbol_indices.push_back(l);
        auto mod_syms = modulate_3gpp_bits(
            std::span<const std::uint8_t>(gold_bits.data() + bit_off, alloc_sc_count * 6),
            ModScheme::Qam64);
        bit_off += alloc_sc_count * 6;
        auto prec = transform_precode(*mod_syms, *fft);
        CHECK(prec.has_value());
        for (std::size_t k = 0; k < alloc_sc_count; ++k) row[alloc_sc_start + k] = (*prec)[k];
    }

    auto slot_iq = modulate_slot_grid(spec, grid, 0, *fft);
    CHECK(slot_iq.has_value());

    // Pad with leading/trailing idle samples and inject +1.8 kHz CFO to verify blind sync + TDD mask.
    std::vector<ComplexF> burst_iq(1200 + slot_iq->size() + 1200, ComplexF{0.0f, 0.0f});
    std::copy(slot_iq->begin(), slot_iq->end(), burst_iq.begin() + 1200);
    dsp::frequency_shift_inplace(
        burst_iq, 2.0 * std::numbers::pi * 1800.0 / spec.sample_rate_hz(), 0.35);

    auto sync = acquire_slot_sync(burst_iq, spec, 0, alloc_sc_start, alloc_sc_count,
                                  evm_cfg.dmrs_pilots, *fft);
    CHECK(sync.has_value());
    CHECK(std::abs(sync->freq_error_hz - 1800.0) < 60.0);

    auto evm = evaluate_slot_annex_f(spec, sync->cfo_corrected_slot, evm_cfg, *fft);
    CHECK(evm.has_value());
    CHECK(evm->evm_annex_f_rms_pct < 0.25);
    CHECK(evm->dmrs_evm_rms_pct < 0.20);

    const auto inband = evaluate_inband_emissions(evm->center_raw_grid, 2, 10);
    CHECK(inband.pass);
    const auto tdd = evaluate_tdd_on_off_mask(burst_iq, spec.sample_rate_hz(), -50.0);
    CHECK(tdd.is_bursty && tdd.pass);

    CHECK(std::abs(compute_lte_2cc_spacing_hz(20.0, 20.0) - 19.8e6) < 1.0);
    CHECK(std::abs(compute_nr_fr1_2cc_spacing_hz(100.0, 100.0, 30.0) - 99.99e6) < 1.0);
}

void test_sem_fail_closed_nan_and_extreme_bounds() {
    using namespace astrolabe::standards::threegpp;
    const SemLimitSegment segs[] = {
        {0.0, 1.0e6, -15.0, -15.0, 30e3},
        {1.0e6, 5.0e6, -10.0, -10.0, 1.0e6},
        {5.0e6, 20.0e6, -13.0, -25.0, 1.0e6},
    };

    // 1. Empty spectrum trace -> zero evaluated points
    SpectrumTrace empty_spec;
    const auto sem_empty = evaluate_3gpp_sem(empty_spec, 1950e6, 20.0e6, segs);
    CHECK(sem_empty.evaluated_points == 0);

    // 2. Narrow trace strictly inside +-BW/2 -> zero OOB bins evaluated
    SpectrumTrace narrow_spec;
    narrow_spec.start_freq_hz = 1945e6;
    narrow_spec.bin_spacing_hz = 100e3;
    narrow_spec.rbw_hz = 100e3;
    narrow_spec.power_dbm.assign(100, -20.0f); // 1945..1954.9 MHz inside [1940, 1960] MHz
    const auto sem_narrow = evaluate_3gpp_sem(narrow_spec, 1950e6, 20.0e6, segs);
    CHECK(sem_narrow.evaluated_points == 0);

    // 3. NaN bin inside OOB zone must fail closed (never pass)
    SpectrumTrace nan_spec;
    nan_spec.start_freq_hz = 1920e6;
    nan_spec.bin_spacing_hz = 100e3;
    nan_spec.rbw_hz = 100e3;
    nan_spec.power_dbm.assign(601, -70.0f);
    nan_spec.power_dbm[100] = std::numeric_limits<float>::quiet_NaN(); // 1930 MHz (10 MHz OOB)
    const auto sem_nan = evaluate_3gpp_sem(nan_spec, 1950e6, 20.0e6, segs);
    CHECK(!sem_nan.pass);

    // 4. Extreme frequency bounds must clamp safely without float-to-int UB
    SpectrumTrace extreme_spec;
    extreme_spec.start_freq_hz = -1.0e18;
    extreme_spec.bin_spacing_hz = 1.0e15;
    extreme_spec.rbw_hz = 100e3;
    extreme_spec.power_dbm.assign(64, -80.0f);
    const auto sem_ext = evaluate_3gpp_sem(extreme_spec, 1.0e18, 20.0e6, segs);
    CHECK(sem_ext.evaluated_points == 0);
    AclrSpec aclr_spec{};
    const auto aclr_ext = evaluate_3gpp_aclr(extreme_spec, 1.0e18, aclr_spec);
    CHECK(!aclr_ext.available);

    // 4b. Narrow 30.72 MS/s trace (+-15.36 MHz) covers UTRA1 (+-12.5 MHz) but NOT E-UTRA adj (+-20 MHz)
    SpectrumTrace narrow_30m;
    narrow_30m.start_freq_hz = 1950e6 - 15.36e6;
    narrow_30m.bin_spacing_hz = 15e3;
    narrow_30m.rbw_hz = 22.5e3;
    narrow_30m.power_dbm.assign(2049, -60.0f);
    const auto aclr_30m = evaluate_3gpp_aclr(narrow_30m, 1950e6, aclr_spec);
    CHECK(!aclr_30m.available);

    // 4c. NaN bin inside upper adjacent channel must fail closed (worst_adj_dbc > 0 dBc)
    SpectrumTrace aclr_nan_spec;
    aclr_nan_spec.start_freq_hz = 1910e6;
    aclr_nan_spec.bin_spacing_hz = 100e3;
    aclr_nan_spec.rbw_hz = 100e3;
    aclr_nan_spec.power_dbm.assign(801, -70.0f); // 1910..1990 MHz
    for (std::size_t i = 310; i <= 490; ++i) aclr_nan_spec.power_dbm[i] = -25.0f;
    aclr_nan_spec.power_dbm[600] = std::numeric_limits<float>::quiet_NaN(); // 1970 MHz (+20 MHz adj_upper)
    const auto aclr_nan = evaluate_3gpp_aclr(aclr_nan_spec, 1950e6, aclr_spec);
    CHECK(aclr_nan.available && aclr_nan.worst_adj_dbc > 0.0);

    // 5. SEM overlay segments finite and symmetric
    SpectrumTrace ref_spec;
    ref_spec.start_freq_hz = 3400e6;
    ref_spec.bin_spacing_hz = 100e3;
    ref_spec.rbw_hz = 100e3;
    ref_spec.power_dbm.assign(2000, -60.0f);
    const auto mask_segs = build_3gpp_sem_mask_overlay(ref_spec, 3500e6, 100.0e6, -10.0, segs);
    CHECK(mask_segs.size() >= 6);
    for (const auto& s : mask_segs) {
        CHECK(std::isfinite(s.start_freq_hz) && std::isfinite(s.stop_freq_hz));
        CHECK(std::isfinite(s.start_limit_dbm) && std::isfinite(s.stop_limit_dbm));
    }
}

} // namespace

int main() {
    test_rational_resampler_and_scpi_rules();
    test_sequences_crc_rm_and_mod();
    test_ofdm_dft_s_ofdm_annex_f_and_ca();
    test_sem_fail_closed_nan_and_extreme_bounds();

    if (g_failures > 0) {
        std::cerr << "[test_3gpp_common] FAILED with " << g_failures << " failure(s)\n";
        return 1;
    }
    std::cout << "[test_3gpp_common] ALL PASSED\n";
    return 0;
}
