#include "../test_utils.hpp"

#include "nr_internal.hpp"
#include "nr_pucch_internal.hpp"

#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/standards/3gpp/ofdm_grid.hpp>
#include <astrolabe/standards/3gpp/sequences.hpp>
#include <astrolabe/standards/nr/nr_module.hpp>

#include <array>
#include <cmath>
#include <complex>
#include <numbers>
#include <string>
#include <vector>

namespace {

using namespace astrolabe;
using namespace astrolabe::standards;
using namespace astrolabe::standards::nr;

CalibratedIqBurst make_nr_burst(const IdealBasebandWaveform& wf,
                                double level_dbm,
                                double cfo_hz = 0.0) {
    CalibratedIqBurst b;
    b.meta = {.center_freq_hz = 3500e6,
              .sample_rate_hz = wf.sample_rate_hz,
              .bandwidth_hz = wf.occupied_bw_hz,
              .num_channels = 1,
              .samples_per_channel = wf.samples.size()};
    b.samples.resize(wf.samples.size());
    const float amp = static_cast<float>(std::pow(10.0, level_dbm / 20.0));
    const double dphi = 2.0 * std::numbers::pi * cfo_hz / wf.sample_rate_hz;
    for (std::size_t i = 0; i < wf.samples.size(); ++i) {
        const double ph = dphi * static_cast<double>(i);
        b.samples[i] = wf.samples[i] *
                       ComplexF(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph))) *
                       amp;
    }
    return b;
}

TEST(NrPucchAndConfigTest, PucchFormat0IndependentBothSymbolsVerifyTs38211) {
    auto mod = create_nr_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();
    auto fft = dsp::create_default_fft_backend();
    ASSERT_NE(fft, nullptr);

    // 3GPP TS 38.211 §6.3.2.3.1: Format 0 has NO DMRS; BOTH symbols 12 & 13 carry UCI m_cs!
    // build_nr_uci_bits packs uci_payload LSB-first: 0->{0,0}->0, 1->{1,0}->9, 2->{0,1}->3, 3->{1,1}->6.
    constexpr std::array<std::size_t, 4> kExpectedMcs{{0u, 9u, 3u, 6u}};
    const auto grid_spec = make_nr_slot_grid(*lookup_nr_fr1_grid(20, 30));
    const auto alphas = compute_nr_pucch_hop_alphas_rad(0, 0, 1);

    for (std::size_t payload = 0; payload < 4; ++payload) {
        const ParameterMap pm{{"ch", "PUCCH"}, {"bw", "20"}, {"scs", "30"},
                              {"pucch_fmt", "0"}, {"uci_bits", "2"},
                              {"uci_payload", std::to_string(payload)}};
        auto wf = gen->generate(pm);
        ASSERT_TRUE(wf.has_value()) << wf.error().message;

        // Directly demodulate TX slot and check BOTH symbol 12 and symbol 13 carry m_cs.
        auto tx_grid = threegpp::demodulate_slot_grid(grid_spec, wf->samples, 0, 0, *fft);
        ASSERT_TRUE(tx_grid.has_value());
        const double mcs_rad =
            (2.0 * std::numbers::pi * static_cast<double>(kExpectedMcs[payload])) / 12.0;
        for (std::size_t sym_l : {12u, 13u}) {
            auto ref = threegpp::generate_low_papr_sequence(12, 0, 0, alphas[sym_l] + mcs_rad);
            ASSERT_TRUE(ref.has_value());
            const auto row = tx_grid->symbol_row(sym_l).subspan(0, 12);
            std::complex<double> dot{0.0, 0.0};
            double e = 0.0;
            for (std::size_t k = 0; k < 12; ++k) {
                dot += std::complex<double>(row[k].real(), row[k].imag()) *
                       std::conj(std::complex<double>((*ref)[k].real(), (*ref)[k].imag()));
                e += std::norm(row[k]);
            }
            const double rho = std::abs(dot) / std::sqrt(12.0 * std::max(e, 1e-20));
            EXPECT_GT(rho, 0.999) << "payload=" << payload << " sym=" << sym_l;
        }

        auto res = demod->analyze(make_nr_burst(*wf, -10.0, 250.0), pm);
        ASSERT_TRUE(res.has_value()) << res.error().message;
        EXPECT_TRUE(res->pass && ASTROLABE_EXPECT_METRIC(res, "UCI_PASS") == 1.0);
        EXPECT_LT(ASTROLABE_EXPECT_METRIC(res, "EVM_RMS_PCT"), 0.5);
    }
}

TEST(NrPucchAndConfigTest, ConfigAutoFitIdleCapDlTmSingleRbAndRejections) {
    auto mod = create_nr_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    // 1. Omitted rb_num with rb_start > 0 auto-fits max_rb - rb_start (PUSCH, TP-PUSCH, SRS).
    for (const auto& pm : std::vector<ParameterMap>{
             {{"ch", "PUSCH"}, {"bw", "20"}, {"scs", "30"}, {"rb_start", "10"}},
             {{"ch", "PUSCH"}, {"bw", "20"}, {"scs", "30"}, {"tp", "1"}, {"rb_start", "10"}},
             {{"ch", "SRS"}, {"bw", "20"}, {"scs", "30"}, {"rb_start", "10"}},
         }) {
        auto wf = gen->generate(pm);
        ASSERT_TRUE(wf.has_value()) << wf.error().message;
        auto res = demod->analyze(make_nr_burst(*wf, -10.0), pm);
        ASSERT_TRUE(res.has_value()) << res.error().message;
        EXPECT_TRUE(res->pass);
    }

    // 2. NR-FR1-TM3.2 / TM3.3 with rb_num=1 must not crash on empty split bucket.
    EXPECT_TRUE(gen->generate({{"preset", "NR-FR1-TM3.2"}, {"bw", "20"}, {"scs", "30"}, {"rb_num", "1"}}).has_value());
    EXPECT_TRUE(gen->generate({{"preset", "NR-FR1-TM3.3"}, {"bw", "20"}, {"scs", "30"}, {"rb_num", "1"}}).has_value());

    // 3. Reject huge idle_us, DL PI2BPSK, invalid ca/TM channel, short-PRACH root >= 138, & off-center Nyquist.
    EXPECT_FALSE(gen->generate({{"ch", "PUSCH"}, {"bw", "20"}, {"scs", "30"}, {"idle_us", "1e12"}}).has_value());
    EXPECT_FALSE(gen->generate({{"dir", "DL"}, {"ch", "PDSCH"}, {"bw", "20"}, {"scs", "30"}, {"mod", "PI2BPSK"}}).has_value());
    EXPECT_FALSE(gen->generate({{"ch", "PUSCH"}, {"bw", "20"}, {"scs", "30"}, {"ca", "3CC"}}).has_value());
    EXPECT_FALSE(gen->generate({{"ch", "NR-FR1-TM_BOGUS"}, {"bw", "20"}, {"scs", "30"}}).has_value());
    EXPECT_FALSE(gen->generate({{"ch", "PRACH"}, {"bw", "20"}, {"scs", "30"}, {"prach_fmt", "A1"}, {"prach_root", "138"}}).has_value());
    EXPECT_FALSE(gen->generate({{"ch", "PUSCH"}, {"bw", "20"}, {"scs", "30"}, {"rb_start", "45"}, {"rb_num", "6"}, {"srate", "5e6"}}).has_value());
}

TEST(NrPucchAndConfigTest, PuschDmrsType2MultiSlotLockAndTddActivePower) {
    auto mod = create_nr_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    // 1. DMRS Type 2 (sqrt(3)-boosted) RX searching slots {0, 1} on a slot-1-only capture must NOT
    //    false-early-lock on candidate 0; it must lock slot 1 with CRC pass & low EVM.
    const ParameterMap tx_pm{{"ch", "PUSCH"}, {"bw", "20"}, {"scs", "30"}, {"mod", "QPSK"},
                             {"dmrs_type", "2"}, {"slot_idx", "1"}, {"slots", "1"},
                             {"duplex", "TDD"}, {"idle_us", "500"}};
    auto wf = gen->generate(tx_pm);
    ASSERT_TRUE(wf.has_value()) << wf.error().message;
    ParameterMap rx_pm = tx_pm;
    rx_pm["slot_idx"] = "0";
    rx_pm["slots"] = "2";
    auto res = demod->analyze(make_nr_burst(*wf, -10.0), rx_pm);
    ASSERT_TRUE(res.has_value()) << res.error().message;
    EXPECT_TRUE(res->pass);
    EXPECT_EQ(ASTROLABE_EXPECT_METRIC(res, "CRC_PASS"), 1.0);
    EXPECT_LT(ASTROLABE_EXPECT_METRIC(res, "EVM_RMS_PCT"), 0.5);
    // 2. Active-slot slicing must measure true -10.0 dBm slot power (not zero-pad or TDD OFF gap).
    EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(res, "POWER_RMS"), -10.0, 0.10);
}

TEST(NrPucchAndConfigTest, Wide60M2ccFlatnessPrachTruncationOnsetAndHugePucchF1) {
    auto mod = create_nr_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();

    // 1. 60 MHz / 30 kHz 2CC CA must have flat edge RBs & exact per-CC power (no -32 dB droop or leakage).
    const ParameterMap ca60{{"ca", "2CC"}, {"cc0.bw", "60"}, {"cc0.scs", "30"}, {"cc0.mod", "64QAM"},
                            {"cc1.bw", "60"}, {"cc1.scs", "30"}, {"cc1.mod", "64QAM"}};
    auto wf60 = gen->generate(ca60);
    ASSERT_TRUE(wf60.has_value()) << wf60.error().message;
    auto r60 = demod->analyze(make_nr_burst(*wf60, -10.0), ca60);
    ASSERT_TRUE(r60.has_value()) << r60.error().message;
    EXPECT_TRUE(r60->pass);
    EXPECT_LT(ASTROLABE_EXPECT_METRIC(r60, "EVM_RMS_PCT"), 1.0);
    EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(r60, "CC0_POWER_RMS"), -13.01, 0.25);
    EXPECT_NEAR(ASTROLABE_EXPECT_METRIC(r60, "CC1_POWER_RMS"), -13.01, 0.25);

    // 2. NR PRACH Format A1: 50% truncated burst rejected; 50-sample leading idle preserves preamble idx.
    const ParameterMap pr_pm{{"ch", "PRACH"}, {"bw", "20"}, {"scs", "30"}, {"prach_fmt", "A1"},
                             {"prach_ncs", "2"}, {"prach_idx", "9"}};
    auto wf_pr = gen->generate(pr_pm);
    ASSERT_TRUE(wf_pr.has_value());
    auto b_trunc = make_nr_burst(*wf_pr, -10.0);
    b_trunc.samples.resize(b_trunc.samples.size() / 2);
    b_trunc.meta.samples_per_channel = b_trunc.samples.size();
    EXPECT_FALSE(demod->analyze(b_trunc, pr_pm).has_value());

    auto b_lead = make_nr_burst(*wf_pr, -10.0);
    b_lead.samples.insert(b_lead.samples.begin(), 50, ComplexF{0.0f, 0.0f});
    b_lead.meta.samples_per_channel = b_lead.samples.size();
    auto r_lead = demod->analyze(b_lead, pr_pm);
    ASSERT_TRUE(r_lead.has_value()) << r_lead.error().message;
    EXPECT_TRUE(r_lead->pass);
    EXPECT_EQ(ASTROLABE_EXPECT_METRIC(r_lead, "DETECTED_PREAMBLE_IDX"), 9.0);

    // 3. NR PUCCH Format 1 with huge finite 1-RB IQ (1e18f at bw=100, scs=30) must not overflow to NaN.
    const ParameterMap f1_pm{{"ch", "PUCCH"}, {"bw", "100"}, {"scs", "30"}, {"pucch_fmt", "1"},
                             {"rb_start", "0"}, {"uci_bits", "2"}, {"uci_payload", "2"}};
    auto wf_f1 = gen->generate(f1_pm);
    ASSERT_TRUE(wf_f1.has_value());
    auto b_huge = make_nr_burst(*wf_f1, -10.0);
    for (auto& s : b_huge.samples) s *= 1.0e18f;
    auto r_huge = demod->analyze(b_huge, f1_pm);
    ASSERT_TRUE(r_huge.has_value()) << r_huge.error().message;
    EXPECT_TRUE(std::isfinite(ASTROLABE_EXPECT_METRIC(r_huge, "EVM_RMS_PCT")));
    EXPECT_LT(ASTROLABE_EXPECT_METRIC(r_huge, "EVM_RMS_PCT"), 1.0);
}

std::vector<std::uint8_t> deinterleave_ul_polar_bil(const std::vector<std::uint8_t>& f_bits) {
    const std::size_t e_len = f_bits.size();
    std::size_t t = 0;
    while ((t * (t + 1)) / 2 < e_len) ++t;
    std::vector<std::vector<int>> idx(t, std::vector<int>(t, -1));
    std::size_t k = 0;
    for (std::size_t r = 0; r < t && k < e_len; ++r) {
        for (std::size_t c = 0; c < t - r && k < e_len; ++c) idx[r][c] = static_cast<int>(k++);
    }
    std::vector<std::uint8_t> e_bits(e_len, 0u);
    std::size_t f_pos = 0;
    for (std::size_t c = 0; c < t; ++c) {
        for (std::size_t r = 0; r < t - c; ++r) {
            if (idx[r][c] >= 0) e_bits[static_cast<std::size_t>(idx[r][c])] = f_bits[f_pos++];
        }
    }
    return e_bits;
}

TEST(NrPucchAndConfigTest, PcPolarWeightMinThresholdAtBoundary216To217) {
    // 3GPP TS 38.212 §6.3.1.2.1: for A=19 (K=25, N=256), n_PC^wm flips 0->1 strictly at E=216->217.
    // De-interleaving UL BIL exposes rate-matched mother tails directly (non-vacuous across all mutations).
    const auto payload19 = threegpp::generate_gold_bits(0x1357u, 19);
    auto get_e = [&](std::size_t e_len) {
        auto cw = nr_polar_encode_with_crc(payload19, threegpp::CrcType::Crc6, e_len, 0, false);
        EXPECT_TRUE(cw.has_value());
        return cw ? deinterleave_ul_polar_bil(*cw) : std::vector<std::uint8_t>{};
    };
    const auto e215 = get_e(215), e216 = get_e(216), e217 = get_e(217), e218 = get_e(218), e256 = get_e(256);
    ASSERT_EQ(e256.size(), 256u);
    EXPECT_EQ(e215, std::vector<std::uint8_t>(e216.end() - 215, e216.end()));
    EXPECT_EQ(e217, std::vector<std::uint8_t>(e218.end() - 217, e218.end()));
    EXPECT_EQ(e217, std::vector<std::uint8_t>(e256.end() - 217, e256.end()));
    EXPECT_NE(e216, std::vector<std::uint8_t>(e256.end() - 216, e256.end()));
    for (std::size_t e_len : {216u, 217u}) {
        const auto cw = nr_polar_encode_with_crc(payload19, threegpp::CrcType::Crc6, e_len, 0, false);
        ASSERT_TRUE(cw.has_value());
        std::vector<float> llr(cw->size());
        for (std::size_t i = 0; i < cw->size(); ++i) llr[i] = (*cw)[i] ? -6.0f : 6.0f;
        const auto dec = nr_polar_decode_with_crc(llr, 19, threegpp::CrcType::Crc6, 0, false);
        ASSERT_TRUE(dec.has_value() && dec->crc_pass && dec->payload_bits == payload19);
    }
}

TEST(NrPucchAndConfigTest, Comb4SrsOffsetAndFullLengthCroppedOnset) {
    // NR SRS Comb-4: coarse timing offset (+18), short cropped capture, AND full-length (>=slot_len)
    // cropped-onset capture (exercises nr_srs_needs_leading_zero_pad power-onset scan).
    auto mod = create_nr_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();
    const ParameterMap srs_pm{{"ch", "SRS"}, {"bw", "20"}, {"scs", "30"},
                              {"srs_comb", "4"}, {"srs_symbols", "1"}};
    auto wf_srs = gen->generate(srs_pm);
    ASSERT_TRUE(wf_srs.has_value()) << wf_srs.error().message;

    auto b_shift = make_nr_burst(*wf_srs, -10.0);
    b_shift.samples.insert(b_shift.samples.begin(), 18, ComplexF{0.0f, 0.0f});
    b_shift.meta.samples_per_channel = b_shift.samples.size();
    auto r_shift = demod->analyze(b_shift, srs_pm);
    ASSERT_TRUE(r_shift.has_value()) << r_shift.error().message;
    EXPECT_TRUE(r_shift->pass && ASTROLABE_EXPECT_METRIC(r_shift, "CRC_PASS") == 1.0);

    // Full-length (>= slot_len) cropped-onset SRS capture with trailing idle (bw=20 scs=30: slot=15360),
    // plus bw=100 scs=30 (active_off=57056, exact 32-sample block boundary) cropped by 6 samples.
    auto wf_idle = gen->generate({{"ch", "SRS"}, {"bw", "20"}, {"scs", "30"},
                                  {"srs_comb", "4"}, {"srs_symbols", "1"}, {"idle_us", "500"}});
    ASSERT_TRUE(wf_idle.has_value());
    auto b_full_crop = make_nr_burst(*wf_idle, -10.0);
    b_full_crop.samples.erase(b_full_crop.samples.begin(), b_full_crop.samples.begin() + 1000);
    b_full_crop.meta.samples_per_channel = b_full_crop.samples.size();
    ASSERT_GE(b_full_crop.samples.size(), 15360u);
    auto r_full_crop = demod->analyze(b_full_crop, srs_pm);
    ASSERT_TRUE(r_full_crop.has_value()) << r_full_crop.error().message;
    EXPECT_TRUE(r_full_crop->pass && ASTROLABE_EXPECT_METRIC(r_full_crop, "CRC_PASS") == 1.0);

    const ParameterMap srs100_pm{{"ch", "SRS"}, {"bw", "100"}, {"scs", "30"},
                                 {"srs_comb", "4"}, {"srs_symbols", "1"}};
    auto wf100 = gen->generate({{"ch", "SRS"}, {"bw", "100"}, {"scs", "30"},
                                {"srs_comb", "4"}, {"srs_symbols", "1"}, {"idle_us", "100"}});
    ASSERT_TRUE(wf100.has_value());
    auto b100 = make_nr_burst(*wf100, -10.0);
    b100.samples.erase(b100.samples.begin(), b100.samples.begin() + 6);
    b100.meta.samples_per_channel = b100.samples.size();
    ASSERT_GE(b100.samples.size(), 61440u);
    auto r100 = demod->analyze(b100, srs100_pm);
    ASSERT_TRUE(r100.has_value()) << r100.error().message;
    EXPECT_TRUE(r100->pass && ASTROLABE_EXPECT_METRIC(r100, "CRC_PASS") == 1.0);
    EXPECT_LT(ASTROLABE_EXPECT_METRIC(r100, "EVM_RMS_PCT"), 1.0);

    auto b_crop = make_nr_burst(*wf_srs, -10.0);
    const std::size_t active_tail = 2400;
    if (b_crop.samples.size() > active_tail) {
        b_crop.samples.erase(b_crop.samples.begin(),
                             b_crop.samples.end() - static_cast<std::ptrdiff_t>(active_tail));
        b_crop.meta.samples_per_channel = b_crop.samples.size();
    }
    auto r_crop = demod->analyze(b_crop, srs_pm);
    ASSERT_TRUE(r_crop.has_value()) << r_crop.error().message;
    EXPECT_TRUE(r_crop->pass && ASTROLABE_EXPECT_METRIC(r_crop, "CRC_PASS") == 1.0);
}

TEST(NrPucchAndConfigTest, NarrowbandCroppedOnsetSrsStillDetectsAndDemodulates) {
    // Narrowband 4-RB SRS inside 100 MHz/30 kHz slot has peak energy near end of slot; scanning
    // full slot_len (not stopping at active_off + kBlk) prevents misclassifying a cropped burst.
    auto mod = create_nr_module();
    auto gen = mod->create_waveform_generator();
    auto demod = mod->create_demodulator();
    const ParameterMap rx_pm{{"ch", "SRS"}, {"bw", "100"}, {"scs", "30"}, {"srs_comb", "2"},
                             {"rb_num", "4"}, {"cell_id", "26"}, {"srs_symbols", "1"}};
    ParameterMap tx_pm = rx_pm;
    tx_pm["idle_us"] = "100";
    auto wf = gen->generate(tx_pm);
    ASSERT_TRUE(wf.has_value()) << wf.error().message;
    auto burst = make_nr_burst(*wf, -10.0);
    burst.samples.erase(burst.samples.begin(), burst.samples.begin() + 100);
    burst.meta.samples_per_channel = burst.samples.size();
    ASSERT_GE(burst.samples.size(), 61440u);
    auto res = demod->analyze(burst, rx_pm);
    ASSERT_TRUE(res.has_value()) << res.error().message;
    EXPECT_TRUE(res->pass && ASTROLABE_EXPECT_METRIC(res, "CRC_PASS") == 1.0);
    EXPECT_LT(ASTROLABE_EXPECT_METRIC(res, "EVM_RMS_PCT"), 1.0);
}

} // namespace
