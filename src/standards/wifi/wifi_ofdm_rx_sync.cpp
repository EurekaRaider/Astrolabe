#include "wifi_ofdm_rx_internal.hpp"

#include <astrolabe/dsp/simd_ops.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

namespace astrolabe::standards::wifi::rx_detail {

using namespace detail;

Result<SyncAndLsigState> synchronize_and_estimate_legacy_channel(
    const CalibratedIqBurst& burst,
    std::size_t n_fft,
    int n_sb_hint,
    dsp::IFftBackend& fft) {
    const std::size_t n_rx = burst.meta.num_channels;
    const double fs = burst.meta.sample_rate_hz;
    const std::size_t sym_len_long = n_fft + (n_fft / 4);
    if (n_rx == 0) {
        return make_error(ErrorCode::InvalidArgument, "Captured OFDM burst has zero channels");
    }
    for (std::size_t r = 0; r < n_rx; ++r) {
        for (const auto& s : burst.channel_view(r)) {
            if (!std::isfinite(s.real()) || !std::isfinite(s.imag())) {
                return make_error(ErrorCode::InvalidArgument,
                                  "Non-finite samples in OFDM burst");
            }
        }
    }

    SyncAndLsigState st;
    const auto [ps, pe] = detect_ofdm_packet_bounds(burst.channel_view(0), fs);
    st.pkt_s = ps;
    st.pkt_len = pe - ps;
    if (st.pkt_len < 6 * sym_len_long) {
        return make_error(ErrorCode::InvalidArgument, "Captured OFDM packet too short");
    }

    double total_rms_mw = 0.0;
    double max_peak_mw = 0.0;
    for (std::size_t r = 0; r < n_rx; ++r) {
        const auto ch = burst.channel_view(r);
        if (ch.size() < st.pkt_s + st.pkt_len) {
            return make_error(ErrorCode::InvalidArgument,
                              "Captured OFDM burst channel shorter than packet bounds");
        }
        const auto view = ch.subspan(st.pkt_s, st.pkt_len);
        const auto pstats = dsp::compute_power_stats_mw(view);
        total_rms_mw += pstats.mean_mw;
        max_peak_mw = std::max(max_peak_mw, pstats.peak_mw);
    }
    st.avg_rx_rms_dbm = 10.0 * std::log10(std::max(1e-20, total_rms_mw / n_rx));
    st.peak_rx_dbm = 10.0 * std::log10(std::max(1e-20, max_peak_mw));

    // 1. Coarse CFO via L-STF Schmidl-Cox auto-correlation
    const std::size_t d_stf = n_fft / 4;
    const std::size_t stf_corr_len = std::min<std::size_t>((n_fft * 3) / 2, st.pkt_len - d_stf);
    std::complex<double> stf_corr{0.0, 0.0};
    for (std::size_t r = 0; r < n_rx; ++r) {
        const auto v = burst.channel_view(r).subspan(st.pkt_s, st.pkt_len);
        for (std::size_t i = d_stf; i < d_stf + stf_corr_len && i + d_stf < v.size(); ++i) {
            const ComplexF p = v[i + d_stf] * std::conj(v[i]);
            stf_corr += std::complex<double>(p.real(), p.imag());
        }
    }
    const double coarse_cfo_hz =
        std::atan2(stf_corr.imag(), stf_corr.real()) * fs /
        (2.0 * std::numbers::pi * static_cast<double>(d_stf));

    // 2. Fine Timing via FFT-accelerated L-LTF cross-correlation
    auto lltf_ref = build_lltf_single_symbol(n_fft, n_sb_hint, 0.0, fft);
    if (!lltf_ref) return std::unexpected(lltf_ref.error());

    const std::size_t expected_lltf1 = 3 * n_fft;
    const std::size_t search_lo = (expected_lltf1 > n_fft) ? (expected_lltf1 - n_fft) : 0;
    const std::size_t search_hi = std::min(st.pkt_len - 2 * n_fft, expected_lltf1 + n_fft);
    const auto v0 = burst.channel_view(0).subspan(st.pkt_s, st.pkt_len);
    const double dphi_coarse = -2.0 * std::numbers::pi * coarse_cfo_hz / fs;

    const std::size_t pre_len = std::min(st.pkt_len, 6 * n_fft);
    std::vector<ComplexF> v0_pre(v0.begin(), v0.begin() + static_cast<std::ptrdiff_t>(pre_len));
    dsp::frequency_shift_inplace(v0_pre, dphi_coarse);
    st.lltf1_start = find_lltf_start_fft_xcorr(v0_pre, *lltf_ref, search_lo, search_hi, fft);

    // 3. Fine CFO via 2-symbol L-LTF phase difference + dual-symbol repeatability check
    std::complex<double> raw_lltf_acc{0.0, 0.0};
    double e_lltf1 = 0.0;
    double e_lltf2 = 0.0;
    for (std::size_t r = 0; r < n_rx; ++r) {
        const auto vr = burst.channel_view(r).subspan(st.pkt_s, st.pkt_len);
        for (std::size_t k = 0; k < n_fft && st.lltf1_start + n_fft + k < vr.size(); ++k) {
            const ComplexF a = vr[st.lltf1_start + k];
            const ComplexF b = vr[st.lltf1_start + n_fft + k];
            const ComplexF p = b * std::conj(a);
            raw_lltf_acc += std::complex<double>(p.real(), p.imag());
            e_lltf1 += static_cast<double>(std::norm(a));
            e_lltf2 += static_cast<double>(std::norm(b));
        }
    }
    const double lltf_self_coh =
        std::abs(raw_lltf_acc) / std::max(1e-20, std::sqrt(e_lltf1 * e_lltf2));
    if (lltf_self_coh < 0.35) {
        return make_error(ErrorCode::InvalidArgument,
                          "No valid Wi-Fi OFDM L-LTF preamble detected (low dual-symbol coherence)");
    }
    const double coarse_delta_ang = dphi_coarse * static_cast<double>(n_fft);
    const std::complex<double> lltf_cfo_acc =
        raw_lltf_acc * std::complex<double>(std::cos(coarse_delta_ang), std::sin(coarse_delta_ang));
    const double fine_cfo_hz =
        std::atan2(lltf_cfo_acc.imag(), lltf_cfo_acc.real()) * fs /
        (2.0 * std::numbers::pi * static_cast<double>(n_fft));
    st.total_cfo_hz = coarse_cfo_hz + fine_cfo_hz;
    st.lsig_start = st.lltf1_start + 2 * n_fft;

    st.rx_corr.resize(n_rx);
    const double dphi_tot = -2.0 * std::numbers::pi * st.total_cfo_hz / fs;
    for (std::size_t r = 0; r < n_rx; ++r) {
        const auto vr = burst.channel_view(r).subspan(st.pkt_s, st.pkt_len);
        st.rx_corr[r].assign(vr.begin(), vr.end());
        dsp::frequency_shift_inplace(st.rx_corr[r], dphi_tot);
    }

    const double lltf_norm = static_cast<double>(52 * n_sb_hint);
    st.h_leg.assign(n_rx, std::vector<ComplexF>(n_fft, ComplexF{0.0f, 0.0f}));
    double max_tone_pwr = 0.0;
    double sum_tone_pwr = 0.0;
    double total_fft_pwr = 0.0;
    for (std::size_t r = 0; r < n_rx; ++r) {
        auto f1 = fft_ofdm_symbol(st.rx_corr[r], st.lltf1_start, n_fft, lltf_norm, fft);
        auto f2 = fft_ofdm_symbol(st.rx_corr[r], st.lltf1_start + n_fft, n_fft, lltf_norm, fft);
        if (!f1 || !f2) return make_error(ErrorCode::InternalError, "L-LTF FFT failed");
        for (std::size_t b = 0; b < n_fft; ++b) {
            total_fft_pwr += 0.5 * static_cast<double>(std::norm((*f1)[b]) + std::norm((*f2)[b]));
        }
        for (int sb = 0; sb < n_sb_hint; ++sb) {
            const int ck = (2 * sb - (n_sb_hint - 1)) * 32;
            const ComplexF sr_conj = std::conj(subband_rotation(n_sb_hint, sb));
            for (int k20 = -26; k20 <= 26; ++k20) {
                const float ref = ieee_lltf_20m_tone(k20);
                if (ref == 0.0f) continue;
                const std::size_t b = sc_to_fft_bin(ck + k20, n_fft);
                st.h_leg[r][b] = 0.5f * ((*f1)[b] + (*f2)[b]) * (ref * sr_conj);
                const double tp = static_cast<double>(std::norm(st.h_leg[r][b]));
                max_tone_pwr = std::max(max_tone_pwr, tp);
                sum_tone_pwr += tp;
            }
        }
    }
    // Note: when bw_hint > packet BW (e.g., 20 MHz packet in 80 MHz capture), active packet energy
    // still lands on L-LTF subcarriers (not DC bin 0!), so sum_tone_pwr / total_fft_pwr > 0.70,
    // whereas a CFO-centered CW tone lands 100% on DC bin 0 (sum_tone_pwr / total_fft_pwr ~ 0).
    if (!(sum_tone_pwr > 1e-20) || (sum_tone_pwr / std::max(1e-20, total_fft_pwr)) < 0.45 ||
        (max_tone_pwr / sum_tone_pwr) > 0.35) {
        return make_error(ErrorCode::InvalidArgument,
                          "Rejected narrowband/CW signal without wideband L-LTF subcarriers");
    }
    return st;
}

} // namespace astrolabe::standards::wifi::rx_detail
