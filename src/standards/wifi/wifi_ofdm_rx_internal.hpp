#pragma once

#include "wifi_ofdm_internal.hpp"

#include <array>
#include <cstddef>
#include <span>
#include <vector>

namespace astrolabe::standards::wifi::rx_detail {

struct SyncAndLsigState {
    std::size_t pkt_s{0};
    std::size_t pkt_len{0};
    std::size_t lltf1_start{0};
    std::size_t lsig_start{0};
    int detected_n_sb{1};
    double avg_rx_rms_dbm{0.0};
    double peak_rx_dbm{0.0};
    double total_cfo_hz{0.0};
    std::vector<std::vector<ComplexF>> rx_corr;
    std::vector<std::vector<ComplexF>> h_leg;
};

struct DetectedPpduFormat {
    WifiStandard std{WifiStandard::Dot11ag};
    WifiBandwidth bw{WifiBandwidth::Bw20};
    int mcs{0};
    std::size_t n_sts{1};
    std::size_t n_ltf{1};
    bool short_gi{false};
    bool ldpc{false};
    bool ldpc_extra_sym{false};
    bool is_he_tb{false};
    int pre_fec_factor{4};
    std::size_t extra_sig_syms{0};
    bool sig_crc_ok{false};
    std::size_t psdu_bytes{0}; // >0 for 11a/g & 11n; 0 = A-MPDU subframe delimiter mode (VHT/HE/EHT)
    int gi_code{1};
    int ltf_mult{4};
    int ru_tones{0};
    int ru_idx{0};
    std::size_t xltf_start{0};
    std::size_t data_start{0};
    std::size_t expected_data_syms{0};
};

struct RxSymbolGeometry {
    bool is_he_eht{false};
    std::size_t n_ltf{1};
    std::size_t n_fft_data{64};
    std::size_t n_cp_data{16};
    std::size_t n_cp_ltf{16};
    std::size_t data_start{0};
    std::size_t sym_len_data{80};
    std::size_t num_data_syms{0};
};

[[nodiscard]] Result<RxSymbolGeometry> compute_rx_symbol_geometry(const DetectedPpduFormat& fmt,
                                                                  std::size_t n_fft,
                                                                  std::size_t pkt_len);

[[nodiscard]] Result<void> validate_rx_optional_params(const ParameterMap& params);

[[nodiscard]] Result<WifiBandwidth> resolve_rx_bw_hint(const CalibratedIqBurst& burst,
                                                       const ParameterMap& params,
                                                       double fs_hz,
                                                       bool& out_lock_bw);

[[nodiscard]] Result<SyncAndLsigState> synchronize_and_estimate_legacy_channel(
    const CalibratedIqBurst& burst,
    std::size_t n_fft,
    int n_sb_hint,
    dsp::IFftBackend& fft,
    bool lock_bw = false);

[[nodiscard]] Result<DetectedPpduFormat> detect_and_decode_sig_headers(
    SyncAndLsigState& sync,
    const ParameterMap& params,
    WifiBandwidth bw_hint,
    std::size_t n_fft,
    dsp::IFftBackend& fft);

void estimate_unwrapped_pilot_cpe_and_sco(
    const DetectedPpduFormat& fmt,
    const OfdmLayout& layout,
    std::size_t sym_idx,
    std::size_t pilot_sym_offset,
    std::span<const std::array<ComplexF, 4>> eq_pilots,
    std::vector<double>& p_ang_scratch,
    std::vector<double>& res_scratch,
    std::array<double, 4>& prev_sco_rad,
    std::array<double, 4>& out_cpe_rad,
    std::array<double, 4>& out_sco_rad) noexcept;

[[nodiscard]] double estimate_clock_error_ppm(std::span<const double> sco_slopes_rad,
                                              std::size_t sym_len_data,
                                              double fs_hz,
                                              double scs_hz) noexcept;

} // namespace astrolabe::standards::wifi::rx_detail
