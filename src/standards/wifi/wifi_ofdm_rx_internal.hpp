#pragma once

#include "wifi_ofdm_internal.hpp"

#include <cstddef>
#include <vector>

namespace astrolabe::standards::wifi::rx_detail {

struct SyncAndLsigState {
    std::size_t pkt_s{0};
    std::size_t pkt_len{0};
    std::size_t lltf1_start{0};
    std::size_t lsig_start{0};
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


[[nodiscard]] Result<SyncAndLsigState> synchronize_and_estimate_legacy_channel(
    const CalibratedIqBurst& burst,
    std::size_t n_fft,
    int n_sb_hint,
    dsp::IFftBackend& fft);

[[nodiscard]] Result<DetectedPpduFormat> detect_and_decode_sig_headers(
    SyncAndLsigState& sync,
    const ParameterMap& params,
    WifiBandwidth bw_hint,
    std::size_t n_fft,
    dsp::IFftBackend& fft);

} // namespace astrolabe::standards::wifi::rx_detail
