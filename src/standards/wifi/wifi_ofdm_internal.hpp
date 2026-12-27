#pragma once

#include "wifi_coding.hpp"
#include "wifi_ofdm.hpp"

#include <array>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace astrolabe::standards::wifi::detail {

inline constexpr double kSubcarrierSpacingHz = 312.5e3; // 20 MHz / 64

[[nodiscard]] inline std::size_t sc_to_fft_bin(int k, std::size_t n_fft) noexcept {
    const int idx = (k >= 0) ? k : (static_cast<int>(n_fft) + k);
    return static_cast<std::size_t>(idx) % n_fft;
}

[[nodiscard]] float pilot_base_sign(WifiBandwidth bw,
                                    std::size_t pilot_idx,
                                    std::size_t sym_idx) noexcept;
[[nodiscard]] float ieee_data_pilot_sign(WifiStandard std,
                                         std::size_t n_pilots,
                                         std::size_t data_sym_idx,
                                         std::size_t pilot_idx,
                                         std::size_t pilot_sym_offset,
                                         std::size_t n_sts = 1,
                                         std::size_t stream_idx = 0) noexcept;
[[nodiscard]] ComplexF subband_rotation(int n_subbands, int sb_idx) noexcept;
[[nodiscard]] ComplexF ht_vht_subband_gamma(WifiStandard std,
                                            WifiBandwidth bw,
                                            int k) noexcept;
[[nodiscard]] ComplexF apply_csd_tone(ComplexF tone,
                                      int k,
                                      double csd_ns,
                                      double df_hz = kSubcarrierSpacingHz) noexcept;

[[nodiscard]] Result<void> append_ofdm_symbol_from_bins(
    std::span<const ComplexF> freq_bins,
    std::size_t n_cp,
    double active_count_norm,
    std::vector<ComplexF>& td_scratch,
    std::vector<ComplexF>& out,
    dsp::IFftBackend& fft);

[[nodiscard]] Result<std::vector<ComplexF>> build_ofdm_symbol(
    std::span<const ComplexF> freq_bins,
    std::size_t n_cp,
    double active_count_norm,
    dsp::IFftBackend& fft);

[[nodiscard]] Result<std::vector<ComplexF>> build_lltf_single_symbol(
    std::size_t n_fft,
    int n_subbands,
    double csd_ns,
    dsp::IFftBackend& fft);

[[nodiscard]] Result<std::vector<ComplexF>> build_legacy_sig_symbol(
    std::span<const std::uint8_t> coded_48bits,
    bool qbpsk_rotate,
    std::size_t sym_pilot_idx,
    std::size_t n_fft,
    std::size_t n_cp,
    int n_subbands,
    double csd_ns,
    dsp::IFftBackend& fft);

// IEEE 802.11ax/be 52-data-subcarrier SIG symbol ([-28..+28] excluding {0, -21, -7, +7, +21})
[[nodiscard]] Result<std::vector<ComplexF>> build_sig52_symbol(
    std::span<const std::uint8_t> coded_52bits,
    std::size_t sym_pilot_idx,
    std::size_t n_fft,
    std::size_t n_cp,
    int n_subbands,
    double csd_ns,
    dsp::IFftBackend& fft);

// IEEE 802.11ax/be >=40 MHz dual content-channel (CC1 even subbands, CC2 odd subbands) SIG symbol
[[nodiscard]] Result<std::vector<ComplexF>> build_dual_cc_sig52_symbol(
    std::span<const std::uint8_t> cc1_coded_52bits,
    std::span<const std::uint8_t> cc2_coded_52bits,
    std::size_t sym_pilot_idx,
    std::size_t n_fft,
    std::size_t n_cp,
    int n_subbands,
    double csd_ns,
    dsp::IFftBackend& fft);

[[nodiscard]] Result<std::vector<ComplexF>> build_xstf_symbol(
    bool is_he_eht,
    std::size_t n_fft_sig,
    std::size_t n_cp_sig,
    int n_subbands,
    double csd_ns,
    dsp::IFftBackend& fft);

[[nodiscard]] Result<std::vector<ComplexF>> fft_ofdm_symbol(
    std::span<const ComplexF> ch_iq,
    std::size_t fft_start,
    std::size_t n_fft,
    double active_count_norm,
    dsp::IFftBackend& fft);

// ---- IEEE 802.11 SIG Header Codecs (L-SIG / HT-SIG / VHT-SIG-A & B / HE-SIG-A / U-SIG + EHT-SIG) ----

struct DecodedLsig {
    bool valid{false};
    int rate_idx{0};
    std::uint16_t length_bytes{0};
};
[[nodiscard]] std::vector<std::uint8_t> encode_lsig_bits(int legacy_rate_idx,
                                                         std::uint16_t length_bytes);
[[nodiscard]] DecodedLsig decode_lsig_bits(std::span<const std::uint8_t> bits);

[[nodiscard]] std::uint16_t compute_ppdu_lsig_length(WifiStandard std,
                                                     std::size_t psdu_bytes,
                                                     std::size_t n_ltf,
                                                     std::size_t num_data_syms,
                                                     bool short_gi,
                                                     int gi_code,
                                                     std::size_t extra_sig_syms = 0,
                                                     bool is_he_mu = false,
                                                     int ltf_mult = 4) noexcept;
[[nodiscard]] std::size_t recover_ppdu_num_data_syms(WifiStandard std,
                                                     std::uint16_t lsig_len,
                                                     std::size_t n_ltf,
                                                     bool short_gi,
                                                     bool sgi_disambig,
                                                     int gi_code,
                                                     std::size_t extra_sig_syms = 0,
                                                     bool is_he_mu = false,
                                                     int ltf_mult = 4) noexcept;

struct DecodedHtSig {
    bool valid{false};
    int mcs{0};
    WifiBandwidth bw{WifiBandwidth::Bw20};
    std::uint16_t ht_length{0};
    bool ldpc{false};
    bool short_gi{false};
    std::size_t n_sts{1};
};
[[nodiscard]] std::vector<std::uint8_t> encode_htsig_bits(int mcs,
                                                          WifiBandwidth bw,
                                                          std::uint16_t ht_length,
                                                          bool ldpc,
                                                          bool short_gi);
[[nodiscard]] DecodedHtSig decode_htsig_bits(std::span<const std::uint8_t> bits);

struct DecodedVhtSigA {
    bool valid{false};
    WifiBandwidth bw{WifiBandwidth::Bw20};
    std::size_t n_sts{1};
    int mcs{0};
    bool ldpc{false};
    bool ldpc_extra_sym{false};
    bool short_gi{false};
    bool sgi_disambig{false};
    std::uint16_t partial_aid{0};
};
[[nodiscard]] std::vector<std::uint8_t> encode_vhtsiga_bits(WifiBandwidth bw,
                                                            std::size_t n_sts,
                                                            int mcs,
                                                            bool ldpc,
                                                            bool short_gi,
                                                            bool sgi_disambig,
                                                            std::uint16_t partial_aid = 0,
                                                            bool ldpc_extra_sym = false);
[[nodiscard]] DecodedVhtSigA decode_vhtsiga_bits(std::span<const std::uint8_t> bits);
[[nodiscard]] std::vector<std::uint8_t> encode_vhtsigb_bits(WifiBandwidth bw,
                                                            std::size_t apep_bytes);

struct DecodedHeSigA {
    bool valid{false};
    bool is_tb{false};
    bool is_mu{false};
    WifiBandwidth bw{WifiBandwidth::Bw20};
    int mcs{0};
    std::size_t n_sts{1};
    std::size_t n_ltf{1};
    int gi_code{1};
    int ltf_mult{2};
    bool ldpc{true};
    bool ldpc_extra_sym{false};
    int pre_fec_factor{4}; // 1..4 per IEEE 802.11ax §27.3.12.5
    bool pe_disambig{false};
    std::size_t num_sigb_syms{0};
};

struct DecodedHeSigB {
    bool valid{false};
    int mcs{0};
    std::size_t n_sts{1};
    bool ldpc{true};
    int ru_tones{0};
    int ru_index{0};
};

[[nodiscard]] std::vector<std::uint8_t> encode_hesiga_su_bits(WifiBandwidth bw,
                                                              int mcs,
                                                              std::size_t n_sts,
                                                              int gi_code,
                                                              bool ldpc,
                                                              bool ldpc_extra_sym = false,
                                                              int pre_fec_factor = 4,
                                                              int ltf_mult = 2,
                                                              bool pe_disambig = false);
[[nodiscard]] std::vector<std::uint8_t> encode_hesiga_mu_bits(WifiBandwidth bw,
                                                              std::size_t n_ltf,
                                                              int gi_code,
                                                              std::size_t num_sigb_syms,
                                                              bool ldpc_extra_sym = false,
                                                              int pre_fec_factor = 4,
                                                              int ltf_mult = 2,
                                                              bool pe_disambig = false);
[[nodiscard]] std::vector<std::uint8_t> encode_hesiga_tb_bits(WifiBandwidth bw);
[[nodiscard]] DecodedHeSigA decode_hesiga_bits(std::span<const std::uint8_t> bits52,
                                               bool is_he_mu_lsig = false);

[[nodiscard]] std::vector<std::uint8_t> encode_hesigb_coded_bits(WifiBandwidth bw,
                                                                 int mcs,
                                                                 std::size_t n_sts,
                                                                 bool ldpc,
                                                                 int ru_tones,
                                                                 int ru_index,
                                                                 std::size_t& out_num_syms);
[[nodiscard]] DecodedHeSigB decode_hesigb_coded_bits(WifiBandwidth bw,
                                                     std::span<const std::uint8_t> coded_bits);

struct DecodedUSig {
    bool valid{false};
    std::uint8_t phy_version{0};
    WifiBandwidth bw{WifiBandwidth::Bw20};
    std::uint8_t ppdu_type{1};
    std::uint8_t eht_sig_mcs{0};
    std::size_t num_eht_sig_syms{2};
};
struct DecodedEhtSig {
    bool valid{false};
    int mcs{0};
    std::size_t n_sts{1};
    std::size_t n_ltf{1};
    int gi_code{1};
    int ltf_mult{2};
    bool ldpc{true};
    bool ldpc_extra_sym{false};
    int pre_fec_factor{4};
    bool pe_disambig{false};
    int ru_tones{0};
    int ru_index{0};
};
[[nodiscard]] std::vector<std::uint8_t> encode_usig_bits(WifiBandwidth bw,
                                                         bool has_partial_ru,
                                                         std::size_t num_eht_sig_syms);
[[nodiscard]] DecodedUSig decode_usig_bits(std::span<const std::uint8_t> bits52);
[[nodiscard]] std::vector<std::uint8_t> encode_ehtsig_coded_bits(WifiBandwidth bw,
                                                                 int mcs,
                                                                 std::size_t n_sts,
                                                                 std::size_t n_ltf,
                                                                 int gi_code,
                                                                 bool ldpc,
                                                                 int ru_tones,
                                                                 int ru_index,
                                                                 std::size_t& out_num_syms,
                                                                 bool ldpc_extra_sym = false,
                                                                 int pre_fec_factor = 4,
                                                                 int ltf_mult = 2,
                                                                 bool pe_disambig = false);
[[nodiscard]] DecodedEhtSig decode_ehtsig_coded_bits(WifiBandwidth bw,
                                                     std::span<const std::uint8_t> coded_bits,
                                                     std::uint8_t ppdu_type);

// ---- MIMO LTF Channel Estimation (1x/2x/4x LTF + Polar Interpolation) & MMSE/ZF Weights ----

struct MimoChannelEstimate {
    std::vector<std::array<std::array<ComplexF, 4>, 4>> h_mimo;
    std::vector<std::array<std::array<ComplexF, 4>, 4>> eq_w;
    double flatness_db{0.0};
    bool flatness_pass{true};
};

[[nodiscard]] Result<MimoChannelEstimate> estimate_mimo_channel_and_weights(
    WifiStandard std,
    WifiBandwidth bw,
    const OfdmLayout& layout,
    std::size_t n_rx,
    std::size_t n_sts,
    std::size_t n_ltf,
    int ltf_mult,
    std::size_t xltf_start,
    std::size_t n_fft_data,
    std::size_t n_cp_ltf,
    const std::vector<std::vector<ComplexF>>& rx_corr,
    const std::vector<std::vector<ComplexF>>& h_leg,
    dsp::IFftBackend& fft,
    bool has_partial_ru = false);

[[nodiscard]] std::array<ComplexF, 4> equalize_subcarrier(
    int k,
    std::size_t n_fft_data,
    std::size_t n_rx,
    std::size_t n_sts,
    const std::vector<std::array<std::array<ComplexF, 4>, 4>>& eq_w,
    const std::vector<std::vector<ComplexF>>& y_sym) noexcept;

// ---- Packet Bounds, FFT-Accelerated L-LTF Sync & 4x4 MIMO Linear Solver ----

[[nodiscard]] std::pair<std::size_t, std::size_t> detect_ofdm_packet_bounds(
    std::span<const ComplexF> iq,
    double fs_hz);

[[nodiscard]] std::size_t find_lltf_start_fft_xcorr_precomputed(
    std::span<const ComplexF> v_spec,
    std::size_t pre_len,
    std::span<const ComplexF> lltf_ref,
    std::size_t search_lo,
    std::size_t search_hi,
    dsp::IFftBackend& fft);

[[nodiscard]] std::size_t find_lltf_start_fft_xcorr(std::span<const ComplexF> v0_pre,
                                                    std::span<const ComplexF> lltf_ref,
                                                    std::size_t search_lo,
                                                    std::size_t search_hi,
                                                    dsp::IFftBackend& fft);

[[nodiscard]] std::array<ComplexF, 4> solve_complex_linear_4x4(
    std::array<std::array<std::complex<double>, 4>, 4> a,
    std::array<std::complex<double>, 4> b,
    std::size_t n) noexcept;

} // namespace astrolabe::standards::wifi::detail
