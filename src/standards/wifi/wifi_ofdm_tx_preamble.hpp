#pragma once

#include "wifi_ofdm_internal.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace astrolabe::standards::wifi::detail {

struct OfdmTxConfig {
    WifiStandard std{WifiStandard::Dot11ac};
    WifiBandwidth bw{WifiBandwidth::Bw20};
    int bw_mhz{20};
    int ru_tones{0};
    int ru_index{0};
    bool has_partial_ru{false};
    bool is_he_eht{false};
    bool is_he_tb{false};
    bool is_he_mu{false};
    int mcs{7};
    McsSpec mcs_spec{};
    OfdmLayout layout{};
    std::size_t n_sts{1};
    std::size_t n_ltf{1};
    int gi_code{0};
    bool short_gi{false};
    int ltf_mult{4};
    bool use_ldpc{false};
    std::size_t psdu_bytes{256};
    double idle_us{20.0};
    double sample_rate_hz{20.0e6};
    std::size_t osr{1};
    std::size_t n_fft_data{64};
    std::size_t n_fft{64};
    std::size_t n_cp_long{16};
    std::size_t n_cp_data{16};
    std::size_t n_cp_he_ltf{16};
    int n_subbands{1};
    std::uint16_t partial_aid{0};
    std::uint8_t scrambler_seed{0x5Du};
};

[[nodiscard]] Result<OfdmTxConfig> parse_and_validate_ofdm_tx_config(const ParameterMap& params);

struct OfdmTxPreambleInput {
    WifiStandard std{WifiStandard::Dot11ac};
    WifiBandwidth bw{WifiBandwidth::Bw20};
    const OfdmLayout* layout{nullptr};
    bool is_he_eht{false};
    bool is_he_mu{false};
    bool is_he_tb{false};
    std::size_t n_ltf{1};
    int ltf_mult{4};
    std::size_t n_fft{64};
    std::size_t n_fft_data{64};
    std::size_t n_cp_long{16};
    std::size_t n_cp_he_ltf{16};
    int n_subbands{1};
    std::size_t extra_sig_syms{0};
    std::span<const std::uint8_t> lsig_coded;
    std::span<const std::uint8_t> htsig_coded;
    std::span<const std::uint8_t> vhtsiga_coded;
    std::span<const std::uint8_t> vhtsigb_coded;
    std::span<const std::uint8_t> hesiga_coded;
    std::span<const std::uint8_t> hesigb_coded;
    std::span<const std::uint8_t> usig_coded;
    std::span<const std::uint8_t> ehtsig_coded;
};

[[nodiscard]] Result<void> append_ofdm_tx_preamble(std::vector<ComplexF>& out,
                                                   const OfdmTxPreambleInput& p,
                                                   std::size_t stream_idx,
                                                   double legacy_csd_ns,
                                                   double csd_ns,
                                                   dsp::IFftBackend& fft);

} // namespace astrolabe::standards::wifi::detail
