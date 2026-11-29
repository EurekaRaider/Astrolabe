#pragma once

#include "wifi_ofdm_internal.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace astrolabe::standards::wifi::detail {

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
                                                   double csd_ns,
                                                   dsp::IFftBackend& fft);

} // namespace astrolabe::standards::wifi::detail
