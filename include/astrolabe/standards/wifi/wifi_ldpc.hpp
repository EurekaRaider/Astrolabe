#pragma once

#include <astrolabe/standards/wifi/wifi_types.hpp>

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace astrolabe::standards::wifi {

// IEEE 802.11-2020 Annex F & §19.3.11.7.5 / §27.3.12.5 QC-LDPC Codec + Rate Matching + Tone Mapper
struct LdpcRateMatchParams {
    std::size_t n_pld{0};
    std::size_t n_cbps{0};
    std::size_t n_sym_init{1};
    std::size_t num_data_syms{1};
    std::size_t n_avbits{0};
    std::size_t l_ldpc{648};
    std::size_t n_cw{1};
    std::size_t n_shrt{0};
    std::size_t n_punc{0};
    std::size_t n_rep{0};
    int pre_fec_factor_final{4};
    bool ldpc_extra_sym{false};
};

[[nodiscard]] std::size_t ldpc_info_bits_per_block(WifiCodeRate rate,
                                                   std::size_t block_len = 648) noexcept;
[[nodiscard]] std::vector<std::uint8_t> ldpc_encode_block(std::span<const std::uint8_t> info_bits,
                                                          WifiCodeRate rate,
                                                          std::size_t block_len = 648);
[[nodiscard]] bool ldpc_verify_syndrome(std::span<const std::uint8_t> codeword,
                                        WifiCodeRate rate,
                                        std::size_t block_len = 648) noexcept;
[[nodiscard]] std::vector<std::uint8_t> ldpc_decode_block(
    std::span<const std::uint8_t> rx_codeword,
    WifiCodeRate rate,
    std::size_t block_len = 648,
    std::size_t max_iters = 12);
[[nodiscard]] std::vector<std::uint8_t> ldpc_decode_llr_block(
    std::span<const float> llr_codeword,
    WifiCodeRate rate,
    std::size_t block_len = 648,
    std::size_t max_iters = 15);

[[nodiscard]] std::size_t lookup_he_eht_ncbps_short(std::size_t n_sd,
                                                    std::size_t n_bpsc,
                                                    std::size_t n_sts) noexcept;
[[nodiscard]] std::size_t compute_pre_fec_padded_bits(std::size_t raw_pld_bits,
                                                      std::size_t n_sd,
                                                      std::size_t n_bpsc,
                                                      std::size_t n_sts,
                                                      WifiCodeRate rate,
                                                      bool is_he_eht,
                                                      int& out_pre_fec_factor,
                                                      std::size_t& out_n_sym_init) noexcept;
[[nodiscard]] std::size_t recover_pre_fec_n_pld(std::size_t n_sym_init,
                                                int pre_fec_factor,
                                                std::size_t n_sd,
                                                std::size_t n_bpsc,
                                                std::size_t n_sts,
                                                WifiCodeRate rate,
                                                bool is_he_eht) noexcept;
[[nodiscard]] LdpcRateMatchParams compute_ieee_ldpc_params(
    std::size_t n_pld,
    std::size_t n_cbps,
    WifiCodeRate rate,
    std::size_t force_n_sym_init = 0,
    int a_init = 4,
    std::size_t n_cbps_short = 0) noexcept;
[[nodiscard]] std::vector<std::uint8_t> ldpc_encode_rate_matched(
    std::span<const std::uint8_t> pld_bits,
    const LdpcRateMatchParams& rm,
    WifiCodeRate rate);
[[nodiscard]] std::vector<std::uint8_t> ldpc_decode_rate_matched(
    std::span<const std::uint8_t> rx_coded_bits,
    const LdpcRateMatchParams& rm,
    WifiCodeRate rate);

// IEEE Std 802.11ac-2013 Table 21-22 (VHT) & 802.11ax-2021 §27.3.12.10 / 802.11be §36.3.12.12 LDPC Tone Mapper (D_TM)
[[nodiscard]] std::size_t ldpc_tone_mapping_distance(std::size_t n_sd,
                                                     bool is_vht = false) noexcept;
[[nodiscard]] std::vector<std::uint8_t> ldpc_tone_map_symbol(
    std::span<const std::uint8_t> sym_bits,
    std::size_t n_sd,
    std::size_t n_bpsc,
    bool inverse = false,
    bool is_vht = false);
void ldpc_tone_map_symbol_into(std::span<const std::uint8_t> sym_bits,
                               std::size_t n_sd,
                               std::size_t n_bpsc,
                               bool inverse,
                               std::vector<std::uint8_t>& out,
                               bool is_vht = false);

} // namespace astrolabe::standards::wifi
