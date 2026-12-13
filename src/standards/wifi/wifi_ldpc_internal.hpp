#pragma once

#include <astrolabe/standards/wifi/wifi_ldpc.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace astrolabe::standards::wifi::detail {

struct LdpcSpec {
    std::size_t z{27};
    std::size_t m_b{12};
    std::size_t k_b{12};
    std::size_t r_mid{6};
};

struct LdpcRowEntry {
    std::uint8_t col{0};
    std::uint8_t shift{0};
};

struct CachedLdpcMatrix {
    LdpcSpec spec{};
    std::array<std::array<LdpcRowEntry, 24>, 12> rows{};
    std::array<std::uint8_t, 12> row_deg{};
};

struct LdpcDecoderWorkspace {
    std::vector<float> app;
    std::vector<float> r_msg;
    std::vector<std::uint8_t> hard;
};

[[nodiscard]] LdpcSpec get_ldpc_spec(WifiCodeRate rate, std::size_t block_len) noexcept;
[[nodiscard]] int lookup_hb_shift(const LdpcSpec& spec,
                                  WifiCodeRate rate,
                                  std::size_t r,
                                  std::size_t c) noexcept;
[[nodiscard]] const CachedLdpcMatrix& get_cached_ldpc_matrix(WifiCodeRate rate,
                                                             std::size_t block_len) noexcept;

// Reusable-workspace layered Min-Sum BP decoder avoiding per-codeword heap allocations.
[[nodiscard]] bool ldpc_decode_llr_with_workspace(std::span<const float> llr_codeword,
                                                  WifiCodeRate rate,
                                                  std::size_t block_len,
                                                  std::size_t max_iters,
                                                  LdpcDecoderWorkspace& ws,
                                                  std::span<std::uint8_t> out_info);

} // namespace astrolabe::standards::wifi::detail
