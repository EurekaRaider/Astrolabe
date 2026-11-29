#pragma once

#include "wifi_coding.hpp"

#include <cstddef>

namespace astrolabe::standards::wifi::detail {

struct LdpcSpec {
    std::size_t z{27};
    std::size_t m_b{12};
    std::size_t k_b{12};
    std::size_t r_mid{6};
};

[[nodiscard]] LdpcSpec get_ldpc_spec(WifiCodeRate rate, std::size_t block_len) noexcept;
[[nodiscard]] int lookup_hb_shift(const LdpcSpec& spec,
                                  WifiCodeRate rate,
                                  std::size_t r,
                                  std::size_t c) noexcept;

} // namespace astrolabe::standards::wifi::detail
