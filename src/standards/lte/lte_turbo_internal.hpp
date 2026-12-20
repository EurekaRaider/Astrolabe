#pragma once

#include <cstddef>
#include <vector>

namespace astrolabe::standards::lte::turbo_detail {

struct QppEntry {
    std::size_t k;
    std::size_t f1;
    std::size_t f2;
};

struct TurboCircularBufferLayout {
    std::size_t rows{0};
    std::size_t k_pi{0};
    std::size_t n_cb{0};
    std::vector<int> map01; // Maps v_k^(0) and v_k^(1) -> d_idx in [0, K+4) or -1 (<NULL>)
    std::vector<int> map2;  // Maps v_k^(2) -> d_idx in [0, K+4) or -1 (<NULL>)
};

[[nodiscard]] const QppEntry& select_qpp_block(std::size_t min_k) noexcept;
[[nodiscard]] std::vector<std::size_t> build_qpp_perm(const QppEntry& qpp);
[[nodiscard]] TurboCircularBufferLayout build_turbo_cb_layout(std::size_t k_len,
                                                              std::size_t n_filler);
[[nodiscard]] std::size_t turbo_rv_start_k0(const TurboCircularBufferLayout& lay,
                                            std::size_t rv_idx) noexcept;

} // namespace astrolabe::standards::lte::turbo_detail
