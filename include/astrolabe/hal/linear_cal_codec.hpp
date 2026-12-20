#pragma once

#include <astrolabe/hal/linear_cal_table.hpp>

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

namespace astrolabe::hal {

[[nodiscard]] Result<CalRecordStatus> apply_cal_point_to_state_with_status(
    LinearIqCalState& st,
    const CalibrationPoint& pt);

[[nodiscard]] Result<void> apply_cal_point_to_state(LinearIqCalState& st,
                                                    const CalibrationPoint& pt);

[[nodiscard]] std::string serialize_linear_iq_cal_state(const LinearIqCalState& st);

[[nodiscard]] Result<LinearIqCalState> parse_linear_iq_cal_state(std::string_view payload_blob);

[[nodiscard]] std::string format_linear_cal_summary(std::uint64_t ver,
                                                    std::string_view backend,
                                                    std::string_view model,
                                                    std::size_t vsa_pts,
                                                    std::size_t vsg_pts,
                                                    std::size_t rx_ceil,
                                                    std::size_t tx_ceil,
                                                    std::string_view fixture_id,
                                                    std::size_t fixture_pts,
                                                    double freq_ppm);

} // namespace astrolabe::hal
