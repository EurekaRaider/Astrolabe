#include "uhd_cal_internal.hpp"

#include <string>
#include <utility>

namespace astrolabe::hal::detail {

UhdHardwareCalibrator::UhdHardwareCalibrator(std::string backend)
    : LinearHardwareCalibrator(std::move(backend), "uhd_linear_iq_v1") {}

} // namespace astrolabe::hal::detail
