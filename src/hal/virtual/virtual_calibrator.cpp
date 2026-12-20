#include <astrolabe/hal/virtual/virtual_rf_device.hpp>

#include <string>
#include <utility>

namespace astrolabe::hal {

VirtualHardwareCalibrator::VirtualHardwareCalibrator(std::string backend_type)
    : LinearHardwareCalibrator(std::move(backend_type), "virtual_linear_iq_v1") {}

} // namespace astrolabe::hal
