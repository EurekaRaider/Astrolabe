#pragma once

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/plugin/standard_module.hpp>

#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <string_view>

namespace astrolabe::standards::gprf_detail {

[[nodiscard]] inline Result<std::optional<double>> parse_opt_double(const ParameterMap& params,
                                                                    std::string_view key,
                                                                    std::string_view err_msg) {
    auto it = params.find(std::string(key));
    if (it == params.end()) return std::nullopt;
    auto r = parse_double(it->second);
    if (!r || !std::isfinite(*r)) {
        return make_error(ErrorCode::InvalidArgument, std::string(err_msg));
    }
    return *r;
}

[[nodiscard]] inline Result<std::optional<double>> parse_ranged_double(const ParameterMap& params,
                                                                       std::string_view key,
                                                                       double lo,
                                                                       double hi,
                                                                       std::string_view err_msg) {
    auto v = parse_opt_double(params, key, err_msg);
    if (!v || !*v) return v;
    if (**v < lo || **v > hi) {
        return make_error(ErrorCode::InvalidArgument, std::string(err_msg));
    }
    return v;
}

[[nodiscard]] inline Result<bool> assign_opt_double(const ParameterMap& params,
                                                    std::string_view key,
                                                    double& dst,
                                                    std::string_view err_msg) {
    auto v = parse_opt_double(params, key, err_msg);
    if (!v) return std::unexpected(v.error());
    if (!*v) return false;
    dst = **v;
    return true;
}

[[nodiscard]] std::unique_ptr<IDemodulator> create_gprf_demodulator();
[[nodiscard]] std::unique_ptr<IWaveformGenerator> create_gprf_waveform_generator();

} // namespace astrolabe::standards::gprf_detail
