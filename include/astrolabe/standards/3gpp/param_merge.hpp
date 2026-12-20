#pragma once

#include <astrolabe/core/types.hpp>

#include <string_view>

namespace astrolabe::standards::threegpp {

// Merge a single 3GPP/CA-aware standard parameter key/value (case-insensitive key normalized to
// lowercase) while keeping 1CC unprefixed keys and `cc0.*` / `cc1.*` carrier-prefixed keys
// mutually consistent across `1CC <-> 2CC`, test-model preset, and UL channel transitions.
void merge_3gpp_param_entry(ParameterMap& params,
                            std::string_view key,
                            std::string_view value);

// Merge a batch ParameterMap applying `ca` and `preset` transitions before per-field overrides.
void merge_3gpp_param_map(ParameterMap& dst, const ParameterMap& incoming);

} // namespace astrolabe::standards::threegpp
