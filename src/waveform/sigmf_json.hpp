#pragma once

#include <map>
#include <string>
#include <string_view>

namespace astrolabe::waveform::detail {

struct SigMfGlobalFields {
    std::map<std::string, std::string> strings;
    std::map<std::string, double> numbers;
};

[[nodiscard]] std::string json_escape(const std::string& s);
[[nodiscard]] bool parse_sigmf_global_json(std::string_view src, SigMfGlobalFields& out);

} // namespace astrolabe::waveform::detail
