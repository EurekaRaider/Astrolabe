#pragma once

#include <astrolabe/waveform/sigmf.hpp>

#include <cstddef>
#include <map>
#include <optional>
#include <string>
#include <string_view>

namespace astrolabe::waveform::detail {

struct SigMfGlobalFields {
    std::map<std::string, std::string> strings;
    std::map<std::string, double> numbers;

    [[nodiscard]] std::optional<std::string> find_str(const std::string& key) const {
        const auto it = strings.find(key);
        return (it != strings.end()) ? std::optional<std::string>(it->second) : std::nullopt;
    }

    [[nodiscard]] std::optional<double> find_num(const std::string& key) const noexcept {
        const auto it = numbers.find(key);
        return (it != numbers.end()) ? std::optional<double>(it->second) : std::nullopt;
    }
};

[[nodiscard]] std::string json_escape(const std::string& s);
[[nodiscard]] bool parse_sigmf_global_json(std::string_view src, SigMfGlobalFields& out);
[[nodiscard]] std::string format_sigmf_meta_json(const IdealBasebandWaveform& waveform,
                                                 SampleEncoding encoding,
                                                 std::size_t pkt_samples,
                                                 double ci16_scale);

} // namespace astrolabe::waveform::detail
