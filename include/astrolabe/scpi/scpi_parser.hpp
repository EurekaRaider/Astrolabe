#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace astrolabe::scpi {

struct ScpiCommand {
    std::vector<std::string> header_nodes; // Normalized uppercase nodes, e.g. {"VSA", "FREQ"}
    bool is_query{false};
    std::vector<std::string> args;
};

class ScpiParser {
public:
    // Split a SCPI command line on ';' (respecting quoted strings) and parse each command.
    [[nodiscard]] static std::vector<ScpiCommand> parse_line(std::string_view line);

    // SCPI-1999 short/long mnemonic matcher:
    // pattern uses UPPERCASE for required short form and lowercase for optional suffix,
    // e.g. match_mnemonic("FREQ", "FREQuency") == true, match_mnemonic("FREQUENCY", "FREQuency") == true.
    [[nodiscard]] static bool match_mnemonic(std::string_view token, std::string_view pattern);

    // Format IEEE 488.2 Definite-Length Arbitrary Block Data: #<digits><len><bytes>
    [[nodiscard]] static std::string format_binary_block(std::span<const std::byte> data);
};

} // namespace astrolabe::scpi
