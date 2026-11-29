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
    bool has_leading_colon{false};
    std::vector<std::string> args;
};

class ScpiParser {
public:
    // Split a SCPI command line on ';' (respecting quoted strings) and parse each command.
    [[nodiscard]] static std::vector<ScpiCommand> parse_line(std::string_view line);

    // Canonicalize a sequence of parsed compound commands against SCPI-1999 §6.2.4 tree traversal
    // rules so relative headers (without a leading ':' and not '*' common commands) inherit the
    // parent header prefix of the preceding command, eliminating any parser differential.
    [[nodiscard]] static std::vector<ScpiCommand> resolve_compound_commands(
        const std::vector<ScpiCommand>& raw_cmds);

    // SCPI-1999 short/long mnemonic matcher:
    // pattern uses UPPERCASE for required short form and lowercase for optional suffix,
    // e.g. match_mnemonic("FREQ", "FREQuency") == true, match_mnemonic("FREQUENCY", "FREQuency") == true.
    [[nodiscard]] static bool match_mnemonic(std::string_view token, std::string_view pattern);

    // Format IEEE 488.2 Definite-Length Arbitrary Block Data: #<digits><len><bytes>
    [[nodiscard]] static std::string format_binary_block(std::span<const std::byte> data);
};

} // namespace astrolabe::scpi
