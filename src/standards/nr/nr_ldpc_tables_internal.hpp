#pragma once

#include <array>
#include <cstdint>

namespace astrolabe::standards::nr::ldpc_tables {

struct NrQcTableEdge {
    std::uint8_t col;
    std::array<std::uint16_t, 8> shifts;
};

} // namespace astrolabe::standards::nr::ldpc_tables
