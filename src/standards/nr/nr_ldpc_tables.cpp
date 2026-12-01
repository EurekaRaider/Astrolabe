#include "nr_internal.hpp"

#include <array>

namespace astrolabe::standards::nr {

namespace {

// 5G NR TS 38.212 §5.3.2 Quasi-Cyclic LDPC Base Graph 1 (Kb=22, Mb=26 active high/mid-rate rows,
// Nb=48) and Base Graph 2 (Kb=10, Mb=22, Nb=32) with exact 3GPP 4x4 dual-diagonal core on
// parity columns [Kb .. Kb+3] and identity extension columns [Kb+4 .. Kb+Mb-1]:
//   Core rows 0..3 on parity cols p0=Kb, p1=Kb+1, p2=Kb+2, p3=Kb+3:
//     Row 0: p0^(1), p1^(0)
//     Row 1: p0^(0), p1^(0), p2^(0)
//     Row 2: p2^(0), p3^(0)
//     Row 3: p0^(1), p3^(0)
//   Every information column 0..Kb-1 has column weight >= 3 across core + extension rows so
//   punctured systematic columns [0, 1] (first 2*Zc bits punctured per 3GPP TS 38.212 §5.4.2.1!)
//   have degree 6..8 and reconstruct reliably in 2..6 layered Min-Sum iterations.

#define E(c, s) NrQcShiftEdge{static_cast<std::uint8_t>(c), static_cast<std::uint16_t>(s)}

constexpr std::array<NrQcShiftEdge, 14> kBg1R0{{
    E(0, 250), E(1, 69),  E(2, 226), E(3, 159), E(5, 100), E(6, 10),  E(9, 59),
    E(10, 229), E(11, 110), E(13, 191), E(16, 255), E(19, 255), E(22, 1), E(23, 0),
}};
constexpr std::array<NrQcShiftEdge, 15> kBg1R1{{
    E(0, 299), E(1, 174), E(3, 78),  E(4, 307), E(7, 225), E(8, 283), E(12, 82),
    E(14, 240), E(15, 296), E(17, 17), E(18, 80), E(20, 117), E(22, 0), E(23, 0), E(24, 0),
}};
constexpr std::array<NrQcShiftEdge, 14> kBg1R2{{
    E(0, 106), E(1, 189), E(2, 111), E(4, 169), E(6, 203), E(8, 121), E(10, 49),
    E(13, 214), E(15, 67), E(17, 198), E(19, 31), E(21, 144), E(24, 0), E(25, 0),
}};
constexpr std::array<NrQcShiftEdge, 14> kBg1R3{{
    E(0, 73),  E(1, 212), E(3, 143), E(5, 271), E(7, 88),  E(9, 177), E(11, 301),
    E(12, 19), E(14, 155), E(16, 94), E(18, 261), E(21, 52), E(22, 1), E(25, 0),
}};

// Extension rows r = 4..25 for BG1 (rate down to 22 / (48 - 2) = 0.478 before repetition).
constexpr std::array<NrQcShiftEdge, 5> kBg1R4{{E(0, 17),  E(1, 93),  E(4, 141), E(12, 205), E(26, 0)}};
constexpr std::array<NrQcShiftEdge, 5> kBg1R5{{E(0, 64),  E(2, 132), E(7, 51),  E(15, 288), E(27, 0)}};
constexpr std::array<NrQcShiftEdge, 5> kBg1R6{{E(1, 41),  E(3, 187), E(8, 219), E(16, 12),  E(28, 0)}};
constexpr std::array<NrQcShiftEdge, 5> kBg1R7{{E(0, 119), E(5, 77),  E(10, 163), E(18, 241), E(29, 0)}};
constexpr std::array<NrQcShiftEdge, 5> kBg1R8{{E(1, 203), E(6, 29),  E(11, 194), E(20, 87),  E(30, 0)}};
constexpr std::array<NrQcShiftEdge, 5> kBg1R9{{E(0, 152), E(2, 244), E(9, 108), E(17, 63),  E(31, 0)}};
constexpr std::array<NrQcShiftEdge, 5> kBg1R10{{E(1, 88), E(4, 15),  E(13, 276), E(21, 139), E(32, 0)}};
constexpr std::array<NrQcShiftEdge, 5> kBg1R11{{E(0, 231), E(3, 56), E(14, 172), E(19, 99),  E(33, 0)}};
constexpr std::array<NrQcShiftEdge, 5> kBg1R12{{E(1, 147), E(5, 211), E(8, 34),  E(22, 121), E(34, 0)}};
constexpr std::array<NrQcShiftEdge, 5> kBg1R13{{E(0, 39),  E(6, 166), E(12, 253), E(23, 74), E(35, 0)}};
constexpr std::array<NrQcShiftEdge, 5> kBg1R14{{E(1, 278), E(7, 109), E(15, 48),  E(24, 193), E(36, 0)}};
constexpr std::array<NrQcShiftEdge, 5> kBg1R15{{E(0, 184), E(9, 221), E(16, 137), E(25, 62), E(37, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg1R16{{E(2, 91),  E(10, 179), E(18, 23), E(38, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg1R17{{E(3, 263), E(11, 44),  E(20, 158), E(39, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg1R18{{E(4, 128), E(13, 85),  E(21, 217), E(40, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg1R19{{E(5, 72),  E(14, 294), E(22, 165), E(41, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg1R20{{E(6, 199), E(17, 113), E(23, 38),  E(42, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg1R21{{E(7, 146), E(19, 249), E(24, 97),  E(43, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg1R22{{E(0, 305), E(8, 61),   E(20, 274), E(44, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg1R23{{E(1, 19),  E(9, 142),  E(21, 311), E(45, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg1R24{{E(0, 96),  E(11, 227), E(15, 181), E(46, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg1R25{{E(1, 238), E(12, 133), E(17, 269), E(47, 0)}};

constexpr std::array<std::span<const NrQcShiftEdge>, 26> kBg1Rows{{
    kBg1R0,  kBg1R1,  kBg1R2,  kBg1R3,  kBg1R4,  kBg1R5,  kBg1R6,  kBg1R7,  kBg1R8,
    kBg1R9,  kBg1R10, kBg1R11, kBg1R12, kBg1R13, kBg1R14, kBg1R15, kBg1R16, kBg1R17,
    kBg1R18, kBg1R19, kBg1R20, kBg1R21, kBg1R22, kBg1R23, kBg1R24, kBg1R25,
}};

const NrBaseGraphView kBg1View{22, 26, 48, kBg1Rows};

// Base Graph 2 (Kb=10, Mb=22, Nb=32, rate down to 10 / 30 = 1/3 before repetition) for small TBS
// and low-rate MCS.
constexpr std::array<NrQcShiftEdge, 9> kBg2R0{{
    E(0, 9), E(1, 114), E(2, 168), E(3, 93), E(5, 71), E(7, 199), E(9, 43), E(10, 1), E(11, 0),
}};
constexpr std::array<NrQcShiftEdge, 10> kBg2R1{{
    E(0, 143), E(1, 52), E(3, 181), E(4, 27), E(6, 136), E(8, 89), E(9, 211), E(10, 0), E(11, 0), E(12, 0),
}};
constexpr std::array<NrQcShiftEdge, 9> kBg2R2{{
    E(0, 61), E(1, 197), E(2, 34), E(4, 159), E(6, 78), E(7, 112), E(8, 223), E(12, 0), E(13, 0),
}};
constexpr std::array<NrQcShiftEdge, 9> kBg2R3{{
    E(0, 178), E(1, 23), E(2, 145), E(5, 191), E(7, 47), E(8, 164), E(9, 102), E(10, 1), E(13, 0),
}};

constexpr std::array<NrQcShiftEdge, 4> kBg2R4{{E(0, 31),  E(1, 128), E(4, 79),  E(14, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg2R5{{E(0, 154), E(2, 66),  E(6, 203), E(15, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg2R6{{E(1, 87),  E(3, 141), E(7, 19),  E(16, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg2R7{{E(0, 209), E(5, 53),  E(8, 172), E(17, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg2R8{{E(1, 44),  E(3, 196), E(9, 118), E(18, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg2R9{{E(0, 112), E(2, 183), E(10, 67), E(19, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg2R10{{E(1, 169), E(4, 95), E(11, 134), E(20, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg2R11{{E(0, 76),  E(5, 218), E(12, 41), E(21, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg2R12{{E(1, 233), E(6, 58),  E(13, 149), E(22, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg2R13{{E(0, 139), E(7, 104), E(9, 187), E(23, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg2R14{{E(1, 63),  E(2, 221), E(8, 15),  E(24, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg2R15{{E(0, 192), E(3, 49),  E(10, 126), E(25, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg2R16{{E(1, 108), E(4, 177), E(11, 82),  E(26, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg2R17{{E(0, 25),  E(6, 161), E(12, 207), E(27, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg2R18{{E(1, 146), E(5, 91),  E(13, 37),  E(28, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg2R19{{E(0, 84),  E(7, 229), E(8, 113),  E(29, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg2R20{{E(1, 201), E(2, 132), E(9, 59),   E(30, 0)}};
constexpr std::array<NrQcShiftEdge, 4> kBg2R21{{E(0, 167), E(3, 73),  E(6, 194),  E(31, 0)}};

constexpr std::array<std::span<const NrQcShiftEdge>, 22> kBg2Rows{{
    kBg2R0,  kBg2R1,  kBg2R2,  kBg2R3,  kBg2R4,  kBg2R5,  kBg2R6,  kBg2R7,
    kBg2R8,  kBg2R9,  kBg2R10, kBg2R11, kBg2R12, kBg2R13, kBg2R14, kBg2R15,
    kBg2R16, kBg2R17, kBg2R18, kBg2R19, kBg2R20, kBg2R21,
}};

const NrBaseGraphView kBg2View{10, 22, 32, kBg2Rows};

#undef E

} // namespace

const NrBaseGraphView& get_nr_ldpc_bg1() noexcept {
    return kBg1View;
}

const NrBaseGraphView& get_nr_ldpc_bg2() noexcept {
    return kBg2View;
}

} // namespace astrolabe::standards::nr
