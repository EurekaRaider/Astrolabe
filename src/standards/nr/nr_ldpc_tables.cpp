#include "nr_internal.hpp"

#include "nr_ldpc_bg1_data.hpp"
#include "nr_ldpc_bg2_data.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <span>

namespace astrolabe::standards::nr {

namespace {

template <std::size_t Kb, std::size_t Mb, std::size_t Nb, std::size_t NumEdges>
struct NrLdpcViewBank {
    std::array<std::array<NrQcShiftEdge, NumEdges>, 8> edges{};
    std::array<std::array<std::span<const NrQcShiftEdge>, Mb>, 8> row_spans{};
    std::array<NrBaseGraphView, 8> views{};

    explicit NrLdpcViewBank(const std::array<ldpc_tables::NrQcTableEdge, NumEdges>& src_edges,
                            const std::array<std::uint16_t, Mb + 1>& row_offsets) noexcept {
        for (std::size_t ils = 0; ils < 8; ++ils) {
            for (std::size_t e = 0; e < NumEdges; ++e) {
                edges[ils][e] = NrQcShiftEdge{src_edges[e].col, src_edges[e].shifts[ils]};
            }
            for (std::size_t r = 0; r < Mb; ++r) {
                const std::size_t beg = row_offsets[r];
                const std::size_t len = row_offsets[r + 1] - beg;
                row_spans[ils][r] = std::span<const NrQcShiftEdge>(edges[ils].data() + beg, len);
            }
            views[ils] = NrBaseGraphView{Kb, Mb, Nb, row_spans[ils]};
        }
    }
};

} // namespace

// 3GPP TS 38.212 Table 5.3.2-1: Z_c = a * 2^j with odd part in {1, 3, 5, 7, 9, 11, 13, 15}
// maps bijectively to lifting set index i_LS = (odd_part - 1) / 2 in 0..7.
std::size_t lookup_nr_ldpc_ils(std::size_t zc) noexcept {
    if (zc == 0) return 0;
    const std::size_t odd_part = zc >> static_cast<std::size_t>(std::countr_zero(zc));
    return std::min<std::size_t>((odd_part - 1u) >> 1u, 7u);
}

const NrBaseGraphView& get_nr_ldpc_bg1(std::size_t i_ls) noexcept {
    static const NrLdpcViewBank<ldpc_tables::kBg1Kb, ldpc_tables::kBg1Mb, ldpc_tables::kBg1Nb,
                                ldpc_tables::kBg1Edges.size()>
        kBank(ldpc_tables::kBg1Edges, ldpc_tables::kBg1RowOffsets);
    return kBank.views[std::min<std::size_t>(i_ls, 7u)];
}

const NrBaseGraphView& get_nr_ldpc_bg2(std::size_t i_ls) noexcept {
    static const NrLdpcViewBank<ldpc_tables::kBg2Kb, ldpc_tables::kBg2Mb, ldpc_tables::kBg2Nb,
                                ldpc_tables::kBg2Edges.size()>
        kBank(ldpc_tables::kBg2Edges, ldpc_tables::kBg2RowOffsets);
    return kBank.views[std::min<std::size_t>(i_ls, 7u)];
}

} // namespace astrolabe::standards::nr
