#pragma once

#include <astrolabe/core/types.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace astrolabe::standards::wifi {

enum class WifiStandard {
    Auto,
    Dot11b,
    Dot11ag,
    Dot11n,
    Dot11ac,
    Dot11ax,
    Dot11be,
};

enum class WifiBandwidth : int {
    Bw20 = 20,
    Bw40 = 40,
    Bw80 = 80,
    Bw160 = 160,
    Bw320 = 320,
};

enum class WifiModulation {
    Bpsk = 1,
    Qpsk = 2,
    Qam16 = 4,
    Qam64 = 6,
    Qam256 = 8,
    Qam1024 = 10,
    Qam4096 = 12,
};

enum class WifiCodeRate {
    R1_2,
    R2_3,
    R3_4,
    R5_6,
};

enum class WifiCoding {
    Bcc,
    Ldpc,
};

struct McsSpec {
    WifiModulation mod{WifiModulation::Bpsk};
    WifiCodeRate rate{WifiCodeRate::R1_2};
    std::size_t bits_per_sc{1};
};

struct OfdmLayout {
    std::size_t n_fft{64};
    std::size_t n_cp_long{16};             // 0.8 us (legacy) or 3.2 us (HE/EHT)
    std::size_t n_cp_short{8};             // 0.4 us (legacy) or 0.8 us (HE/EHT)
    std::size_t n_cp_medium{16};           // 1.6 us (HE/EHT)
    double subcarrier_spacing_hz{312.5e3}; // 312.5 kHz (11a/g/n/ac), 78.125 kHz (11ax/11be)
    double nominal_fs_hz{20e6};
    std::vector<int> data_indices;
    std::vector<int> pilot_indices;
    std::vector<int> active_indices; // sorted union of data + pilot
};

struct SpectralMaskEval {
    bool pass{false};
    double worst_margin_db{-999.0}; // positive = below mask (good), negative = violation
    double worst_offset_hz{0.0};
    double reference_peak_dbm{-200.0};
};

[[nodiscard]] Result<WifiStandard> parse_wifi_standard(std::string_view text);
[[nodiscard]] std::string wifi_standard_to_string(WifiStandard std);
[[nodiscard]] Result<WifiBandwidth> parse_wifi_bandwidth(int bw_mhz);
[[nodiscard]] Result<McsSpec> lookup_ofdm_mcs(WifiStandard std, int mcs);
[[nodiscard]] Result<OfdmLayout> get_ofdm_layout(WifiStandard std,
                                                 WifiBandwidth bw,
                                                 int ru_tones = 0,
                                                 int ru_index = 0);

// IEEE 802.11n/ac orthogonal P-matrix entry P[stream_idx][ltf_idx] (+/-1)
[[nodiscard]] float ieee_p_matrix(std::size_t stream_idx, std::size_t ltf_idx) noexcept;

// IEEE 802.11 Cyclic Shift Diversity (CSD) delay in nanoseconds for MIMO streams:
//   - ieee_legacy_csd_ns: Legacy / pre-xSTF fields (Table 19-10: 0/-200/-100/-50/-150 ns)
//   - ieee_csd_ns:        HT/VHT/HE/EHT modulated fields (Table 19-11: 0/-400/-200/-600 ns)
[[nodiscard]] double ieee_legacy_csd_ns(std::size_t n_tx, std::size_t tx_idx) noexcept;
[[nodiscard]] double ieee_csd_ns(std::size_t n_sts, std::size_t stream_idx) noexcept;

// Evaluate IEEE 802.11 Spectral Emission Mask on any single-shot or stitched SpectrumTrace.
[[nodiscard]] SpectralMaskEval evaluate_wifi_spectral_mask(const SpectrumTrace& trace,
                                                           double center_freq_hz,
                                                           WifiStandard std,
                                                           WifiBandwidth bw);

[[nodiscard]] std::vector<SpectrumMaskSegment> build_wifi_spectral_mask_overlay(
    double center_freq_hz,
    double ref_peak_dbm,
    WifiStandard std,
    WifiBandwidth bw);

} // namespace astrolabe::standards::wifi
