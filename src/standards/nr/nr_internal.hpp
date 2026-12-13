#pragma once

#include <astrolabe/core/types.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/standards/3gpp/crc_and_rm.hpp>
#include <astrolabe/standards/3gpp/modulation_llr.hpp>
#include <astrolabe/standards/3gpp/ofdm_grid.hpp>
#include <astrolabe/standards/3gpp/rf_spectrum_time.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace astrolabe::standards::nr {

enum class NrDuplex : std::uint8_t { Fdd, Tdd };
enum class NrLinkDir : std::uint8_t { Uplink, Downlink };
enum class NrUlChannel : std::uint8_t { Pusch, Pucch, Prach, Srs };
enum class NrPowerClass : std::uint8_t { Pc3_23dBm, Pc2_26dBm };

struct NrFr1GridEntry {
    int bw_mhz{20};
    int scs_khz{30};
    std::size_t mu{1};
    std::size_t max_rb{51};
    std::size_t default_n_fft{1024};

    [[nodiscard]] constexpr double bw_hz() const noexcept {
        return static_cast<double>(bw_mhz) * 1e6;
    }
    [[nodiscard]] constexpr double scs_hz() const noexcept {
        return static_cast<double>(scs_khz) * 1e3;
    }
    [[nodiscard]] constexpr double occupied_bw_hz() const noexcept {
        return static_cast<double>(max_rb * 12) * scs_hz();
    }
};

struct NrResolvedConfig {
    NrDuplex duplex{NrDuplex::Tdd};
    NrLinkDir dir{NrLinkDir::Uplink};
    NrUlChannel ul_ch{NrUlChannel::Pusch};
    NrPowerClass power_class{NrPowerClass::Pc3_23dBm};
    NrFr1GridEntry grid{};
    std::size_t rb_start{0};
    std::size_t rb_num{51};
    threegpp::ModScheme mod{threegpp::ModScheme::Qam64};
    int mcs{17};
    std::size_t tbs_bits{1536};
    bool transform_precoding{false}; // false = CP-OFDM, true = DFT-s-OFDM
    char dmrs_mapping_type{'A'};     // 'A' (l0=2) or 'B' (front-loaded l0=0)
    bool dual_dmrs{true};
    std::uint16_t cell_id{0};
    std::uint16_t rnti{0x4601u};
    std::size_t slot_idx{0};
    bool pusch_mux_uci{false};

    // PUCCH Format 0 / 1 / 2 / 3 / 4
    static constexpr std::uint32_t kDefaultUciPayload = 0x5A3Cu;
    int pucch_format{2};
    std::size_t uci_bits{16};
    std::optional<std::uint32_t> expected_uci_payload;
    std::size_t pucch_occ_len{2}; // TS 38.211 §6.3.2.6.3 Format 4 OCC length (2 or 4)
    std::size_t pucch_occ_idx{0}; // Format 4 OCC index [0, pucch_occ_len)

    // PRACH Long (0,1,2,3) & Short (A1,A2,A3,B1,B4,C0,C2)
    std::string prach_format{"A1"};
    std::size_t prach_root_seq_idx{1};
    std::size_t prach_preamble_idx{23};
    std::size_t prach_ncs{2};
    std::size_t prach_rb_offset{2};

    // SRS (Comb-2 or Comb-4, 1/2/4 symbols)
    std::size_t srs_ktc{2};      // 2 or 4
    std::size_t srs_comb_off{0};
    std::size_t srs_symbols{1};

    // Downlink RMC / NR-FR1-TM
    std::string dl_profile{"RMC"};
    std::size_t num_slots{1};
    double idle_us{0.0};

    // Optional limit overrides
    std::optional<double> evm_limit_pct;
    std::optional<double> aclr_limit_dbc;
    std::optional<double> freq_err_limit_ppm;
    bool skip_single_cc_oob{false};
};

[[nodiscard]] Result<NrFr1GridEntry> lookup_nr_fr1_grid(int bw_mhz, int scs_khz);
[[nodiscard]] Result<NrResolvedConfig> resolve_nr_config(const ParameterMap& params,
                                                         std::string_view cc_prefix = "");
[[nodiscard]] threegpp::SlotGridSpec make_nr_slot_grid(const NrFr1GridEntry& g,
                                                       double capture_fs_hz = 0.0) noexcept;

[[nodiscard]] double nr_normative_evm_limit_pct(threegpp::ModScheme mod) noexcept;
[[nodiscard]] std::vector<threegpp::SemLimitSegment> build_nr_fr1_sem_segments(double bw_mhz);
[[nodiscard]] threegpp::AclrSpec build_nr_aclr_spec(const NrFr1GridEntry& g) noexcept;
[[nodiscard]] std::vector<std::uint8_t> build_nr_uci_bits(const NrResolvedConfig& cfg,
                                                          std::size_t bit_count);
[[nodiscard]] Result<std::vector<std::uint8_t>> encode_nr_uci_block(
    std::span<const std::uint8_t> uci_bits, std::size_t out_coded_bits);
[[nodiscard]] bool decode_nr_uci_block(std::span<const float> coded_llrs,
                                       const NrResolvedConfig& cfg,
                                       std::span<const std::uint8_t> expected_uci,
                                       double evm_pct = 0.0);
void finalize_nr_waveform_unit_rms(IdealBasebandWaveform& wf,
                                   std::size_t active_off,
                                   double idle_us);

// 5G NR Polar codec + CRC-Aided Successive Cancellation List (CA-SCL, L=8) + rate matching.
struct NrPolarDecodeOutput {
    std::vector<std::uint8_t> payload_bits;
    bool crc_pass{false};
};

[[nodiscard]] Result<std::vector<std::uint8_t>> nr_polar_encode_with_crc(
    std::span<const std::uint8_t> payload_bits,
    threegpp::CrcType crc_type,
    std::size_t out_coded_bits,
    std::uint32_t rnti_mask = 0);
[[nodiscard]] Result<NrPolarDecodeOutput> nr_polar_decode_with_crc(
    std::span<const float> coded_llrs,
    std::size_t payload_bits_len,
    threegpp::CrcType crc_type,
    std::uint32_t rnti_mask = 0);

// 5G NR Quasi-Cyclic LDPC (BG1 & BG2) codec + 2*Zc puncturing + layered Min-Sum decoder.
struct NrQcShiftEdge {
    std::uint8_t col;
    std::uint16_t base_shift;
};

struct NrBaseGraphView {
    std::size_t kb;
    std::size_t mb;
    std::size_t nb;
    std::span<const std::span<const NrQcShiftEdge>> rows;
};

[[nodiscard]] const NrBaseGraphView& get_nr_ldpc_bg1() noexcept;
[[nodiscard]] const NrBaseGraphView& get_nr_ldpc_bg2() noexcept;

struct NrLdpcDecodeOutput {
    std::vector<std::uint8_t> payload_bits;
    bool crc_pass{false};
};

[[nodiscard]] Result<std::vector<std::uint8_t>> nr_ldpc_encode_tb(
    std::span<const std::uint8_t> payload_bits,
    std::size_t out_coded_bits,
    double target_code_rate = 0.5,
    std::size_t rv_idx = 0);
[[nodiscard]] Result<NrLdpcDecodeOutput> nr_ldpc_decode_tb(
    std::span<const float> coded_llrs,
    std::size_t payload_bits_len,
    double target_code_rate = 0.5,
    std::size_t rv_idx = 0,
    std::size_t max_iters = 12);

// Channel-specific UL TX/RX & DL TX entry points (table-dispatched in nr_module.cpp).
[[nodiscard]] Result<IdealBasebandWaveform> generate_nr_pusch(const NrResolvedConfig& cfg,
                                                              dsp::IFftBackend& fft);
[[nodiscard]] Result<MeasurementResult> analyze_nr_pusch(std::span<const ComplexF> iq,
                                                         const CalibratedBurstMeta& meta,
                                                         const NrResolvedConfig& cfg,
                                                         dsp::IFftBackend& fft);
[[nodiscard]] Result<MeasurementResult> analyze_nr_pusch_native(std::span<const ComplexF> iq,
                                                                const CalibratedBurstMeta& meta,
                                                                const NrResolvedConfig& cfg,
                                                                dsp::IFftBackend& fft,
                                                                std::span<const ComplexF> native_iq,
                                                                double native_fs_hz);

[[nodiscard]] Result<IdealBasebandWaveform> generate_nr_pucch(const NrResolvedConfig& cfg,
                                                              dsp::IFftBackend& fft);
[[nodiscard]] Result<MeasurementResult> analyze_nr_pucch(std::span<const ComplexF> iq,
                                                         const CalibratedBurstMeta& meta,
                                                         const NrResolvedConfig& cfg,
                                                         dsp::IFftBackend& fft);

[[nodiscard]] Result<IdealBasebandWaveform> generate_nr_prach(const NrResolvedConfig& cfg,
                                                              dsp::IFftBackend& fft);
[[nodiscard]] Result<MeasurementResult> analyze_nr_prach(std::span<const ComplexF> iq,
                                                         const CalibratedBurstMeta& meta,
                                                         const NrResolvedConfig& cfg,
                                                         dsp::IFftBackend& fft);

[[nodiscard]] Result<IdealBasebandWaveform> generate_nr_srs(const NrResolvedConfig& cfg,
                                                            dsp::IFftBackend& fft);
[[nodiscard]] Result<MeasurementResult> analyze_nr_srs(std::span<const ComplexF> iq,
                                                       const CalibratedBurstMeta& meta,
                                                       const NrResolvedConfig& cfg,
                                                       dsp::IFftBackend& fft);

[[nodiscard]] Result<IdealBasebandWaveform> generate_nr_downlink(const NrResolvedConfig& cfg,
                                                                 dsp::IFftBackend& fft);

} // namespace astrolabe::standards::nr
