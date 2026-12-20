#pragma once

#include <astrolabe/core/types.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/standards/3gpp/modulation_llr.hpp>
#include <astrolabe/standards/3gpp/ofdm_grid.hpp>
#include <astrolabe/standards/3gpp/phy_common.hpp>
#include <astrolabe/standards/3gpp/rf_spectrum_time.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace astrolabe::standards::lte {

enum class LteDuplex : std::uint8_t { Fdd, Tdd };
enum class LteLinkDir : std::uint8_t { Uplink, Downlink };
enum class LteUlChannel : std::uint8_t { Pusch, Pucch, Prach, Srs };
enum class LtePowerClass : std::uint8_t { Pc3_23dBm, Pc2_26dBm };
enum class LtePucchFormat : std::uint8_t { F1, F1A, F1B, F2, F2A, F2B, F3, F4, F5 };

[[nodiscard]] std::string_view lte_pucch_format_name(LtePucchFormat fmt) noexcept;
[[nodiscard]] Result<LtePucchFormat> parse_lte_pucch_format(std::string_view raw);

struct LteBwSpec {
    double bw_mhz{20.0};
    std::size_t n_rb{100};
    std::size_t default_n_fft{2048};

    [[nodiscard]] constexpr double bw_hz() const noexcept { return bw_mhz * 1e6; }
    [[nodiscard]] constexpr double occupied_bw_hz() const noexcept {
        return static_cast<double>(n_rb) * 180e3;
    }
};

struct LteResolvedConfig {
    LteDuplex duplex{LteDuplex::Fdd};
    LteLinkDir dir{LteLinkDir::Uplink};
    LteUlChannel ul_ch{LteUlChannel::Pusch};
    LtePowerClass power_class{LtePowerClass::Pc3_23dBm};
    LteBwSpec bw{};
    std::size_t rb_start{0};
    std::size_t rb_num{100};
    threegpp::ModScheme mod{threegpp::ModScheme::Qam64};
    int mcs{16};
    std::size_t tbs_bits{1024};
    std::uint16_t cell_id{0};
    std::uint16_t rnti{0x003Du};
    std::size_t subframe_idx{2};
    // TS 36.211 §5.6 mandatory +7.5 kHz UL half-subcarrier shift (default true on UL).
    bool half_sc_shift{true};

    // PUCCH Format 1 / 1a / 1b / 2 / 2a / 2b / 3 / 4 / 5 parameters
    LtePucchFormat pucch_fmt{LtePucchFormat::F1A};
    std::string pucch_format{"1A"};
    std::size_t pucch_occ_idx{0};
    std::size_t uci_bits{4};
    std::uint32_t uci_payload{0b1010u};
    std::optional<std::uint32_t> expected_uci_payload;
    bool pusch_mux_uci{false};

    // PRACH Format 0..4 parameters
    int prach_format{0};
    std::size_t prach_root_seq_idx{22};
    std::size_t prach_preamble_idx{3};
    std::size_t prach_ncs{13};
    std::size_t prach_rb_offset{2};

    // SRS parameters
    std::size_t srs_comb{0};

    // Downlink RMC / E-TM parameters
    std::string dl_profile{"RMC"};
    std::size_t num_subframes{1};
    double idle_us{0.0};

    // Optional pass/fail limit overrides
    std::optional<double> evm_limit_pct;
    std::optional<double> aclr_limit_dbc;
    std::optional<double> freq_err_limit_ppm;
    bool skip_single_cc_oob{false};
};

[[nodiscard]] Result<LteBwSpec> lookup_lte_bw(double bw_mhz);
[[nodiscard]] Result<LteResolvedConfig> resolve_lte_config(const ParameterMap& params,
                                                           std::string_view cc_prefix = "");
[[nodiscard]] threegpp::SlotGridSpec make_lte_slot_grid(const LteBwSpec& bw,
                                                        bool is_downlink,
                                                        bool half_sc_shift,
                                                        double capture_fs_hz = 0.0) noexcept;

[[nodiscard]] double lte_normative_evm_limit_pct(threegpp::ModScheme mod) noexcept;
[[nodiscard]] double lte_normative_aclr_limit_dbc(LtePowerClass power_class) noexcept;
[[nodiscard]] bool check_lte_aclr_pass(const threegpp::AclrResult& aclr,
                                       double bw_mhz,
                                       double eutra_limit_dbc) noexcept;
[[nodiscard]] bool check_lte_freq_error_pass(const LteResolvedConfig& cfg,
                                             double center_freq_hz,
                                             double freq_error_hz) noexcept;
[[nodiscard]] double compute_small_uci_rm_corr_ratio(std::span<const float> coded_llrs,
                                                     std::span<const std::uint8_t> decoded_bits);
[[nodiscard]] std::vector<std::uint8_t> build_lte_uci_info_bits(std::size_t n_bits,
                                                                std::uint32_t payload);
[[nodiscard]] MeasurementResult make_lte_base_result(std::string standard,
                                                     bool pass,
                                                     const CalibratedBurstMeta& meta,
                                                     SpectrumTrace&& spec_tr);
void finalize_lte_unit_rms_waveform(IdealBasebandWaveform& wf,
                                    std::size_t active_offset_samples,
                                    double idle_us);
[[nodiscard]] std::vector<threegpp::SemLimitSegment> build_lte_sem_segments(double bw_mhz);
[[nodiscard]] threegpp::AclrSpec build_lte_aclr_spec(const LteBwSpec& bw) noexcept;

// Tail-biting convolutional codec (K=7, G=[133, 171, 165]_8) + 32-col sub-block rate matching.
[[nodiscard]] Result<std::vector<std::uint8_t>> lte_tbcc_encode_ratematch(
    std::span<const std::uint8_t> info_bits,
    std::size_t out_coded_bits);
[[nodiscard]] Result<std::vector<std::uint8_t>> lte_tbcc_deratematch_decode(
    std::span<const float> coded_llrs,
    std::size_t num_info_bits);

// Parallel concatenated Turbo codec + QPP interleaver + CRC24A + circular-buffer rate matching.
struct LteTurboDecodeOutput {
    std::vector<std::uint8_t> payload_bits;
    bool crc_pass{false};
};

[[nodiscard]] Result<std::vector<std::uint8_t>> lte_turbo_encode_tb(
    std::span<const std::uint8_t> payload_bits,
    std::size_t out_coded_bits,
    std::size_t rv_idx = 0);
[[nodiscard]] Result<LteTurboDecodeOutput> lte_turbo_decode_tb(
    std::span<const float> coded_llrs,
    std::size_t payload_bits_len,
    std::size_t rv_idx = 0,
    std::size_t max_iters = 6);

// Multi-codeblock TS 36.212 §5.1.2 segmented Turbo codec (outer CRC-24A + per-CB CRC-24B when B > 6144).
[[nodiscard]] Result<std::vector<std::uint8_t>> lte_turbo_encode_segmented_tb(
    std::span<const std::uint8_t> payload_bits,
    std::size_t out_coded_bits,
    std::size_t rv_idx = 0,
    std::size_t qm = 1);
[[nodiscard]] Result<LteTurboDecodeOutput> lte_turbo_decode_segmented_tb(
    std::span<const float> coded_llrs,
    std::size_t payload_bits_len,
    std::size_t rv_idx = 0,
    std::size_t max_iters = 6,
    std::size_t qm = 1);

// Channel-specific UL TX/RX & DL TX entry points (table-dispatched in lte_module.cpp).
[[nodiscard]] Result<IdealBasebandWaveform> generate_lte_pusch(const LteResolvedConfig& cfg,
                                                               dsp::IFftBackend& fft);
[[nodiscard]] Result<MeasurementResult> analyze_lte_pusch(std::span<const ComplexF> iq,
                                                          const CalibratedBurstMeta& meta,
                                                          const LteResolvedConfig& cfg,
                                                          dsp::IFftBackend& fft);
[[nodiscard]] Result<MeasurementResult> analyze_lte_pusch_native(std::span<const ComplexF> iq,
                                                                 const CalibratedBurstMeta& meta,
                                                                 const LteResolvedConfig& cfg,
                                                                 dsp::IFftBackend& fft,
                                                                 std::span<const ComplexF> native_iq,
                                                                 double native_fs_hz);

[[nodiscard]] Result<IdealBasebandWaveform> generate_lte_pucch(const LteResolvedConfig& cfg,
                                                               dsp::IFftBackend& fft);
[[nodiscard]] Result<MeasurementResult> analyze_lte_pucch(std::span<const ComplexF> iq,
                                                          const CalibratedBurstMeta& meta,
                                                          const LteResolvedConfig& cfg,
                                                          dsp::IFftBackend& fft);

[[nodiscard]] Result<IdealBasebandWaveform> generate_lte_prach(const LteResolvedConfig& cfg,
                                                               dsp::IFftBackend& fft);
[[nodiscard]] Result<MeasurementResult> analyze_lte_prach(std::span<const ComplexF> iq,
                                                          const CalibratedBurstMeta& meta,
                                                          const LteResolvedConfig& cfg,
                                                          dsp::IFftBackend& fft);

[[nodiscard]] Result<IdealBasebandWaveform> generate_lte_srs(const LteResolvedConfig& cfg,
                                                             dsp::IFftBackend& fft);
[[nodiscard]] Result<MeasurementResult> analyze_lte_srs(std::span<const ComplexF> iq,
                                                        const CalibratedBurstMeta& meta,
                                                        const LteResolvedConfig& cfg,
                                                        dsp::IFftBackend& fft);

[[nodiscard]] Result<IdealBasebandWaveform> generate_lte_downlink(const LteResolvedConfig& cfg,
                                                                  dsp::IFftBackend& fft);

} // namespace astrolabe::standards::lte
