#pragma once

#include <astrolabe/core/types.hpp>
#include <astrolabe/hal/rf_device.hpp>

#include <cstddef>
#include <optional>
#include <vector>

namespace astrolabe::hal {

// Unified 100 kHz frequency-column grouping tolerance across 2D calibration point upserts,
// column indexing, saturation knee detection, and per-band linear gain ceilings.
inline constexpr double kFreqColTolHz = 1.0e5;

void upsert_channel_iq_dc(std::vector<ChannelIqDc>& vec, const ChannelIqDc& entry);

[[nodiscard]] ChannelIqDc lookup_channel_iq_dc(const std::vector<ChannelIqDc>& vec,
                                               ComplexF fallback_dc,
                                               double fallback_gain,
                                               double fallback_phase,
                                               std::size_t channel,
                                               double freq_hz = 0.0) noexcept;

void upsert_cal_point_2d(std::vector<CalPoint2D>& table, const CalPoint2D& pt);
void sort_cal_points_2d(std::vector<CalPoint2D>& vec);

void upsert_gain_ceiling(std::vector<CalGainCeiling>& vec, const CalGainCeiling& c);
void clear_stale_lower_gain_ceiling(std::vector<CalGainCeiling>& vec,
                                    std::size_t channel,
                                    double freq_hz,
                                    double verified_linear_gain_db);

// Pre-indexed per-channel frequency-column 2D calibration table built once during
// compile_snapshot(). Guarantees ZERO heap allocations and O(log N) binary search on hot paths.
struct IndexedCalTable2D {
    struct FreqColumn {
        double freq_hz{0.0};
        std::vector<CalPoint2D> pts; // Sorted & deduplicated by gain_db ascending
    };
    struct ChannelData {
        std::size_t channel{0};
        std::vector<FreqColumn> cols; // Sorted by freq_hz ascending
    };

    std::vector<ChannelData> channels;

    [[nodiscard]] static std::vector<FreqColumn> build_columns(std::vector<CalPoint2D> pts);
    [[nodiscard]] static IndexedCalTable2D build(const std::vector<CalPoint2D>& table);

    [[nodiscard]] bool empty() const noexcept { return channels.empty(); }

    [[nodiscard]] static double interp_gain_in_col(const std::vector<CalPoint2D>& pts,
                                                   double g_db) noexcept;
    [[nodiscard]] const std::vector<FreqColumn>* select_columns(std::size_t channel) const noexcept;
    [[nodiscard]] double interpolate(double freq_hz,
                                     double gain_db,
                                     std::size_t channel) const noexcept;
    [[nodiscard]] double resolve_tx_gain_offset(double freq_hz,
                                                double base_gain_db,
                                                double min_gain_db,
                                                double max_gain_db,
                                                std::size_t channel) const noexcept;
};

struct IndexedGainCeilingTable {
    struct Entry {
        double freq_hz{0.0};
        // nullopt marks a calibrated frequency band with no saturation ceiling so distant
        // saturated bands do not extrapolate across an unsaturated calibrated band.
        std::optional<double> max_linear_gain_db;
    };
    struct ChannelCeilings {
        std::size_t channel{0};
        std::vector<Entry> pts; // Sorted by freq_hz ascending
    };

    std::vector<ChannelCeilings> channels;

    [[nodiscard]] static IndexedGainCeilingTable build(
        const std::vector<CalGainCeiling>& vec,
        const IndexedCalTable2D* cal_index = nullptr);
    [[nodiscard]] const std::vector<Entry>* select_points(std::size_t channel) const noexcept;
    [[nodiscard]] std::optional<double> lookup(double freq_hz, std::size_t channel) const noexcept;
};

[[nodiscard]] std::optional<double> lookup_linear_max_gain_db(
    const std::vector<CalGainCeiling>& vec,
    double freq_hz,
    std::size_t channel);

[[nodiscard]] double interpolate_cal_table_2d(const std::vector<CalPoint2D>& table,
                                              double freq_hz,
                                              double gain_db,
                                              std::size_t channel);

[[nodiscard]] double resolve_calibrated_tx_gain_offset_db(const std::vector<CalPoint2D>& table,
                                                          double freq_hz,
                                                          double base_gain_db,
                                                          double min_gain_db,
                                                          double max_gain_db,
                                                          std::size_t channel);

void compute_iq_compensation_matrix(double iq_phase_rad,
                                    double iq_gain,
                                    float& out_m10,
                                    float& out_m11) noexcept;

[[nodiscard]] const CalPoint2D* find_nearest_lower_gain_point(const std::vector<CalPoint2D>& table,
                                                              std::size_t channel,
                                                              double freq_hz,
                                                              double upper_gain_db) noexcept;

[[nodiscard]] std::optional<double> lock_ceiling_from_lower_points(
    const std::vector<CalPoint2D>& table,
    std::vector<CalGainCeiling>& ceilings,
    std::size_t channel,
    double freq_hz,
    double saturated_gain_db);

[[nodiscard]] bool is_gain_step_compressed(double dg_db, double doff_db) noexcept;

[[nodiscard]] CalRecordStatus check_and_upsert_cal_gain_point(std::vector<CalPoint2D>& table,
                                                              std::vector<CalGainCeiling>& ceilings,
                                                              const CalPoint2D& cand);

} // namespace astrolabe::hal
