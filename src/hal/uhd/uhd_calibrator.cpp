#include "uhd_cal_internal.hpp"

#include <algorithm>
#include <locale>
#include <sstream>
#include <utility>

namespace astrolabe::hal::detail {

std::string UhdCalibrationSnapshot::summary() const {
    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss << "ver=" << ver << ",backend=" << backend << ",vsa_pts=" << rx_table.size()
        << ",vsg_pts=" << tx_table.size() << ",rx_ceil=" << rx_gain_ceilings.size()
        << ",tx_ceil=" << tx_gain_ceilings.size() << ",fixture=" << fixture_id
        << ",fixture_pts=" << fixture_losses.size() << ",freq_ppm=" << freq_ppm;
    return oss.str();
}

double UhdCalibrationSnapshot::lookup_rx_offset_db(double freq_hz,
                                                   double gain_db,
                                                   std::size_t channel) const noexcept {
    return rx_index.interpolate(freq_hz, gain_db, channel);
}

double UhdCalibrationSnapshot::resolve_tx_offset_db(double freq_hz,
                                                    double base_gain_db,
                                                    double min_gain_db,
                                                    double max_gain_db,
                                                    std::size_t channel) const noexcept {
    return tx_index.resolve_tx_gain_offset(freq_hz, base_gain_db, min_gain_db, max_gain_db, channel);
}

double UhdCalibrationSnapshot::lookup_fixture_loss_db(double freq_hz,
                                                      std::size_t channel,
                                                      RfDirection dir,
                                                      std::string_view req_fixture_id) const {
    const std::string_view eff_fix =
        req_fixture_id.empty() ? std::string_view(fixture_id) : req_fixture_id;
    return interpolate_channel_fixture_loss_db(fixture_losses, freq_hz, channel, dir, eff_fix);
}

double UhdCalibrationSnapshot::lookup_port_fixture_loss_db(double freq_hz,
                                                           std::string_view port_id,
                                                           std::string_view req_fixture_id) const {
    const std::string_view eff_fix =
        req_fixture_id.empty() ? std::string_view(fixture_id) : req_fixture_id;
    return interpolate_port_fixture_loss_db(fixture_losses, freq_hz, port_id, eff_fix);
}

UhdHardwareCalibrator::UhdHardwareCalibrator(std::string backend) : backend_(std::move(backend)) {}

Result<void> UhdHardwareCalibrator::record_point(const CalibrationPoint& pt) {
    std::lock_guard<std::mutex> lock(mu_);
    return apply_cal_point_to_state(staged_, pt);
}

Result<CalRecordStatus> UhdHardwareCalibrator::record_point_with_status(const CalibrationPoint& pt) {
    std::lock_guard<std::mutex> lock(mu_);
    return apply_cal_point_to_state_with_status(staged_, pt);
}

std::optional<double> UhdHardwareCalibrator::mark_gain_saturated(RfDirection dir,
                                                                 std::size_t channel,
                                                                 double freq_hz,
                                                                 double saturated_gain_db) {
    std::lock_guard<std::mutex> lock(mu_);
    if (dir == RfDirection::Rx) {
        return lock_ceiling_from_lower_points(staged_.rx_table, staged_.rx_gain_ceilings, channel,
                                              freq_hz, saturated_gain_db);
    }
    return lock_ceiling_from_lower_points(staged_.tx_table, staged_.tx_gain_ceilings, channel,
                                          freq_hz, saturated_gain_db);
}

Result<void> UhdHardwareCalibrator::clear_staged() {
    std::lock_guard<std::mutex> lock(mu_);
    staged_ = LinearIqCalState{};
    return {};
}

Result<void> UhdHardwareCalibrator::load_baseline_payload(const std::string& payload_blob) {
    auto parsed = parse_linear_iq_cal_state(payload_blob);
    if (!parsed) {
        return std::unexpected(parsed.error());
    }
    std::lock_guard<std::mutex> lock(mu_);
    staged_ = std::move(*parsed);
    return {};
}

Result<std::string> UhdHardwareCalibrator::serialize_payload() const {
    std::lock_guard<std::mutex> lock(mu_);
    return serialize_linear_iq_cal_state(staged_);
}

Result<std::unique_ptr<const ICalibrationSnapshot>> UhdHardwareCalibrator::compile_snapshot(
    std::uint64_t version,
    const std::string& payload_blob,
    const std::vector<FixturePathLossPoint>& fixture_losses,
    const std::string& active_fixture) const {
    auto parsed = parse_linear_iq_cal_state(payload_blob);
    if (!parsed) {
        return std::unexpected(parsed.error());
    }
    auto snap = std::make_unique<UhdCalibrationSnapshot>();
    snap->ver = version;
    snap->backend = backend_;
    snap->fixture_id = active_fixture.empty() ? "DEFAULT" : active_fixture;
    snap->fixture_losses = fixture_losses;
    std::sort(snap->fixture_losses.begin(), snap->fixture_losses.end(),
              [](const auto& a, const auto& b) { return a.freq_hz < b.freq_hz; });

    snap->freq_ppm = parsed->freq_ppm;
    snap->dc_offset = parsed->rx_dc_offset;
    snap->rx_iq_gain = parsed->rx_iq_gain;
    snap->rx_iq_phase = parsed->rx_iq_phase;
    snap->tx_dc_offset = parsed->tx_dc_offset;
    snap->tx_iq_gain = parsed->tx_iq_gain;
    snap->tx_iq_phase = parsed->tx_iq_phase;
    snap->rx_iq_channels = std::move(parsed->rx_iq_channels);
    snap->tx_iq_channels = std::move(parsed->tx_iq_channels);
    snap->rx_table = std::move(parsed->rx_table);
    snap->tx_table = std::move(parsed->tx_table);
    snap->rx_gain_ceilings = std::move(parsed->rx_gain_ceilings);
    snap->tx_gain_ceilings = std::move(parsed->tx_gain_ceilings);
    snap->rx_index = IndexedCalTable2D::build(snap->rx_table);
    snap->tx_index = IndexedCalTable2D::build(snap->tx_table);
    snap->rx_ceiling_index = IndexedGainCeilingTable::build(snap->rx_gain_ceilings);
    snap->tx_ceiling_index = IndexedGainCeilingTable::build(snap->tx_gain_ceilings);
    compute_iq_compensation_matrix(parsed->rx_iq_phase, parsed->rx_iq_gain, snap->iq_m10,
                                   snap->iq_m11);
    return std::unique_ptr<const ICalibrationSnapshot>(std::move(snap));
}

std::unique_ptr<const ICalibrationSnapshot> UhdHardwareCalibrator::make_default_snapshot(
    const std::vector<FixturePathLossPoint>& fixture_losses,
    const std::string& active_fixture) const {
    auto snap = std::make_unique<UhdCalibrationSnapshot>();
    snap->backend = backend_;
    snap->fixture_id = active_fixture.empty() ? "DEFAULT" : active_fixture;
    snap->fixture_losses = fixture_losses;
    std::sort(snap->fixture_losses.begin(), snap->fixture_losses.end(),
              [](const auto& a, const auto& b) { return a.freq_hz < b.freq_hz; });
    return snap;
}

} // namespace astrolabe::hal::detail
