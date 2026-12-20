#pragma once

#include <astrolabe/scpi/scpi_router.hpp>

#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace astrolabe::scpi {

struct ScpiRouter::InstContext {
    std::string inst_id{"GLOBAL"};
    bool is_global{false};
    // Guarded by state_mu.
    std::vector<std::size_t> physical_channels;
    std::uint16_t bound_port{0};

    // Lock hierarchy: never acquire err_mu or HostEngine locks while holding state_mu.
    mutable std::mutex state_mu;
    // Guards error_queue, esr, ese, and sre.
    mutable std::mutex err_mu;
    VsaConfig vsa_cfg;
    bool vsa_explicitly_modified{false};
    VsgConfig vsg_cfg;
    std::vector<std::size_t> active_tx_channels;
    std::string active_tx_standard;
    ParameterMap active_tx_params;
    // tx_generation_seq increments on every TX start, CW start, retune, stop, and reset so
    // slower concurrent starts never overwrite newer TX metadata or leave stale waveforms playing.
    std::uint64_t tx_generation_seq{0};
    // tx_stop_seq increments on stop/reset to distinguish stop-during-start from start-supersedes-start.
    std::uint64_t tx_stop_seq{0};
    std::optional<double> cal_vsa_loss_override_db;
    std::optional<double> cal_vsg_loss_override_db;
    std::optional<double> cal_vsg_cw_gain_override_db;
    double cal_vsg_cw_tone_offset_hz{0.0};
    bool cal_vsg_cw_active{false};
    std::string fixture_id; // Empty = follow global active fixture
    std::shared_ptr<const IdealBasebandWaveform> loaded_waveform;
    std::map<std::string, ParameterMap> standard_params;
    std::map<std::string, std::shared_ptr<const MeasurementResult>> last_results;
    std::optional<SpectrumTrace> last_spectrum;
    std::deque<std::string> error_queue;
    std::uint8_t esr{0};
    std::uint8_t ese{0};
    std::uint8_t sre{0};
};

} // namespace astrolabe::scpi
