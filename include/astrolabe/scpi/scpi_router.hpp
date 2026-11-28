#pragma once

#include <astrolabe/core/host_engine.hpp>
#include <astrolabe/scpi/scpi_parser.hpp>

#include <deque>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>

namespace astrolabe::scpi {

// Executes SCPI-1999 command lines against HostEngine and dynamically delegates
// standard-specific commands (GPRF:, BT:, WIFI:, external plugins) via StandardRegistry.
class ScpiRouter {
public:
    explicit ScpiRouter(HostEngine& engine);

    // Process one SCPI command line (may contain ';' compound commands).
    // Returns std::nullopt when no query response is produced; otherwise returns
    // the formatted response string (without trailing '\n').
    [[nodiscard]] std::optional<std::string> execute_line(std::string_view line);

private:
    std::optional<std::string> execute_single(const ScpiCommand& cmd);
    void push_error(int scpi_code, const std::string& msg);
    std::string pop_error();

    HostEngine& engine_;
    mutable std::mutex err_mu_;
    std::deque<std::string> error_queue_;
    std::optional<SpectrumTrace> last_spectrum_;
    std::map<std::string, ParameterMap> standard_params_;
};

} // namespace astrolabe::scpi
