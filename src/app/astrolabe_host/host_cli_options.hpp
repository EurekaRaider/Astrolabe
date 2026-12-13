#pragma once

#include <astrolabe/core/types.hpp>

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace astrolabe::host_cli {

struct InstPortSpec {
    std::string inst_id;
    std::uint16_t port{0};
    std::vector<std::size_t> channels;
};

struct HostCliOptions {
    std::string bind_addr{"127.0.0.1"};
    std::uint16_t port{5025};
    std::uint16_t hislip_port{4880};
    bool hislip_port_explicit{false};
    std::uint16_t web_port{8080};
    bool web_port_explicit{false};
    std::string web_token;
    std::string web_root;
    std::string inst_ports_arg;
    bool inst_ports_explicit{false};
    std::uint16_t inst_base_port{0};
    std::string device_spec{"virtual:x410"};
    std::string cal_db_path{"./astrolabe_cal.db"};
    std::string plugins_dir;
    bool virtual_loopback{false};
    bool show_help{false};
};

void print_host_usage();

[[nodiscard]] Result<HostCliOptions> parse_host_cli_args(int argc, char** argv);

[[nodiscard]] Result<std::vector<InstPortSpec>> parse_inst_ports_arg(const std::string& spec,
                                                                     std::size_t num_rx_channels);

[[nodiscard]] Result<std::vector<InstPortSpec>> resolve_inst_specs(const HostCliOptions& opts,
                                                                   std::size_t num_rx_channels);

} // namespace astrolabe::host_cli
