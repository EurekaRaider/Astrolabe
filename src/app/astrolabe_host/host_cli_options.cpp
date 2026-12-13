#include "host_cli_options.hpp"

#include <astrolabe/core/string_utils.hpp>

#include <cstddef>
#include <cstdint>
#include <iostream>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace astrolabe::host_cli {

namespace {

[[nodiscard]] Result<std::uint16_t> parse_port_value(const char* raw,
                                                     bool allow_zero,
                                                     std::string_view flag) {
    auto p = parse_u64(raw);
    if (!p || *p > 65535 || (!allow_zero && *p == 0)) {
        return make_error(ErrorCode::InvalidArgument,
                          "Invalid " + std::string(flag) + " value");
    }
    return static_cast<std::uint16_t>(*p);
}

[[nodiscard]] Result<const char*> next_cli_value(int argc,
                                                 char** argv,
                                                 std::string_view flag,
                                                 int& idx) {
    if (idx + 1 >= argc) {
        return make_error(ErrorCode::InvalidArgument,
                          "Missing value for " + std::string(flag));
    }
    return argv[++idx];
}

[[nodiscard]] Result<void> apply_port_option(const std::string& arg,
                                             const char* val,
                                             HostCliOptions& opts) {
    if (arg == "--port") {
        auto p = parse_port_value(val, true, "--port");
        if (!p) return std::unexpected(p.error());
        opts.port = *p;
        return {};
    }
    if (arg == "--inst-base-port") {
        auto p = parse_port_value(val, false, "--inst-base-port");
        if (!p) return std::unexpected(p.error());
        opts.inst_base_port = *p;
        return {};
    }
    if (arg == "--hislip-port") {
        auto p = parse_port_value(val, true, "--hislip-port");
        if (!p) return std::unexpected(p.error());
        opts.hislip_port = *p;
        opts.hislip_port_explicit = true;
        return {};
    }
    auto p = parse_port_value(val, true, "--web-port");
    if (!p) return std::unexpected(p.error());
    opts.web_port = *p;
    opts.web_port_explicit = true;
    return {};
}

[[nodiscard]] Result<void> apply_string_option(const std::string& arg,
                                               const char* val,
                                               HostCliOptions& opts) {
    if (arg == "--bind") {
        opts.bind_addr = val;
    } else if (arg == "--inst-ports") {
        opts.inst_ports_arg = val;
        opts.inst_ports_explicit = true;
    } else if (arg == "--web-token") {
        opts.web_token = val;
    } else if (arg == "--web-root") {
        opts.web_root = val;
    } else if (arg == "--device") {
        opts.device_spec = val;
    } else if (arg == "--cal-db") {
        opts.cal_db_path = val;
    } else if (arg == "--plugins-dir") {
        opts.plugins_dir = val;
    } else {
        return make_error(ErrorCode::InvalidArgument, "Unknown argument: " + arg);
    }
    return {};
}

[[nodiscard]] Result<void> validate_host_cli_options(const HostCliOptions& opts) {
    if (opts.inst_ports_explicit && opts.inst_base_port != 0) {
        return make_error(ErrorCode::InvalidArgument,
                          "--inst-ports and --inst-base-port are mutually exclusive");
    }
    if (opts.inst_ports_explicit && trim_view(opts.inst_ports_arg).empty()) {
        return make_error(ErrorCode::InvalidArgument, "--inst-ports value cannot be empty");
    }
    if (opts.virtual_loopback && opts.device_spec.rfind("uhd:", 0) == 0) {
        return make_error(ErrorCode::InvalidArgument,
                          "--loopback is only supported with virtual devices, not uhd:");
    }
    return {};
}

[[nodiscard]] Result<std::vector<std::size_t>> parse_inst_channel_list(
    const std::string& ch_spec_raw,
    const std::string& inst_id,
    std::size_t num_rx_channels,
    std::vector<bool>& global_used) {
    const std::string ch_spec = trim(ch_spec_raw);
    if (ch_spec.empty() || ch_spec.front() == '+' || ch_spec.back() == '+') {
        return make_error(ErrorCode::InvalidArgument,
                          "Empty or malformed channel list in --inst-ports for " + inst_id);
    }

    std::vector<std::size_t> channels;
    std::vector<bool> inst_used(num_rx_channels, false);
    std::istringstream ch_ss(ch_spec);
    std::string ch_tok;
    while (std::getline(ch_ss, ch_tok, '+')) {
        auto ch = parse_size(ch_tok);
        if (!ch || *ch >= num_rx_channels) {
            return make_error(ErrorCode::HardwareCapabilityExceeded,
                              "Invalid channel '" + ch_tok + "' in --inst-ports for " + inst_id);
        }
        if (inst_used[*ch]) {
            return make_error(ErrorCode::InvalidArgument,
                              "Duplicate channel " + std::to_string(*ch) + " within " + inst_id +
                                  " in --inst-ports");
        }
        if (global_used[*ch]) {
            return make_error(ErrorCode::InvalidArgument,
                              "Overlapping channel " + std::to_string(*ch) +
                                  " across INST endpoints in --inst-ports (" + inst_id + ")");
        }
        inst_used[*ch] = true;
        global_used[*ch] = true;
        channels.push_back(*ch);
    }
    if (channels.empty()) {
        return make_error(ErrorCode::InvalidArgument,
                          "Empty channel list in --inst-ports for " + inst_id);
    }
    return channels;
}

[[nodiscard]] Result<InstPortSpec> parse_single_inst_port_entry(
    const std::string& item,
    std::size_t idx,
    std::size_t num_rx_channels,
    std::vector<bool>& global_used) {
    InstPortSpec entry;
    entry.inst_id = "INST" + std::to_string(idx);
    const auto colon = item.find(':');
    const std::string port_str = (colon == std::string::npos) ? item : item.substr(0, colon);
    auto p = parse_u64(port_str);
    if (!p || *p > 65535) {
        return make_error(ErrorCode::InvalidArgument,
                          "Invalid TCP port in --inst-ports: '" + port_str + "'");
    }
    entry.port = static_cast<std::uint16_t>(*p);

    if (colon != std::string::npos) {
        auto chs = parse_inst_channel_list(item.substr(colon + 1), entry.inst_id, num_rx_channels,
                                           global_used);
        if (!chs) return std::unexpected(chs.error());
        entry.channels = std::move(*chs);
        return entry;
    }

    const std::size_t default_ch = idx - 1;
    if (default_ch >= num_rx_channels) {
        return make_error(ErrorCode::HardwareCapabilityExceeded,
                          "Too many --inst-ports entries (" + std::to_string(idx) +
                              ") for hardware with " + std::to_string(num_rx_channels) +
                              " RX channel(s)");
    }
    if (global_used[default_ch]) {
        return make_error(ErrorCode::InvalidArgument,
                          "Overlapping channel " + std::to_string(default_ch) +
                              " across INST endpoints in --inst-ports (" + entry.inst_id + ")");
    }
    global_used[default_ch] = true;
    entry.channels = {default_ch};
    return entry;
}

} // namespace

void print_host_usage() {
    std::cout
        << "Astrolabe SDR Manufacturing RF Test Host (v1.0.0)\n"
        << "Usage: astrolabe-host [options]\n"
        << "  --bind <ip>            Bind IPv4 address (default: 127.0.0.1)\n"
        << "  --port <port>          Global SCPI TCP port (default: 5025, 0=disable)\n"
        << "  --inst-ports <list>    Dedicated per-INST TCP ports, e.g. 5101,5102,5103,5104\n"
        << "                         or with MIMO channels: 5101:0+1,5102:2+3\n"
        << "  --inst-base-port <p>   Auto-bind INST1..INST<N> (one per RX ch) starting at port <p>\n"
        << "  --hislip-port <port>   VISA HiSLIP 1.1 TCP port (default: 4880, 0=disable)\n"
        << "  --web-port <port>      Embedded Web UI HTTP port (default: 8080, 0=disable)\n"
        << "  --web-token <secret>   Optional control unlock token for Web UI write operations\n"
        << "  --web-root <dir>       Optional disk directory override for Web UI development\n"
        << "  --device <spec>        virtual:x410 | virtual:b200 | uhd:<args> (default: virtual:x410)\n"
        << "  --cal-db <path>        SQLite calibration database path (default: ./astrolabe_cal.db)\n"
        << "  --plugins-dir <dir>    External C-ABI standard plugins directory\n"
        << "  --loopback             Enable virtual TX-to-RX RF loopback (virtual devices only)\n"
        << "  --help                 Show this help\n";
}

Result<HostCliOptions> parse_host_cli_args(int argc, char** argv) {
    HostCliOptions opts;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            opts.show_help = true;
            return opts;
        }
        if (arg == "--loopback") {
            opts.virtual_loopback = true;
            continue;
        }
        const bool is_port_flag = (arg == "--port" || arg == "--inst-base-port" ||
                                   arg == "--hislip-port" || arg == "--web-port");
        const bool is_str_flag = (arg == "--bind" || arg == "--inst-ports" ||
                                  arg == "--web-token" || arg == "--web-root" ||
                                  arg == "--device" || arg == "--cal-db" ||
                                  arg == "--plugins-dir");
        if (!is_port_flag && !is_str_flag) {
            return make_error(ErrorCode::InvalidArgument, "Unknown argument: " + arg);
        }
        auto val = next_cli_value(argc, argv, arg, i);
        if (!val) return std::unexpected(val.error());
        auto applied = is_port_flag ? apply_port_option(arg, *val, opts)
                                    : apply_string_option(arg, *val, opts);
        if (!applied) return std::unexpected(applied.error());
    }
    if (auto valid = validate_host_cli_options(opts); !valid) {
        return std::unexpected(valid.error());
    }
    return opts;
}

Result<std::vector<InstPortSpec>> parse_inst_ports_arg(const std::string& spec,
                                                       std::size_t num_rx_channels) {
    std::vector<InstPortSpec> out;
    std::vector<bool> global_used(num_rx_channels, false);
    std::istringstream iss(spec);
    std::string item;
    std::size_t idx = 0;

    while (std::getline(iss, item, ',')) {
        item = trim(item);
        if (item.empty()) continue;
        ++idx;
        auto entry = parse_single_inst_port_entry(item, idx, num_rx_channels, global_used);
        if (!entry) return std::unexpected(entry.error());
        out.push_back(std::move(*entry));
    }
    if (out.empty()) {
        return make_error(ErrorCode::InvalidArgument,
                          "--inst-ports must specify at least one INST entry");
    }
    return out;
}

Result<std::vector<InstPortSpec>> resolve_inst_specs(const HostCliOptions& opts,
                                                     std::size_t num_rx_channels) {
    if (opts.inst_ports_explicit || !opts.inst_ports_arg.empty()) {
        return parse_inst_ports_arg(opts.inst_ports_arg, num_rx_channels);
    }
    std::vector<InstPortSpec> specs;
    if (opts.inst_base_port == 0) return specs;
    for (std::size_t ch = 0; ch < num_rx_channels; ++ch) {
        const std::uint32_t p =
            static_cast<std::uint32_t>(opts.inst_base_port) + static_cast<std::uint32_t>(ch);
        if (p > 65535) {
            return make_error(ErrorCode::InvalidArgument,
                              "--inst-base-port overflowed port 65535");
        }
        specs.push_back(
            InstPortSpec{"INST" + std::to_string(ch + 1), static_cast<std::uint16_t>(p), {ch}});
    }
    return specs;
}

} // namespace astrolabe::host_cli
