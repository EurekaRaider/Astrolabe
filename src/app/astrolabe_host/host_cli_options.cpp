#include "host_cli_options.hpp"

#include <astrolabe/core/string_utils.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <sstream>
#include <string>
#include <string_view>
#include <unordered_map>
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

struct HostPortFlagDesc {
    std::string_view flag;
    std::uint16_t HostCliOptions::* port_member;
    bool allow_zero;
    bool HostCliOptions::* explicit_member;
};

constexpr std::array<HostPortFlagDesc, 4> kPortFlags{{
    {"--port", &HostCliOptions::port, true, nullptr},
    {"--inst-base-port", &HostCliOptions::inst_base_port, false, nullptr},
    {"--hislip-port", &HostCliOptions::hislip_port, true, &HostCliOptions::hislip_port_explicit},
    {"--web-port", &HostCliOptions::web_port, true, &HostCliOptions::web_port_explicit},
}};

struct HostStringFlagDesc {
    std::string_view flag;
    std::string HostCliOptions::* str_member;
    bool HostCliOptions::* explicit_member;
};

constexpr std::array<HostStringFlagDesc, 7> kStringFlags{{
    {"--bind", &HostCliOptions::bind_addr, nullptr},
    {"--inst-ports", &HostCliOptions::inst_ports_arg, &HostCliOptions::inst_ports_explicit},
    {"--web-token", &HostCliOptions::web_token, nullptr},
    {"--web-root", &HostCliOptions::web_root, nullptr},
    {"--device", &HostCliOptions::device_spec, nullptr},
    {"--cal-db", &HostCliOptions::cal_db_path, nullptr},
    {"--plugins-dir", &HostCliOptions::plugins_dir, nullptr},
}};

[[nodiscard]] Result<void> validate_unique_listening_ports(const HostCliOptions& opts) {
    std::unordered_map<std::uint16_t, std::string> claimed;
    auto claim = [&](std::uint16_t port, std::string label) -> Result<void> {
        if (port == 0) return {};
        const auto [it, inserted] = claimed.emplace(port, label);
        if (!inserted) {
            return make_error(ErrorCode::InvalidArgument,
                              "Duplicate TCP listening port " + std::to_string(port) +
                                  " shared between " + it->second + " and " + label);
        }
        return {};
    };
    if (auto r = claim(opts.port, "--port"); !r) return r;
    if (auto r = claim(opts.hislip_port, "--hislip-port"); !r) return r;
    if (auto r = claim(opts.web_port, "--web-port"); !r) return r;
    if (opts.inst_ports_explicit) {
        const std::string_view trimmed_arg = trim_view(opts.inst_ports_arg);
        if (trimmed_arg.empty() || trimmed_arg.front() == ',' || trimmed_arg.back() == ',') {
            return make_error(ErrorCode::InvalidArgument,
                              "Empty or malformed entry in --inst-ports: '" + opts.inst_ports_arg +
                                  "'");
        }
        std::istringstream iss(opts.inst_ports_arg);
        std::string item;
        std::size_t idx = 0;
        while (std::getline(iss, item, ',')) {
            item = trim(item);
            if (item.empty()) {
                return make_error(ErrorCode::InvalidArgument,
                                  "Empty entry in --inst-ports: '" + opts.inst_ports_arg + "'");
            }
            ++idx;
            const auto colon = item.find(':');
            const std::string port_str = (colon == std::string::npos) ? item : item.substr(0, colon);
            const auto p = parse_u64(port_str);
            if (!p || *p > 65535) {
                return make_error(ErrorCode::InvalidArgument,
                                  "Invalid TCP port in --inst-ports: '" + port_str + "'");
            }
            if (auto r = claim(static_cast<std::uint16_t>(*p),
                               "--inst-ports(INST" + std::to_string(idx) + ")");
                !r) {
                return r;
            }
        }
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
    return validate_unique_listening_ports(opts);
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
        const std::string_view arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            opts.show_help = true;
            return opts;
        }
        if (arg == "--loopback") {
            opts.virtual_loopback = true;
            continue;
        }
        bool matched = false;
        for (const auto& pf : kPortFlags) {
            if (arg == pf.flag) {
                auto val = next_cli_value(argc, argv, arg, i);
                if (!val) return std::unexpected(val.error());
                auto p = parse_port_value(*val, pf.allow_zero, pf.flag);
                if (!p) return std::unexpected(p.error());
                opts.*(pf.port_member) = *p;
                if (pf.explicit_member) opts.*(pf.explicit_member) = true;
                matched = true;
                break;
            }
        }
        if (matched) continue;
        for (const auto& sf : kStringFlags) {
            if (arg == sf.flag) {
                auto val = next_cli_value(argc, argv, arg, i);
                if (!val) return std::unexpected(val.error());
                opts.*(sf.str_member) = *val;
                if (sf.explicit_member) opts.*(sf.explicit_member) = true;
                matched = true;
                break;
            }
        }
        if (!matched) {
            return make_error(ErrorCode::InvalidArgument, "Unknown argument: " + std::string(arg));
        }
    }
    if (auto valid = validate_host_cli_options(opts); !valid) {
        return std::unexpected(valid.error());
    }
    return opts;
}

Result<std::vector<InstPortSpec>> parse_inst_ports_arg(const std::string& spec,
                                                       std::size_t num_rx_channels) {
    const std::string_view trimmed_spec = trim_view(spec);
    if (trimmed_spec.empty() || trimmed_spec.front() == ',' || trimmed_spec.back() == ',') {
        return make_error(ErrorCode::InvalidArgument,
                          "Empty or malformed entry in --inst-ports: '" + spec + "'");
    }
    std::vector<InstPortSpec> out;
    std::vector<bool> global_used(num_rx_channels, false);
    std::unordered_map<std::uint16_t, std::string> claimed_ports;
    std::istringstream iss(spec);
    std::string item;
    std::size_t idx = 0;

    while (std::getline(iss, item, ',')) {
        item = trim(item);
        if (item.empty()) {
            return make_error(ErrorCode::InvalidArgument,
                              "Empty entry in --inst-ports: '" + spec + "'");
        }
        ++idx;
        auto entry = parse_single_inst_port_entry(item, idx, num_rx_channels, global_used);
        if (!entry) return std::unexpected(entry.error());
        if (entry->port != 0) {
            const auto [it, inserted] = claimed_ports.emplace(entry->port, entry->inst_id);
            if (!inserted) {
                return make_error(ErrorCode::InvalidArgument,
                                  "Duplicate TCP port " + std::to_string(entry->port) +
                                      " shared between " + it->second + " and " + entry->inst_id);
            }
        }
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
        auto specs = parse_inst_ports_arg(opts.inst_ports_arg, num_rx_channels);
        if (!specs) return specs;
        for (const auto& sp : *specs) {
            if (sp.port != 0 &&
                (sp.port == opts.port || sp.port == opts.hislip_port || sp.port == opts.web_port)) {
                return make_error(ErrorCode::InvalidArgument,
                                  "--inst-ports (" + sp.inst_id +
                                      ") collides with another listening port on " +
                                      std::to_string(sp.port));
            }
        }
        return specs;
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
        const auto port_u16 = static_cast<std::uint16_t>(p);
        if (port_u16 == opts.port || port_u16 == opts.hislip_port || port_u16 == opts.web_port) {
            return make_error(ErrorCode::InvalidArgument,
                              "--inst-base-port collides with another listening port on " +
                                  std::to_string(port_u16));
        }
        specs.push_back(InstPortSpec{"INST" + std::to_string(ch + 1), port_u16, {ch}});
    }
    return specs;
}

} // namespace astrolabe::host_cli
