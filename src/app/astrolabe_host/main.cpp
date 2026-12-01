#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/scpi/hislip_server.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/scpi/visa_transport.hpp>
#include <astrolabe/standards/bluetooth/bt_module.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>
#include <astrolabe/standards/lte/lte_module.hpp>
#include <astrolabe/standards/nr/nr_module.hpp>
#include <astrolabe/standards/wifi/wifi_module.hpp>
#include <astrolabe/web/web_server.hpp>

#ifdef ASTROLABE_UHD_ENABLED
#include <astrolabe/hal/uhd/uhd_rf_device.hpp>
#endif

#include <chrono>
#include <csignal>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

volatile std::sig_atomic_t g_stop_requested = 0;

void signal_handler(int) {
    g_stop_requested = 1;
}

struct InstPortSpec {
    std::string inst_id;
    std::uint16_t port{0};
    std::vector<std::size_t> channels;
};

struct HostCliOptions {
    std::string bind_addr{"127.0.0.1"};
    std::uint16_t port{5025};
    std::uint16_t hislip_port{4880};
    std::uint16_t web_port{8080};
    bool web_port_explicit{false};
    std::string web_token;
    std::string web_root;
    std::string inst_ports_arg;
    std::uint16_t inst_base_port{0};
    std::string device_spec{"virtual:x410"};
    std::string cal_db_path{"./astrolabe_cal.db"};
    std::string plugins_dir;
    bool virtual_loopback{false};
    bool show_help{false};
};

void print_usage() {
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

astrolabe::Result<HostCliOptions> parse_cli_args(int argc, char** argv) {
    HostCliOptions opts;
    auto parse_port = [](const char* raw, bool allow_zero, const char* flag)
        -> astrolabe::Result<std::uint16_t> {
        auto p = astrolabe::parse_u64(raw);
        if (!p || *p > 65535 || (!allow_zero && *p == 0)) {
            return astrolabe::make_error(astrolabe::ErrorCode::InvalidArgument,
                                         std::string("Invalid ") + flag + " value");
        }
        return static_cast<std::uint16_t>(*p);
    };

    auto next_val = [&](const std::string& flag, int& i) -> astrolabe::Result<const char*> {
        if (i + 1 >= argc) {
            return astrolabe::make_error(astrolabe::ErrorCode::InvalidArgument,
                                         "Missing value for " + flag);
        }
        return argv[++i];
    };

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            opts.show_help = true;
            return opts;
        } else if (arg == "--bind") {
            auto v = next_val(arg, i);
            if (!v) return std::unexpected(v.error());
            opts.bind_addr = *v;
        } else if (arg == "--port") {
            auto v = next_val(arg, i);
            if (!v) return std::unexpected(v.error());
            auto p = parse_port(*v, true, "--port");
            if (!p) return std::unexpected(p.error());
            opts.port = *p;
        } else if (arg == "--inst-ports") {
            auto v = next_val(arg, i);
            if (!v) return std::unexpected(v.error());
            opts.inst_ports_arg = *v;
        } else if (arg == "--inst-base-port") {
            auto v = next_val(arg, i);
            if (!v) return std::unexpected(v.error());
            auto p = parse_port(*v, false, "--inst-base-port");
            if (!p) return std::unexpected(p.error());
            opts.inst_base_port = *p;
        } else if (arg == "--hislip-port") {
            auto v = next_val(arg, i);
            if (!v) return std::unexpected(v.error());
            auto p = parse_port(*v, true, "--hislip-port");
            if (!p) return std::unexpected(p.error());
            opts.hislip_port = *p;
        } else if (arg == "--web-port") {
            auto v = next_val(arg, i);
            if (!v) return std::unexpected(v.error());
            auto p = parse_port(*v, true, "--web-port");
            if (!p) return std::unexpected(p.error());
            opts.web_port = *p;
            opts.web_port_explicit = true;
        } else if (arg == "--web-token") {
            auto v = next_val(arg, i);
            if (!v) return std::unexpected(v.error());
            opts.web_token = *v;
        } else if (arg == "--web-root") {
            auto v = next_val(arg, i);
            if (!v) return std::unexpected(v.error());
            opts.web_root = *v;
        } else if (arg == "--device") {
            auto v = next_val(arg, i);
            if (!v) return std::unexpected(v.error());
            opts.device_spec = *v;
        } else if (arg == "--cal-db") {
            auto v = next_val(arg, i);
            if (!v) return std::unexpected(v.error());
            opts.cal_db_path = *v;
        } else if (arg == "--plugins-dir") {
            auto v = next_val(arg, i);
            if (!v) return std::unexpected(v.error());
            opts.plugins_dir = *v;
        } else if (arg == "--loopback") {
            opts.virtual_loopback = true;
        } else {
            return astrolabe::make_error(astrolabe::ErrorCode::InvalidArgument,
                                         "Unknown argument: " + arg);
        }
    }
    return opts;
}

astrolabe::Result<std::vector<InstPortSpec>> parse_inst_ports_arg(const std::string& spec,
                                                                  std::size_t num_rx_ch) {
    std::vector<InstPortSpec> out;
    std::istringstream iss(spec);
    std::string item;
    std::size_t idx = 0;
    while (std::getline(iss, item, ',')) {
        item = astrolabe::trim(item);
        if (item.empty()) continue;
        ++idx;

        InstPortSpec entry;
        entry.inst_id = "INST" + std::to_string(idx);
        const auto colon = item.find(':');
        const std::string port_str = (colon == std::string::npos) ? item : item.substr(0, colon);
        auto p = astrolabe::parse_u64(port_str);
        if (!p || *p > 65535) {
            return astrolabe::make_error(astrolabe::ErrorCode::InvalidArgument,
                                         "Invalid TCP port in --inst-ports: '" + port_str + "'");
        }
        entry.port = static_cast<std::uint16_t>(*p);

        if (colon == std::string::npos) {
            const std::size_t default_ch = idx - 1;
            if (default_ch >= num_rx_ch) {
                return astrolabe::make_error(
                    astrolabe::ErrorCode::HardwareCapabilityExceeded,
                    "Too many --inst-ports entries (" + std::to_string(idx) +
                        ") for hardware with " + std::to_string(num_rx_ch) + " RX channel(s)");
            }
            entry.channels = {default_ch};
        } else {
            std::istringstream ch_ss(item.substr(colon + 1));
            std::string ch_tok;
            while (std::getline(ch_ss, ch_tok, '+')) {
                auto ch = astrolabe::parse_size(ch_tok);
                if (!ch || *ch >= num_rx_ch) {
                    return astrolabe::make_error(
                        astrolabe::ErrorCode::HardwareCapabilityExceeded,
                        "Invalid channel '" + ch_tok + "' in --inst-ports for " + entry.inst_id);
                }
                entry.channels.push_back(*ch);
            }
            if (entry.channels.empty()) {
                return astrolabe::make_error(astrolabe::ErrorCode::InvalidArgument,
                                             "Empty channel list in --inst-ports for " +
                                                 entry.inst_id);
            }
        }
        out.push_back(std::move(entry));
    }
    return out;
}

astrolabe::Result<std::unique_ptr<astrolabe::IRfDevice>> create_rf_device(
    const HostCliOptions& opts) {
    if (opts.device_spec == "virtual:x410" || opts.device_spec == "virtual:b200") {
        const auto prof = (opts.device_spec == "virtual:b200")
                              ? astrolabe::hal::VirtualUsrpProfile::B200
                              : astrolabe::hal::VirtualUsrpProfile::X410;
        const std::string sn =
            (opts.device_spec == "virtual:b200") ? "SIM-B200-0001" : "SIM-X410-0001";
        auto vdev = std::make_unique<astrolabe::hal::VirtualRfDevice>(prof, sn);
        if (opts.virtual_loopback) {
            vdev->set_tx_loopback(true);
        }
        return std::unique_ptr<astrolabe::IRfDevice>(std::move(vdev));
    }
    if (opts.device_spec.rfind("uhd:", 0) == 0) {
#ifdef ASTROLABE_UHD_ENABLED
        auto uhd_res = astrolabe::hal::UhdRfDevice::open(opts.device_spec.substr(4));
        if (!uhd_res) return std::unexpected(uhd_res.error());
        return std::unique_ptr<astrolabe::IRfDevice>(std::move(*uhd_res));
#else
        return astrolabe::make_error(
            astrolabe::ErrorCode::NotSupported,
            "Built without UHD support. Reconfigure with -DASTROLABE_ENABLE_UHD=ON");
#endif
    }
    return astrolabe::make_error(astrolabe::ErrorCode::InvalidArgument,
                                 "Unknown --device spec: " + opts.device_spec);
}

astrolabe::Result<void> register_all_standards(astrolabe::HostEngine& engine,
                                               const std::string& plugins_dir) {
    for (auto mod : {astrolabe::standards::create_gprf_module(),
                     astrolabe::standards::create_bluetooth_module(),
                     astrolabe::standards::create_wifi_module(),
                     astrolabe::standards::create_lte_module(),
                     astrolabe::standards::create_nr_module()}) {
        if (auto r = engine.standards().register_module(std::move(mod)); !r) {
            return r;
        }
    }
    if (!plugins_dir.empty()) {
        auto count = engine.standards().load_external_plugins_from_dir(plugins_dir);
        if (!count) {
            std::cerr << "Warning: external plugin load error: " << count.error().message << "\n";
        } else {
            std::cout << "[Astrolabe] Loaded " << *count << " external C-ABI plugin(s)\n";
        }
    }
    return {};
}

astrolabe::Result<std::vector<InstPortSpec>> resolve_inst_specs(const HostCliOptions& opts,
                                                                std::size_t num_rx_channels) {
    if (!opts.inst_ports_arg.empty()) {
        return parse_inst_ports_arg(opts.inst_ports_arg, num_rx_channels);
    }
    std::vector<InstPortSpec> specs;
    if (opts.inst_base_port == 0) return specs;
    for (std::size_t ch = 0; ch < num_rx_channels; ++ch) {
        const std::uint32_t p =
            static_cast<std::uint32_t>(opts.inst_base_port) + static_cast<std::uint32_t>(ch);
        if (p > 65535) {
            return astrolabe::make_error(astrolabe::ErrorCode::InvalidArgument,
                                         "--inst-base-port overflowed port 65535");
        }
        specs.push_back(
            InstPortSpec{"INST" + std::to_string(ch + 1), static_cast<std::uint16_t>(p), {ch}});
    }
    return specs;
}

void print_startup_banner(const HostCliOptions& opts,
                          const astrolabe::HostEngine& engine,
                          const astrolabe::scpi::TcpScpiServer* global_server,
                          const std::vector<InstPortSpec>& inst_specs,
                          const astrolabe::scpi::HislipServer* hislip,
                          const astrolabe::web::WebServer* web_server) {
    const auto& caps = engine.device().capabilities();
    std::cout << "[Astrolabe] Host started\n"
              << "  Hardware : " << caps.model_name << " (" << caps.serial << ")\n"
              << "  SIMD/FFT : " << astrolabe::dsp::simd_backend_name() << " / "
              << astrolabe::dsp::default_fft_backend_name() << "\n"
              << "  Cal DB   : " << opts.cal_db_path << " ("
              << engine.device().active_calibration_summary() << ")\n";
    if (global_server) {
        std::cout << "  SCPI TCP : TCPIP::" << opts.bind_addr << "::" << global_server->bound_port()
                  << "::SOCKET (GLOBAL)\n";
    }
    for (const auto& spec : inst_specs) {
        std::cout << "  " << spec.inst_id << "    : TCPIP::" << opts.bind_addr << "::" << spec.port
                  << "::SOCKET (ch=";
        for (std::size_t k = 0; k < spec.channels.size(); ++k) {
            if (k > 0) std::cout << '+';
            std::cout << spec.channels[k];
        }
        std::cout << ")\n";
    }
    if (hislip) {
        std::cout << "  HiSLIP   : TCPIP::" << opts.bind_addr << "::hislip0,"
                  << hislip->bound_port() << "::INSTR\n";
    }
    if (web_server) {
        std::cout << "  Web UI   : http://" << opts.bind_addr << ":" << web_server->bound_port()
                  << "/"
                  << (!opts.web_token.empty() ? " (read-only default, token-protected control)\n"
                                              : " (read-only default)\n");
    }
    std::cout << "Press Ctrl+C to stop.\n";
    std::cout.flush();
}

} // namespace

int main(int argc, char** argv) {
    auto opts_res = parse_cli_args(argc, argv);
    if (!opts_res) {
        std::cerr << opts_res.error().message << "\n";
        print_usage();
        return 1;
    }
    const HostCliOptions opts = std::move(*opts_res);
    if (opts.show_help) {
        print_usage();
        return 0;
    }

    auto dev_res = create_rf_device(opts);
    if (!dev_res) {
        std::cerr << "Error initializing RF device: " << dev_res.error().message << "\n";
        return 1;
    }

    auto cal_store = std::make_shared<astrolabe::SqliteCalibrationStore>(opts.cal_db_path);
    if (auto r = cal_store->initialize(); !r) {
        std::cerr << "Failed to initialize calibration DB: " << r.error().message << "\n";
        return 1;
    }

    astrolabe::HostEngine engine(std::move(*dev_res), std::move(cal_store));
    if (auto r = register_all_standards(engine, opts.plugins_dir); !r) {
        std::cerr << "Failed to register standards: " << r.error().message << "\n";
        return 1;
    }
    if (auto r = engine.initialize(); !r) {
        std::cerr << "Failed to initialize HostEngine: " << r.error().message << "\n";
        return 1;
    }

    auto specs_res = resolve_inst_specs(opts, engine.device().capabilities().num_rx_channels);
    if (!specs_res) {
        std::cerr << "Failed to resolve INST endpoints: " << specs_res.error().message << "\n";
        return 1;
    }
    auto inst_specs = std::move(*specs_res);

    // Install signal handlers before starting network listeners so early SIGINT/SIGTERM
    // triggers orderly shutdown and SIGPIPE cannot terminate the process during startup.
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);
#ifdef SIGPIPE
    std::signal(SIGPIPE, SIG_IGN);
#endif

    astrolabe::scpi::ScpiRouter router(engine);

    std::unique_ptr<astrolabe::scpi::TcpScpiServer> global_server;
    if (opts.port > 0) {
        global_server = std::make_unique<astrolabe::scpi::TcpScpiServer>(
            router, opts.bind_addr, opts.port, "GLOBAL");
        if (auto r = global_server->start(); !r) {
            std::cerr << "Failed to start SCPI TCP server: " << r.error().message << "\n";
            return 1;
        }
        if (auto r = router.register_inst(astrolabe::scpi::InstEndpointConfig{
                "GLOBAL", {}, global_server->bound_port()});
            !r) {
            std::cerr << "Failed to register GLOBAL endpoint: " << r.error().message << "\n";
            return 1;
        }
    }

    std::vector<std::unique_ptr<astrolabe::scpi::TcpScpiServer>> inst_servers;
    inst_servers.reserve(inst_specs.size());
    for (auto& spec : inst_specs) {
        if (auto r = engine.bind_station(spec.inst_id, spec.channels); !r) {
            std::cerr << "Failed to bind " << spec.inst_id << ": " << r.error().message << "\n";
            return 1;
        }
        // Register INST context BEFORE starting listener so early TCP clients never observe an
        // unregistered context, then refresh bound_port after bind().
        if (auto r = router.register_inst(
                astrolabe::scpi::InstEndpointConfig{spec.inst_id, spec.channels, spec.port});
            !r) {
            std::cerr << "Failed to register " << spec.inst_id << ": " << r.error().message << "\n";
            return 1;
        }
        auto srv = std::make_unique<astrolabe::scpi::TcpScpiServer>(
            router, opts.bind_addr, spec.port, spec.inst_id);
        if (auto r = srv->start(); !r) {
            std::cerr << "Failed to start TCP server for " << spec.inst_id << " on port "
                      << spec.port << ": " << r.error().message << "\n";
            return 1;
        }
        spec.port = srv->bound_port();
        if (auto r = router.register_inst(
                astrolabe::scpi::InstEndpointConfig{spec.inst_id, spec.channels, spec.port});
            !r) {
            std::cerr << "Failed to update port for " << spec.inst_id << ": " << r.error().message
                      << "\n";
            return 1;
        }
        inst_servers.push_back(std::move(srv));
    }

    std::unique_ptr<astrolabe::scpi::HislipServer> hislip;
    if (opts.hislip_port > 0) {
        hislip = std::make_unique<astrolabe::scpi::HislipServer>(
            router, opts.bind_addr, opts.hislip_port);
        if (auto r = hislip->start(); !r) {
            std::cerr << "[Astrolabe] Note: HiSLIP disabled (" << r.error().message << ")\n";
            hislip.reset();
        }
    }

    std::unique_ptr<astrolabe::web::WebServer> web_server;
    if (opts.web_port > 0) {
        astrolabe::web::WebServerOptions wopts;
        wopts.bind_address = opts.bind_addr;
        wopts.port = opts.web_port;
        wopts.control_token = opts.web_token;
        wopts.static_root_override = opts.web_root;
        wopts.scpi_tcp_port = global_server ? global_server->bound_port() : 0;
        wopts.hislip_port = hislip ? hislip->bound_port() : 0;
        wopts.cal_db_path = opts.cal_db_path;
        web_server = std::make_unique<astrolabe::web::WebServer>(router, std::move(wopts));
        if (auto r = web_server->start(); !r) {
            if (opts.web_port_explicit) {
                std::cerr << "Failed to start Web UI server on port " << opts.web_port << ": "
                          << r.error().message << "\n";
                return 1;
            }
            std::cerr << "[Astrolabe] Note: Web UI disabled (" << r.error().message << ")\n";
            web_server.reset();
        }
    }

    print_startup_banner(opts, engine, global_server.get(), inst_specs, hislip.get(),
                         web_server.get());

    while (g_stop_requested == 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    std::cout << "\n[Astrolabe] Shutting down...\n";
    if (web_server) web_server->stop();
    if (hislip) hislip->stop();
    for (auto& srv : inst_servers) srv->stop();
    if (global_server) global_server->stop();
    if (auto r = engine.stop_tx(); !r) {
        std::cerr << "[Astrolabe] Warning during TX shutdown: " << r.error().message << "\n";
    }
    return 0;
}
