#include "host_cli_options.hpp"

#include <astrolabe/cal/calibration_store.hpp>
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
#include <cstddef>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

namespace {

using astrolabe::host_cli::HostCliOptions;
using astrolabe::host_cli::InstPortSpec;

volatile std::sig_atomic_t g_stop_requested = 0;

void signal_handler(int /*sig*/) {
    g_stop_requested = 1;
}

void install_signal_handlers() {
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);
#ifdef SIGPIPE
    std::signal(SIGPIPE, SIG_IGN);
#endif
}

struct HostRuntimeServers {
    std::unique_ptr<astrolabe::scpi::TcpScpiServer> global_server;
    std::vector<std::unique_ptr<astrolabe::scpi::TcpScpiServer>> inst_servers;
    std::unique_ptr<astrolabe::scpi::HislipServer> hislip;
    std::unique_ptr<astrolabe::web::WebServer> web_server;

    void stop_all() {
        if (web_server) web_server->stop();
        if (hislip) hislip->stop();
        for (auto& srv : inst_servers) {
            if (srv) srv->stop();
        }
        if (global_server) global_server->stop();
    }
};

[[nodiscard]] astrolabe::Result<std::unique_ptr<astrolabe::IRfDevice>> create_rf_device(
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

[[nodiscard]] astrolabe::Result<void> register_all_standards(astrolabe::HostEngine& engine,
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
    if (plugins_dir.empty()) return {};

    std::error_code ec;
    if (!std::filesystem::exists(plugins_dir, ec) || ec ||
        !std::filesystem::is_directory(plugins_dir, ec) || ec) {
        return astrolabe::make_error(astrolabe::ErrorCode::PluginLoadError,
                                     "Explicit --plugins-dir does not exist or is not a directory: " +
                                         plugins_dir);
    }
    auto count = engine.standards().load_external_plugins_from_dir(plugins_dir);
    if (!count) {
        return std::unexpected(count.error());
    }
    std::cout << "[Astrolabe] Loaded " << *count << " external C-ABI plugin(s)\n";
    return {};
}

[[nodiscard]] astrolabe::Result<void> start_global_tcp_server(const HostCliOptions& opts,
                                                              astrolabe::scpi::ScpiRouter& router,
                                                              HostRuntimeServers& servers) {
    if (opts.port == 0) return {};
    servers.global_server = std::make_unique<astrolabe::scpi::TcpScpiServer>(
        router, opts.bind_addr, opts.port, "GLOBAL");
    if (auto r = servers.global_server->start(); !r) {
        return astrolabe::make_error(r.error().code,
                                     "Failed to start SCPI TCP server: " + r.error().message);
    }
    if (auto r = router.register_inst(astrolabe::scpi::InstEndpointConfig{
            "GLOBAL", {}, servers.global_server->bound_port()});
        !r) {
        return astrolabe::make_error(r.error().code,
                                     "Failed to register GLOBAL endpoint: " + r.error().message);
    }
    return {};
}

[[nodiscard]] astrolabe::Result<void> start_inst_tcp_servers(const HostCliOptions& opts,
                                                             astrolabe::HostEngine& engine,
                                                             astrolabe::scpi::ScpiRouter& router,
                                                             std::vector<InstPortSpec>& inst_specs,
                                                             HostRuntimeServers& servers) {
    servers.inst_servers.reserve(inst_specs.size());
    for (auto& spec : inst_specs) {
        if (auto r = engine.bind_station(spec.inst_id, spec.channels); !r) {
            return astrolabe::make_error(r.error().code,
                                         "Failed to bind " + spec.inst_id + ": " +
                                             r.error().message);
        }
        // Register INST context BEFORE starting listener so early TCP clients never observe an
        // unregistered context, then refresh bound_port after bind().
        if (auto r = router.register_inst(
                astrolabe::scpi::InstEndpointConfig{spec.inst_id, spec.channels, spec.port});
            !r) {
            return astrolabe::make_error(r.error().code,
                                         "Failed to register " + spec.inst_id + ": " +
                                             r.error().message);
        }
        auto srv = std::make_unique<astrolabe::scpi::TcpScpiServer>(
            router, opts.bind_addr, spec.port, spec.inst_id);
        if (auto r = srv->start(); !r) {
            return astrolabe::make_error(r.error().code,
                                         "Failed to start TCP server for " + spec.inst_id +
                                             " on port " + std::to_string(spec.port) + ": " +
                                             r.error().message);
        }
        spec.port = srv->bound_port();
        if (auto r = router.register_inst(
                astrolabe::scpi::InstEndpointConfig{spec.inst_id, spec.channels, spec.port});
            !r) {
            return astrolabe::make_error(r.error().code,
                                         "Failed to update port for " + spec.inst_id + ": " +
                                             r.error().message);
        }
        servers.inst_servers.push_back(std::move(srv));
    }
    return {};
}

[[nodiscard]] astrolabe::Result<void> start_hislip_server(const HostCliOptions& opts,
                                                          astrolabe::scpi::ScpiRouter& router,
                                                          HostRuntimeServers& servers) {
    if (opts.hislip_port == 0) return {};
    servers.hislip = std::make_unique<astrolabe::scpi::HislipServer>(
        router, opts.bind_addr, opts.hislip_port);
    if (auto r = servers.hislip->start(); !r) {
        if (opts.hislip_port_explicit) {
            return astrolabe::make_error(r.error().code,
                                         "Failed to start HiSLIP server on port " +
                                             std::to_string(opts.hislip_port) + ": " +
                                             r.error().message);
        }
        std::cerr << "[Astrolabe] Note: HiSLIP disabled (" << r.error().message << ")\n";
        servers.hislip.reset();
    }
    return {};
}

[[nodiscard]] astrolabe::Result<void> start_web_server(const HostCliOptions& opts,
                                                       astrolabe::scpi::ScpiRouter& router,
                                                       HostRuntimeServers& servers) {
    if (opts.web_port == 0) return {};
    astrolabe::web::WebServerOptions wopts;
    wopts.bind_address = opts.bind_addr;
    wopts.port = opts.web_port;
    wopts.control_token = opts.web_token;
    wopts.static_root_override = opts.web_root;
    wopts.scpi_tcp_port = servers.global_server ? servers.global_server->bound_port() : 0;
    wopts.hislip_port = servers.hislip ? servers.hislip->bound_port() : 0;
    wopts.cal_db_path = opts.cal_db_path;
    servers.web_server = std::make_unique<astrolabe::web::WebServer>(router, std::move(wopts));
    if (auto r = servers.web_server->start(); !r) {
        if (opts.web_port_explicit) {
            return astrolabe::make_error(r.error().code,
                                         "Failed to start Web UI server on port " +
                                             std::to_string(opts.web_port) + ": " +
                                             r.error().message);
        }
        std::cerr << "[Astrolabe] Note: Web UI disabled (" << r.error().message << ")\n";
        servers.web_server.reset();
    }
    return {};
}

[[nodiscard]] astrolabe::Result<void> start_all_servers(const HostCliOptions& opts,
                                                        astrolabe::HostEngine& engine,
                                                        astrolabe::scpi::ScpiRouter& router,
                                                        std::vector<InstPortSpec>& inst_specs,
                                                        HostRuntimeServers& servers) {
    if (auto r = start_global_tcp_server(opts, router, servers); !r) return r;
    if (auto r = start_inst_tcp_servers(opts, engine, router, inst_specs, servers); !r) return r;
    if (auto r = start_hislip_server(opts, router, servers); !r) return r;
    return start_web_server(opts, router, servers);
}

void print_startup_banner(const HostCliOptions& opts,
                          const astrolabe::HostEngine& engine,
                          const std::vector<InstPortSpec>& inst_specs,
                          const HostRuntimeServers& servers) {
    const auto& caps = engine.device().capabilities();
    std::cout << "[Astrolabe] Host started\n"
              << "  Hardware : " << caps.model_name << " (" << caps.serial << ")\n"
              << "  SIMD/FFT : " << astrolabe::dsp::simd_backend_name() << " / "
              << astrolabe::dsp::default_fft_backend_name() << "\n"
              << "  Cal DB   : " << opts.cal_db_path << " ("
              << engine.device().active_calibration_summary() << ")\n";
    if (servers.global_server) {
        std::cout << "  SCPI TCP : TCPIP::" << opts.bind_addr << "::"
                  << servers.global_server->bound_port() << "::SOCKET (GLOBAL)\n";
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
    if (servers.hislip) {
        std::cout << "  HiSLIP   : TCPIP::" << opts.bind_addr << "::hislip0,"
                  << servers.hislip->bound_port() << "::INSTR\n";
    }
    if (servers.web_server) {
        std::cout << "  Web UI   : http://" << opts.bind_addr << ":"
                  << servers.web_server->bound_port() << "/"
                  << (!opts.web_token.empty() ? " (read-only default, token-protected control)\n"
                                              : " (read-only default)\n");
    }
    std::cout << "Press Ctrl+C to stop.\n";
    std::cout.flush();
}

[[nodiscard]] astrolabe::Result<std::unique_ptr<astrolabe::HostEngine>> build_host_engine(
    const HostCliOptions& opts) {
    auto dev_res = create_rf_device(opts);
    if (!dev_res) {
        return astrolabe::make_error(dev_res.error().code,
                                     "Error initializing RF device: " + dev_res.error().message);
    }
    auto cal_store = std::make_shared<astrolabe::SqliteCalibrationStore>(opts.cal_db_path);
    if (auto r = cal_store->initialize(); !r) {
        return astrolabe::make_error(r.error().code,
                                     "Failed to initialize calibration DB: " + r.error().message);
    }
    auto engine = std::make_unique<astrolabe::HostEngine>(std::move(*dev_res), std::move(cal_store));
    if (auto r = register_all_standards(*engine, opts.plugins_dir); !r) {
        return astrolabe::make_error(r.error().code,
                                     "Failed to register standards: " + r.error().message);
    }
    if (auto r = engine->initialize(); !r) {
        return astrolabe::make_error(r.error().code,
                                     "Failed to initialize HostEngine: " + r.error().message);
    }
    return engine;
}

int run_host_server_loop(const HostCliOptions& opts,
                         astrolabe::HostEngine& engine,
                         std::vector<InstPortSpec>& inst_specs) {
    // Install signal handlers before starting network listeners so early SIGINT/SIGTERM
    // triggers orderly shutdown and SIGPIPE cannot terminate the process during startup.
    install_signal_handlers();

    astrolabe::scpi::ScpiRouter router(engine);
    HostRuntimeServers servers;
    if (auto r = start_all_servers(opts, engine, router, inst_specs, servers); !r) {
        std::cerr << r.error().message << "\n";
        servers.stop_all();
        return 1;
    }

    print_startup_banner(opts, engine, inst_specs, servers);
    while (g_stop_requested == 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    std::cout << "\n[Astrolabe] Shutting down...\n";
    servers.stop_all();
    if (auto r = engine.stop_tx(); !r) {
        std::cerr << "[Astrolabe] Warning during TX shutdown: " << r.error().message << "\n";
    }
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    auto opts_res = astrolabe::host_cli::parse_host_cli_args(argc, argv);
    if (!opts_res) {
        std::cerr << opts_res.error().message << "\n";
        astrolabe::host_cli::print_host_usage();
        return 1;
    }
    const HostCliOptions opts = std::move(*opts_res);
    if (opts.show_help) {
        astrolabe::host_cli::print_host_usage();
        return 0;
    }

    auto engine_res = build_host_engine(opts);
    if (!engine_res) {
        std::cerr << engine_res.error().message << "\n";
        return 1;
    }
    auto& engine = **engine_res;

    auto specs_res = astrolabe::host_cli::resolve_inst_specs(
        opts, engine.device().capabilities().num_rx_channels);
    if (!specs_res) {
        std::cerr << "Failed to resolve INST endpoints: " << specs_res.error().message << "\n";
        return 1;
    }
    auto inst_specs = std::move(*specs_res);
    return run_host_server_loop(opts, engine, inst_specs);
}
