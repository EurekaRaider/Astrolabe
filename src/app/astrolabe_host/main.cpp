#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/core/host_engine.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/scpi/hislip_server.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/scpi/visa_transport.hpp>
#include <astrolabe/standards/bluetooth/bt_module.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>
#include <astrolabe/standards/wifi/wifi_module.hpp>

#ifdef ASTROLABE_UHD_ENABLED
#include <astrolabe/hal/uhd/uhd_rf_device.hpp>
#endif

#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

namespace {

std::atomic<bool> g_stop_requested{false};

void signal_handler(int) {
    g_stop_requested.store(true, std::memory_order_release);
}

void print_usage() {
    std::cout
        << "Astrolabe SDR Manufacturing RF Test Host (v1.0.0)\n"
        << "Usage: astrolabe-host [options]\n"
        << "  --bind <ip>          Bind IPv4 address (default: 127.0.0.1)\n"
        << "  --port <port>        SCPI TCP Raw Socket port (default: 5025)\n"
        << "  --hislip-port <port> VISA HiSLIP 1.1 TCP port (default: 4880, 0=disable)\n"
        << "  --device <spec>      virtual:x410 | virtual:b200 | uhd:<args> (default: virtual:x410)\n"
        << "  --cal-db <path>      SQLite calibration database path (default: ./astrolabe_cal.db)\n"
        << "  --plugins-dir <dir>  External C-ABI standard plugins directory\n"
        << "  --loopback           Enable virtual TX-to-RX RF loopback (virtual devices only)\n"
        << "  --help               Show this help\n";
}

} // namespace

int main(int argc, char** argv) {
    std::string bind_addr = "127.0.0.1";
    std::uint16_t port = 5025;
    std::uint16_t hislip_port = 4880;
    std::string device_spec = "virtual:x410";
    std::string cal_db_path = "./astrolabe_cal.db";
    std::string plugins_dir;
    bool virtual_loopback = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        } else if (arg == "--bind" && i + 1 < argc) {
            bind_addr = argv[++i];
        } else if (arg == "--port" && i + 1 < argc) {
            port = static_cast<std::uint16_t>(std::stoi(argv[++i]));
        } else if (arg == "--hislip-port" && i + 1 < argc) {
            hislip_port = static_cast<std::uint16_t>(std::stoi(argv[++i]));
        } else if (arg == "--device" && i + 1 < argc) {
            device_spec = argv[++i];
        } else if (arg == "--cal-db" && i + 1 < argc) {
            cal_db_path = argv[++i];
        } else if (arg == "--plugins-dir" && i + 1 < argc) {
            plugins_dir = argv[++i];
        } else if (arg == "--loopback") {
            virtual_loopback = true;
        } else {
            std::cerr << "Unknown argument: " << arg << "\n";
            print_usage();
            return 1;
        }
    }

    // 1. Instantiate selected hardware backend (HAL)
    std::unique_ptr<astrolabe::IRfDevice> device;
    if (device_spec == "virtual:x410" || device_spec == "virtual:b200") {
        const auto prof = (device_spec == "virtual:b200")
                              ? astrolabe::hal::VirtualUsrpProfile::B200
                              : astrolabe::hal::VirtualUsrpProfile::X410;
        const std::string sn = (device_spec == "virtual:b200") ? "SIM-B200-0001" : "SIM-X410-0001";
        auto vdev = std::make_unique<astrolabe::hal::VirtualRfDevice>(prof, sn);
        if (virtual_loopback) {
            vdev->set_tx_loopback(true);
        }
        device = std::move(vdev);
    } else if (device_spec.rfind("uhd:", 0) == 0) {
#ifdef ASTROLABE_UHD_ENABLED
        auto uhd_res = astrolabe::hal::UhdRfDevice::open(device_spec.substr(4));
        if (!uhd_res) {
            std::cerr << "Error opening UHD device: " << uhd_res.error().message << "\n";
            return 1;
        }
        device = std::move(*uhd_res);
#else
        std::cerr << "Error: Built without UHD support. Reconfigure with -DASTROLABE_ENABLE_UHD=ON\n";
        return 1;
#endif
    } else {
        std::cerr << "Unknown --device spec: " << device_spec << "\n";
        return 1;
    }

    // 2. Initialize SQLite3 WAL calibration store
    auto cal_store = std::make_shared<astrolabe::SqliteCalibrationStore>(cal_db_path);
    if (auto r = cal_store->initialize(); !r) {
        std::cerr << "Failed to initialize calibration DB: " << r.error().message << "\n";
        return 1;
    }

    // 3. Build HostEngine & register built-in + external standard modules
    astrolabe::HostEngine engine(std::move(device), std::move(cal_store));
    if (auto r = engine.standards().register_module(astrolabe::standards::create_gprf_module());
        !r) {
        std::cerr << "Failed to register GPRF module: " << r.error().message << "\n";
        return 1;
    }
    if (auto r = engine.standards().register_module(astrolabe::standards::create_bluetooth_module());
        !r) {
        std::cerr << "Failed to register Bluetooth module: " << r.error().message << "\n";
        return 1;
    }
    if (auto r = engine.standards().register_module(astrolabe::standards::create_wifi_module());
        !r) {
        std::cerr << "Failed to register Wi-Fi module: " << r.error().message << "\n";
        return 1;
    }
    if (!plugins_dir.empty()) {
        auto count = engine.standards().load_external_plugins_from_dir(plugins_dir);
        if (!count) {
            std::cerr << "Warning: external plugin load error: " << count.error().message << "\n";
        } else {
            std::cout << "[Astrolabe] Loaded " << *count << " external C-ABI plugin(s)\n";
        }
    }

    if (auto r = engine.initialize(); !r) {
        std::cerr << "Failed to initialize HostEngine: " << r.error().message << "\n";
        return 1;
    }

    // 4. Start VISA-compatible SCPI TCP Raw Socket + optional HiSLIP 1.1 server
    astrolabe::scpi::ScpiRouter router(engine);
    astrolabe::scpi::TcpScpiServer server(router, bind_addr, port);
    if (auto r = server.start(); !r) {
        std::cerr << "Failed to start SCPI TCP server: " << r.error().message << "\n";
        return 1;
    }

    std::unique_ptr<astrolabe::scpi::HislipServer> hislip;
    if (hislip_port > 0) {
        hislip = std::make_unique<astrolabe::scpi::HislipServer>(router, bind_addr, hislip_port);
        if (auto r = hislip->start(); !r) {
            std::cerr << "[Astrolabe] Note: HiSLIP disabled (" << r.error().message << ")\n";
            hislip.reset();
        }
    }

    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    const auto& caps = engine.device().capabilities();
    std::cout << "[Astrolabe] Host started\n"
              << "  Hardware : " << caps.model_name << " (" << caps.serial << ")\n"
              << "  SIMD     : " << astrolabe::dsp::simd_backend_name() << "\n"
              << "  Cal DB   : " << cal_db_path << " (" << engine.device().active_calibration_summary()
              << ")\n"
              << "  SCPI TCP : TCPIP::" << bind_addr << "::" << server.bound_port() << "::SOCKET\n";
    if (hislip) {
        std::cout << "  HiSLIP   : TCPIP::" << bind_addr << "::hislip0," << hislip->bound_port()
                  << "::INSTR\n";
    }
    std::cout << "Press Ctrl+C to stop.\n";
    std::cout.flush();

    while (!g_stop_requested.load(std::memory_order_acquire)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    std::cout << "\n[Astrolabe] Shutting down...\n";
    if (hislip) hislip->stop();
    server.stop();
    return 0;
}
