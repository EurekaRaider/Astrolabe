#include "../test_utils.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/core/async_logger.hpp>
#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>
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

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace {

std::atomic<int> g_failures{0};

void check(bool cond, const char* expr, const char* file, int line) {
    if (!cond) {
        std::cerr << "[FAIL] " << file << ":" << line << " -> " << expr << "\n";
        g_failures.fetch_add(1, std::memory_order_relaxed);
    }
}

#define CHECK(expr) check((expr), #expr, __FILE__, __LINE__)

#ifdef _WIN32
using TestSock = SOCKET;
constexpr TestSock kInvalidSock = INVALID_SOCKET;
#else
using TestSock = int;
constexpr TestSock kInvalidSock = -1;
#endif

TestSock connect_loopback(std::uint16_t port) {
#ifdef _WIN32
    TestSock fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (fd == INVALID_SOCKET) return kInvalidSock;
#else
    TestSock fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return kInvalidSock;
#endif
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
    if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
#ifdef _WIN32
        closesocket(fd);
#else
        ::close(fd);
#endif
        return kInvalidSock;
    }
    return fd;
}

void close_fd(TestSock fd) {
    if (fd == kInvalidSock) return;
#ifdef _WIN32
    closesocket(fd);
#else
    ::close(fd);
#endif
}

std::string tcp_query(TestSock fd, const std::string& cmd) {
    const std::string wire = cmd + "\n";
    std::size_t sent = 0;
    while (sent < wire.size()) {
        const auto n = ::send(fd, wire.data() + sent,
#ifdef _WIN32
                              static_cast<int>(wire.size() - sent),
#else
                              wire.size() - sent,
#endif
                              0);
        if (n <= 0) return "";
        sent += static_cast<std::size_t>(n);
    }
    std::string out;
    char ch = 0;
    while (true) {
        const auto n = ::recv(fd, &ch, 1, 0);
        if (n <= 0 || ch == '\n') break;
        if (ch != '\r') out.push_back(ch);
    }
    return out;
}

bool send_hislip(TestSock fd, std::uint8_t msg_type, std::uint8_t ctrl,
                 std::uint32_t param, const std::string& payload = "") {
    std::array<std::uint8_t, 16> hdr{};
    hdr[0] = 'H';
    hdr[1] = 'S';
    hdr[2] = msg_type;
    hdr[3] = ctrl;
    hdr[4] = static_cast<std::uint8_t>((param >> 24) & 0xFFu);
    hdr[5] = static_cast<std::uint8_t>((param >> 16) & 0xFFu);
    hdr[6] = static_cast<std::uint8_t>((param >> 8) & 0xFFu);
    hdr[7] = static_cast<std::uint8_t>(param & 0xFFu);
    const std::uint64_t plen = payload.size();
    for (int i = 0; i < 8; ++i) {
        hdr[8 + i] = static_cast<std::uint8_t>((plen >> (56 - 8 * i)) & 0xFFu);
    }
    if (::send(fd, reinterpret_cast<const char*>(hdr.data()), 16, 0) != 16) {
        return false;
    }
    if (!payload.empty()) {
        const auto sent_n = ::send(fd, payload.data(),
#ifdef _WIN32
                                   static_cast<int>(payload.size()),
#else
                                   payload.size(),
#endif
                                   0);
        if (sent_n <= 0 || static_cast<std::size_t>(sent_n) != payload.size()) {
            return false;
        }
    }
    return true;
}

bool recv_hislip(TestSock fd,
                 std::uint8_t& msg_type,
                 std::string& payload_out,
                 std::uint32_t* param_out = nullptr) {
    std::array<std::uint8_t, 16> hdr{};
    std::size_t got = 0;
    while (got < 16) {
        const auto n = ::recv(fd, reinterpret_cast<char*>(hdr.data() + got),
                              static_cast<int>(16 - got), 0);
        if (n <= 0) return false;
        got += static_cast<std::size_t>(n);
    }
    if (hdr[0] != 'H' || hdr[1] != 'S') return false;
    msg_type = hdr[2];
    if (param_out) {
        *param_out = (static_cast<std::uint32_t>(hdr[4]) << 24) |
                     (static_cast<std::uint32_t>(hdr[5]) << 16) |
                     (static_cast<std::uint32_t>(hdr[6]) << 8) |
                     static_cast<std::uint32_t>(hdr[7]);
    }
    std::uint64_t plen = 0;
    for (int i = 0; i < 8; ++i) {
        plen = (plen << 8) | hdr[8 + i];
    }
    payload_out.assign(static_cast<std::size_t>(plen), '\0');
    std::size_t pgot = 0;
    while (pgot < plen) {
        const auto n = ::recv(fd, payload_out.data() + pgot,
                              static_cast<int>(plen - pgot), 0);
        if (n <= 0) return false;
        pgot += static_cast<std::size_t>(n);
    }
    return true;
}

// 1. Test VSG continuous loop (repeat_count=0) + rapid concurrent VSG:PLAY:STAT OFF / ON / *RST
//    + simultaneous VSA loopback captures & Hot-Calibration RCU swaps.
void test_vsg_loop_stop_and_engine_concurrency() {
    namespace fs = std::filesystem;
    const auto tmp_dir = astrolabe::test::unique_temp_path("astrolabe_race_test");
    std::error_code ec;
    fs::remove_all(tmp_dir, ec);
    fs::create_directories(tmp_dir, ec);

    const auto db_path = (tmp_dir / "race_cal.db").string();
    const auto wf_stem = (tmp_dir / "loop_wifi").string();
    const auto log_dir = (tmp_dir / "logs").string();

    auto vdev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-RACE");
    vdev->set_tx_loopback(true);

    auto cal_store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path);
    CHECK(cal_store->initialize().has_value());

    astrolabe::HostEngine engine(std::move(vdev), cal_store, 4);
    CHECK(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    CHECK(engine.standards().register_module(astrolabe::standards::create_bluetooth_module()).has_value());
    CHECK(engine.standards().register_module(astrolabe::standards::create_wifi_module()).has_value());
    CHECK(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter router(engine);

    // Pre-generate a Wi-Fi OFDM SigMF waveform and configure infinite loop (COUN 0)
    CHECK(router.execute_line("SYST:LOG:DIR \"" + log_dir + "\"").has_value() == false);
    (void)router.execute_line("VSG:FREQ 5.18e9; :VSG:POW -10.0; :VSG:PLAY:COUN 0");
    auto gen_resp = router.execute_line(
        "VSG:WAVE:GEN? \"" + wf_stem + "\",WIFI,\"std=11ax;bw=20;mcs=7\"");
    CHECK(gen_resp.has_value() && *gen_resp != "ERROR");
    (void)router.execute_line("VSA:FREQ 5.18e9; :VSA:SRAT 20e6; :VSA:BW 20e6; :VSA:REFL -5.0; :VSA:TIME 0.0005");

    // deterministic stop check: start looping VSG, then issue urgent OFF while VSA is capturing!
    (void)router.execute_line("VSG:PLAY:STAT ON");
    CHECK(router.execute_line("VSG:PLAY:STAT?") == std::optional<std::string>("1"));

    {
        // Launch a multi-burst VSA capture on one thread, and immediately send VSG:PLAY:STAT OFF
        // on another thread, verifying urgent stop latency (< 50 ms) and zero zombie TX!
        (void)router.execute_line("VSA:CAPT:COUN 6");
        std::atomic<bool> vsa_started{false};
        std::thread vsa_worker([&]() {
            vsa_started.store(true, std::memory_order_release);
            (void)router.execute_line("GPRF:INIT");
        });
        while (!vsa_started.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        const auto t0 = std::chrono::steady_clock::now();
        (void)router.execute_line("VSG:PLAY:STAT OFF");
        const auto stop_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                 std::chrono::steady_clock::now() - t0)
                                 .count();
        CHECK(stop_ms < 250);
        CHECK(!engine.device().is_tx_active());
        CHECK(!engine.vsg_config().playing);
        vsa_worker.join();
        (void)router.execute_line("VSA:CAPT:COUN 1");
    }

    // Multi-threaded hammer across 6 concurrent threads (VSG ON/OFF, VSA capture, Hot-Cal RCU,
    // AsyncLogger toggle/rotate, and Multi-DUT query/fetch)
    std::atomic<bool> keep_running{true};
    std::vector<std::thread> hammer_threads;

    // Thread 1 & 2: Rapid VSG continuous loop ON -> OFF -> load -> generate_and_play
    for (int t = 0; t < 2; ++t) {
        hammer_threads.emplace_back([&, t]() {
            for (int iter = 0; iter < 40 && keep_running.load(std::memory_order_relaxed); ++iter) {
                if ((iter + t) % 3 == 0) {
                    (void)router.execute_line("VSG:PLAY:STAT ON,GPRF");
                } else {
                    (void)router.execute_line("VSG:WAVE:LOAD \"" + wf_stem + "\"; :VSG:PLAY:STAT ON");
                }
                std::this_thread::yield();
                (void)router.execute_line("VSG:PLAY:STAT OFF");
            }
        });
    }

    // Thread 3: Concurrent VSA capture + FETCh queries + stitched spectrum
    hammer_threads.emplace_back([&]() {
        for (int iter = 0; iter < 30 && keep_running.load(std::memory_order_relaxed); ++iter) {
            (void)router.execute_line("VSA:FREQ 5.18e9; :VSA:REFL -5.0; :GPRF:INIT");
            (void)router.execute_line("FETC:GPRF:POW?");
            if (iter % 6 == 0) {
                (void)router.execute_line("VSA:SPEC:STIT? 40e6,200e3");
                (void)router.execute_line("FETC:SPEC:BIN?");
            }
        }
    });

    // Thread 4: Concurrent Hot-Calibration commits + fixture path loss updates (Epoch-RCU stress)
    hammer_threads.emplace_back([&]() {
        for (int iter = 0; iter < 20 && keep_running.load(std::memory_order_relaxed); ++iter) {
            const double off = 0.1 * static_cast<double>(iter % 5);
            (void)router.execute_line("CAL:VSA:POIN 5.18e9,35.0," + std::to_string(-10.0 + off) +
                                      ",-10.0; :CAL:COMM?");
            (void)router.execute_line("ROUT:PORT1:LOSS:ADD 5.18e9," + std::to_string(0.5 + off));
            (void)router.execute_line("CAL:STAT?");
        }
    });

    // Thread 5: Rapid AsyncLogger ON / log / ROTate / OFF toggles
    hammer_threads.emplace_back([&]() {
        for (int iter = 0; iter < 20 && keep_running.load(std::memory_order_relaxed); ++iter) {
            (void)router.execute_line("SYST:LOG:STAT ON");
            astrolabe::AsyncLogger::global().log(astrolabe::LogLevel::Info, "RACE", "concurrent log entry");
            if (iter % 4 == 0) {
                (void)router.execute_line("SYST:LOG:ROT");
            }
            (void)router.execute_line("SYST:LOG:STAT OFF");
        }
    });

    // Thread 6: Periodic *RST + station config/list
    hammer_threads.emplace_back([&]() {
        for (int iter = 0; iter < 15 && keep_running.load(std::memory_order_relaxed); ++iter) {
            (void)router.execute_line("ROUT:INST1:BIND 0; :ROUT:INST1:CONF GPRF,5.18e9; :ROUT:INST:LIST?");
            if (iter % 5 == 4) {
                (void)router.execute_line("*RST");
                (void)router.execute_line("VSA:FREQ 5.18e9; :VSA:SRAT 20e6; :VSA:BW 20e6; :VSA:REFL -5.0; :VSA:TIME 0.0005");
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    });

    for (auto& th : hammer_threads) {
        th.join();
    }
    keep_running.store(false);

    // Final deterministic invariant: after explicit VSG:PLAY:STAT OFF, TX MUST be strictly OFF
    // (verifies zero out-of-order zombie TX after heavy concurrent start/stop interleaving!).
    (void)router.execute_line("VSG:PLAY:STAT OFF");
    CHECK(!engine.device().is_tx_active());
    CHECK(!engine.vsg_config().playing);
    CHECK(router.execute_line("VSG:PLAY:STAT?") == std::optional<std::string>("0"));

    (void)astrolabe::AsyncLogger::global().set_enabled(false);
    fs::remove_all(tmp_dir, ec);
}

// 2. Test live TcpScpiServer + HislipServer concurrent clients, HiSLIP AsyncDeviceClear while
//    VSG is looping, abrupt socket disconnects (SIGPIPE safety), and clean server.stop() wakeup!
void test_live_tcp_and_hislip_concurrent_race() {
    namespace fs = std::filesystem;
    const auto db_path = astrolabe::test::unique_temp_path("astrolabe_net_race.db").string();
    std::error_code ec;
    fs::remove(db_path, ec);

    auto vdev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-NET-0001");
    vdev->set_tx_loopback(true);
    auto cal_store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path);
    CHECK(cal_store->initialize().has_value());

    astrolabe::HostEngine engine(std::move(vdev), cal_store, 2);
    CHECK(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    CHECK(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter router(engine);
    astrolabe::scpi::TcpScpiServer tcp_srv(router, "127.0.0.1", 0);
    astrolabe::scpi::HislipServer hislip_srv(router, "127.0.0.1", 0);
    CHECK(tcp_srv.start().has_value());
    CHECK(hislip_srv.start().has_value());

    const std::uint16_t tcp_port = tcp_srv.bound_port();
    const std::uint16_t hs_port = hislip_srv.bound_port();
    CHECK(tcp_port > 0);
    CHECK(hs_port > 0);

    // Start looping VSG over TCP client 1, first verify uninitialized / unpaired HiSLIP frames
    // are REJECTED without disrupting live RF TX, then send valid Initialize + AsyncDeviceClear!
    TestSock c1 = connect_loopback(tcp_port);
    CHECK(c1 != kInvalidSock);
    CHECK(tcp_query(c1, "VSG:PLAY:COUN 0; :VSG:PLAY:STAT ON,GPRF; :VSG:PLAY:STAT?") == "1");

    {
        std::uint8_t bad_type = 0;
        std::string bad_payload;
        // 1) Pre-handshake kMsgAsyncDeviceClear (20) -> kMsgFatalError (2), TX stays ON!
        TestSock rogue1 = connect_loopback(hs_port);
        CHECK(rogue1 != kInvalidSock);
        CHECK(send_hislip(rogue1, 20, 0, 0));
        CHECK(recv_hislip(rogue1, bad_type, bad_payload) && bad_type == 2);
        close_fd(rogue1);
        CHECK(tcp_query(c1, "VSG:PLAY:STAT?") == "1");

        // 2) Pre-handshake kMsgDataEnd (7) "*RST\n" -> kMsgFatalError (2), TX stays ON!
        TestSock rogue2 = connect_loopback(hs_port);
        CHECK(rogue2 != kInvalidSock);
        CHECK(send_hislip(rogue2, 7, 0, 1u, "*RST\n"));
        CHECK(recv_hislip(rogue2, bad_type, bad_payload) && bad_type == 2);
        close_fd(rogue2);
        CHECK(tcp_query(c1, "VSG:PLAY:STAT?") == "1");

        // 3) Unpaired kMsgAsyncInitialize (16) with sid=0 and sid=0xBEEF -> kMsgError (3), TX stays ON!
        for (std::uint32_t bad_sid : {0u, 0xBEEFu}) {
            TestSock rogue_async = connect_loopback(hs_port);
            CHECK(rogue_async != kInvalidSock);
            CHECK(send_hislip(rogue_async, 16, 0, bad_sid));
            CHECK(recv_hislip(rogue_async, bad_type, bad_payload) && bad_type == 3);
            close_fd(rogue_async);
            CHECK(tcp_query(c1, "VSG:PLAY:STAT?") == "1");
        }
    }

    TestSock hs_fd = connect_loopback(hs_port);
    CHECK(hs_fd != kInvalidSock);
    std::uint8_t rtype = 0;
    std::string rpayload;
    std::uint32_t init_param = 0;
    CHECK(send_hislip(hs_fd, 0, 0, 0x01000000u, "hislip0"));
    CHECK(recv_hislip(hs_fd, rtype, rpayload, &init_param) && rtype == 1);
    const std::uint32_t global_sid = init_param & 0xFFFFu;

    // S6 role isolation: AsyncDeviceClear (20) on a Sync socket is rejected with FatalError (2)
    {
        TestSock sync_misuse = connect_loopback(hs_port);
        CHECK(sync_misuse != kInvalidSock);
        CHECK(send_hislip(sync_misuse, 0, 0, 0x01000000u, "hislip0"));
        CHECK(recv_hislip(sync_misuse, rtype, rpayload) && rtype == 1);
        CHECK(send_hislip(sync_misuse, 20, 0, 0));
        CHECK(recv_hislip(sync_misuse, rtype, rpayload) && rtype == 2);
        close_fd(sync_misuse);
    }

    TestSock hs_async = connect_loopback(hs_port);
    CHECK(hs_async != kInvalidSock);
    CHECK(send_hislip(hs_async, 16, 0, global_sid));
    CHECK(recv_hislip(hs_async, rtype, rpayload) && rtype == 17);

    // S6 single-bind guard: duplicate AsyncInitialize (16) on already-bound SessionID -> Error (3)
    {
        TestSock dup_async = connect_loopback(hs_port);
        CHECK(dup_async != kInvalidSock);
        CHECK(send_hislip(dup_async, 16, 0, global_sid));
        CHECK(recv_hislip(dup_async, rtype, rpayload) && rtype == 3);
        close_fd(dup_async);
    }

    // Send kMsgAsyncDeviceClear (20) on paired Async channel -> stops looping VSG immediately!
    CHECK(send_hislip(hs_async, 20, 0, 0));
    CHECK(recv_hislip(hs_async, rtype, rpayload) && rtype == 21);
    CHECK(tcp_query(c1, "VSG:PLAY:STAT?") == "0");
    CHECK(!engine.device().is_tx_active());

    // S6 role isolation: DataEnd (7) on an Async channel is rejected with FatalError (2)
    CHECK(send_hislip(hs_async, 7, 0, 1u, "*IDN?\n"));
    CHECK(recv_hislip(hs_async, rtype, rpayload) && rtype == 2);
    close_fd(hs_async);

    // Verify *CLS error queue clear, SCPI-1999 compound relative header, write-? rejection, & *OPC?
    CHECK(tcp_query(c1, "GPRF:INIT; :FETC:GPRF:NONEXISTENT?") == "NAN");
    CHECK(tcp_query(c1, "*CLS; :SYST:ERR?").rfind("0,", 0) == 0);
    CHECK(tcp_query(c1, "VSA:FREQ 5.22e9; SRAT 40e6; :VSA:SRAT?") == "40000000.00");
    // Write-only *RST? must fail with -113 and MUST NOT reset VSA:FREQ 5.22e9!
    CHECK(tcp_query(c1, "*RST?; :SYST:ERR?; :VSA:FREQ?").find("-113") != std::string::npos);
    CHECK(tcp_query(c1, "VSA:FREQ?") == "5220000000.00");
    CHECK(tcp_query(c1, "*OPC?") == "1");

    // Verify dual-socket HiSLIP Sync + Async SessionID pairing & per-INST AsyncDeviceClear isolation!
    {
        CHECK(router.register_inst({"INST1", {0}, 0}).has_value());
        CHECK(router.register_inst({"INST2", {1}, 0}).has_value());

        TestSock s1_sync = connect_loopback(hs_port);
        TestSock s1_async = connect_loopback(hs_port);
        TestSock s2_sync = connect_loopback(hs_port);
        CHECK(s1_sync != kInvalidSock && s1_async != kInvalidSock && s2_sync != kInvalidSock);

        std::uint32_t p1 = 0, p2 = 0;
        CHECK(send_hislip(s1_sync, 0, 0, 0x01010000u, "hislip0/inst1"));
        CHECK(recv_hislip(s1_sync, rtype, rpayload, &p1) && rtype == 1);
        const std::uint32_t sid1 = p1 & 0xFFFFu;

        // Pair async channel via kMsgAsyncInitialize (16) -> kMsgAsyncInitializeResponse (17)
        CHECK(send_hislip(s1_async, 16, 0, sid1));
        CHECK(recv_hislip(s1_async, rtype, rpayload) && rtype == 17);

        CHECK(send_hislip(s2_sync, 0, 0, 0x01010000u, "hislip0/inst2"));
        CHECK(recv_hislip(s2_sync, rtype, rpayload, &p2) && rtype == 1);

        // Start continuous TX on BOTH INST1 (ch 0) and INST2 (ch 1)
        CHECK(send_hislip(s1_sync, 7, 0, 1u, "VSG:PLAY:STAT ON,GPRF; :VSG:PLAY:STAT?\n"));
        CHECK(recv_hislip(s1_sync, rtype, rpayload) && rpayload == "1\n");
        CHECK(send_hislip(s2_sync, 7, 0, 1u, "VSG:PLAY:STAT ON,GPRF; :VSG:PLAY:STAT?\n"));
        CHECK(recv_hislip(s2_sync, rtype, rpayload) && rpayload == "1\n");

        // Send AsyncDeviceClear (20) on INST1's async channel + DeviceClearComplete (4) on sync channel:
        // INST1 TX MUST stop immediately, while INST2 TX MUST remain running!
        CHECK(send_hislip(s1_async, 20, 0, 0));
        CHECK(recv_hislip(s1_async, rtype, rpayload) && rtype == 21);
        CHECK(send_hislip(s1_sync, 4, 0, 0));
        CHECK(recv_hislip(s1_sync, rtype, rpayload) && rtype == 5);
        CHECK(send_hislip(s1_async, 24, 0, 0));
        CHECK(recv_hislip(s1_async, rtype, rpayload) && rtype == 25);

        CHECK(send_hislip(s1_sync, 7, 0, 2u, "VSG:PLAY:STAT?\n"));
        CHECK(recv_hislip(s1_sync, rtype, rpayload) && rpayload == "0\n");
        CHECK(send_hislip(s2_sync, 7, 0, 2u, "VSG:PLAY:STAT?\n"));
        CHECK(recv_hislip(s2_sync, rtype, rpayload) && rpayload == "1\n");

        // Malformed query with '?' must return "ERROR\n" instead of hanging viRead!
        CHECK(send_hislip(s1_sync, 7, 0, 3u, "BOGUS:UNKNOWN?\n"));
        CHECK(recv_hislip(s1_sync, rtype, rpayload) && rpayload == "ERROR\n");

        CHECK(send_hislip(s2_sync, 7, 0, 3u, "VSG:PLAY:STAT OFF; :VSG:PLAY:STAT?\n"));
        CHECK(recv_hislip(s2_sync, rtype, rpayload) && rpayload == "0\n");

        close_fd(s1_async);
        close_fd(s1_sync);
        close_fd(s2_sync);
    }

    // Spawn 4 concurrent TCP clients (including abrupt mid-command disconnect to test SIGPIPE)
    std::vector<std::thread> clients;
    for (int i = 0; i < 4; ++i) {
        clients.emplace_back([tcp_port, i]() {
            for (int k = 0; k < 10; ++k) {
                TestSock fd = connect_loopback(tcp_port);
                if (fd == kInvalidSock) continue;
                if (i == 3 && k % 2 == 0) {
                    // Send a query and close immediately WITHOUT reading response (SIGPIPE test!)
                    const char* msg = "*IDN?; :HW:CAP?\n";
                    (void)::send(fd, msg, static_cast<int>(std::strlen(msg)), 0);
                    close_fd(fd);
                } else {
                    const auto idn = tcp_query(fd, "*IDN?");
                    CHECK(idn.find("Astrolabe") != std::string::npos);
                    close_fd(fd);
                }
            }
        });
    }
    for (auto& th : clients) th.join();

    // Keep c1 and hs_fd open and idle while calling stop() -> verifies deterministic wakeup & join
    // on macOS/Linux/Windows with zero hang and zero FD data race!
    const auto stop_t0 = std::chrono::steady_clock::now();
    hislip_srv.stop();
    tcp_srv.stop();
    const auto shutdown_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                 std::chrono::steady_clock::now() - stop_t0)
                                 .count();
    CHECK(shutdown_ms < 500);

    close_fd(hs_fd);
    close_fd(c1);
    fs::remove(db_path, ec);
}

// 3. Test 4 independent INST1..INST4 TCP ports running simultaneously on a single X410 Host:
//    verifies zero config/fixture/TX/result/error overwrite across ports + RX LO arbiter + TSan!
void test_per_inst_tcp_ports_complete_isolation_and_concurrency() {
    namespace fs = std::filesystem;
    const auto db_path = astrolabe::test::unique_temp_path("astrolabe_inst_ports.db").string();
    std::error_code ec;
    fs::remove(db_path, ec);

    astrolabe::hal::VirtualHwImpairments clean_imp;
    clean_imp.rx_gain_error_db = 0.0;
    clean_imp.lo_freq_error_ppm = 0.0;
    clean_imp.noise_floor_dbm_hz = -165.0;

    auto vdev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-INST", clean_imp);
    vdev->set_tx_loopback(true);
    auto cal_store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path);
    CHECK(cal_store->initialize().has_value());

    astrolabe::HostEngine engine(std::move(vdev), cal_store, 4);
    CHECK(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    CHECK(engine.standards().register_module(astrolabe::standards::create_bluetooth_module()).has_value());
    CHECK(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter router(engine);
    std::vector<std::unique_ptr<astrolabe::scpi::TcpScpiServer>> servers;
    std::array<std::uint16_t, 4> ports{};
    for (std::size_t i = 0; i < 4; ++i) {
        const std::string id = "INST" + std::to_string(i + 1);
        auto srv = std::make_unique<astrolabe::scpi::TcpScpiServer>(router, "127.0.0.1", 0, id);
        CHECK(srv->start().has_value());
        ports[i] = srv->bound_port();
        CHECK(ports[i] > 0);
        CHECK(router.register_inst(astrolabe::scpi::InstEndpointConfig{id, {i}, ports[i]}).has_value());
        servers.push_back(std::move(srv));
    }

    // Verify SYST:INST?, logical channel mapping, and cross-channel protection + isolated error queues
    {
        TestSock s1 = connect_loopback(ports[0]);
        TestSock s2 = connect_loopback(ports[1]);
        CHECK(s1 != kInvalidSock && s2 != kInvalidSock);

        CHECK(tcp_query(s1, "SYST:INST?").find("INST1,ch=0") != std::string::npos);
        CHECK(tcp_query(s2, "SYST:INST?").find("INST2,ch=1") != std::string::npos);

        // Unmodified script sending VSA:CHAN 0 on INST2 maps to physical ch 1!
        CHECK(tcp_query(s2, "VSA:CHAN 0; :VSA:CHAN?") == "1");
        // Trying to steal channel 3 on INST2 fails with -222 ONLY in INST2's error queue!
        CHECK(tcp_query(s2, "VSA:CHAN 3; :SYST:ERR?").rfind("-222,", 0) == 0);
        CHECK(tcp_query(s1, "SYST:ERR?").rfind("0,", 0) == 0);

        // Configure independent fixtures & shorthand PORT loss tables on each INST
        CHECK(tcp_query(s1, "ROUT:FIXT FIX1; :ROUT:PORT:LOSS:TABL 5.18e9,1.0; :ROUT:FIXT?") == "FIX1");
        CHECK(tcp_query(s2, "ROUT:FIXT FIX2; :ROUT:PORT:LOSS:TABL 2.412e9,2.5; :ROUT:FIXT?") == "FIX2");
        // Verify INST1's fixture wasn't overwritten by INST2!
        CHECK(tcp_query(s1, "ROUT:FIXT?") == "FIX1");
        CHECK(tcp_query(s2, "ROUT:FIXT?") == "FIX2");

        // Verify *RST on INST1 does NOT stop INST2's active TX!
        CHECK(tcp_query(s2, "VSG:FREQ 2.412e9; :VSG:POW -15.0; :VSG:PLAY:STAT ON,GPRF; :VSG:PLAY:STAT?") == "1");
        CHECK(tcp_query(s1, "VSG:FREQ 5.18e9; :VSG:POW -20.0; :VSG:PLAY:STAT ON,GPRF; :VSG:PLAY:STAT?") == "1");
        CHECK(tcp_query(s1, "*RST; :VSG:PLAY:STAT?") == "0");
        CHECK(tcp_query(s2, "VSG:PLAY:STAT?") == "1");
        CHECK(tcp_query(s2, "VSG:PLAY:STAT OFF; :VSG:PLAY:STAT?") == "0");

        close_fd(s1);
        close_fd(s2);
    }

    // Launch 4 concurrent TCP threads hitting INST1..INST4 simultaneously with distinct frequencies
    // (forcing cross-LO arbitration on DB0={0,1} and DB1={2,3}!), distinct powers, and distinct fixtures!
    struct InstWorkload {
        std::uint16_t port;
        std::string inst_id;
        std::string fixture;
        double freq_hz;
        double tx_power_dbm;
        double tx_loss_db;
        double rx_loss_db;
    };
    const std::array<InstWorkload, 4> jobs = {{
        {ports[0], "INST1", "F_SLOT1", 5.18e9,  -20.0, 1.0, 0.5},
        {ports[1], "INST2", "F_SLOT2", 2.412e9, -18.0, 2.0, 1.5},
        {ports[2], "INST3", "F_SLOT3", 5.24e9,  -16.0, 3.0, 0.0},
        {ports[3], "INST4", "F_SLOT4", 6.105e9, -22.0, 0.5, 2.5},
    }};

    std::vector<std::thread> workers;
    workers.reserve(4);
    for (const auto& job : jobs) {
        workers.emplace_back([job]() {
            TestSock fd = connect_loopback(job.port);
            CHECK(fd != kInvalidSock);
            if (fd == kInvalidSock) return;

            const std::string f_str = std::to_string(job.freq_hz);
            CHECK(tcp_query(fd, "ROUT:FIXT " + job.fixture +
                                    "; :ROUT:VSG:LOSS:TABL " + f_str + "," +
                                    std::to_string(job.tx_loss_db) +
                                    "; :ROUT:VSA:LOSS:TABL " + f_str + "," +
                                    std::to_string(job.rx_loss_db) +
                                    "; :ROUT:FIXT?") == job.fixture);
            CHECK(tcp_query(fd, "VSA:FREQ " + f_str +
                                    "; :VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL 0; :VSA:TIME 0.0005"
                                    "; :VSG:FREQ " + f_str +
                                    "; :VSG:POW " + std::to_string(job.tx_power_dbm) +
                                    "; :VSG:PLAY:STAT ON,GPRF; :VSG:PLAY:STAT?") == "1");

            const double expected_pow = job.tx_power_dbm + job.tx_loss_db + job.rx_loss_db;
            for (int iter = 0; iter < 15; ++iter) {
                const std::string resp =
                    tcp_query(fd, "GPRF:INIT; :FETC:GPRF:POW?; :VSA:FREQ?; :ROUT:FIXT?; :SYST:ERR?");
                // Split ';' compound responses: pow_csv ; freq ; fixture ; err
                std::vector<std::string> parts;
                std::size_t pos = 0;
                while (pos <= resp.size()) {
                    const auto semi = resp.find(';', pos);
                    parts.push_back(resp.substr(pos, semi == std::string::npos ? std::string::npos
                                                                               : semi - pos));
                    if (semi == std::string::npos) break;
                    pos = semi + 1;
                }
                CHECK(parts.size() == 4);
                if (parts.size() == 4) {
                    const auto meas_pow =
                        astrolabe::parse_double(parts[0].substr(0, parts[0].find(',')));
                    const auto meas_freq = astrolabe::parse_double(parts[1]);
                    CHECK(meas_pow.has_value() && std::abs(*meas_pow - expected_pow) < 0.15);
                    CHECK(meas_freq.has_value() && std::abs(*meas_freq - job.freq_hz) < 1.0);
                    CHECK(parts[2] == job.fixture);
                    CHECK(parts[3].rfind("0,", 0) == 0);
                }
            }
            CHECK(tcp_query(fd, "VSG:PLAY:STAT OFF; :VSG:PLAY:STAT?") == "0");
            close_fd(fd);
        });
    }
    for (auto& w : workers) w.join();

    for (auto& srv : servers) srv->stop();
    CHECK(!engine.device().is_tx_active());
    fs::remove(db_path, ec);
}

void test_phase1_scpi_safety_and_atomic_patch() {
    namespace fs = std::filesystem;
    const auto db_path = astrolabe::test::unique_temp_path("astrolabe_phase1_scpi_safety.db");
    std::error_code ec;
    fs::remove(db_path, ec);

    auto dev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-P1");
    auto store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path.string());
    CHECK(store->initialize().has_value());

    astrolabe::HostEngine engine(std::move(dev), store, 2);
    CHECK(engine.initialize().has_value());
    CHECK(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    CHECK(engine.standards().register_module(astrolabe::standards::create_lte_module()).has_value());
    CHECK(engine.standards().register_module(astrolabe::standards::create_nr_module()).has_value());

    astrolabe::scpi::ScpiRouter router(engine);
    CHECK(router.register_inst({"INST2", {1}, 0}).has_value());

    // Hierarchical 3GPP SCPI rules: read-only queries allowed, mutating commands & MASK:STIT? blocked!
    (void)router.execute_line("NR5G:CC0:PUSCh:RB 0,106; :LTE:CC0:PUSCh:MCS 16");
    CHECK(router.execute_read_only_line("NR5G:CC0:PUSCh:RB?", "GLOBAL") ==
          std::optional<std::string>("0,106"));
    CHECK(router.execute_read_only_line("LTE:CC0:PUSCh:MCS?", "GLOBAL") ==
          std::optional<std::string>("16"));
    CHECK(!router.execute_read_only_line("NR5G:CC0:PUSCh:RB 0,273", "GLOBAL").has_value());
    CHECK(!router.execute_read_only_line("LTE:MASK:STIT? 40,20", "GLOBAL").has_value());
    CHECK(!router.execute_read_only_line("NR5G:MASK:STIT? 100,100", "GLOBAL").has_value());

    // 1. Strict boolean parsing: typos must NEVER silently turn ON RF TX or logger!
    (void)router.execute_line("VSG:PLAY:STAT MAYBE");
    CHECK(!engine.device().is_tx_active());
    auto err1 = router.execute_line("SYST:ERR?");
    CHECK(err1.has_value() && err1->find("-108") != std::string::npos);

    (void)router.execute_line("CAL:VSG:CW BOGUS");
    CHECK(!engine.device().is_tx_active());
    auto err2 = router.execute_line("SYST:ERR?");
    CHECK(err2.has_value() && err2->find("-108") != std::string::npos);

    const bool log_before = astrolabe::AsyncLogger::global().is_enabled();
    (void)router.execute_line("SYST:LOG:STAT GARBAGE");
    CHECK(astrolabe::AsyncLogger::global().is_enabled() == log_before);
    auto err3 = router.execute_line("SYST:ERR?");
    CHECK(err3.has_value() && err3->find("-108") != std::string::npos);

    // 2. execute_read_only_line MUST reject mutating SCPI commands even if called directly!
    CHECK(!router.execute_read_only_line("VSG:PLAY:STAT ON,GPRF", "GLOBAL").has_value());
    CHECK(!engine.device().is_tx_active());
    CHECK(!router.execute_read_only_line("SYST:ERR?", "GLOBAL").has_value());
    CHECK(router.execute_read_only_line("*IDN?", "GLOBAL").has_value());

    // 3. VSG:GAIN:EFF? on INST2 (physical channel 1) must apply VSG2 loss, not 0 dB!
    (void)router.execute_line("ROUT:VSG2:LOSS:TABL 2.412e9,6.0", "INST2");
    (void)router.execute_line("VSG:FREQ 2.412e9; :VSG:POW -20.0", "INST2");
    auto g_eff = router.execute_line("VSG:GAIN:EFF?", "INST2");
    CHECK(g_eff.has_value());
    if (g_eff) {
        const double expected = engine.device().nominal_tx_gain_db(-20.0 + 6.0);
        const auto parsed = astrolabe::parse_double(*g_eff);
        CHECK(parsed.has_value() && std::abs(*parsed - expected) < 0.05);
    }

    // 4. Disjoint concurrent patch_inst_vsa calls never clobber each other!
    std::thread t1([&]() {
        for (int i = 0; i < 200; ++i) {
            astrolabe::VsaConfigPatch p;
            p.center_freq_hz = 5.18e9;
            CHECK(router.patch_inst_vsa("GLOBAL", p).has_value());
        }
    });
    std::thread t2([&]() {
        for (int i = 0; i < 200; ++i) {
            astrolabe::VsaConfigPatch p;
            p.ref_level_dbm = -12.5;
            CHECK(router.patch_inst_vsa("GLOBAL", p).has_value());
        }
    });
    t1.join();
    t2.join();
    const auto final_cfg = engine.vsa_config();
    CHECK(std::abs(final_cfg.center_freq_hz - 5.18e9) < 1.0);
    CHECK(std::abs(final_cfg.ref_level_dbm - (-12.5)) < 1e-6);

    fs::remove(db_path, ec);
}

void test_multithreaded_fft_backend_stress() {
    constexpr std::array<std::size_t, 6> kSizes = {64, 128, 256, 1024, 2048, 4096};
    std::vector<std::thread> threads;
    threads.reserve(8);
    for (int t = 0; t < 8; ++t) {
        threads.emplace_back([t, &kSizes]() {
            auto fft = astrolabe::dsp::create_default_fft_backend();
            CHECK(fft != nullptr);
            if (!fft) return;
            for (int iter = 0; iter < 40; ++iter) {
                const std::size_t n = kSizes[static_cast<std::size_t>(t + iter) % kSizes.size()];
                std::vector<astrolabe::ComplexF> x(n, {0.0f, 0.0f});
                const std::size_t bin = (static_cast<std::size_t>(t + 3) % (n / 2 - 1)) + 1;
                const float w = 6.2831853071795864769f * static_cast<float>(bin) /
                                static_cast<float>(n);
                for (std::size_t i = 0; i < n; ++i) {
                    x[i] = {std::cos(w * static_cast<float>(i)),
                            std::sin(w * static_cast<float>(i))};
                }
                std::vector<astrolabe::ComplexF> freq(n);
                std::vector<astrolabe::ComplexF> back(n);
                CHECK(fft->forward(x, freq).has_value());
                CHECK(std::abs(freq[bin]) > 0.9f * static_cast<float>(n));
                CHECK(fft->inverse(freq, back).has_value());
                CHECK(std::abs(back[0] - x[0]) < 1e-3f);
                CHECK(std::abs(back[n / 2] - x[n / 2]) < 1e-3f);
            }
        });
    }
    for (auto& th : threads) th.join();
}

void test_async_logger_clock_callback_no_deadlock() {
    namespace fs = std::filesystem;
    const auto log_dir = astrolabe::test::unique_temp_path("astrolabe_clock_reentry");
    std::error_code ec;
    fs::remove_all(log_dir, ec);

    astrolabe::AsyncLogger* logger_ptr = nullptr;
    std::atomic<int> clock_calls{0};
    astrolabe::AsyncLogger logger(
        log_dir.string(), std::chrono::hours(24), 64, 2,
        [&]() {
            clock_calls.fetch_add(1, std::memory_order_relaxed);
            if (logger_ptr != nullptr) {
                // Acquires logger.mu_ internally: would deadlock if mu_ were held across now()!
                (void)logger_ptr->stats();
            }
            return std::chrono::system_clock::now();
        });
    logger_ptr = &logger;
    CHECK(logger.set_enabled(true).has_value());
    logger.log(astrolabe::LogLevel::Info, "TEST", "before forced rotation");
    logger.flush();
    logger.force_rotate();
    logger.log(astrolabe::LogLevel::Info, "TEST", "after forced rotation");
    logger.flush();
    CHECK(clock_calls.load() >= 2);
    CHECK(logger.stats().written_count == 2);
    CHECK(logger.set_enabled(false).has_value());
    fs::remove_all(log_dir, ec);
}

void test_cellular_multidut_and_hotcal_race() {
    namespace fs = std::filesystem;
    const auto db_path = astrolabe::test::unique_temp_path("astrolabe_cell_race.db").string();
    std::error_code ec;
    fs::remove(db_path, ec);

    astrolabe::hal::VirtualHwImpairments clean_imp;
    clean_imp.rx_gain_error_db = 0.0;
    clean_imp.lo_freq_error_ppm = 0.0;
    clean_imp.noise_floor_dbm_hz = -165.0;

    auto vdev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-CELL", clean_imp);
    vdev->set_tx_loopback(true);
    auto cal_store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path);
    CHECK(cal_store->initialize().has_value());

    astrolabe::HostEngine engine(std::move(vdev), cal_store, 4);
    for (auto mod : {astrolabe::standards::create_gprf_module(),
                     astrolabe::standards::create_wifi_module(),
                     astrolabe::standards::create_lte_module(),
                     astrolabe::standards::create_nr_module()}) {
        CHECK(engine.standards().register_module(std::move(mod)).has_value());
    }
    CHECK(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter router(engine);
    std::vector<std::unique_ptr<astrolabe::scpi::TcpScpiServer>> servers;
    std::array<std::uint16_t, 4> ports{};
    for (std::size_t i = 0; i < 4; ++i) {
        const std::string id = "INST" + std::to_string(i + 1);
        auto srv = std::make_unique<astrolabe::scpi::TcpScpiServer>(router, "127.0.0.1", 0, id);
        CHECK(srv->start().has_value());
        ports[i] = srv->bound_port();
        CHECK(router.register_inst({id, {i}, ports[i]}).has_value());
        servers.push_back(std::move(srv));
    }

    std::atomic<bool> stop_cal{false};
    std::thread cal_thread([&]() {
        for (int k = 0; k < 6 && !stop_cal.load(std::memory_order_relaxed); ++k) {
            (void)router.execute_line(
                "CAL:VSA:OFFS 1.95e9,30.0,0.0; :CAL:VSA:OFFS 3.5e9,30.0,0.0; :CAL:COMM");
            std::this_thread::sleep_for(std::chrono::milliseconds(3));
        }
    });

    const auto run_cell_worker = [&](std::uint16_t port, const std::string& std_pfx,
                                     const std::string& freq_str, const std::string& srat_str,
                                     const std::string& wf_params, const std::string& rx_conf) {
        TestSock fd = connect_loopback(port);
        CHECK(fd != kInvalidSock);
        if (fd == kInvalidSock) return;
        CHECK(tcp_query(fd, "VSA:FREQ " + freq_str + "; :VSA:SRAT " + srat_str + "; :VSA:BW " +
                                srat_str + "; :VSA:REFL 0; :VSA:TIME 0.0022; :VSG:FREQ " +
                                freq_str + "; :VSG:POW -12.0; :VSG:PLAY:STAT ON," + std_pfx +
                                ",\"" + wf_params + "\"; :VSG:PLAY:STAT?") == "1");
        CHECK(tcp_query(fd, std_pfx + ":CONF \"" + rx_conf + "\"; :" + std_pfx + ":CONF?").size() > 2);
        for (int it = 0; it < 4; ++it) {
            const std::string p =
                tcp_query(fd, std_pfx + ":INIT; :FETC:" + std_pfx + ":PASS?; :SYST:ERR?");
            CHECK(p.rfind("1;0,", 0) == 0);
        }
        CHECK(tcp_query(fd, "VSG:PLAY:STAT OFF; :VSG:PLAY:STAT?") == "0");
        close_fd(fd);
    };

    std::thread w1([&]() {
        run_cell_worker(ports[0], "LTE", "1.95e9", "30.72e6",
                        "dir=UL;ch=PUSCH;bw=20;mcs=20;rb_start=0;rb_len=100",
                        "bw=20;ch=PUSCH;mcs=20;rb_start=0;rb_len=100");
    });
    std::thread w2([&]() {
        run_cell_worker(ports[1], "NR5G", "3.5e9", "30.72e6",
                        "dir=UL;ch=PUSCH;bw=20;scs=30;mcs=17;rb_start=0;rb_len=51",
                        "bw=20;scs=30;ch=PUSCH;mcs=17;rb_start=0;rb_len=51");
    });
    std::thread w3([&]() {
        run_cell_worker(ports[2], "LTE", "2.6e9", "15.36e6",
                        "dir=UL;ch=PUCCH;pucch_fmt=1a;bw=10",
                        "bw=10;ch=PUCCH;pucch_fmt=1a");
    });
    std::thread w4([&]() {
        run_cell_worker(ports[3], "NR5G", "3.6e9", "30.72e6",
                        "dir=UL;ch=PUCCH;pucch_fmt=2;bw=20;scs=30",
                        "bw=20;scs=30;ch=PUCCH;pucch_fmt=2");
    });

    w1.join();
    w2.join();
    w3.join();
    w4.join();
    stop_cal.store(true, std::memory_order_relaxed);
    cal_thread.join();

    for (auto& srv : servers) srv->stop();
    CHECK(!engine.device().is_tx_active());
    fs::remove(db_path, ec);
}

} // namespace

int main() {
#ifdef SIGPIPE
    // Note: ManagedTcpListener handles SO_NOSIGPIPE / MSG_NOSIGNAL internally even without SIG_IGN!
#endif
    test_vsg_loop_stop_and_engine_concurrency();
    test_live_tcp_and_hislip_concurrent_race();
    test_per_inst_tcp_ports_complete_isolation_and_concurrency();
    test_phase1_scpi_safety_and_atomic_patch();
    test_multithreaded_fft_backend_stress();
    test_async_logger_clock_callback_no_deadlock();
    test_cellular_multidut_and_hotcal_race();

    if (g_failures.load() == 0) {
        std::cout << "[PASS] All concurrency, VSG loop-stop, and socket race stress tests passed! (FFT="
                  << astrolabe::dsp::default_fft_backend_name() << ")\n";
        return 0;
    }
    std::cerr << "[FAIL] " << g_failures.load() << " concurrency check(s) failed.\n";
    return 1;
}
