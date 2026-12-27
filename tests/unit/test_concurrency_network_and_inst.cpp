#include "concurrency_test_helpers.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/core/string_utils.hpp>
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

#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <memory>
#include <thread>
#include <vector>

namespace {

using namespace astrolabe::test_net;

void verify_rogue_hislip_pre_handshake(TestSock c1, std::uint16_t hs_port) {
    std::uint8_t bad_type = 0;
    std::string bad_payload;
    TestSock rogue1 = connect_loopback(hs_port);
    ASSERT_NE(rogue1, kInvalidSock);
    EXPECT_TRUE(send_hislip(rogue1, 19, 0, 0));
    EXPECT_TRUE(recv_hislip(rogue1, bad_type, bad_payload) && bad_type == 2);
    close_fd(rogue1);
    EXPECT_EQ(tcp_query(c1, "VSG:PLAY:STAT?"), "1");

    TestSock rogue2 = connect_loopback(hs_port);
    ASSERT_NE(rogue2, kInvalidSock);
    EXPECT_TRUE(send_hislip(rogue2, 7, 0, 1u, "*RST\n"));
    EXPECT_TRUE(recv_hislip(rogue2, bad_type, bad_payload) && bad_type == 2);
    close_fd(rogue2);
    EXPECT_EQ(tcp_query(c1, "VSG:PLAY:STAT?"), "1");

    for (std::uint32_t bad_sid : {0u, 0xBEEFu}) {
        TestSock rogue_async = connect_loopback(hs_port);
        ASSERT_NE(rogue_async, kInvalidSock);
        EXPECT_TRUE(send_hislip(rogue_async, 17, 0, bad_sid));
        EXPECT_TRUE(recv_hislip(rogue_async, bad_type, bad_payload) && bad_type == 2);
        close_fd(rogue_async);
        EXPECT_EQ(tcp_query(c1, "VSG:PLAY:STAT?"), "1");
    }
}

void verify_hislip_async_clear_and_roles(astrolabe::HostEngine& engine,
                                         TestSock c1,
                                         std::uint16_t hs_port) {
    TestSock hs_fd = connect_loopback(hs_port);
    ASSERT_NE(hs_fd, kInvalidSock);
    std::uint8_t rtype = 0;
    std::string rpayload;
    std::uint32_t init_param = 0;
    EXPECT_TRUE(send_hislip(hs_fd, 0, 0, 0x01000000u, "hislip0"));
    EXPECT_TRUE(recv_hislip(hs_fd, rtype, rpayload, &init_param) && rtype == 1);
    EXPECT_EQ(init_param >> 16, 0x0100u);
    const std::uint32_t global_sid = init_param & 0xFFFFu;

    TestSock sync_misuse = connect_loopback(hs_port);
    ASSERT_NE(sync_misuse, kInvalidSock);
    EXPECT_TRUE(send_hislip(sync_misuse, 0, 0, 0x01000000u, "hislip0"));
    EXPECT_TRUE(recv_hislip(sync_misuse, rtype, rpayload) && rtype == 1);
    EXPECT_TRUE(send_hislip(sync_misuse, 19, 0, 0));
    EXPECT_TRUE(recv_hislip(sync_misuse, rtype, rpayload) && rtype == 2);
    close_fd(sync_misuse);

    TestSock hs_async = connect_loopback(hs_port);
    ASSERT_NE(hs_async, kInvalidSock);
    EXPECT_TRUE(send_hislip(hs_async, 17, 0, global_sid));
    EXPECT_TRUE(recv_hislip(hs_async, rtype, rpayload) && rtype == 18);

    TestSock dup_async = connect_loopback(hs_port);
    ASSERT_NE(dup_async, kInvalidSock);
    EXPECT_TRUE(send_hislip(dup_async, 17, 0, global_sid));
    EXPECT_TRUE(recv_hislip(dup_async, rtype, rpayload) && rtype == 2);
    close_fd(dup_async);

    EXPECT_TRUE(send_hislip(hs_async, 19, 0, 0));
    EXPECT_TRUE(recv_hislip(hs_async, rtype, rpayload) && rtype == 23);
    EXPECT_EQ(tcp_query(c1, "VSG:PLAY:STAT?"), "0");
    EXPECT_FALSE(engine.device().is_tx_active());

    EXPECT_TRUE(send_hislip(hs_async, 7, 0, 1u, "*IDN?\n"));
    EXPECT_TRUE(recv_hislip(hs_async, rtype, rpayload) && rtype == 2);
    close_fd(hs_async);
    close_fd(hs_fd);
}

void verify_hislip_per_inst_clear_isolation(astrolabe::scpi::ScpiRouter& router, std::uint16_t hs_port) {
    EXPECT_TRUE(router.register_inst({"INST1", {0}, 0}).has_value());
    EXPECT_TRUE(router.register_inst({"INST2", {1}, 0}).has_value());
    TestSock s1_sync = connect_loopback(hs_port);
    TestSock s1_async = connect_loopback(hs_port);
    TestSock s2_sync = connect_loopback(hs_port);
    ASSERT_TRUE(s1_sync != kInvalidSock && s1_async != kInvalidSock && s2_sync != kInvalidSock);

    std::uint8_t rtype = 0;
    std::string rpayload;
    std::uint32_t p1 = 0, p2 = 0;
    EXPECT_TRUE(send_hislip(s1_sync, 0, 0, 0x01010000u, "hislip0/inst1"));
    EXPECT_TRUE(recv_hislip(s1_sync, rtype, rpayload, &p1) && rtype == 1);
    EXPECT_TRUE(send_hislip(s1_async, 17, 0, p1 & 0xFFFFu));
    EXPECT_TRUE(recv_hislip(s1_async, rtype, rpayload) && rtype == 18);
    EXPECT_TRUE(send_hislip(s2_sync, 0, 0, 0x01010000u, "hislip0/inst2"));
    EXPECT_TRUE(recv_hislip(s2_sync, rtype, rpayload, &p2) && rtype == 1);

    EXPECT_TRUE(send_hislip(s1_sync, 7, 0, 1u, "VSG:PLAY:STAT ON,GPRF; :VSG:PLAY:STAT?\n"));
    EXPECT_TRUE(recv_hislip(s1_sync, rtype, rpayload) && rpayload == "1\n");
    EXPECT_TRUE(send_hislip(s2_sync, 7, 0, 1u, "VSG:PLAY:STAT ON,GPRF; :VSG:PLAY:STAT?\n"));
    EXPECT_TRUE(recv_hislip(s2_sync, rtype, rpayload) && rpayload == "1\n");

    EXPECT_TRUE(send_hislip(s1_async, 19, 0, 0));
    EXPECT_TRUE(recv_hislip(s1_async, rtype, rpayload) && rtype == 23);
    EXPECT_TRUE(send_hislip(s1_sync, 8, 0, 0));
    EXPECT_TRUE(recv_hislip(s1_sync, rtype, rpayload) && rtype == 9);
    EXPECT_TRUE(send_hislip(s1_async, 10, 0, 0));
    EXPECT_TRUE(recv_hislip(s1_async, rtype, rpayload) && rtype == 11);

    EXPECT_TRUE(send_hislip(s1_sync, 7, 0, 2u, "VSG:PLAY:STAT?\n"));
    EXPECT_TRUE(recv_hislip(s1_sync, rtype, rpayload) && rpayload == "0\n");
    EXPECT_TRUE(send_hislip(s2_sync, 7, 0, 2u, "VSG:PLAY:STAT?\n"));
    EXPECT_TRUE(recv_hislip(s2_sync, rtype, rpayload) && rpayload == "1\n");

    EXPECT_TRUE(send_hislip(s1_sync, 7, 1, 3u, "BOGUS:UNKNOWN?\n"));
    EXPECT_TRUE(recv_hislip(s1_sync, rtype, rpayload) && rpayload == "ERROR\n");
    EXPECT_TRUE(send_hislip(s2_sync, 7, 0, 3u, "VSG:PLAY:STAT OFF; :VSG:PLAY:STAT?\n"));
    EXPECT_TRUE(recv_hislip(s2_sync, rtype, rpayload) && rpayload == "0\n");
    close_fd(s1_async);
    close_fd(s1_sync);
    close_fd(s2_sync);
}

void run_abrupt_tcp_disconnect_storm(std::uint16_t tcp_port) {
    std::vector<std::thread> clients;
    for (int i = 0; i < 4; ++i) {
        clients.emplace_back([tcp_port, i]() {
            for (int k = 0; k < 10; ++k) {
                TestSock fd = connect_loopback(tcp_port);
                if (fd == kInvalidSock) continue;
                if (i == 3 && k % 2 == 0) {
                    const char* msg = "*IDN?; :HW:CAP?\n";
                    (void)::send(fd, msg, static_cast<int>(std::strlen(msg)), 0);
                } else {
                    EXPECT_NE(tcp_query(fd, "*IDN?").find("Astrolabe"), std::string::npos);
                }
                close_fd(fd);
            }
        });
    }
    for (auto& th : clients) th.join();
}

TEST(ConcurrencyAndVsgRaceTest, LiveTcpAndHislipConcurrentRace) {
    const astrolabe::test::ScopedTempPath db_guard("astrolabe_net_race.db");
    const auto db_path = db_guard.string();

    auto vdev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-NET-0001");
    vdev->set_tx_loopback(true);
    auto cal_store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path);
    EXPECT_TRUE(cal_store->initialize().has_value());

    astrolabe::HostEngine engine(std::move(vdev), cal_store, 2);
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    EXPECT_TRUE(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter router(engine);
    astrolabe::scpi::TcpScpiServer tcp_srv(router, "127.0.0.1", 0);
    astrolabe::scpi::HislipServer hislip_srv(router, "127.0.0.1", 0);
    EXPECT_TRUE(tcp_srv.start().has_value());
    EXPECT_TRUE(hislip_srv.start().has_value());

    const std::uint16_t tcp_port = tcp_srv.bound_port();
    const std::uint16_t hs_port = hislip_srv.bound_port();
    TestSock c1 = connect_loopback(tcp_port);
    ASSERT_NE(c1, kInvalidSock);
    EXPECT_EQ(tcp_query(c1, "VSG:PLAY:COUN 0; :VSG:PLAY:STAT ON,GPRF; :VSG:PLAY:STAT?"), "1");

    verify_rogue_hislip_pre_handshake(c1, hs_port);
    verify_hislip_async_clear_and_roles(engine, c1, hs_port);

    TestSock hs_fd = connect_loopback(hs_port);
    std::uint8_t rtype = 0;
    std::string rpayload;
    EXPECT_TRUE(send_hislip(hs_fd, 0, 0, 0x01010000u, "hislip0"));
    EXPECT_TRUE(recv_hislip(hs_fd, rtype, rpayload) && rtype == 1);

    EXPECT_EQ(tcp_query(c1, "GPRF:INIT; :FETC:GPRF:NONEXISTENT?"), "NAN");
    EXPECT_EQ(tcp_query(c1, "*CLS; :SYST:ERR?").rfind("0,", 0), 0u);
    EXPECT_EQ(tcp_query(c1, "VSA:FREQ 5.22e9; SRAT 40e6; :VSA:SRAT?"), "40000000.00");
    EXPECT_NE(tcp_query(c1, "*RST?; :SYST:ERR?; :VSA:FREQ?").find("-113"), std::string::npos);
    EXPECT_EQ(tcp_query(c1, "VSA:FREQ?"), "5220000000.00");
    EXPECT_EQ(tcp_query(c1, "*OPC?"), "1");

    verify_hislip_per_inst_clear_isolation(router, hs_port);
    run_abrupt_tcp_disconnect_storm(tcp_port);

    const auto stop_t0 = std::chrono::steady_clock::now();
    hislip_srv.stop();
    tcp_srv.stop();
    const auto shutdown_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                 std::chrono::steady_clock::now() - stop_t0).count();
    EXPECT_LT(shutdown_ms, 500);
    close_fd(hs_fd);
    close_fd(c1);
}

struct InstWorkload {
    std::uint16_t port;
    std::string inst_id;
    std::string fixture;
    double freq_hz;
    double tx_power_dbm;
    double tx_loss_db;
    double rx_loss_db;
};

void verify_per_inst_channel_and_rst_isolation(const std::array<std::uint16_t, 4>& ports) {
    TestSock s1 = connect_loopback(ports[0]);
    TestSock s2 = connect_loopback(ports[1]);
    ASSERT_TRUE(s1 != kInvalidSock && s2 != kInvalidSock);

    EXPECT_NE(tcp_query(s1, "SYST:INST?").find("INST1,ch=0"), std::string::npos);
    EXPECT_NE(tcp_query(s2, "SYST:INST?").find("INST2,ch=1"), std::string::npos);
    EXPECT_EQ(tcp_query(s2, "VSA:CHAN 0; :VSA:CHAN?"), "1");
    EXPECT_EQ(tcp_query(s2, "VSA:CHAN 3; :SYST:ERR?").rfind("-222,", 0), 0u);
    EXPECT_EQ(tcp_query(s1, "SYST:ERR?").rfind("0,", 0), 0u);

    EXPECT_EQ(tcp_query(s1, "ROUT:FIXT FIX1; :ROUT:PORT:LOSS:TABL 5.18e9,1.0; :ROUT:FIXT?"), "FIX1");
    EXPECT_EQ(tcp_query(s2, "ROUT:FIXT FIX2; :ROUT:PORT:LOSS:TABL 2.412e9,2.5; :ROUT:FIXT?"), "FIX2");
    EXPECT_EQ(tcp_query(s1, "ROUT:FIXT?"), "FIX1");
    EXPECT_EQ(tcp_query(s2, "ROUT:FIXT?"), "FIX2");

    EXPECT_EQ(tcp_query(s2, "VSG:FREQ 2.412e9; :VSG:POW -15.0; :VSG:PLAY:STAT ON,GPRF; :VSG:PLAY:STAT?"), "1");
    EXPECT_EQ(tcp_query(s1, "VSG:FREQ 5.18e9; :VSG:POW -20.0; :VSG:PLAY:STAT ON,GPRF; :VSG:PLAY:STAT?"), "1");
    EXPECT_EQ(tcp_query(s1, "*RST; :VSG:PLAY:STAT?"), "0");
    EXPECT_EQ(tcp_query(s2, "VSG:PLAY:STAT?"), "1");
    EXPECT_EQ(tcp_query(s2, "VSG:PLAY:STAT OFF; :VSG:PLAY:STAT?"), "0");
    close_fd(s1);
    close_fd(s2);
}

std::vector<std::string> split_semicolon(const std::string& s) {
    std::vector<std::string> parts;
    for (std::size_t pos = 0; pos <= s.size();) {
        const auto semi = s.find(';', pos);
        parts.push_back(s.substr(pos, semi == std::string::npos ? std::string::npos : semi - pos));
        if (semi == std::string::npos) break;
        pos = semi + 1;
    }
    return parts;
}

void run_per_inst_concurrent_job(const InstWorkload& job) {
    TestSock fd = connect_loopback(job.port);
    ASSERT_NE(fd, kInvalidSock);
    const std::string f_str = std::to_string(job.freq_hz);
    EXPECT_EQ(tcp_query(fd, "ROUT:FIXT " + job.fixture + "; :ROUT:VSG:LOSS:TABL " + f_str + "," +
                            std::to_string(job.tx_loss_db) + "; :ROUT:VSA:LOSS:TABL " + f_str + "," +
                            std::to_string(job.rx_loss_db) + "; :ROUT:FIXT?"), job.fixture);
    EXPECT_EQ(tcp_query(fd, "VSA:FREQ " + f_str + "; :VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL 0; :VSA:TIME 0.0005; "
                            ":VSG:FREQ " + f_str + "; :VSG:POW " + std::to_string(job.tx_power_dbm) +
                            "; :VSG:PLAY:STAT ON,GPRF; :VSG:PLAY:STAT?"), "1");

    const double expected_pow = job.tx_power_dbm + job.tx_loss_db + job.rx_loss_db;
    for (int iter = 0; iter < 15; ++iter) {
        const std::string resp = tcp_query(fd, "GPRF:INIT; :FETC:GPRF:POW?; :VSA:FREQ?; :ROUT:FIXT?; :SYST:ERR?");
        const auto parts = split_semicolon(resp);
        ASSERT_EQ(parts.size(), 4u);
        const auto meas_pow = astrolabe::parse_double(parts[0].substr(0, parts[0].find(',')));
        const auto meas_freq = astrolabe::parse_double(parts[1]);
        EXPECT_TRUE(meas_pow.has_value() && std::abs(*meas_pow - expected_pow) < 0.15);
        EXPECT_TRUE(meas_freq.has_value() && std::abs(*meas_freq - job.freq_hz) < 1.0);
        EXPECT_EQ(parts[2], job.fixture);
        EXPECT_EQ(parts[3].rfind("0,", 0), 0u);
    }
    EXPECT_EQ(tcp_query(fd, "VSG:PLAY:STAT OFF; :VSG:PLAY:STAT?"), "0");
    close_fd(fd);
}

TEST(ConcurrencyAndVsgRaceTest, PerInstTcpPortsIsolationAndConcurrency) {
    const astrolabe::test::ScopedTempPath db_guard("astrolabe_inst_ports.db");
    const auto db_path = db_guard.string();

    astrolabe::hal::VirtualHwImpairments clean_imp;
    clean_imp.rx_gain_error_db = 0.0;
    clean_imp.lo_freq_error_ppm = 0.0;
    clean_imp.noise_floor_dbm_hz = -165.0;

    auto vdev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-INST", clean_imp);
    vdev->set_tx_loopback(true);
    auto cal_store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path);
    EXPECT_TRUE(cal_store->initialize().has_value());

    astrolabe::HostEngine engine(std::move(vdev), cal_store, 4);
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    EXPECT_TRUE(engine.standards().register_module(astrolabe::standards::create_bluetooth_module()).has_value());
    EXPECT_TRUE(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter router(engine);
    std::vector<std::unique_ptr<astrolabe::scpi::TcpScpiServer>> servers;
    std::array<std::uint16_t, 4> ports{};
    for (std::size_t i = 0; i < 4; ++i) {
        const std::string id = "INST" + std::to_string(i + 1);
        auto srv = std::make_unique<astrolabe::scpi::TcpScpiServer>(router, "127.0.0.1", 0, id);
        EXPECT_TRUE(srv->start().has_value());
        ports[i] = srv->bound_port();
        EXPECT_TRUE(router.register_inst({id, {i}, ports[i]}).has_value());
        servers.push_back(std::move(srv));
    }

    verify_per_inst_channel_and_rst_isolation(ports);
    const std::array<InstWorkload, 4> jobs = {{
        {ports[0], "INST1", "F_SLOT1", 5.18e9,  -20.0, 1.0, 0.5},
        {ports[1], "INST2", "F_SLOT2", 2.412e9, -18.0, 2.0, 1.5},
        {ports[2], "INST3", "F_SLOT3", 5.24e9,  -16.0, 3.0, 0.0},
        {ports[3], "INST4", "F_SLOT4", 6.105e9, -22.0, 0.5, 2.5},
    }};
    std::vector<std::thread> workers;
    for (const auto& job : jobs) workers.emplace_back([job]() { run_per_inst_concurrent_job(job); });
    for (auto& w : workers) w.join();
    for (auto& srv : servers) srv->stop();
    EXPECT_FALSE(engine.device().is_tx_active());
}

void run_cellular_inst_worker(std::uint16_t port, const std::string& std_pfx,
                              const std::string& freq_str, const std::string& srat_str,
                              const std::string& wf_params, const std::string& rx_conf) {
    TestSock fd = connect_loopback(port);
    ASSERT_NE(fd, kInvalidSock);
    EXPECT_EQ(tcp_query(fd, "VSA:FREQ " + freq_str + "; :VSA:SRAT " + srat_str + "; :VSA:BW " +
                            srat_str + "; :VSA:REFL 0; :VSA:TIME 0.0022; :VSG:FREQ " + freq_str +
                            "; :VSG:POW -12.0; :VSG:PLAY:STAT ON," + std_pfx + ",\"" + wf_params +
                            "\"; :VSG:PLAY:STAT?"), "1");
    EXPECT_GT(tcp_query(fd, std_pfx + ":CONF \"" + rx_conf + "\"; :" + std_pfx + ":CONF?").size(), 2u);
    for (int it = 0; it < 4; ++it) {
        EXPECT_EQ(tcp_query(fd, std_pfx + ":INIT; :FETC:" + std_pfx + ":PASS?; :SYST:ERR?").rfind("1;0,", 0), 0u);
    }
    EXPECT_EQ(tcp_query(fd, "VSG:PLAY:STAT OFF; :VSG:PLAY:STAT?"), "0");
    close_fd(fd);
}

TEST(ConcurrencyAndVsgRaceTest, CellularMultiDutAndHotCalRace) {
    const astrolabe::test::ScopedTempPath db_guard("astrolabe_cell_race.db");
    const auto db_path = db_guard.string();

    astrolabe::hal::VirtualHwImpairments clean_imp;
    clean_imp.rx_gain_error_db = 0.0;
    clean_imp.lo_freq_error_ppm = 0.0;
    clean_imp.noise_floor_dbm_hz = -165.0;

    auto vdev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::X410, "SIM-X410-CELL", clean_imp);
    vdev->set_tx_loopback(true);
    auto cal_store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path);
    EXPECT_TRUE(cal_store->initialize().has_value());

    astrolabe::HostEngine engine(std::move(vdev), cal_store, 4);
    for (auto mod : {astrolabe::standards::create_gprf_module(),
                     astrolabe::standards::create_wifi_module(),
                     astrolabe::standards::create_lte_module(),
                     astrolabe::standards::create_nr_module()}) {
        EXPECT_TRUE(engine.standards().register_module(std::move(mod)).has_value());
    }
    EXPECT_TRUE(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter router(engine);
    std::vector<std::unique_ptr<astrolabe::scpi::TcpScpiServer>> servers;
    std::array<std::uint16_t, 4> ports{};
    for (std::size_t i = 0; i < 4; ++i) {
        const std::string id = "INST" + std::to_string(i + 1);
        auto srv = std::make_unique<astrolabe::scpi::TcpScpiServer>(router, "127.0.0.1", 0, id);
        EXPECT_TRUE(srv->start().has_value());
        ports[i] = srv->bound_port();
        EXPECT_TRUE(router.register_inst({id, {i}, ports[i]}).has_value());
        servers.push_back(std::move(srv));
    }

    std::atomic<bool> stop_cal{false};
    std::thread cal_thread([&]() {
        for (int k = 0; k < 6 && !stop_cal.load(std::memory_order_relaxed); ++k) {
            (void)router.execute_line("CAL:VSA:OFFS 1.95e9,30.0,0.0; :CAL:VSA:OFFS 3.5e9,30.0,0.0; :CAL:COMM");
            std::this_thread::sleep_for(std::chrono::milliseconds(3));
        }
    });

    std::thread w1([&]() { run_cellular_inst_worker(ports[0], "LTE", "1.95e9", "30.72e6", "dir=UL;ch=PUSCH;bw=20;mcs=20;rb_start=0;rb_len=100", "bw=20;ch=PUSCH;mcs=20;rb_start=0;rb_len=100"); });
    std::thread w2([&]() { run_cellular_inst_worker(ports[1], "NR5G", "3.5e9", "30.72e6", "dir=UL;ch=PUSCH;bw=20;scs=30;mcs=17;rb_start=0;rb_len=51", "bw=20;scs=30;ch=PUSCH;mcs=17;rb_start=0;rb_len=51"); });
    std::thread w3([&]() { run_cellular_inst_worker(ports[2], "LTE", "2.6e9", "15.36e6", "dir=UL;ch=PUCCH;pucch_fmt=1a;bw=10", "bw=10;ch=PUCCH;pucch_fmt=1a"); });
    std::thread w4([&]() { run_cellular_inst_worker(ports[3], "NR5G", "3.6e9", "30.72e6", "dir=UL;ch=PUCCH;pucch_fmt=2;bw=20;scs=30", "bw=20;scs=30;ch=PUCCH;pucch_fmt=2"); });
    w1.join();
    w2.join();
    w3.join();
    w4.join();
    stop_cal.store(true, std::memory_order_relaxed);
    cal_thread.join();

    for (auto& srv : servers) srv->stop();
    EXPECT_FALSE(engine.device().is_tx_active());
}

TEST(ConcurrencyAndVsgRaceTest, HislipDeadPeerLockWaitExitsPromptly) {
    const astrolabe::test::ScopedTempPath db_guard("astrolabe_hs_dead_lock.db");
    const auto db_path = db_guard.string();

    auto vdev = std::make_unique<astrolabe::hal::VirtualRfDevice>(
        astrolabe::hal::VirtualUsrpProfile::B200, "SIM-HS-DEAD");
    auto cal_store = std::make_shared<astrolabe::SqliteCalibrationStore>(db_path);
    ASSERT_TRUE(cal_store->initialize().has_value());
    astrolabe::HostEngine engine(std::move(vdev), cal_store, 2);
    ASSERT_TRUE(engine.standards().register_module(astrolabe::standards::create_gprf_module()).has_value());
    ASSERT_TRUE(engine.initialize().has_value());

    astrolabe::scpi::ScpiRouter router(engine);
    astrolabe::scpi::HislipServer hislip(router, "127.0.0.1", 0);
    ASSERT_TRUE(hislip.start().has_value());
    const std::uint16_t port = hislip.bound_port();

    auto open_pair = [&](TestSock& sy, TestSock& as) {
        sy = connect_loopback(port);
        as = connect_loopback(port);
        ASSERT_TRUE(sy != kInvalidSock && as != kInvalidSock);
        std::uint8_t rt = 0;
        std::string rp;
        std::uint32_t param = 0;
        ASSERT_TRUE(send_hislip(sy, 0, 0, 0x01010000u, "hislip0") && recv_hislip(sy, rt, rp, &param));
        ASSERT_TRUE(send_hislip(as, 17, 0, param & 0xFFFFu) && recv_hislip(as, rt, rp) && rt == 18u);
    };

    TestSock s1 = kInvalidSock, a1 = kInvalidSock, s2 = kInvalidSock, a2 = kInvalidSock;
    open_pair(s1, a1);
    open_pair(s2, a2);
    std::uint8_t rt = 0;
    std::string rp;
    ASSERT_TRUE(send_hislip(a1, 4, 1, 500u) && recv_hislip(a1, rt, rp) && rt == 5u);
    // Session 2 blocks on infinite lock timeout, then abruptly drops its Async socket.
    ASSERT_TRUE(send_hislip(a2, 4, 1, 0xFFFFFFFFu));
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    close_fd(a2);
    close_fd(s2);
    std::this_thread::sleep_for(std::chrono::milliseconds(120));

    const auto t0 = std::chrono::steady_clock::now();
    close_fd(a1);
    close_fd(s1);
    hislip.stop();
    const auto stop_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
    EXPECT_LT(stop_ms, 500);
}

} // namespace
