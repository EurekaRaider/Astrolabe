#include "../test_utils.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/scpi/managed_tcp_listener.hpp>
#include <astrolabe/scpi/scpi_parser.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/scpi/visa_transport.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>
#include <astrolabe/standards/lte/lte_module.hpp>

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#endif

namespace astrolabe::test {
namespace {

using namespace astrolabe::scpi;

class TcpClientSocket {
public:
    explicit TcpClientSocket(std::uint16_t port) {
#ifdef _WIN32
        SOCKET s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        if (s == INVALID_SOCKET) return;
        fd_ = static_cast<std::intptr_t>(s);
#else
        const int s = ::socket(AF_INET, SOCK_STREAM, 0);
        if (s < 0) return;
        fd_ = s;
#endif
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(port);
        inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
#ifdef _WIN32
        if (connect(static_cast<SOCKET>(fd_), reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
            detail::close_socket_fd(fd_);
            fd_ = -1;
        }
#else
        if (::connect(static_cast<int>(fd_), reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
            detail::close_socket_fd(fd_);
            fd_ = -1;
        }
#endif
    }
    ~TcpClientSocket() { close(); }
    TcpClientSocket(const TcpClientSocket&) = delete;
    TcpClientSocket& operator=(const TcpClientSocket&) = delete;

    [[nodiscard]] bool valid() const noexcept { return fd_ >= 0; }
    [[nodiscard]] std::intptr_t fd() const noexcept { return fd_; }
    void close() noexcept {
        if (fd_ >= 0) {
            detail::close_socket_fd(fd_);
            fd_ = -1;
        }
    }

private:
    std::intptr_t fd_{-1};
};

TEST(ScpiParserEdgeTest, RejectsUnterminatedQuotesAndDoubleColonsAndMatchesIndexedLongForm) {
    const auto bad_quote = ScpiParser::parse_line("VSG:WAVE:LOAD \"unterminated");
    ASSERT_EQ(bad_quote.size(), 1u);
    EXPECT_TRUE(bad_quote[0].syntax_error);

    const auto bad_colons = ScpiParser::parse_line("VSA::FREQ 2.4e9");
    ASSERT_EQ(bad_colons.size(), 1u);
    EXPECT_TRUE(bad_colons[0].syntax_error);

    const auto bad_trailing = ScpiParser::parse_line("VSA:FREQ: 2.4e9");
    ASSERT_EQ(bad_trailing.size(), 1u);
    EXPECT_TRUE(bad_trailing[0].syntax_error);

    EXPECT_EQ(ScpiParser::match_indexed_mnemonic("INST1", "INSTance"), 1u);
    EXPECT_EQ(ScpiParser::match_indexed_mnemonic("INSTANCE12", "INSTance"), 12u);
    EXPECT_FALSE(ScpiParser::match_indexed_mnemonic("INST", "INSTance").has_value());
    EXPECT_FALSE(ScpiParser::match_indexed_mnemonic("FOO1", "INSTance").has_value());

    const std::array<std::byte, 4> block{{std::byte{1}, std::byte{2}, std::byte{3}, std::byte{4}}};
    const auto formatted = ScpiParser::format_binary_block(block);
    ASSERT_EQ(formatted.substr(0, 3), "#14");
    EXPECT_EQ(formatted.size(), 7u);
}

TEST(ScpiRouterUnitTest, CoversReadOnlySafetyCompoundAbortChannelSpacesAndIeee488Args) {
    const ScopedTempPath tmp_dir("astrolabe_unit_scpi_router");
    std::filesystem::create_directories(tmp_dir.path());
    auto store = std::make_shared<SqliteCalibrationStore>((tmp_dir.path() / "cal.db").string());
    ASSERT_TRUE(store->initialize().has_value());
    auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::X410, "VIRT-X410-SCPI");
    dev->set_tx_loopback(true);
    HostEngine engine(std::move(dev), store, 2);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ASSERT_TRUE(engine.standards().register_module(standards::create_lte_module()).has_value());
    ASSERT_TRUE(engine.initialize().has_value());
    ScpiRouter router(engine);

    EXPECT_FALSE(router.is_read_only_line("VSA::FREQ?"));
    EXPECT_FALSE(router.is_read_only_line("*IDN? 1"));
    (void)router.execute_line("VSG:WAVE:LOAD \"unterminated");
    EXPECT_TRUE(router.execute_line("SYST:ERR?")->rfind("-102,", 0) == 0);

    ASSERT_TRUE(router.execute_read_only_line("LTE:CC0:BW?", "GLOBAL").has_value());
    EXPECT_FALSE(router.snapshot_inst("GLOBAL")->standard_params.contains("LTE"));
    (void)router.execute_line("LTE:CC0:BW");
    EXPECT_TRUE(router.execute_line("SYST:ERR?")->rfind("-109,", 0) == 0);

    // Compound line error aborts subsequent non-query commands (never keys RF ON!)
    (void)router.execute_line("VSG:POW BAD_NUM; :VSG:PLAY:STAT ON,GPRF");
    EXPECT_FALSE(engine.device().is_tx_active());
    EXPECT_EQ(*router.execute_line("VSG:PLAY:STAT?"), "0");
    (void)router.execute_line("*CLS");

    // Parameterless IEEE 488.2 common commands reject trailing args with -108
    (void)router.execute_line("VSA:FREQ 5.32e9");
    (void)router.execute_line("*RST 1");
    EXPECT_TRUE(router.execute_line("SYST:ERR?")->rfind("-108,", 0) == 0);
    EXPECT_NEAR(engine.vsa_config().center_freq_hz, 5.32e9, 1.0);
    EXPECT_EQ(*router.execute_line("*IDN? 1"), "ERROR");
    EXPECT_TRUE(router.execute_line("SYST:ERR?")->rfind("-108,", 0) == 0);

    // Multi-channel INST2 {1, 2} supports both physical (1,2) round-trip and relative (0,1), never mixed (0,2)
    ASSERT_TRUE(router.register_inst({"INST2", {1, 2}, 0}).has_value());
    (void)router.execute_line("*CLS", "INST2");
    (void)router.execute_line("VSA:CHAN 1,2", "INST2");
    EXPECT_EQ(*router.execute_line("VSA:CHAN?", "INST2"), "1,2");
    EXPECT_TRUE(router.execute_line("SYST:ERR?", "INST2")->rfind("0,", 0) == 0);
    (void)router.execute_line("VSA:CHAN 0,1", "INST2");
    EXPECT_EQ(*router.execute_line("VSA:CHAN?", "INST2"), "1,2");
    (void)router.execute_line("VSA:CHAN 0,2", "INST2");
    EXPECT_TRUE(router.execute_line("SYST:ERR?", "INST2")->rfind("-222,", 0) == 0);
}

TEST(ScpiRouterUnitTest, LongFormIndexedRoutingAndDirectInstActions) {
    const ScopedTempPath tmp_dir("astrolabe_unit_scpi_actions");
    std::filesystem::create_directories(tmp_dir.path());
    auto store = std::make_shared<SqliteCalibrationStore>((tmp_dir.path() / "cal.db").string());
    ASSERT_TRUE(store->initialize().has_value());
    auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::X410, "VIRT-X410-ACT");
    dev->set_tx_loopback(true);
    HostEngine engine(std::move(dev), store, 2);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ASSERT_TRUE(engine.initialize().has_value());
    ScpiRouter router(engine);

    (void)router.execute_line("ROUTe:INSTance1:BIND 0");
    EXPECT_TRUE(router.has_inst("INST1"));
    ASSERT_TRUE(router.set_inst_fixture("INST1", "JIG_UNIT").has_value());
    EXPECT_FALSE(router.set_inst_fixture("UNKNOWN_INST", "JIG_UNIT").has_value());

    const auto wf_stem = (tmp_dir.path() / "unit_gprf").string();
    ASSERT_TRUE(engine.generate_waveform_file(wf_stem, "GPRF", {{"mode", "cw"}, {"srate", "4e6"}}).has_value());
    VsaConfigPatch vsa_p;
    vsa_p.center_freq_hz = 5.18e9;
    vsa_p.ref_level_dbm = 0.0;
    ASSERT_TRUE(router.patch_inst_vsa("INST1", vsa_p).has_value());
    VsgConfigPatch vsg_p;
    vsg_p.center_freq_hz = 5.18e9;
    vsg_p.power_dbm = -10.0;
    ASSERT_TRUE(router.patch_inst_vsg("INST1", vsg_p).has_value());
    ASSERT_TRUE(router.load_inst_waveform("INST1", wf_stem).has_value());
    ASSERT_TRUE(router.start_inst_vsg("INST1", "", {}).has_value());

    ASSERT_TRUE(router.capture_inst_stitched_spectrum("INST1", 40e6, 200e3).has_value());
    EXPECT_TRUE(router.last_spectrum_for("INST1").has_value());
    ASSERT_TRUE(router.initiate_inst_measurement("INST1", "GPRF", {}).has_value());
    (void)router.execute_line("ROUTe:INSTance1:CONFig GPRF,5.18e9");
    ASSERT_TRUE(router.run_parallel_stations_and_record().has_value());
    EXPECT_EQ(*router.execute_line("FETCh:INSTance1:PASS?", "GLOBAL"), "1");

    ASSERT_TRUE(router.stop_inst_vsg("INST1").has_value());
    EXPECT_FALSE(router.snapshot_inst("INST1")->vsg_cfg.playing);
    const auto hist = router.recent_history("INST1", 10);
    ASSERT_GE(hist.size(), 1u);
    EXPECT_NE(router.history_result_by_id(hist[0].id), nullptr);
    EXPECT_EQ(router.history_result_by_id(999999), nullptr);
}

TEST(ScpiSubsystemsAndTcpServerTest, CoversCalVsaVsgRouteFetchOverRawTcp) {
    const ScopedTempPath tmp_dir("astrolabe_unit_scpi_tcp1");
    std::filesystem::create_directories(tmp_dir.path());
    auto store = std::make_shared<SqliteCalibrationStore>((tmp_dir.path() / "cal.db").string());
    ASSERT_TRUE(store->initialize().has_value());
    auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::B200, "VIRT-TCP-1");
    HostEngine engine(std::move(dev), store, 2);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ASSERT_TRUE(engine.initialize().has_value());

    ScpiRouter router(engine);
    TcpScpiServer tcp(router, "127.0.0.1", 0);
    ASSERT_TRUE(tcp.start().has_value());
    TcpClientSocket cli(tcp.bound_port());
    ASSERT_TRUE(cli.valid());
    auto tcp_exec = [&](std::string_view cmd, bool expect_reply) -> std::string {
        const std::string wire = std::string(cmd) + "\n";
        EXPECT_TRUE(detail::send_exact_bytes(cli.fd(), wire.data(), wire.size()));
        if (!expect_reply) return {};
        std::string line;
        char ch = 0;
        while (detail::recv_some_bytes_timeout(cli.fd(), &ch, 1, 2000) > 0) {
            if (ch == '\n') break;
            if (ch != '\r') line.push_back(ch);
        }
        return line;
    };

    EXPECT_NE(tcp_exec("*IDN?", true).find("Astrolabe"), std::string::npos);
    EXPECT_NE(tcp_exec("HW:CAP?", true).find("backend=virtual"), std::string::npos);
    (void)tcp_exec("VSA:FREQ 5.18e9; :VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL -10; :VSA:CAPT:TIME 0.001; "
                   ":VSA:CAPT:COUN 1; :VSA:TRIG:SOUR IMM; :VSA:TRIG:LEV -25; :VSA:LOSS 1.5; :VSA:LOSS AUTO; "
                   ":VSA:GAIN 30; :VSA:GAIN AUTO; :VSA:MASK:STIT AUTO; :VSA:MASK:AGAI ON", false);
    EXPECT_FALSE(tcp_exec("VSA:GAIN:EFF?; :VSA:LOSS:EFF?; :VSA:TRIG?", true).empty());
    (void)tcp_exec("ROUT:FIXT JIG_CAL; :ROUT:VSA1:LOSS:TABL 5.18e9,2.0; :ROUT:VSG1:LOSS:ADD 5.18e9,1.5", false);
    EXPECT_FALSE(tcp_exec("CAL:VSA:MEAS? -8.0; :CAL:FREQ:MEAS? 500.0", true).empty());
    (void)tcp_exec("VSG:FREQ 5.18e9; :VSG:POW -10; :CAL:VSG:CW ON,10e3,50", false);
    EXPECT_EQ(tcp_exec("CAL:VSG:CW?", true), "1");
    EXPECT_FALSE(tcp_exec("CAL:VSG:MEAS? -12.0", true).empty());
    (void)tcp_exec("CAL:VSG:CW OFF; :CAL:VSA:POIN 5.18e9,30,0,-3.25; :CAL:VSG:OFFS 5.18e9,50,1.0", false);
    EXPECT_EQ(tcp_exec("CAL:COMM?", true), "1");
    (void)tcp_exec("ROUT:FIXT DEFAULT; :GPRF:INIT", false);
    EXPECT_FALSE(tcp_exec("FETC:GPRF:ALL?; :FETC:GPRF:SUMM?; :FETC:GPRF:POW?", true).empty());

    cli.close();
    tcp.stop();
}

TEST(ScpiSubsystemsAndTcpServerTest, CoversIeee488RegistersBlockErrorsAndQueueOverflow) {
    const ScopedTempPath tmp_dir("astrolabe_unit_scpi_tcp2");
    std::filesystem::create_directories(tmp_dir.path());
    auto store = std::make_shared<SqliteCalibrationStore>((tmp_dir.path() / "cal.db").string());
    ASSERT_TRUE(store->initialize().has_value());
    auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::B200, "VIRT-TCP-2");
    HostEngine engine(std::move(dev), store, 2);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ASSERT_TRUE(engine.initialize().has_value());

    ScpiRouter router(engine);
    TcpScpiServer tcp(router, "127.0.0.1", 0);
    ASSERT_TRUE(tcp.start().has_value());
    TcpClientSocket cli(tcp.bound_port());
    ASSERT_TRUE(cli.valid());
    auto tcp_exec = [&](std::string_view cmd, bool expect_reply) -> std::string {
        const std::string wire = std::string(cmd) + "\n";
        EXPECT_TRUE(detail::send_exact_bytes(cli.fd(), wire.data(), wire.size()));
        if (!expect_reply) return {};
        std::string line;
        char ch = 0;
        while (detail::recv_some_bytes_timeout(cli.fd(), &ch, 1, 2000) > 0) {
            if (ch == '\n') break;
            if (ch != '\r') line.push_back(ch);
        }
        return line;
    };

    (void)tcp_exec("VSG:POW -12.0; :VSG:POW:STAT 0", false);
    EXPECT_EQ(tcp_exec("VSG:POW?", true), "-12.000");
    EXPECT_TRUE(tcp_exec("SYST:ERR?", true).rfind("-113,", 0) == 0);
    EXPECT_EQ(tcp_exec("*TST?", true), "0");
    (void)tcp_exec("*CLS; *ESE 255; *OPC", false);
    EXPECT_EQ(tcp_exec("*ESR?", true), "1");
    EXPECT_EQ(tcp_exec("*STB?", true), "0");
    (void)tcp_exec("*SRE 255", false);
    EXPECT_EQ(tcp_exec("*SRE?", true), "191");
    (void)tcp_exec("*SRE 0; *CLS", false);
    (void)tcp_exec("ROUT:FOOBAR:LOSS:TABL 5.18e9,2.0", false);
    EXPECT_TRUE(tcp_exec("SYST:ERR?", true).rfind("-113,", 0) == 0);
    (void)tcp_exec("VSG:WAVE:LOAD #21A", false);
    EXPECT_TRUE(tcp_exec("SYST:ERR?", true).rfind("-161,", 0) == 0);
    for (int i = 0; i < 70; ++i) (void)router.execute_line("BOGUS_CMD_" + std::to_string(i));
    std::string last_popped;
    for (int i = 0; i < 64; ++i) last_popped = tcp_exec("SYST:ERR?", true);
    EXPECT_EQ(last_popped, "-350,\"Queue overflow\"");
    EXPECT_TRUE(tcp_exec("SYST:ERR?", true).rfind("0,", 0) == 0);

    cli.close();
    tcp.stop();
}

TEST(ScpiRouterUnitTest, NumericSuffixesNonDecimalExtraArgsEmptyCompoundAndNoDedup) {
    const ScopedTempPath tmp_dir("astrolabe_unit_scpi_num_syntax");
    std::filesystem::create_directories(tmp_dir.path());
    auto store = std::make_shared<SqliteCalibrationStore>((tmp_dir.path() / "cal.db").string());
    ASSERT_TRUE(store->initialize().has_value());
    auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::X410, "VIRT-NUM");
    HostEngine engine(std::move(dev), store, 2);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ASSERT_TRUE(engine.standards().register_module(standards::create_lte_module()).has_value());
    ASSERT_TRUE(engine.initialize().has_value());
    ScpiRouter router(engine);

    (void)router.execute_line(
        "VSA:FREQ 2.45 GHZ; :VSA:SRAT 20 MAHZ; :VSA:BW 10 MHZ; :VSA:TIME 500 US; "
        ":VSA:REFL -10.5 DBM; :VSA:LOSS 2.5 DB; :VSA:COUN #Q10; "
        ":VSG:FREQ 5180 MHZ; :VSG:POW -12 DBM; :VSG:PLAY:COUN #H10; *ESE #HFF; *SRE #B00100100");
    EXPECT_TRUE(router.execute_line("SYST:ERR?")->rfind("0,", 0) == 0);
    EXPECT_NEAR(engine.vsa_config().center_freq_hz, 2.45e9, 1.0);
    EXPECT_NEAR(engine.vsa_config().sample_rate_hz, 20e6, 1.0);
    EXPECT_NEAR(engine.vsa_config().capture_time_s, 500e-6, 1e-9);
    EXPECT_EQ(engine.vsa_config().capture_count, 8u);
    EXPECT_EQ(engine.vsg_config().repeat_count, 16u);
    EXPECT_EQ(*router.execute_line("*ESE?"), "255");
    EXPECT_EQ(*router.execute_line("*SRE?"), "36");

    for (const char* bad_sfx : {"VSA:FREQ 2.45 MS", "VSA:TIME 10 GHZ", "VSA:REFL 5 DB", "VSA:LOSS 5 DBM", "*ESE 10 HZ"}) {
        (void)router.execute_line(bad_sfx);
        EXPECT_TRUE(router.execute_line("SYST:ERR?")->rfind("-131,", 0) == 0) << bad_sfx;
    }
    for (const char* extra : {"VSA:FREQ? 1", "VSA:FREQ 2.4e9,2.5e9", "FETC:GPRF:POW? 1", "LTE:MASK:STIT? 20,40,100e3,999"}) {
        (void)router.execute_line(extra);
        EXPECT_TRUE(router.execute_line("SYST:ERR?")->rfind("-108,", 0) == 0) << extra;
    }
    (void)router.execute_line("VSA:FREQ 2.4e9;; :VSA:SRAT 10e6");
    EXPECT_TRUE(router.execute_line("SYST:ERR?")->rfind("-102,", 0) == 0);
    (void)router.execute_line("VSG:WAVE:LOAD #0abcd");
    EXPECT_TRUE(router.execute_line("SYST:ERR?")->rfind("-161,", 0) == 0);

    // Repeated identical errors in a compound line are NOT deduplicated.
    (void)router.execute_line("BOGUS?; :BOGUS?");
    EXPECT_TRUE(router.execute_line("SYST:ERR?")->rfind("-113,", 0) == 0);
    EXPECT_TRUE(router.execute_line("SYST:ERR?")->rfind("-113,", 0) == 0);
    EXPECT_TRUE(router.execute_line("SYST:ERR?")->rfind("0,", 0) == 0);
}

TEST(ScpiRouterUnitTest, GlobalResetRebindTxCleanupFetchInstSharedFixtureAndSrqRqs) {
    const ScopedTempPath tmp_dir("astrolabe_unit_scpi_inst_srq");
    std::filesystem::create_directories(tmp_dir.path());
    auto store = std::make_shared<SqliteCalibrationStore>((tmp_dir.path() / "cal.db").string());
    ASSERT_TRUE(store->initialize().has_value());
    auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::X410, "VIRT-INST");
    dev->set_tx_loopback(true);
    HostEngine engine(std::move(dev), store, 2);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ASSERT_TRUE(engine.initialize().has_value());
    ScpiRouter router(engine);

    (void)router.execute_line("ROUT:INST1:BIND 0; :ROUT:INST2:BIND 1");
    (void)router.execute_line("VSG:FREQ 5.18e9; :VSG:POW -15; :VSG:PLAY:STAT ON,GPRF", "INST1");
    ASSERT_EQ(*router.execute_line("VSG:PLAY:STAT?", "INST1"), "1");
    (void)router.execute_line("ROUT:INST1:BIND 2");
    EXPECT_FALSE(engine.device().is_tx_active());
    (void)router.execute_line("ROUT:INST1:BIND 0");

    (void)router.execute_line("VSA:FREQ 5.18e9; :VSA:REFL 0; :GPRF:INIT", "INST1");
    EXPECT_NE(*router.execute_line("FETC:INST1:POW?", "GLOBAL"), "NAN");
    EXPECT_NE(*router.execute_line("FETC:INST1:POW?", "INST1"), "NAN");

    (void)router.execute_line("ROUT:FIXT JIG_S", "INST1");
    (void)router.execute_line(
        "ROUT:FIXT JIG_S; :VSA:FREQ 5.18e9; :VSA:REFL 0; :VSG:FREQ 5.18e9; :VSG:POW -15; "
        ":VSG:PLAY:STAT ON,GPRF; :GPRF:INIT",
        "INST2");
    auto read_pow_dbm = [&]() {
        const auto s = *router.execute_line("FETC:GPRF:POW?", "INST2");
        return parse_double(s.substr(0, s.find(',')));
    };
    const auto p_before = read_pow_dbm();
    ASSERT_TRUE(p_before.has_value());
    (void)router.execute_line("ROUT:VSG2:LOSS:TABL 5.18e9,4.0", "INST1");
    (void)router.execute_line("GPRF:INIT", "INST2");
    const auto p_after = read_pow_dbm();
    ASSERT_TRUE(p_after.has_value());
    EXPECT_NEAR(*p_after - *p_before, 4.0, 0.3);

    // GLOBAL *RST resets non-global RF state while preserving bindings and re-binding stations.
    (void)router.execute_line("*RST", "GLOBAL");
    EXPECT_EQ(*router.execute_line("ROUT:FIXT?", "INST1"), "DEFAULT");
    EXPECT_EQ(*router.execute_line("FETC:INST1:POW?", "GLOBAL"), "NAN");
    EXPECT_TRUE(router.execute_line("SYST:ERR?", "GLOBAL")->rfind("-230,", 0) == 0);
    (void)router.execute_line("ROUT:INST1:CONF GPRF,5.18e9");
    EXPECT_TRUE(router.execute_line("SYST:ERR?")->rfind("0,", 0) == 0);
}

TEST(ScpiRouterUnitTest, Ieee488MssVsSerialPollRqsAndCoalescedSrq) {
    const ScopedTempPath tmp_dir("astrolabe_unit_scpi_srq");
    std::filesystem::create_directories(tmp_dir.path());
    auto store = std::make_shared<SqliteCalibrationStore>((tmp_dir.path() / "cal.db").string());
    ASSERT_TRUE(store->initialize().has_value());
    auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::B200, "VIRT-SRQ");
    HostEngine engine(std::move(dev), store, 2);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ASSERT_TRUE(engine.initialize().has_value());
    ScpiRouter router(engine);

    int srq_count = 0;
    std::uint8_t last_srq_stb = 0;
    const auto lid = router.add_srq_listener([&](std::string_view, std::uint8_t stb) {
        ++srq_count;
        last_srq_stb = stb;
    });
    (void)router.execute_line("*CLS; *ESE 32; *SRE 36");
    (void)router.execute_line("BOGUS_ONE; :BOGUS_TWO");
    EXPECT_EQ(srq_count, 1);
    EXPECT_NE(last_srq_stb & 0x44u, 0u);
    EXPECT_NE(router.status_byte("GLOBAL") & 0x40u, 0u);
    EXPECT_NE(router.read_serial_poll_stb("GLOBAL") & 0x40u, 0u);
    EXPECT_EQ(router.read_serial_poll_stb("GLOBAL") & 0x40u, 0u);
    EXPECT_NE(router.status_byte("GLOBAL") & 0x40u, 0u);
    router.remove_srq_listener(lid);
}

TEST(ScpiRouterUnitTest, ErrorSanitizationRuleCodesResetIsolationAndBounds) {
    const ScopedTempPath tmp_dir("astrolabe_unit_scpi_bounds");
    std::filesystem::create_directories(tmp_dir.path());
    auto store = std::make_shared<SqliteCalibrationStore>((tmp_dir.path() / "cal.db").string());
    ASSERT_TRUE(store->initialize().has_value());
    auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::X410, "VIRT-BOUNDS");
    HostEngine engine(std::move(dev), store, 2);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ASSERT_TRUE(engine.standards().register_module(standards::create_lte_module()).has_value());
    ASSERT_TRUE(engine.initialize().has_value());
    ScpiRouter router(engine);

    // 1. Declarative query with extra arg returns "ERROR" + single -108 (no spurious -113).
    EXPECT_EQ(*router.execute_line("LTE:CC0:BW? 1"), "ERROR");
    EXPECT_EQ(router.execute_line("SYST:ERR?")->rfind("-108,", 0), 0u);
    EXPECT_EQ(router.execute_line("SYST:ERR?")->rfind("0,", 0), 0u);

    // 2. Control characters (\n, \r) in error detail and text setters are sanitized/rejected.
    (void)router.execute_line("VSA:TRIG:SOUR #13A\nB");
    const auto err_line = *router.execute_line("SYST:ERR?");
    EXPECT_EQ(err_line.find('\n'), std::string::npos);
    EXPECT_EQ(err_line.find('\r'), std::string::npos);
    for (const char* bad_cmd : {"ROUT:FIXT #13A\nB", "LTE:MODE #13A\nB", "LTE:CONF #13A\nB",
                                "LTE:CONF mode=#13X\nY", "LTE:BW #13A\nB", "SYST:LOG:DIR #13A\nB",
                                "VSG:WAVE:LOAD #13A\nB", "VSG:WAVE:GEN? #13A\nB,GPRF"}) {
        (void)router.execute_line(std::string("*CLS; :") + bad_cmd);
        const auto e = *router.execute_line("SYST:ERR?");
        EXPECT_TRUE(e.rfind("-104,", 0) == 0 || e.rfind("-161,", 0) == 0) << bad_cmd << " -> " << e;
    }
    EXPECT_EQ(router.execute_line("ROUT:FIXT?")->find('\n'), std::string::npos);
    EXPECT_EQ(router.execute_line("LTE:CONF?")->find('\n'), std::string::npos);

    // 3. Unknown arg, overflow/underflow, suffix precedence, & compound-line mutating query abort.
    (void)router.execute_line("*CLS; :ROUT:PORT1:LOSS:CLE BOGUS");
    EXPECT_EQ(router.execute_line("SYST:ERR?")->rfind("-224,", 0), 0u);
    for (const auto& [cmd, pfx] : std::array<std::pair<const char*, const char*>, 6>{{
             {"VSA:FREQ 1e400", "-222,"}, {"VSA:FREQ 1e400@@@", "-104,"},
             {"VSA:FREQ 1e400 MS", "-131,"}, {"*ESE #HFFFFFFFFFFFFFFFFFFZZZ", "-104,"},
             {"*ESE #HFFFFFFFFFFFFFFFFFF", "-222,"}, {"ROUT:PORT1:LOSS:ADD -1e6,1.0", "-222,"},
         }}) {
        const std::string prefix = (cmd[0] == '*') ? "*CLS; " : "*CLS; :";
        (void)router.execute_line(prefix + cmd);
        EXPECT_EQ(router.execute_line("SYST:ERR?")->rfind(pfx, 0), 0u) << cmd;
    }
    (void)router.execute_line("*CLS; :VSA:LOSS 1e-400");
    EXPECT_EQ(*router.execute_line("VSA:LOSS?"), "0.0000");
    const std::uint64_t cal_ver_before = engine.device().active_calibration_version();
    EXPECT_EQ(*router.execute_line("VSA:FREQ BAD; :CAL:COMM?"), "ERROR");
    EXPECT_EQ(engine.device().active_calibration_version(), cal_ver_before);

    // 4. Duplicate channels on GLOBAL rejected; isolated INST1 *RST clears INST1 result cleanly.
    (void)router.execute_line("*CLS; :VSA:CHAN 0,0");
    EXPECT_NE(router.execute_line("SYST:ERR?")->rfind("0,", 0), 0u);
    (void)router.execute_line("ROUT:INST1:BIND 0; :ROUT:INST1:CONF GPRF,5.18e9");
    (void)router.execute_line("VSA:FREQ 5.18e9; :VSA:REFL 0; :GPRF:INIT", "INST1");
    ASSERT_NE(*router.execute_line("FETC:INST1:POW?", "INST1"), "NAN");
    (void)router.execute_line("*RST", "INST1");
    EXPECT_EQ(*router.execute_line("FETC:INST1:POW?", "INST1"), "NAN");
}

} // namespace
} // namespace astrolabe::test
