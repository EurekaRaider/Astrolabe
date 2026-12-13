#include "../test_utils.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/scpi/hislip_server.hpp>
#include <astrolabe/scpi/managed_tcp_listener.hpp>
#include <astrolabe/scpi/scpi_parser.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/scpi/visa_transport.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>
#include <astrolabe/standards/lte/lte_module.hpp>

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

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

class ClientSocket {
public:
    explicit ClientSocket(std::uint16_t port) {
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
        if (connect(static_cast<SOCKET>(fd_), reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) !=
            0) {
            detail::close_socket_fd(fd_);
            fd_ = -1;
        }
#else
        if (::connect(static_cast<int>(fd_), reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) !=
            0) {
            detail::close_socket_fd(fd_);
            fd_ = -1;
        }
#endif
    }
    ~ClientSocket() { close(); }
    ClientSocket(const ClientSocket&) = delete;
    ClientSocket& operator=(const ClientSocket&) = delete;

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

struct HislipFrame {
    std::uint8_t msg_type{0};
    std::uint8_t ctrl{0};
    std::uint32_t param{0};
    std::string payload;
};

void write_be32(std::uint8_t* p, std::uint32_t v) noexcept {
    p[0] = static_cast<std::uint8_t>((v >> 24) & 0xFFu);
    p[1] = static_cast<std::uint8_t>((v >> 16) & 0xFFu);
    p[2] = static_cast<std::uint8_t>((v >> 8) & 0xFFu);
    p[3] = static_cast<std::uint8_t>(v & 0xFFu);
}

std::uint32_t read_be32(const std::uint8_t* p) noexcept {
    return (static_cast<std::uint32_t>(p[0]) << 24) |
           (static_cast<std::uint32_t>(p[1]) << 16) |
           (static_cast<std::uint32_t>(p[2]) << 8) |
           static_cast<std::uint32_t>(p[3]);
}

bool send_hs(const ClientSocket& s,
             std::uint8_t msg_type,
             std::uint8_t ctrl,
             std::uint32_t param,
             std::string_view payload = {}) {
    std::array<std::uint8_t, 16> hdr{};
    hdr[0] = 'H';
    hdr[1] = 'S';
    hdr[2] = msg_type;
    hdr[3] = ctrl;
    write_be32(hdr.data() + 4, param);
    write_be32(hdr.data() + 8, static_cast<std::uint32_t>(payload.size() >> 32));
    write_be32(hdr.data() + 12, static_cast<std::uint32_t>(payload.size() & 0xFFFFFFFFu));
    if (!detail::send_exact_bytes(s.fd(), hdr.data(), hdr.size())) return false;
    if (!payload.empty()) {
        return detail::send_exact_bytes(s.fd(), payload.data(), payload.size());
    }
    return true;
}

bool recv_hs(const ClientSocket& s, HislipFrame& out, int timeout_ms = 2000) {
    std::array<std::uint8_t, 16> hdr{};
    if (!detail::recv_exact_bytes_timeout(s.fd(), hdr.data(), hdr.size(), timeout_ms)) {
        return false;
    }
    if (hdr[0] != 'H' || hdr[1] != 'S') return false;
    out.msg_type = hdr[2];
    out.ctrl = hdr[3];
    out.param = read_be32(hdr.data() + 4);
    const std::uint64_t plen =
        (static_cast<std::uint64_t>(read_be32(hdr.data() + 8)) << 32) | read_be32(hdr.data() + 12);
    out.payload.resize(static_cast<std::size_t>(plen));
    if (plen > 0 &&
        !detail::recv_exact_bytes_timeout(s.fd(), out.payload.data(), out.payload.size(),
                                          timeout_ms)) {
        return false;
    }
    return true;
}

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

TEST(ScpiRouterUnitTest, CoversDirectActionsReadOnlySafetyAndLongFormIndexedRouting) {
    const auto tmp_dir = std::filesystem::temp_directory_path() / "astrolabe_unit_scpi_router";
    std::filesystem::create_directories(tmp_dir);
    const auto db_path = (tmp_dir / "cal.db").string();
    std::filesystem::remove(db_path);

    auto store = std::make_shared<SqliteCalibrationStore>(db_path);
    ASSERT_TRUE(store->initialize().has_value());
    auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::X410,
                                                      "VIRT-X410-SCPI");
    dev->set_tx_loopback(true);

    HostEngine engine(std::move(dev), store, 2);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ASSERT_TRUE(engine.standards().register_module(standards::create_lte_module()).has_value());
    ASSERT_TRUE(engine.initialize().has_value());

    ScpiRouter router(engine);

    // Syntax errors record -102 in SYST:ERR? instead of silently executing
    EXPECT_FALSE(router.is_read_only_line("VSA::FREQ?"));
    (void)router.execute_line("VSG:WAVE:LOAD \"unterminated");
    const auto syn_err = router.execute_line("SYST:ERR?");
    ASSERT_TRUE(syn_err.has_value());
    EXPECT_TRUE(syn_err->rfind("-102,", 0) == 0) << *syn_err;

    // C3 regression: read-only rule queries must NOT insert empty ParameterMap into standard_params
    const auto bw_q = router.execute_read_only_line("LTE:CC0:BW?", "GLOBAL");
    ASSERT_TRUE(bw_q.has_value());
    auto snap0 = router.snapshot_inst("GLOBAL");
    ASSERT_TRUE(snap0.has_value());
    EXPECT_FALSE(snap0->standard_params.contains("LTE"));

    // Rule error must release ctx.state_mu cleanly before pushing -109 to ctx.err_mu
    (void)router.execute_line("LTE:CC0:BW");
    const auto rule_err = router.execute_line("SYST:ERR?");
    ASSERT_TRUE(rule_err.has_value());
    EXPECT_TRUE(rule_err->rfind("-109,", 0) == 0) << *rule_err;
    ASSERT_TRUE(router.clear_inst_errors("GLOBAL").has_value());

    // Long-form ROUTe:INSTance1:BIND and direct router action APIs
    (void)router.execute_line("ROUTe:INSTance1:BIND 0");
    EXPECT_TRUE(router.has_inst("INST1"));
    ASSERT_TRUE(router.set_inst_fixture("INST1", "JIG_UNIT").has_value());
    EXPECT_FALSE(router.set_inst_fixture("UNKNOWN_INST", "JIG_UNIT").has_value());

    const auto wf_stem = (tmp_dir / "unit_gprf").string();
    ASSERT_TRUE(
        engine.generate_waveform_file(wf_stem, "GPRF", {{"mode", "cw"}, {"srate", "4e6"}})
            .has_value());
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

    // Measure while loopback CW is active, then verify long-form ROUT:INSTance1:CONF + FETCh:INSTance1
    ASSERT_TRUE(router.capture_inst_stitched_spectrum("INST1", 40e6, 200e3).has_value());
    EXPECT_TRUE(router.last_spectrum_for("INST1").has_value());
    ASSERT_TRUE(router.initiate_inst_measurement("INST1", "GPRF", {}).has_value());
    (void)router.execute_line("ROUTe:INSTance1:CONFig GPRF,5.18e9");
    auto par_rep = router.run_parallel_stations_and_record();
    ASSERT_TRUE(par_rep.has_value()) << par_rep.error().message;
    const auto fetc_long = router.execute_line("FETCh:INSTance1:PASS?", "GLOBAL");
    ASSERT_TRUE(fetc_long.has_value());
    EXPECT_EQ(*fetc_long, "1");

    ASSERT_TRUE(router.stop_inst_vsg("INST1").has_value());
    auto snap1 = router.snapshot_inst("INST1");
    ASSERT_TRUE(snap1.has_value());
    EXPECT_FALSE(snap1->vsg_cfg.playing);

    const auto hist = router.recent_history("INST1", 10);
    ASSERT_GE(hist.size(), 1u);
    EXPECT_NE(router.history_result_by_id(hist[0].id), nullptr);
    EXPECT_EQ(router.history_result_by_id(999999), nullptr);

    std::filesystem::remove_all(tmp_dir);
}

TEST(HislipServerUnitTest, LockUnlockContentionMultilineDataEndOrphanAsyncAndHandshakeTimeout) {
    const auto tmp_dir = std::filesystem::temp_directory_path() / "astrolabe_unit_hislip";
    std::filesystem::create_directories(tmp_dir);
    const auto db_path = (tmp_dir / "cal.db").string();
    std::filesystem::remove(db_path);

    auto store = std::make_shared<SqliteCalibrationStore>(db_path);
    ASSERT_TRUE(store->initialize().has_value());
    auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::B200,
                                                      "VIRT-B200-HS");
    HostEngine engine(std::move(dev), store, 2);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ScpiRouter router(engine);

    HislipServer server(router, "127.0.0.1", 0);
    server.set_handshake_timeout_ms(120);
    ASSERT_TRUE(server.start().has_value());
    const std::uint16_t port = server.bound_port();
    ASSERT_GT(port, 0u);

    // 1. Uninitialized socket handshake timeout (C6a): idle socket closes within ~120 ms!
    {
        ClientSocket idle(port);
        ASSERT_TRUE(idle.valid());
        std::uint8_t byte = 0;
        const long n = detail::recv_some_bytes_timeout(idle.fd(), &byte, 1, 600);
        EXPECT_EQ(n, 0) << "Expected clean server EOF after handshake timeout";
    }

    // 2. Open two full HiSLIP sessions (Sync + Async each)
    ClientSocket sync1(port), async1(port), sync2(port), async2(port);
    ASSERT_TRUE(sync1.valid() && async1.valid() && sync2.valid() && async2.valid());

    HislipFrame f{};
    ASSERT_TRUE(send_hs(sync1, 0, 0, (0x0101u << 16) | 0x4153u, "hislip0"));
    ASSERT_TRUE(recv_hs(sync1, f));
    ASSERT_EQ(f.msg_type, 1u);
    const auto sid1 = static_cast<std::uint16_t>(f.param & 0xFFFFu);

    ASSERT_TRUE(send_hs(async1, 16, 0, sid1));
    ASSERT_TRUE(recv_hs(async1, f));
    ASSERT_EQ(f.msg_type, 17u);

    ASSERT_TRUE(send_hs(sync2, 0, 0, (0x0101u << 16) | 0x4153u, "hislip0"));
    ASSERT_TRUE(recv_hs(sync2, f));
    const auto sid2 = static_cast<std::uint16_t>(f.param & 0xFFFFu);

    ASSERT_TRUE(send_hs(async2, 16, 0, sid2));
    ASSERT_TRUE(recv_hs(async2, f));
    ASSERT_EQ(f.msg_type, 17u);

    // 3. Exclusive Lock / Contention / LockInfo / Unlock (C5a)
    ASSERT_TRUE(send_hs(async1, 10, 1, 100)); // Exclusive lock request
    ASSERT_TRUE(recv_hs(async1, f));
    EXPECT_EQ(f.msg_type, 11u);
    EXPECT_EQ(f.ctrl, 1u); // Granted!

    ASSERT_TRUE(send_hs(async2, 10, 1, 30)); // Contending exclusive lock -> timeout (0)
    ASSERT_TRUE(recv_hs(async2, f));
    EXPECT_EQ(f.ctrl, 0u);

    ASSERT_TRUE(send_hs(async2, 12, 0, 0)); // AsyncLockInfo -> excl=1, shared=0
    ASSERT_TRUE(recv_hs(async2, f));
    EXPECT_EQ(f.msg_type, 13u);
    EXPECT_EQ(f.ctrl, 1u);
    EXPECT_EQ(f.param, 0u);

    ASSERT_TRUE(send_hs(async2, 10, 0, 0)); // Unlock by non-holder -> error (3)
    ASSERT_TRUE(recv_hs(async2, f));
    EXPECT_EQ(f.ctrl, 3u);

    ASSERT_TRUE(send_hs(async1, 10, 0, 0)); // viUnlock by holder -> success exclusive (1)!
    ASSERT_TRUE(recv_hs(async1, f));
    EXPECT_EQ(f.ctrl, 1u);

    // Shared lock between session 1 & session 2 with matching key
    ASSERT_TRUE(send_hs(async1, 10, 1, 50, "KEY_A"));
    ASSERT_TRUE(recv_hs(async1, f));
    EXPECT_EQ(f.ctrl, 1u);
    ASSERT_TRUE(send_hs(async2, 10, 1, 50, "KEY_A"));
    ASSERT_TRUE(recv_hs(async2, f));
    EXPECT_EQ(f.ctrl, 1u);
    ASSERT_TRUE(send_hs(async1, 12, 0, 0));
    ASSERT_TRUE(recv_hs(async1, f));
    EXPECT_EQ(f.ctrl, 0u);
    EXPECT_EQ(f.param, 2u);
    ASSERT_TRUE(send_hs(async1, 10, 0, 0));
    ASSERT_TRUE(recv_hs(async1, f));
    EXPECT_EQ(f.ctrl, 2u); // Shared lock released
    ASSERT_TRUE(send_hs(async2, 10, 0, 0));
    ASSERT_TRUE(recv_hs(async2, f));
    EXPECT_EQ(f.ctrl, 2u);

    // 4. Chunked Data (6) + Multi-line DataEnd (7) execution (C5b)
    ASSERT_TRUE(send_hs(sync1, 6, 0, 1, "VSA:FREQ 2.45e9\n"));
    ASSERT_TRUE(send_hs(sync1, 7, 0, 2, "VSA:FREQ?\n*OPC?\n"));
    ASSERT_TRUE(recv_hs(sync1, f));
    EXPECT_EQ(f.msg_type, 7u);
    EXPECT_EQ(f.payload, "2450000000.00\n1\n");

    // 5. Closing Sync1 immediately shuts down paired Async1 (C6b) without leaking session!
    sync1.close();
    std::uint8_t dummy = 0;
    const long eof_rc = detail::recv_some_bytes_timeout(async1.fd(), &dummy, 1, 600);
    EXPECT_LE(eof_rc, 0) << "Orphaned Async channel did not shut down when Sync disconnected!";

    server.stop();
    std::filesystem::remove_all(tmp_dir);
}

TEST(ScpiSubsystemsAndTcpServerTest, CoversCalVsaVsgRouteFetchAndRawTcpTransport) {
    const auto tmp_dir = std::filesystem::temp_directory_path() / "astrolabe_unit_scpi_full";
    std::filesystem::create_directories(tmp_dir);
    const auto db_path = (tmp_dir / "cal.db").string();
    std::filesystem::remove(db_path);

    auto store = std::make_shared<SqliteCalibrationStore>(db_path);
    ASSERT_TRUE(store->initialize().has_value());
    auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::B200, "VIRT-TCP-1");
    HostEngine engine(std::move(dev), store, 2);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ASSERT_TRUE(engine.standards().register_module(standards::create_lte_module()).has_value());
    ASSERT_TRUE(engine.initialize().has_value());

    ScpiRouter router(engine);
    TcpScpiServer tcp(router, "127.0.0.1", 0);
    ASSERT_TRUE(tcp.start().has_value());
    ASSERT_GT(tcp.bound_port(), 0u);

    ClientSocket cli(tcp.bound_port());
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

    // Exercise VSA, VSG, ROUT, CAL, SYST:LOG, and FETC command trees
    (void)tcp_exec(
        "VSA:FREQ 5.18e9; :VSA:SRAT 10e6; :VSA:BW 10e6; :VSA:REFL -10; :VSA:CAPT:TIME 0.001; "
        ":VSA:CAPT:COUN 1; :VSA:TRIG:SOUR IMM; :VSA:TRIG:LEV -25; :VSA:LOSS 1.5; :VSA:LOSS AUTO; "
        ":VSA:GAIN 30; :VSA:GAIN AUTO; :VSA:MASK:STIT AUTO; :VSA:MASK:AGAI ON",
        false);
    EXPECT_FALSE(tcp_exec("VSA:GAIN:EFF?; :VSA:LOSS:EFF?; :VSA:TRIG?", true).empty());

    (void)tcp_exec(
        "ROUT:FIXT JIG_CAL; :ROUT:VSA1:LOSS:TABL 5.18e9,2.0; :ROUT:VSG1:LOSS:ADD 5.18e9,1.5; "
        ":CAL:VSA:LOSS 2.0; :CAL:VSA:LOSS AUTO; :CAL:VSG:LOSS 1.5; :CAL:VSG:LOSS AUTO",
        false);
    EXPECT_FALSE(tcp_exec("ROUT:FIXT:LIST?; :ROUT:VSA1:LOSS:TABL?", true).empty());
    EXPECT_FALSE(tcp_exec("CAL:VSA:MEAS? -8.0; :CAL:FREQ:MEAS? 500.0", true).empty());

    (void)tcp_exec("VSG:FREQ 5.18e9; :VSG:POW -10; :VSG:PLAY:COUN 0; :CAL:VSG:CW ON,10e3,50", false);
    EXPECT_EQ(tcp_exec("CAL:VSG:CW?", true), "1");
    EXPECT_FALSE(tcp_exec("CAL:VSG:MEAS? -12.0", true).empty());
    (void)tcp_exec("CAL:VSG:CW OFF; :CAL:VSA:POIN 5.18e9,30,0,-3.25; :CAL:VSG:OFFS 5.18e9,50,1.0",
                   false);
    const std::string ver = tcp_exec("CAL:COMM?", true);
    EXPECT_EQ(ver, "1");
    EXPECT_NE(tcp_exec("CAL:STAT?", true).find("ver=1"), std::string::npos);
    (void)tcp_exec("CAL:ACT 1", false);

    (void)tcp_exec("ROUT:FIXT DEFAULT; :GPRF:INIT", false);
    EXPECT_FALSE(tcp_exec("FETC:GPRF:ALL?; :FETC:GPRF:SUMM?; :FETC:GPRF:POW?; :FETC:GPRF:FERR?",
                          true)
                     .empty());
    const auto log_dir = (tmp_dir / "logs").string();
    (void)tcp_exec("SYST:LOG:DIR \"" + log_dir + "\"; :SYST:LOG:LEV WARN; :SYST:LOG:STAT ON; "
                   ":SYST:LOG:ROT; :SYST:LOG:STAT OFF",
                   false);
    EXPECT_EQ(tcp_exec("SYST:LOG:LEV?", true), "WARN");
    EXPECT_NE(tcp_exec("SYST:LOG:STATus?", true).find("enabled=0"), std::string::npos);

    (void)tcp_exec("ROUT:VSG1:LOSS:CLE; :ROUT:FIXT:CLE JIG_CAL; *RST; *CLS", false);
    EXPECT_TRUE(tcp_exec("SYST:ERR?", true).rfind("0,", 0) == 0);

    // Deep-audit regressions: exact leaf matching rejects unknown sub-nodes without mutating parent,
    // and IEEE 488.2 status registers (*STB?, *ESR?, *ESE, *SRE, *TST?, *OPC) work cleanly.
    (void)tcp_exec("VSG:POW -12.0; :VSG:POW:STAT 0", false);
    EXPECT_EQ(tcp_exec("VSG:POW?", true), "-12.000");
    EXPECT_TRUE(tcp_exec("SYST:ERR?", true).rfind("-113,", 0) == 0);
    EXPECT_EQ(tcp_exec("*TST?", true), "0");
    (void)tcp_exec("*CLS; *ESE 255; *OPC", false);
    EXPECT_EQ(tcp_exec("*ESR?", true), "1");
    EXPECT_EQ(tcp_exec("*STB?", true), "0");

    cli.close();
    tcp.stop();
    std::filesystem::remove_all(tmp_dir);
}

} // namespace
} // namespace astrolabe::test
