#include "../test_utils.hpp"

#include <astrolabe/cal/calibration_store.hpp>
#include <astrolabe/engine/host_engine.hpp>
#include <astrolabe/hal/virtual/virtual_rf_device.hpp>
#include <astrolabe/scpi/hislip_server.hpp>
#include <astrolabe/scpi/managed_tcp_listener.hpp>
#include <astrolabe/scpi/scpi_router.hpp>
#include <astrolabe/standards/gprf/gprf_module.hpp>

#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <thread>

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

class HsSocket {
public:
    explicit HsSocket(std::uint16_t port) {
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
    ~HsSocket() { close(); }
    HsSocket(const HsSocket&) = delete;
    HsSocket& operator=(const HsSocket&) = delete;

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
    return (static_cast<std::uint32_t>(p[0]) << 24) | (static_cast<std::uint32_t>(p[1]) << 16) |
           (static_cast<std::uint32_t>(p[2]) << 8) | static_cast<std::uint32_t>(p[3]);
}

bool send_hs_hdr_only(const HsSocket& s,
                      std::uint8_t msg_type,
                      std::uint8_t ctrl,
                      std::uint32_t param,
                      std::uint64_t plen_bytes) {
    std::array<std::uint8_t, 16> hdr{};
    hdr[0] = 'H';
    hdr[1] = 'S';
    hdr[2] = msg_type;
    hdr[3] = ctrl;
    write_be32(hdr.data() + 4, param);
    write_be32(hdr.data() + 8, static_cast<std::uint32_t>(plen_bytes >> 32));
    write_be32(hdr.data() + 12, static_cast<std::uint32_t>(plen_bytes & 0xFFFFFFFFu));
    return detail::send_exact_bytes(s.fd(), hdr.data(), hdr.size());
}

bool send_hs(const HsSocket& s,
             std::uint8_t msg_type,
             std::uint8_t ctrl,
             std::uint32_t param,
             std::string_view payload = {}) {
    if (!send_hs_hdr_only(s, msg_type, ctrl, param, payload.size())) return false;
    return payload.empty() || detail::send_exact_bytes(s.fd(), payload.data(), payload.size());
}

bool recv_hs(const HsSocket& s, HislipFrame& out, int timeout_ms = 2000) {
    std::array<std::uint8_t, 16> hdr{};
    if (!detail::recv_exact_bytes_timeout(s.fd(), hdr.data(), hdr.size(), timeout_ms)) return false;
    if (hdr[0] != 'H' || hdr[1] != 'S') return false;
    out.msg_type = hdr[2];
    out.ctrl = hdr[3];
    out.param = read_be32(hdr.data() + 4);
    const std::uint64_t plen =
        (static_cast<std::uint64_t>(read_be32(hdr.data() + 8)) << 32) | read_be32(hdr.data() + 12);
    out.payload.resize(static_cast<std::size_t>(plen));
    return plen == 0 ||
           detail::recv_exact_bytes_timeout(s.fd(), out.payload.data(), out.payload.size(), timeout_ms);
}

std::uint16_t open_hs_pair(HsSocket& sync_s, HsSocket& async_s) {
    HislipFrame f{};
    EXPECT_TRUE(send_hs(sync_s, 0, 0, (0x0101u << 16) | 0x4153u, "hislip0"));
    EXPECT_TRUE(recv_hs(sync_s, f));
    EXPECT_EQ(f.msg_type, 1u);
    const auto sid = static_cast<std::uint16_t>(f.param & 0xFFFFu);
    EXPECT_TRUE(send_hs(async_s, 17, 0, sid));
    EXPECT_TRUE(recv_hs(async_s, f));
    EXPECT_EQ(f.msg_type, 18u);
    return sid;
}

TEST(HislipServerUnitTest, HandshakeTimeoutExclusiveAndSharedLockContention) {
    const ScopedTempPath tmp_dir("astrolabe_unit_hislip_locks");
    std::filesystem::create_directories(tmp_dir.path());
    auto store = std::make_shared<SqliteCalibrationStore>((tmp_dir.path() / "cal.db").string());
    ASSERT_TRUE(store->initialize().has_value());
    auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::B200, "VIRT-B200-HS");
    HostEngine engine(std::move(dev), store, 2);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ScpiRouter router(engine);

    HislipServer server(router, "127.0.0.1", 0);
    server.set_handshake_timeout_ms(120);
    ASSERT_TRUE(server.start().has_value());
    const std::uint16_t port = server.bound_port();

    {
        HsSocket idle(port);
        std::uint8_t byte = 0;
        EXPECT_EQ(detail::recv_some_bytes_timeout(idle.fd(), &byte, 1, 600), 0);
    }

    HsSocket sync1(port), async1(port), sync2(port), async2(port);
    (void)open_hs_pair(sync1, async1);
    (void)open_hs_pair(sync2, async2);

    HislipFrame f{};
    ASSERT_TRUE(send_hs(async1, 4, 1, 100) && recv_hs(async1, f));
    EXPECT_EQ(f.ctrl, 1u);
    ASSERT_TRUE(send_hs(async2, 4, 1, 30) && recv_hs(async2, f));
    EXPECT_EQ(f.ctrl, 0u);
    ASSERT_TRUE(send_hs(async2, 24, 0, 0) && recv_hs(async2, f));
    EXPECT_EQ(f.ctrl, 1u);
    ASSERT_TRUE(send_hs(async2, 4, 0, 0) && recv_hs(async2, f));
    EXPECT_EQ(f.ctrl, 3u);
    ASSERT_TRUE(send_hs(async1, 4, 0, 0) && recv_hs(async1, f));
    EXPECT_EQ(f.ctrl, 1u);

    ASSERT_TRUE(send_hs(async1, 4, 1, 50, "KEY_A") && recv_hs(async1, f) && f.ctrl == 1u);
    ASSERT_TRUE(send_hs(async2, 4, 1, 50, "KEY_A") && recv_hs(async2, f) && f.ctrl == 1u);
    ASSERT_TRUE(send_hs(async1, 4, 0, 0) && recv_hs(async1, f) && f.ctrl == 2u);
    ASSERT_TRUE(send_hs(async2, 4, 0, 0) && recv_hs(async2, f) && f.ctrl == 2u);

    server.stop();
}

TEST(HislipServerUnitTest, MultilineDataEndDeviceClearUnderLockAndNormativeErrors) {
    const ScopedTempPath tmp_dir("astrolabe_unit_hislip_clear");
    std::filesystem::create_directories(tmp_dir.path());
    auto store = std::make_shared<SqliteCalibrationStore>((tmp_dir.path() / "cal.db").string());
    ASSERT_TRUE(store->initialize().has_value());
    auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::B200, "VIRT-B200-HS2");
    HostEngine engine(std::move(dev), store, 2);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ScpiRouter router(engine);

    HislipServer server(router, "127.0.0.1", 0);
    ASSERT_TRUE(server.start().has_value());
    const std::uint16_t port = server.bound_port();

    HsSocket sync1(port), async1(port), sync2(port), async2(port);
    (void)open_hs_pair(sync1, async1);
    (void)open_hs_pair(sync2, async2);

    HislipFrame f{};
    ASSERT_TRUE(send_hs(sync1, 6, 0, 1, "VSA:FREQ 2.45e9\n"));
    ASSERT_TRUE(send_hs(sync1, 7, 0, 2, "VSA:FREQ?\n*OPC?\n") && recv_hs(sync1, f));
    EXPECT_EQ(f.payload, "2450000000.00\n1\n");

    // Invalid AsyncRemoteLocalControl control_code = 7 (> 6) -> kMsgError (3), kErrUnrecognizedControlCode (2)
    ASSERT_TRUE(send_hs(async1, 10, 7, 0) && recv_hs(async1, f));
    EXPECT_EQ(f.msg_type, 3u);
    EXPECT_EQ(f.ctrl, 2u);

    // Session 1 holds exclusive lock while Session 2's Sync channel blocks on DataEnd;
    // Session 2's viClear (AsyncDeviceClear + DeviceClearComplete) MUST abort wait immediately!
    ASSERT_TRUE(send_hs(async1, 4, 1, 500) && recv_hs(async1, f) && f.ctrl == 1u);
    ASSERT_TRUE(send_hs(sync2, 7, 0, 99, "*IDN?\n"));
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    ASSERT_TRUE(send_hs(async2, 19, 0, 0) && recv_hs(async2, f, 500));
    EXPECT_EQ(f.msg_type, 23u);
    ASSERT_TRUE(send_hs(sync2, 8, 0, 0) && recv_hs(sync2, f, 500));
    EXPECT_EQ(f.msg_type, 9u);
    ASSERT_TRUE(send_hs(async1, 4, 0, 0) && recv_hs(async1, f));

    // Oversized DataEnd header (> 16 MiB) -> kMsgError (3), kErrMessageTooLarge (4)
    HsSocket big_sync(port), big_async(port);
    (void)open_hs_pair(big_sync, big_async);
    ASSERT_TRUE(send_hs_hdr_only(big_sync, 7, 0, 1, 32ULL * 1024ULL * 1024ULL));
    ASSERT_TRUE(recv_hs(big_sync, f, 500));
    EXPECT_EQ(f.msg_type, 3u);
    EXPECT_EQ(f.ctrl, 4u);

    sync1.close();
    std::uint8_t dummy = 0;
    EXPECT_LE(detail::recv_some_bytes_timeout(async1.fd(), &dummy, 1, 600), 0);

    server.stop();
}

TEST(HislipServerUnitTest, PersistentDeviceClearDiscardAndSynchronizedRmtInterrupted) {
    const ScopedTempPath tmp_dir("astrolabe_unit_hislip_rmt");
    std::filesystem::create_directories(tmp_dir.path());
    auto store = std::make_shared<SqliteCalibrationStore>((tmp_dir.path() / "cal.db").string());
    ASSERT_TRUE(store->initialize().has_value());
    auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::B200, "VIRT-HS-RMT");
    HostEngine engine(std::move(dev), store, 2);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ScpiRouter router(engine);

    HislipServer server(router, "127.0.0.1", 0);
    ASSERT_TRUE(server.start().has_value());
    HsSocket sync_s(server.bound_port()), async_s(server.bound_port());
    (void)open_hs_pair(sync_s, async_s);

    HislipFrame f{};
    ASSERT_TRUE(send_hs(async_s, 19, 0, 0) && recv_hs(async_s, f, 500) && f.msg_type == 23u);
    // Data/DataEnd/Trigger sent before DeviceClearComplete must be silently discarded.
    ASSERT_TRUE(send_hs(sync_s, 6, 0, 1, "VSA:FREQ 3.33e9\n"));
    ASSERT_TRUE(send_hs(sync_s, 7, 0, 2, "*IDN?\n"));
    ASSERT_TRUE(send_hs(sync_s, 12, 0, 3));
    ASSERT_TRUE(send_hs(sync_s, 8, 0, 0) && recv_hs(sync_s, f, 500));
    EXPECT_EQ(f.msg_type, 9u);
    EXPECT_EQ(f.ctrl, 0u); // Synchronized mode selected by DeviceClearComplete(ctrl=0).

    ASSERT_TRUE(send_hs(sync_s, 7, 0, 4, "*CLS; :VSA:FREQ?\n") && recv_hs(sync_s, f, 500));
    EXPECT_EQ(f.msg_type, 7u);
    EXPECT_EQ(f.payload.find("3330000000"), std::string::npos);

    // Next query without RMT-Delivered=1 in Synchronized mode triggers -410 Query INTERRUPTED.
    ASSERT_TRUE(send_hs(sync_s, 7, 0, 5, "SYST:ERR?\n") && recv_hs(sync_s, f, 500));
    EXPECT_EQ(f.payload.rfind("-410,", 0), 0u);
    // Setting RMT-Delivered=1 on DataEnd clears rmt_pending with no error.
    ASSERT_TRUE(send_hs(sync_s, 7, 1, 6, "SYST:ERR?\n") && recv_hs(sync_s, f, 500));
    EXPECT_EQ(f.payload.rfind("0,", 0), 0u);
    // Setting RMT-Delivered=1 on AsyncStatusQuery also clears rmt_pending.
    ASSERT_TRUE(send_hs(async_s, 21, 1, 6) && recv_hs(async_s, f, 500) && f.msg_type == 22u);
    ASSERT_TRUE(send_hs(sync_s, 7, 0, 7, "SYST:ERR?\n") && recv_hs(sync_s, f, 500));
    EXPECT_EQ(f.payload.rfind("0,", 0), 0u);

    server.stop();
}

TEST(HislipServerUnitTest, AsyncServiceRequestLocksAndUnpairedIdleUpgrade) {
    const ScopedTempPath tmp_dir("astrolabe_unit_hislip_srq");
    std::filesystem::create_directories(tmp_dir.path());
    auto store = std::make_shared<SqliteCalibrationStore>((tmp_dir.path() / "cal.db").string());
    ASSERT_TRUE(store->initialize().has_value());
    auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::B200, "VIRT-HS-SRQ");
    HostEngine engine(std::move(dev), store, 2);
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ScpiRouter router(engine);

    HislipServer server(router, "127.0.0.1", 0);
    server.set_handshake_timeout_ms(30);
    server.set_idle_timeout_ms(5000);
    ASSERT_TRUE(server.start().has_value());
    const std::uint16_t port = server.bound_port();

    HsSocket sync_s(port), async_s(port);
    (void)open_hs_pair(sync_s, async_s);
    HislipFrame f{};

    // SRQ emission, serial-poll RQS clear vs non-clearing *STB? MSS.
    ASSERT_TRUE(send_hs(sync_s, 7, 0, 1, "*CLS; *ESE 1; *SRE 36; *OPC\n"));
    ASSERT_TRUE(recv_hs(async_s, f, 1000));
    EXPECT_EQ(f.msg_type, 20u);
    EXPECT_EQ(f.ctrl & 0x60u, 0x60u);
    ASSERT_TRUE(send_hs(sync_s, 7, 0, 2, "*STB?\n") && recv_hs(sync_s, f, 500));
    EXPECT_EQ(f.payload, "96\n");
    ASSERT_TRUE(send_hs(async_s, 21, 0, 2) && recv_hs(async_s, f, 500) && f.msg_type == 22u);
    EXPECT_EQ(f.ctrl & 0x60u, 0x60u);
    ASSERT_TRUE(send_hs(async_s, 21, 0, 2) && recv_hs(async_s, f, 500) && f.msg_type == 22u);
    EXPECT_EQ(f.ctrl & 0x40u, 0u);
    ASSERT_TRUE(send_hs(sync_s, 7, 0, 3, "*STB?\n") && recv_hs(sync_s, f, 500));
    EXPECT_EQ(f.payload, "96\n");

    // AsyncLock ctrl > 1 -> kMsgError(3)/kErrUnrecognizedControlCode(2); exclusive -> shared ok.
    ASSERT_TRUE(send_hs(async_s, 4, 2, 0) && recv_hs(async_s, f, 500));
    EXPECT_EQ(f.msg_type, 3u);
    EXPECT_EQ(f.ctrl, 2u);
    ASSERT_TRUE(send_hs(async_s, 4, 1, 50) && recv_hs(async_s, f, 500) && f.ctrl == 1u);
    ASSERT_TRUE(send_hs(async_s, 4, 1, 50, "K1") && recv_hs(async_s, f, 500) && f.ctrl == 1u);
    ASSERT_TRUE(send_hs(async_s, 4, 0, 0) && recv_hs(async_s, f, 500) && f.ctrl == 1u);
    ASSERT_TRUE(send_hs(async_s, 4, 0, 0) && recv_hs(async_s, f, 500) && f.ctrl == 2u);

    // Sync starts unpaired (2000ms unpaired idle cap), binds Async, waits past 2100ms, stays alive!
    HsSocket upg_sync(port), upg_async(port);
    (void)open_hs_pair(upg_sync, upg_async);
    std::this_thread::sleep_for(std::chrono::milliseconds(2150));
    ASSERT_TRUE(send_hs(upg_sync, 7, 0, 1, "*IDN?\n") && recv_hs(upg_sync, f, 500));
    EXPECT_NE(f.payload.find("Astrolabe"), std::string::npos);

    server.stop();
}

class BlockingHoldModule final : public IStandardModule {
public:
    std::mutex mu;
    std::condition_variable cv;
    bool entered{false};
    bool release{false};
    void reset_barrier() {
        std::lock_guard<std::mutex> lk(mu);
        entered = false;
        release = false;
    }
    bool wait_entered() {
        std::unique_lock<std::mutex> lk(mu);
        return cv.wait_for(lk, std::chrono::seconds(2), [&]() { return entered; });
    }
    void release_barrier() {
        { std::lock_guard<std::mutex> lk(mu); release = true; }
        cv.notify_all();
    }

    [[nodiscard]] std::string name() const override { return "HOLD"; }
    [[nodiscard]] std::string scpi_prefix() const override { return "HOLD"; }
    [[nodiscard]] std::string version() const override { return "1.0.0"; }
    [[nodiscard]] SignalCharacteristics signal_characteristics(const VsaConfig&,
                                                               const ParameterMap&) const override {
        return {.papr_db = 0.0, .occupied_bw_hz = 1e6, .min_required_snr_db = -100.0,
                .required_evm_floor_db = 0.0};
    }
    [[nodiscard]] std::unique_ptr<IDemodulator> create_demodulator() const override {
        struct Demod final : IDemodulator {
            BlockingHoldModule* owner;
            explicit Demod(BlockingHoldModule* o) : owner(o) {}
            Result<MeasurementResult> analyze(const CalibratedIqBurst&, const ParameterMap&) override {
                std::unique_lock<std::mutex> lk(owner->mu);
                owner->entered = true;
                owner->cv.notify_all();
                owner->cv.wait_for(lk, std::chrono::seconds(3), [&]() { return owner->release; });
                MeasurementResult r;
                r.standard = "HOLD";
                return r;
            }
        };
        return std::make_unique<Demod>(const_cast<BlockingHoldModule*>(this));
    }
    [[nodiscard]] std::unique_ptr<IWaveformGenerator> create_waveform_generator() const override {
        return nullptr;
    }
};

void verify_active_lock_survives_idle_timeout(HislipServer& server,
                                              HsSocket& s1,
                                              HsSocket& a1,
                                              HsSocket& s2,
                                              HsSocket& a2) {
    HislipFrame f_unlock{}, f_s2{}, f_sync{};
    server.set_idle_timeout_ms(120);
    ASSERT_TRUE(send_hs(a1, 4, 1, 500) && recv_hs(a1, f_unlock, 500) && f_unlock.ctrl == 1u);
    ASSERT_TRUE(send_hs(a2, 4, 1, 500)); // Blocks on lock while s2 sits totally idle > 180 ms!
    for (int i = 0; i < 3; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(65));
        ASSERT_TRUE(send_hs(s1, 7, 0, 10u + static_cast<std::uint32_t>(i), "*IDN?\n") &&
                    recv_hs(s1, f_sync, 500) && f_sync.msg_type == 7u);
    }
    ASSERT_TRUE(send_hs(a1, 4, 0, 0) && recv_hs(a1, f_unlock, 500) && f_unlock.ctrl == 1u);
    ASSERT_TRUE(recv_hs(a2, f_s2, 1000) && f_s2.msg_type == 5u && f_s2.ctrl == 1u);
    ASSERT_TRUE(send_hs(s2, 7, 0, 2, "*IDN?\n") && recv_hs(s2, f_sync, 1000) && f_sync.msg_type == 7u);
    ASSERT_TRUE(send_hs(a2, 4, 0, 0) && recv_hs(a2, f_s2, 500) && f_s2.ctrl == 1u);
}

TEST(HislipServerUnitTest, LockInfoExclusiveCountDeviceClearOverlapAndReleaseWaitsForSync) {
    const ScopedTempPath tmp_dir("astrolabe_unit_hislip_locks");
    std::filesystem::create_directories(tmp_dir.path());
    auto store = std::make_shared<SqliteCalibrationStore>((tmp_dir.path() / "cal.db").string());
    ASSERT_TRUE(store->initialize().has_value());
    auto dev = std::make_unique<hal::VirtualRfDevice>(hal::VirtualUsrpProfile::B200, "VIRT-HS-LOCK");
    HostEngine engine(std::move(dev), store, 2);
    auto hold_mod = std::make_shared<BlockingHoldModule>();
    ASSERT_TRUE(engine.standards().register_module(standards::create_gprf_module()).has_value());
    ASSERT_TRUE(engine.standards().register_module(hold_mod).has_value());
    ASSERT_TRUE(engine.initialize().has_value());
    ScpiRouter router(engine);

    HislipServer server(router, "127.0.0.1", 0);
    ASSERT_TRUE(server.start().has_value());
    const std::uint16_t port = server.bound_port();

    HsSocket s1(port), a1(port), s2(port), a2(port);
    (void)open_hs_pair(s1, a1);
    (void)open_hs_pair(s2, a2);
    HislipFrame f{};

    // 1. AsyncLockInfo(24) -> AsyncLockInfoResponse(25) reports locks-granted = 1 under exclusive lock.
    ASSERT_TRUE(send_hs(a1, 4, 1, 500) && recv_hs(a1, f, 500) && f.ctrl == 1u);
    ASSERT_TRUE(send_hs(a1, 24, 0, 0) && recv_hs(a1, f, 500));
    EXPECT_EQ(f.msg_type, 25u);
    EXPECT_EQ(f.ctrl, 1u);
    EXPECT_EQ(f.param, 1u);

    // 2. AsyncDeviceClearAcknowledge advertises Overlap preference (ctrl == 1).
    ASSERT_TRUE(send_hs(a1, 19, 0, 0) && recv_hs(a1, f, 500));
    EXPECT_EQ(f.msg_type, 23u);
    EXPECT_EQ(f.ctrl, 1u);
    ASSERT_TRUE(send_hs(s1, 8, 1, 0) && recv_hs(s1, f, 500) && f.msg_type == 9u);

    // 3. AsyncLock release (ctrl=0) MUST block until in-flight Sync command finishes (verified via barrier).
    ASSERT_TRUE(send_hs(s1, 7, 0, 1, "VSA:REFL -10; :HOLD:INIT; *OPC?\n"));
    ASSERT_TRUE(hold_mod->wait_entered());
    ASSERT_TRUE(send_hs(a1, 4, 0, 0));
    HislipFrame f_sync{}, f_unlock{}, f_s2{};
    EXPECT_FALSE(recv_hs(a1, f_unlock, 100)); // Must still be waiting on in-flight HOLD:INIT
    ASSERT_TRUE(send_hs(a2, 4, 1, 40) && recv_hs(a2, f_s2, 500) && f_s2.msg_type == 5u && f_s2.ctrl == 0u);
    hold_mod->release_barrier();
    ASSERT_TRUE(recv_hs(s1, f_sync, 2000) && f_sync.msg_type == 7u);
    ASSERT_TRUE(recv_hs(a1, f_unlock, 2000) && f_unlock.msg_type == 5u && f_unlock.ctrl == 1u);

    // 4. Shared lock request (key="GRP") MUST wait when a non-holder has in-flight Sync work.
    hold_mod->reset_barrier();
    ASSERT_TRUE(send_hs(s2, 7, 0, 1, "VSA:REFL -10; :HOLD:INIT; *OPC?\n"));
    ASSERT_TRUE(hold_mod->wait_entered());
    ASSERT_TRUE(send_hs(a1, 4, 1, 50, "GRP") && recv_hs(a1, f_unlock, 500) && f_unlock.msg_type == 5u && f_unlock.ctrl == 0u);
    hold_mod->release_barrier();
    ASSERT_TRUE(recv_hs(s2, f_sync, 2000) && f_sync.msg_type == 7u);
    ASSERT_TRUE(send_hs(a1, 4, 1, 200, "GRP") && recv_hs(a1, f_unlock, 500) && f_unlock.ctrl == 1u);
    ASSERT_TRUE(send_hs(a1, 4, 0, 0) && recv_hs(a1, f_unlock, 500) && f_unlock.ctrl == 2u);
    verify_active_lock_survives_idle_timeout(server, s1, a1, s2, a2);
    server.stop();
}

} // namespace
} // namespace astrolabe::test
