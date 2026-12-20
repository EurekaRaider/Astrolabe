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
    const auto tmp_dir = unique_temp_path("astrolabe_unit_hislip_locks");
    std::filesystem::create_directories(tmp_dir);
    auto store = std::make_shared<SqliteCalibrationStore>((tmp_dir / "cal.db").string());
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
    std::filesystem::remove_all(tmp_dir);
}

TEST(HislipServerUnitTest, MultilineDataEndDeviceClearUnderLockAndNormativeErrors) {
    const auto tmp_dir = unique_temp_path("astrolabe_unit_hislip_clear");
    std::filesystem::create_directories(tmp_dir);
    auto store = std::make_shared<SqliteCalibrationStore>((tmp_dir / "cal.db").string());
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
    std::filesystem::remove_all(tmp_dir);
}

} // namespace
} // namespace astrolabe::test
