#include "../test_utils.hpp"

#include <astrolabe/core/aligned_pool.hpp>
#include <astrolabe/core/async_logger.hpp>
#include <astrolabe/core/atomic_snapshot.hpp>
#include <astrolabe/core/spsc_queue.hpp>
#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/core/thread_pool.hpp>
#include <astrolabe/scpi/scpi_parser.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

TEST(CoreDspCalTest, AlignedSlabPool) {
    astrolabe::AlignedSlabPool<astrolabe::ComplexF> pool(2, 13);
    EXPECT_EQ(pool.available(), 2u);
    EXPECT_EQ(pool.slab_capacity(), 13u);
    {
        auto lease1 = pool.acquire();
        auto lease2 = pool.acquire();
        auto exhausted = pool.acquire();
        EXPECT_TRUE(static_cast<bool>(lease1));
        EXPECT_TRUE(static_cast<bool>(lease2));
        EXPECT_FALSE(static_cast<bool>(exhausted));
        EXPECT_EQ(reinterpret_cast<std::uintptr_t>(lease1.data()) % 64u, 0u);
        EXPECT_EQ(reinterpret_cast<std::uintptr_t>(lease2.data()) % 64u, 0u);
        EXPECT_EQ(lease1.span(5).size(), 5u);
        EXPECT_EQ(lease1.span(999).size(), 13u);
        EXPECT_EQ(pool.available(), 0u);
        lease1 = std::move(lease2);
        EXPECT_EQ(pool.available(), 1u);
    }
    EXPECT_EQ(pool.available(), 2u);
}

TEST(CoreDspCalTest, SpscQueueMoveOnlyAndNonDestructiveFullPush) {
    astrolabe::SpscRingBuffer<std::unique_ptr<int>> mq(4);
    EXPECT_GE(mq.capacity(), 4u);
    EXPECT_FALSE(mq.try_pop().has_value());
    std::size_t pushed = 0;
    while (mq.try_push(std::make_unique<int>(static_cast<int>(pushed + 10)))) ++pushed;
    EXPECT_EQ(pushed, mq.capacity());
    EXPECT_FALSE(mq.try_push(std::make_unique<int>(999)));
    for (std::size_t i = 0; i < pushed; ++i) {
        auto p = mq.try_pop();
        ASSERT_TRUE(p.has_value());
        EXPECT_EQ(**p, static_cast<int>(i + 10));
    }
    EXPECT_FALSE(mq.try_pop().has_value());

    astrolabe::SpscRingBuffer<std::string> sq(2);
    while (sq.try_push(std::string("fill"))) {}
    std::string overflow = "must_survive_full_push";
    EXPECT_FALSE(sq.try_push(std::move(overflow)));
    EXPECT_EQ(overflow, "must_survive_full_push");
    (void)sq.try_pop();
    EXPECT_TRUE(sq.try_push(std::move(overflow)));
}

TEST(CoreDspCalTest, ThreadPoolAndSpscStreamingThroughput) {
    astrolabe::ThreadPool tp(2);
    auto bad = tp.submit([]() -> int { throw std::runtime_error("boom"); });
    EXPECT_THROW((void)bad.get(), std::runtime_error);
    std::vector<std::future<int>> futs;
    for (int i = 0; i < 32; ++i) futs.push_back(tp.submit([i]() { return i * i; }));
    int acc = 0;
    for (auto& f : futs) acc += f.get();
    EXPECT_EQ(acc, (31 * 32 * 63) / 6);

    astrolabe::SpscRingBuffer<int> q(1024);
    constexpr int kCount = 50000;
    std::int64_t sum = 0;
    std::thread prod([&]() {
        for (int i = 1; i <= kCount; ++i) {
            while (!q.try_push(i)) std::this_thread::yield();
        }
    });
    std::thread cons([&]() {
        int got = 0;
        while (got < kCount) {
            if (auto v = q.try_pop()) {
                sum += *v;
                ++got;
            } else {
                std::this_thread::yield();
            }
        }
    });
    prod.join();
    cons.join();
    EXPECT_EQ(sum, static_cast<std::int64_t>(kCount) * (kCount + 1) / 2);
}

TEST(CoreDspCalTest, EpochRcuSnapshotDeferredReclaimAndHighReaderCount) {
    static std::atomic<int> live_objs{0};
    struct Tracked {
        int id{0};
        explicit Tracked(int v) : id(v) { live_objs.fetch_add(1, std::memory_order_relaxed); }
        ~Tracked() { live_objs.fetch_sub(1, std::memory_order_relaxed); }
    };
    live_objs.store(0);
    {
        astrolabe::AtomicSnapshot<Tracked> ts(std::make_unique<const Tracked>(1));
        auto pinned = ts.acquire();
        ASSERT_TRUE(static_cast<bool>(pinned));
        ts.publish(std::make_unique<const Tracked>(2));
        ts.publish(std::make_unique<const Tracked>(3));
        ts.try_reclaim();
        EXPECT_EQ(pinned->id, 1);
        EXPECT_GE(live_objs.load(), 2);
        pinned.release();
        ts.try_reclaim();
        EXPECT_EQ(ts.retired_count(), 0u);
        EXPECT_EQ(live_objs.load(), 1);
    }
    EXPECT_EQ(live_objs.load(), 0);

    astrolabe::AtomicSnapshot<int> snap160(std::make_unique<const int>(1));
    std::vector<astrolabe::AtomicSnapshot<int>::ReadGuard> guards;
    for (int i = 0; i < 160; ++i) {
        guards.push_back(snap160.acquire());
        EXPECT_EQ(*guards.back(), 1);
    }
    snap160.publish(std::make_unique<const int>(2));
    EXPECT_EQ(*snap160.acquire(), 2);
    guards.clear();
    snap160.publish(std::make_unique<const int>(3));
    EXPECT_LE(snap160.retired_count(), 1u);
}

TEST(CoreDspCalTest, EpochRcuSnapshotMultithreadedMonotonicity) {
    struct Payload {
        std::uint64_t version{0};
        double gain{0.0};
    };
    astrolabe::AtomicSnapshot<Payload> snap(std::make_unique<const Payload>(Payload{1, 1.0}));
    std::atomic<bool> done{false};
    std::atomic<bool> monotonic_ok{true};
    std::vector<std::thread> readers;
    for (int t = 0; t < 6; ++t) {
        readers.emplace_back([&]() {
            std::uint64_t prev = 0;
            while (!done.load(std::memory_order_acquire)) {
                auto g = snap.acquire();
                if (!g || g->version < prev ||
                    std::abs(g->gain - static_cast<double>(g->version)) > 1e-6) {
                    monotonic_ok.store(false, std::memory_order_relaxed);
                }
                prev = g->version;
            }
        });
    }
    for (std::uint64_t v = 2; v <= 300; ++v) {
        snap.publish(std::make_unique<const Payload>(Payload{v, static_cast<double>(v)}));
    }
    done.store(true, std::memory_order_release);
    for (auto& th : readers) th.join();
    snap.try_reclaim();
    EXPECT_TRUE(monotonic_ok.load());
    EXPECT_EQ(snap.acquire()->version, 300u);
    EXPECT_EQ(snap.retired_count(), 0u);
}

TEST(CoreDspCalTest, EpochRcuSnapshotOverflowMultithreadedStress) {
    struct Payload {
        std::uint64_t version{0};
        double gain{0.0};
    };
    astrolabe::AtomicSnapshot<Payload> snap(std::make_unique<const Payload>(Payload{1, 1.0}));
    std::atomic<bool> ok{true};
    std::vector<std::thread> readers;
    // 8 threads x 20 simultaneous ReadGuards = 160 > kMaxReaderSlots (128), exercising
    // concurrent overflow-slot CAS insertion, reuse, and epoch reclamation.
    for (int t = 0; t < 8; ++t) {
        readers.emplace_back([&]() {
            std::uint64_t prev = 0;
            for (int round = 0; round < 24; ++round) {
                std::vector<astrolabe::AtomicSnapshot<Payload>::ReadGuard> batch;
                batch.reserve(20);
                for (int k = 0; k < 20; ++k) {
                    batch.push_back(snap.acquire());
                    const auto& g = batch.back();
                    if (!g || g->version < prev ||
                        std::abs(g->gain - static_cast<double>(g->version)) > 1e-6) {
                        ok.store(false, std::memory_order_relaxed);
                    }
                    prev = g->version;
                }
            }
        });
    }
    for (std::uint64_t v = 2; v <= 150; ++v) {
        snap.publish(std::make_unique<const Payload>(Payload{v, static_cast<double>(v)}));
    }
    for (auto& th : readers) th.join();
    snap.try_reclaim();
    EXPECT_TRUE(ok.load());
    EXPECT_EQ(snap.acquire()->version, 150u);
    EXPECT_EQ(snap.retired_count(), 0u);
}

TEST(CoreDspCalTest, AsyncLoggerDailyRotation) {
    namespace fs = std::filesystem;
    const astrolabe::test::ScopedTempPath log_dir("astrolabe_unit_logs");

    auto fake_now = std::chrono::sys_days{std::chrono::year{2026} / 11 / 28} + std::chrono::hours(10);
    std::mutex clk_mu;
    astrolabe::AsyncLogger logger(log_dir.string(), std::chrono::hours(24), 1024, 14, [&]() {
        std::lock_guard<std::mutex> lock(clk_mu);
        return fake_now;
    });

    EXPECT_FALSE(logger.is_enabled());
    logger.log(astrolabe::LogLevel::Info, "TEST", "should not be written");
    EXPECT_FALSE(fs::exists(log_dir.path()));

    ASSERT_TRUE(logger.set_enabled(true).has_value());
    logger.log(astrolabe::LogLevel::Info, "TEST", "day 1 line");
    logger.flush();
    const std::string file_day1 = logger.stats().active_file;
    EXPECT_NE(file_day1.find("2026-11-28"), std::string::npos);
    {
        std::lock_guard<std::mutex> lock(clk_mu);
        fake_now += std::chrono::hours(24);
    }
    logger.log(astrolabe::LogLevel::Info, "TEST", "day 2 line");
    logger.flush();
    const auto st = logger.stats();
    EXPECT_NE(st.active_file, file_day1);
    EXPECT_NE(st.active_file.find("2026-11-29"), std::string::npos);
    EXPECT_GE(st.rotation_count, 1u);
    EXPECT_EQ(st.written_count, 2u);
    EXPECT_TRUE(logger.set_enabled(false).has_value());
}

TEST(CoreDspCalTest, AsyncLoggerRetentionAndActiveFileSafety) {
    namespace fs = std::filesystem;
    std::error_code ec;
    std::mutex clk_mu;
    const astrolabe::test::ScopedTempPath prune_dir("astrolabe_unit_logs_prune");
    auto p_now = std::chrono::sys_days{std::chrono::year{2026} / 11 / 20} + std::chrono::hours(8);
    astrolabe::AsyncLogger plog(prune_dir.string(), std::chrono::hours(24), 16, 2, [&]() {
        std::lock_guard<std::mutex> lock(clk_mu);
        return p_now;
    });
    plog.set_level(astrolabe::LogLevel::Warn);
    ASSERT_TRUE(plog.set_enabled(true).has_value());
    plog.log(astrolabe::LogLevel::Info, "TEST", "filtered");
    plog.flush();
    EXPECT_EQ(plog.stats().written_count, 0u);
    for (int d = 0; d < 4; ++d) {
        plog.log(astrolabe::LogLevel::Error, "TEST", "day error");
        plog.flush();
        std::lock_guard<std::mutex> lock(clk_mu);
        p_now += std::chrono::hours(25);
    }
    std::size_t kept = 0;
    for (const auto& ent : fs::directory_iterator(prune_dir.path(), ec)) kept += ent.is_regular_file();
    EXPECT_LE(kept, 3u);
    EXPECT_TRUE(plog.set_enabled(false).has_value());

    const astrolabe::test::ScopedTempPath keep_dir("astrolabe_audit_log_keep");
    auto fixed_now = std::chrono::system_clock::time_point{std::chrono::hours(24 * 20000)};
    astrolabe::AsyncLogger klog(keep_dir.string(), std::chrono::hours(24), 64, 2,
                                [&]() { return fixed_now; });
    for (int k = 0; k < 4; ++k) {
        ASSERT_TRUE(klog.set_enabled(true).has_value());
        klog.log(astrolabe::LogLevel::Info, "AUDIT", "toggle");
        klog.flush();
        EXPECT_TRUE(fs::exists(klog.stats().active_file, ec));
        ASSERT_TRUE(klog.set_enabled(false).has_value());
    }
}

TEST(CoreDspCalTest, ScpiParserBasicsAndNumericParsers) {
    auto cmds = astrolabe::scpi::ScpiParser::parse_line(
        "VSA:FREQ 5.18e9; SRAT 20e6; :FETC:GPRF:POW? ; SYST:LOG:DIR 'a''b'");
    ASSERT_EQ(cmds.size(), 4u);
    EXPECT_FALSE(cmds[0].has_leading_colon);
    EXPECT_FALSE(cmds[1].has_leading_colon);
    EXPECT_TRUE(cmds[2].has_leading_colon);
    EXPECT_TRUE(cmds[2].is_query);
    ASSERT_EQ(cmds[3].args.size(), 1u);
    EXPECT_EQ(cmds[3].args[0], "a'b");

    const std::byte raw[4] = {std::byte{1}, std::byte{2}, std::byte{3}, std::byte{4}};
    const std::string blk = astrolabe::scpi::ScpiParser::format_binary_block(raw);
    EXPECT_EQ(blk.size(), 7u);
    EXPECT_EQ(blk.rfind("#14", 0), 0u);

    EXPECT_FALSE(astrolabe::parse_int("+-5").has_value());
    EXPECT_FALSE(astrolabe::parse_int("-+5").has_value());
    ASSERT_TRUE(astrolabe::parse_u64("+42").has_value());
    EXPECT_EQ(*astrolabe::parse_u64("+42"), 42u);
    EXPECT_FALSE(astrolabe::parse_u64("+-42").has_value());
}

} // namespace
