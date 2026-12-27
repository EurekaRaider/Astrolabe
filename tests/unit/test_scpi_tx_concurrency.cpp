#include "scpi_tx_test_harness.hpp"

#include <atomic>
#include <future>
#include <string_view>
#include <thread>
#include <vector>

namespace astrolabe::test {
namespace {

TEST(ScpiTxConcurrencyTest, ChannelStopRollbackPrunesSiblingSelfAndAdvancesMonotonicSeq) {
    TxTestEnv env("astrolabe_tx_rollback_prune.db", "SIM-X410-ROLLBACK");
    // 1. INST3 CW on ch 1; INST2 overwrites {0,1} while INST1 stops ch 0 -> zero orphan RF & INST3 pruned.
    ASSERT_TRUE(env.router->set_inst_cal_cw("INST3", true, 0.0, 42.0).has_value());
    env.barrier_dev->arm_tx_start_barrier(2);
    auto f1 = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("INST2", "GPRF", {}); });
    ScopedBarrierRelease rel_f1{env.barrier_dev, false};
    env.barrier_dev->wait_tx_start_entered();
    EXPECT_TRUE(env.router->stop_inst_vsg("INST1").has_value());
    env.barrier_dev->release_tx_start();
    ASSERT_TRUE(f1.get().has_value());
    EXPECT_FALSE(env.engine->device().is_tx_active());
    const auto i3_snap = env.router->snapshot_inst("INST3");
    ASSERT_TRUE(i3_snap.has_value());
    EXPECT_FALSE(i3_snap->vsg_cfg.playing || i3_snap->tx_active || i3_snap->cal_vsg_cw_active);
    const std::size_t chs[2] = {0, 1};
    const auto seqs = env.engine->tx_channel_launch_seqs(chs);
    ASSERT_EQ(seqs.size(), 2u);
    EXPECT_EQ(seqs[0].second, 0u);
    EXPECT_EQ(seqs[1].second, 0u);

    // 2. Self-relaunch rollback on INST2 prunes INST2 itself (no self split-brain) & advances monotonic seq.
    ASSERT_TRUE(env.router->start_inst_vsg("INST2", "GPRF", {}).has_value());
    const std::uint64_t pre_rb_seq = env.engine->tx_channel_launch_seqs(chs)[1].second;
    env.barrier_dev->arm_tx_start_barrier(2);
    auto f2 = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("INST2", "GPRF", {}); });
    ScopedBarrierRelease rel_f2{env.barrier_dev, false};
    env.barrier_dev->wait_tx_start_entered();
    EXPECT_TRUE(env.router->stop_inst_vsg("INST1").has_value());
    env.barrier_dev->release_tx_start();
    ASSERT_TRUE(f2.get().has_value());
    const auto i2_snap = env.router->snapshot_inst("INST2");
    ASSERT_TRUE(i2_snap.has_value());
    EXPECT_FALSE(i2_snap->vsg_cfg.playing || i2_snap->tx_active || env.engine->device().is_tx_active());
    ASSERT_TRUE(env.router->start_inst_vsg("INST3", "GPRF", {}).has_value());
    const std::size_t ch1[1] = {1};
    EXPECT_GT(env.engine->tx_channel_launch_seqs(ch1)[0].second, pre_rb_seq + 1u);
    (void)env.router->emergency_stop_all_rf();
}

TEST(ScpiTxConcurrencyTest, ConcurrentResetBlocksWaveformResurrectionAndCwResistsGprfRetune) {
    TxTestEnv env("astrolabe_tx_rst_and_cw_retune.db", "SIM-X410-RSTCW");
    std::promise<void> entered_gen, release_gen;
    auto entered_fut = entered_gen.get_future();
    ASSERT_TRUE(env.engine->standards().register_module(std::make_shared<BlockingStandardModule>(
        entered_gen, release_gen.get_future().share())).has_value());

    // 1. Concurrent *RST during SLOWTX generation must never resurrect waveform or TX.
    auto slow_fut = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("GLOBAL", "SLOWTX", {}); });
    ScopedPromiseRelease rel_gen{&release_gen};
    entered_fut.wait();
    (void)env.router->execute_line("*RST", "GLOBAL");
    EXPECT_FALSE(env.engine->has_loaded_waveform());
    rel_gen.release();
    ASSERT_TRUE(slow_fut.get().has_value());
    EXPECT_FALSE(env.engine->has_loaded_waveform() || env.engine->device().is_tx_active() ||
                 env.engine->vsg_config_snapshot().playing);

    // 2. Playing GPRF + in-flight CAL:VSG:CW ON racing with VSG:POW -20 must linearize to CW at -20 dBm.
    ASSERT_TRUE(env.router->start_inst_vsg("GLOBAL", "GPRF", {}).has_value());
    const std::size_t ch0[1] = {0};
    env.barrier_dev->arm_tx_start_barrier(1);
    auto cw_fut = std::async(std::launch::async, [&]() {
        return env.router->execute_line("CAL:VSG:CW ON,250e3", "GLOBAL");
    });
    ScopedBarrierRelease rel_cw{env.barrier_dev, false};
    env.barrier_dev->wait_tx_start_entered();
    const std::uint64_t pre_retune_seq = env.engine->tx_channel_launch_seqs(ch0)[0].second;
    (void)env.router->execute_line("VSG:POW -20", "GLOBAL");
    env.barrier_dev->release_tx_start();
    (void)cw_fut.get();
    EXPECT_EQ(*env.router->execute_line("CAL:VSG:CW?", "GLOBAL"), "1");
    EXPECT_DOUBLE_EQ(env.barrier_dev->last_tx_cfg().power_dbm, -20.0);
    EXPECT_GT(env.engine->tx_channel_launch_seqs(ch0)[0].second, pre_retune_seq + 1u);
    ASSERT_TRUE(env.router->stop_inst_vsg("GLOBAL").has_value());
}

TEST(ScpiTxConcurrencyTest, SharedChannelStormAndChannelScopedStopLeaveZeroOrphanRf) {
    TxTestEnv env("astrolabe_shared_ch_storm.db", "SIM-X410-STORM", /*with_wifi=*/true);
    std::atomic<bool> go{false};
    std::vector<std::thread> workers;
    for (int w = 0; w < 4; ++w) {
        workers.emplace_back([&, w]() {
            while (!go.load(std::memory_order_acquire)) {}
            for (int i = 0; i < 16; ++i) {
                if (w == 0) {
                    const char* cmd = (i % 4 == 0) ? "CAL:VSG:CW ON"
                                    : (i % 4 == 1) ? "VSG:PLAY:STAT ON,WIFI,\"std=11n;bw=20;nss=2;len=64\""
                                                   : "VSG:PLAY:STAT ON,GPRF";
                    (void)env.router->execute_line(cmd, "GLOBAL");
                    if (i % 4 == 3) (void)env.router->execute_line("*RST", "GLOBAL");
                } else if (w == 1) {
                    (void)env.router->execute_line((i & 1) ? "VSG:PLAY:STAT ON,GPRF" : "VSG:PLAY:STAT OFF", "INST1");
                } else if (w == 2) {
                    (void)env.router->execute_line((i & 1) ? "VSG:PLAY:STAT ON,GPRF" : "VSG:PLAY:STAT OFF", "INST2");
                } else {
                    (void)env.router->execute_line("VSG:CHAN 0; :VSG:PLAY:STAT OFF", "GLOBAL");
                }
            }
        });
    }
    go.store(true, std::memory_order_release);
    for (auto& th : workers) th.join();

    for (const char* id : {"GLOBAL", "INST1", "INST2"}) {
        const auto snap = env.router->snapshot_inst(id);
        ASSERT_TRUE(snap.has_value());
        EXPECT_EQ(snap->vsg_cfg.playing, snap->tx_active) << id;
        if (snap->tx_active) ASSERT_TRUE(env.router->stop_inst_vsg(id).has_value());
    }
    EXPECT_FALSE(env.engine->device().is_tx_active() || env.engine->vsg_config_snapshot().playing);
    ASSERT_TRUE(env.router->start_inst_vsg("INST1", "GPRF", {}).has_value() &&
                env.router->stop_inst_vsg("INST1").has_value() &&
                env.router->start_inst_vsg("INST1", "GPRF", {}).has_value());
    EXPECT_TRUE(env.router->snapshot_inst("INST1")->tx_active && env.engine->device().is_tx_active());
    (void)env.router->emergency_stop_all_rf();
}

TEST(ScpiTxConcurrencyTest, OverdriveRetunePreservesTakeoverAndPreOverdriveInflightCannotClobber) {
    TxTestEnv env("astrolabe_tx_overdrive_and_abort.db", "SIM-X410-OVD");
    std::promise<void> entered_gen, release_gen;
    auto entered_fut = entered_gen.get_future();
    ASSERT_TRUE(env.engine->standards().register_module(std::make_shared<BlockingStandardModule>(
        entered_gen, release_gen.get_future().share())).has_value());

    // 1. Engine-originated GLOBAL {0,1} overdrive retune preserves concurrent INST1 takeover on ch 0.
    VsgConfig cfg01 = env.engine->vsg_config_snapshot();
    cfg01.channels = {0, 1};
    cfg01.channels_explicit = true;
    env.engine->set_vsg_config(cfg01);
    ASSERT_TRUE(env.engine->generate_and_play("GPRF", {}).has_value());
    env.barrier_dev->arm_active_check_barrier(2);
    auto ovd_fut = std::async(std::launch::async, [&]() { return env.router->execute_line("VSG:POW 80", "GLOBAL"); });
    ScopedBarrierRelease rel_ovd{env.barrier_dev, true};
    env.barrier_dev->wait_active_check_entered();
    EXPECT_TRUE(env.router->start_inst_vsg("INST1", "GPRF", {}).has_value());
    env.barrier_dev->release_active_check();
    (void)ovd_fut.get();
    const std::size_t ch0[1] = {0}, ch1[1] = {1};
    EXPECT_TRUE(env.engine->device().is_tx_active_on_channels(ch0) && env.router->snapshot_inst("INST1")->tx_active);
    EXPECT_FALSE(env.engine->device().is_tx_active_on_channels(ch1) || env.router->snapshot_inst("GLOBAL")->tx_active ||
                 env.engine->vsg_config_snapshot().playing);
    (void)env.router->emergency_stop_all_rf();

    // 2. Pre-overdrive in-flight SLOWTX on INST1 must never touch HW or kill post-overdrive recovered TX.
    auto slow_fut = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("INST1", "SLOWTX", {}); });
    entered_fut.wait();
    ScopedPromiseRelease rel_slow{&release_gen};
    EXPECT_TRUE(env.router->start_inst_vsg("INST1", "GPRF", {}).has_value());
    (void)env.router->execute_line("VSG:POW 80", "INST1");
    EXPECT_FALSE(env.engine->device().is_tx_active());
    (void)env.router->execute_line("VSG:POW -10", "INST1");
    EXPECT_TRUE(env.router->start_inst_vsg("INST1", "GPRF", {}).has_value());
    const std::uint64_t rec_seq = env.engine->tx_channel_launch_seqs(ch0)[0].second;
    EXPECT_GT(rec_seq, 0u);
    rel_slow.release();
    ASSERT_TRUE(slow_fut.get().has_value());
    EXPECT_TRUE(env.engine->device().is_tx_active_on_channels(ch0));
    EXPECT_EQ(*env.router->execute_line("VSG:PLAY:STAT?", "INST1"), "1");
    EXPECT_EQ(env.engine->tx_channel_launch_seqs(ch0)[0].second, rec_seq);
    (void)env.router->emergency_stop_all_rf();
}

TEST(ScpiTxConcurrencyTest, GlobalChannelShrinkAndConcurrentStopKeepConsistentState) {
    TxTestEnv env("astrolabe_tx_global_shrink.db", "SIM-X410-SHRINK");
    const std::size_t ch0[1] = {0}, ch1[1] = {1};

    // 1. Pure SCPI: GLOBAL {0,1} shrinks to {0} while INST1 stops {0} -> HostEngine & ScpiRouter agree ch 1 is ON.
    (void)env.router->execute_line("VSG:CHAN 0,1; :VSG:PLAY:STAT ON,GPRF", "GLOBAL");
    env.barrier_dev->arm_tx_start_barrier(1);
    auto shrink_fut = std::async(std::launch::async, [&]() { return env.router->execute_line("VSG:CHAN 0", "GLOBAL"); });
    ScopedBarrierRelease rel_sh{env.barrier_dev, false};
    env.barrier_dev->wait_tx_start_entered();
    EXPECT_TRUE(env.router->stop_inst_vsg("INST1").has_value());
    env.barrier_dev->release_tx_start();
    (void)shrink_fut.get();
    EXPECT_FALSE(env.engine->device().is_tx_active_on_channels(ch0));
    EXPECT_TRUE(env.engine->device().is_tx_active_on_channels(ch1) && env.engine->vsg_config_snapshot().playing);
    EXPECT_EQ(*env.router->execute_line("VSG:PLAY:STAT?", "GLOBAL"), "1");
    ASSERT_TRUE(env.router->stop_inst_vsg("GLOBAL").has_value());
    EXPECT_FALSE(env.engine->device().is_tx_active() || env.engine->vsg_config_snapshot().playing);

    // 2. Engine-originated GLOBAL {0,1} -> VSG:CHAN 0 stops dropped ch 1 cleanly with zero orphan RF.
    VsgConfig cfg01 = env.engine->vsg_config_snapshot();
    cfg01.channels = {0, 1};
    cfg01.channels_explicit = true;
    env.engine->set_vsg_config(cfg01);
    ASSERT_TRUE(env.engine->generate_and_play("GPRF", {}).has_value());
    (void)env.router->execute_line("VSG:CHAN 0", "GLOBAL");
    EXPECT_TRUE(env.engine->device().is_tx_active_on_channels(ch0));
    EXPECT_FALSE(env.engine->device().is_tx_active_on_channels(ch1));
    ASSERT_TRUE(env.router->stop_inst_vsg("GLOBAL").has_value());
    EXPECT_FALSE(env.engine->device().is_tx_active() || env.engine->vsg_config_snapshot().playing);

    // 3. Multi-channel retune & GLOBAL channel shrink vs partial stop: zero split-brain/orphan RF.
    for (int iter = 0; iter < 20; ++iter) {
        if ((iter & 1) == 0) (void)env.router->execute_line("VSG:CHAN 0,1; :VSG:PLAY:STAT ON,GPRF", "GLOBAL");
        else ASSERT_TRUE(env.router->start_inst_vsg("INST2", "GPRF", {}).has_value());
        std::atomic<bool> go{false};
        auto spin_run = [&](auto fn) {
            return std::thread([&, fn]() { while (!go.load(std::memory_order_acquire)) {} fn(); });
        };
        auto t1 = spin_run([&]() {
            (void)env.router->execute_line((iter & 1) ? "VSG:POW -15" : "VSG:CHAN 0", (iter & 1) ? "INST2" : "GLOBAL");
        });
        auto t2 = spin_run([&]() { (void)env.router->stop_inst_vsg("INST1"); });
        auto t3 = spin_run([&]() { (void)env.router->execute_line("VSG:POW -20", "GLOBAL"); });
        go.store(true, std::memory_order_release);
        t1.join(); t2.join(); t3.join();
        for (const char* id : {"GLOBAL", "INST1", "INST2"}) {
            const auto snap = env.router->snapshot_inst(id);
            ASSERT_TRUE(snap.has_value());
            if (std::string_view(id) == "GLOBAL") EXPECT_EQ(env.engine->vsg_config_snapshot().playing, snap->tx_active) << iter;
            if (snap->tx_active) ASSERT_TRUE(env.router->stop_inst_vsg(id).has_value());
        }
        EXPECT_FALSE(env.engine->device().is_tx_active() || env.engine->vsg_config_snapshot().playing) << iter;
    }
}

} // namespace
} // namespace astrolabe::test
