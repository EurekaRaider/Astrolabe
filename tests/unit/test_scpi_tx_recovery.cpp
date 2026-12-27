#include "scpi_tx_test_harness.hpp"

#include <chrono>
#include <future>
#include <optional>
#include <thread>

namespace astrolabe::test {
namespace {

TEST(ScpiTxRecoveryTest, DeferredRetuneReachesHwAcrossOlderInflightAbortAndEngineGlobal) {
    TxTestEnv env("astrolabe_tx_deferred_retune.db", "SIM-X410-DEFRET");
    std::promise<void> entered_gen, release_gen;
    auto entered_fut = entered_gen.get_future();
    ASSERT_TRUE(env.engine->standards().register_module(std::make_shared<BlockingStandardModule>(
        entered_gen, release_gen.get_future().share())).has_value());
    const std::size_t ch0[1] = {0};

    // 1. Older SLOWTX in flight + newer GPRF paused + deferred VSG:POW -20 -> newer launch re-keys HW.
    auto slow_fut = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("INST1", "SLOWTX", {}); });
    ScopedPromiseRelease rel_slow{&release_gen};
    entered_fut.wait();
    env.barrier_dev->arm_tx_start_barrier(1);
    {
        auto newer_fut = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("INST1", "GPRF", {}); });
        ScopedBarrierRelease rel_newer{env.barrier_dev, 0};
        env.barrier_dev->wait_tx_start_entered();
        (void)env.router->execute_line("VSG:POW -20", "INST1");
        env.barrier_dev->release_tx_start();
        EXPECT_TRUE(newer_fut.get().has_value());
    }
    const std::uint64_t seq_after_part1 = env.engine->tx_channel_launch_seqs(ch0)[0].second;
    EXPECT_GE(seq_after_part1, 2u);
    EXPECT_DOUBLE_EQ(env.barrier_dev->last_tx_cfg().power_dbm, -20.0);
    EXPECT_TRUE(env.router->stop_inst_vsg("INST1").has_value());
    rel_slow.release();
    ASSERT_TRUE(slow_fut.get().has_value() && !env.engine->device().is_tx_active());

    // 2. Newer failing launch aborts while older GPRF is paused + deferred VSG:POW -22 -> HW gets -22 dBm.
    env.barrier_dev->arm_tx_start_barrier(1);
    {
        auto gprf_fut = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("INST1", "GPRF", {}); });
        ScopedBarrierRelease rel_gprf{env.barrier_dev, 0};
        env.barrier_dev->wait_tx_start_entered();
        EXPECT_FALSE(env.router->set_inst_cal_cw("INST1", true, 99e6, std::nullopt).has_value());
        (void)env.router->execute_line("VSG:POW -22", "INST1");
        env.barrier_dev->release_tx_start();
        EXPECT_TRUE(gprf_fut.get().has_value());
    }
    EXPECT_GT(env.engine->tx_channel_launch_seqs(ch0)[0].second, seq_after_part1 + 1u);
    EXPECT_DOUBLE_EQ(env.barrier_dev->last_tx_cfg().power_dbm, -22.0);
    ASSERT_TRUE(env.router->stop_inst_vsg("INST1").has_value());

    // 3. Engine-originated GLOBAL TX + failing launch + deferred VSG:POW -25 -> abort_tx_launch recovers HW.
    ASSERT_TRUE(env.engine->generate_and_play("GPRF", {}).has_value());
    const std::uint64_t seq_eng = env.engine->tx_channel_launch_seqs(ch0)[0].second;
    std::promise<void> eg2, rg2;
    auto ef2 = eg2.get_future();
    ASSERT_TRUE(env.engine->standards().register_module(std::make_shared<BlockingStandardModule>(
        eg2, rg2.get_future().share(), "FAILTX")).has_value());
    auto fail_fut = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("GLOBAL", "FAILTX", {{"fail", "1"}}); });
    ScopedPromiseRelease rel_fail{&rg2};
    ef2.wait();
    (void)env.router->execute_line("VSG:POW -25", "GLOBAL");
    rel_fail.release();
    EXPECT_FALSE(fail_fut.get().has_value());
    EXPECT_GT(env.engine->tx_channel_launch_seqs(ch0)[0].second, seq_eng);
    EXPECT_DOUBLE_EQ(env.barrier_dev->last_tx_cfg().power_dbm, -25.0);
    (void)env.router->emergency_stop_all_rf();
}

TEST(ScpiTxRecoveryTest, PartialStopAndOverrideWatermarksPreserveDeferredRetunes) {
    TxTestEnv env("astrolabe_tx_partial_stop_and_ov.db", "SIM-X410-PARTOV");
    std::promise<void> entered_gen, release_gen;
    auto entered_fut = entered_gen.get_future();
    ASSERT_TRUE(env.engine->standards().register_module(std::make_shared<BlockingStandardModule>(
        entered_gen, release_gen.get_future().share())).has_value());
    const std::size_t ch1[1] = {1};

    // 1. INST2 playing {0,1} at -10 dBm -> SLOWTX paused -> INST1 stops {0} -> VSG:POW -25 deferred ->
    //    SLOWTX cancelled (!hw_committed) MUST still retune surviving ch 1 on HW to -25 dBm.
    (void)env.router->execute_line("VSG:POW -10; :VSG:PLAY:STAT ON,GPRF", "INST2");
    {
        auto slow_fut = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("INST2", "SLOWTX", {}); });
        ScopedPromiseRelease rel_p{&release_gen};
        entered_fut.wait();
        EXPECT_TRUE(env.router->stop_inst_vsg("INST1").has_value());
        (void)env.router->execute_line("VSG:POW -25", "INST2");
        rel_p.release();
        EXPECT_TRUE(slow_fut.get().has_value());
    }
    EXPECT_TRUE(env.engine->device().is_tx_active_on_channels(ch1));
    EXPECT_DOUBLE_EQ(env.barrier_dev->last_tx_cfg().power_dbm, -25.0);
    ASSERT_TRUE(env.router->stop_inst_vsg("INST2").has_value());

    // 2. Deferred VSG:GAIN 30 racing with CAL:VSG:CW ON,250e3,42 -> recovery applies 30.0 dB (not stale 42).
    env.barrier_dev->arm_tx_start_barrier(1);
    {
        auto cw_gain_fut = std::async(std::launch::async, [&]() {
            return env.router->execute_line("CAL:VSG:CW ON,250e3,42", "INST1");
        });
        ScopedBarrierRelease rel_g{env.barrier_dev, 0};
        env.barrier_dev->wait_tx_start_entered();
        (void)env.router->execute_line("VSG:GAIN 30", "INST1");
        env.barrier_dev->release_tx_start();
        (void)cw_gain_fut.get();
    }
    ASSERT_TRUE(env.barrier_dev->last_tx_cfg().hw_gain_override_db.has_value());
    EXPECT_DOUBLE_EQ(*env.barrier_dev->last_tx_cfg().hw_gain_override_db, 30.0);
    ASSERT_TRUE(env.router->stop_inst_vsg("INST1").has_value());

    // 3. Deferred VSG:LOSS 10 racing with inline vsg_loss_db=5 -> recovery strips inline key & applies 10 dB.
    env.barrier_dev->arm_tx_start_barrier(1);
    {
        auto loss_fut = std::async(std::launch::async, [&]() {
            return env.router->execute_line("VSG:PLAY:STAT ON,GPRF,\"vsg_loss_db=5\"", "INST1");
        });
        ScopedBarrierRelease rel_l{env.barrier_dev, 0};
        env.barrier_dev->wait_tx_start_entered();
        (void)env.router->execute_line("VSG:LOSS 10", "INST1");
        env.barrier_dev->release_tx_start();
        (void)loss_fut.get();
    }
    ASSERT_TRUE(env.barrier_dev->last_tx_cfg().path_loss_override_db.has_value());
    EXPECT_DOUBLE_EQ(*env.barrier_dev->last_tx_cfg().path_loss_override_db, 10.0);
    (void)env.router->emergency_stop_all_rf();
}

TEST(ScpiTxRecoveryTest, PrunedInflightPreservesDeferredRetuneCwMetaAndEngineGlobalCleanliness) {
    TxTestEnv env("astrolabe_tx_prune_inflight_cw.db", "SIM-X410-PRUNECW");
    const std::size_t ch0[1] = {0}, ch1[1] = {1};

    // 1. Sibling INST2 prunes INST1 while SLOWTX is in flight + deferred VSG:POW -25 -> SLOWTX still retunes HW.
    std::promise<void> eg1, rg1;
    auto ef1 = eg1.get_future();
    ASSERT_TRUE(env.engine->standards().register_module(std::make_shared<BlockingStandardModule>(
        eg1, rg1.get_future().share())).has_value());
    ASSERT_TRUE(env.router->start_inst_vsg("INST1", "GPRF", {}).has_value());
    {
        auto slow_fut = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("INST1", "SLOWTX", {}); });
        ScopedPromiseRelease rel1{&rg1};
        ef1.wait();
        (void)env.router->execute_line("VSG:POW -25", "INST1");
        EXPECT_TRUE(env.router->start_inst_vsg("INST2", "GPRF", {}).has_value());
        rel1.release();
        EXPECT_TRUE(slow_fut.get().has_value());
    }
    EXPECT_DOUBLE_EQ(env.barrier_dev->last_tx_cfg().power_dbm, -25.0);
    ASSERT_TRUE(env.router->emergency_stop_all_rf().has_value());

    // 2. Sibling INST1 stops ch 0 while GLOBAL CW switches {0}->{1} -> retune preserves CAL:VSG:CW metadata.
    (void)env.router->execute_line("VSG:CHAN 0; :CAL:VSG:CW ON,250e3,42", "GLOBAL");
    env.barrier_dev->arm_tx_start_barrier(1);
    {
        auto sw_fut = std::async(std::launch::async, [&]() { return env.router->execute_line("VSG:CHAN 1", "GLOBAL"); });
        ScopedBarrierRelease rel_cw{env.barrier_dev, 0};
        env.barrier_dev->wait_tx_start_entered();
        EXPECT_TRUE(env.router->stop_inst_vsg("INST1").has_value());
        env.barrier_dev->release_tx_start();
        (void)sw_fut.get();
    }
    EXPECT_TRUE(env.engine->device().is_tx_active_on_channels(ch1) && !env.engine->device().is_tx_active_on_channels(ch0));
    EXPECT_EQ(*env.router->execute_line("CAL:VSG:CW?", "GLOBAL"), "1");
    const auto g_snap = env.router->snapshot_inst("GLOBAL");
    ASSERT_TRUE(g_snap.has_value() && g_snap->cal_vsg_cw_gain_override_db.has_value());
    EXPECT_DOUBLE_EQ(*g_snap->cal_vsg_cw_gain_override_db, 42.0);
    (void)env.router->emergency_stop_all_rf();
}

// Forces GLOBAL CW (ch 0, 42 dB gain override) into genuine surviving.empty() && has_older_inflight
// parked state while an older GLOBAL launch (SLOWG) remains blocked in waveform generation.
void park_global_cw_with_older_inflight(TxTestEnv& env,
                                        const std::string& i1_std,
                                        std::future<void>& ef_g) {
    const std::size_t ch0[1] = {0};
    std::promise<void> eg_i1, rg_i1;
    auto ef_i1 = eg_i1.get_future();
    ASSERT_TRUE(env.engine->standards().register_module(std::make_shared<BlockingStandardModule>(
        eg_i1, rg_i1.get_future().share(), i1_std)).has_value());
    ef_g.wait();
    auto slow_i1 = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("INST1", i1_std, {}); });
    ScopedPromiseRelease rel_i1{&rg_i1};
    ef_i1.wait();
    env.barrier_dev->arm_tx_start_barrier(1);
    auto cw_fut = std::async(std::launch::async, [&]() { return env.router->set_inst_cal_cw("GLOBAL", true, 250e3, 42.0); });
    ScopedBarrierRelease rel_cw{env.barrier_dev, 0};
    env.barrier_dev->wait_tx_start_entered();
    // Hold tx_fence_mu_ via INST3 begin_tx_launch without holding HostEngine::tx_op_mu_ or stop fence.
    env.barrier_dev->arm_capabilities_barrier();
    auto blocker_i3 = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("INST3", "GPRF", {}); });
    ScopedBarrierRelease rel_i3{env.barrier_dev, 2};
    env.barrier_dev->wait_capabilities_entered();
    const std::uint64_t seq_before_cw = env.engine->tx_channel_launch_seqs(ch0)[0].second;
    env.barrier_dev->release_tx_start();
    while (env.engine->tx_channel_launch_seqs(ch0)[0].second <= seq_before_cw) std::this_thread::yield();
    const std::uint64_t cw_hw_seq = env.engine->tx_channel_launch_seqs(ch0)[0].second;
    rel_i1.release();
    while (env.engine->tx_channel_launch_seqs(ch0)[0].second <= cw_hw_seq) std::this_thread::yield();
    env.barrier_dev->release_capabilities();
    EXPECT_TRUE(blocker_i3.get().has_value() && cw_fut.get().has_value() && slow_i1.get().has_value());
}

TEST(ScpiTxRecoveryTest, ParkedCwCleanlinessAndGainSyncDuringRecovery) {
    TxTestEnv env("astrolabe_tx_parked_cw_clean.db", "SIM-X410-PARKCW");
    (void)env.router->execute_line("VSG:CHAN 0", "GLOBAL");

    // 1. Parked GLOBAL CW + VSG:GAIN 30 -> releasing older SLOWG1 recovers CW with 30.0 dB (not stale 42).
    {
        std::promise<void> eg1, rg1;
        auto ef1 = eg1.get_future();
        ASSERT_TRUE(env.engine->standards().register_module(std::make_shared<BlockingStandardModule>(
            eg1, rg1.get_future().share(), "SLOWG1")).has_value());
        auto slow_g1 = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("GLOBAL", "SLOWG1", {}); });
        ScopedPromiseRelease rel_g1{&rg1};
        park_global_cw_with_older_inflight(env, "SLOWI1A", ef1);
        EXPECT_EQ(*env.router->execute_line("CAL:VSG:CW?", "GLOBAL"), "0");
        (void)env.router->execute_line("VSG:GAIN 30", "GLOBAL");
        rel_g1.release();
        EXPECT_TRUE(slow_g1.get().has_value());
    }
    EXPECT_EQ(*env.router->execute_line("CAL:VSG:CW?", "GLOBAL"), "1");
    ASSERT_TRUE(env.barrier_dev->last_tx_cfg().hw_gain_override_db.has_value());
    EXPECT_DOUBLE_EQ(*env.barrier_dev->last_tx_cfg().hw_gain_override_db, 30.0);
    ASSERT_TRUE(env.router->emergency_stop_all_rf().has_value());

    // 2. Parked GLOBAL CW + engine-originated GLOBAL GPRF must not inherit parked CW on queries or retune.
    (void)env.router->execute_line("VSG:GAIN AUTO", "GLOBAL");
    {
        std::promise<void> eg2, rg2;
        auto ef2 = eg2.get_future();
        ASSERT_TRUE(env.engine->standards().register_module(std::make_shared<BlockingStandardModule>(
            eg2, rg2.get_future().share(), "SLOWG2")).has_value());
        auto slow_g2 = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("GLOBAL", "SLOWG2", {}); });
        ScopedPromiseRelease rel_g2{&rg2};
        park_global_cw_with_older_inflight(env, "SLOWI1B", ef2);
        EXPECT_TRUE(env.engine->generate_and_play("GPRF", {}).has_value());
        EXPECT_TRUE(env.engine->global_tx_is_engine_originated());
        EXPECT_EQ(*env.router->execute_line("CAL:VSG:CW?", "GLOBAL"), "0");
        const auto meas = *env.router->execute_line("CAL:VSG:MEAS? -10", "GLOBAL");
        EXPECT_EQ(meas.find("GAIN=42.00"), std::string::npos) << meas;
        (void)env.router->execute_line("VSG:POW -15", "GLOBAL");
        EXPECT_EQ(*env.router->execute_line("CAL:VSG:CW?", "GLOBAL"), "0");
        EXPECT_FALSE(env.barrier_dev->last_tx_cfg().raw_uncalibrated);
        EXPECT_DOUBLE_EQ(env.barrier_dev->last_tx_cfg().power_dbm, -15.0);
        rel_g2.release();
        EXPECT_TRUE(slow_g2.get().has_value());
    }
    (void)env.router->emergency_stop_all_rf();
}

TEST(ScpiTxRecoveryTest, SameContextGlobalParkingPreservesCwAcrossOlderLaunchesAndAbort) {
    TxTestEnv env("astrolabe_tx_same_ctx_park.db", "SIM-X410-SAMEPARK");
    const std::size_t ch0[1] = {0};
    (void)env.router->execute_line("VSG:CHAN 0", "GLOBAL");
    std::promise<void> eg1, rg1, eg2, rg2, efg, rfg;
    auto ef1 = eg1.get_future(), ef2 = eg2.get_future(), eff = efg.get_future();
    ASSERT_TRUE(env.engine->standards().register_module(std::make_shared<BlockingStandardModule>(
        eg1, rg1.get_future().share(), "SLOWG1")).has_value());
    ASSERT_TRUE(env.engine->standards().register_module(std::make_shared<BlockingStandardModule>(
        eg2, rg2.get_future().share(), "SLOWG2")).has_value());
    ASSERT_TRUE(env.engine->standards().register_module(std::make_shared<BlockingStandardModule>(
        efg, rfg.get_future().share(), "FAILG")).has_value());
    {
        auto slow_g1 = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("GLOBAL", "SLOWG1", {}); });
        ScopedPromiseRelease rel_g1{&rg1};
        ef1.wait();
        auto slow_g2 = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("GLOBAL", "SLOWG2", {}); });
        ScopedPromiseRelease rel_g2{&rg2};
        ef2.wait();
        auto fail_g = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("GLOBAL", "FAILG", {{"fail", "1"}}); });
        ScopedPromiseRelease rel_fg{&rfg};
        park_global_cw_with_older_inflight(env, "SLOWI1C", eff);
        env.barrier_dev->arm_capabilities_barrier();
        auto blocker_i3 = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("INST3", "GPRF", {}); });
        ScopedBarrierRelease rel_i3{env.barrier_dev, 2};
        env.barrier_dev->wait_capabilities_entered();
        const std::uint64_t seq0 = env.engine->tx_channel_launch_seqs(ch0)[0].second;
        rel_g1.release();
        while (env.engine->tx_channel_launch_seqs(ch0)[0].second <= seq0) std::this_thread::yield();
        const std::uint64_t seq1 = env.engine->tx_channel_launch_seqs(ch0)[0].second;
        rel_g2.release();
        while (env.engine->tx_channel_launch_seqs(ch0)[0].second <= seq1) std::this_thread::yield();
        EXPECT_TRUE(env.engine->vsg_config_snapshot().playing);
        EXPECT_FALSE(env.engine->global_tx_is_engine_originated());
        rel_fg.release();
        EXPECT_FALSE(fail_g.get().has_value());
        env.barrier_dev->release_capabilities();
        EXPECT_TRUE(blocker_i3.get().has_value() && slow_g1.get().has_value() && slow_g2.get().has_value());
    }
    EXPECT_EQ(*env.router->execute_line("CAL:VSG:CW?", "GLOBAL"), "1");
    ASSERT_TRUE(env.barrier_dev->last_tx_cfg().hw_gain_override_db.has_value());
    EXPECT_DOUBLE_EQ(*env.barrier_dev->last_tx_cfg().hw_gain_override_db, 42.0);
    (void)env.router->emergency_stop_all_rf();
}

TEST(ScpiTxRecoveryTest, ParkedGeneratedGlobalLaunchSyncsEngineLoadedWaveformOnRecovery) {
    TxTestEnv env("astrolabe_tx_parked_wf_sync.db", "SIM-X410-WFSYNC", /*with_wifi=*/true);
    const std::size_t ch0[1] = {0};
    (void)env.router->execute_line("VSG:CHAN 0", "GLOBAL");
    std::promise<void> eg3, rg3, e_i1, r_i1;
    auto ef3 = eg3.get_future(), ef_i1 = e_i1.get_future();
    ASSERT_TRUE(env.engine->standards().register_module(std::make_shared<BlockingStandardModule>(
        eg3, rg3.get_future().share(), "SLOWG3")).has_value());
    ASSERT_TRUE(env.engine->standards().register_module(std::make_shared<BlockingStandardModule>(
        e_i1, r_i1.get_future().share(), "SLOWI1D")).has_value());
    {
        auto slow_g3 = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("GLOBAL", "SLOWG3", {}); });
        ScopedPromiseRelease rel_g3{&rg3};
        ef3.wait();
        auto slow_i1 = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("INST1", "SLOWI1D", {}); });
        ScopedPromiseRelease rel_i1{&r_i1};
        ef_i1.wait();
        env.barrier_dev->arm_tx_start_barrier(1);
        auto wifi_fut = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("GLOBAL", "WIFI", {{"std", "11a"}}); });
        ScopedBarrierRelease rel_wf{env.barrier_dev, 0};
        env.barrier_dev->wait_tx_start_entered();
        env.barrier_dev->arm_capabilities_barrier();
        auto blocker_i3 = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("INST3", "GPRF", {}); });
        ScopedBarrierRelease rel_i3{env.barrier_dev, 2};
        env.barrier_dev->wait_capabilities_entered();
        const std::uint64_t seq0 = env.engine->tx_channel_launch_seqs(ch0)[0].second;
        env.barrier_dev->release_tx_start();
        while (env.engine->tx_channel_launch_seqs(ch0)[0].second <= seq0) std::this_thread::yield();
        const std::uint64_t wf_seq = env.engine->tx_channel_launch_seqs(ch0)[0].second;
        rel_i1.release();
        while (env.engine->tx_channel_launch_seqs(ch0)[0].second <= wf_seq) std::this_thread::yield();
        env.barrier_dev->release_capabilities();
        EXPECT_TRUE(blocker_i3.get().has_value() && wifi_fut.get().has_value() && slow_i1.get().has_value());
        EXPECT_EQ(env.engine->loaded_waveform_ptr(), nullptr);
        rel_g3.release();
        EXPECT_TRUE(slow_g3.get().has_value());
    }
    const auto synced_wf = env.engine->loaded_waveform_ptr();
    ASSERT_NE(synced_wf, nullptr);
    EXPECT_NE(synced_wf->standard_name.find("WIFI"), std::string::npos) << synced_wf->standard_name;
    (void)env.router->emergency_stop_all_rf();
}

TEST(ScpiTxRecoveryTest, MixedMultiChannelEngineAndRouterProvenanceIsolation) {
    TxTestEnv env("astrolabe_tx_mixed_prov.db", "SIM-X410-MIXPROV");
    const std::size_t ch0[1] = {0}, ch1[1] = {1};

    // 1. Router ch 0 + direct engine ch 1 -> stopping ch 1 clears engine-originated provenance.
    (void)env.router->execute_line("VSG:CHAN 0; :VSG:PLAY:STAT ON,GPRF", "GLOBAL");
    EXPECT_FALSE(env.engine->global_tx_is_engine_originated());
    auto cfg_rmw = env.engine->vsg_config();
    cfg_rmw.power_dbm = -12.0;
    env.engine->set_vsg_config(cfg_rmw);
    EXPECT_FALSE(env.engine->global_tx_is_engine_originated());
    VsgConfig ch1_cfg = env.engine->vsg_config_snapshot();
    ch1_cfg.channels = {1};
    ch1_cfg.channels_explicit = true;
    ASSERT_TRUE(env.engine->generate_and_play_with_config(ch1_cfg, "GPRF", {}, nullptr, true).has_value());
    EXPECT_TRUE(env.engine->global_tx_is_engine_originated());
    ASSERT_TRUE(env.engine->stop_tx_channels(ch1).has_value());
    EXPECT_FALSE(env.engine->global_tx_is_engine_originated());
    ASSERT_TRUE(env.router->emergency_stop_all_rf().has_value());

    // 2. Direct engine ch 0 + router ch 1 -> stopping ch 1 preserves engine provenance & retune on ch 0.
    env.engine->patch_vsg_config(VsgConfigPatch{.channels = std::vector<std::size_t>{0}, .channels_explicit = true});
    ASSERT_TRUE(env.engine->generate_and_play("GPRF", {}).has_value());
    EXPECT_TRUE(env.engine->global_tx_is_engine_originated());
    VsgConfig r_ch1 = env.engine->vsg_config_snapshot();
    r_ch1.channels = {1};
    r_ch1.channels_explicit = true;
    std::atomic<std::uint64_t> dummy_ep{0};
    auto ep = env.engine->snapshot_tx_stop_epochs();
    ep.ctx_abort_epoch = &dummy_ep;
    ASSERT_TRUE(env.engine->generate_and_play_with_config(r_ch1, "GPRF", {}, &ep, true).has_value());
    EXPECT_TRUE(env.engine->global_tx_is_engine_originated());
    ASSERT_TRUE(env.engine->stop_tx_channels(ch1).has_value());
    EXPECT_TRUE(env.engine->global_tx_is_engine_originated());
    EXPECT_TRUE(env.engine->device().is_tx_active_on_channels(ch0));
    (void)env.router->execute_line("VSG:POW -18", "GLOBAL");
    EXPECT_DOUBLE_EQ(env.barrier_dev->last_tx_cfg().power_dbm, -18.0);
    (void)env.router->emergency_stop_all_rf();
}

TEST(ScpiTxRecoveryTest, EngineGlobalSupersedingActiveRouterCwDoesNotResurrectCw) {
    TxTestEnv env("astrolabe_tx_eng_super_cw.db", "SIM-X410-ENGCW");
    (void)env.router->execute_line("VSG:CHAN 0; :CAL:VSG:CW ON,250e3,42", "GLOBAL");
    EXPECT_EQ(*env.router->execute_line("CAL:VSG:CW?", "GLOBAL"), "1");
    ASSERT_TRUE(env.engine->generate_and_play("GPRF", {}).has_value());
    EXPECT_EQ(*env.router->execute_line("CAL:VSG:CW?", "GLOBAL"), "0");
    const auto snap = env.router->snapshot_inst("GLOBAL");
    ASSERT_TRUE(snap.has_value());
    EXPECT_FALSE(snap->cal_vsg_cw_active);
    const auto meas = *env.router->execute_line("CAL:VSG:MEAS? -10", "GLOBAL");
    EXPECT_EQ(meas.find("GAIN=42.00"), std::string::npos) << meas;
    (void)env.router->execute_line("VSG:POW -15", "GLOBAL");
    EXPECT_EQ(*env.router->execute_line("CAL:VSG:CW?", "GLOBAL"), "0");
    EXPECT_FALSE(env.barrier_dev->last_tx_cfg().raw_uncalibrated);
    EXPECT_DOUBLE_EQ(env.barrier_dev->last_tx_cfg().power_dbm, -15.0);
    (void)env.router->emergency_stop_all_rf();
}

void wait_tx_idle_bounded(HostEngine& engine) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (engine.device().is_tx_active() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::yield();
    }
    ASSERT_FALSE(engine.device().is_tx_active());
}

TEST(ScpiTxRecoveryTest, FiniteRepeatBurstIdleHwDoesNotTransmitOnEngineOrRouterRecovery) {
    TxTestEnv env("astrolabe_tx_finite_idle.db", "SIM-X410-FINIDLE");
    // 1. Engine-originated finite burst finishes -> global_tx_is_engine_originated() is false & recovery stays idle.
    env.engine->patch_vsg_config(VsgConfigPatch{
        .repeat_count = 1, .channels = std::vector<std::size_t>{0}, .channels_explicit = true});
    ASSERT_TRUE(env.engine->generate_and_play("GPRF", {}).has_value());
    wait_tx_idle_bounded(*env.engine);
    EXPECT_FALSE(env.engine->global_tx_is_engine_originated());
    const auto idle_snap = env.router->snapshot_inst("GLOBAL");
    ASSERT_TRUE(idle_snap.has_value());
    EXPECT_FALSE(idle_snap->tx_active);
    (void)env.router->execute_line("VSG:CHAN 1", "GLOBAL");
    std::promise<void> eg1, rg1, eg2, rg2;
    auto ef1 = eg1.get_future(), ef2 = eg2.get_future();
    ASSERT_TRUE(env.engine->standards().register_module(std::make_shared<BlockingStandardModule>(
        eg1, rg1.get_future().share(), "SLOWFIN1")).has_value());
    ASSERT_TRUE(env.engine->standards().register_module(std::make_shared<BlockingStandardModule>(
        eg2, rg2.get_future().share(), "SLOWFIN2")).has_value());
    {
        auto slow_fut = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("GLOBAL", "SLOWFIN1", {}); });
        ScopedPromiseRelease rel{&rg1};
        ef1.wait();
        (void)env.router->execute_line("VSG:POW -25; :VSG:PLAY:COUN 0", "GLOBAL");
        EXPECT_TRUE(env.router->stop_inst_vsg("INST2").has_value());
        rel.release();
        EXPECT_TRUE(slow_fut.get().has_value());
    }
    EXPECT_FALSE(env.engine->device().is_tx_active());
    EXPECT_NE(env.barrier_dev->last_tx_cfg().power_dbm, -25.0);

    // 2. Router-originated finite burst finishes -> deferred retune recovery stays idle.
    (void)env.router->execute_line("VSG:POW -10; :VSG:PLAY:COUN 1; :VSG:CHAN 0; :VSG:PLAY:STAT ON,GPRF", "GLOBAL");
    wait_tx_idle_bounded(*env.engine);
    (void)env.router->execute_line("VSG:PLAY:COUN 0; :VSG:CHAN 1", "GLOBAL");
    {
        auto slow_fut = std::async(std::launch::async, [&]() { return env.router->start_inst_vsg("GLOBAL", "SLOWFIN2", {}); });
        ScopedPromiseRelease rel{&rg2};
        ef2.wait();
        (void)env.router->execute_line("VSG:POW -26", "GLOBAL");
        EXPECT_TRUE(env.router->stop_inst_vsg("INST2").has_value());
        rel.release();
        EXPECT_TRUE(slow_fut.get().has_value());
    }
    EXPECT_FALSE(env.engine->device().is_tx_active());
    EXPECT_NE(env.barrier_dev->last_tx_cfg().power_dbm, -26.0);
    (void)env.router->emergency_stop_all_rf();
}

TEST(ScpiTxRecoveryTest, DirectEngineStopChannelSwitchAndDeadChannelPruneKeepStateAccurate) {
    TxTestEnv env("astrolabe_tx_eng_stop_sw.db", "SIM-X410-STOPSW");
    // 1. GLOBAL CW -> direct engine->stop_tx() clears CAL:VSG:MEAS? stale gain override & snapshot.
    (void)env.router->execute_line("VSG:CHAN 0; :CAL:VSG:CW ON,250e3,42", "GLOBAL");
    ASSERT_TRUE(env.engine->stop_tx().has_value());
    EXPECT_EQ(*env.router->execute_line("CAL:VSG:CW?", "GLOBAL"), "0");
    const auto meas = *env.router->execute_line("CAL:VSG:MEAS? -10", "GLOBAL");
    EXPECT_EQ(meas.find("GAIN=42.00"), std::string::npos) << meas;
    // 2. Direct engine switches to ch 1 -> snapshot_inst reports live TX and inactive CW.
    env.engine->patch_vsg_config(VsgConfigPatch{
        .repeat_count = 0, .channels = std::vector<std::size_t>{1}, .channels_explicit = true});
    ASSERT_TRUE(env.engine->generate_and_play("GPRF", {}).has_value());
    const auto live_snap = env.router->snapshot_inst("GLOBAL");
    ASSERT_TRUE(live_snap.has_value());
    EXPECT_TRUE(live_snap->tx_active && live_snap->vsg_cfg.playing && !live_snap->cal_vsg_cw_active);
    ASSERT_TRUE(env.router->emergency_stop_all_rf().has_value());
    // 3. Dead finite-repeat engine ch 0 is pruned when router starts continuous GLOBAL ch 1.
    env.engine->patch_vsg_config(VsgConfigPatch{
        .repeat_count = 1, .channels = std::vector<std::size_t>{0}, .channels_explicit = true});
    ASSERT_TRUE(env.engine->generate_and_play("GPRF", {}).has_value());
    wait_tx_idle_bounded(*env.engine);
    (void)env.router->execute_line("VSG:PLAY:COUN 0; :VSG:CHAN 1; :VSG:PLAY:STAT ON,GPRF", "GLOBAL");
    const std::size_t ch1[1] = {1};
    EXPECT_TRUE(env.engine->device().is_tx_active_on_channels(ch1));
    EXPECT_TRUE(env.engine->global_engine_tx_channels().empty());
    EXPECT_FALSE(env.engine->global_tx_is_engine_originated());
    EXPECT_FALSE(env.engine->global_tx_is_engine_originated_snapshot());
    ASSERT_TRUE(env.router->emergency_stop_all_rf().has_value());
    // 4. Non-global INST1 CW overwritten by direct engine GPRF clears CAL:VSG:CW?, MEAS?, and snapshot.
    (void)env.router->execute_line("CAL:VSG:CW ON,250e3,42", "INST1");
    EXPECT_EQ(*env.router->execute_line("CAL:VSG:CW?", "INST1"), "1");
    env.engine->patch_vsg_config(VsgConfigPatch{
        .repeat_count = 0, .channels = std::vector<std::size_t>{0}, .channels_explicit = true});
    ASSERT_TRUE(env.engine->generate_and_play("GPRF", {}).has_value());
    EXPECT_EQ(*env.router->execute_line("CAL:VSG:CW?", "INST1"), "0");
    const auto i1_meas = *env.router->execute_line("CAL:VSG:MEAS? -10", "INST1");
    EXPECT_EQ(i1_meas.find("GAIN=42.00"), std::string::npos) << i1_meas;
    const auto i1_snap = env.router->snapshot_inst("INST1");
    ASSERT_TRUE(i1_snap.has_value());
    EXPECT_FALSE(i1_snap->tx_active || i1_snap->cal_vsg_cw_active);
    (void)env.router->emergency_stop_all_rf();
}

} // namespace
} // namespace astrolabe::test
