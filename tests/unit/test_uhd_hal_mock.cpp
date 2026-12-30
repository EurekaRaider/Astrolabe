#include "../test_utils.hpp"

#include <astrolabe/hal/uhd/uhd_rf_device.hpp>

#include <uhd/usrp/multi_usrp.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <complex>
#include <cstddef>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {

struct MockUhdControl {
    std::mutex mu;
    std::string mboard{"X410"};
    std::size_t num_rx{4};
    std::size_t num_tx{4};
    double coerced_tx_rate_hz{20.48e6};
    float rx_sample_amp{0.1f};
    bool throw_rx_freq_once{false};
    std::atomic<std::uint64_t> rx_freq_set_calls{0};
    std::atomic<std::uint64_t> tx_eob_packets{0};
    std::atomic<std::uint64_t> tx_data_packets{0};
    std::atomic<std::uint64_t> tx_sent_samples{0};
    std::atomic<std::uint64_t> tx_timed_sob_packets{0};
    std::atomic<std::uint64_t> tx_timed_non_sob_packets{0};
    std::atomic<std::uint64_t> tx_async_msg_calls{0};
    double coerced_rx_rate_hz{0.0};
};

MockUhdControl& mock_ctl() {
    static MockUhdControl ctl;
    return ctl;
}

class MockRxStreamer final : public uhd::rx_streamer {
public:
    explicit MockRxStreamer(std::size_t n_ch) : num_ch_(n_ch) {}

    void issue_stream_cmd(const uhd::stream_cmd_t& cmd) override {
        if (cmd.stream_mode == uhd::stream_cmd_t::STREAM_MODE_NUM_SAMPS_AND_DONE) {
            remaining_.store(cmd.num_samps, std::memory_order_release);
        } else if (cmd.stream_mode == uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS) {
            remaining_.store(0, std::memory_order_release);
        }
    }

    std::size_t recv(const std::vector<void*>& buffs,
                     std::size_t nsamps,
                     uhd::rx_metadata_t& md,
                     double /*timeout*/,
                     bool /*one_packet*/) override {
        const std::size_t rem = remaining_.load(std::memory_order_acquire);
        if (rem == 0) {
            md.error_code = uhd::rx_metadata_t::ERROR_CODE_TIMEOUT;
            return 0;
        }
        const std::size_t take = std::min(rem, nsamps);
        remaining_.fetch_sub(take, std::memory_order_acq_rel);
        md.error_code = uhd::rx_metadata_t::ERROR_CODE_NONE;
        float amp = 0.1f;
        {
            std::lock_guard<std::mutex> lock(mock_ctl().mu);
            amp = mock_ctl().rx_sample_amp;
        }
        const std::size_t chs = std::min(num_ch_, buffs.size());
        for (std::size_t c = 0; c < chs; ++c) {
            auto* dst = static_cast<std::complex<float>*>(buffs[c]);
            for (std::size_t i = 0; i < take; ++i) dst[i] = {amp, 0.0f};
        }
        return take;
    }

private:
    std::size_t num_ch_{1};
    std::atomic<std::size_t> remaining_{0};
};

class MockTxStreamer final : public uhd::tx_streamer {
public:
    std::size_t send(const std::vector<const void*>& /*buffs*/,
                     std::size_t nsamps,
                     const uhd::tx_metadata_t& md,
                     double /*timeout*/) override {
        if (md.end_of_burst) {
            mock_ctl().tx_eob_packets.fetch_add(1, std::memory_order_relaxed);
        }
        if (nsamps > 0) {
            mock_ctl().tx_data_packets.fetch_add(1, std::memory_order_relaxed);
        }
        if (md.has_time_spec) {
            if (md.start_of_burst) {
                mock_ctl().tx_timed_sob_packets.fetch_add(1, std::memory_order_relaxed);
            } else {
                mock_ctl().tx_timed_non_sob_packets.fetch_add(1, std::memory_order_relaxed);
            }
        }
        mock_ctl().tx_sent_samples.fetch_add(nsamps, std::memory_order_relaxed);
        std::this_thread::sleep_for(std::chrono::microseconds(200));
        return nsamps;
    }

    bool recv_async_msg(uhd::async_metadata_t& md, double /*timeout*/) override {
        mock_ctl().tx_async_msg_calls.fetch_add(1, std::memory_order_relaxed);
        md.event_code = uhd::async_metadata_t::EVENT_CODE_BURST_ACK;
        return true;
    }
};

class MockMultiUsrp final : public uhd::usrp::multi_usrp {
public:
    MockMultiUsrp() {
        std::lock_guard<std::mutex> lock(mock_ctl().mu);
        mboard_ = mock_ctl().mboard;
        num_rx_ = mock_ctl().num_rx;
        num_tx_ = mock_ctl().num_tx;
        coerced_tx_rate_hz_ = mock_ctl().coerced_tx_rate_hz;
        rx_rate_.assign(num_rx_, 20e6);
        rx_gain_.assign(num_rx_, 30.0);
        tx_rate_.assign(num_tx_, coerced_tx_rate_hz_);
        tx_gain_.assign(num_tx_, 40.0);
    }

    std::string get_mboard_name(std::size_t) override { return mboard_; }
    uhd::dict_str_t get_usrp_rx_info(std::size_t) override {
        return uhd::dict_str_t{{{"mboard_serial", "MOCK-UHD-001"}}};
    }
    std::size_t get_rx_num_channels() override { return num_rx_; }
    std::size_t get_tx_num_channels() override { return num_tx_; }
    uhd::meta_range_t get_fe_rx_freq_range(std::size_t) override { return {70e6, 7.2e9}; }
    uhd::meta_range_t get_rx_gain_range(std::size_t) override { return {0.0, 60.0}; }
    uhd::meta_range_t get_tx_gain_range(std::size_t) override { return {0.0, 60.0}; }

    void set_rx_rate(double r, std::size_t c) override {
        double eff_r = r;
        {
            std::lock_guard<std::mutex> lock(mock_ctl().mu);
            if (mock_ctl().coerced_rx_rate_hz > 0.0) eff_r = mock_ctl().coerced_rx_rate_hz;
        }
        if (c < rx_rate_.size()) rx_rate_[c] = eff_r;
    }
    double get_rx_rate(std::size_t c) override { return c < rx_rate_.size() ? rx_rate_[c] : 20e6; }
    void set_rx_freq(const uhd::tune_request_t&, std::size_t) override {
        mock_ctl().rx_freq_set_calls.fetch_add(1, std::memory_order_relaxed);
        std::lock_guard<std::mutex> lock(mock_ctl().mu);
        if (mock_ctl().throw_rx_freq_once) {
            mock_ctl().throw_rx_freq_once = false;
            throw std::runtime_error("Injected mid-tune RX LO fault");
        }
    }
    void set_rx_bandwidth(double, std::size_t) override {}
    void set_rx_gain(double g, std::size_t c) override {
        if (c < rx_gain_.size()) rx_gain_[c] = std::round(g); // 1.0 dB hardware step quantization
    }
    double get_rx_gain(std::size_t c) override { return c < rx_gain_.size() ? rx_gain_[c] : 0.0; }
    uhd::rx_streamer::sptr get_rx_stream(const uhd::stream_args_t& args) override {
        return std::make_shared<MockRxStreamer>(std::max<std::size_t>(1, args.channels.size()));
    }
    uhd::time_spec_t get_time_now(std::size_t) override { return uhd::time_spec_t(1.0); }

    void set_tx_rate(double r, std::size_t c) override {
        if (c < tx_rate_.size()) {
            tx_rate_[c] = (std::abs(r - 20.0e6) < 1.0 && coerced_tx_rate_hz_ > 0.0) ? coerced_tx_rate_hz_ : r;
        }
    }
    double get_tx_rate(std::size_t c) override { return c < tx_rate_.size() ? tx_rate_[c] : 20e6; }
    void set_tx_freq(const uhd::tune_request_t&, std::size_t) override {}
    void set_tx_bandwidth(double, std::size_t) override {}
    void set_tx_gain(double g, std::size_t c) override { if (c < tx_gain_.size()) tx_gain_[c] = std::round(g); }
    double get_tx_gain(std::size_t c) override { return c < tx_gain_.size() ? tx_gain_[c] : 0.0; }
    uhd::tx_streamer::sptr get_tx_stream(const uhd::stream_args_t&) override {
        return std::make_shared<MockTxStreamer>();
    }

private:
    std::string mboard_;
    std::size_t num_rx_{4};
    std::size_t num_tx_{4};
    double coerced_tx_rate_hz_{20.48e6};
    std::vector<double> rx_rate_;
    std::vector<double> rx_gain_;
    std::vector<double> tx_rate_;
    std::vector<double> tx_gain_;
};

astrolabe::IdealBasebandWaveform make_unit_cw(double fs_hz, std::size_t n = 1024) {
    astrolabe::IdealBasebandWaveform wf;
    wf.standard_name = "GPRF";
    wf.sample_rate_hz = fs_hz;
    wf.occupied_bw_hz = 1e6;
    wf.num_channels = 1;
    wf.packet_samples = n;
    wf.samples.assign(n, {1.0f, 0.0f});
    return wf;
}

TEST(UhdHalMockTest, SiblingTxBankAcceptsCoercedRateAndRejectsIncompatibleFreq) {
    {
        std::lock_guard<std::mutex> lock(mock_ctl().mu);
        mock_ctl().mboard = "X410";
        mock_ctl().num_rx = 4;
        mock_ctl().num_tx = 4;
        mock_ctl().coerced_tx_rate_hz = 20.48e6;
    }
    mock_ctl().tx_eob_packets.store(0);
    auto dev_res = astrolabe::hal::UhdRfDevice::open("type=x4xx");
    ASSERT_TRUE(dev_res.has_value()) << dev_res.error().message;
    auto& dev = **dev_res;
    EXPECT_EQ(dev.capabilities().backend_type, "uhd_x410");

    const auto wf = make_unit_cw(20.0e6);
    astrolabe::VsgConfig c0;
    c0.center_freq_hz = 5.18e9;
    c0.power_dbm = -15.0;
    c0.channels = {0};
    ASSERT_TRUE(dev.start_tx_waveform(wf, c0).has_value());

    // Sibling channel 1 on bank 0 requesting identical 20 MSps / 5.18 GHz must succeed despite 20.48 MSps coercion.
    astrolabe::VsgConfig c1 = c0;
    c1.channels = {1};
    const auto sib_ok = dev.start_tx_waveform(wf, c1);
    EXPECT_TRUE(sib_ok.has_value()) << (sib_ok ? "" : sib_ok.error().message);
    EXPECT_TRUE(dev.is_tx_active_on_channels(std::array<std::size_t, 1>{0}));
    EXPECT_TRUE(dev.is_tx_active_on_channels(std::array<std::size_t, 1>{1}));

    // Sibling channel 1 at a different LO frequency must still fail with daughterboard bank conflict.
    astrolabe::VsgConfig c1_bad = c1;
    c1_bad.center_freq_hz = 5.24e9;
    ASSERT_TRUE(dev.stop_tx_channels(std::array<std::size_t, 1>{1}).has_value());
    EXPECT_FALSE(dev.start_tx_waveform(wf, c1_bad).has_value());

    ASSERT_TRUE(dev.stop_tx().has_value());
    EXPECT_FALSE(dev.is_tx_active());
    EXPECT_GE(mock_ctl().tx_eob_packets.load(), 2u);
}

TEST(UhdHalMockTest, RxStepToleranceAndClipSaturationDetection) {
    {
        std::lock_guard<std::mutex> lock(mock_ctl().mu);
        mock_ctl().mboard = "B200";
        mock_ctl().num_rx = 1;
        mock_ctl().num_tx = 1;
        mock_ctl().rx_sample_amp = 0.25f;
    }
    auto dev_res = astrolabe::hal::UhdRfDevice::open("type=b200");
    ASSERT_TRUE(dev_res.has_value());
    auto& dev = **dev_res;
    EXPECT_EQ(dev.capabilities().backend_type, "uhd_b200");

    // Lock RX ceiling at 50.6 dB; hardware 1.0 dB step rounds 50.6 -> 51.0 (+0.4 dB <= 0.55 dB tolerance).
    auto& cal = dev.calibrator();
    ASSERT_TRUE(cal.record_point({astrolabe::CalEntryType::RxPower, 0, 5.18e9, 40.0, 0.0, 0.0, -10.0, -10.0}).has_value());
    ASSERT_TRUE(cal.record_point({astrolabe::CalEntryType::RxPower, 0, 5.18e9, 50.6, 0.0, 0.0, -10.0, -10.0}).has_value());
    EXPECT_TRUE(cal.mark_gain_saturated(astrolabe::RfDirection::Rx, 0, 5.18e9, 55.0).has_value());
    auto blob = cal.serialize_payload();
    ASSERT_TRUE(blob.has_value());
    auto snap = cal.compile_snapshot(1, *blob, {}, "DEFAULT");
    ASSERT_TRUE(snap.has_value());
    dev.publish_calibration_snapshot(std::move(*snap));

    astrolabe::VsaConfig vcfg;
    vcfg.center_freq_hz = 5.18e9;
    vcfg.sample_rate_hz = 10e6;
    vcfg.bandwidth_hz = 10e6;
    vcfg.capture_time_s = 0.0001;
    vcfg.hw_gain_override_db = 50.6;
    const auto b_ok = dev.capture_calibrated_burst(vcfg);
    ASSERT_TRUE(b_ok.has_value()) << b_ok.error().message;
    EXPECT_FALSE(b_ok->meta.is_saturated);

    {
        std::lock_guard<std::mutex> lock(mock_ctl().mu);
        mock_ctl().rx_sample_amp = 1.0f;
    }
    const auto b_clip = dev.capture_calibrated_burst(vcfg);
    ASSERT_TRUE(b_clip.has_value());
    EXPECT_TRUE(b_clip->meta.is_saturated);
}

TEST(UhdHalMockTest, SiblingRxCacheInvalidatedBeforeThrowingTuneAndMimoTxUsesTimedSob) {
    {
        std::lock_guard<std::mutex> lock(mock_ctl().mu);
        mock_ctl().mboard = "X410";
        mock_ctl().num_rx = 4;
        mock_ctl().num_tx = 4;
        mock_ctl().rx_sample_amp = 0.1f;
        mock_ctl().throw_rx_freq_once = false;
    }
    mock_ctl().rx_freq_set_calls.store(0);
    mock_ctl().tx_timed_sob_packets.store(0);
    mock_ctl().tx_timed_non_sob_packets.store(0);

    auto dev_res = astrolabe::hal::UhdRfDevice::open("type=x4xx");
    ASSERT_TRUE(dev_res.has_value());
    auto& dev = **dev_res;

    // Prime channel 0 RX cache at 5.18 GHz.
    astrolabe::VsaConfig c0;
    c0.center_freq_hz = 5.18e9;
    c0.sample_rate_hz = 20e6;
    c0.bandwidth_hz = 20e6;
    c0.capture_time_s = 0.0001;
    c0.channels = {0};
    ASSERT_TRUE(dev.capture_calibrated_burst(c0).has_value());
    const auto calls_after_c0 = mock_ctl().rx_freq_set_calls.load();

    // Tune sibling channel 1 to 5.24 GHz with injected mid-tune throw -> must invalidate ch0 cache!
    astrolabe::VsaConfig c1 = c0;
    c1.center_freq_hz = 5.24e9;
    c1.channels = {1};
    {
        std::lock_guard<std::mutex> lock(mock_ctl().mu);
        mock_ctl().throw_rx_freq_once = true;
    }
    EXPECT_FALSE(dev.capture_calibrated_burst(c1).has_value());

    // Subsequent ch0 capture at 5.18 GHz MUST re-invoke set_rx_freq instead of trusting stale cache.
    ASSERT_TRUE(dev.capture_calibrated_burst(c0).has_value());
    EXPECT_GT(mock_ctl().rx_freq_set_calls.load(), calls_after_c0 + 1);

    // Multi-channel 2x2 MIMO TX (> 1 DMA chunk & 2 repeats) must arm timed SOB on packet 1 only.
    mock_ctl().tx_data_packets.store(0);
    auto wf2 = std::make_shared<astrolabe::IdealBasebandWaveform>();
    wf2->standard_name = "GPRF";
    wf2->sample_rate_hz = 20.0e6;
    wf2->occupied_bw_hz = 1e6;
    wf2->num_channels = 2;
    wf2->packet_samples = 8192;
    wf2->samples.assign(16384, {1.0f, 0.0f});
    astrolabe::VsgConfig tcfg;
    tcfg.center_freq_hz = 5.18e9;
    tcfg.power_dbm = -15.0;
    tcfg.channels = {0, 1};
    tcfg.repeat_count = 2;
    ASSERT_TRUE(dev.start_tx_waveform(*wf2, tcfg).has_value());
    EXPECT_TRUE(astrolabe::test::wait_until([&]() { return !dev.is_tx_active(); }, 2000));
    EXPECT_GE(mock_ctl().tx_data_packets.load(), 4u);
    EXPECT_EQ(mock_ctl().tx_timed_sob_packets.load(), 1u);
    EXPECT_EQ(mock_ctl().tx_timed_non_sob_packets.load(), 0u);
}

TEST(UhdHalMockTest, RawTxGainCeilingCoercedRxSampleCountAndFiniteBurstAck) {
    {
        std::lock_guard<std::mutex> lock(mock_ctl().mu);
        mock_ctl().mboard = "X410";
        mock_ctl().num_rx = 2;
        mock_ctl().num_tx = 2;
        mock_ctl().coerced_tx_rate_hz = 20.0e6;
        mock_ctl().coerced_rx_rate_hz = 30.72e6;
        mock_ctl().rx_sample_amp = 0.1f;
        mock_ctl().throw_rx_freq_once = false;
    }
    mock_ctl().tx_async_msg_calls.store(0);

    auto dev_res = astrolabe::hal::UhdRfDevice::open("type=x4xx");
    ASSERT_TRUE(dev_res.has_value());
    auto& dev = **dev_res;

    // Coerced RX rate (30.72 MS/s vs requested 20 MS/s) must size captured samples from actual rate.
    astrolabe::VsaConfig vcfg;
    vcfg.center_freq_hz = 2.4e9;
    vcfg.sample_rate_hz = 20.0e6;
    vcfg.bandwidth_hz = 20.0e6;
    vcfg.capture_time_s = 0.001;
    vcfg.channels = {0};
    auto rx_res = dev.capture_calibrated_burst(vcfg);
    ASSERT_TRUE(rx_res.has_value()) << rx_res.error().message;
    EXPECT_NEAR(rx_res->meta.sample_rate_hz, 30.72e6, 1.0);
    EXPECT_EQ(rx_res->meta.samples_per_channel, 30720u);

    // Even raw_uncalibrated TX must enforce upper hardware gain ceiling (caps.tx_max_gain_db + 1.2).
    auto wf = make_unit_cw(20.0e6, 2048);
    astrolabe::VsgConfig raw_over;
    raw_over.center_freq_hz = 2.4e9;
    raw_over.power_dbm = 0.0;
    raw_over.hw_gain_override_db = 90.0;
    raw_over.raw_uncalibrated = true;
    raw_over.channels = {0};
    EXPECT_FALSE(dev.start_tx_waveform(wf, raw_over).has_value());

    // Finite-repeat TX must poll recv_async_msg() for BURST_ACK before marking inactive.
    astrolabe::VsgConfig fin_cfg;
    fin_cfg.center_freq_hz = 2.4e9;
    fin_cfg.power_dbm = -15.0;
    fin_cfg.channels = {0};
    fin_cfg.repeat_count = 1;
    ASSERT_TRUE(dev.start_tx_waveform(wf, fin_cfg).has_value());
    EXPECT_TRUE(astrolabe::test::wait_until([&]() { return !dev.is_tx_active(); }, 2000));
    EXPECT_GE(mock_ctl().tx_async_msg_calls.load(), 1u);
    {
        std::lock_guard<std::mutex> lock(mock_ctl().mu);
        mock_ctl().coerced_rx_rate_hz = 0.0;
    }
}

} // namespace

namespace uhd::usrp {

multi_usrp::sptr multi_usrp::make(const std::string& /*args*/) {
    return std::make_shared<MockMultiUsrp>();
}

} // namespace uhd::usrp
