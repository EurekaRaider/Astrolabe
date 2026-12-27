#pragma once

#include <uhd/stream.hpp>
#include <uhd/types/time_spec.hpp>
#include <uhd/types/tune_request.hpp>

#include <cstddef>
#include <map>
#include <memory>
#include <string>

namespace uhd {

struct meta_range_t {
    double lo{0.0};
    double hi{0.0};
    [[nodiscard]] double start() const noexcept { return lo; }
    [[nodiscard]] double stop() const noexcept { return hi; }
};

struct dict_str_t {
    std::map<std::string, std::string> entries;
    [[nodiscard]] bool has_key(const std::string& k) const { return entries.contains(k); }
    [[nodiscard]] std::string operator[](const std::string& k) const {
        const auto it = entries.find(k);
        return it == entries.end() ? std::string{} : it->second;
    }
};

namespace usrp {

class multi_usrp {
public:
    using sptr = std::shared_ptr<multi_usrp>;
    virtual ~multi_usrp() = default;
    static sptr make(const std::string& args);

    virtual std::string get_mboard_name(std::size_t mboard = 0) = 0;
    virtual dict_str_t get_usrp_rx_info(std::size_t chan = 0) = 0;
    virtual std::size_t get_rx_num_channels() = 0;
    virtual std::size_t get_tx_num_channels() = 0;
    virtual meta_range_t get_fe_rx_freq_range(std::size_t chan = 0) = 0;
    virtual meta_range_t get_rx_gain_range(std::size_t chan = 0) = 0;
    virtual meta_range_t get_tx_gain_range(std::size_t chan = 0) = 0;
    virtual void set_rx_rate(double rate, std::size_t chan = 0) = 0;
    virtual double get_rx_rate(std::size_t chan = 0) = 0;
    virtual void set_rx_freq(const tune_request_t& req, std::size_t chan = 0) = 0;
    virtual void set_rx_bandwidth(double bw, std::size_t chan = 0) = 0;
    virtual void set_rx_gain(double gain, std::size_t chan = 0) = 0;
    virtual double get_rx_gain(std::size_t chan = 0) = 0;
    virtual rx_streamer::sptr get_rx_stream(const stream_args_t& args) = 0;
    virtual time_spec_t get_time_now(std::size_t mboard = 0) = 0;
    virtual void set_tx_rate(double rate, std::size_t chan = 0) = 0;
    virtual double get_tx_rate(std::size_t chan = 0) = 0;
    virtual void set_tx_freq(const tune_request_t& req, std::size_t chan = 0) = 0;
    virtual void set_tx_bandwidth(double bw, std::size_t chan = 0) = 0;
    virtual void set_tx_gain(double gain, std::size_t chan = 0) = 0;
    virtual double get_tx_gain(std::size_t chan = 0) = 0;
    virtual tx_streamer::sptr get_tx_stream(const stream_args_t& args) = 0;
};

} // namespace usrp
} // namespace uhd
