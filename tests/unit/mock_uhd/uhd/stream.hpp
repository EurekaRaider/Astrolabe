#pragma once

#include <uhd/types/metadata.hpp>
#include <uhd/types/stream_cmd.hpp>

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace uhd {

struct stream_args_t {
    std::string cpu_format;
    std::string otw_format;
    std::vector<std::size_t> channels;

    stream_args_t(std::string cpu = "", std::string otw = "")
        : cpu_format(std::move(cpu)), otw_format(std::move(otw)) {}
};

class rx_streamer {
public:
    using sptr = std::shared_ptr<rx_streamer>;
    virtual ~rx_streamer() = default;
    virtual std::size_t recv(const std::vector<void*>& buffs,
                             std::size_t nsamps_per_buff,
                             rx_metadata_t& md,
                             double timeout = 0.1,
                             bool one_packet = false) = 0;
    virtual void issue_stream_cmd(const stream_cmd_t& cmd) = 0;
};

class tx_streamer {
public:
    using sptr = std::shared_ptr<tx_streamer>;
    virtual ~tx_streamer() = default;
    virtual std::size_t send(const std::vector<const void*>& buffs,
                             std::size_t nsamps_per_buff,
                             const tx_metadata_t& md,
                             double timeout = 0.1) = 0;
    virtual bool recv_async_msg(async_metadata_t& md, double /*timeout*/ = 0.1) {
        md.event_code = async_metadata_t::EVENT_CODE_BURST_ACK;
        return true;
    }
};

} // namespace uhd
