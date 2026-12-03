#include "scpi_internal.hpp"

#include <astrolabe/core/async_logger.hpp>
#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/fft.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <sstream>
#include <string>

namespace astrolabe::scpi {

using detail::fmt_double;
using detail::format_channels_plus;
using detail::match;

namespace {

bool is_strict_read_only_single(const ScpiCommand& cmd, const HostEngine& engine) {
    if (!cmd.is_query || cmd.header_nodes.empty()) return false;
    const auto& n = cmd.header_nodes;
    if (n.size() == 1) {
        return ScpiParser::match_mnemonic(n[0], "*IDN") ||
               ScpiParser::match_mnemonic(n[0], "*OPC");
    }
    if (ScpiParser::match_mnemonic(n[0], "FETCh")) {
        if (n.size() == 3 && ScpiParser::match_mnemonic(n[1], "SPECtrum") &&
            ScpiParser::match_mnemonic(n[2], "BINary")) {
            return true;
        }
        const bool valid_target = (engine.standards().find_by_prefix(n[1]) != nullptr) ||
                                  ScpiParser::match_indexed_mnemonic(n[1], "INSTance").has_value();
        if (!valid_target) return false;
        if (n.size() == 3) return true;
        return n.size() == 4 && ScpiParser::match_mnemonic(n[2], "TRACe") &&
               ScpiParser::match_mnemonic(n[3], "CONStellation");
    }
    if (ScpiParser::match_mnemonic(n[0], "HW")) {
        return n.size() == 2 && (ScpiParser::match_mnemonic(n[1], "CAPabilities") ||
                                 ScpiParser::match_mnemonic(n[1], "STANdards") ||
                                 ScpiParser::match_mnemonic(n[1], "LIST"));
    }
    if (ScpiParser::match_mnemonic(n[0], "SYSTem")) {
        // SYSTem:ERRor? pops/mutates the live ATE error queue and is NOT read-only safe!
        if (n.size() == 2 && ScpiParser::match_mnemonic(n[1], "INSTance")) return true;
        if (n.size() == 3 && ScpiParser::match_mnemonic(n[1], "STD") &&
            ScpiParser::match_mnemonic(n[2], "LIST")) {
            return true;
        }
        if (n.size() == 3 && ScpiParser::match_mnemonic(n[1], "LOG")) {
            return ScpiParser::match_mnemonic(n[2], "STATe") ||
                   ScpiParser::match_mnemonic(n[2], "LEVel") ||
                   ScpiParser::match_mnemonic(n[2], "DIRectory") ||
                   ScpiParser::match_mnemonic(n[2], "STATus");
        }
        return false;
    }
    if (ScpiParser::match_mnemonic(n[0], "ROUTe")) {
        if (n.size() == 2 && ScpiParser::match_mnemonic(n[1], "INSTance")) return true;
        if (ScpiParser::match_mnemonic(n[1], "FIXTure")) {
            return n.size() == 2 ||
                   (n.size() == 3 && (ScpiParser::match_mnemonic(n[2], "SELect") ||
                                      ScpiParser::match_mnemonic(n[2], "LIST")));
        }
        if (n.size() == 3 && ScpiParser::match_mnemonic(n[1], "INSTance") &&
            ScpiParser::match_mnemonic(n[2], "LIST")) {
            return true;
        }
        if (n.size() >= 3 && ScpiParser::match_mnemonic(n[2], "LOSS")) {
            return n.size() == 3 ||
                   (n.size() == 4 && ScpiParser::match_mnemonic(n[3], "TABLe"));
        }
        return false;
    }
    if (ScpiParser::match_mnemonic(n[0], "CALibration")) {
        if (n.size() == 2 && ScpiParser::match_mnemonic(n[1], "STATus")) return true;
        if (ScpiParser::match_mnemonic(n[1], "VSA") || ScpiParser::match_mnemonic(n[1], "VSG")) {
            if (n.size() == 3 && ScpiParser::match_mnemonic(n[2], "LOSS")) return true;
            if (n.size() == 4 && ScpiParser::match_mnemonic(n[2], "LOSS") &&
                ScpiParser::match_mnemonic(n[3], "EFFective")) {
                return true;
            }
            if (n.size() == 3 && ScpiParser::match_mnemonic(n[1], "VSG") &&
                ScpiParser::match_mnemonic(n[2], "CW")) {
                return true;
            }
        }
        return false;
    }
    if (ScpiParser::match_mnemonic(n[0], "VSA")) {
        if (n.size() == 2) {
            return ScpiParser::match_mnemonic(n[1], "FREQuency") ||
                   ScpiParser::match_mnemonic(n[1], "SRATe") ||
                   ScpiParser::match_mnemonic(n[1], "BANDwidth") ||
                   ScpiParser::match_mnemonic(n[1], "BW") ||
                   ScpiParser::match_mnemonic(n[1], "REFLevel") ||
                   ScpiParser::match_mnemonic(n[1], "GAIN") ||
                   ScpiParser::match_mnemonic(n[1], "TIME") ||
                   ScpiParser::match_mnemonic(n[1], "COUNt") ||
                   ScpiParser::match_mnemonic(n[1], "CHANnels") ||
                   ScpiParser::match_mnemonic(n[1], "LOSS") ||
                   ScpiParser::match_mnemonic(n[1], "TRIGger");
        }
        if (n.size() == 3) {
            return (ScpiParser::match_mnemonic(n[1], "CAPTure") &&
                    (ScpiParser::match_mnemonic(n[2], "TIME") ||
                     ScpiParser::match_mnemonic(n[2], "COUNt"))) ||
                   ((ScpiParser::match_mnemonic(n[1], "LOSS") ||
                     ScpiParser::match_mnemonic(n[1], "GAIN")) &&
                    ScpiParser::match_mnemonic(n[2], "EFFective")) ||
                   (ScpiParser::match_mnemonic(n[1], "MASK") &&
                    (ScpiParser::match_mnemonic(n[2], "STITch") ||
                     ScpiParser::match_mnemonic(n[2], "AGAIn"))) ||
                   (ScpiParser::match_mnemonic(n[1], "TRIGger") &&
                    (ScpiParser::match_mnemonic(n[2], "SOURce") ||
                     ScpiParser::match_mnemonic(n[2], "LEVel")));
        }
        return false;
    }
    if (ScpiParser::match_mnemonic(n[0], "VSG")) {
        if (n.size() == 2) {
            return ScpiParser::match_mnemonic(n[1], "FREQuency") ||
                   ScpiParser::match_mnemonic(n[1], "POWer") ||
                   ScpiParser::match_mnemonic(n[1], "GAIN") ||
                   ScpiParser::match_mnemonic(n[1], "CHANnels") ||
                   ScpiParser::match_mnemonic(n[1], "LOSS");
        }
        if (n.size() == 3) {
            return ((ScpiParser::match_mnemonic(n[1], "LOSS") ||
                     ScpiParser::match_mnemonic(n[1], "GAIN")) &&
                    ScpiParser::match_mnemonic(n[2], "EFFective")) ||
                   (ScpiParser::match_mnemonic(n[1], "PLAY") &&
                    (ScpiParser::match_mnemonic(n[2], "COUNt") ||
                     ScpiParser::match_mnemonic(n[2], "STATe")));
        }
        return false;
    }
    if (auto mod = engine.standards().find_by_prefix(n[0])) {
        if (n.size() == 2 && (ScpiParser::match_mnemonic(n[1], "MODE") ||
                              ScpiParser::match_mnemonic(n[1], "STANdard") ||
                              ScpiParser::match_mnemonic(n[1], "CONFig"))) {
            return true;
        }
        const std::span<const std::string> subnodes(n.data() + 1, n.size() - 1);
        return matches_scpi_param_rule(mod->scpi_param_rules(), subnodes);
    }
    return false;
}

} // namespace

bool ScpiRouter::is_read_only_line(std::string_view line) const {
    const auto cmds = ScpiParser::resolve_compound_commands(ScpiParser::parse_line(line));
    if (cmds.empty()) return true;
    for (const auto& resolved : cmds) {
        if (resolved.syntax_error || !is_strict_read_only_single(resolved, engine_)) {
            return false;
        }
    }
    return true;
}


bool ScpiRouter::handle_system_and_hw(InstContext& ctx,
                                      const ScpiCommand& cmd,
                                      std::optional<std::string>& out) {
    if (match(cmd, 0, "*IDN") && cmd.is_query) {
        const auto& caps = engine_.device().capabilities();
        out = "Astrolabe," + caps.model_name + "," + caps.serial + ",1.0.0";
        return true;
    }
    if (match(cmd, 0, "*CLS") && !cmd.is_query) {
        std::lock_guard<std::mutex> lock(ctx.err_mu);
        ctx.error_queue.clear();
        return true;
    }
    if (match(cmd, 0, "*RST") && !cmd.is_query) {
        if (ctx.is_global) {
            {
                std::lock_guard<std::mutex> lock(ctx.state_mu);
                ++ctx.tx_stop_seq;
                ctx.cal_vsa_loss_override_db.reset();
                ctx.cal_vsg_loss_override_db.reset();
                ctx.cal_vsg_cw_gain_override_db.reset();
                ctx.cal_vsg_cw_active = false;
                ctx.last_spectrum.reset();
                ctx.standard_params.clear();
            }
            engine_.reset();
        } else {
            std::vector<std::size_t> chs;
            {
                std::lock_guard<std::mutex> lock(ctx.state_mu);
                ++ctx.tx_stop_seq;
                chs = ctx.physical_channels;
                ctx.vsa_cfg = VsaConfig{};
                ctx.vsa_explicitly_modified = false;
                ctx.vsg_cfg = VsgConfig{};
                ctx.cal_vsa_loss_override_db.reset();
                ctx.cal_vsg_loss_override_db.reset();
                ctx.cal_vsg_cw_gain_override_db.reset();
                ctx.cal_vsg_cw_active = false;
                if (!ctx.physical_channels.empty()) {
                    ctx.vsa_cfg.channels = ctx.physical_channels;
                    ctx.vsg_cfg.channels = ctx.physical_channels;
                }
                ctx.vsa_cfg.fixture_id = ctx.fixture_id;
                ctx.vsg_cfg.fixture_id = ctx.fixture_id;
                ctx.loaded_waveform.reset();
                ctx.last_results.clear();
                ctx.last_spectrum.reset();
                ctx.standard_params.clear();
            }
            if (!chs.empty()) {
                if (auto r = engine_.stop_tx_channels(chs); !r) {
                    push_error(ctx, -200, r.error().message);
                }
            }
        }
        return true;
    }
    if (match(cmd, 0, "*OPC")) {
        if (cmd.is_query) {
            out = "1";
        }
        return true;
    }

    if (match(cmd, 0, "SYSTem")) {
        if (match(cmd, 1, "ERRor") && cmd.is_query) {
            out = pop_error(ctx);
            return true;
        }
        if (match(cmd, 1, "INSTance") && cmd.is_query) {
            std::vector<std::size_t> chs;
            std::uint16_t port = 0;
            if (ctx.is_global) {
                chs = engine_.vsa_config().channels;
                std::lock_guard<std::mutex> lock(ctx.state_mu);
                port = ctx.bound_port;
            } else {
                std::lock_guard<std::mutex> lock(ctx.state_mu);
                chs = ctx.physical_channels;
                port = ctx.bound_port;
            }
            out = ctx.inst_id + ",ch=" + format_channels_plus(chs) + ",port=" +
                  std::to_string(port) + ",fixture=" + effective_fixture(ctx);
            return true;
        }
        if (match(cmd, 1, "STD") && match(cmd, 2, "LIST") && cmd.is_query) {
            const auto prefixes = engine_.standards().list_prefixes();
            std::ostringstream oss;
            for (std::size_t i = 0; i < prefixes.size(); ++i) {
                if (i > 0) oss << ',';
                oss << prefixes[i];
            }
            out = oss.str();
            return true;
        }
        if (match(cmd, 1, "LOG")) {
            auto& logger = AsyncLogger::global();
            if (match(cmd, 2, "STATe")) {
                if (cmd.is_query) {
                    out = logger.is_enabled() ? "1" : "0";
                    return true;
                }
                if (cmd.args.empty()) {
                    push_error(ctx, -109, "SYST:LOG:STAT requires ON|OFF|1|0");
                    return true;
                }
                const auto on = detail::parse_scpi_bool(cmd.args[0]);
                if (!on) {
                    push_error(ctx, -108, "Invalid boolean for SYST:LOG:STAT: " + cmd.args[0]);
                    return true;
                }
                if (auto r = logger.set_enabled(*on); !r) {
                    push_error(ctx, -200, r.error().message);
                }
                return true;
            }
            if (match(cmd, 2, "LEVel")) {
                if (cmd.is_query) {
                    out = AsyncLogger::level_to_string(logger.level());
                    return true;
                }
                if (cmd.args.empty()) {
                    push_error(ctx, -109, "SYST:LOG:LEV requires DEBUG|INFO|WARN|ERROR");
                    return true;
                }
                auto lvl = AsyncLogger::parse_level(cmd.args[0]);
                if (!lvl) {
                    push_error(ctx, -222, lvl.error().message);
                } else {
                    logger.set_level(*lvl);
                }
                return true;
            }
            if (match(cmd, 2, "DIRectory")) {
                if (cmd.is_query) {
                    out = logger.stats().directory;
                    return true;
                }
                if (cmd.args.empty()) {
                    push_error(ctx, -109, "SYST:LOG:DIR requires <path>");
                    return true;
                }
                if (auto r = logger.set_directory(cmd.args[0]); !r) {
                    push_error(ctx, -200, r.error().message);
                }
                return true;
            }
            if (match(cmd, 2, "ROTate") && !cmd.is_query) {
                logger.force_rotate();
                return true;
            }
            if (match(cmd, 2, "STATus") && cmd.is_query) {
                const auto st = logger.stats();
                std::ostringstream oss;
                oss << "enabled=" << (st.enabled ? 1 : 0)
                    << ",level=" << AsyncLogger::level_to_string(st.level)
                    << ",dir=" << st.directory
                    << ",file=" << st.active_file
                    << ",written=" << st.written_count
                    << ",dropped=" << st.dropped_count
                    << ",rotations=" << st.rotation_count;
                out = oss.str();
                return true;
            }
        }
        return false;
    }

    if (match(cmd, 0, "HW")) {
        if (match(cmd, 1, "CAPabilities") && cmd.is_query) {
            const auto& c = engine_.device().capabilities();
            std::ostringstream oss;
            oss << "backend=" << c.backend_type
                << ",model=" << c.model_name
                << ",serial=" << c.serial
                << ",rx_ch=" << c.num_rx_channels
                << ",tx_ch=" << c.num_tx_channels
                << ",min_hz=" << fmt_double(c.min_freq_hz, 0)
                << ",max_hz=" << fmt_double(c.max_freq_hz, 0)
                << ",max_bw_hz=" << fmt_double(c.max_instantaneous_bw_hz, 0)
                << ",flat_bw_hz=" << fmt_double(c.usable_flat_bw_hz, 0)
                << ",rx_gain_db=" << fmt_double(c.rx_min_gain_db, 2) << ".."
                << fmt_double(c.rx_max_gain_db, 2)
                << ",tx_gain_db=" << fmt_double(c.tx_min_gain_db, 2) << ".."
                << fmt_double(c.tx_max_gain_db, 2)
                << ",simd=" << dsp::simd_backend_name()
                << ",fft=" << dsp::default_fft_backend_name();
            out = oss.str();
            return true;
        }
        if ((match(cmd, 1, "STANdards") || match(cmd, 1, "LIST")) && cmd.is_query) {
            const auto prefixes = engine_.standards().list_prefixes();
            std::ostringstream oss;
            for (std::size_t i = 0; i < prefixes.size(); ++i) {
                if (i > 0) oss << ',';
                oss << prefixes[i];
            }
            out = oss.str();
            return true;
        }
    }
    return false;
}


} // namespace astrolabe::scpi
