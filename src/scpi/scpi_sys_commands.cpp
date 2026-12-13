#include "scpi_internal.hpp"

#include <astrolabe/core/async_logger.hpp>
#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <sstream>
#include <string>
#include <vector>

namespace astrolabe::scpi {

using detail::fmt_double;
using detail::match;
using detail::match_leaf;

namespace {

[[nodiscard]] bool is_read_only_sys_hw_route_cal(const std::vector<std::string>& n) {
    if (ScpiParser::match_mnemonic(n[0], "HW")) {
        return n.size() == 2 && (ScpiParser::match_mnemonic(n[1], "CAPabilities") ||
                                 ScpiParser::match_mnemonic(n[1], "STANdards") ||
                                 ScpiParser::match_mnemonic(n[1], "LIST"));
    }
    if (ScpiParser::match_mnemonic(n[0], "SYSTem")) {
        if (n.size() == 2 && ScpiParser::match_mnemonic(n[1], "INSTance")) return true;
        if (n.size() == 3 && ScpiParser::match_mnemonic(n[1], "STD") &&
            ScpiParser::match_mnemonic(n[2], "LIST")) {
            return true;
        }
        return n.size() == 3 && ScpiParser::match_mnemonic(n[1], "LOG") &&
               (ScpiParser::match_mnemonic(n[2], "STATe") ||
                ScpiParser::match_mnemonic(n[2], "LEVel") ||
                ScpiParser::match_mnemonic(n[2], "DIRectory") ||
                ScpiParser::match_mnemonic(n[2], "STATus"));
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
        return n.size() >= 3 && ScpiParser::match_mnemonic(n[2], "LOSS") &&
               (n.size() == 3 || (n.size() == 4 && ScpiParser::match_mnemonic(n[3], "TABLe")));
    }
    if (ScpiParser::match_mnemonic(n[0], "CALibration")) {
        if (n.size() == 2 && ScpiParser::match_mnemonic(n[1], "STATus")) return true;
        if (!ScpiParser::match_mnemonic(n[1], "VSA") && !ScpiParser::match_mnemonic(n[1], "VSG")) {
            return false;
        }
        if (n.size() == 3 && ScpiParser::match_mnemonic(n[2], "LOSS")) return true;
        if (n.size() == 4 && ScpiParser::match_mnemonic(n[2], "LOSS") &&
            ScpiParser::match_mnemonic(n[3], "EFFective")) {
            return true;
        }
        return n.size() == 3 && ScpiParser::match_mnemonic(n[1], "VSG") &&
               ScpiParser::match_mnemonic(n[2], "CW");
    }
    return false;
}

[[nodiscard]] bool is_read_only_vsa_vsg(const std::vector<std::string>& n) {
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
        return n.size() == 3 &&
               ((ScpiParser::match_mnemonic(n[1], "CAPTure") &&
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
                  ScpiParser::match_mnemonic(n[2], "LEVel"))));
    }
    if (ScpiParser::match_mnemonic(n[0], "VSG")) {
        if (n.size() == 2) {
            return ScpiParser::match_mnemonic(n[1], "FREQuency") ||
                   ScpiParser::match_mnemonic(n[1], "POWer") ||
                   ScpiParser::match_mnemonic(n[1], "GAIN") ||
                   ScpiParser::match_mnemonic(n[1], "CHANnels") ||
                   ScpiParser::match_mnemonic(n[1], "LOSS");
        }
        return n.size() == 3 &&
               (((ScpiParser::match_mnemonic(n[1], "LOSS") ||
                  ScpiParser::match_mnemonic(n[1], "GAIN")) &&
                 ScpiParser::match_mnemonic(n[2], "EFFective")) ||
                (ScpiParser::match_mnemonic(n[1], "PLAY") &&
                 (ScpiParser::match_mnemonic(n[2], "COUNt") ||
                  ScpiParser::match_mnemonic(n[2], "STATe"))));
    }
    return false;
}

[[nodiscard]] bool is_strict_read_only_single(const ScpiCommand& cmd, const HostEngine& engine) {
    if (!cmd.is_query || cmd.header_nodes.empty()) return false;
    const auto& n = cmd.header_nodes;
    if (n.size() == 1) {
        return ScpiParser::match_mnemonic(n[0], "*IDN") ||
               ScpiParser::match_mnemonic(n[0], "*OPC") ||
               ScpiParser::match_mnemonic(n[0], "*STB") ||
               ScpiParser::match_mnemonic(n[0], "*ESE") ||
               ScpiParser::match_mnemonic(n[0], "*SRE") ||
               ScpiParser::match_mnemonic(n[0], "*TST");
    }
    if (ScpiParser::match_mnemonic(n[0], "FETCh")) {
        if (n.size() == 3 && ScpiParser::match_mnemonic(n[1], "SPECtrum") &&
            ScpiParser::match_mnemonic(n[2], "BINary")) {
            return true;
        }
        const bool valid_target = (engine.standards().find_by_prefix(n[1]) != nullptr) ||
                                  ScpiParser::match_indexed_mnemonic(n[1], "INSTance").has_value();
        return valid_target && (n.size() == 3 ||
                                (n.size() == 4 && ScpiParser::match_mnemonic(n[2], "TRACe") &&
                                 ScpiParser::match_mnemonic(n[3], "CONStellation")));
    }
    if (is_read_only_sys_hw_route_cal(n) || is_read_only_vsa_vsg(n)) return true;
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

[[nodiscard]] std::string join_standard_prefixes(const StandardRegistry& reg) {
    const auto prefixes = reg.list_prefixes();
    std::ostringstream oss;
    for (std::size_t i = 0; i < prefixes.size(); ++i) {
        if (i > 0) oss << ',';
        oss << prefixes[i];
    }
    return oss.str();
}

[[nodiscard]] std::string format_logger_status(const AsyncLogger& logger) {
    const auto st = logger.stats();
    return "enabled=" + std::string(st.enabled ? "1" : "0") +
           ",level=" + AsyncLogger::level_to_string(st.level) + ",dir=" + st.directory +
           ",file=" + st.active_file + ",written=" + std::to_string(st.written_count) +
           ",dropped=" + std::to_string(st.dropped_count) +
           ",rotations=" + std::to_string(st.rotation_count);
}

} // namespace

bool ScpiRouter::is_read_only_line(std::string_view line) const {
    const auto cmds = ScpiParser::resolve_compound_commands(ScpiParser::parse_line(line));
    for (const auto& resolved : cmds) {
        if (resolved.syntax_error || !is_strict_read_only_single(resolved, engine_)) return false;
    }
    return true;
}

void ScpiRouter::reset_all_contexts_global() {
    std::vector<std::shared_ptr<InstContext>> all_ctxs;
    {
        std::lock_guard<std::mutex> lock(contexts_mu_);
        all_ctxs.reserve(contexts_.size());
        for (const auto& [_, c] : contexts_) all_ctxs.push_back(c);
    }
    for (auto& c : all_ctxs) {
        std::lock_guard<std::mutex> st_lock(c->state_mu);
        ++c->tx_stop_seq;
        c->vsg_cfg.playing = false;
        c->cal_vsg_cw_active = false;
        c->cal_vsg_cw_tone_offset_hz = 0.0;
        c->cal_vsg_cw_gain_override_db.reset();
        c->active_tx_channels.clear();
        c->active_tx_standard.clear();
        c->active_tx_params.clear();
        if (c->is_global) {
            c->cal_vsa_loss_override_db.reset();
            c->cal_vsg_loss_override_db.reset();
            c->last_spectrum.reset();
            c->standard_params.clear();
        }
    }
    engine_.reset();
}

void ScpiRouter::reset_isolated_context(InstContext& ctx) {
    std::vector<std::size_t> chs_to_stop;
    {
        std::lock_guard<std::mutex> lock(ctx.state_mu);
        ++ctx.tx_stop_seq;
        auto add_unique = [&](const std::vector<std::size_t>& src) {
            for (std::size_t ch : src) {
                if (std::find(chs_to_stop.begin(), chs_to_stop.end(), ch) == chs_to_stop.end()) {
                    chs_to_stop.push_back(ch);
                }
            }
        };
        add_unique(ctx.physical_channels);
        add_unique(ctx.vsg_cfg.channels);
        add_unique(ctx.active_tx_channels);

        ctx.vsa_cfg = VsaConfig{};
        ctx.vsa_explicitly_modified = false;
        ctx.vsg_cfg = VsgConfig{};
        ctx.vsg_cfg.channels_explicit = !ctx.physical_channels.empty();
        ctx.active_tx_channels.clear();
        ctx.active_tx_standard.clear();
        ctx.active_tx_params.clear();
        ctx.cal_vsa_loss_override_db.reset();
        ctx.cal_vsg_loss_override_db.reset();
        ctx.cal_vsg_cw_gain_override_db.reset();
        ctx.cal_vsg_cw_tone_offset_hz = 0.0;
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
    if (!chs_to_stop.empty()) {
        if (auto r = engine_.stop_tx_channels(chs_to_stop); !r) {
            push_error(ctx, -200, r.error().message);
        }
    }
}

bool ScpiRouter::handle_enable_register_cmd(InstContext& ctx,
                                            const ScpiCommand& cmd,
                                            bool is_ese,
                                            std::optional<std::string>& out) {
    if (cmd.is_query) {
        std::lock_guard<std::mutex> lock(ctx.err_mu);
        out = std::to_string(is_ese ? ctx.ese : ctx.sre);
        return true;
    }
    const char* name = is_ese ? "*ESE" : "*SRE";
    if (cmd.args.empty()) {
        push_error(ctx, -109, std::string(name) + " requires <mask 0..255>");
        return true;
    }
    if (cmd.args.size() > 1) {
        push_error(ctx, -108, std::string("Too many arguments for ") + name);
        return true;
    }
    const auto mask = parse_int(cmd.args[0]);
    if (!mask) {
        push_error(ctx, -104, std::string("Invalid integer mask for ") + name);
    } else if (*mask < 0 || *mask > 255) {
        push_error(ctx, -222, std::string(name) + " mask must be in [0, 255]");
    } else {
        std::lock_guard<std::mutex> lock(ctx.err_mu);
        if (is_ese) {
            ctx.ese = static_cast<std::uint8_t>(*mask);
        } else {
            ctx.sre = static_cast<std::uint8_t>(*mask);
        }
    }
    return true;
}

bool ScpiRouter::handle_ieee488_common(InstContext& ctx,
                                       const ScpiCommand& cmd,
                                       std::optional<std::string>& out) {
    if (match_leaf(cmd, 0, "*IDN") && cmd.is_query) {
        const auto& caps = engine_.device().capabilities();
        out = "Astrolabe," + caps.model_name + "," + caps.serial + ",1.0.0";
        return true;
    }
    if (match_leaf(cmd, 0, "*CLS") && !cmd.is_query) {
        std::lock_guard<std::mutex> lock(ctx.err_mu);
        ctx.error_queue.clear();
        ctx.esr = 0;
        return true;
    }
    if (match_leaf(cmd, 0, "*RST") && !cmd.is_query) {
        if (ctx.is_global) {
            reset_all_contexts_global();
        } else {
            reset_isolated_context(ctx);
        }
        return true;
    }
    if (match_leaf(cmd, 0, "*OPC")) {
        if (cmd.is_query) {
            out = "1";
        } else {
            std::lock_guard<std::mutex> lock(ctx.err_mu);
            ctx.esr = static_cast<std::uint8_t>(ctx.esr | 0x01u);
        }
        return true;
    }
    if (match_leaf(cmd, 0, "*WAI") && !cmd.is_query) return true;
    if (match_leaf(cmd, 0, "*TST") && cmd.is_query) {
        out = "0";
        return true;
    }
    if (match_leaf(cmd, 0, "*STB") && cmd.is_query) {
        out = std::to_string(compute_status_byte(ctx));
        return true;
    }
    if (match_leaf(cmd, 0, "*ESR") && cmd.is_query) {
        std::lock_guard<std::mutex> lock(ctx.err_mu);
        out = std::to_string(ctx.esr);
        ctx.esr = 0;
        return true;
    }
    if (match_leaf(cmd, 0, "*ESE")) return handle_enable_register_cmd(ctx, cmd, true, out);
    if (match_leaf(cmd, 0, "*SRE")) return handle_enable_register_cmd(ctx, cmd, false, out);
    return false;
}

bool ScpiRouter::handle_system_log(InstContext& ctx,
                                   const ScpiCommand& cmd,
                                   std::optional<std::string>& out) {
    auto& logger = AsyncLogger::global();
    if (match_leaf(cmd, 2, "STATe")) {
        if (cmd.is_query) {
            out = logger.is_enabled() ? "1" : "0";
            return true;
        }
        if (cmd.args.empty()) {
            push_error(ctx, -109, "SYST:LOG:STAT requires ON|OFF|1|0");
        } else if (const auto on = detail::parse_scpi_bool(cmd.args[0]); !on) {
            push_error(ctx, -108, "Invalid boolean for SYST:LOG:STAT: " + cmd.args[0]);
        } else if (auto r = logger.set_enabled(*on); !r) {
            push_error(ctx, -200, r.error().message);
        }
        return true;
    }
    if (match_leaf(cmd, 2, "LEVel")) {
        if (cmd.is_query) {
            out = AsyncLogger::level_to_string(logger.level());
            return true;
        }
        if (cmd.args.empty()) {
            push_error(ctx, -109, "SYST:LOG:LEV requires DEBUG|INFO|WARN|ERROR");
        } else if (auto lvl = AsyncLogger::parse_level(cmd.args[0])) {
            logger.set_level(*lvl);
        } else {
            push_error(ctx, -222, lvl.error().message);
        }
        return true;
    }
    if (match_leaf(cmd, 2, "DIRectory")) {
        if (cmd.is_query) {
            out = logger.stats().directory;
        } else if (cmd.args.empty()) {
            push_error(ctx, -109, "SYST:LOG:DIR requires <path>");
        } else if (auto r = logger.set_directory(cmd.args[0]); !r) {
            push_error(ctx, -200, r.error().message);
        }
        return true;
    }
    if (match_leaf(cmd, 2, "ROTate") && !cmd.is_query) {
        logger.force_rotate();
        return true;
    }
    if (match_leaf(cmd, 2, "STATus") && cmd.is_query) {
        out = format_logger_status(logger);
        return true;
    }
    return false;
}

bool ScpiRouter::handle_hw_queries(const ScpiCommand& cmd, std::optional<std::string>& out) {
    if (match_leaf(cmd, 1, "CAPabilities") && cmd.is_query) {
        const auto& c = engine_.device().capabilities();
        std::ostringstream oss;
        oss << "backend=" << c.backend_type << ",model=" << c.model_name << ",serial=" << c.serial
            << ",rx_ch=" << c.num_rx_channels << ",tx_ch=" << c.num_tx_channels
            << ",min_hz=" << fmt_double(c.min_freq_hz, 0)
            << ",max_hz=" << fmt_double(c.max_freq_hz, 0)
            << ",max_bw_hz=" << fmt_double(c.max_instantaneous_bw_hz, 0)
            << ",flat_bw_hz=" << fmt_double(c.usable_flat_bw_hz, 0)
            << ",rx_gain_db=" << fmt_double(c.rx_min_gain_db, 2) << ".."
            << fmt_double(c.rx_max_gain_db, 2) << ",tx_gain_db=" << fmt_double(c.tx_min_gain_db, 2)
            << ".." << fmt_double(c.tx_max_gain_db, 2) << ",simd=" << engine_.dsp_simd_arch_name()
            << ",fft=" << engine_.dsp_fft_backend_name();
        out = oss.str();
        return true;
    }
    if ((match_leaf(cmd, 1, "STANdards") || match_leaf(cmd, 1, "LIST")) && cmd.is_query) {
        out = join_standard_prefixes(engine_.standards());
        return true;
    }
    return false;
}

bool ScpiRouter::handle_system_and_hw(InstContext& ctx,
                                      const ScpiCommand& cmd,
                                      std::optional<std::string>& out) {
    if (handle_ieee488_common(ctx, cmd, out)) return true;
    if (match(cmd, 0, "SYSTem")) {
        if (match_leaf(cmd, 1, "ERRor") && cmd.is_query) {
            out = pop_error(ctx);
            return true;
        }
        if (match_leaf(cmd, 1, "INSTance") && cmd.is_query) {
            out = format_inst_summary(ctx);
            return true;
        }
        if (match(cmd, 1, "STD") && match_leaf(cmd, 2, "LIST") && cmd.is_query) {
            out = join_standard_prefixes(engine_.standards());
            return true;
        }
        if (match(cmd, 1, "LOG")) return handle_system_log(ctx, cmd, out);
        return false;
    }
    if (match(cmd, 0, "HW")) return handle_hw_queries(cmd, out);
    return false;
}

} // namespace astrolabe::scpi
