#include "scpi_internal.hpp"
#include "scpi_router_context.hpp"

#include <astrolabe/core/async_logger.hpp>
#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace astrolabe::scpi {

using detail::fmt_double;
using detail::match;
using detail::match_leaf;

namespace {

[[nodiscard]] bool match_any(std::string_view tok,
                             std::span<const std::string_view> patterns) noexcept {
    for (const auto pat : patterns) {
        if (ScpiParser::match_mnemonic(tok, pat)) return true;
    }
    return false;
}

[[nodiscard]] bool is_read_only_sys_hw_route_cal(const std::vector<std::string>& n) {
    if (ScpiParser::match_mnemonic(n[0], "HW")) {
        constexpr std::array<std::string_view, 3> kHwLeaves{{"CAPabilities", "STANdards", "LIST"}};
        return n.size() == 2 && match_any(n[1], kHwLeaves);
    }
    if (ScpiParser::match_mnemonic(n[0], "SYSTem")) {
        if (n.size() == 2) {
            return ScpiParser::match_mnemonic(n[1], "INSTance") ||
                   ScpiParser::match_mnemonic(n[1], "LOG");
        }
        if (n.size() == 3 && ScpiParser::match_mnemonic(n[1], "STD") &&
            ScpiParser::match_mnemonic(n[2], "LIST")) {
            return true;
        }
        constexpr std::array<std::string_view, 4> kLogLeaves{
            {"STATe", "LEVel", "DIRectory", "STATus"}};
        return n.size() == 3 && ScpiParser::match_mnemonic(n[1], "LOG") &&
               match_any(n[2], kLogLeaves);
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
               detail::normalize_fixture_port_token(n[1], 1).has_value() &&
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
        constexpr std::array<std::string_view, 11> kVsa2{
            {"FREQuency", "SRATe", "BANDwidth", "BW", "REFLevel", "GAIN", "TIME", "COUNt",
             "CHANnels", "LOSS", "TRIGger"}};
        if (n.size() == 2) return match_any(n[1], kVsa2);
        return n.size() == 3 &&
               ((ScpiParser::match_mnemonic(n[1], "FREQuency") &&
                 ScpiParser::match_mnemonic(n[2], "CENTer")) ||
                (ScpiParser::match_mnemonic(n[1], "CAPTure") &&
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
        constexpr std::array<std::string_view, 6> kVsg2{
            {"FREQuency", "POWer", "GAIN", "CHANnels", "LOSS", "PLAY"}};
        if (n.size() == 2) return match_any(n[1], kVsg2);
        return n.size() == 3 &&
               ((ScpiParser::match_mnemonic(n[1], "FREQuency") &&
                 ScpiParser::match_mnemonic(n[2], "CENTer")) ||
                (ScpiParser::match_mnemonic(n[1], "POWer") &&
                 ScpiParser::match_mnemonic(n[2], "LEVel")) ||
                ((ScpiParser::match_mnemonic(n[1], "LOSS") ||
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
        constexpr std::array<std::string_view, 6> kCommonQueries{
            {"*IDN", "*OPC", "*STB", "*ESE", "*SRE", "*TST"}};
        return cmd.args.empty() && match_any(n[0], kCommonQueries);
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
        constexpr std::array<std::string_view, 3> kStdLeaves{{"MODE", "STANdard", "CONFig"}};
        if (n.size() == 2 && match_any(n[1], kStdLeaves)) return true;
        const std::span<const std::string> subnodes(n.data() + 1, n.size() - 1);
        return matches_scpi_param_rule(mod->scpi_param_rules(), subnodes);
    }
    return false;
}

[[nodiscard]] std::string join_standard_prefixes(const StandardRegistry& reg) {
    const auto prefixes = reg.list_prefixes();
    std::string out;
    for (std::size_t i = 0; i < prefixes.size(); ++i) {
        if (i > 0) out.push_back(',');
        out.append(prefixes[i]);
    }
    return out;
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

bool ScpiRouter::is_compound_error_safe_query(const ScpiCommand& cmd) const {
    if (!cmd.is_query) return false;
    if (cmd.syntax_error || cmd.header_nodes.empty()) return true;
    return !detail::is_mutating_scpi_query(cmd, engine_.standards().find_by_prefix(cmd.header_nodes[0]) != nullptr);
}

bool ScpiRouter::is_read_only_line(std::string_view line) const {
    const auto cmds = ScpiParser::resolve_compound_commands(ScpiParser::parse_line(line));
    for (const auto& resolved : cmds) {
        if (resolved.syntax_error || !is_strict_read_only_single(resolved, engine_)) return false;
    }
    return true;
}

void ScpiRouter::reset_all_contexts_global() {
    ScopedTxStopFence fence(*this);
    std::vector<std::shared_ptr<InstContext>> all_ctxs;
    {
        std::lock_guard<std::mutex> lock(contexts_mu_);
        all_ctxs.reserve(contexts_.size());
        for (const auto& [_, c] : contexts_) all_ctxs.push_back(c);
    }
    std::vector<std::pair<std::string, std::vector<std::size_t>>> rebind_list;
    for (auto& c : all_ctxs) {
        std::lock_guard<std::mutex> st_lock(c->state_mu);
        c->tx_abort_epoch.fetch_add(1, std::memory_order_release);
        c->tx_last_stop_gen_seq = ++c->tx_generation_seq;
        c->tx_stale_overwrite_seq = 0;
        c->tx_stale_hw_channel_seqs.clear();
        reset_tx_override_watermarks_locked(*c);
        c->fixture_id.clear();
        c->vsa_cfg = VsaConfig{};
        c->vsa_explicitly_modified = false;
        c->vsg_cfg = VsgConfig{};
        c->vsg_cfg.channels_explicit = !c->physical_channels.empty();
        if (!c->is_global && !c->physical_channels.empty()) {
            c->vsa_cfg.channels = c->physical_channels;
            c->vsg_cfg.channels = c->physical_channels;
            rebind_list.emplace_back(c->inst_id, c->physical_channels);
        }
        reset_ctx_tx_fields_locked(*c);
        c->cal_vsa_loss_override_db.reset();
        c->cal_vsg_loss_override_db.reset();
        c->loaded_waveform.reset();
        c->last_results.clear();
        c->last_spectrum.reset();
        c->standard_params.clear();
    }
    engine_.reset();
    for (const auto& [id, chs] : rebind_list) (void)engine_.bind_station(id, chs);
}

void ScpiRouter::reset_isolated_context(InstContext& ctx) {
    Result<void> stop_res;
    {
        ScopedTxStopFence fence(*this);
        std::vector<std::size_t> chs_to_stop;
        {
            std::lock_guard<std::mutex> lock(ctx.state_mu);
            ctx.tx_abort_epoch.fetch_add(1, std::memory_order_release);
            ctx.tx_last_stop_gen_seq = ++ctx.tx_generation_seq;
            ctx.tx_stale_overwrite_seq = 0;
            reset_tx_override_watermarks_locked(ctx);
            append_unique_channels(chs_to_stop, ctx.physical_channels);
            append_unique_channels(chs_to_stop, ctx.vsg_cfg.channels);
            append_unique_channels(chs_to_stop, ctx.active_tx_channels);
            append_unique_channels_from_seqs(chs_to_stop, ctx.tx_stale_hw_channel_seqs);
            for (const auto& [_, chs] : ctx.tx_inflight_launches) append_unique_channels(chs_to_stop, chs);
            ctx.tx_stale_hw_channel_seqs.clear();
            ctx.fixture_id.clear();
            ctx.vsa_cfg = VsaConfig{};
            ctx.vsa_explicitly_modified = false;
            ctx.vsg_cfg = VsgConfig{};
            ctx.vsg_cfg.channels_explicit = !ctx.physical_channels.empty();
            reset_ctx_tx_fields_locked(ctx);
            ctx.cal_vsa_loss_override_db.reset();
            ctx.cal_vsg_loss_override_db.reset();
            if (!ctx.physical_channels.empty()) {
                ctx.vsa_cfg.channels = ctx.physical_channels;
                ctx.vsg_cfg.channels = ctx.physical_channels;
            }
            ctx.loaded_waveform.reset();
            ctx.last_results.clear();
            ctx.last_spectrum.reset();
            ctx.standard_params.clear();
        }
        if (!chs_to_stop.empty()) {
            stop_res = engine_.stop_tx_channels(chs_to_stop);
            prune_other_contexts_tx_channels(&ctx, chs_to_stop);
        }
    }
    if (!stop_res) push_error(ctx, -200, stop_res.error().message);
}

bool ScpiRouter::handle_enable_register_cmd(InstContext& ctx,
                                            const ScpiCommand& cmd,
                                            bool is_ese,
                                            std::optional<std::string>& out) {
    const char* name = is_ese ? "*ESE" : "*SRE";
    if (cmd.is_query) {
        if (!cmd.args.empty()) {
            push_error(ctx, -108, std::string("Parameter not allowed for ") + name + "?");
            out = "ERROR";
            return true;
        }
        std::lock_guard<std::mutex> lock(ctx.err_mu);
        out = std::to_string(is_ese ? ctx.ese : ctx.sre);
        return true;
    }
    if (cmd.args.empty()) {
        push_error(ctx, -109, std::string(name) + " requires <mask 0..255>");
        return true;
    }
    if (cmd.args.size() > 1) {
        push_error(ctx, -108, std::string("Too many arguments for ") + name);
        return true;
    }
    const auto mask = detail::parse_scpi_int(cmd.args[0]);
    if (!mask) {
        push_error(ctx, mask.scpi_error,
                   mask.scpi_error == -131 ? mask.error_msg
                                           : std::string("Invalid integer mask for ") + name);
    } else if (*mask < 0 || *mask > 255) {
        push_error(ctx, -222, std::string(name) + " mask must be in [0, 255]");
    } else {
        std::optional<std::uint8_t> srq_stb;
        {
            std::lock_guard<std::mutex> lock(ctx.err_mu);
            if (is_ese) {
                ctx.ese = static_cast<std::uint8_t>(*mask);
            } else {
                // IEEE 488.2 §11.3.2: bit 6 (0x40, MSS/RQS) of *SRE is unused and masked to 0.
                ctx.sre = static_cast<std::uint8_t>(*mask & 0xBFu);
            }
            srq_stb = update_rqs_locked(ctx, /*force_new_event=*/false);
        }
        if (srq_stb) notify_srq(ctx.inst_id, *srq_stb);
    }
    return true;
}

bool ScpiRouter::handle_ieee488_common(InstContext& ctx,
                                       const ScpiCommand& cmd,
                                       std::optional<std::string>& out) {
    if (cmd.header_nodes.size() != 1 || cmd.header_nodes[0].empty() ||
        cmd.header_nodes[0][0] != '*') {
        return false;
    }
    if (match_leaf(cmd, 0, "*ESE")) return handle_enable_register_cmd(ctx, cmd, true, out);
    if (match_leaf(cmd, 0, "*SRE")) return handle_enable_register_cmd(ctx, cmd, false, out);

    const bool is_idn = cmd.is_query && match_leaf(cmd, 0, "*IDN");
    const bool is_tst = cmd.is_query && match_leaf(cmd, 0, "*TST");
    const bool is_stb = cmd.is_query && match_leaf(cmd, 0, "*STB");
    const bool is_esr = cmd.is_query && match_leaf(cmd, 0, "*ESR");
    const bool is_cls = !cmd.is_query && match_leaf(cmd, 0, "*CLS");
    const bool is_rst = !cmd.is_query && match_leaf(cmd, 0, "*RST");
    const bool is_wai = !cmd.is_query && match_leaf(cmd, 0, "*WAI");
    const bool is_opc = match_leaf(cmd, 0, "*OPC");
    if (!(is_idn || is_tst || is_stb || is_esr || is_cls || is_rst || is_wai || is_opc)) {
        return false;
    }
    if (!cmd.args.empty()) {
        push_error(ctx, -108, "Parameter not allowed for " + cmd.header_nodes[0]);
        if (cmd.is_query) out = "ERROR";
        return true;
    }
    if (is_idn) {
        const auto& c = engine_.device().capabilities();
        out = "Astrolabe," + c.model_name + "," + c.serial + ",1.0.0";
    } else if (is_tst) {
        out = "0";
    } else if (is_stb) {
        out = std::to_string(compute_status_byte(ctx));
    } else if (is_esr) {
        std::lock_guard<std::mutex> lock(ctx.err_mu);
        out = std::to_string(ctx.esr);
        ctx.esr = 0;
        (void)update_rqs_locked(ctx, /*force_new_event=*/false);
    }
    if (is_cls) {
        {
            std::lock_guard<std::mutex> lock(ctx.err_mu);
            ctx.error_queue.clear();
            ctx.esr = 0;
            ctx.rqs_latched = false;
            ctx.prev_enabled_stb = 0;
        }
        notify_change("errors", ctx.inst_id);
    } else if (is_rst) {
        ctx.is_global ? reset_all_contexts_global() : reset_isolated_context(ctx);
    } else if (is_opc && cmd.is_query) {
        out = "1";
    } else if (is_opc) {
        std::optional<std::uint8_t> srq_stb;
        {
            std::lock_guard<std::mutex> lock(ctx.err_mu);
            ctx.esr = static_cast<std::uint8_t>(ctx.esr | 0x01u);
            srq_stb = update_rqs_locked(ctx, /*force_new_event=*/true);
        }
        if (srq_stb) notify_srq(ctx.inst_id, *srq_stb);
    }
    return true;
}

bool ScpiRouter::handle_system_log(InstContext& ctx,
                                   const ScpiCommand& cmd,
                                   std::optional<std::string>& out) {
    auto& logger = AsyncLogger::global();
    if (match_leaf(cmd, 1, "LOG") || match_leaf(cmd, 2, "STATe")) {
        if (reject_extra_args(ctx, cmd, cmd.is_query ? 0u : 1u, &out)) return true;
        if (cmd.is_query) {
            out = logger.is_enabled() ? "1" : "0";
            return true;
        }
        if (cmd.args.empty()) {
            push_error(ctx, -109, "SYST:LOG:STAT requires ON|OFF|1|0");
        } else if (const auto on = detail::parse_scpi_bool(cmd.args[0]); !on) {
            push_error(ctx, -224, "Invalid boolean for SYST:LOG:STAT: " + cmd.args[0]);
        } else if (auto r = logger.set_enabled(*on); !r) {
            push_error(ctx, -200, r.error().message);
        }
        return true;
    }
    if (match_leaf(cmd, 2, "LEVel")) {
        if (reject_extra_args(ctx, cmd, cmd.is_query ? 0u : 1u, &out)) return true;
        if (cmd.is_query) {
            out = AsyncLogger::level_to_string(logger.level());
            return true;
        }
        if (cmd.args.empty()) {
            push_error(ctx, -109, "SYST:LOG:LEV requires DEBUG|INFO|WARN|ERROR");
        } else if (auto lvl = AsyncLogger::parse_level(cmd.args[0])) {
            logger.set_level(*lvl);
        } else {
            push_error(ctx, -224, lvl.error().message);
        }
        return true;
    }
    if (match_leaf(cmd, 2, "DIRectory")) {
        if (reject_extra_args(ctx, cmd, cmd.is_query ? 0u : 1u, &out)) return true;
        if (cmd.is_query) {
            out = logger.stats().directory;
        } else if (cmd.args.empty()) {
            push_error(ctx, -109, "SYST:LOG:DIR requires <path>");
        } else if (detail::contains_ascii_control(cmd.args[0])) {
            push_error(ctx, -104, "SYST:LOG:DIR path cannot contain control characters");
        } else if (auto r = logger.set_directory(cmd.args[0]); !r) {
            push_error(ctx, -200, r.error().message);
        }
        return true;
    }
    if (match_leaf(cmd, 2, "ROTate") && !cmd.is_query) {
        if (!reject_extra_args(ctx, cmd, 0u)) logger.force_rotate();
        return true;
    }
    if (match_leaf(cmd, 2, "STATus") && cmd.is_query) {
        if (!reject_extra_args(ctx, cmd, 0u, &out)) out = format_logger_status(logger);
        return true;
    }
    return false;
}

bool ScpiRouter::handle_hw_queries(InstContext& ctx,
                                   const ScpiCommand& cmd,
                                   std::optional<std::string>& out) {
    if (match_leaf(cmd, 1, "CAPabilities") && cmd.is_query) {
        if (reject_extra_args(ctx, cmd, 0u, &out)) return true;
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
        if (!reject_extra_args(ctx, cmd, 0u, &out)) out = join_standard_prefixes(engine_.standards());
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
            if (!reject_extra_args(ctx, cmd, 0u, &out)) out = pop_error(ctx);
            return true;
        }
        if (match_leaf(cmd, 1, "INSTance") && cmd.is_query) {
            if (!reject_extra_args(ctx, cmd, 0u, &out)) out = format_inst_summary(ctx);
            return true;
        }
        if (match(cmd, 1, "STD") && match_leaf(cmd, 2, "LIST") && cmd.is_query) {
            if (!reject_extra_args(ctx, cmd, 0u, &out)) out = join_standard_prefixes(engine_.standards());
            return true;
        }
        if (match(cmd, 1, "LOG")) return handle_system_log(ctx, cmd, out);
        return false;
    }
    if (match(cmd, 0, "HW")) return handle_hw_queries(ctx, cmd, out);
    return false;
}

} // namespace astrolabe::scpi
