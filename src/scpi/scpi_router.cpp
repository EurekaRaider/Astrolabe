#include <astrolabe/core/async_logger.hpp>
#include <astrolabe/dsp/simd_ops.hpp>
#include <astrolabe/scpi/scpi_router.hpp>

#include <algorithm>
#include <cctype>
#include <iomanip>
#include <sstream>

namespace astrolabe::scpi {

namespace {

std::string fmt_double(double v, int prec = 6) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << v;
    return oss.str();
}

bool match(const ScpiCommand& cmd, std::size_t idx, std::string_view pat) {
    return idx < cmd.header_nodes.size() && ScpiParser::match_mnemonic(cmd.header_nodes[idx], pat);
}

std::string to_upper(std::string s) {
    for (char& c : s) {
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    }
    return s;
}

} // namespace

ScpiRouter::ScpiRouter(HostEngine& engine) : engine_(engine) {}

void ScpiRouter::push_error(int scpi_code, const std::string& msg) {
    AsyncLogger::global().log(LogLevel::Warn, "SCPI_ERR",
                              std::to_string(scpi_code) + ": " + msg);
    std::lock_guard<std::mutex> lock(err_mu_);
    if (error_queue_.size() < 64) {
        error_queue_.push_back(std::to_string(scpi_code) + ",\"" + msg + "\"");
    }
}

std::string ScpiRouter::pop_error() {
    std::lock_guard<std::mutex> lock(err_mu_);
    if (error_queue_.empty()) {
        return "0,\"No error\"";
    }
    std::string front = std::move(error_queue_.front());
    error_queue_.pop_front();
    return front;
}

std::optional<std::string> ScpiRouter::execute_line(std::string_view line) {
    AsyncLogger::global().log(LogLevel::Info, "SCPI_RX", line);
    const auto cmds = ScpiParser::parse_line(line);
    if (cmds.empty()) {
        return std::nullopt;
    }

    std::vector<std::string> responses;
    for (const auto& cmd : cmds) {
        try {
            if (auto resp = execute_single(cmd)) {
                responses.push_back(std::move(*resp));
            }
        } catch (const std::exception& ex) {
            push_error(-200, std::string("Execution error: ") + ex.what());
        }
    }

    if (responses.empty()) {
        return std::nullopt;
    }
    std::ostringstream oss;
    for (std::size_t i = 0; i < responses.size(); ++i) {
        if (i > 0) oss << ';';
        oss << responses[i];
    }
    return oss.str();
}

std::optional<std::string> ScpiRouter::execute_single(const ScpiCommand& cmd) {
    // ---- IEEE 488.2 common commands ----
    if (match(cmd, 0, "*IDN") && cmd.is_query) {
        const auto& caps = engine_.device().capabilities();
        return "Astrolabe," + caps.model_name + "," + caps.serial + ",1.0.0";
    }
    if (match(cmd, 0, "*RST")) {
        engine_.reset();
        return std::nullopt;
    }
    if (match(cmd, 0, "*OPC") && cmd.is_query) {
        return "1";
    }
    if (match(cmd, 0, "SYSTem")) {
        if (match(cmd, 1, "ERRor") && cmd.is_query) {
            return pop_error();
        }
        if (match(cmd, 1, "LOG")) {
            auto& logger = AsyncLogger::global();
            if (match(cmd, 2, "STATe")) {
                if (cmd.is_query) {
                    return logger.is_enabled() ? "1" : "0";
                }
                if (cmd.args.empty()) {
                    push_error(-109, "SYST:LOG:STAT requires ON|OFF|1|0");
                    return std::nullopt;
                }
                const std::string v = to_upper(cmd.args[0]);
                const bool on = (v == "ON" || v == "1" || v == "TRUE");
                if (auto r = logger.set_enabled(on); !r) {
                    push_error(-200, r.error().message);
                }
                return std::nullopt;
            }
            if (match(cmd, 2, "LEVel")) {
                if (cmd.is_query) {
                    return AsyncLogger::level_to_string(logger.level());
                }
                if (cmd.args.empty()) {
                    push_error(-109, "SYST:LOG:LEV requires DEBUG|INFO|WARN|ERROR");
                    return std::nullopt;
                }
                auto lvl = AsyncLogger::parse_level(cmd.args[0]);
                if (!lvl) {
                    push_error(-222, lvl.error().message);
                } else {
                    logger.set_level(*lvl);
                }
                return std::nullopt;
            }
            if (match(cmd, 2, "DIRectory")) {
                if (cmd.is_query) {
                    return logger.stats().directory;
                }
                if (cmd.args.empty()) {
                    push_error(-109, "SYST:LOG:DIR requires <path>");
                    return std::nullopt;
                }
                if (auto r = logger.set_directory(cmd.args[0]); !r) {
                    push_error(-200, r.error().message);
                }
                return std::nullopt;
            }
            if (match(cmd, 2, "ROTate")) {
                logger.force_rotate();
                return std::nullopt;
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
                return oss.str();
            }
        }
    }

    // ---- Hardware introspection ----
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
                << ",simd=" << dsp::simd_backend_name();
            return oss.str();
        }
        if (match(cmd, 1, "STANdards") && cmd.is_query) {
            const auto prefixes = engine_.standards().list_prefixes();
            std::ostringstream oss;
            for (std::size_t i = 0; i < prefixes.size(); ++i) {
                if (i > 0) oss << ',';
                oss << prefixes[i];
            }
            return oss.str();
        }
    }

    // ---- Routing: External Fixture Path Loss & Multi-DUT Virtual Stations ----
    if (match(cmd, 0, "ROUTe")) {
        if (match(cmd, 2, "LOSS")) {
            const std::string port_id = cmd.header_nodes[1];
            if (match(cmd, 3, "ADD")) {
                if (cmd.args.size() < 2) {
                    push_error(-109, "ROUT:PORT:LOSS:ADD requires <freq_hz>,<loss_db>");
                    return std::nullopt;
                }
                FixturePathLossPoint pt;
                pt.port_id = port_id;
                pt.freq_hz = std::stod(cmd.args[0]);
                pt.loss_db = std::stod(cmd.args[1]);
                if (auto r = engine_.upsert_fixture_loss(pt); !r) {
                    push_error(-200, r.error().message);
                }
                return std::nullopt;
            }
            if (match(cmd, 3, "CLEar")) {
                if (auto r = engine_.clear_fixture_losses(port_id, ""); !r) {
                    push_error(-200, r.error().message);
                }
                return std::nullopt;
            }
        }
        // Multi-DUT station binding: ROUT:INST1:BIND 0 | ROUT:INST1:CONF GPRF,5.18e9 | ROUT:INST:PAR:RUN?
        if (cmd.header_nodes.size() >= 2 &&
            cmd.header_nodes[1].rfind("INST", 0) == 0) {
            if (match(cmd, 2, "BIND")) {
                if (cmd.args.empty()) {
                    push_error(-109, "ROUT:INST:BIND requires <ch0>[,<ch1>,...]");
                    return std::nullopt;
                }
                std::vector<std::size_t> chs;
                for (const auto& a : cmd.args) chs.push_back(std::stoull(a));
                if (auto r = engine_.bind_station(cmd.header_nodes[1], chs); !r) {
                    push_error(-222, r.error().message);
                }
                return std::nullopt;
            }
            if (match(cmd, 2, "CONFig")) {
                if (cmd.args.size() < 2) {
                    push_error(-109, "ROUT:INST:CONF requires <STD>,<freq_hz>");
                    return std::nullopt;
                }
                if (auto r = engine_.configure_station(cmd.header_nodes[1], cmd.args[0],
                                                       std::stod(cmd.args[1]));
                    !r) {
                    push_error(-200, r.error().message);
                }
                return std::nullopt;
            }
            if (match(cmd, 2, "LIST") && cmd.is_query) {
                const auto sts = engine_.list_stations();
                std::ostringstream oss;
                for (std::size_t i = 0; i < sts.size(); ++i) {
                    if (i > 0) oss << ';';
                    oss << sts[i].name << ":" << sts[i].standard_prefix << "@"
                        << fmt_double(sts[i].center_freq_hz, 0);
                }
                return oss.str();
            }
            if (match(cmd, 2, "PARallel") && match(cmd, 3, "RUN")) {
                auto rep = engine_.run_parallel_stations();
                if (!rep) {
                    push_error(-200, rep.error().message);
                    return cmd.is_query ? std::optional<std::string>{"ERROR"} : std::nullopt;
                }
                if (cmd.is_query) {
                    return std::string(rep->executed_in_parallel ? "1" : "0") + "," +
                           std::to_string(rep->station_results.size()) + "," +
                           rep->arbitration_note;
                }
                return std::nullopt;
            }
        }
    }

    // ---- Calibration & Zero-Restart Atomic Hot-Reload ----
    if (match(cmd, 0, "CALibration")) {
        if (match(cmd, 1, "STATus") && cmd.is_query) {
            return engine_.device().active_calibration_summary();
        }
        if (match(cmd, 1, "CLEar")) {
            if (auto r = engine_.clear_staged_calibration(); !r) {
                push_error(-200, r.error().message);
            }
            return std::nullopt;
        }
        if (match(cmd, 1, "RX") && (match(cmd, 2, "POINt") || match(cmd, 2, "OFFSet"))) {
            if (cmd.args.size() < 3) {
                push_error(-109, "CAL:RX:POIN requires <freq_hz>,<gain_db>,<golden_or_offset_db>[,<measured_dbm>]");
                return std::nullopt;
            }
            CalibrationPoint pt;
            pt.type = CalEntryType::RxPower;
            pt.freq_hz = std::stod(cmd.args[0]);
            pt.gain_db = std::stod(cmd.args[1]);
            if (match(cmd, 2, "OFFSet")) {
                pt.reference_value = std::stod(cmd.args[2]);
                pt.measured_value = 0.0;
            } else {
                pt.reference_value = std::stod(cmd.args[2]);
                pt.measured_value = (cmd.args.size() >= 4) ? std::stod(cmd.args[3]) : 0.0;
            }
            if (auto r = engine_.record_calibration_point(pt); !r) {
                push_error(-200, r.error().message);
            }
            return std::nullopt;
        }
        if (match(cmd, 1, "TX") && match(cmd, 2, "POINt")) {
            if (cmd.args.size() < 4) {
                push_error(-109, "CAL:TX:POIN requires <freq_hz>,<gain_db>,<target_dbm>,<measured_dbm>");
                return std::nullopt;
            }
            CalibrationPoint pt;
            pt.type = CalEntryType::TxPower;
            pt.freq_hz = std::stod(cmd.args[0]);
            pt.gain_db = std::stod(cmd.args[1]);
            pt.reference_value = std::stod(cmd.args[2]);
            pt.measured_value = std::stod(cmd.args[3]);
            if (auto r = engine_.record_calibration_point(pt); !r) {
                push_error(-200, r.error().message);
            }
            return std::nullopt;
        }
        if (match(cmd, 1, "FREQ") && match(cmd, 2, "PPM")) {
            if (cmd.args.empty()) {
                push_error(-109, "CAL:FREQ:PPM requires <ppm>");
                return std::nullopt;
            }
            CalibrationPoint pt;
            pt.type = CalEntryType::FreqPpm;
            pt.reference_value = std::stod(cmd.args[0]);
            if (auto r = engine_.record_calibration_point(pt); !r) {
                push_error(-200, r.error().message);
            }
            return std::nullopt;
        }
        if (match(cmd, 1, "IQDC")) {
            if (cmd.args.size() < 4) {
                push_error(-109, "CAL:IQDC requires <dc_i>,<dc_q>,<phase_rad>,<gain_imbal>");
                return std::nullopt;
            }
            CalibrationPoint pt;
            pt.type = CalEntryType::RxIqDc;
            pt.reference_value = std::stod(cmd.args[0]);
            pt.measured_value = std::stod(cmd.args[1]);
            pt.extra_a = std::stod(cmd.args[2]);
            pt.extra_b = std::stod(cmd.args[3]);
            if (auto r = engine_.record_calibration_point(pt); !r) {
                push_error(-200, r.error().message);
            }
            return std::nullopt;
        }
        if (match(cmd, 1, "COMMit")) {
            auto r = engine_.commit_calibration();
            if (!r) {
                push_error(-200, r.error().message);
                return cmd.is_query ? std::optional<std::string>{"0"} : std::nullopt;
            }
            return cmd.is_query ? std::optional<std::string>{std::to_string(*r)} : std::nullopt;
        }
        if (match(cmd, 1, "ACTivate")) {
            if (cmd.args.empty()) {
                push_error(-109, "CAL:ACT requires <version>");
                return std::nullopt;
            }
            auto r = engine_.activate_calibration_version(std::stoull(cmd.args[0]));
            if (!r) {
                push_error(-200, r.error().message);
            }
            return std::nullopt;
        }
    }

    // ---- VSA configuration & segmented spectrum capture ----
    if (match(cmd, 0, "VSA")) {
        auto cfg = engine_.vsa_config();
        if (match(cmd, 1, "FREQuency")) {
            if (cmd.is_query) return fmt_double(cfg.center_freq_hz, 2);
            if (cmd.args.empty()) { push_error(-109, "Missing frequency"); return std::nullopt; }
            cfg.center_freq_hz = std::stod(cmd.args[0]);
            engine_.set_vsa_config(cfg);
            return std::nullopt;
        }
        if (match(cmd, 1, "SRATe")) {
            if (cmd.is_query) return fmt_double(cfg.sample_rate_hz, 2);
            if (cmd.args.empty()) { push_error(-109, "Missing sample rate"); return std::nullopt; }
            cfg.sample_rate_hz = std::stod(cmd.args[0]);
            engine_.set_vsa_config(cfg);
            return std::nullopt;
        }
        if (match(cmd, 1, "BANDwidth") || match(cmd, 1, "BW")) {
            if (cmd.is_query) return fmt_double(cfg.bandwidth_hz, 2);
            if (cmd.args.empty()) { push_error(-109, "Missing bandwidth"); return std::nullopt; }
            cfg.bandwidth_hz = std::stod(cmd.args[0]);
            engine_.set_vsa_config(cfg);
            return std::nullopt;
        }
        if (match(cmd, 1, "REFLevel")) {
            if (cmd.is_query) return fmt_double(cfg.ref_level_dbm, 3);
            if (cmd.args.empty()) { push_error(-109, "Missing ref level"); return std::nullopt; }
            cfg.ref_level_dbm = std::stod(cmd.args[0]);
            engine_.set_vsa_config(cfg);
            return std::nullopt;
        }
        if (match(cmd, 1, "TIME") || (match(cmd, 1, "CAPTure") && match(cmd, 2, "TIME"))) {
            if (cmd.is_query) return fmt_double(cfg.capture_time_s, 6);
            if (cmd.args.empty()) { push_error(-109, "Missing capture time"); return std::nullopt; }
            cfg.capture_time_s = std::stod(cmd.args[0]);
            engine_.set_vsa_config(cfg);
            return std::nullopt;
        }
        if (match(cmd, 1, "COUNt") || (match(cmd, 1, "CAPTure") && match(cmd, 2, "COUNt"))) {
            if (cmd.is_query) return std::to_string(cfg.capture_count);
            if (cmd.args.empty()) { push_error(-109, "Missing capture count"); return std::nullopt; }
            cfg.capture_count = std::stoull(cmd.args[0]);
            engine_.set_vsa_config(cfg);
            return std::nullopt;
        }
        if (match(cmd, 1, "CHANnels")) {
            if (cmd.is_query) {
                std::ostringstream oss;
                for (std::size_t i = 0; i < cfg.channels.size(); ++i) {
                    if (i > 0) oss << ',';
                    oss << cfg.channels[i];
                }
                return oss.str();
            }
            if (cmd.args.empty()) { push_error(-109, "Missing channel list"); return std::nullopt; }
            cfg.channels.clear();
            for (const auto& a : cmd.args) cfg.channels.push_back(std::stoull(a));
            engine_.set_vsa_config(cfg);
            return std::nullopt;
        }
        if (match(cmd, 1, "MASK") && match(cmd, 2, "STITch")) {
            if (cmd.is_query) return cfg.stitch_mode == StitchMode::Auto ? "AUTO" : "OFF";
            if (cmd.args.empty()) { push_error(-109, "Missing stitch mode"); return std::nullopt; }
            const std::string mode = to_upper(cmd.args[0]);
            cfg.stitch_mode = (mode == "OFF" || mode == "0") ? StitchMode::Off : StitchMode::Auto;
            engine_.set_vsa_config(cfg);
            return std::nullopt;
        }
        if (match(cmd, 1, "SPECtrum") && match(cmd, 2, "STITch")) {
            const double span_hz =
                cmd.args.empty() ? cfg.bandwidth_hz : std::stod(cmd.args[0]);
            const double rbw_hz = (cmd.args.size() >= 2) ? std::stod(cmd.args[1]) : 100e3;
            auto spec_res = engine_.capture_stitched_spectrum(cfg.center_freq_hz, span_hz, rbw_hz);
            if (!spec_res) {
                push_error(-200, spec_res.error().message);
                return cmd.is_query ? std::optional<std::string>{"ERROR"} : std::nullopt;
            }
            const auto peak_it =
                std::max_element(spec_res->power_dbm.begin(), spec_res->power_dbm.end());
            const float peak_dbm =
                (peak_it != spec_res->power_dbm.end()) ? *peak_it : -200.0f;
            const std::size_t n_bins = spec_res->power_dbm.size();
            const std::size_t n_segs = spec_res->stitched_segments;
            last_spectrum_ = std::move(*spec_res);
            if (cmd.is_query) {
                return std::to_string(n_segs) + "," + std::to_string(n_bins) + "," +
                       fmt_double(peak_dbm, 3);
            }
            return std::nullopt;
        }
    }

    // ---- VSG configuration & waveform generation/loading/playback ----
    if (match(cmd, 0, "VSG")) {
        auto cfg = engine_.vsg_config();
        if (match(cmd, 1, "FREQuency")) {
            if (cmd.is_query) return fmt_double(cfg.center_freq_hz, 2);
            if (cmd.args.empty()) { push_error(-109, "Missing VSG freq"); return std::nullopt; }
            cfg.center_freq_hz = std::stod(cmd.args[0]);
            engine_.set_vsg_config(cfg);
            return std::nullopt;
        }
        if (match(cmd, 1, "POWer")) {
            if (cmd.is_query) return fmt_double(cfg.power_dbm, 3);
            if (cmd.args.empty()) { push_error(-109, "Missing VSG power"); return std::nullopt; }
            cfg.power_dbm = std::stod(cmd.args[0]);
            engine_.set_vsg_config(cfg);
            return std::nullopt;
        }
        if (match(cmd, 1, "WAVEform")) {
            if (match(cmd, 2, "GENerate")) {
                if (cmd.args.size() < 2) {
                    push_error(-109, "VSG:WAVE:GEN requires \"<path>\",<STD>[,\"<k=v;...>\"]");
                    return std::nullopt;
                }
                ParameterMap gen_params;
                if (cmd.args.size() >= 3) {
                    std::istringstream iss(cmd.args[2]);
                    std::string tok;
                    while (std::getline(iss, tok, ';')) {
                        const auto eq = tok.find('=');
                        if (eq != std::string::npos) {
                            gen_params[tok.substr(0, eq)] = tok.substr(eq + 1);
                        }
                    }
                }
                auto r = engine_.generate_waveform_file(cmd.args[0], cmd.args[1], gen_params);
                if (!r) {
                    push_error(-200, r.error().message);
                    return cmd.is_query ? std::optional<std::string>{"ERROR"} : std::nullopt;
                }
                return cmd.is_query ? std::optional<std::string>{*r} : std::nullopt;
            }
            if (match(cmd, 2, "LOAD")) {
                if (cmd.args.empty()) {
                    push_error(-109, "VSG:WAVE:LOAD requires \"<path>\"");
                    return std::nullopt;
                }
                if (auto r = engine_.load_waveform_file(cmd.args[0]); !r) {
                    push_error(-200, r.error().message);
                }
                return std::nullopt;
            }
        }
        if (match(cmd, 1, "PLAY")) {
            if (match(cmd, 2, "COUNt")) {
                if (cmd.is_query) return std::to_string(cfg.repeat_count);
                if (cmd.args.empty()) { push_error(-109, "Missing repeat count"); return std::nullopt; }
                cfg.repeat_count = std::stoull(cmd.args[0]);
                engine_.set_vsg_config(cfg);
                return std::nullopt;
            }
            if (match(cmd, 2, "STATe")) {
                if (cmd.is_query) return engine_.device().is_tx_active() ? "1" : "0";
                if (cmd.args.empty()) { push_error(-109, "Missing VSG state"); return std::nullopt; }
                const std::string st = to_upper(cmd.args[0]);
                if (st == "OFF" || st == "0") {
                    (void)engine_.stop_tx();
                } else {
                    if (cmd.args.size() >= 2) {
                        if (auto r = engine_.generate_and_play(cmd.args[1], {}); !r) {
                            push_error(-200, r.error().message);
                        }
                    } else if (engine_.loaded_waveform().has_value()) {
                        if (auto r = engine_.play_loaded_waveform(); !r) {
                            push_error(-200, r.error().message);
                        }
                    } else {
                        if (auto r = engine_.generate_and_play("GPRF", {}); !r) {
                            push_error(-200, r.error().message);
                        }
                    }
                }
                return std::nullopt;
            }
        }
    }

    // ---- Dynamic Standard Configuration & Initiation: <STD>:STANdard / <STD>:MODE / <STD>:INITiate ----
    if (cmd.header_nodes.size() >= 2 && engine_.standards().find_by_prefix(cmd.header_nodes[0])) {
        const std::string std_key = to_upper(cmd.header_nodes[0]);
        if (match(cmd, 1, "STANdard") || match(cmd, 1, "MODE")) {
            if (cmd.is_query) {
                auto it = standard_params_[std_key].find("mode");
                return (it != standard_params_[std_key].end()) ? it->second : "AUTO";
            }
            if (cmd.args.empty()) {
                push_error(-109, std_key + ":MODE requires a mode name");
                return std::nullopt;
            }
            standard_params_[std_key]["mode"] = cmd.args[0];
            return std::nullopt;
        }
        if (match(cmd, 1, "MASK") && match(cmd, 2, "STITch")) {
            ParameterMap params = standard_params_[std_key];
            const double bw_mhz = cmd.args.empty() ? 80.0 : std::stod(cmd.args[0]);
            const double span_hz =
                (cmd.args.size() >= 2) ? (std::stod(cmd.args[1]) * 1e6) : (bw_mhz * 1e6);
            const double rbw_hz = (cmd.args.size() >= 3) ? std::stod(cmd.args[2]) : 100e3;
            params["bw"] = std::to_string(static_cast<int>(bw_mhz));
            auto res = engine_.run_stitched_mask(std_key, span_hz, rbw_hz, params);
            if (!res) {
                push_error(-200, res.error().message);
                return cmd.is_query ? std::optional<std::string>{"ERROR"} : std::nullopt;
            }
            last_spectrum_ = res->spectrum;
            if (cmd.is_query) {
                const auto* segs = res->find_metric("STITCHED_SEGMENTS");
                const auto* margin = res->find_metric("MASK_MARGIN");
                const auto* woff = res->find_metric("MASK_WORST_OFFSET");
                return std::to_string(segs ? static_cast<int>(segs->value) : 1) + "," +
                       (res->pass ? "1" : "0") + "," +
                       fmt_double(margin ? margin->value : 0.0, 3) + "," +
                       fmt_double(woff ? woff->value : 0.0, 1);
            }
            return std::nullopt;
        }
        if (match(cmd, 1, "INITiate")) {
            ParameterMap params = standard_params_[std_key];
            for (const auto& a : cmd.args) {
                const auto eq = a.find('=');
                if (eq != std::string::npos) {
                    params[a.substr(0, eq)] = a.substr(eq + 1);
                }
            }
            auto res = engine_.initiate_measurement(std_key, params);
            if (!res) {
                int scpi_err = -200;
                if (res.error().code == ErrorCode::DynamicRangeOverload ||
                    res.error().code == ErrorCode::DynamicRangeUnderload ||
                    res.error().code == ErrorCode::HardwareCapabilityExceeded) {
                    scpi_err = -222; // IEEE 488.2 Standard: Data out of range
                }
                push_error(scpi_err, res.error().message);
            }
            return std::nullopt;
        }
    }

    // ---- Dynamic Standard Fetch: FETCh:<STD>:<ITEM>? ----
    if (match(cmd, 0, "FETCh") && cmd.is_query) {
        if (match(cmd, 1, "SPECtrum") && match(cmd, 2, "BINary")) {
            if (!last_spectrum_) {
                push_error(-230, "No stitched spectrum available");
                return "#10";
            }
            const auto bytes = std::as_bytes(std::span<const float>(last_spectrum_->power_dbm));
            return ScpiParser::format_binary_block(bytes);
        }

        if (cmd.header_nodes.size() >= 3) {
            const std::string std_prefix = cmd.header_nodes[1];
            auto last = engine_.last_result(std_prefix);
            if (!last) {
                push_error(-230, "No measurement data available for " + std_prefix);
                return "NAN";
            }

            if (match(cmd, 2, "PASS")) {
                return last->pass ? "1" : "0";
            }
            if (match(cmd, 2, "SUMMary")) {
                std::ostringstream oss;
                for (std::size_t i = 0; i < last->metrics.size(); ++i) {
                    if (i > 0) oss << ',';
                    oss << fmt_double(last->metrics[i].value, 6);
                }
                return oss.str();
            }
            if (match(cmd, 2, "ALL")) {
                std::ostringstream oss;
                for (std::size_t i = 0; i < last->metrics.size(); ++i) {
                    if (i > 0) oss << ',';
                    oss << last->metrics[i].name << "=" << fmt_double(last->metrics[i].value, 6)
                        << " " << last->metrics[i].unit;
                }
                return oss.str();
            }
            if (match(cmd, 2, "TRACe") && match(cmd, 3, "CONStellation")) {
                const auto bytes = std::as_bytes(std::span<const ComplexF>(last->constellation));
                return ScpiParser::format_binary_block(bytes);
            }
            if (match(cmd, 2, "POWer")) {
                if (const auto* rms = last->find_metric("POWER_RMS")) {
                    const auto* peak = last->find_metric("POWER_PEAK");
                    const auto* papr = last->find_metric("PAPR");
                    return fmt_double(rms->value, 4) + "," +
                           fmt_double(peak ? peak->value : 0.0, 4) + "," +
                           fmt_double(papr ? papr->value : 0.0, 4);
                }
                if (const auto* avg = last->find_metric("POWER_AVG")) {
                    const auto* peak = last->find_metric("POWER_PEAK");
                    return fmt_double(avg->value, 4) + "," +
                           fmt_double(peak ? peak->value : 0.0, 4);
                }
            }
            if (match(cmd, 2, "FERRor")) {
                if (const auto* fe = last->find_metric("FREQ_ERROR")) {
                    return fmt_double(fe->value, 4);
                }
                if (const auto* fo = last->find_metric("FREQ_OFFSET")) {
                    return fmt_double(fo->value, 4);
                }
            }
            if (match(cmd, 2, "MODulation")) {
                const auto* f1 = last->find_metric("DELTA_F1_AVG");
                const auto* f2 = last->find_metric("DELTA_F2_AVG");
                const auto* ratio = last->find_metric("DELTA_F2_F1_RATIO");
                const auto* f2pct = last->find_metric("DELTA_F2_PASS_PCT");
                if (f1 && f2 && ratio && f2pct) {
                    return fmt_double(f1->value, 2) + "," + fmt_double(f2->value, 2) + "," +
                           fmt_double(ratio->value, 4) + "," + fmt_double(f2pct->value, 2);
                }
            }
            if (match(cmd, 2, "DEVM")) {
                const auto* rms = last->find_metric("DEVM_RMS_PCT");
                const auto* peak = last->find_metric("DEVM_PEAK_PCT");
                const auto* p99 = last->find_metric("DEVM_99_PCT");
                if (rms && peak && p99) {
                    return fmt_double(rms->value, 4) + "," + fmt_double(peak->value, 4) + "," +
                           fmt_double(p99->value, 4);
                }
            }
            if (match(cmd, 2, "EVM")) {
                const auto* edb = last->find_metric("EVM_RMS_DB");
                const auto* epct = last->find_metric("EVM_RMS_PCT");
                const auto* epk = last->find_metric("EVM_PEAK_DB");
                if (edb && epct && epk) {
                    return fmt_double(edb->value, 4) + "," + fmt_double(epct->value, 4) + "," +
                           fmt_double(epk->value, 4);
                }
            }
            if (match(cmd, 2, "PHASe")) {
                const auto* prms = last->find_metric("PHASE_ERROR_RMS");
                const auto* ppk = last->find_metric("PHASE_ERROR_PEAK");
                if (prms && ppk) {
                    return fmt_double(prms->value, 4) + "," + fmt_double(ppk->value, 4);
                }
            }
            if (match(cmd, 2, "MASK")) {
                const auto* mp = last->find_metric("MASK_PASS");
                const auto* mm = last->find_metric("MASK_MARGIN");
                if (mp && mm) {
                    return std::to_string(mp->value >= 0.5 ? 1 : 0) + "," +
                           fmt_double(mm->value, 3);
                }
            }
            if (match(cmd, 2, "ACP")) {
                const auto* a1 = last->find_metric("ACP_ADJ1");
                const auto* a2 = last->find_metric("ACP_ADJ2");
                if (a1 && a2) {
                    return fmt_double(a1->value, 3) + "," + fmt_double(a2->value, 3);
                }
            }

            // Generic fallback: match metric name directly
            const std::string target = to_upper(cmd.header_nodes[2]);
            if (const auto* m = last->find_metric(target)) {
                return fmt_double(m->value, 6);
            }
        }
    }

    push_error(-113, "Undefined SCPI header: " + cmd.header_nodes[0]);
    return std::nullopt;
}

} // namespace astrolabe::scpi
