#include "wifi_ofdm_internal.hpp"
#include "wifi_ofdm_tx_preamble.hpp"

#include <astrolabe/core/string_utils.hpp>
#include <astrolabe/dsp/simd_ops.hpp>

#include <algorithm>
#include <bit>
#include <cmath>

namespace astrolabe::standards::wifi {


Result<IdealBasebandWaveform> generate_ofdm_waveform(const ParameterMap& params,
                                                     dsp::IFftBackend& fft) {
    using namespace detail;

    WifiStandard std = WifiStandard::Dot11ac;
    if (auto it = params.find("std"); it != params.end()) {
        auto r = parse_wifi_standard(it->second);
        if (!r) return std::unexpected(r.error());
        std = *r;
    } else if (auto it2 = params.find("mode"); it2 != params.end()) {
        auto r = parse_wifi_standard(it2->second);
        if (!r) return std::unexpected(r.error());
        std = *r;
    }
    if (std == WifiStandard::Auto) std = WifiStandard::Dot11ac;
    if (std == WifiStandard::Dot11b) {
        return make_error(ErrorCode::InvalidArgument, "Use 11b generator for Dot11b");
    }

    int bw_mhz = 20;
    if (auto it = params.find("bw"); it != params.end()) {
        auto r = parse_int(it->second);
        if (!r) return std::unexpected(r.error());
        bw_mhz = *r;
    }
    auto bw_res = parse_wifi_bandwidth(bw_mhz);
    if (!bw_res) return std::unexpected(bw_res.error());
    const WifiBandwidth bw = *bw_res;

    int ru_tones = 0;
    if (auto it = params.find("ru"); it != params.end()) {
        auto r = parse_int(it->second);
        if (!r) return std::unexpected(r.error());
        ru_tones = *r;
    }
    int ru_index = 0;
    if (auto it = params.find("ru_idx"); it != params.end()) {
        auto r = parse_int(it->second);
        if (!r) return std::unexpected(r.error());
        ru_index = *r;
    }

    auto layout_res = get_ofdm_layout(std, bw, ru_tones, ru_index);
    if (!layout_res) return std::unexpected(layout_res.error());
    const OfdmLayout layout = *layout_res;
    const bool is_he_eht = (std == WifiStandard::Dot11ax || std == WifiStandard::Dot11be);

    int mcs = 7;
    if (auto it = params.find("mcs"); it != params.end()) {
        auto r = parse_int(it->second);
        if (!r) return std::unexpected(r.error());
        mcs = *r;
    }
    auto mcs_res = lookup_ofdm_mcs(std, mcs);
    if (!mcs_res) return std::unexpected(mcs_res.error());
    const McsSpec mcs_spec = *mcs_res;

    std::size_t n_sts = 1;
    bool nss_specified = false;
    if (auto it = params.find("nss"); it != params.end()) {
        auto r = parse_size(it->second);
        if (!r) return std::unexpected(r.error());
        n_sts = *r;
        nss_specified = true;
    } else if (std == WifiStandard::Dot11n) {
        n_sts = static_cast<std::size_t>(std::clamp(mcs / 8 + 1, 1, 4));
    }
    if (std == WifiStandard::Dot11ag) n_sts = 1;
    if (n_sts < 1 || n_sts > 4) {
        return make_error(ErrorCode::InvalidArgument, "Wi-Fi spatial streams (nss) must be 1..4");
    }
    if (std == WifiStandard::Dot11n && nss_specified && mcs >= 8 &&
        static_cast<std::size_t>(mcs / 8 + 1) != n_sts) {
        return make_error(ErrorCode::InvalidArgument,
                          "802.11n HT MCS implies nss=" + std::to_string(mcs / 8 + 1) +
                              ", conflicting with requested nss=" + std::to_string(n_sts));
    }

    int gi_code = is_he_eht ? 1 : 0;
    bool short_gi = false;
    if (auto it = params.find("gi"); it != params.end()) {
        const auto& g = it->second;
        if (g == "0.4" || g == "short") short_gi = true;
        else if (g == "0.8") gi_code = 0;
        else if (g == "1.6") gi_code = 1;
        else if (g == "3.2") gi_code = 2;
    }
    const bool use_ldpc =
        (std != WifiStandard::Dot11ag) &&
        (params.contains("coding") ? (to_upper(params.at("coding")) == "LDPC") : is_he_eht);

    std::size_t psdu_bytes = 256;
    if (auto it = params.find("len"); it != params.end()) {
        auto r = parse_size(it->second);
        if (!r) return std::unexpected(r.error());
        psdu_bytes = *r;
    }
    // Dot11n appends 4-byte FCS before packing psdu.size() into 16-bit HT-SIG length.
    const std::size_t max_len =
        (std == WifiStandard::Dot11ag) ? 4091 : ((std == WifiStandard::Dot11n) ? 65531 : 65535);
    if (psdu_bytes == 0 || psdu_bytes > max_len) {
        return make_error(ErrorCode::InvalidArgument,
                          "OFDM PSDU length out of range for selected Wi-Fi standard");
    }

    double idle_us = 20.0;
    if (auto it = params.find("idle_us"); it != params.end()) {
        auto r = parse_double(it->second);
        if (!r) return std::unexpected(r.error());
        idle_us = *r;
    }
    if (!std::isfinite(idle_us) || idle_us < 0.0 || idle_us > 100000.0) {
        return make_error(ErrorCode::InvalidArgument, "OFDM idle_us must be in [0, 100000]");
    }

    double fs = layout.nominal_fs_hz;
    if (auto it = params.find("srate"); it != params.end()) {
        auto r = parse_double(it->second);
        if (!r) return std::unexpected(r.error());
        fs = *r;
    }
    if (!std::isfinite(fs) || fs <= 0.0 || fs > 1.28e9) {
        return make_error(ErrorCode::InvalidArgument, "OFDM sample rate out of valid range");
    }
    const double osr_f = fs / layout.nominal_fs_hz;
    const auto osr = static_cast<std::size_t>(std::round(osr_f));
    if (osr < 1 || !std::has_single_bit(osr) || std::abs(osr_f - static_cast<double>(osr)) > 1e-3) {
        return make_error(ErrorCode::InvalidArgument,
                          "OFDM sample rate must be power-of-2 multiple (1x, 2x, 4x) of nominal BW");
    }

    const std::size_t n_fft_data = layout.n_fft * osr;
    const std::size_t n_fft = is_he_eht ? (n_fft_data / 4) : n_fft_data;
    const std::size_t n_cp_long = n_fft / 4;
    const std::size_t n_cp_data =
        is_he_eht ? ((gi_code == 0 ? layout.n_cp_short : (gi_code == 2 ? layout.n_cp_long : layout.n_cp_medium)) * osr)
                  : ((short_gi ? layout.n_cp_short : layout.n_cp_long) * osr);
    const bool is_full_bw_ru_alias =
        (bw == WifiBandwidth::Bw20 && ru_tones == 242) ||
        (bw == WifiBandwidth::Bw40 && ru_tones == 484) ||
        (bw == WifiBandwidth::Bw80 && ru_tones == 996);
    const bool has_partial_ru = (ru_tones > 0) && !is_full_bw_ru_alias;
    std::string ppdu_mode;
    if (auto it = params.find("ppdu"); it != params.end()) {
        ppdu_mode = to_upper(it->second);
    }
    const bool is_he_tb =
        (std == WifiStandard::Dot11ax) && (ppdu_mode == "TB" || ppdu_mode == "HE_TB");
    const bool is_he_mu =
        (std == WifiStandard::Dot11ax) && !is_he_tb &&
        (has_partial_ru || ppdu_mode == "MU" || ppdu_mode == "HE_MU");
    if (is_he_mu && bw == WifiBandwidth::Bw160 && !has_partial_ru) {
        return make_error(
            ErrorCode::InvalidArgument,
            "HE-MU 160 MHz requires an explicit partial RU (e.g. ru=996/484/242); use HE-SU for full 160 MHz");
    }

    int ltf_mult = 4;
    if (is_he_eht) {
        if (gi_code == 1) {
            ltf_mult = 2; // IEEE 2x HE/EHT-LTF + 1.6 us GI = 8.0 us
        } else if (gi_code == 0) {
            ltf_mult = (std == WifiStandard::Dot11be) ? 4 : 2;
        } else {
            ltf_mult = 4; // IEEE 4x HE/EHT-LTF + 3.2 us GI = 16.0 us
        }
        if (auto it = params.find("ltf"); it != params.end()) {
            if (it->second == "1") {
                if (is_he_mu) {
                    return make_error(ErrorCode::InvalidArgument,
                                      "1x HE-LTF is not permitted for HE-MU PPDUs (use 2x or 4x)");
                }
                if (std == WifiStandard::Dot11ax && gi_code == 0) ltf_mult = 1;
            } else if (it->second == "2" && gi_code != 2) {
                ltf_mult = 2;
            } else if (it->second == "4" && gi_code != 1) {
                ltf_mult = 4;
            }
        }
    }
    const std::size_t n_cp_he_ltf = n_cp_data;
    const int n_subbands = static_cast<int>(bw) / 20;
    const std::size_t n_ltf = (n_sts == 1) ? 1 : (n_sts == 2 ? 2 : 4);

    std::uint16_t partial_aid = 0;
    if (auto it = params.find("paid"); it != params.end()) {
        auto r = parse_int(it->second);
        if (!r || *r < 0 || *r > 511) {
            return make_error(ErrorCode::InvalidArgument, "VHT Partial AID (paid) must be 0..511");
        }
        partial_aid = static_cast<std::uint16_t>(*r);
    }

    const std::size_t n_sd = layout.data_indices.size();
    const std::size_t bits_per_sym_all_streams = n_sd * mcs_spec.bits_per_sc * n_sts;
    std::size_t r_num = 1, r_den = 2;
    switch (mcs_spec.rate) {
    case WifiCodeRate::R1_2: r_num = 1; r_den = 2; break;
    case WifiCodeRate::R2_3: r_num = 2; r_den = 3; break;
    case WifiCodeRate::R3_4: r_num = 3; r_den = 4; break;
    case WifiCodeRate::R5_6: r_num = 5; r_den = 6; break;
    }
    const std::size_t n_dbps =
        std::max<std::size_t>(1, (bits_per_sym_all_streams * r_num) / r_den);

    // Build deterministic payload & IEEE 802.11 FCS-32 (wrapped in §9.7.3 A-MPDU for VHT/HE/EHT)
    std::vector<std::uint8_t> raw_body(psdu_bytes);
    std::uint32_t lfsr = 0xACE1u;
    for (std::size_t i = 0; i < psdu_bytes; ++i) {
        raw_body[i] = static_cast<std::uint8_t>(lfsr & 0xFFu);
        lfsr = (lfsr >> 1) ^ ((lfsr & 1u) ? 0xB400u : 0u);
    }
    const bool ampdu_std = (std != WifiStandard::Dot11ag && std != WifiStandard::Dot11n);
    std::vector<std::uint8_t> psdu;
    if (!ampdu_std) {
        psdu = std::move(raw_body);
        const std::uint32_t fcs = compute_fcs32(psdu);
        for (int b = 0; b < 4; ++b) {
            psdu.push_back(static_cast<std::uint8_t>((fcs >> (8 * b)) & 0xFFu));
        }
    } else {
        const std::size_t min_syms = is_he_eht ? 4 : 8;
        psdu = build_ampdu_psdu(raw_body, (min_syms * n_dbps) / 8);
    }

    std::vector<std::uint8_t> info_bits(16, 0);
    info_bits.reserve(16 + psdu.size() * 8 + 64);
    for (std::uint8_t byte : psdu) {
        for (int b = 0; b < 8; ++b) info_bits.push_back((byte >> b) & 1u);
    }

    std::vector<std::uint8_t> coded_bits;
    std::size_t num_data_syms = 1;
    bool ldpc_extra_sym = false;
    int pre_fec_factor = 4;
    if (use_ldpc && std != WifiStandard::Dot11ag) {
        std::size_t n_sym_init = 0;
        if (ampdu_std) {
            const std::size_t padded_pld = compute_pre_fec_padded_bits(
                info_bits.size(), n_sd, mcs_spec.bits_per_sc, n_sts, mcs_spec.rate,
                is_he_eht && !is_he_tb, pre_fec_factor, n_sym_init);
            info_bits.resize(padded_pld, 0u);
        }
        scramble_ofdm_bits(info_bits, 0x5Du);
        const auto rm = compute_ieee_ldpc_params(
            info_bits.size(), bits_per_sym_all_streams, mcs_spec.rate, ampdu_std ? n_sym_init : 0);
        coded_bits = ldpc_encode_rate_matched(info_bits, rm, mcs_spec.rate);
        ldpc_extra_sym = rm.ldpc_extra_sym;
        num_data_syms = ampdu_std ? rm.num_data_syms : std::max<std::size_t>(4, rm.num_data_syms);
    } else {
        for (int i = 0; i < 6; ++i) info_bits.push_back(0);
        scramble_ofdm_bits(info_bits, 0x5Du);
        coded_bits = bcc_encode(info_bits, mcs_spec.rate);
        const std::size_t min_bcc_syms = ampdu_std ? (is_he_eht ? 4 : 8) : 4;
        num_data_syms = std::max<std::size_t>(
            min_bcc_syms,
            (coded_bits.size() + bits_per_sym_all_streams - 1) / bits_per_sym_all_streams);
    }

    const std::size_t target_coded_bits = num_data_syms * bits_per_sym_all_streams;
    if (coded_bits.size() < target_coded_bits) {
        std::vector<std::uint8_t> pad(target_coded_bits - coded_bits.size(), 0);
        scramble_ofdm_bits(pad, 0x3Bu);
        coded_bits.insert(coded_bits.end(), pad.begin(), pad.end());
    }

    std::vector<std::uint8_t> htsig_coded;
    std::vector<std::uint8_t> vhtsiga_coded;
    std::vector<std::uint8_t> vhtsigb_coded;
    std::vector<std::uint8_t> hesiga_coded;
    std::vector<std::uint8_t> hesigb_coded;
    std::vector<std::uint8_t> usig_coded;
    std::vector<std::uint8_t> ehtsig_coded;
    std::size_t extra_sig_syms = 0;

    if (std == WifiStandard::Dot11n) {
        const int ht_mcs = (mcs < 8 && n_sts > 1) ? (mcs + static_cast<int>((n_sts - 1) * 8)) : mcs;
        htsig_coded = bcc_encode(
            encode_htsig_bits(ht_mcs, bw, static_cast<std::uint16_t>(psdu.size()), use_ldpc, short_gi),
            WifiCodeRate::R1_2);
    } else if (std == WifiStandard::Dot11ac) {
        const bool sgi_disambig = short_gi && ((num_data_syms % 10) == 9);
        vhtsiga_coded = bcc_encode(
            encode_vhtsiga_bits(bw, n_sts, mcs, use_ldpc, short_gi, sgi_disambig, partial_aid,
                                ldpc_extra_sym),
            WifiCodeRate::R1_2);
        vhtsigb_coded = bcc_encode(encode_vhtsigb_bits(bw, psdu.size()), WifiCodeRate::R1_2);
    } else if (std == WifiStandard::Dot11ax) {
        if (is_he_tb) {
            extra_sig_syms = 1; // IEEE §27.3.11.9: HE TB uses 8.0 us HE-STF (+4.0 us over HE SU)
            hesiga_coded = bcc_encode(encode_hesiga_tb_bits(bw), WifiCodeRate::R1_2);
        } else if (is_he_mu) {
            const int sigb_ru = has_partial_ru
                                    ? ru_tones
                                    : (bw == WifiBandwidth::Bw20 ? 242 : (bw == WifiBandwidth::Bw40 ? 484 : 996));
            hesigb_coded = encode_hesigb_coded_bits(bw, mcs, n_sts, use_ldpc, sigb_ru, ru_index,
                                                    extra_sig_syms);
            hesiga_coded = bcc_encode(
                encode_hesiga_mu_bits(bw, n_ltf, gi_code, extra_sig_syms, ldpc_extra_sym,
                                      pre_fec_factor, ltf_mult),
                WifiCodeRate::R1_2);
        } else {
            hesiga_coded = bcc_encode(
                encode_hesiga_su_bits(bw, mcs, n_sts, gi_code, use_ldpc, ldpc_extra_sym,
                                      pre_fec_factor, ltf_mult),
                WifiCodeRate::R1_2);
        }
    } else if (std == WifiStandard::Dot11be) {
        ehtsig_coded = encode_ehtsig_coded_bits(
            bw, mcs, n_sts, n_ltf, gi_code, use_ldpc, has_partial_ru ? ru_tones : 0, ru_index,
            extra_sig_syms, ldpc_extra_sym, pre_fec_factor, ltf_mult);
        usig_coded =
            bcc_encode(encode_usig_bits(bw, has_partial_ru, extra_sig_syms), WifiCodeRate::R1_2);
    }

    const std::uint16_t lsig_len =
        compute_ppdu_lsig_length(std, psdu.size(), n_ltf, num_data_syms, short_gi, gi_code,
                                 extra_sig_syms, is_he_mu, ltf_mult);
    const auto lsig_coded = bcc_encode(
        encode_lsig_bits(std == WifiStandard::Dot11ag ? mcs : 0, lsig_len),
        WifiCodeRate::R1_2);

    // Pre-split coded data bits per symbol across spatial streams via IEEE §19.3.11.7.2 Stream Parser
    std::vector<std::array<std::vector<std::uint8_t>, 4>> per_sym_stream_bits(num_data_syms);
    for (std::size_t l = 0; l < num_data_syms; ++l) {
        per_sym_stream_bits[l] = stream_parse_symbol(
            std::span<const std::uint8_t>(coded_bits.data() + l * bits_per_sym_all_streams,
                                          bits_per_sym_all_streams),
            n_sts, n_sd, mcs_spec.bits_per_sc);
    }

    const double active_norm = static_cast<double>(layout.active_indices.size());
    std::vector<std::vector<ComplexF>> stream_td(n_sts);

    for (std::size_t s = 0; s < n_sts; ++s) {
        const double csd_ns = ieee_csd_ns(n_sts, s);
        auto& out = stream_td[s];

        OfdmTxPreambleInput pre_in;
        pre_in.std = std;
        pre_in.bw = bw;
        pre_in.layout = &layout;
        pre_in.is_he_eht = is_he_eht;
        pre_in.is_he_mu = is_he_mu;
        pre_in.is_he_tb = is_he_tb;
        pre_in.n_ltf = n_ltf;
        pre_in.ltf_mult = ltf_mult;
        pre_in.n_fft = n_fft;
        pre_in.n_fft_data = n_fft_data;
        pre_in.n_cp_long = n_cp_long;
        pre_in.n_cp_he_ltf = n_cp_he_ltf;
        pre_in.n_subbands = n_subbands;
        pre_in.extra_sig_syms = extra_sig_syms;
        pre_in.lsig_coded = lsig_coded;
        pre_in.htsig_coded = htsig_coded;
        pre_in.vhtsiga_coded = vhtsiga_coded;
        pre_in.vhtsigb_coded = vhtsigb_coded;
        pre_in.hesiga_coded = hesiga_coded;
        pre_in.hesigb_coded = hesigb_coded;
        pre_in.usig_coded = usig_coded;
        pre_in.ehtsig_coded = ehtsig_coded;
        if (auto pre = append_ofdm_tx_preamble(out, pre_in, s, csd_ns, fft); !pre) {
            return std::unexpected(pre.error());
        }

        const std::size_t pilot_extra = (is_he_eht && !is_he_tb) ? extra_sig_syms : 0;
        const std::size_t pilot_sym_offset =
            (std == WifiStandard::Dot11ag) ? 1
            : (std == WifiStandard::Dot11n ? 3 : (4 + pilot_extra));
        const std::size_t n_pilots = layout.pilot_indices.size();
        std::vector<ComplexF> bins(n_fft_data);
        for (std::size_t l = 0; l < num_data_syms; ++l) {
            std::fill(bins.begin(), bins.end(), ComplexF{0.0f, 0.0f});
            std::span<const std::uint8_t> sym_bits = per_sym_stream_bits[l][s];
            std::vector<std::uint8_t> mapped_bits;
            if (!use_ldpc) {
                mapped_bits = bcc_interleave_symbol(sym_bits, n_sd, mcs_spec.bits_per_sc, s);
                sym_bits = mapped_bits;
            } else if (is_he_eht) {
                mapped_bits = ldpc_tone_map_symbol(sym_bits, n_sd, mcs_spec.bits_per_sc, false);
                sym_bits = mapped_bits;
            }
            for (std::size_t d = 0; d < n_sd; ++d) {
                std::uint32_t grp = 0;
                const std::size_t bpos = d * mcs_spec.bits_per_sc;
                for (std::size_t b = 0; b < mcs_spec.bits_per_sc; ++b) {
                    grp |= (static_cast<std::uint32_t>(sym_bits[bpos + b] & 1u) << b);
                }
                const int k = layout.data_indices[d];
                bins[sc_to_fft_bin(k, n_fft_data)] = apply_csd_tone(
                    map_qam_symbol(mcs_spec.mod, grp), k, csd_ns, layout.subcarrier_spacing_hz);
            }
            for (std::size_t p = 0; p < n_pilots; ++p) {
                const int k = layout.pilot_indices[p];
                const float pv = ieee_data_pilot_sign(std, n_pilots, l, p, pilot_sym_offset);
                bins[sc_to_fft_bin(k, n_fft_data)] =
                    apply_csd_tone(ComplexF(pv, 0.0f), k, csd_ns, layout.subcarrier_spacing_hz);
            }
            auto dsym = build_ofdm_symbol(bins, n_cp_data, active_norm, fft);
            if (!dsym) return std::unexpected(dsym.error());
            out.insert(out.end(), dsym->begin(), dsym->end());
        }
    }

    const std::size_t pkt_samples = stream_td[0].size();
    const auto idle_samples =
        static_cast<std::size_t>(std::max(0.0, std::round(idle_us * 1e-6 * fs)));
    const std::size_t total_per_ch = pkt_samples + idle_samples;

    double max_papr = 0.0;
    IdealBasebandWaveform wf;
    wf.standard_name = "WIFI_" + wifi_standard_to_string(std);
    wf.description = "IEEE 802." + wifi_standard_to_string(std) + " " + std::to_string(bw_mhz) +
                     "MHz MCS" + std::to_string(mcs) + " " + std::to_string(n_sts) + "SS";
    wf.sample_rate_hz = fs;
    wf.occupied_bw_hz = layout.nominal_fs_hz;
    wf.num_channels = n_sts;
    wf.packet_samples = pkt_samples;
    wf.idle_samples = idle_samples;
    wf.samples.assign(n_sts * total_per_ch, ComplexF{0.0f, 0.0f});

    for (std::size_t s = 0; s < n_sts; ++s) {
        const auto st = dsp::compute_power_stats_mw(stream_td[s]);
        const float inv =
            (st.mean_mw > 1e-12) ? static_cast<float>(1.0 / std::sqrt(st.mean_mw)) : 1.0f;
        for (auto& v : stream_td[s]) v *= inv;
        const auto nst = dsp::compute_power_stats_mw(stream_td[s]);
        max_papr = std::max(max_papr,
                            10.0 * std::log10(std::max(1.0, nst.peak_mw / std::max(1e-12, nst.mean_mw))));
        std::copy(stream_td[s].begin(), stream_td[s].end(),
                  wf.samples.begin() + static_cast<std::ptrdiff_t>(s * total_per_ch));
    }
    wf.papr_db = max_papr;
    return wf;
}

} // namespace astrolabe::standards::wifi
