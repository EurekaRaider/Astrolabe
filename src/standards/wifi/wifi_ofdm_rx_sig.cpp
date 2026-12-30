#include "wifi_ofdm_rx_internal.hpp"

#include <astrolabe/core/string_utils.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace astrolabe::standards::wifi::rx_detail {

namespace {

using namespace detail;

struct SigDecodeCtx {
    SyncAndLsigState& sync;
    dsp::IFftBackend& fft;
    std::size_t n_fft{64};
    std::size_t n_cp_long{16};
    std::size_t sym_len_long{80};
    int n_sb{1};
    std::array<int, 48> leg_data48{};
    std::array<int, 52> sig_data52{};
    mutable std::vector<std::vector<std::vector<ComplexF>>> sym_fft_cache{};
};

[[nodiscard]] std::optional<std::string_view> find_rx_alias(const ParameterMap& params,
                                                            std::string_view primary,
                                                            std::string_view alias) {
    if (auto it = params.find(std::string(primary)); it != params.end()) return it->second;
    if (!alias.empty()) {
        if (auto it2 = params.find(std::string(alias)); it2 != params.end()) return it2->second;
    }
    return std::nullopt;
}

[[nodiscard]] Result<std::span<const ComplexF>> get_cached_sig_fft(const SigDecodeCtx& ctx,
                                                                   std::size_t sym_start,
                                                                   std::size_t rx_idx) {
    const std::size_t n_rx = ctx.sync.rx_corr.size();
    const bool cacheable =
        (sym_start >= ctx.sync.lsig_start) &&
        (((sym_start - ctx.sync.lsig_start) % ctx.sym_len_long) == 0);
    const std::size_t sym_idx =
        cacheable ? ((sym_start - ctx.sync.lsig_start) / ctx.sym_len_long) : 0;
    if (cacheable && sym_idx < 48) {
        if (ctx.sym_fft_cache.size() <= sym_idx) {
            ctx.sym_fft_cache.resize(sym_idx + 1);
        }
        if (ctx.sym_fft_cache[sym_idx].empty()) {
            ctx.sym_fft_cache[sym_idx].resize(n_rx);
        }
        auto& slot = ctx.sym_fft_cache[sym_idx][rx_idx];
        if (!slot.empty()) return std::span<const ComplexF>(slot);

        const std::size_t fft_start = sym_start + ctx.n_cp_long;
        if (fft_start + ctx.n_fft > ctx.sync.rx_corr[rx_idx].size()) {
            return make_error(ErrorCode::InvalidArgument, "OFDM SIG symbol exceeds burst length");
        }
        slot.resize(ctx.n_fft);
        if (auto r = ctx.fft.forward(
                std::span<const ComplexF>(ctx.sync.rx_corr[rx_idx]).subspan(fft_start, ctx.n_fft),
                slot);
            !r) {
            slot.clear();
            return std::unexpected(r.error());
        }
        const float inv_n = 1.0f / static_cast<float>(ctx.n_fft);
        for (auto& v : slot) v *= inv_n;
        return std::span<const ComplexF>(slot);
    }
    return make_error(ErrorCode::InvalidArgument, "Unaligned SIG symbol offset");
}

[[nodiscard]] Result<std::vector<ComplexF>> equalize_sig_tones(const SigDecodeCtx& ctx,
                                                               std::size_t sym_start,
                                                               std::span<const int> sub_tones,
                                                               double active_per_sb,
                                                               int sb_parity = -1,
                                                               int sig_n_sb = 0) {
    const std::size_t n_tones = sub_tones.size();
    const std::size_t n_rx = ctx.sync.rx_corr.size();
    const int eff_n_sb = (sig_n_sb > 0 && sig_n_sb <= ctx.n_sb) ? sig_n_sb : ctx.n_sb;
    const int sb_off = (ctx.n_sb - eff_n_sb) / 2;
    const float norm_scale = static_cast<float>(
        std::sqrt(std::max(1.0, active_per_sb * static_cast<double>(ctx.n_sb))));
    std::vector<ComplexF> eq(n_tones, ComplexF{0.0f, 0.0f});
    std::vector<float> den(n_tones, 0.0f);

    for (std::size_t r = 0; r < n_rx; ++r) {
        auto f = get_cached_sig_fft(ctx, sym_start, r);
        if (!f) return std::unexpected(f.error());
        for (int j = 0; j < eff_n_sb; ++j) {
            if (sb_parity >= 0 && (j & 1) != sb_parity) continue;
            const int sb = sb_off + j;
            const int ck = (2 * sb - (ctx.n_sb - 1)) * 32;
            const ComplexF sr_conj = std::conj(subband_rotation(ctx.n_sb, sb)) * norm_scale;
            for (std::size_t i = 0; i < n_tones; ++i) {
                const std::size_t b = sc_to_fft_bin(ck + sub_tones[i], ctx.n_fft);
                const ComplexF h = ctx.sync.h_leg[r][b];
                eq[i] += ((*f)[b] * sr_conj) * std::conj(h);
                den[i] += std::norm(h);
            }
        }
    }
    for (std::size_t i = 0; i < n_tones; ++i) {
        if (den[i] > 1.0e-12f) eq[i] /= den[i];
    }
    return eq;
}

[[nodiscard]] std::vector<std::uint8_t> slice_and_deinterleave_sig(
    std::span<const ComplexF> eq,
    bool qbpsk) {
    const std::size_t n_sd = eq.size();
    std::vector<std::uint8_t> bits(n_sd);
    for (std::size_t i = 0; i < n_sd; ++i) {
        const float v = qbpsk ? eq[i].imag() : eq[i].real();
        bits[i] = (v >= 0.0f) ? 1u : 0u;
    }
    return bcc_deinterleave_symbol(bits, n_sd, 1, 0);
}

[[nodiscard]] double compute_qbpsk_axis_ratio(std::span<const ComplexF> eq) noexcept {
    double re_p = 0.0;
    double im_p = 0.0;
    for (const auto& z : eq) {
        re_p += static_cast<double>(z.real()) * z.real();
        im_p += static_cast<double>(z.imag()) * z.imag();
    }
    return im_p / std::max(1.0e-12, re_p);
}

void estimate_he_eht_edge_subcarriers(SigDecodeCtx& ctx, std::size_t sym1_pos) {
    static constexpr std::array<int, 4> kEdgeK = {-28, -27, 27, 28};
    static constexpr std::array<float, 4> kEdgeVal = {-1.0f, -1.0f, -1.0f, +1.0f};
    const float norm_scale =
        static_cast<float>(std::sqrt(std::max(1.0, static_cast<double>(56 * ctx.n_sb))));

    for (std::size_t r = 0; r < ctx.sync.rx_corr.size(); ++r) {
        auto fl0 = get_cached_sig_fft(ctx, ctx.sync.lsig_start, r);
        auto fl1 = get_cached_sig_fft(ctx, sym1_pos, r);
        if (!fl0 || !fl1) continue;
        for (int sb = 0; sb < ctx.n_sb; ++sb) {
            const int ck = (2 * sb - (ctx.n_sb - 1)) * 32;
            const ComplexF sr_conj = std::conj(subband_rotation(ctx.n_sb, sb)) * norm_scale;
            for (std::size_t e = 0; e < 4; ++e) {
                const std::size_t b = sc_to_fft_bin(ck + kEdgeK[e], ctx.n_fft);
                const ComplexF h_edge =
                    0.5f * ((*fl0)[b] + (*fl1)[b]) * (kEdgeVal[e] * sr_conj);
                if (std::norm(h_edge) > 1.0e-12f) {
                    ctx.sync.h_leg[r][b] = h_edge;
                } else {
                    const int nb_k = (kEdgeK[e] < 0) ? -26 : 26;
                    ctx.sync.h_leg[r][b] = ctx.sync.h_leg[r][sc_to_fft_bin(ck + nb_k, ctx.n_fft)];
                }
            }
        }
    }
}

[[nodiscard]] bool collect_sig52_coded_bits(const SigDecodeCtx& ctx,
                                            std::size_t start_pos,
                                            std::size_t n_syms,
                                            bool dual_cc,
                                            std::vector<std::uint8_t>& out_coded,
                                            int sig_n_sb = 0) {
    out_coded.clear();
    out_coded.reserve(n_syms * (dual_cc ? 104 : 52));
    for (std::size_t m = 0; m < n_syms; ++m) {
        const std::size_t sym_pos = start_pos + m * ctx.sym_len_long;
        if (!dual_cc) {
            auto eq = equalize_sig_tones(ctx, sym_pos, ctx.sig_data52, 56.0, -1, sig_n_sb);
            if (!eq) return false;
            const auto sb = slice_and_deinterleave_sig(*eq, false);
            out_coded.insert(out_coded.end(), sb.begin(), sb.end());
            continue;
        }
        auto eq_cc1 = equalize_sig_tones(ctx, sym_pos, ctx.sig_data52, 56.0, 0, sig_n_sb);
        auto eq_cc2 = equalize_sig_tones(ctx, sym_pos, ctx.sig_data52, 56.0, 1, sig_n_sb);
        if (!eq_cc1 || !eq_cc2) return false;
        const auto b1 = slice_and_deinterleave_sig(*eq_cc1, false);
        const auto b2 = slice_and_deinterleave_sig(*eq_cc2, false);
        out_coded.insert(out_coded.end(), b1.begin(), b1.end());
        out_coded.insert(out_coded.end(), b2.begin(), b2.end());
    }
    return true;
}

void try_decode_eht_format(const SigDecodeCtx& ctx,
                           const DecodedLsig& lsig_dec,
                           std::span<const std::uint8_t> dec52,
                           std::size_t sym4_pos,
                           DetectedPpduFormat& fmt) {
    if (!lsig_dec.valid || (lsig_dec.length_bytes % 3) != 0) return;
    const auto usig = decode_usig_bits(dec52);
    const int sig_n_sb = static_cast<int>(usig.bw) / 20;
    if (!usig.valid || sig_n_sb > ctx.n_sb || ((ctx.n_sb - sig_n_sb) & 1) != 0 ||
        sym4_pos + (usig.num_eht_sig_syms + 1) * ctx.sym_len_long > ctx.sync.pkt_len) return;

    std::vector<std::uint8_t> eht_coded;
    const bool dual_cc = (usig.bw >= WifiBandwidth::Bw40) && (ctx.n_sb >= 2);
    if (!collect_sig52_coded_bits(ctx, sym4_pos, usig.num_eht_sig_syms, dual_cc, eht_coded,
                                  sig_n_sb)) return;
    const auto eht_dec = decode_ehtsig_coded_bits(usig.bw, eht_coded, usig.ppdu_type);
    if (!eht_dec.valid) return;

    const std::size_t min_ltf = (eht_dec.n_sts == 1) ? 1 : (eht_dec.n_sts == 2 ? 2 : 4);
    fmt.std = WifiStandard::Dot11be; fmt.bw = usig.bw; fmt.mcs = eht_dec.mcs;
    fmt.n_sts = eht_dec.n_sts; fmt.n_ltf = std::max(eht_dec.n_ltf, min_ltf);
    fmt.gi_code = eht_dec.gi_code; fmt.ltf_mult = eht_dec.ltf_mult; fmt.ldpc = eht_dec.ldpc;
    fmt.ldpc_extra_sym = eht_dec.ldpc_extra_sym; fmt.pre_fec_factor = eht_dec.pre_fec_factor;
    fmt.extra_sig_syms = usig.num_eht_sig_syms; fmt.ru_tones = eht_dec.ru_tones;
    fmt.ru_idx = eht_dec.ru_index; fmt.psdu_bytes = 0;
    fmt.expected_data_syms = recover_ppdu_num_data_syms(
        WifiStandard::Dot11be, lsig_dec.length_bytes, fmt.n_ltf, false, eht_dec.pe_disambig,
        fmt.gi_code, usig.num_eht_sig_syms, false, fmt.ltf_mult);
    fmt.sig_crc_ok = lsig_dec.valid && usig.valid && eht_dec.valid;
    fmt.xltf_start = ctx.sync.lsig_start + (5 + usig.num_eht_sig_syms) * ctx.sym_len_long;
}

Result<void> apply_he_tb_params(const ParameterMap& params, const DecodedLsig& lsig_dec,
                                const DecodedHeSigA& he, const SigDecodeCtx& ctx, DetectedPpduFormat& fmt) {
    fmt.is_he_tb = true; fmt.mcs = 0; fmt.n_sts = 1; fmt.gi_code = 1;
    fmt.ldpc = true; fmt.pre_fec_factor = 4; fmt.ru_tones = 0; fmt.ru_idx = 0;
    if (auto v = find_rx_alias(params, "mcs", "")) {
        auto m = parse_int(*v); if (!m || *m < 0 || *m > 11) return make_error(ErrorCode::InvalidArgument, "HE-TB mcs must be 0..11");
        fmt.mcs = *m;
    }
    if (auto v = find_rx_alias(params, "nss", "")) {
        auto n = parse_size(*v); if (!n || *n < 1 || *n > 4) return make_error(ErrorCode::InvalidArgument, "HE-TB nss must be 1..4");
        fmt.n_sts = *n;
    }
    if (auto v = find_rx_alias(params, "gi", "")) {
        const std::string g = to_upper(trim(*v));
        if (g == "0.8") fmt.gi_code = 0; else if (g == "1.6") fmt.gi_code = 1; else if (g == "3.2") fmt.gi_code = 2;
        else return make_error(ErrorCode::InvalidArgument, "HE-TB gi must be 0.8, 1.6, or 3.2");
    }
    fmt.ltf_mult = (fmt.gi_code == 2) ? 4 : 2;
    if (auto v = find_rx_alias(params, "ltf", "")) {
        const std::string ltf = to_upper(trim(*v));
        if (ltf == "1" || ltf == "1X") fmt.ltf_mult = 1; else if (ltf == "2" || ltf == "2X") fmt.ltf_mult = 2;
        else if (ltf == "4" || ltf == "4X") fmt.ltf_mult = 4; else return make_error(ErrorCode::InvalidArgument, "HE-TB ltf must be 1, 2, or 4");
        if ((fmt.ltf_mult == 1 && fmt.gi_code != 0) || (fmt.ltf_mult == 2 && fmt.gi_code == 2) || (fmt.ltf_mult == 4 && fmt.gi_code == 1))
            return make_error(ErrorCode::InvalidArgument, "Invalid HE-TB (ltf, gi) combination");
    }
    if (auto v = find_rx_alias(params, "coding", "fec")) {
        const std::string f = to_upper(trim(*v));
        if (f == "LDPC") fmt.ldpc = true; else if (f == "BCC") fmt.ldpc = false;
        else return make_error(ErrorCode::InvalidArgument, "HE-TB coding must be LDPC or BCC");
    }
    if (auto v = find_rx_alias(params, "ru", "ru_size")) {
        auto r = parse_int(*v); if (!r || *r < 0) return make_error(ErrorCode::InvalidArgument, "Invalid HE-TB ru size");
        fmt.ru_tones = *r;
    }
    if (auto v = find_rx_alias(params, "ru_idx", "ru_index")) {
        auto idx = parse_int(*v); if (!idx || *idx < 0) return make_error(ErrorCode::InvalidArgument, "Invalid HE-TB ru_idx");
        fmt.ru_idx = *idx;
    }
    fmt.n_ltf = (fmt.n_sts == 1) ? 1 : (fmt.n_sts == 2 ? 2 : 4);
    fmt.expected_data_syms = recover_ppdu_num_data_syms(WifiStandard::Dot11ax, lsig_dec.length_bytes, fmt.n_ltf, false, false, fmt.gi_code, 1, false, fmt.ltf_mult);
    fmt.sig_crc_ok = lsig_dec.valid && he.valid;
    fmt.xltf_start = ctx.sync.lsig_start + 6 * ctx.sym_len_long;
    return {};
}

void apply_he_mu_format(const SigDecodeCtx& ctx, const DecodedLsig& lsig_dec,
                        const DecodedHeSigA& he, std::size_t sym4_pos, DetectedPpduFormat& fmt) {
    const int sig_n_sb = static_cast<int>(he.bw) / 20;
    if (sig_n_sb > ctx.n_sb || ((ctx.n_sb - sig_n_sb) & 1) != 0 ||
        sym4_pos + (he.num_sigb_syms + 1) * ctx.sym_len_long > ctx.sync.pkt_len) return;
    std::vector<std::uint8_t> sigb_coded;
    const bool dual_cc = (he.bw >= WifiBandwidth::Bw40) && (ctx.n_sb >= 2);
    if (!collect_sig52_coded_bits(ctx, sym4_pos, he.num_sigb_syms, dual_cc, sigb_coded, sig_n_sb)) return;
    const auto sigb = decode_hesigb_coded_bits(he.bw, sigb_coded);
    if (!sigb.valid) return;

    const std::size_t min_ltf = (sigb.n_sts == 1) ? 1 : (sigb.n_sts == 2 ? 2 : 4);
    fmt.std = WifiStandard::Dot11ax; fmt.bw = he.bw; fmt.mcs = sigb.mcs; fmt.n_sts = sigb.n_sts;
    fmt.n_ltf = std::max(he.n_ltf, min_ltf); fmt.gi_code = he.gi_code; fmt.ltf_mult = he.ltf_mult;
    fmt.ldpc = sigb.ldpc; fmt.ldpc_extra_sym = he.ldpc_extra_sym;
    fmt.pre_fec_factor = he.pre_fec_factor; fmt.extra_sig_syms = he.num_sigb_syms;
    fmt.ru_tones = sigb.ru_tones; fmt.ru_idx = sigb.ru_index; fmt.psdu_bytes = 0;
    fmt.expected_data_syms = recover_ppdu_num_data_syms(
        WifiStandard::Dot11ax, lsig_dec.length_bytes, fmt.n_ltf, false, he.pe_disambig, fmt.gi_code,
        he.num_sigb_syms, true, fmt.ltf_mult);
    fmt.sig_crc_ok = lsig_dec.valid && he.valid && sigb.valid;
    fmt.xltf_start = ctx.sync.lsig_start + (5 + he.num_sigb_syms) * ctx.sym_len_long;
}

Result<void> try_decode_he_format(const SigDecodeCtx& ctx, const ParameterMap& params,
                                  const DecodedLsig& lsig_dec, std::span<const std::uint8_t> dec52,
                                  std::size_t sym4_pos, DetectedPpduFormat& fmt) {
    // IEEE 802.11ax §27.3.11.5 / 802.11be §36.3.12.5: L_LENGTH % 3 == 0 is reserved for EHT;
    // never let a failed/unsupported EHT U-SIG fall through and misdecode as HE-TB.
    if (!lsig_dec.valid || (lsig_dec.length_bytes % 3) == 0) return {};
    const auto he = decode_hesiga_bits(dec52, (lsig_dec.length_bytes % 3) == 2);
    if (!he.valid) return {};
    if (he.is_mu) { apply_he_mu_format(ctx, lsig_dec, he, sym4_pos, fmt); return {}; }
    fmt.std = WifiStandard::Dot11ax; fmt.bw = he.bw; fmt.psdu_bytes = 0;
    if (he.is_tb) return apply_he_tb_params(params, lsig_dec, he, ctx, fmt);
    fmt.mcs = he.mcs; fmt.n_sts = he.n_sts; fmt.n_ltf = he.n_ltf; fmt.gi_code = he.gi_code;
    fmt.ltf_mult = he.ltf_mult; fmt.ldpc = he.ldpc; fmt.ldpc_extra_sym = he.ldpc_extra_sym;
    fmt.pre_fec_factor = he.pre_fec_factor;
    fmt.expected_data_syms = recover_ppdu_num_data_syms(
        WifiStandard::Dot11ax, lsig_dec.length_bytes, fmt.n_ltf, false, he.pe_disambig, fmt.gi_code,
        0, false, fmt.ltf_mult);
    fmt.sig_crc_ok = lsig_dec.valid && he.valid;
    fmt.xltf_start = ctx.sync.lsig_start + 5 * ctx.sym_len_long;
    return {};
}

std::size_t compute_ht_expected_data_syms(const DecodedHtSig& ht) {
    if (ht.ht_length == 0) return 0;
    const auto spec_res = lookup_ofdm_mcs(WifiStandard::Dot11n, ht.mcs % 8);
    if (!spec_res) return 0;
    const auto& spec = *spec_res;
    const std::size_t n_sd = (ht.bw == WifiBandwidth::Bw40) ? 108u : 52u;
    const std::size_t n_cbps = n_sd * spec.bits_per_sc * ht.n_sts;
    if (ht.ldpc) {
        return compute_ieee_ldpc_params(16u + 8u * ht.ht_length, n_cbps, spec.rate).num_data_syms;
    }
    std::size_t r_num = 1;
    std::size_t r_den = 2;
    switch (spec.rate) {
    case WifiCodeRate::R1_2: r_num = 1; r_den = 2; break;
    case WifiCodeRate::R2_3: r_num = 2; r_den = 3; break;
    case WifiCodeRate::R3_4: r_num = 3; r_den = 4; break;
    case WifiCodeRate::R5_6: r_num = 5; r_den = 6; break;
    }
    const std::size_t n_dbps = std::max<std::size_t>(1, (n_cbps * r_num) / r_den);
    const std::size_t tail_bits = (n_dbps > 1200u) ? 12u : 6u;
    return (16u + 8u * ht.ht_length + tail_bits + n_dbps - 1u) / n_dbps;
}

void try_decode_ht_or_vht_format(const SigDecodeCtx& ctx,
                                 const DecodedLsig& lsig_dec,
                                 std::span<const ComplexF> eq1,
                                 std::span<const ComplexF> eq2,
                                 bool sym1_qbpsk,
                                 DetectedPpduFormat& fmt) {
    std::vector<std::uint8_t> bits96 = slice_and_deinterleave_sig(eq1, sym1_qbpsk);
    const auto b2 = slice_and_deinterleave_sig(eq2, true);
    bits96.insert(bits96.end(), b2.begin(), b2.end());
    const auto decoded48 = bcc_viterbi_decode_r12(bits96);

    if (sym1_qbpsk) {
        const auto ht = decode_htsig_bits(decoded48);
        if (!ht.valid) return;
        fmt.std = WifiStandard::Dot11n;
        fmt.bw = ht.bw; fmt.mcs = ht.mcs; fmt.n_sts = ht.n_sts;
        fmt.n_ltf = (fmt.n_sts == 1) ? 1 : (fmt.n_sts == 2 ? 2 : 4);
        fmt.short_gi = ht.short_gi; fmt.ldpc = ht.ldpc; fmt.psdu_bytes = ht.ht_length;
        if (ht.ht_length > 0) {
            // IEEE Std 802.11-2020 §19.3.11.2: derive N_SYM from exact HT-SIG length to avoid
            // L-SIG Short GI rounding ambiguity when N_SYM % 10 == 9.
            fmt.expected_data_syms = compute_ht_expected_data_syms(ht);
        } else if (lsig_dec.valid) {
            fmt.expected_data_syms = recover_ppdu_num_data_syms(
                WifiStandard::Dot11n, lsig_dec.length_bytes, fmt.n_ltf, fmt.short_gi, false, 0);
        }
        fmt.sig_crc_ok = lsig_dec.valid && ht.valid;
        fmt.xltf_start = ctx.sync.lsig_start + 4 * ctx.sym_len_long;
        fmt.data_start = fmt.xltf_start + fmt.n_ltf * ctx.sym_len_long;
        return;
    }

    const auto vht = decode_vhtsiga_bits(decoded48);
    if (!vht.valid) return;
    fmt.std = WifiStandard::Dot11ac;
    fmt.bw = vht.bw; fmt.mcs = vht.mcs; fmt.n_sts = vht.n_sts;
    fmt.n_ltf = (fmt.n_sts == 1) ? 1 : (fmt.n_sts == 2 ? 2 : 4);
    fmt.short_gi = vht.short_gi; fmt.ldpc = vht.ldpc; fmt.ldpc_extra_sym = vht.ldpc_extra_sym;
    fmt.pre_fec_factor = 4; fmt.psdu_bytes = 0;
    if (lsig_dec.valid) {
        fmt.expected_data_syms = recover_ppdu_num_data_syms(
            WifiStandard::Dot11ac, lsig_dec.length_bytes, fmt.n_ltf, fmt.short_gi,
            vht.sgi_disambig, 0);
    }
    fmt.sig_crc_ok = lsig_dec.valid && vht.valid;
    fmt.xltf_start = ctx.sync.lsig_start + 4 * ctx.sym_len_long;
    fmt.data_start = fmt.xltf_start + (fmt.n_ltf + 1) * ctx.sym_len_long;
}

Result<void> probe_post_lsig_headers(SigDecodeCtx& ctx, const ParameterMap& params,
                                     const DecodedLsig& lsig_dec, std::span<const ComplexF> lsig_eq,
                                     DetectedPpduFormat& fmt) {
    const std::size_t sym1_pos = ctx.sync.lsig_start + ctx.sym_len_long;
    const std::size_t sym2_pos = ctx.sync.lsig_start + 2 * ctx.sym_len_long;
    const std::size_t sym3_pos = ctx.sync.lsig_start + 3 * ctx.sym_len_long;
    const std::size_t sym4_pos = ctx.sync.lsig_start + 4 * ctx.sym_len_long;
    if (sym1_pos + ctx.sym_len_long > ctx.sync.pkt_len) return {};
    auto eq1 = equalize_sig_tones(ctx, sym1_pos, ctx.leg_data48, 52.0);
    if (!eq1) return {};
    double rlsig_num = 0.0, rlsig_e1 = 0.0, rlsig_e2 = 0.0;
    for (std::size_t i = 0; i < 48; ++i) {
        rlsig_num += static_cast<double>(lsig_eq[i].real() * (*eq1)[i].real() +
                                         lsig_eq[i].imag() * (*eq1)[i].imag());
        rlsig_e1 += static_cast<double>(std::norm(lsig_eq[i]));
        rlsig_e2 += static_cast<double>(std::norm((*eq1)[i]));
    }
    const double rlsig_corr = rlsig_num / std::sqrt(std::max(1.0e-18, rlsig_e1 * rlsig_e2));
    if (rlsig_corr > 0.85) {
        auto reject_he_eht = [&]() {
            fmt.std = (lsig_dec.valid && (lsig_dec.length_bytes % 3) == 0)
                          ? WifiStandard::Dot11be : WifiStandard::Dot11ax;
            fmt.sig_crc_ok = false;
        };
        if (sym3_pos + ctx.sym_len_long > ctx.sync.pkt_len) { reject_he_eht(); return {}; }
        estimate_he_eht_edge_subcarriers(ctx, sym1_pos);
        std::vector<std::uint8_t> sig104;
        if (!collect_sig52_coded_bits(ctx, sym2_pos, 2, false, sig104)) { reject_he_eht(); return {}; }
        const auto dec52 = bcc_viterbi_decode_r12(sig104);
        if (sym4_pos + ctx.sym_len_long <= ctx.sync.pkt_len)
            try_decode_eht_format(ctx, lsig_dec, dec52, sym4_pos, fmt);
        if (fmt.xltf_start == 0) {
            if (auto r = try_decode_he_format(ctx, params, lsig_dec, dec52, sym4_pos, fmt); !r) return r;
        }
        if (fmt.xltf_start == 0) reject_he_eht();
        return {};
    }
    const bool allow_ht_vht = (!lsig_dec.valid || lsig_dec.rate_idx == 0);
    const bool sym1_strong_qbpsk = allow_ht_vht && (compute_qbpsk_axis_ratio(*eq1) > 2.0);
    if (sym2_pos + ctx.sym_len_long > ctx.sync.pkt_len) {
        if (sym1_strong_qbpsk) { fmt.std = WifiStandard::Dot11n; fmt.sig_crc_ok = false; }
        return {};
    }
    auto eq2 = equalize_sig_tones(ctx, sym2_pos, ctx.leg_data48, 52.0);
    if (!eq2) {
        if (sym1_strong_qbpsk) { fmt.std = WifiStandard::Dot11n; fmt.sig_crc_ok = false; }
        return {};
    }
    if (allow_ht_vht && (compute_qbpsk_axis_ratio(*eq2) > 2.0 || sym1_strong_qbpsk)) {
        const bool sym1_qbpsk = compute_qbpsk_axis_ratio(*eq1) > 1.5;
        try_decode_ht_or_vht_format(ctx, lsig_dec, *eq1, *eq2, sym1_qbpsk, fmt);
        if (fmt.xltf_start == 0) {
            fmt.std = sym1_qbpsk ? WifiStandard::Dot11n : WifiStandard::Dot11ac;
            fmt.sig_crc_ok = false;
        }
    }
    return {};
}

} // namespace

Result<DetectedPpduFormat> detect_and_decode_sig_headers(
    SyncAndLsigState& sync, const ParameterMap& params, WifiBandwidth bw_hint,
    std::size_t n_fft, dsp::IFftBackend& fft) {
    SigDecodeCtx ctx{sync, fft, n_fft, n_fft / 4, n_fft + (n_fft / 4),
                     std::max(1, static_cast<int>(bw_hint) / 20), {}, {}};
    std::size_t d48 = 0, d52 = 0;
    for (int k = -28; k <= 28; ++k) {
        if (k == 0 || k == -21 || k == -7 || k == 7 || k == 21) continue;
        ctx.sig_data52[d52++] = k;
        if (k >= -26 && k <= 26) ctx.leg_data48[d48++] = k;
    }

    auto lsig_eq = equalize_sig_tones(ctx, sync.lsig_start, ctx.leg_data48, 52.0);
    if (!lsig_eq) return std::unexpected(lsig_eq.error());
    const auto lsig_dec =
        decode_lsig_bits(bcc_viterbi_decode_r12(slice_and_deinterleave_sig(*lsig_eq, false)));

    DetectedPpduFormat fmt;
    fmt.bw = bw_hint;
    fmt.mcs = lsig_dec.valid ? lsig_dec.rate_idx : 0;
    fmt.sig_crc_ok = lsig_dec.valid;
    fmt.psdu_bytes = lsig_dec.valid ? lsig_dec.length_bytes : 0;
    fmt.data_start = sync.lsig_start + ctx.sym_len_long;

    WifiStandard requested_std = WifiStandard::Auto;
    for (std::string_view key : {"std", "mode"}) {
        if (requested_std != WifiStandard::Auto) break;
        if (auto v = find_rx_alias(params, key, "")) {
            if (auto p = parse_wifi_standard(*v); p && *p != WifiStandard::Auto) requested_std = *p;
        }
    }
    if (auto pr = probe_post_lsig_headers(ctx, params, lsig_dec, *lsig_eq, fmt); !pr) {
        return std::unexpected(pr.error());
    }
    if (requested_std != WifiStandard::Auto && fmt.std != requested_std) {
        return make_error(ErrorCode::InvalidArgument,
                          "Detected Wi-Fi PPDU standard (" + wifi_standard_to_string(fmt.std) +
                              ") does not match requested std (" +
                              wifi_standard_to_string(requested_std) + ")");
    }
    if (fmt.std == WifiStandard::Dot11ag && fmt.sig_crc_ok && fmt.psdu_bytes > 0) {
        static constexpr std::array<std::size_t, 8> kLegacyNdbps{{24, 36, 48, 72, 96, 144, 192, 216}};
        const std::size_t n_dbps = kLegacyNdbps[static_cast<std::size_t>(std::clamp(fmt.mcs, 0, 7))];
        fmt.expected_data_syms =
            std::max<std::size_t>(1, (16 + 8 * fmt.psdu_bytes + 6 + n_dbps - 1) / n_dbps);
    }
    return fmt;
}

} // namespace astrolabe::standards::wifi::rx_detail
