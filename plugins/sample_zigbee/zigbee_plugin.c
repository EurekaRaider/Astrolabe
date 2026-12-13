/*
 * Astrolabe External C-ABI Standard Plugin Sample: IEEE 802.15.4 Zigbee (2.4 GHz O-QPSK)
 * Standalone C11 shared library (.dylib / .so / .dll) with zero C++ runtime dependencies.
 */
#include <astrolabe/plugin/plugin_abi.h>

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define ZIGB_GRID_FS_HZ 8.0e6
#define ZIGB_SYM_DUR_S 16.0e-6
#define ZIGB_GRID_TC 4u
#define ZIGB_GRID_2TC 8u
#define ZIGB_GRID_SYM 128u
#define ZIGB_MAX_GRID_SAMPS 36864u

/* IEEE 802.15.4-2020 §12.3.3 Table 12-1: 16 32-chip PN sequences (c0..c31) for 2450 MHz O-QPSK */
static const char* const kZigbeePn32[16] = {
    "11011001110000110101001000101110", "11101101100111000011010100100010",
    "00101110110110011100001101010010", "00100010111011011001110000110101",
    "01010010001011101101100111000011", "00110101001000101110110110011100",
    "11000011010100100010111011011001", "10011100001101010010001011101101",
    "10001100100101100000011101111011", "10111000110010010110000001110111",
    "01111011100011001001011000000111", "01110111101110001100100101100000",
    "00000111011110111000110010010110", "01100000011101111011100011001001",
    "10010110000001110111101110001100", "11001001011000000111011110111000",
};

static const double kHalfSine8[8] = {
    0.19509032201612825, 0.55557023301960218, 0.83146961230254524, 0.98078528040323043,
    0.98078528040323043, 0.83146961230254524, 0.55557023301960218, 0.19509032201612825,
};

typedef struct ZigbeeGateStats {
    size_t start, count;
    double rms_amp, rms_dbm, peak_dbm;
} ZigbeeGateStats;

static inline double pn_sign(int sym, size_t chip_idx) { return (kZigbeePn32[sym][chip_idx] == '1') ? 1.0 : -1.0; }
static inline double iq_pow_mw(const float* iq, size_t idx) {
    const double re = (double)iq[2u * idx], im = (double)iq[2u * idx + 1u];
    return re * re + im * im;
}

static int parse_kv_double(const char* params_kv, const char* key, double* out_val) {
    if (!params_kv || !key || !out_val) return 0;
    const size_t klen = strlen(key);
    for (const char* p = params_kv; *p != '\0';) {
        const char* semi = strchr(p, ';');
        const char* nl = strchr(p, '\n');
        const char* end = (nl && (!semi || nl < semi)) ? nl : semi;
        const size_t len = end ? (size_t)(end - p) : strlen(p);
        if (len > klen + 1u && len - (klen + 1u) < 64u &&
            strncmp(p, key, klen) == 0 && p[klen] == '=') {
            char buf[64];
            memcpy(buf, p + klen + 1u, len - (klen + 1u));
            buf[len - (klen + 1u)] = '\0';
            char* endptr = NULL;
            const double val = strtod(buf, &endptr);
            if (endptr != buf && *endptr == '\0' && isfinite(val)) {
                *out_val = val;
                return 1;
            }
        }
        if (!end) break;
        p = end + 1;
    }
    return 0;
}

static int scan_burst_envelope(const float* iq, size_t n, size_t win_len,
                               double* out_peak_mw, double* out_min_win_mw) {
    double peak_mw = 0.0, win_sum_mw = 0.0, min_win_mw = 1.0e300;
    for (size_t i = 0; i < n; ++i) {
        if (!isfinite(iq[2u * i]) || !isfinite(iq[2u * i + 1u])) return -2;
        const double p_mw = iq_pow_mw(iq, i);
        if (p_mw > peak_mw) peak_mw = p_mw;
        win_sum_mw += p_mw;
        if (i >= win_len) win_sum_mw -= iq_pow_mw(iq, i - win_len);
        if (i + 1u >= win_len && (win_sum_mw / (double)win_len) < min_win_mw) {
            min_win_mw = win_sum_mw / (double)win_len;
        }
    }
    *out_peak_mw = peak_mw;
    *out_min_win_mw = (n >= win_len) ? min_win_mw : peak_mw;
    return 0;
}

static void find_gated_bounds(const float* iq, size_t n, size_t smooth_len,
                              double thresh_mw, size_t* out_start, size_t* out_end) {
    double win_sum_mw = 0.0;
    size_t first = n, last = 0u;
    for (size_t i = 0; i < n; ++i) {
        win_sum_mw += iq_pow_mw(iq, i);
        if (i >= smooth_len) win_sum_mw -= iq_pow_mw(iq, i - smooth_len);
        const size_t cur_w = (i + 1u < smooth_len) ? (i + 1u) : smooth_len;
        if (win_sum_mw >= thresh_mw * (double)cur_w) {
            if (first == n) first = (i + 1u >= cur_w) ? (i + 1u - cur_w) : 0u;
            last = i;
        }
    }
    while (first < last && iq_pow_mw(iq, first) < thresh_mw) ++first;
    while (last > first && iq_pow_mw(iq, last) < thresh_mw) --last;
    *out_start = first;
    *out_end = last;
}

static int gate_active_burst(const float* iq, size_t n, double fs_hz, ZigbeeGateStats* out_gate) {
    size_t win_len = (size_t)llround(1.0e-6 * fs_hz);
    if (win_len < 8u) win_len = 8u;
    if (win_len > 64u) win_len = 64u;
    if (win_len > n / 2u) win_len = n / 2u;

    double all_peak_mw = 0.0, min_win_mw = 0.0;
    if (scan_burst_envelope(iq, n, win_len, &all_peak_mw, &min_win_mw) != 0) return -2;

    size_t start = 0u, end = n - 1u;
    if (all_peak_mw > 0.0 && min_win_mw < 0.05 * all_peak_mw) {
        size_t gs = n, ge = 0u;
        find_gated_bounds(iq, n, (win_len / 2u >= 1u) ? (win_len / 2u) : 1u,
                          0.10 * all_peak_mw, &gs, &ge);
        if (gs < n && ge >= gs && (ge - gs + 1u) >= 32u) {
            start = gs;
            end = ge;
        }
    }

    double sum_mw = 0.0, peak_mw = 0.0;
    for (size_t i = start; i <= end; ++i) {
        const double p_mw = iq_pow_mw(iq, i);
        sum_mw += p_mw;
        if (p_mw > peak_mw) peak_mw = p_mw;
    }
    const size_t count = end - start + 1u;
    const double safe_mean = (sum_mw / (double)count > 1.0e-20) ? (sum_mw / (double)count) : 1.0e-20;
    const double safe_peak = (peak_mw > 1.0e-20) ? peak_mw : 1.0e-20;
    *out_gate = (ZigbeeGateStats){start, count, sqrt(safe_mean), 10.0 * log10(safe_mean),
                                  10.0 * log10(safe_peak)};
    return 0;
}

static void analyze_cw_and_mod_var(const float* iq_act, size_t n_act, double fs_hz, double rms_amp,
                                   double* out_cfo_hz, double* out_evm_pct, double* out_dth_var) {
    double env_err_sq = 0.0, lag1_re = 0.0, lag1_im = 0.0;
    double dth_sum = 0.0, dth_sq_sum = 0.0, prev_re = 0.0, prev_im = 0.0;
    for (size_t i = 0; i < n_act; ++i) {
        const double re = (double)iq_act[2u * i] / rms_amp;
        const double im = (double)iq_act[2u * i + 1u] / rms_amp;
        const double dm = sqrt(re * re + im * im) - 1.0;
        env_err_sq += dm * dm;
        if (i > 0u) {
            const double d_re = re * prev_re + im * prev_im;
            const double d_im = im * prev_re - re * prev_im;
            lag1_re += d_re;
            lag1_im += d_im;
            const double dth_rad = atan2(d_im, d_re);
            dth_sum += dth_rad;
            dth_sq_sum += dth_rad * dth_rad;
        }
        prev_re = re;
        prev_im = im;
    }
    *out_evm_pct = sqrt(env_err_sq / (double)n_act) * 100.0;
    *out_cfo_hz =
        (lag1_re == 0.0 && lag1_im == 0.0) ? 0.0 : atan2(lag1_im, lag1_re) * (fs_hz / (2.0 * M_PI));
    const double inv_m = (n_act > 1u) ? (1.0 / (double)(n_act - 1u)) : 0.0;
    const double var_rad2 = dth_sq_sum * inv_m - (dth_sum * inv_m) * (dth_sum * inv_m);
    *out_dth_var = (var_rad2 > 0.0) ? var_rad2 : 0.0;
}

static size_t resample_to_grid(const float* iq_act, size_t n_act, double fs_hz, double rms_amp,
                               double start_offset_grid, double* out_grid) {
    const double step = fs_hz / ZIGB_GRID_FS_HZ, start_in = start_offset_grid * step;
    if (start_in >= (double)(n_act - 2u)) return 0u;
    size_t n_grid = (size_t)floor(((double)(n_act - 1u) - start_in) / step);
    if (n_grid > ZIGB_MAX_GRID_SAMPS) n_grid = ZIGB_MAX_GRID_SAMPS;
    const double inv_rms = 1.0 / (rms_amp > 1.0e-20 ? rms_amp : 1.0e-20);
    for (size_t g = 0; g < n_grid; ++g) {
        const double pos = start_in + (double)g * step;
        const long i1 = (long)floor(pos);
        const double t = pos - (double)i1, t2 = t * t, t3 = t2 * t;
        const double ws[4] = {-0.5 * t3 + t2 - 0.5 * t, 1.5 * t3 - 2.5 * t2 + 1.0,
                              -1.5 * t3 + 2.0 * t2 + 0.5 * t, 0.5 * t3 - 0.5 * t2};
        double acc_re = 0.0, acc_im = 0.0;
        for (int k = 0; k < 4; ++k) {
            long idx = i1 + (long)(k - 1);
            if (idx < 0) idx = 0;
            if ((size_t)idx >= n_act) idx = (long)(n_act - 1u);
            acc_re += ws[k] * (double)iq_act[2u * (size_t)idx];
            acc_im += ws[k] * (double)iq_act[2u * (size_t)idx + 1u];
        }
        out_grid[2u * g] = acc_re * inv_rms;
        out_grid[2u * g + 1u] = acc_im * inv_rms;
    }
    return n_grid;
}

static int estimate_shr_autocorr_cfo(const double* grid, size_t n_grid, double* out_cfo_hz) {
    if (n_grid < 2u * ZIGB_GRID_SYM) return 0;
    const size_t lim = (n_grid < 8u * ZIGB_GRID_SYM) ? n_grid : (8u * ZIGB_GRID_SYM);
    double r_re = 0.0, r_im = 0.0, e_a = 0.0, e_b = 0.0;
    for (size_t i = ZIGB_GRID_SYM; i < lim; ++i) {
        const double ar = grid[2u * i], ai = grid[2u * i + 1u];
        const double br = grid[2u * (i - ZIGB_GRID_SYM)], bi = grid[2u * (i - ZIGB_GRID_SYM) + 1u];
        r_re += ar * br + ai * bi;
        r_im += ai * br - ar * bi;
        e_a += ar * ar + ai * ai;
        e_b += br * br + bi * bi;
    }
    const double denom = sqrt(e_a * e_b);
    if (denom <= 1.0e-15 || (sqrt(r_re * r_re + r_im * r_im) / denom) <= 0.70) return 0;
    *out_cfo_hz = atan2(r_im, r_re) / (2.0 * M_PI * ZIGB_SYM_DUR_S);
    return 1;
}

static void derotate_and_match_filter(const double* grid, size_t len, double cfo_hz,
                                      double* out_derot, double* out_mf) {
    const double dphi_rad = -2.0 * M_PI * cfo_hz / ZIGB_GRID_FS_HZ;
    const double step_re = cos(dphi_rad), step_im = sin(dphi_rad);
    for (size_t base = 0; base < len; base += 256u) {
        double ore = cos(dphi_rad * (double)base), oim = sin(dphi_rad * (double)base);
        const size_t end = (base + 256u < len) ? (base + 256u) : len;
        for (size_t i = base; i < end; ++i) {
            const double gr = grid[2u * i], gi = grid[2u * i + 1u];
            out_derot[2u * i] = gr * ore - gi * oim;
            out_derot[2u * i + 1u] = gr * oim + gi * ore;
            const double nre = ore * step_re - oim * step_im;
            oim = ore * step_im + oim * step_re;
            ore = nre;
        }
    }
    if (len < ZIGB_GRID_2TC) return;
    for (size_t i = 0; i <= len - ZIGB_GRID_2TC; ++i) {
        double sr = 0.0, si = 0.0;
        for (size_t k = 0; k < ZIGB_GRID_2TC; ++k) {
            sr += out_derot[2u * (i + k)] * kHalfSine8[k];
            si += out_derot[2u * (i + k) + 1u] * kHalfSine8[k];
        }
        out_mf[2u * i] = 0.25 * sr;
        out_mf[2u * i + 1u] = 0.25 * si;
    }
}

static int despread_symbol_mf(const double* mf, size_t base, double* out_peak_mag,
                              double* out_h_re, double* out_h_im) {
    int best_sym = 0;
    double best_mag2 = -1.0, best_re = 0.0, best_im = 0.0;
    for (int s = 0; s < 16; ++s) {
        double acc_re = 0.0, acc_im = 0.0;
        for (size_t m = 0; m < 16u; ++m) {
            const double a = pn_sign(s, 2u * m), b = pn_sign(s, 2u * m + 1u);
            const size_t u = base + ZIGB_GRID_2TC * m, v = u + ZIGB_GRID_TC;
            acc_re += a * mf[2u * u] + b * mf[2u * v + 1u];
            acc_im += a * mf[2u * u + 1u] - b * mf[2u * v];
        }
        const double mag2 = acc_re * acc_re + acc_im * acc_im;
        if (mag2 > best_mag2) {
            best_mag2 = mag2; best_sym = s; best_re = acc_re; best_im = acc_im;
        }
    }
    if (out_peak_mag) *out_peak_mag = sqrt(best_mag2 > 0.0 ? best_mag2 : 0.0) / 32.0;
    if (out_h_re) *out_h_re = best_re / 32.0;
    if (out_h_im) *out_h_im = best_im / 32.0;
    return best_sym;
}

static double avg_despread_score(const double* mf, size_t mf_lim, size_t idx0, size_t max_syms) {
    double sum_mag = 0.0;
    size_t cnt = 0u;
    for (size_t b = idx0; b + ZIGB_GRID_SYM + ZIGB_GRID_TC <= mf_lim && cnt < max_syms;
         b += ZIGB_GRID_SYM) {
        double pm = 0.0;
        const int s = despread_symbol_mf(mf, b, &pm, NULL, NULL);
        if (cnt == 0u && s == 0) pm *= 1.002;
        sum_mag += pm;
        ++cnt;
    }
    return (cnt > 0u) ? (sum_mag / (double)cnt) : 0.0;
}

static double score_cfo_and_timing(const double* grid, size_t n_sync, double cfo_hz,
                                   double* derot_buf, double* mf_buf, size_t* out_idx0) {
    derotate_and_match_filter(grid, n_sync, cfo_hz, derot_buf, mf_buf);
    const size_t mf_lim = n_sync - ZIGB_GRID_2TC + 1u;
    double best_score = -1.0;
    size_t best_idx = 0u;
    for (size_t pass = 0; pass < 2u; ++pass) {
        const size_t lo = (pass == 0u) ? 0u : ((best_idx > 0u) ? best_idx - 1u : 0u);
        const size_t hi = (pass == 0u) ? (ZIGB_GRID_SYM - 1u)
                                       : ((best_idx + 1u < ZIGB_GRID_SYM) ? best_idx + 1u : best_idx);
        for (size_t idx = lo; idx <= hi; idx += (pass == 0u ? 2u : 1u)) {
            const double sc = avg_despread_score(mf_buf, mf_lim, idx, 16u);
            if (sc > best_score) {
                best_score = sc;
                best_idx = idx;
            }
        }
    }
    *out_idx0 = best_idx;
    return best_score;
}

static double refine_cfo_and_phase(const double* grid, size_t n_grid, double init_cfo_hz,
                                   double* derot_buf, double* mf_buf, int* syms_out,
                                   size_t* out_n_syms, double* out_theta_rad) {
    double cfo_hz = init_cfo_hz;
    const size_t mf_lim = n_grid - ZIGB_GRID_2TC + 1u;
    size_t n_syms = 0u;
    for (size_t b = 0u; b + ZIGB_GRID_SYM <= n_grid && b + 120u + ZIGB_GRID_TC <= mf_lim;
         b += ZIGB_GRID_SYM) {
        ++n_syms;
    }
    *out_n_syms = n_syms;
    if (n_syms == 0u) return cfo_hz;

    for (int pass = 0; pass < 3; ++pass) {
        derotate_and_match_filter(grid, n_grid, cfo_hz, derot_buf, mf_buf);
        double d_re = 0.0, d_im = 0.0, g_re = 0.0, g_im = 0.0, prev_hr = 0.0, prev_hi = 0.0;
        for (size_t n = 0; n < n_syms; ++n) {
            double hr = 0.0, hi = 0.0;
            syms_out[n] = despread_symbol_mf(mf_buf, n * ZIGB_GRID_SYM, NULL, &hr, &hi);
            g_re += hr;
            g_im += hi;
            if (n > 0u) {
                d_re += hr * prev_hr + hi * prev_hi;
                d_im += hi * prev_hr - hr * prev_hi;
            }
            prev_hr = hr;
            prev_hi = hi;
        }
        *out_theta_rad = atan2(g_im, g_re);
        if (pass < 2 && n_syms >= 2u && (d_re != 0.0 || d_im != 0.0)) {
            cfo_hz += atan2(d_im, d_re) / (2.0 * M_PI * ZIGB_SYM_DUR_S);
        }
    }
    return cfo_hz;
}

static double compute_oqpsk_chip_evm(const double* mf_buf, size_t n_grid, const int* syms,
                                     size_t n_syms, double theta_rad) {
    const double cos_t = cos(theta_rad), sin_t = sin(theta_rad);
    const size_t mf_lim = n_grid - ZIGB_GRID_2TC + 1u;
    double proj_sum = 0.0, mag2_sum = 0.0;
    size_t pair_cnt = 0u;
    for (size_t n = 0; n < n_syms; ++n) {
        const size_t base = n * ZIGB_GRID_SYM;
        const int s = syms[n];
        for (size_t m = 0; m < 16u; ++m) {
            const size_t u = base + ZIGB_GRID_2TC * m, v = u + ZIGB_GRID_TC;
            if (v >= mf_lim) break;
            const double i_chip = mf_buf[2u * u] * cos_t + mf_buf[2u * u + 1u] * sin_t;
            const double q_chip = -mf_buf[2u * v] * sin_t + mf_buf[2u * v + 1u] * cos_t;
            proj_sum += i_chip * pn_sign(s, 2u * m) + q_chip * pn_sign(s, 2u * m + 1u);
            mag2_sum += i_chip * i_chip + q_chip * q_chip;
            ++pair_cnt;
        }
    }
    if (pair_cnt == 0u || proj_sum <= 1.0e-12) return 100.0;
    const double a_hat = proj_sum / (2.0 * (double)pair_cnt);
    const double ref_e = 2.0 * a_hat * a_hat * (double)pair_cnt;
    const double err_e = mag2_sum - 2.0 * a_hat * proj_sum + ref_e;
    return sqrt((err_e > 0.0 ? err_e : 0.0) / ref_e) * 100.0;
}

static void find_coarse_sync(const float* iq_act, size_t n_act, double fs_hz, double rms_amp,
                             double lag1_cfo_hz, size_t n_grid, double* grid, double* derot,
                             double* mf, double* out_cfo_hz, double* out_frac_off) {
    double base_cfo_hz = lag1_cfo_hz;
    const int has_shr = estimate_shr_autocorr_cfo(grid, n_grid, &base_cfo_hz);
    const int k_max = has_shr ? 2 : 5;
    const double f_step_hz = has_shr ? 62500.0 : 15625.0;
    const size_t n_sync = (n_grid < 16u * ZIGB_GRID_SYM) ? n_grid : (16u * ZIGB_GRID_SYM);
    double best_sc = -1.0, coarse_cfo_hz = base_cfo_hz;
    size_t best_idx0 = 0u;
    for (int k = -k_max; k <= k_max; ++k) {
        size_t cand_idx = 0u;
        const double cand_cfo = base_cfo_hz + (double)k * f_step_hz;
        const double sc = score_cfo_and_timing(grid, n_sync, cand_cfo, derot, mf, &cand_idx);
        if (sc > best_sc) {
            best_sc = sc;
            coarse_cfo_hz = cand_cfo;
            best_idx0 = cand_idx;
        }
    }
    double best_off = (double)best_idx0, best_f_sc = -1.0;
    for (int f = -3; f <= 3; ++f) {
        const double cand_off = (double)best_idx0 + 0.125 * (double)f;
        if (cand_off < 0.0) continue;
        const size_t ng = resample_to_grid(iq_act, n_act, fs_hz, rms_amp, cand_off, grid);
        if (ng < ZIGB_GRID_SYM + ZIGB_GRID_2TC) continue;
        const size_t ns = (ng < 8u * ZIGB_GRID_SYM) ? ng : (8u * ZIGB_GRID_SYM);
        derotate_and_match_filter(grid, ns, coarse_cfo_hz, derot, mf);
        const double avg = avg_despread_score(mf, ns - ZIGB_GRID_2TC + 1u, 0u, 8u);
        if (avg > best_f_sc) {
            best_f_sc = avg;
            best_off = cand_off;
        }
    }
    *out_cfo_hz = coarse_cfo_hz;
    *out_frac_off = best_off;
}

static int analyze_oqpsk_dsss(const float* iq_act, size_t n_act, double fs_hz, double rms_amp,
                              double lag1_cfo_hz, double* out_cfo_hz, double* out_evm_pct) {
    const size_t max_syms = ZIGB_MAX_GRID_SAMPS / ZIGB_GRID_SYM + 2u;
    double* work = (double*)malloc(3u * 2u * ZIGB_MAX_GRID_SAMPS * sizeof(double));
    int* syms = (int*)malloc(max_syms * sizeof(int));
    if (!work || !syms) { free(work); free(syms); return -2; }
    double *grid = work, *derot = work + 2u * ZIGB_MAX_GRID_SAMPS;
    double *mf = work + 4u * ZIGB_MAX_GRID_SAMPS;
    const size_t n_grid = resample_to_grid(iq_act, n_act, fs_hz, rms_amp, 0.0, grid);
    if (n_grid >= 2u * ZIGB_GRID_SYM) {
        double coarse_cfo_hz = lag1_cfo_hz, best_frac = 0.0;
        find_coarse_sync(iq_act, n_act, fs_hz, rms_amp, lag1_cfo_hz, n_grid, grid, derot, mf,
                         &coarse_cfo_hz, &best_frac);
        const size_t n_aligned = resample_to_grid(iq_act, n_act, fs_hz, rms_amp, best_frac, grid);
        if (n_aligned >= ZIGB_GRID_SYM + ZIGB_GRID_2TC) {
            size_t n_syms = 0u;
            double theta_rad = 0.0;
            *out_cfo_hz = refine_cfo_and_phase(grid, n_aligned, coarse_cfo_hz, derot, mf, syms,
                                               &n_syms, &theta_rad);
            *out_evm_pct = compute_oqpsk_chip_evm(mf, n_aligned, syms, n_syms, theta_rad);
        }
    }
    free(work); free(syms);
    return 1;
}

static int32_t zigbee_analyze(const AstrolabeBurstViewC* burst, const char* params_kv,
                              AstrolabeMetricC* out_metrics, size_t max_metrics,
                              int32_t* out_pass) {
    if (!burst || !burst->iq_interleaved || burst->num_channels == 0u ||
        burst->samples_per_channel < 64u || !isfinite(burst->sample_rate_hz) ||
        burst->sample_rate_hz <= 0.0 || !out_metrics || max_metrics < 4u) {
        return -1;
    }
    double max_evm_limit_pct = 35.0, max_freq_limit_hz = 98000.0, req_mod_flag = 0.0;
    (void)parse_kv_double(params_kv, "max_evm_pct", &max_evm_limit_pct);
    (void)parse_kv_double(params_kv, "max_freq_err_hz", &max_freq_limit_hz);
    (void)parse_kv_double(params_kv, "require_mod", &req_mod_flag);

    ZigbeeGateStats gate;
    if (gate_active_burst(burst->iq_interleaved, burst->samples_per_channel,
                          burst->sample_rate_hz, &gate) != 0) {
        return -2;
    }
    const float* iq_act = burst->iq_interleaved + 2u * gate.start;
    double freq_err_hz = 0.0, evm_pct = 0.0, dth_var = 0.0;
    analyze_cw_and_mod_var(iq_act, gate.count, burst->sample_rate_hz, gate.rms_amp,
                           &freq_err_hz, &evm_pct, &dth_var);

    const int is_modulated = (gate.rms_dbm > -180.0 && dth_var > 1.0e-3) ? 1 : 0;
    if (is_modulated && burst->sample_rate_hz >= 2.0e6 &&
        (double)gate.count >= 2.0 * ZIGB_SYM_DUR_S * burst->sample_rate_hz) {
        if (analyze_oqpsk_dsss(iq_act, gate.count, burst->sample_rate_hz, gate.rms_amp,
                               freq_err_hz, &freq_err_hz, &evm_pct) < 0) {
            return -2;
        }
    }

    out_metrics[0] = (AstrolabeMetricC){"POWER_RMS", gate.rms_dbm, "dBm"};
    out_metrics[1] = (AstrolabeMetricC){"POWER_PEAK", gate.peak_dbm, "dBm"};
    out_metrics[2] = (AstrolabeMetricC){"FREQ_ERROR", freq_err_hz, "Hz"};
    out_metrics[3] = (AstrolabeMetricC){"EVM_RMS_PCT", evm_pct, "%"};

    const int mod_ok = (req_mod_flag <= 0.5) || (is_modulated != 0);
    if (out_pass) {
        *out_pass = (evm_pct <= max_evm_limit_pct && fabs(freq_err_hz) <= max_freq_limit_hz && mod_ok) ? 1 : 0;
    }
    return 4;
}

#ifdef _WIN32
#define ASTROLABE_PLUGIN_EXPORT __declspec(dllexport)
#else
#define ASTROLABE_PLUGIN_EXPORT __attribute__((visibility("default")))
#endif

ASTROLABE_PLUGIN_EXPORT int32_t astrolabe_plugin_init(
    uint32_t host_abi_version, AstrolabeRegisterPluginFn register_fn, void* host_ctx) {
    if (host_abi_version != ASTROLABE_PLUGIN_ABI_VERSION || !register_fn) return -1;
    static const AstrolabePluginDescriptorC kDesc = {
        ASTROLABE_PLUGIN_ABI_VERSION, "ZIGBEE", "ZIGB", "1.0.0", &zigbee_analyze,
        0.5, 2.0e6, 10.0, -20.0,
    };
    return register_fn(&kDesc, host_ctx);
}
