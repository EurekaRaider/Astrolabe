/*
 * Astrolabe External C-ABI Standard Plugin Sample: IEEE 802.15.4 Zigbee (2.4 GHz O-QPSK)
 * Pure C11 O-QPSK DSSS synchronizer, anti-aliasing resampler, PN32 correlator & chip EVM.
 */
#include "zigbee_dsp.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* IEEE 802.15.4-2020 §12.3.3 Table 12-1: 16 32-chip PN sequences precomputed as {-1, +1} */
static const int8_t kZigbeePn32Sign[16][32] = {
    { 1, 1,-1, 1, 1,-1,-1, 1, 1, 1,-1,-1,-1,-1, 1, 1,-1, 1,-1, 1,-1,-1, 1,-1,-1,-1, 1,-1, 1, 1, 1,-1},
    { 1, 1, 1,-1, 1, 1,-1, 1, 1,-1,-1, 1, 1, 1,-1,-1,-1,-1, 1, 1,-1, 1,-1, 1,-1,-1, 1,-1,-1,-1, 1,-1},
    {-1,-1, 1,-1, 1, 1, 1,-1, 1, 1,-1, 1, 1,-1,-1, 1, 1, 1,-1,-1,-1,-1, 1, 1,-1, 1,-1, 1,-1,-1, 1,-1},
    {-1,-1, 1,-1,-1,-1, 1,-1, 1, 1, 1,-1, 1, 1,-1, 1, 1,-1,-1, 1, 1, 1,-1,-1,-1,-1, 1, 1,-1, 1,-1, 1},
    {-1, 1,-1, 1,-1,-1, 1,-1,-1,-1, 1,-1, 1, 1, 1,-1, 1, 1,-1, 1, 1,-1,-1, 1, 1, 1,-1,-1,-1,-1, 1, 1},
    {-1,-1, 1, 1,-1, 1,-1, 1,-1,-1, 1,-1,-1,-1, 1,-1, 1, 1, 1,-1, 1, 1,-1, 1, 1,-1,-1, 1, 1, 1,-1,-1},
    { 1, 1,-1,-1,-1,-1, 1, 1,-1, 1,-1, 1,-1,-1, 1,-1,-1,-1, 1,-1, 1, 1, 1,-1, 1, 1,-1, 1, 1,-1,-1, 1},
    { 1,-1,-1, 1, 1, 1,-1,-1,-1,-1, 1, 1,-1, 1,-1, 1,-1,-1, 1,-1,-1,-1, 1,-1, 1, 1, 1,-1, 1, 1,-1, 1},
    { 1,-1,-1,-1, 1, 1,-1,-1, 1,-1,-1, 1,-1, 1, 1,-1,-1,-1,-1,-1,-1, 1, 1, 1,-1, 1, 1, 1, 1,-1, 1, 1},
    { 1,-1, 1, 1, 1,-1,-1,-1, 1, 1,-1,-1, 1,-1,-1, 1,-1, 1, 1,-1,-1,-1,-1,-1,-1, 1, 1, 1,-1, 1, 1, 1},
    {-1, 1, 1, 1, 1,-1, 1, 1, 1,-1,-1,-1, 1, 1,-1,-1, 1,-1,-1, 1,-1, 1, 1,-1,-1,-1,-1,-1,-1, 1, 1, 1},
    {-1, 1, 1, 1,-1, 1, 1, 1, 1,-1, 1, 1, 1,-1,-1,-1, 1, 1,-1,-1, 1,-1,-1, 1,-1, 1, 1,-1,-1,-1,-1,-1},
    {-1,-1,-1,-1,-1, 1, 1, 1,-1, 1, 1, 1, 1,-1, 1, 1, 1,-1,-1,-1, 1, 1,-1,-1, 1,-1,-1, 1,-1, 1, 1,-1},
    {-1, 1, 1,-1,-1,-1,-1,-1,-1, 1, 1, 1,-1, 1, 1, 1, 1,-1, 1, 1, 1,-1,-1,-1, 1, 1,-1,-1, 1,-1,-1, 1},
    { 1,-1,-1, 1,-1, 1, 1,-1,-1,-1,-1,-1,-1, 1, 1, 1,-1, 1, 1, 1, 1,-1, 1, 1, 1,-1,-1,-1, 1, 1,-1,-1},
    { 1, 1,-1,-1, 1,-1,-1, 1,-1, 1, 1,-1,-1,-1,-1,-1,-1, 1, 1, 1,-1, 1, 1, 1, 1,-1, 1, 1, 1,-1,-1,-1},
};

static const double kHalfSine8[8] = {
    0.19509032201612825, 0.55557023301960218, 0.83146961230254524, 0.98078528040323043,
    0.98078528040323043, 0.83146961230254524, 0.55557023301960218, 0.19509032201612825,
};

static float* build_antialias_filtered_iq(const float* iq_act, size_t n_act, double fs_hz) {
    if (fs_hz <= 1.05 * ZIGB_GRID_FS_HZ || n_act < 32u) return NULL;
    const double ratio = fs_hz / ZIGB_GRID_FS_HZ;
    int ntaps = 2 * (int)ceil(4.0 * ratio) + 1;
    if (ntaps < 31) ntaps = 31;
    if (ntaps > 255) ntaps = 255;
    const int half = ntaps / 2;
    double taps[255];
    const double fc = 0.42 / ratio;
    double sum = 0.0;
    for (int k = 0; k < ntaps; ++k) {
        const double x = (double)(k - half);
        const double sinc = (k == half) ? (2.0 * fc) : (sin(2.0 * M_PI * fc * x) / (M_PI * x));
        const double w_arg = 2.0 * M_PI * (double)k / (double)(ntaps - 1);
        taps[k] = sinc * (0.42 - 0.50 * cos(w_arg) + 0.08 * cos(2.0 * w_arg));
        sum += taps[k];
    }
    for (int k = 0; k < ntaps; ++k) taps[k] /= (sum > 1.0e-12 ? sum : 1.0);

    float* out = (float*)malloc(2u * n_act * sizeof(float));
    if (!out) return NULL;
    for (size_t i = 0; i < n_act; ++i) {
        double ar = 0.0, ai = 0.0;
        for (int k = 0; k < ntaps; ++k) {
            ptrdiff_t idx = (ptrdiff_t)i + (ptrdiff_t)(k - half);
            if (idx < 0) idx = 0;
            if ((size_t)idx >= n_act) idx = (ptrdiff_t)(n_act - 1u);
            ar += taps[k] * (double)iq_act[2u * (size_t)idx];
            ai += taps[k] * (double)iq_act[2u * (size_t)idx + 1u];
        }
        out[2u * i] = (float)ar;
        out[2u * i + 1u] = (float)ai;
    }
    return out;
}

static size_t resample_to_grid(const float* iq_act,
                               size_t n_act,
                               double fs_hz,
                               double rms_amp,
                               double start_offset_grid,
                               size_t max_grid_out,
                               double* out_grid) {
    if (n_act < 3u || max_grid_out == 0u) return 0u;
    const double step = fs_hz / ZIGB_GRID_FS_HZ;
    const double start_in = start_offset_grid * step;
    if (start_in >= (double)(n_act - 2u)) return 0u;
    size_t n_grid = (size_t)floor(((double)(n_act - 1u) - start_in) / step);
    if (n_grid > max_grid_out) n_grid = max_grid_out;
    const double inv_rms = 1.0 / (rms_amp > 1.0e-20 ? rms_amp : 1.0e-20);

    for (size_t g = 0; g < n_grid; ++g) {
        const double pos = start_in + (double)g * step;
        const ptrdiff_t i1 = (ptrdiff_t)floor(pos);
        const double t = pos - (double)i1;
        const double t2 = t * t;
        const double t3 = t2 * t;
        const double ws[4] = {-0.5 * t3 + t2 - 0.5 * t, 1.5 * t3 - 2.5 * t2 + 1.0,
                              -1.5 * t3 + 2.0 * t2 + 0.5 * t, 0.5 * t3 - 0.5 * t2};
        double acc_re = 0.0, acc_im = 0.0;
        for (int k = 0; k < 4; ++k) {
            ptrdiff_t idx = i1 + (ptrdiff_t)(k - 1);
            if (idx < 0) idx = 0;
            if ((size_t)idx >= n_act) idx = (ptrdiff_t)(n_act - 1u);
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

static void derotate_and_match_filter(const double* grid,
                                      size_t len,
                                      double cfo_hz,
                                      double* out_derot,
                                      double* out_mf) {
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

static int despread_symbol_mf(const double* mf,
                              size_t base,
                              double* out_norm_corr,
                              double* out_h_re,
                              double* out_h_im) {
    int best_sym = 0;
    double best_mag2 = -1.0, best_re = 0.0, best_im = 0.0, sym_pwr = 0.0;
    for (size_t m = 0; m < 16u; ++m) {
        const size_t u = base + ZIGB_GRID_2TC * m, v = u + ZIGB_GRID_TC;
        sym_pwr += mf[2u * u] * mf[2u * u] + mf[2u * u + 1u] * mf[2u * u + 1u] +
                   mf[2u * v] * mf[2u * v] + mf[2u * v + 1u] * mf[2u * v + 1u];
    }
    for (int s = 0; s < 16; ++s) {
        const int8_t* pn = kZigbeePn32Sign[s];
        double acc_re = 0.0, acc_im = 0.0;
        for (size_t m = 0; m < 16u; ++m) {
            const double a = (double)pn[2u * m], b = (double)pn[2u * m + 1u];
            const size_t u = base + ZIGB_GRID_2TC * m, v = u + ZIGB_GRID_TC;
            acc_re += a * mf[2u * u] + b * mf[2u * v + 1u];
            acc_im += a * mf[2u * u + 1u] - b * mf[2u * v];
        }
        const double mag2 = acc_re * acc_re + acc_im * acc_im;
        if (mag2 > best_mag2) {
            best_mag2 = mag2;
            best_sym = s;
            best_re = acc_re;
            best_im = acc_im;
        }
    }
    if (out_norm_corr) {
        const double den = sqrt(32.0 * (sym_pwr > 1.0e-20 ? sym_pwr : 1.0e-20));
        *out_norm_corr = sqrt(best_mag2 > 0.0 ? best_mag2 : 0.0) / den;
    }
    if (out_h_re) *out_h_re = best_re / 32.0;
    if (out_h_im) *out_h_im = best_im / 32.0;
    return best_sym;
}

static double avg_despread_score(const double* mf, size_t mf_lim, size_t idx0, size_t max_syms) {
    double sum_corr = 0.0;
    size_t cnt = 0u;
    for (size_t b = idx0; b + ZIGB_GRID_SYM + ZIGB_GRID_TC <= mf_lim && cnt < max_syms;
         b += ZIGB_GRID_SYM) {
        double pm = 0.0;
        const int s = despread_symbol_mf(mf, b, &pm, NULL, NULL);
        if (cnt == 0u && s == 0) pm *= 1.002;
        sum_corr += pm;
        ++cnt;
    }
    return (cnt > 0u) ? (sum_corr / (double)cnt) : 0.0;
}

static double score_cfo_and_timing(const double* grid,
                                   size_t n_sync,
                                   double cfo_hz,
                                   double* derot_buf,
                                   double* mf_buf,
                                   size_t* out_idx0) {
    derotate_and_match_filter(grid, n_sync, cfo_hz, derot_buf, mf_buf);
    const size_t mf_lim = n_sync - ZIGB_GRID_2TC + 1u;
    double best_score = -1.0;
    size_t best_idx = 0u;
    for (size_t pass = 0; pass < 2u; ++pass) {
        const size_t lo = (pass == 0u) ? 0u : ((best_idx > 0u) ? best_idx - 1u : 0u);
        const size_t hi = (pass == 0u)
                              ? (ZIGB_GRID_SYM - 1u)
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

static double refine_cfo_and_phase(const double* grid,
                                   size_t n_grid,
                                   double init_cfo_hz,
                                   double* derot_buf,
                                   double* mf_buf,
                                   int* syms_out,
                                   size_t* out_n_syms,
                                   double* out_theta_rad) {
    double cfo_hz = init_cfo_hz;
    const size_t mf_lim = n_grid - ZIGB_GRID_2TC + 1u;
    size_t n_syms = 0u;
    for (size_t b = 0u; b + ZIGB_GRID_SYM <= n_grid && b + 120u + ZIGB_GRID_TC < mf_lim;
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

static double compute_oqpsk_chip_evm(const double* mf_buf,
                                     size_t n_grid,
                                     const int* syms,
                                     size_t n_syms,
                                     double theta_rad) {
    const double cos_t = cos(theta_rad), sin_t = sin(theta_rad);
    const size_t mf_lim = n_grid - ZIGB_GRID_2TC + 1u;
    // IEEE Std 802.15.4-2020 §10.3.4 / §12.3.8: measure RMS EVM over 1000 chips (500 I/Q pairs).
    double proj_sum = 0.0, mag2_sum = 0.0;
    size_t pair_cnt = 0u;
    for (size_t n = 0; n < n_syms && pair_cnt < 500u; ++n) {
        const size_t base = n * ZIGB_GRID_SYM;
        const int8_t* pn = kZigbeePn32Sign[syms[n]];
        for (size_t m = 0; m < 16u && pair_cnt < 500u; ++m) {
            const size_t u = base + ZIGB_GRID_2TC * m, v = u + ZIGB_GRID_TC;
            if (v >= mf_lim) break;
            const double i_chip = mf_buf[2u * u] * cos_t + mf_buf[2u * u + 1u] * sin_t;
            const double q_chip = -mf_buf[2u * v] * sin_t + mf_buf[2u * v + 1u] * cos_t;
            proj_sum += i_chip * (double)pn[2u * m] + q_chip * (double)pn[2u * m + 1u];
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

static double find_coarse_sync(const float* iq_src,
                               size_t n_act,
                               double fs_hz,
                               double rms_amp,
                               double lag1_cfo_hz,
                               size_t n_grid,
                               size_t cap_grid,
                               double* grid,
                               double* derot,
                               double* mf,
                               double* out_cfo_hz,
                               double* out_frac_off) {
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
    double best_off = (double)best_idx0, best_f_sc = best_sc;
    const size_t max_frac_lim = 8u * ZIGB_GRID_SYM + ZIGB_GRID_2TC;
    const size_t frac_lim = (max_frac_lim < cap_grid) ? max_frac_lim : cap_grid;
    for (int f = -3; f <= 3; ++f) {
        const double cand_off = (double)best_idx0 + 0.125 * (double)f;
        if (cand_off < 0.0) continue;
        const size_t ng = resample_to_grid(iq_src, n_act, fs_hz, rms_amp, cand_off, frac_lim, grid);
        if (ng < ZIGB_GRID_SYM + ZIGB_GRID_2TC) continue;
        derotate_and_match_filter(grid, ng, coarse_cfo_hz, derot, mf);
        const double avg = avg_despread_score(mf, ng - ZIGB_GRID_2TC + 1u, 0u, 8u);
        if (avg > best_f_sc) {
            best_f_sc = avg;
            best_off = cand_off;
        }
    }
    *out_cfo_hz = coarse_cfo_hz;
    *out_frac_off = best_off;
    return best_f_sc;
}

int zigbee_analyze_oqpsk_dsss(const float* iq_act,
                              size_t n_act,
                              double fs_hz,
                              double rms_amp,
                              double lag1_cfo_hz,
                              double* out_cfo_hz,
                              double* out_evm_pct,
                              int* out_dsss_valid) {
    *out_dsss_valid = 0;
    const double max_in_d = ceil(((double)ZIGB_MAX_GRID_SAMPS + 32.0) * (fs_hz / ZIGB_GRID_FS_HZ)) + 32.0;
    if ((double)n_act > max_in_d && max_in_d > 64.0) {
        n_act = (size_t)max_in_d;
    }
    const double raw_grid_d = fmin((double)ZIGB_MAX_GRID_SAMPS,
                                   ceil((double)n_act * (ZIGB_GRID_FS_HZ / fs_hz)) + 16.0);
    const size_t cap_grid = (raw_grid_d > 0.0) ? (size_t)raw_grid_d : 0u;
    if (cap_grid < 2u * ZIGB_GRID_SYM) {
        *out_evm_pct = 100.0;
        return 1;
    }

    float* aa_iq = build_antialias_filtered_iq(iq_act, n_act, fs_hz);
    const float* iq_src = aa_iq ? aa_iq : iq_act;
    const size_t max_syms = cap_grid / ZIGB_GRID_SYM + 2u;
    double* work = (double*)malloc(3u * 2u * cap_grid * sizeof(double));
    int* syms = (int*)malloc(max_syms * sizeof(int));
    if (!work || !syms) {
        free(aa_iq);
        free(work);
        free(syms);
        return -2;
    }
    double* grid = work;
    double* derot = work + 2u * cap_grid;
    double* mf = work + 4u * cap_grid;

    const size_t n_grid = resample_to_grid(iq_src, n_act, fs_hz, rms_amp, 0.0, cap_grid, grid);
    if (n_grid >= 2u * ZIGB_GRID_SYM) {
        double coarse_cfo_hz = lag1_cfo_hz, best_frac = 0.0;
        const double pn_corr = find_coarse_sync(iq_src, n_act, fs_hz, rms_amp, lag1_cfo_hz, n_grid,
                                                cap_grid, grid, derot, mf, &coarse_cfo_hz,
                                                &best_frac);
        const size_t n_aligned =
            resample_to_grid(iq_src, n_act, fs_hz, rms_amp, best_frac, cap_grid, grid);
        if (pn_corr >= 0.55 && n_aligned >= ZIGB_GRID_SYM + ZIGB_GRID_2TC) {
            size_t n_syms = 0u;
            double theta_rad = 0.0;
            *out_cfo_hz = refine_cfo_and_phase(grid, n_aligned, coarse_cfo_hz, derot, mf, syms,
                                               &n_syms, &theta_rad);
            *out_evm_pct = compute_oqpsk_chip_evm(mf, n_aligned, syms, n_syms, theta_rad);
            *out_dsss_valid = (n_syms >= 2u) ? 1 : 0;
        } else {
            *out_evm_pct = 100.0;
        }
    } else {
        *out_evm_pct = 100.0;
    }
    free(aa_iq);
    free(work);
    free(syms);
    return 1;
}
