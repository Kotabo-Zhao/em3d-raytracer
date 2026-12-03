/* nr_phy_internal.h — 内部流水线模块接口 (nr_tx / nr_ce / nr_csi / lte_turbo <-> nr_phy) */
#ifndef EM3D_NR_PHY_INTERNAL_H
#define EM3D_NR_PHY_INTERNAL_H

#include <stdint.h>
#include "em3d/nr_phy.h"
#include "em3d/math3.h"

/* nr_tx.c: FFT, 速率匹配, 编码/调制辅助 */
void   nr_fft128_radix2(double *re, double *im, int inverse);
int    nr_rm_k0(int bg, int rv, int zc, int ncb);
void   nr_rate_match_cb(const uint8_t *d, int Ncb, int K, int Kp, int zc,
                        int bg, int rv, int E, int qm, uint8_t *out_e);
void   nr_rate_dematch_cb_accum(const float *llr_in, int E, int qm,
                                int Ncb, int K, int Kp, int zc, int bg, int rv,
                                float *cb_llr_accum);

/* nr_ce.c: 1D/2D 信道估计与 Jakes-Wiener 插值权重 */
double nr_bessel_j0(double x);
void   nr_compute_ce_interp_weights(int target_sc, int n_pil, const int *p_sc,
                                    double nvar_est, double tau_rms_norm,
                                    int *w_n_out, int pil_sc_out[12],
                                    float w_lmmse_out[12], float w_lin_out[12], float w_sinc_out[12]);
void   nr_ce_estimate_1d(int ce_mode, int n_sc, int n_pil, const int *p_sc,
                         const C2 *hp_raw, double nvar_est, double tau_rms_norm,
                         C2 *h_est_sc);

/* nr_csi.c: Hermitian Jacobi SVD & 2Tx/4Tx 3GPP Type I / LTE Householder PMI */
void   nr_hermitian_svd(const C2 *H, int n_rx, int n_lay, double *sig_out);
void   nr_pmi_codeword(int rank, int pmi, C2 W[4]);
int    nr_search_pmi(const float *hI, const float *hQ, int n_sc, int n_rx, int n_tx,
                     int rank, double nvar, float sinr_4_out[4], float *gain_db_out);
int    nr_search_pmi_4tx(int is_lte, const float *hI, const float *hQ, int n_sc, int n_rx,
                         int rank, double nvar, float sinr_4_out[4], float *gain_db_out);

/* lte_turbo.c: 3GPP TS 36.212 8-state Dual-RSC Turbo & 64-state TBCC WAVA */
uint16_t lte_crc16_rnti(const uint8_t *bits, int len, uint16_t rnti);
void     lte_tbcc_encode(const uint8_t *in_bits, int K, uint8_t *out3K);
void     lte_tbcc_viterbi_decode(const float *llr3K, int K, uint8_t *out_bits);
void     lte_turbo_pick_qpp(int K_req, int *K_out, int *f1_out, int *f2_out);
void     lte_turbo_encode_cb(const uint8_t *u_in, int K_eff, int K_qpp, int f1, int f2, uint8_t *cb_out);
void     lte_turbo_rm(const uint8_t *cb_buf, int K_eff, int K_qpp, int N_w, int rv, int E, uint8_t *out_e);
void     lte_turbo_dematch_accum(const float *llr_in, int E, int K_eff, int K_qpp, int N_w, int rv, float *cb_llr);
int      lte_turbo_decode_cb(const float *cb_llr, int K_eff, int K_qpp, int f1, int f2, int max_iter, uint8_t *u_hat);

#endif /* EM3D_NR_PHY_INTERNAL_H */
