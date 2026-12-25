/** @file ins_vel.c
 *
 * @brief Reduced variant of ins.c: velocity/attitude/IMU-bias error-state
 * Kalman filter without any position, see ins_vel.h.
 *
 * Strapdown, Phi/G, fusion pattern and sign conventions are those of ins.c
 * (error state = nominal - truth, residual z = h(nominal) - measurement,
 * correction state -= dx), with the position block removed and the Earth rate
 * and transport rate neglected.
 */

#include <math.h>
#include <string.h>
#include <stddef.h>

#include "ins_vel.h"
#include "geodetic_toolbox.h"
#include "sensor_defaults.h"
#include "linalg.h"
#include "kalman_udu.h"

#define N  INS_VEL_UNKNOWNS
#define NR 18 /* noise inputs: acc, gyr, acc-bias RW, gyr-bias RW, extra vel, extra rpy */

/* Baseline azimuth (yaw_baseline_body set): 1 = full Jacobian, the azimuth also
   corrects roll / pitch; 0 = yaw-only update (roll / pitch columns zeroed, as
   for the magnetometer), the predicted azimuth still uses the full geometry. */
#ifndef INS_VEL_BASELINE_TILT_UPDATE
#define INS_VEL_BASELINE_TILT_UPDATE 0
#endif

/* kalman_udu_predict() sizes its scratchpads from KALMAN_MAX_STATE_SIZE /
   KALMAN_MAX_NOISE_SIZE. When the build lowers them to save stack, make a
   too-small value a build error instead of an out-of-bounds write
   (same check as in ins.c). */
#ifdef KALMAN_MAX_STATE_SIZE
_Static_assert(KALMAN_MAX_STATE_SIZE >= N,
               "KALMAN_MAX_STATE_SIZE too small for INS_VEL_UNKNOWNS");
#endif
#ifdef KALMAN_MAX_NOISE_SIZE
_Static_assert(KALMAN_MAX_NOISE_SIZE >= NR,
               "KALMAN_MAX_NOISE_SIZE too small for the ins_vel noise inputs");
#endif

#define US_PER_MS  (1000LL)
#define US_PER_SEC (1000000LL)

/* Defaults: same values as the ins.c defaults of the same name. */
#define DEF_VEL_INIT_STDDEV_MPS   (1.0f)
#define DEF_RPY_INIT_STDDEV_RAD   (5.0f * (float)M_PI / 180.0f)
#define DEF_ACC_BIAS_INIT_STDDEV  (0.03f)
#define DEF_GYR_BIAS_INIT_STDDEV  (1.0f * (float)M_PI / 180.0f)
#define DEF_VEL_PRED_STDDEV       (0.0005f)
#define DEF_RPY_PRED_STDDEV       (0.001f)
#define DEF_ACC_BIAS_RW           (3e-5f)
#define DEF_GYR_BIAS_RW           INS_DEFAULT_GYR_BIAS_RW_RPS_SQRTS
#define DEF_ZERO_VEL_STDDEV       INS_DEFAULT_ZERO_VEL_STDDEV_MPS
#define DEF_ZERO_ROT_STDDEV       (0.5f * (float)M_PI / 180.0f)
#define DEF_KALMAN_DT_SEC         (1.0f / 20.0f)
#define DEF_MAX_PREDICTION_SEC    (0.5f)
#define DEF_MAG_MIN_DELAY_MS      (1000)
#define DEF_CHI2_GATE             (10.0f)
#define DEF_MAG_FIELD_TOLERANCE   INS_DEFAULT_MAG_FIELD_TOLERANCE
#define DEF_ACC_VRW               (350e-6f * INS_GRAVITY_NOMINAL)
#define DEF_ACC_PSD               (DEF_ACC_VRW * DEF_ACC_VRW)
#define DEF_GYR_PSD               (INS_DEFAULT_GYR_ARW_RPS_SQRTHZ * INS_DEFAULT_GYR_ARW_RPS_SQRTHZ)
#define DEF_MAG_VARIANCE          (INS_DEFAULT_MAG_STDDEV_UT * INS_DEFAULT_MAG_STDDEV_UT)

/* Two history entries further apart than this are not interpolated. */
#define MAX_INTERP_SPAN_US (4 * INS_VEL_HISTORY_DT_MS * US_PER_MS)

/* ============================================================================
 * Small helpers
 * ============================================================================ */

static inline float sq(float x) { return x * x; }

static inline float or_default(float v, float def) { return (v > 0.0f) ? v : def; }

/* Exact 0 is the "not set" sentinel of a zero-initialized struct, so exact
   comparison is intended here. */
static inline bool is_unset(float x)
{
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wfloat-equal"
    return x == 0.0f;
#pragma GCC diagnostic pop
}

static inline float time_diff_sec(ins_time_us_t later, ins_time_us_t earlier)
{
    return (float)(later - earlier) * (1.0f / (float)US_PER_SEC);
}

static inline bool vec3_finite(const float v[3])
{
    return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}

/* y = R * x, R column-major 3x3 */
static inline void mat3_mul_vec3(const float R[9], const float x[3], float y[3])
{
    for (int i = 0; i < 3; ++i)
    {
        y[i] = MAT_ELEM(R, i, 0, 3, 3) * x[0] + MAT_ELEM(R, i, 1, 3, 3) * x[1] +
               MAT_ELEM(R, i, 2, 3, 3) * x[2];
    }
}

/* y = R' * x */
static inline void mat3t_mul_vec3(const float R[9], const float x[3], float y[3])
{
    for (int i = 0; i < 3; ++i)
    {
        y[i] = MAT_ELEM(R, 0, i, 3, 3) * x[0] + MAT_ELEM(R, 1, i, 3, 3) * x[1] +
               MAT_ELEM(R, 2, i, 3, 3) * x[2];
    }
}

/* Diagonal element idx of P = U * diag(d) * U' */
static float cov_diag(const ins_vel_t* f, int idx)
{
    float s = f->d[idx];
    for (int k = idx + 1; k < N; ++k)
    {
        s += sq(MAT_ELEM(f->U, idx, k, N, N)) * f->d[k];
    }
    return s;
}

static void resolve_psd(const float in[3], float def, float out[3])
{
    for (int i = 0; i < 3; ++i) { out[i] = (in[i] > 0.0f) ? in[i] : def; }
}

/* ============================================================================
 * Error-state correction
 * ============================================================================ */

static void apply_correction(ins_vel_t* f, const float dx[N])
{
    int i;
    for (i = 0; i < 3; ++i)
    {
        f->state.vel_ned[i] -= dx[INS_VEL_IDX_VEL + i];
        f->state.acc_bias[i] -= dx[INS_VEL_IDX_ACC + i];
        f->state.gyr_bias[i] -= dx[INS_VEL_IDX_GYR + i];
    }

    float q_new[4];
    ins_quat_small_angle_correction(f->state.qbn, &dx[INS_VEL_IDX_RPY], q_new);
    memcpy(f->state.qbn, q_new, sizeof(q_new));
    ins_quat_to_rotmat(f->state.qbn, f->R_b_to_n);
}

/* ============================================================================
 * Strapdown and covariance prediction
 * ============================================================================ */

static void strapdown(ins_vel_t* f, const ins_vel_measurements_t* m)
{
    const float dt = m->strapdown_dt_sec;
    if (!(dt > 0.0f) || dt > f->cfg.max_prediction_time_sec) { return; }

    float omega[3], f_b[3];
    int   i;
    for (i = 0; i < 3; ++i)
    {
        omega[i] = m->gyr.data[i] - f->state.gyr_bias[i];
        f_b[i]   = m->acc.data[i] - f->state.acc_bias[i];
    }
    memcpy(f->last_omega_b_nb, omega, sizeof(omega));

    /* Velocity: attitude at the start of the interval plus the rotation
       correction 0.5 * omega x f_b * dt^2 (as ins_strapdown). */
    const float half_omega[3] = {0.5f * omega[0], 0.5f * omega[1], 0.5f * omega[2]};
    float       rot_corr[3];
    ins_cross(half_omega, f_b, rot_corr);

    float sf_b[3], dv[3], acc_meas_n[3];
    for (i = 0; i < 3; ++i) { sf_b[i] = f_b[i] * dt + rot_corr[i] * dt * dt; }
    mat3_mul_vec3(f->R_b_to_n, sf_b, dv);
    mat3_mul_vec3(f->R_b_to_n, f_b, acc_meas_n);

    for (i = 0; i < 3; ++i)
    {
        f->last_acc_n[i] = acc_meas_n[i] + f->gravity_n[i];
        f->state.vel_ned[i] += dv[i] + f->gravity_n[i] * dt;
    }

    float q_new[4];
    ins_quat_rotate(f->state.qbn, omega, dt, q_new);
    memcpy(f->state.qbn, q_new, sizeof(q_new));
    ins_quat_to_rotmat(f->state.qbn, f->R_b_to_n);

    memcpy(f->last_acc_meas, f_b, sizeof(f_b));
    f->last_acc_valid = true;
    resolve_psd(m->acc.Qll_diag, DEF_ACC_PSD, f->acc_psd);
    resolve_psd(m->gyr.Qll_diag, DEF_GYR_PSD, f->gyr_psd);
}

/* Phi and G of ins_compute_Phi / ins_predict without the position block. */
static void predict(ins_vel_t* f, float dt)
{
    const float* R = f->R_b_to_n;
    const float  zero[3] = {0.0f, 0.0f, 0.0f};
    float        f_n[3];
    int          i, j;

    mat3_mul_vec3(R, f->last_acc_valid ? f->last_acc_meas : zero, f_n);

    float Phi[N * N];
    mateye(Phi, N);

    /* velocity coupling to attitude: [f_n]_x * dt */
    MAT_ELEM(Phi, INS_VEL_IDX_VEL + 0, INS_VEL_IDX_RPY + 1, N, N) += +f_n[2] * dt;
    MAT_ELEM(Phi, INS_VEL_IDX_VEL + 0, INS_VEL_IDX_RPY + 2, N, N) += -f_n[1] * dt;
    MAT_ELEM(Phi, INS_VEL_IDX_VEL + 1, INS_VEL_IDX_RPY + 0, N, N) += -f_n[2] * dt;
    MAT_ELEM(Phi, INS_VEL_IDX_VEL + 1, INS_VEL_IDX_RPY + 2, N, N) += +f_n[0] * dt;
    MAT_ELEM(Phi, INS_VEL_IDX_VEL + 2, INS_VEL_IDX_RPY + 0, N, N) += +f_n[1] * dt;
    MAT_ELEM(Phi, INS_VEL_IDX_VEL + 2, INS_VEL_IDX_RPY + 1, N, N) += -f_n[0] * dt;

    /* bias couplings: -R * dt */
    for (i = 0; i < 3; ++i)
    {
        for (j = 0; j < 3; ++j)
        {
            MAT_ELEM(Phi, INS_VEL_IDX_VEL + i, INS_VEL_IDX_ACC + j, N, N) +=
                -MAT_ELEM(R, i, j, 3, 3) * dt;
            MAT_ELEM(Phi, INS_VEL_IDX_RPY + i, INS_VEL_IDX_GYR + j, N, N) +=
                -MAT_ELEM(R, i, j, 3, 3) * dt;
        }
    }

    /*        acc  gyr  aRW  gRW  xVel xRpy
     *   G = [ R    0    0    0    I    0 ]  VEL
     *       [ 0   -R    0    0    0    I ]  RPY
     *       [ 0    0    I    0    0    0 ]  ACC
     *       [ 0    0    0    I    0    0 ]  GYR      Q = PSD * dt per column */
    float G[N * NR];
    float Q[NR];
    memset(G, 0, sizeof(G));
    for (i = 0; i < 3; ++i)
    {
        for (j = 0; j < 3; ++j)
        {
            MAT_ELEM(G, INS_VEL_IDX_VEL + i, 0 + j, N, NR) = MAT_ELEM(R, i, j, 3, 3);
            MAT_ELEM(G, INS_VEL_IDX_RPY + i, 3 + j, N, NR) = -MAT_ELEM(R, i, j, 3, 3);
        }
        MAT_ELEM(G, INS_VEL_IDX_ACC + i, 6 + i, N, NR)  = 1.0f;
        MAT_ELEM(G, INS_VEL_IDX_GYR + i, 9 + i, N, NR)  = 1.0f;
        MAT_ELEM(G, INS_VEL_IDX_VEL + i, 12 + i, N, NR) = 1.0f;
        MAT_ELEM(G, INS_VEL_IDX_RPY + i, 15 + i, N, NR) = 1.0f;

        Q[0 + i]  = f->acc_psd[i] * dt;
        Q[3 + i]  = f->gyr_psd[i] * dt;
        Q[6 + i]  = sq(f->cfg.acc_bias_pred_stddev_mps2_sqrts) * dt;
        Q[9 + i]  = sq(f->cfg.gyr_bias_pred_stddev_rps_sqrts) * dt;
        Q[12 + i] = sq(f->cfg.vel_pred_stddev_mps_sqrts) * dt;
        Q[15 + i] = sq(f->cfg.rpy_pred_stddev_rad_sqrts) * dt;
    }

    /* x == 0 in the error-state framework, the nominal state was propagated
       by the strapdown. */
    kalman_udu_predict(NULL, f->U, f->d, Phi, G, Q, N, NR);
}

/* ============================================================================
 * Fusion
 * ============================================================================ */

/* m measurements with full covariance Rm (m x m), Ht = H' (N x m). z, Rm and
 * Ht are modified (decorrelation). Returns 0 on success. */
static int fuse(ins_vel_t* f, float* z, float* Rm, float* Ht, int m, float chi2, int downweight)
{
    bool correlated = false;
    int  i, j;
    for (j = 0; j < m; ++j)
    {
        if (!(MAT_ELEM(Rm, j, j, m, m) > 0.0f))
        {
            f->n_fuse_fail++;
            return -1;
        }
        for (i = 0; i < m; ++i)
        {
            if (i != j && !is_unset(MAT_ELEM(Rm, i, j, m, m))) { correlated = true; }
        }
    }

    float        Reye[3 * 3];
    const float* R_use = Rm;
    if (correlated)
    {
        if (decorrelate(z, Ht, Rm, N, m) != 0)
        {
            f->n_fuse_fail++;
            return -1;
        }
        mateye(Reye, m);
        R_use = Reye;
    }

    float dx[N];
    memset(dx, 0, sizeof(dx));
    const int rc = kalman_udu(dx, f->U, f->d, z, R_use, Ht, N, m, (chi2 > 0.0f) ? chi2 : 0.0f,
                              downweight);
    apply_correction(f, dx);
    if (rc != 0) { f->n_fuse_fail++; }
    return rc;
}

/* Nominal velocity/attitude at time t: interpolated from the history, the
 * current state for t at or after the newest epoch. */
static bool state_at(const ins_vel_t* f, ins_time_us_t t, float vel[3], float q[4])
{
    if (t >= f->t_now)
    {
        memcpy(vel, f->state.vel_ned, 3 * sizeof(float));
        memcpy(q, f->state.qbn, 4 * sizeof(float));
        return true;
    }

    const ins_vel_history_item_t* a = NULL; /* newest entry at or before t */
    const ins_vel_history_item_t* b = NULL; /* oldest entry at or after t */
    for (int k = 0; k < INS_VEL_HISTORY_ITEMS_MAX; ++k)
    {
        const ins_vel_history_item_t* h = &f->history[k];
        if (!h->valid) { continue; }
        if (h->time <= t && (a == NULL || h->time > a->time)) { a = h; }
        if (h->time >= t && (b == NULL || h->time < b->time)) { b = h; }
    }
    if (a == NULL) { return false; } /* older than the history */

    const float*  vb = (b != NULL) ? b->vel_ned : f->state.vel_ned;
    const float*  qb = (b != NULL) ? b->qbn : f->state.qbn;
    ins_time_us_t tb = (b != NULL) ? b->time : f->t_now;

    if (tb <= a->time || tb - a->time > MAX_INTERP_SPAN_US)
    {
        /* no bracket worth interpolating: take the nearer side */
        const bool use_a = (t - a->time) <= (tb - t);
        memcpy(vel, use_a ? a->vel_ned : vb, 3 * sizeof(float));
        memcpy(q, use_a ? a->qbn : qb, 4 * sizeof(float));
        return true;
    }

    const float w   = (float)(t - a->time) / (float)(tb - a->time);
    float       dot = 0.0f;
    int         i;
    for (i = 0; i < 4; ++i) { dot += a->qbn[i] * qb[i]; }
    const float s = (dot < 0.0f) ? -1.0f : 1.0f; /* same hemisphere */
    for (i = 0; i < 3; ++i) { vel[i] = a->vel_ned[i] + w * (vb[i] - a->vel_ned[i]); }
    for (i = 0; i < 4; ++i) { q[i] = (1.0f - w) * a->qbn[i] + w * s * qb[i]; }
    ins_quat_normalize(q);
    return true;
}

static bool delay_to_tov(ins_vel_t* f, const ins_vel_measurements_t* m, int delay_ms,
                         ins_time_us_t* t_tov)
{
    if (delay_ms > INS_VEL_MAX_DELAY_MS)
    {
        f->n_dropped++;
        return false;
    }
    *t_tov = m->timestamp - ((delay_ms > 0) ? (ins_time_us_t)delay_ms * US_PER_MS : 0);
    return true;
}

static void fuse_gnss_vel(ins_vel_t* f, const ins_vel_measurements_t* m)
{
    if (!m->gnss_vel.is_valid || !vec3_finite(m->gnss_vel.vel_ned)) { return; }

    ins_time_us_t t_tov;
    float         vel[3], q[4];
    if (!delay_to_tov(f, m, m->gnss_delay_ms, &t_tov)) { return; }
    if (!state_at(f, t_tov, vel, q))
    {
        f->n_dropped++;
        return;
    }

    float z[3], Rm[3 * 3], Ht[N * 3];
    memcpy(Rm, m->gnss_vel.Qll_ned, sizeof(Rm));
    memset(Ht, 0, sizeof(Ht));
    for (int i = 0; i < 3; ++i)
    {
        z[i]                                = vel[i] - m->gnss_vel.vel_ned[i];
        MAT_ELEM(Ht, INS_VEL_IDX_VEL + i, i, N, 3) = 1.0f;
    }
    (void)fuse(f, z, Rm, Ht, 3, f->cfg.chi2_threshold, 1);
}

static void fuse_yaw(ins_vel_t* f, const ins_vel_measurements_t* m)
{
    if (!m->yaw.is_valid || !(m->yaw.stddev_rad > 0.0f) || !isfinite(m->yaw.yaw_rad)) { return; }

    ins_time_us_t t_tov;
    float         vel[3], q[4], R[9];
    if (!delay_to_tov(f, m, m->yaw_delay_ms, &t_tov)) { return; }
    if (!state_at(f, t_tov, vel, q))
    {
        f->n_dropped++;
        return;
    }
    ins_quat_to_rotmat(q, R);

    const float* bb = m->yaw_baseline_body;
    if (sq(bb[0]) + sq(bb[1]) + sq(bb[2]) > 0.0f)
    {
        /* Azimuth of a body-frame baseline b: h = atan2(E, N) of b_n = R b.
           With R_nominal = (I + [d]_x) R_true, b_n changes by d x b_n, so
           dh = (-b_N b_D d_N - b_E b_D d_E + rho^2 d_D) / rho^2, rho^2 = b_N^2 + b_E^2. */
        float bn[3];
        mat3_mul_vec3(R, bb, bn);
        const float rho2 = sq(bn[0]) + sq(bn[1]);
        /* azimuth ill-defined for a (nearly) vertical baseline: elevation > ~82 deg */
        if (rho2 < 0.02f * (rho2 + sq(bn[2]))) { return; }

        float z  = ins_angle_diff(atan2f(bn[1], bn[0]), m->yaw.yaw_rad);
        float Rm = sq(m->yaw.stddev_rad);
        float Ht[N];
        memset(Ht, 0, sizeof(Ht));
#if INS_VEL_BASELINE_TILT_UPDATE
        Ht[INS_VEL_IDX_RPY + 0] = -bn[0] * bn[2] / rho2;
        Ht[INS_VEL_IDX_RPY + 1] = -bn[1] * bn[2] / rho2;
#endif
        Ht[INS_VEL_IDX_RPY + 2] = 1.0f;
        (void)fuse(f, &z, &Rm, Ht, 1, f->cfg.chi2_threshold, 1);
        return;
    }

    /* yaw is ill-defined near pitch = +/-90 deg */
    const float sp = -MAT_ELEM(R, 2, 0, 3, 3);
    if (sp > 0.99f || sp < -0.99f) { return; }

    float roll, pitch, yaw_nom;
    ins_rotmat_to_rpy(R, &roll, &pitch, &yaw_nom);

    float z  = ins_angle_diff(yaw_nom, m->yaw.yaw_rad);
    float Rm = sq(m->yaw.stddev_rad);
    float Ht[N];
    memset(Ht, 0, sizeof(Ht));
    Ht[INS_VEL_IDX_RPY + 2] = 1.0f;
    (void)fuse(f, &z, &Rm, Ht, 1, f->cfg.chi2_threshold, 1);
}

/* Magnetometer, yaw only (roll/pitch columns zeroed as in ins_fuse_mag):
 * model m_b = R' * magnetic_n, H_yaw = R' * (magnetic_n x e_D). */
static void fuse_mag(ins_vel_t* f, const ins_vel_measurements_t* m)
{
    if (!m->mag.is_valid || !vec3_finite(m->mag.data)) { return; }
    if (f->cfg.magnetometer_min_delay_ms >= 0 &&
        m->timestamp - f->t_last_mag_fusion <
            (ins_time_us_t)f->cfg.magnetometer_min_delay_ms * US_PER_MS)
    {
        return;
    }

    const float* mn = f->magnetic_n;
    if (sq(mn[0]) + sq(mn[1]) < 1e-6f) { return; } /* no horizontal reference */

    /* Field-strength gate: downweight a sample whose magnitude is off the
       reference by more than the tolerance (quadratic growth). */
    const float expected = sqrtf(sq(mn[0]) + sq(mn[1]) + sq(mn[2]));
    const float measured = sqrtf(sq(m->mag.data[0]) + sq(m->mag.data[1]) + sq(m->mag.data[2]));
    const float dev      = fabsf(measured - expected) / expected;
    const float infl     = (dev > DEF_MAG_FIELD_TOLERANCE) ? sq(dev / DEF_MAG_FIELD_TOLERANCE) : 1.0f;

    float m_b_pred[3], h_yaw[3];
    mat3t_mul_vec3(f->R_b_to_n, mn, m_b_pred);
    const float m_x_ez[3] = {mn[1], -mn[0], 0.0f};
    mat3t_mul_vec3(f->R_b_to_n, m_x_ez, h_yaw);

    float z[3], Rm[3 * 3], Ht[N * 3];
    memset(Rm, 0, sizeof(Rm));
    memset(Ht, 0, sizeof(Ht));
    for (int i = 0; i < 3; ++i)
    {
        z[i] = m_b_pred[i] - m->mag.data[i];
        MAT_ELEM(Rm, i, i, 3, 3) =
            ((m->mag.Qll_diag[i] > 0.0f) ? m->mag.Qll_diag[i] : DEF_MAG_VARIANCE) * infl;
        MAT_ELEM(Ht, INS_VEL_IDX_RPY + 2, i, N, 3) = h_yaw[i];
    }
    if (fuse(f, z, Rm, Ht, 3, f->cfg.chi2_threshold, 1) == 0)
    {
        f->t_last_mag_fusion = m->timestamp;
    }
}

static bool kalman_period_elapsed(const ins_vel_t* f, ins_time_us_t t, ins_time_us_t t_last)
{
    return time_diff_sec(t, t_last) >= f->cfg.kalman_update_dt_sec;
}

static void fuse_zero_velocity(ins_vel_t* f, const ins_vel_measurements_t* m)
{
    if (!m->zero_velocity_update) { return; }
    if (!kalman_period_elapsed(f, m->timestamp, f->t_last_zero_vel_fusion)) { return; }

    float z[3], Rm[3 * 3], Ht[N * 3];
    memset(Rm, 0, sizeof(Rm));
    memset(Ht, 0, sizeof(Ht));
    for (int i = 0; i < 3; ++i)
    {
        z[i]                                       = f->state.vel_ned[i]; /* truth is 0 */
        MAT_ELEM(Rm, i, i, 3, 3)                   = sq(f->cfg.zero_vel_stddev_mps);
        MAT_ELEM(Ht, INS_VEL_IDX_VEL + i, i, N, 3) = 1.0f;
    }
    if (fuse(f, z, Rm, Ht, 3, 0.0f, 0) == 0) { f->t_last_zero_vel_fusion = m->timestamp; }
}

/* With omega == 0 the gyro reads its bias (Earth rate neglected). */
static void fuse_zero_rotation(ins_vel_t* f, const ins_vel_measurements_t* m)
{
    if (!m->zero_rotation_update || !m->gyr.is_valid || !vec3_finite(m->gyr.data)) { return; }
    if (!kalman_period_elapsed(f, m->timestamp, f->t_last_zero_rot_fusion)) { return; }

    float z[3], Rm[3 * 3], Ht[N * 3];
    memset(Rm, 0, sizeof(Rm));
    memset(Ht, 0, sizeof(Ht));
    for (int i = 0; i < 3; ++i)
    {
        z[i]                                       = f->state.gyr_bias[i] - m->gyr.data[i];
        MAT_ELEM(Rm, i, i, 3, 3)                   = sq(f->cfg.zero_rot_stddev_rps);
        MAT_ELEM(Ht, INS_VEL_IDX_GYR + i, i, N, 3) = 1.0f;
    }
    if (fuse(f, z, Rm, Ht, 3, 0.0f, 0) == 0) { f->t_last_zero_rot_fusion = m->timestamp; }
}

/* ============================================================================
 * History and health
 * ============================================================================ */

static void save_history(ins_vel_t* f)
{
    const int last = (f->history_index + INS_VEL_HISTORY_ITEMS_MAX - 1) % INS_VEL_HISTORY_ITEMS_MAX;
    const ins_vel_history_item_t* h = &f->history[last];
    if (h->valid && f->t_now - h->time < INS_VEL_HISTORY_DT_MS * US_PER_MS) { return; }

    ins_vel_history_item_t* slot = &f->history[f->history_index];
    slot->time                   = f->t_now;
    memcpy(slot->vel_ned, f->state.vel_ned, sizeof(slot->vel_ned));
    memcpy(slot->qbn, f->state.qbn, sizeof(slot->qbn));
    slot->valid      = true;
    f->history_index = (f->history_index + 1) % INS_VEL_HISTORY_ITEMS_MAX;
}

static bool is_healthy(const ins_vel_t* f)
{
    if (!vec3_finite(f->state.vel_ned) || !vec3_finite(f->state.acc_bias) ||
        !vec3_finite(f->state.gyr_bias))
    {
        return false;
    }
    for (int i = 0; i < 4; ++i)
    {
        if (!isfinite(f->state.qbn[i])) { return false; }
    }
    for (int i = 0; i < N; ++i)
    {
        if (!(f->d[i] > 0.0f) || !isfinite(f->d[i])) { return false; }
    }
    return true;
}

/* ============================================================================
 * Public interface
 * ============================================================================ */

int ins_vel_init(ins_vel_t* f, const ins_vel_init_t* init)
{
    if (f == NULL || init == NULL) { return -1; }
    if (!vec3_finite(init->vel_ned) || !vec3_finite(init->rpy_init_rad) ||
        !vec3_finite(init->acc_bias_init_mps2) || !vec3_finite(init->gyr_bias_init_rps) ||
        !vec3_finite(init->gravity_n) || !vec3_finite(init->magnetic_n))
    {
        return -1;
    }

    memset(f, 0, sizeof(*f));
    f->cfg            = *init;
    ins_vel_init_t* c = &f->cfg;
    int             i;

    c->vel_init_stddev_mps       = or_default(c->vel_init_stddev_mps, DEF_VEL_INIT_STDDEV_MPS);
    c->acc_bias_init_stddev_mps2 = or_default(c->acc_bias_init_stddev_mps2, DEF_ACC_BIAS_INIT_STDDEV);
    c->gyr_bias_init_stddev_rps  = or_default(c->gyr_bias_init_stddev_rps, DEF_GYR_BIAS_INIT_STDDEV);
    for (i = 0; i < 3; ++i)
    {
        c->rpy_init_stddev_rad[i] = or_default(c->rpy_init_stddev_rad[i], DEF_RPY_INIT_STDDEV_RAD);
    }
    c->vel_pred_stddev_mps_sqrts = or_default(c->vel_pred_stddev_mps_sqrts, DEF_VEL_PRED_STDDEV);
    c->rpy_pred_stddev_rad_sqrts = or_default(c->rpy_pred_stddev_rad_sqrts, DEF_RPY_PRED_STDDEV);
    c->acc_bias_pred_stddev_mps2_sqrts =
        or_default(c->acc_bias_pred_stddev_mps2_sqrts, DEF_ACC_BIAS_RW);
    c->gyr_bias_pred_stddev_rps_sqrts =
        or_default(c->gyr_bias_pred_stddev_rps_sqrts, DEF_GYR_BIAS_RW);
    c->zero_vel_stddev_mps     = or_default(c->zero_vel_stddev_mps, DEF_ZERO_VEL_STDDEV);
    c->zero_rot_stddev_rps     = or_default(c->zero_rot_stddev_rps, DEF_ZERO_ROT_STDDEV);
    c->kalman_update_dt_sec    = or_default(c->kalman_update_dt_sec, DEF_KALMAN_DT_SEC);
    c->max_prediction_time_sec = or_default(c->max_prediction_time_sec, DEF_MAX_PREDICTION_SEC);
    if (c->magnetometer_min_delay_ms == 0) { c->magnetometer_min_delay_ms = DEF_MAG_MIN_DELAY_MS; }
    if (is_unset(c->chi2_threshold)) { c->chi2_threshold = DEF_CHI2_GATE; }

    memcpy(f->state.vel_ned, init->vel_ned, sizeof(f->state.vel_ned));
    memcpy(f->state.acc_bias, init->acc_bias_init_mps2, sizeof(f->state.acc_bias));
    memcpy(f->state.gyr_bias, init->gyr_bias_init_rps, sizeof(f->state.gyr_bias));
    ins_quat_from_rpy(init->rpy_init_rad[0], init->rpy_init_rad[1], init->rpy_init_rad[2],
                      f->state.qbn);
    ins_quat_to_rotmat(f->state.qbn, f->R_b_to_n);

    if (is_unset(init->gravity_n[0]) && is_unset(init->gravity_n[1]) && is_unset(init->gravity_n[2]))
    {
        f->gravity_n[2] = INS_GRAVITY_NOMINAL;
    }
    else { memcpy(f->gravity_n, init->gravity_n, sizeof(f->gravity_n)); }
    memcpy(f->magnetic_n, init->magnetic_n, sizeof(f->magnetic_n));

    mateye(f->U, N);
    for (i = 0; i < 3; ++i)
    {
        f->d[INS_VEL_IDX_VEL + i] = sq(c->vel_init_stddev_mps);
        f->d[INS_VEL_IDX_RPY + i] = sq(c->rpy_init_stddev_rad[i]);
        f->d[INS_VEL_IDX_ACC + i] = sq(c->acc_bias_init_stddev_mps2);
        f->d[INS_VEL_IDX_GYR + i] = sq(c->gyr_bias_init_stddev_rps);
        f->acc_psd[i]             = DEF_ACC_PSD;
        f->gyr_psd[i]             = DEF_GYR_PSD;
    }

    /* "long ago", so the first aiding sample is not rate limited */
    const ins_time_us_t never = init->time - 3600 * US_PER_SEC;
    f->t_now                  = init->time;
    f->t_last_kalman_predict  = init->time;
    f->t_last_mag_fusion      = never;
    f->t_last_zero_vel_fusion = never;
    f->t_last_zero_rot_fusion = never;

    f->is_initialized = true;
    save_history(f);
    return 0;
}

void ins_vel_update(ins_vel_t* f, const ins_vel_measurements_t* m)
{
    if (f == NULL || m == NULL || !f->is_initialized) { return; }

    if (m->timestamp < f->t_now - INS_VEL_MAX_DELAY_MS * US_PER_MS)
    {
        f->n_dropped++;
        return;
    }
    if (m->timestamp > f->t_now) { f->t_now = m->timestamp; }

    if (m->acc.is_valid && m->gyr.is_valid && vec3_finite(m->acc.data) &&
        vec3_finite(m->gyr.data))
    {
        strapdown(f, m);
    }

    const float dt_k = time_diff_sec(f->t_now, f->t_last_kalman_predict);
    if (dt_k >= f->cfg.kalman_update_dt_sec)
    {
        predict(f, dt_k);
        f->t_last_kalman_predict = f->t_now;
    }

    fuse_zero_velocity(f, m);
    fuse_zero_rotation(f, m);
    fuse_mag(f, m);
    fuse_yaw(f, m);
    fuse_gnss_vel(f, m);

    save_history(f);

    if (!is_healthy(f)) { f->is_initialized = false; }
}

void ins_vel_set_world_model(ins_vel_t* f, const float gravity_n[3], const float magnetic_n[3])
{
    if (f == NULL) { return; }
    if (gravity_n != NULL && vec3_finite(gravity_n))
    {
        memcpy(f->gravity_n, gravity_n, sizeof(f->gravity_n));
    }
    if (magnetic_n != NULL && vec3_finite(magnetic_n))
    {
        memcpy(f->magnetic_n, magnetic_n, sizeof(f->magnetic_n));
    }
}

bool ins_vel_get_velocity_ned(const ins_vel_t* f, float vel_ned[3])
{
    if (f == NULL || !f->is_initialized) { return false; }
    memcpy(vel_ned, f->state.vel_ned, 3 * sizeof(float));
    return true;
}

bool ins_vel_get_velocity_stddev(const ins_vel_t* f, float vel_stddev_mps[3])
{
    if (f == NULL || !f->is_initialized) { return false; }
    for (int i = 0; i < 3; ++i) { vel_stddev_mps[i] = sqrtf(cov_diag(f, INS_VEL_IDX_VEL + i)); }
    return true;
}

bool ins_vel_get_acc_n(const ins_vel_t* f, float acc_n_mps2[3])
{
    if (f == NULL || !f->is_initialized || !f->last_acc_valid) { return false; }
    memcpy(acc_n_mps2, f->last_acc_n, 3 * sizeof(float));
    return true;
}

bool ins_vel_get_quaternion(const ins_vel_t* f, float q[4])
{
    if (f == NULL || !f->is_initialized) { return false; }
    memcpy(q, f->state.qbn, 4 * sizeof(float));
    return true;
}

bool ins_vel_get_rpy(const ins_vel_t* f, float* roll_rad, float* pitch_rad, float* yaw_rad)
{
    if (f == NULL || !f->is_initialized) { return false; }
    ins_rotmat_to_rpy(f->R_b_to_n, roll_rad, pitch_rad, yaw_rad);
    return true;
}

bool ins_vel_get_rpy_stddev(const ins_vel_t* f, float rpy_stddev_rad[3])
{
    if (f == NULL || !f->is_initialized) { return false; }
    for (int i = 0; i < 3; ++i) { rpy_stddev_rad[i] = sqrtf(cov_diag(f, INS_VEL_IDX_RPY + i)); }
    return true;
}

bool ins_vel_get_bias_acc(const ins_vel_t* f, float acc_bias_mps2[3])
{
    if (f == NULL || !f->is_initialized) { return false; }
    memcpy(acc_bias_mps2, f->state.acc_bias, 3 * sizeof(float));
    return true;
}

bool ins_vel_get_bias_gyr(const ins_vel_t* f, float gyr_bias_rps[3])
{
    if (f == NULL || !f->is_initialized) { return false; }
    memcpy(gyr_bias_rps, f->state.gyr_bias, 3 * sizeof(float));
    return true;
}

bool ins_vel_get_omega_b_nb(const ins_vel_t* f, float omega_rps[3])
{
    if (f == NULL || !f->is_initialized) { return false; }
    memcpy(omega_rps, f->last_omega_b_nb, 3 * sizeof(float));
    return true;
}
