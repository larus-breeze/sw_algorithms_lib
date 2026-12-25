/** @file ins_vel.h
 *
 * @brief Reduced variant of ins.h: 12-state error-state Kalman filter for
 * velocity, attitude and IMU biases, with no position at all.
 *
 * State vector (error state, nominal - truth):
 *   [0..2]   Velocity error in n-frame (NED) [m/s]
 *   [3..5]   Attitude error (small-angle rpy, n-frame) [rad]
 *   [6..8]   Accelerometer bias [m/s^2]
 *   [9..11]  Gyroscope bias [rad/s]
 *
 * Compared with ins_t everything tied to an absolute or local position is
 * gone: no llh/ECEF anchor, no Earth curvature, no GNSS/local position or
 * range aiding, no auto-init. Without a latitude the Earth rate and transport
 * rate are neglected (about 7e-5 rad/s, below consumer-MEMS gyro bias
 * stability), so gravity_n and magnetic_n are plain NED vectors supplied by
 * the caller.
 *
 * Aiding: GNSS velocity, absolute yaw (e.g. D-GNSS heading), magnetometer
 * (yaw only), zero-velocity and zero-rotation updates. GNSS velocity and yaw
 * may be delayed by up to INS_VEL_MAX_DELAY_MS: their residual is formed from
 * the nominal state at the time of validity and fused into the current state
 * (error assumed constant over the delay, as in ins.c).
 *
 * Covariance is stored as UDU factors, fusion uses kalman_udu.h. No heap.
 */

#ifndef INS_VEL_H
#define INS_VEL_H

#include <stdbool.h>
#include <stdint.h>

#include "ins.h" /* ins_time_us_t and the measurement types */

#define INS_VEL_UNKNOWNS 12

#define INS_VEL_IDX_VEL 0 /**< velocity sub-state offset */
#define INS_VEL_IDX_RPY 3 /**< attitude (small-angle error) sub-state offset */
#define INS_VEL_IDX_ACC 6 /**< accelerometer bias sub-state offset */
#define INS_VEL_IDX_GYR 9 /**< gyroscope bias sub-state offset */

/** Maximum measurement delay [ms]; older measurements are dropped. */
#define INS_VEL_MAX_DELAY_MS 500
/** Minimum spacing of history entries [ms]. */
#define INS_VEL_HISTORY_DT_MS 20
/** History size: covers INS_VEL_MAX_DELAY_MS at INS_VEL_HISTORY_DT_MS. */
#define INS_VEL_HISTORY_ITEMS_MAX 30

/** @brief Measurements for one epoch. Zero the struct, fill what you have. */
typedef struct
{
    ins_time_us_t timestamp; /**< local timestamp [us] */

    float       strapdown_dt_sec; /**< dt since last IMU sample, > 0 runs the strapdown */
    ins_meas3_t acc;              /**< accelerometer [m/s^2], Qll_diag = PSD (0 -> default) */
    ins_meas3_t gyr;              /**< gyroscope [rad/s], Qll_diag = PSD (0 -> default) */
    ins_meas3_t mag;              /**< magnetometer, same unit as magnetic_n,
                                       Qll_diag = variance (0 -> default) */

    ins_meas_gnss_vel_t gnss_vel; /**< GNSS velocity, NED, full covariance */
    int gnss_delay_ms;            /**< > 0: gnss_vel is this many ms old */

    ins_meas_yaw_t yaw; /**< absolute yaw (heading) */
    int yaw_delay_ms;   /**< > 0: yaw is this many ms old */
    float yaw_baseline_body[3]; /**< all zero: yaw is the ZYX yaw angle. Else yaw is the
                                     azimuth atan2(E, N) of this body-frame vector rotated
                                     into NED, e.g. a D-GNSS antenna baseline (primary ->
                                     secondary antenna, any direction and length) */

    bool zero_velocity_update; /**< we know v == 0 */
    bool zero_rotation_update; /**< we know omega == 0 */
} ins_vel_measurements_t;

/** @brief Initial values and tuning for ins_vel_init(). Every stddev, period
 *  or noise density left at <= 0 resolves to the same default ins.c uses. */
typedef struct
{
    ins_time_us_t time; /**< initial timestamp [us] */

    float vel_ned[3];            /**< initial velocity NED [m/s] */
    float rpy_init_rad[3];       /**< initial roll/pitch/yaw [rad] */
    float acc_bias_init_mps2[3]; /**< initial accelerometer bias [m/s^2] */
    float gyr_bias_init_rps[3];  /**< initial gyroscope bias [rad/s] */

    float vel_init_stddev_mps;       /**< [m/s] */
    float rpy_init_stddev_rad[3];    /**< roll/pitch/yaw [rad], per axis */
    float acc_bias_init_stddev_mps2; /**< [m/s^2] */
    float gyr_bias_init_stddev_rps;  /**< [rad/s] */

    /* Extra process noise, spectral densities (squared and scaled by dt) */
    float vel_pred_stddev_mps_sqrts;       /**< [m/s/sqrt(s)] */
    float rpy_pred_stddev_rad_sqrts;       /**< [rad/sqrt(s)] */
    float acc_bias_pred_stddev_mps2_sqrts; /**< [m/s^2/sqrt(s)] random walk */
    float gyr_bias_pred_stddev_rps_sqrts;  /**< [rad/s/sqrt(s)] random walk */

    float zero_vel_stddev_mps; /**< ZUPT noise [m/s] */
    float zero_rot_stddev_rps; /**< ZARU noise [rad/s] */

    float gravity_n[3];  /**< gravity NED [m/s^2], all zero -> (0, 0, 9.80665) */
    float magnetic_n[3]; /**< magnetic reference NED, all zero -> no mag fusion */

    float kalman_update_dt_sec;    /**< covariance prediction period [s] (default 0.05) */
    float max_prediction_time_sec; /**< max. IMU dt accepted by the strapdown [s] */
    int   magnetometer_min_delay_ms; /**< min. time between mag fusions,
                                          0 -> 1000 ms, < 0 -> every sample */
    float chi2_threshold;          /**< outlier gate for GNSS velocity, yaw and mag
                                        [1 DOF], 0 -> default, < 0 -> off */
} ins_vel_init_t;

/** @brief Nominal state. */
typedef struct
{
    float vel_ned[3];  /**< velocity NED [m/s] */
    float qbn[4];      /**< body-to-NED quaternion (Hamilton, q[0] = w) */
    float acc_bias[3]; /**< accelerometer bias [m/s^2] */
    float gyr_bias[3]; /**< gyroscope bias [rad/s] */
} ins_vel_state_t;

/** @brief History entry for delayed measurements. */
typedef struct
{
    ins_time_us_t time;
    float         vel_ned[3];
    float         qbn[4];
    bool          valid;
} ins_vel_history_item_t;

/** @brief Filter instance. Zero it before ins_vel_init(). */
typedef struct
{
    ins_vel_init_t  cfg;   /**< resolved configuration */
    ins_vel_state_t state; /**< nominal state */

    float U[INS_VEL_UNKNOWNS * INS_VEL_UNKNOWNS]; /**< unit upper triangular factor */
    float d[INS_VEL_UNKNOWNS];                    /**< diagonal factor, P = U diag(d) U' */

    float R_b_to_n[9];   /**< body -> NED rotation, from qbn */
    float gravity_n[3];  /**< gravity NED [m/s^2] */
    float magnetic_n[3]; /**< magnetic reference NED */

    float last_omega_b_nb[3]; /**< bias-corrected rotation rate [rad/s] */
    float last_acc_n[3];      /**< acceleration NED, gravity removed [m/s^2] */
    float last_acc_meas[3];   /**< bias-corrected specific force, body [m/s^2] */
    float acc_psd[3];         /**< accelerometer noise PSD of the last sample */
    float gyr_psd[3];         /**< gyroscope noise PSD of the last sample */
    bool  last_acc_valid;     /**< last_acc_* hold a value */

    ins_time_us_t t_now;                  /**< newest epoch seen */
    ins_time_us_t t_last_kalman_predict;  /**< last covariance prediction */
    ins_time_us_t t_last_mag_fusion;      /**< last magnetometer fusion */
    ins_time_us_t t_last_zero_vel_fusion; /**< last ZUPT */
    ins_time_us_t t_last_zero_rot_fusion; /**< last ZARU */

    ins_vel_history_item_t history[INS_VEL_HISTORY_ITEMS_MAX]; /**< ring buffer */
    int                    history_index; /**< next slot to write */

    bool     is_initialized; /**< false before init / after a health failure */
    uint32_t n_fuse_fail;    /**< failed Kalman updates */
    uint32_t n_dropped;      /**< measurements dropped (too old / no history) */
} ins_vel_t;

#ifdef __cplusplus
extern "C"
{
#endif

    /** @brief Initialise the filter. @return 0 on success, -1 on bad input. */
    int ins_vel_init(ins_vel_t* f, const ins_vel_init_t* init);

    /** @brief Strapdown, throttled covariance prediction, fusion of all valid
     *  aiding measurements, history update. */
    void ins_vel_update(ins_vel_t* f, const ins_vel_measurements_t* m);

    /** @brief Replace the gravity and/or magnetic reference (NULL keeps one). */
    void ins_vel_set_world_model(ins_vel_t* f, const float gravity_n[3], const float magnetic_n[3]);

    /* Accessors: return false while the filter is not initialized. */
    bool ins_vel_get_velocity_ned(const ins_vel_t* f, float vel_ned[3]);
    bool ins_vel_get_velocity_stddev(const ins_vel_t* f, float vel_stddev_mps[3]);
    /** Acceleration in NED with gravity removed [m/s^2]. */
    bool ins_vel_get_acc_n(const ins_vel_t* f, float acc_n_mps2[3]);
    bool ins_vel_get_quaternion(const ins_vel_t* f, float q[4]);
    bool ins_vel_get_rpy(const ins_vel_t* f, float* roll_rad, float* pitch_rad, float* yaw_rad);
    bool ins_vel_get_rpy_stddev(const ins_vel_t* f, float rpy_stddev_rad[3]);
    bool ins_vel_get_bias_acc(const ins_vel_t* f, float acc_bias_mps2[3]);
    bool ins_vel_get_bias_gyr(const ins_vel_t* f, float gyr_bias_rps[3]);
    bool ins_vel_get_omega_b_nb(const ins_vel_t* f, float omega_rps[3]);

#ifdef __cplusplus
}
#endif

#endif /* INS_VEL_H */
