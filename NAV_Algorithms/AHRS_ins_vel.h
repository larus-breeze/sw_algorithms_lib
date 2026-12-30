/***********************************************************************//**
 * @file		AHRS_ins_vel.h
 * @brief		AHRS based on the INSLIB velocity Kalman filter (ins_vel)
 * @license 		This project is released under the GNU Public License GPL-3.0
 **************************************************************************/

#ifndef AHRS_INS_VEL_H_
#define AHRS_INS_VEL_H_

#include <system_configuration.h>

#ifndef INS_VEL_2ND_AHRS
#define INS_VEL_2ND_AHRS 0 //!< 1: navigator's second AHRS is AHRS_ins_vel_t
#endif

#ifndef INS_VEL_MAIN_AHRS
#define INS_VEL_MAIN_AHRS 0 //!< 1: and it is used as the main AHRS (needs INS_VEL_2ND_AHRS)
#endif

#if INS_VEL_MAIN_AHRS && ! INS_VEL_2ND_AHRS
#error "INS_VEL_MAIN_AHRS needs INS_VEL_2ND_AHRS"
#endif

#if INS_VEL_2ND_AHRS

#include "AHRS.h"
#include "GNSS.h"
#include "ins_vel.h"
#include "D_GNSS_baseline.h"

//! Kalman-filter AHRS (velocity, attitude, IMU biases) with the same
//! interface as AHRS_type for everything the navigator uses, so it can serve
//! as the main AHRS: magnetometer calibration and filtering, compass
//! calibrator learning, circling detection and the turn-rate / slip / pitch /
//! G-load / magnetic-disturbance averagers are done here as in AHRS_type,
//! but based on the Kalman attitude.
class AHRS_ins_vel_t
{
public:
  AHRS_ins_vel_t (void);

  void tune (void);

  //! expected NAV induction, same unit as the calibrated body induction
  void update_magnetic_induction_data (const float3vector &nav_induction);

  void set_earth_rotation (float) {} //!< neglected by ins_vel

  //! (re-)start the filter at rest, attitude from acceleration and magnetometer
  void attitude_setup (const float3vector &acc, const float3vector &mag);

  //! (re-)start the filter at the given attitude, velocity zero
  void set_from_euler (float roll, float pitch, float heading)
  {
    restart( roll, pitch, heading, float3vector(), 1.0f);
  }

  //! (re-)start the filter at the given attitude and velocity,
  //! the first valid D-GNSS heading then replaces the heading
  void restart (float roll, float pitch, float heading,
		const float3vector &velocity, float velocity_stddev,
		float heading_stddev = 0.5f, bool use_saved_biases = false);

  //! remember the IMU bias estimates, for restart( ..., use_saved_biases = true)
  void save_biases (void);

  //! IMU bias estimates, body frame
  float3vector get_acc_bias (void) const { return float3vector( filter.state.acc_bias); }
  float3vector get_gyro_bias (void) const { return float3vector( filter.state.gyr_bias); }

  //! feed compass_calibrator_3D while circling (only one AHRS may do this)
  void set_calibration_learning (bool enable) { calibration_learning = enable; }

  //! call at 100 Hz
  void update (
      const float3vector &gyro,
      const float3vector &acc,
      const float3vector &mag,		//!< raw, calibrated here
      const float3vector &external_mag,	//!< raw, calibrated here
      bool external_mag_valid,
      const float3vector &GNSS_velocity,
      float GNSS_speed_accuracy,
      const GNSS_noise_t &GNSS_noise,	//!< zero entries: not reported
      bool GNSS_velocity_new,
      float GNSS_heading,
      bool GNSS_heading_valid,
      bool zero_velocity,
      int GNSS_delay_deviation_ms = 0);	//!< added to the configured GNSS delays, see GNSS_delay.h

  eulerangle<ftype> get_euler (void) const { return euler; }
  quaternion<ftype> get_attitude (void) const { return attitude; }
  const float3matrix& get_body2nav (void) const { return body2nav; }

  float get_north (void) const { return attitude.get_north (); }
  float get_east (void) const { return attitude.get_east (); }
  float get_down (void) const { return attitude.get_down (); }

  //! body2nav * acc, gravity included (same meaning as AHRS_type)
  const float3vector& get_nav_acceleration (void) const { return nav_acceleration; }
  const float3vector& get_nav_induction (void) const { return nav_induction; }

  //! Kalman velocity estimate NED
  const float3vector& get_velocity (void) const { return velocity; }
  //! acceleration NED without gravity
  const float3vector& get_acceleration (void) const { return acceleration; }

  bool is_valid (void) const { return filter.is_initialized; }
  unsigned get_heading_realignments (void) const { return heading_realignments; }

  // same names as AHRS_type
  flight_state_t get_circling_state (void) const { return circling_state; }
  float get_turn_rate (void) const { return turn_rate_averager.get_output (); }
  float getSlipAngle (void) const { return slip_angle_averager.get_output (); }
  float getPitchAngle (void) const { return pitch_angle_averager.get_output (); }
  float get_G_load (void) const { return G_load_averager.get_output (); }
  float getMagneticDisturbance (void) const { return magnetic_disturbance_averager.get_output (); }
  float3vector getBodyInduction (void) const { return body_induction; }
  float3vector getBodyInductionError (void) const { return body_induction_error; }
  const float3vector& get_expected_nav_induction (void) const { return expected_nav_induction; }

  void write_calibration_into_EEPROM (void);

private:
  void handle_magnetic_induction (
      const float3vector &mag,
      const float3vector &external_mag,
      bool external_mag_valid,
      const float3vector &gyro);
  void learn_magnetic_calibration (
      const float3vector &mag,
      const float3vector &external_mag,
      bool external_mag_valid);
  void update_circling_state (void);
  void update_averagers (const float3vector &acc);

  ins_vel_t filter;
  ins_time_us_t time_us;
  int GNSS_velocity_delay_ms;
  int GNSS_heading_delay_ms;
  unsigned heading_mismatch_counter; //!< consecutive GNSS epochs with D-GNSS heading disagreement
  unsigned heading_realignments;     //!< restarts at the D-GNSS heading
  bool D_GNSS_heading_aligned;       //!< heading taken from D-GNSS since the last restart
  D_GNSS_baseline_t D_GNSS_baseline; //!< antenna geometry, see D_GNSS_baseline.h
  float field_strength;		  //!< |expected NAV induction|
  float magnetic_n_normalized[3];
  float3vector expected_nav_induction;

  quaternion<ftype> attitude;
  eulerangle<ftype> euler;
  float3matrix body2nav;
  float3vector nav_acceleration;
  float3vector nav_induction;
  float3vector velocity;
  float3vector acceleration;
  float3vector nav_rotation; //!< bias-corrected rotation rate NED
  float acc_bias_saved[3];   //!< see save_biases()
  float gyr_bias_saved[3];
  bool biases_saved;

  // magnetometer and calibration, as AHRS_type
  slope_limiter<float> mag_filter[3];
  bool mag_filter_initialized;		//!< slope limiter preset with the first sample
  float3vector body_induction;		//!< calibrated, slope-limited
  float3vector body_induction_error;	//!< body_induction - expected
  bool calibration_learning;
  bool mag_calibration_complete;
  bool external_mag_calibration_complete;
  bool magnetic_calibration_updated;
  bool external_magnetic_calibration_updated;

  // flight state and averagers, as AHRS_type
  unsigned circling_counter;
  flight_state_t circling_state;
  flight_state_t old_circling_state;
  pt2<float, float> slip_angle_averager;
  pt2<float, float> pitch_angle_averager;
  pt2<float, float> turn_rate_averager;
  pt2<float, float> G_load_averager;
  RMS_rectifier<float> magnetic_disturbance_averager;
};

#endif /* INS_VEL_2ND_AHRS */
#endif /* AHRS_INS_VEL_H_ */
