/***********************************************************************//**
 * @file		AHRS_ins_vel.h
 * @brief		second AHRS based on the INSLIB velocity Kalman filter (ins_vel)
 * @license 		This project is released under the GNU Public License GPL-3.0
 **************************************************************************/

#ifndef AHRS_INS_VEL_H_
#define AHRS_INS_VEL_H_

#include <system_configuration.h>

#ifndef INS_VEL_2ND_AHRS
#define INS_VEL_2ND_AHRS 0 //!< 1: navigator's second AHRS is AHRS_ins_vel_t
#endif

#if INS_VEL_2ND_AHRS

#include "embedded_math.h"
#include "quaternion.h"
#include "float3vector.h"
#include "float3matrix.h"
#include "ins_vel.h"

//! Kalman-filter AHRS (velocity, attitude, IMU biases), interface-compatible
//! with the subset of AHRS_type the navigator uses for its second AHRS.
class AHRS_ins_vel_t
{
public:
  AHRS_ins_vel_t (void);

  void tune (void);

  //! expected NAV induction, same unit as the calibrated body induction
  void update_magnetic_induction_data (const float3vector &nav_induction);

  void set_earth_rotation (float) {} //!< neglected by ins_vel

  //! (re-)start the filter at the given attitude, velocity zero
  void set_from_euler (float roll, float pitch, float heading);

  //! call at 100 Hz after the main AHRS (its calibrated induction is used)
  void update (
      const float3vector &gyro,
      const float3vector &acc,
      const float3vector &calibrated_body_induction,
      const float3vector &GNSS_velocity,
      float GNSS_speed_accuracy,
      bool GNSS_velocity_new,
      float GNSS_heading,
      bool GNSS_heading_valid,
      bool zero_velocity);

  eulerangle<ftype> get_euler (void) const { return euler; }
  quaternion<ftype> get_attitude (void) const { return attitude; }

  //! body2nav * acc, gravity included (same meaning as AHRS_type)
  const float3vector& get_nav_acceleration (void) const { return nav_acceleration; }
  const float3vector& get_nav_induction (void) const { return nav_induction; }

  //! Kalman velocity estimate NED
  const float3vector& get_velocity (void) const { return velocity; }
  //! acceleration NED without gravity
  const float3vector& get_acceleration (void) const { return acceleration; }

  float get_cross_acc_correction (void) const { return ZERO; } //!< n/a here

  bool is_valid (void) const { return filter.is_initialized; }

private:
  ins_vel_t filter;
  ins_time_us_t time_us;
  int GNSS_velocity_delay_ms;
  int GNSS_heading_delay_ms;
  float antenna_DOWN_correction;  //!< slave antenna lower / DGNSS base length
  float antenna_RIGHT_correction; //!< slave antenna more right / DGNSS base length
  float field_strength;		  //!< |expected NAV induction|
  float magnetic_n_normalized[3];

  quaternion<ftype> attitude;
  eulerangle<ftype> euler;
  float3matrix body2nav;
  float3vector nav_acceleration;
  float3vector nav_induction;
  float3vector velocity;
  float3vector acceleration;
};

#endif /* INS_VEL_2ND_AHRS */
#endif /* AHRS_INS_VEL_H_ */
