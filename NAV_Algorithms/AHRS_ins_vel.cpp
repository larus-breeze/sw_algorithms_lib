/***********************************************************************//**
 * @file		AHRS_ins_vel.cpp
 * @brief		second AHRS based on the INSLIB velocity Kalman filter (ins_vel)
 * @license 		This project is released under the GNU Public License GPL-3.0
 **************************************************************************/

#include "AHRS_ins_vel.h"

#if INS_VEL_2ND_AHRS

#include <string.h>
#include <fenv.h>
#include "GNSS.h"
#include "persistent_data.h"
#include "NAV_tuning_parameters.h"

#define SAMPLE_TIME_US		10000	//!< 100 Hz
#define MIN_GNSS_SPEED_ACC	0.1f	//!< floor on the reported 1-sigma [m/s]

AHRS_ins_vel_t::AHRS_ins_vel_t (void)
: time_us(0),
  GNSS_velocity_delay_ms(0),
  GNSS_heading_delay_ms(0),
  antenna_DOWN_correction(0.0f),
  antenna_RIGHT_correction(0.0f),
  field_strength(0.0f),
  attitude(),
  euler(),
  body2nav(),
  nav_acceleration(),
  nav_induction(),
  velocity(),
  acceleration()
{
  memset( &filter, 0, sizeof( filter));
  memset( magnetic_n_normalized, 0, sizeof( magnetic_n_normalized));
  tune();
}

void AHRS_ins_vel_t::tune( void)
{
  // same delays as AHRS_type's delay lines, which run at 10 ms per tap
  GNSS_velocity_delay_ms = 10 * ( configuration( GNSS_CONFIGURATION) > GNSS_M9N
				  ? D_GNSS_GNSS_DELAY : SINGLE_GNSS_DELAY);
  GNSS_heading_delay_ms = 10 * D_GNSS_HEADING_DELAY;

  antenna_DOWN_correction  = configuration( ANT_SLAVE_DOWN)  / configuration( ANT_BASELENGTH);
  antenna_RIGHT_correction = configuration( ANT_SLAVE_RIGHT) / configuration( ANT_BASELENGTH);
}

void AHRS_ins_vel_t::update_magnetic_induction_data (const float3vector &nav_induction_expected)
{
  field_strength = nav_induction_expected.abs();
  if( field_strength < 1e-6f)
    return;

  // fused in units of the expected field strength, so the reference is a unit vector
  for( unsigned i = 0; i < 3; ++i)
    magnetic_n_normalized[i] = nav_induction_expected[i] / field_strength;
  ins_vel_set_world_model( &filter, NULL, magnetic_n_normalized);
}

void AHRS_ins_vel_t::set_from_euler (float roll, float pitch, float heading)
{
  ins_vel_init_t init;
  memset( &init, 0, sizeof( init));
  init.time = time_us;
  init.rpy_init_rad[0] = roll;
  init.rpy_init_rad[1] = pitch;
  init.rpy_init_rad[2] = heading;
  init.rpy_init_stddev_rad[0] = 0.05f;
  init.rpy_init_stddev_rad[1] = 0.05f;
  init.rpy_init_stddev_rad[2] = 0.5f;
  memcpy( init.magnetic_n, magnetic_n_normalized, sizeof( init.magnetic_n));

  if( ins_vel_init( &filter, &init) != 0)
    return;

  attitude.from_euler( roll, pitch, heading);
  attitude.get_rotation_matrix( body2nav);
  euler = attitude;
}

void AHRS_ins_vel_t::update (
    const float3vector &gyro,
    const float3vector &acc,
    const float3vector &calibrated_body_induction,
    const float3vector &GNSS_velocity,
    float GNSS_speed_accuracy,
    bool GNSS_velocity_new,
    float GNSS_heading,
    bool GNSS_heading_valid,
    bool zero_velocity)
{
  time_us += SAMPLE_TIME_US;
  if( ! filter.is_initialized)
    return;

  ins_vel_measurements_t m;
  memset( &m, 0, sizeof( m));
  m.timestamp = time_us;
  m.strapdown_dt_sec = SAMPLE_TIME_US * 1e-6f;

  m.acc.is_valid = true;
  m.gyr.is_valid = true;
  for( unsigned i = 0; i < 3; ++i)
    {
      m.acc.data[i] = acc[i];
      m.gyr.data[i] = gyro[i];
    }

  if( field_strength > 0.0f)
    {
      m.mag.is_valid = true;
      for( unsigned i = 0; i < 3; ++i)
	{
	  m.mag.data[i] = calibrated_body_induction[i] / field_strength;
	  m.mag.Qll_diag[i] = SQR( 0.05f); // 5% of the field per axis
	}
    }

  if( GNSS_velocity_new)
    {
      const float sacc = GNSS_speed_accuracy > MIN_GNSS_SPEED_ACC ? GNSS_speed_accuracy : MIN_GNSS_SPEED_ACC;
      m.gnss_vel.is_valid = true;
      for( unsigned i = 0; i < 3; ++i)
	m.gnss_vel.vel_ned[i] = GNSS_velocity[i];
      m.gnss_vel.Qll_ned[0] = SQR( sacc);
      m.gnss_vel.Qll_ned[4] = SQR( sacc);
      m.gnss_vel.Qll_ned[8] = SQR( 2.0f * sacc);
      m.gnss_delay_ms = GNSS_velocity_delay_ms;
    }

#if ! DISABLE_SAT_COMPASS
  if( GNSS_heading_valid)
    {
      m.yaw.is_valid = true;
      m.yaw.yaw_rad = GNSS_heading	// correct for antenna alignment, as AHRS_type
	  + antenna_DOWN_correction  * SIN( euler.roll)
	  - antenna_RIGHT_correction * COS( euler.roll);
      m.yaw.stddev_rad = 0.5f * M_PI_F / 180.0f;
      m.yaw_delay_ms = GNSS_heading_delay_ms;
    }
#endif

  m.zero_velocity_update = zero_velocity;

  // Tiny covariance terms (e.g. after many ZUPTs) underflow harmlessly in the
  // UDU math, but the analyzer traps FE_UNDERFLOW: mask only that one here.
  // feupdateenv re-raises any other exception, so those still trap.
  fenv_t fp_environment;
  feholdexcept( &fp_environment);
  ins_vel_update( &filter, &m);
  feclearexcept( FE_UNDERFLOW | FE_INEXACT);
  feupdateenv( &fp_environment);

  if( ! filter.is_initialized)
    return; // health check failed, keep the last good output

  float rpy[3], v[3], a[3];
  ins_vel_get_rpy( &filter, &rpy[0], &rpy[1], &rpy[2]);
  ins_vel_get_velocity_ned( &filter, v);
  ins_vel_get_acc_n( &filter, a);

  attitude.from_euler( rpy[0], rpy[1], rpy[2]);
  attitude.get_rotation_matrix( body2nav);
  euler = attitude;

  velocity = float3vector( v);
  acceleration = float3vector( a);
  nav_acceleration = body2nav * acc;
  nav_induction = body2nav * calibrated_body_induction;
}

#endif /* INS_VEL_2ND_AHRS */
