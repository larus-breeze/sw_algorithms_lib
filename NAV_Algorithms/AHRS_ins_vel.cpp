/***********************************************************************//**
 * @file		AHRS_ins_vel.cpp
 * @brief		AHRS based on the INSLIB velocity Kalman filter (ins_vel)
 * @license 		This project is released under the GNU Public License GPL-3.0
 **************************************************************************/

#include "AHRS_ins_vel.h"

#if INS_VEL_2ND_AHRS

#include <string.h>
#include <fenv.h>
#include "GNSS.h"
#include "persistent_data.h"
#include "NAV_tuning_parameters.h"
#include "compass_calibrator_3D.h"
#include "embedded_memory.h"
#include "abstract_EEPROM_storage.h"
#if USE_HARDWARE_EEPROM	== 0
#include "EEPROM_emulation.h"
#endif

#define SAMPLE_TIME_US		10000	//!< 100 Hz
#define SAMPLE_TIME_S		0.01f
#define MIN_GNSS_SPEED_ACC	0.1f	//!< floor on the reported 1-sigma [m/s]
#define DEFAULT_VERTICAL_SPEED_RATIO 2.0f //!< sigma_down / sigma_horizontal if vAcc/hAcc unknown
#define MIN_VERTICAL_SPEED_RATIO 1.0f
#define MAX_VERTICAL_SPEED_RATIO 4.0f
// The D-GNSS heading is fused once per GNSS epoch. Formerly each 10 Hz sample
// was fused 10 times at 0.5 deg, worth one fusion at 0.5 / sqrt(10) deg: that
// tuned weight is the floor, so a reported accHeading can only reduce it.
#define MIN_GNSS_HEADING_ACC	(0.16f * M_PI_F / 180.0f) //!< [rad], also used if none reported

AHRS_ins_vel_t::AHRS_ins_vel_t (void)
: time_us(0),
  GNSS_velocity_delay_ms(0),
  GNSS_heading_delay_ms(0),
  heading_mismatch_counter(0),
  heading_realignments(0),
  D_GNSS_heading_aligned( false),
  D_GNSS_baseline(),
  field_strength(0.0f),
  expected_nav_induction(),
  attitude(),
  euler(),
  body2nav(),
  nav_acceleration(),
  nav_induction(),
  velocity(),
  acceleration(),
  nav_rotation(),
  biases_saved( false),
  mag_filter_initialized( false),
  body_induction(),
  body_induction_error(),
  calibration_learning( false),
  mag_calibration_complete( false),
  external_mag_calibration_complete( false),
  magnetic_calibration_updated( false),
  external_magnetic_calibration_updated( false),
  circling_counter( 0),
  circling_state( STRAIGHT_FLIGHT),
  old_circling_state( STRAIGHT_FLIGHT),
  slip_angle_averager( ANGLE_F_BY_FS),
  pitch_angle_averager( ANGLE_F_BY_FS),
  turn_rate_averager( ANGLE_F_BY_FS),
  G_load_averager( G_LOAD_F_BY_FS),
  magnetic_disturbance_averager( 0.001f)
{
  memset( &filter, 0, sizeof( filter));
  memset( magnetic_n_normalized, 0, sizeof( magnetic_n_normalized));
  memset( acc_bias_saved, 0, sizeof( acc_bias_saved));
  memset( gyr_bias_saved, 0, sizeof( gyr_bias_saved));
  tune();
}

void AHRS_ins_vel_t::save_biases (void)
{
  if( ! filter.is_initialized)
    return;
  memcpy( acc_bias_saved, filter.state.acc_bias, sizeof( acc_bias_saved));
  memcpy( gyr_bias_saved, filter.state.gyr_bias, sizeof( gyr_bias_saved));
  biases_saved = true;
}

void AHRS_ins_vel_t::tune( void)
{
  // same delays as AHRS_type's delay lines, which run at 10 ms per tap
  GNSS_velocity_delay_ms = 10 * ( configuration( GNSS_CONFIGURATION) > GNSS_M9N
				  ? D_GNSS_GNSS_DELAY : SINGLE_GNSS_DELAY);
  GNSS_heading_delay_ms = 10 * D_GNSS_HEADING_DELAY;

  D_GNSS_baseline.configure( configuration( ANT_BASELENGTH),
			     configuration( ANT_SLAVE_DOWN), configuration( ANT_SLAVE_RIGHT));
}

void AHRS_ins_vel_t::update_magnetic_induction_data (const float3vector &nav_induction_expected)
{
  expected_nav_induction = nav_induction_expected;
  field_strength = nav_induction_expected.abs();
  if( field_strength < 1e-6f)
    return;

  // fused in units of the expected field strength, so the reference is a unit vector
  for( unsigned i = 0; i < 3; ++i)
    magnetic_n_normalized[i] = nav_induction_expected[i] / field_strength;
  ins_vel_set_world_model( &filter, NULL, magnetic_n_normalized);
}

void AHRS_ins_vel_t::restart (float roll, float pitch, float heading,
			      const float3vector &initial_velocity, float velocity_stddev,
			      float heading_stddev, bool use_saved_biases)
{
  ins_vel_init_t init;
  memset( &init, 0, sizeof( init));
  init.time = time_us;
  for( unsigned i = 0; i < 3; ++i)
    init.vel_ned[i] = initial_velocity[i];
  init.vel_init_stddev_mps = velocity_stddev;
  init.rpy_init_rad[0] = roll;
  init.rpy_init_rad[1] = pitch;
  init.rpy_init_rad[2] = heading;
  heading_mismatch_counter = 0;
  D_GNSS_heading_aligned = false;
  init.rpy_init_stddev_rad[0] = 0.05f;
  init.rpy_init_stddev_rad[1] = 0.05f;
  init.rpy_init_stddev_rad[2] = heading_stddev;
  if( use_saved_biases && biases_saved) // e.g. after a GNSS outage: keep what has been learned
    for( unsigned i = 0; i < 3; ++i)
      {
	init.acc_bias_init_mps2[i] = acc_bias_saved[i];
	init.gyr_bias_init_rps[i]  = gyr_bias_saved[i];
      }
  memcpy( init.magnetic_n, magnetic_n_normalized, sizeof( init.magnetic_n));

  // keep the requested attitude even if the init fails: it is the
  // attitude the navigator restarts from as long as the filter is not valid
  attitude.from_euler( roll, pitch, heading);
  attitude.get_rotation_matrix( body2nav);
  euler = attitude;

  ins_vel_init( &filter, &init);
}

//! initial attitude from acceleration and calibrated magnetometer,
//! as AHRS_type::attitude_setup, then (re-)start the filter at rest
void AHRS_ins_vel_t::attitude_setup (const float3vector &acc, const float3vector &mag)
{
  float3vector calibrated_induction = compass_calibrator_3D.calibrate( mag);
  for( unsigned i = 0; i < 3; ++i)
    mag_filter[i].set( calibrated_induction[i]);
  mag_filter_initialized = true;

  float3vector north, east, down;

  down = acc;
  down.negate ();
  down.normalize ();

  north = calibrated_induction; // deviation neglected here
  north.normalize ();

  // setup world coordinate system
  east = down.vector_multiply (north);
  east.normalize ();
  north = east.vector_multiply (down);
  north.normalize ();

  float fcoordinates[] =
    { 	north[0], north[1], north[2],
	east[0], east[1], east[2],
	down[0], down[1], down[2] };

  float3matrix coordinates ( fcoordinates);
  quaternion<ftype> q;
  q.from_rotation_matrix ( coordinates);

  quaternion<ftype> decl_comp; // magnetic declination
  decl_comp.from_euler( ZERO, ZERO, ATAN2( expected_nav_induction[EAST], expected_nav_induction[NORTH]));
  q = q * decl_comp;

  eulerangle<ftype> e;
  e = q;
  set_from_euler( e.roll, e.pitch, e.yaw);
}

//! circling detection as AHRS_type::update_circling_state, on the Kalman turn rate
void AHRS_ins_vel_t::update_circling_state (void)
{
  old_circling_state = circling_state;
#if DISABLE_CIRCLING_STATE
  circling_state = STRAIGHT_FLIGHT;
#else
  float turn_rate_abs = abs (turn_rate_averager.get_output());

  if (circling_counter < CIRCLE_LIMIT)
    if (turn_rate_abs > HIGH_TURN_RATE)
      ++circling_counter;

  if (circling_counter > 0)
    if (turn_rate_abs < LOW_TURN_RATE)
      --circling_counter;

  if (circling_counter == 0)
    circling_state = STRAIGHT_FLIGHT;
  else if (circling_counter == CIRCLE_LIMIT)
    circling_state = CIRCLING;
  else
    circling_state = TRANSITION;
#endif
}

//! calibrate and slope-limit the magnetometer, as AHRS_type::handle_magnetic_induction
void AHRS_ins_vel_t::handle_magnetic_induction (
    const float3vector &mag,
    const float3vector &external_mag,
    bool external_mag_valid,
    const float3vector &gyro)
{
  // the external magnetometer is used for attitude only once it has a calibration:
  // uncalibrated, it delivers raw induction in its own sensor frame
  float3vector mag_calibrated = ( external_mag_valid && external_compass_calibrator_3D.available())
      ? external_compass_calibrator_3D.calibrate( external_mag)
      : compass_calibrator_3D.calibrate( mag);

  if( ! mag_filter_initialized)
    {
      for( unsigned i = 0; i < 3; ++i)
	mag_filter[i].set( mag_calibrated[i]);
      mag_filter_initialized = true;
    }

  const float max_step = gyro.abs() * SAMPLE_TIME_S * MAX_EXPECTED_INDUCTION_SLOPE;
  for( unsigned i = 0; i < 3; ++i)
    body_induction[i] = mag_filter[i].respond( mag_calibrated[i], max_step);
}

//! feed the compass calibrators while circling, as AHRS_type, with the Kalman
//! attitude; the attitude 1-sigma replaces AHRS_type's correction magnitude
//! as the sample quality (the calibrator keeps the best sample per sector)
void AHRS_ins_vel_t::learn_magnetic_calibration (
    const float3vector &mag,
    const float3vector &external_mag,
    bool external_mag_valid)
{
  const float3vector expected_body_induction = body2nav.reverse_map( expected_nav_induction);
  body_induction_error = body_induction - expected_body_induction;

  if( ! calibration_learning || ! filter.is_initialized)
    return;

  const bool circling_just_terminated = (old_circling_state == CIRCLING) && (circling_state == TRANSITION);

  if( circling_state == CIRCLING)
    {
      float rpy_stddev[3];
      ins_vel_get_rpy_stddev( &filter, rpy_stddev);
      const float error_margin = SQRT( SQR( rpy_stddev[0]) + SQR( rpy_stddev[1]) + SQR( rpy_stddev[2]));
      const bool turning_right = turn_rate_averager.get_output() > 0.0f;

      mag_calibration_complete |= compass_calibrator_3D.learn (
	  mag, expected_body_induction, euler.yaw, turning_right,
	  error_margin, magnetic_disturbance_averager.get_output());
      if( external_mag_valid)
	external_mag_calibration_complete |= external_compass_calibrator_3D.learn (
	    external_mag, expected_body_induction, euler.yaw, turning_right,
	    error_margin, magnetic_disturbance_averager.get_output());
    }

  if( mag_calibration_complete && circling_just_terminated)
    {
      trigger_compass_calibrator_3D_calculation( false);
      mag_calibration_complete = false;
      magnetic_calibration_updated = true;
    }

  if( external_mag_calibration_complete && circling_just_terminated)
    {
      trigger_compass_calibrator_3D_calculation( true);
      external_mag_calibration_complete = false;
      external_magnetic_calibration_updated = true;
    }
}

//! as AHRS_type::update_attitude
void AHRS_ins_vel_t::update_averagers (const float3vector &acc)
{
  turn_rate_averager.respond( nav_rotation[DOWN]);
  slip_angle_averager.respond( ATAN2( -acc[RIGHT], -acc[DOWN]));
  pitch_angle_averager.respond( ATAN2( +acc[FRONT], -acc[DOWN]));
  G_load_averager.respond( -acc[DOWN]);
  magnetic_disturbance_averager.feed( (nav_induction - expected_nav_induction).abs() );
}

void AHRS_ins_vel_t::update (
    const float3vector &gyro,
    const float3vector &acc,
    const float3vector &mag,
    const float3vector &external_mag,
    bool external_mag_valid,
    const float3vector &GNSS_velocity,
    float GNSS_speed_accuracy,
    const GNSS_noise_t &GNSS_noise,
    bool GNSS_velocity_new,
    float GNSS_heading,
    bool GNSS_heading_valid,
    bool zero_velocity,
    int GNSS_delay_deviation_ms)
{
  time_us += SAMPLE_TIME_US;

  update_circling_state();
  handle_magnetic_induction( mag, external_mag, external_mag_valid, gyro);

  // yaw from the D-GNSS heading (azimuth of the antenna baseline), exact for any antenna geometry
  float D_GNSS_yaw = D_GNSS_baseline.yaw_from_heading( GNSS_heading, euler.roll, euler.pitch);

#if ! DISABLE_SAT_COMPASS
  // At start-up the heading comes from the magnetometer. With a bad calibration or a
  // disturbed field it can be far off, the 100 Hz magnetometer fusion shrinks the yaw
  // variance and the gate then admits the D-GNSS heading only slowly: take the first
  // D-GNSS heading after a restart, later restart if both disagree persistently.
  if( filter.is_initialized && GNSS_heading_valid && GNSS_velocity_new)
    {
      float difference = D_GNSS_yaw - euler.yaw;
      while( difference > M_PI_F)
	difference -= 2.0f * M_PI_F;
      while( difference < -M_PI_F)
	difference += 2.0f * M_PI_F;

      if( ! D_GNSS_heading_aligned)
	heading_mismatch_counter = D_GNSS_HEADING_REALIGN_EPOCHS; // restart now
      else if( ( difference > D_GNSS_HEADING_REALIGN_LIMIT) || ( difference < -D_GNSS_HEADING_REALIGN_LIMIT))
	++heading_mismatch_counter;
      else
	heading_mismatch_counter = 0;

      if( heading_mismatch_counter >= D_GNSS_HEADING_REALIGN_EPOCHS)
	{
	  // only the heading is wrong: keep the IMU bias estimates
	  save_biases();
	  restart( euler.roll, euler.pitch, D_GNSS_yaw, GNSS_velocity, 5.0f, D_GNSS_RESTART_HEADING_STDDEV, true);
	  D_GNSS_heading_aligned = true;
	  ++heading_realignments;
	}
    }
#else
  (void) D_GNSS_yaw;
#endif

  if( filter.is_initialized)
    {
      ins_vel_measurements_t m;
      memset( &m, 0, sizeof( m));
      m.timestamp = time_us;
      m.strapdown_dt_sec = SAMPLE_TIME_S;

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
	      m.mag.data[i] = body_induction[i] / field_strength;
	      m.mag.Qll_diag[i] = SQR( 0.05f); // 5% of the field per axis
	    }
	}

      if( GNSS_velocity_new)
	{
	  const float sacc = GNSS_speed_accuracy > MIN_GNSS_SPEED_ACC ? GNSS_speed_accuracy : MIN_GNSS_SPEED_ACC;

	  // sAcc is one number: split it like the position accuracy, whose
	  // vertical / horizontal ratio follows the same satellite geometry
	  float vertical_ratio = DEFAULT_VERTICAL_SPEED_RATIO;
	  if( GNSS_noise.hAcc > 0.0f && GNSS_noise.vAcc > 0.0f)
	    {
	      vertical_ratio = GNSS_noise.vAcc / GNSS_noise.hAcc;
	      if( vertical_ratio < MIN_VERTICAL_SPEED_RATIO)
		vertical_ratio = MIN_VERTICAL_SPEED_RATIO;
	      else if( vertical_ratio > MAX_VERTICAL_SPEED_RATIO)
		vertical_ratio = MAX_VERTICAL_SPEED_RATIO;
	    }

	  m.gnss_vel.is_valid = true;
	  for( unsigned i = 0; i < 3; ++i)
	    m.gnss_vel.vel_ned[i] = GNSS_velocity[i];
	  m.gnss_vel.Qll_ned[0] = SQR( sacc);
	  m.gnss_vel.Qll_ned[4] = SQR( sacc);
	  m.gnss_vel.Qll_ned[8] = SQR( vertical_ratio * sacc);
	  m.gnss_delay_ms = GNSS_velocity_delay_ms + GNSS_delay_deviation_ms;
	}

#if ! DISABLE_SAT_COMPASS
      if( GNSS_heading_valid && GNSS_velocity_new) // heading arrives with the velocity
	{
	  // fused as the azimuth of the antenna baseline, see D_GNSS_baseline.h
	  m.yaw.is_valid = true;
	  m.yaw.yaw_rad = GNSS_heading;
	  for( unsigned i = 0; i < 3; ++i)
	    m.yaw_baseline_body[i] = D_GNSS_baseline.get_body()[i];
	  m.yaw.stddev_rad = GNSS_noise.heading_acc > MIN_GNSS_HEADING_ACC
	      ? GNSS_noise.heading_acc : MIN_GNSS_HEADING_ACC;
	  m.yaw_delay_ms = GNSS_heading_delay_ms + GNSS_delay_deviation_ms;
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
    }

  if( filter.is_initialized) // else (health check failed): keep the last good attitude
    {
      float rpy[3], v[3], a[3], omega[3];
      ins_vel_get_rpy( &filter, &rpy[0], &rpy[1], &rpy[2]);
      ins_vel_get_velocity_ned( &filter, v);
      ins_vel_get_acc_n( &filter, a);
      ins_vel_get_omega_b_nb( &filter, omega);

      attitude.from_euler( rpy[0], rpy[1], rpy[2]);
      attitude.get_rotation_matrix( body2nav);
      euler = attitude;

      velocity = float3vector( v);
      acceleration = float3vector( a);
      nav_rotation = body2nav * float3vector( omega);
    }
  else
    nav_rotation = body2nav * gyro;

  nav_acceleration = body2nav * acc;
  nav_induction = body2nav * body_induction;

  update_averagers( acc);
  learn_magnetic_calibration( mag, external_mag, external_mag_valid);
}

void AHRS_ins_vel_t::write_calibration_into_EEPROM( void)
{
  if( magnetic_calibration_updated)
    {
      auto parameters = compass_calibrator_3D.get_current_parameters();
      if( parameters != 0)
	{
	  permanent_data_file.store_data( MAG_SENSOR_XFER_MATRIX, 12, parameters);
	  magnetic_calibration_updated = false;
	}
    }
  if( external_magnetic_calibration_updated)
    {
      auto parameters = external_compass_calibrator_3D.get_current_parameters();
      if( parameters != 0)
	{
	  permanent_data_file.store_data( EXT_MAG_SENSOR_XFER_MATRIX, 12, parameters);
	  external_magnetic_calibration_updated = false;
	}
    }
}

#endif /* INS_VEL_2ND_AHRS */
