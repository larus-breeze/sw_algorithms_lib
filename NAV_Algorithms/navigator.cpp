/***********************************************************************//**
 * @file		navigator.cpp
 * @brief		combine sensor observations to provide flight-relevant data
 * @author		Dr. Klaus Schaefer
 * @copyright 		Copyright 2021 Dr. Klaus Schaefer. All rights reserved.
 * @license 		This project is released under the GNU Public License GPL-3.0

    <Larus Flight Sensor Firmware>

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <http://www.gnu.org/licenses/>.

 **************************************************************************/

#include <navigator.h>

#define INVALID -100000

// to be called at 100 Hz
void navigator_t::update_at_100Hz (
    const float3vector &acc,
    const float3vector &mag,
    const float3vector &gyro,
    const float3vector &x_mag, bool x_mag_valid)
{
  body_acceleration = acc;
  body_gyro = gyro;

#if NAV_RUN_AHRS_TYPE
  ahrs.update(
      gyro, acc,
      mag,
      x_mag,
      x_mag_valid,
      GNSS_acceleration,
    GNSS_heading,
    GNSS_fix_type == (SAT_FIX | SAT_HEADING),
#if BLIND_2ND_AHRS
    TAS > 0.01f ? TAS : 0.01f); // TAS > 0 selects the GNSS-free update_blind()
#else
    -1.0f); // switch to GNSS-based AHRS
#endif
#endif

#if NAV_SECOND_AHRS
#if INS_VEL_2ND_AHRS
  // on the ground and not moving (or no GNSS): zero-velocity update
  bool standing_still = ! airborne_detector.is_airborne()
      && ( GNSS_fix_type == 0 || GNSS_speed < 0.3f);

  if( ! ahrs_magnetic.is_valid()) // not yet set up, or its health check failed
    {
#if NAV_RUN_AHRS_TYPE
      eulerangle<ftype> e = ahrs.get_euler();
#else
      eulerangle<ftype> e = ahrs_magnetic.get_euler(); // last good attitude
#endif
      ahrs_magnetic.restart( e.roll, e.pitch, e.yaw, GNSS_velocity_3d, 5.0f);
    }
  ahrs_magnetic.update(
      gyro, acc,
      mag, x_mag, x_mag_valid, // calibrated inside, as AHRS_type does
      GNSS_velocity_3d,
      GNSS_speed_accuracy,
      GNSS_noise,
      GNSS_velocity_new,
      GNSS_heading,
      GNSS_fix_type == (SAT_FIX | SAT_HEADING),
      standing_still);
  GNSS_velocity_new = false;
#else
  ahrs_magnetic.update(
          gyro, acc,
          mag,
          x_mag,
          x_mag_valid,
          GNSS_acceleration,
        GNSS_heading,
        GNSS_fix_type == (SAT_FIX | SAT_HEADING),
        TAS);
#endif
#endif
  float3vector heading_vector;
  heading_vector[NORTH] = main_ahrs().get_north ();
  heading_vector[EAST]  = main_ahrs().get_east  ();
  heading_vector[DOWN]  = main_ahrs().get_down  ();

  instant_wind = GNSS_velocity_3d - heading_vector * TAS;

  internal_wind_observer.process_at_100_Hz( instant_wind);
  user_wind_observer.process_at_100_Hz( instant_wind);

  float3vector speed_compensator_wind = internal_wind_observer.get_speed_compensator_wind();

#if INS_VEL_MAIN_AHRS
  variometer.set_ins_vel (
      main_ahrs().get_velocity (),
      main_ahrs().get_acceleration (), // bias-corrected, gravity removed
      main_ahrs().is_valid ()
      );
#endif

  variometer.update_at_100Hz (
      GNSS_velocity_3d,
      main_ahrs().get_nav_acceleration (), // body2nav * acc, gravity included
      heading_vector,
      GNSS_negative_altitude,
      speed_compensator_wind,
      (GNSS_fix_type != 0),
      GNSS_new_for_vario,
      GNSS_speed_accuracy
      );
  GNSS_new_for_vario = false;

  // learn the static pressure error against the GNSS + INS vertical channel (raw pressure, not corrected)
  static_pressure_error.update(
      raw_static_pressure,
      pitot_pressure,
      variometer.get_filtered_GNSS_altitude(),
      variometer.get_vario_uncompensated_GNSS(),
      airborne_detector.is_airborne() && ( GNSS_fix_type != 0) && variometer.is_GNSS_vario_valid());
#if STATIC_ERROR_APPLY_LAG
  variometer.set_pressure_lag( static_pressure_error.get_lag());
#endif

  pressure_vario.update ( - atmosphere.get_negative_pressure_altitude(), TAS);

#if BLIND_2ND_AHRS
  variometer.update_pressure_vario (
      atmosphere.get_negative_pressure_altitude(),
      second_ahrs().get_nav_acceleration (),
      second_ahrs().get_orientation (),
      TAS);
#else
  variometer.update_pressure_vario (
      atmosphere.get_negative_pressure_altitude(),
      main_ahrs().get_nav_acceleration (),
      heading_vector,
      TAS);
#endif

  {
    // both use the KalmanVario vertical channel, so it cancels in the learning error
    float TE_vario_unfiltered = variometer.get_vario_uncompensated_GNSS() + variometer.get_speed_compensation_GNSS();
    flight_state_t state = main_ahrs().get_circling_state();
    bool learning_allowed = airborne_detector.is_airborne() && ( GNSS_fix_type != 0)
	&& ( state == STRAIGHT_FLIGHT || state == CIRCLING);
    netto_vario.update(
	- variometer.get_vario_uncompensated_GNSS(),
	main_ahrs().get_body2nav(),
	TAS, IAS,
	main_ahrs().get_G_load() * RECIP_GRAVITY,
	TE_vario_unfiltered,
	learning_allowed);
  }
}

void navigator_t::update_GNSS_data (const D_GNSS_coordinates_t &coordinates)
{
  GNSS_fix_type = coordinates.sat_fix_type & 0x03;

  if ((coordinates.sat_fix_type & 0x03) == SAT_FIX_NONE) // presently no GNSS fix
    {
      GNSS_velocity_3d = { 0 };
      GNSS_acceleration = { 0 };
      GNSS_heading = ZERO;
      GNSS_negative_altitude = ZERO;
      GNSS_speed_accuracy = 1000.0f; // mark as REALLY bad
      GNSS_noise = GNSS_noise_t();
      GNSS_speed = ZERO;
      GNSS_track = ZERO;
      old_GNSS_timestamp_ms = INVALID; // mark as "invalid"
    }
  else
    {
      // compute time since last sample has been recorded
      int32_t day_time_ms = coordinates.hour * 3600000
	  + coordinates.minute * 60000 + coordinates.second * 1000
	  + coordinates.nano / 1000000; // ns -> ms , see uBlox documentation. nano is SIGNED !

      if (old_GNSS_timestamp_ms != INVALID)
	{
	  float delta_t = (float) (day_time_ms - old_GNSS_timestamp_ms) * 0.001f;

	  if (delta_t > 0.001f) // avoid dividing by zero below
	    {
	      // use the last and the present velocity measurement to evaluate the acceleration
	      GNSS_acceleration[NORTH] = (coordinates.velocity[NORTH] - GNSS_velocity_3d[NORTH] ) / delta_t;
	      GNSS_acceleration[EAST] = (coordinates.velocity[EAST] - GNSS_velocity_3d[EAST] ) / delta_t;
	    }
	}
      GNSS_velocity_3d = coordinates.velocity;
      GNSS_speed = SQRT( SQR( coordinates.velocity[NORTH]) + SQR( coordinates.velocity[EAST]));
      GNSS_track = ATAN2( coordinates.velocity[EAST], coordinates.velocity[NORTH]);
      GNSS_heading = coordinates.relPosHeading;
      GNSS_negative_altitude = -coordinates.GNSS_MSL_altitude;
      GNSS_speed_accuracy = coordinates.speed_acc;
#if INS_VEL_2ND_AHRS
      GNSS_velocity_new = true;
#endif
      GNSS_new_for_vario = true;

      old_GNSS_timestamp_ms = day_time_ms; // remember last acquisition time
    }
}

// to be called at 10 Hz
bool navigator_t::update_at_10Hz ()
{
  // density model altitude: the GNSS+INS fused altitude (as used by the density metering),
  // bridged by the pressure altitude + last offset during GNSS dropouts:
  // no switching to the pressure-based fallback density -> no density / TAS steps
  float pressure_altitude = - atmosphere.get_negative_pressure_altitude();
  if( ( GNSS_fix_type > 0) && variometer.is_GNSS_vario_valid())
    {
      float fused_altitude = variometer.get_filtered_GNSS_altitude();
      float offset = fused_altitude - pressure_altitude;
      if( density_altitude_offset_valid)
	density_altitude_offset += ( offset - density_altitude_offset) * DENSITY_ALTITUDE_OFFSET_IIR;
      else
	density_altitude_offset = offset;
      density_altitude_offset_valid = true;
      atmosphere.update_density( fused_altitude, true);
    }
  else if( density_altitude_offset_valid)
    atmosphere.update_density( pressure_altitude + density_altitude_offset, true);
  else
    atmosphere.update_density( ZERO, false);

  vario_integrator.update (variometer.get_active_vario(), // here because of the update rate 10Hz
			   main_ahrs().get_euler ().yaw,
			   main_ahrs().get_circling_state ());

  bool landing_detected_here=false;

  if( GNSS_fix_type > 0)
    {
      internal_wind_observer.process_at_10_Hz( main_ahrs());
      user_wind_observer.process_at_10_Hz( main_ahrs());

      unsigned airborne_criteria_fulfilled = 0;
      if( abs( variometer.get_speed_compensation_GNSS()) > AIRBORNE_TRIGGER_SPEED_COMP)
	++ airborne_criteria_fulfilled;

      if( GNSS_velocity_3d.abs() > AIRBORNE_TRIGGER_SPEED)
	++ airborne_criteria_fulfilled;

      if( IAS > AIRBORNE_TRIGGER_SPEED)
	++ airborne_criteria_fulfilled;

      airborne_detector.report_to_be_airborne( airborne_criteria_fulfilled);
      if( airborne_detector.detect_just_landed())
	landing_detected_here = true;

      if( airborne_detector.is_airborne())
	atmosphere.air_density_metering(
	    air_pressure_resampler_100Hz_10Hz.get_output(),
	    variometer.get_filtered_GNSS_altitude(),
	    IAS,
	    pitot_pressure,
	    variometer.get_vario_uncompensated_GNSS());
    }

  return landing_detected_here;
}

//! copy all navigator data into output_data structure
void navigator_t::report_data( state_vector_t &d)
{
    d.TAS 			= TAS_averager.get_output();
    d.IAS 			= IAS_averager.get_output();
    d.ground_speed		= get_GNSS_speed();
    d.ground_track		= get_GNSS_track();

    d.euler			= main_ahrs().get_euler();
    d.q				= main_ahrs().get_attitude();

    d.vario			= variometer.get_active_vario(); // todo pick one vario
    d.vario_average		= vario_integrator.get_output();

    d.user_wind 		= user_wind_observer.get_instant_value();
    d.user_wind_average		= user_wind_observer.get_average_value();

    d.effective_vertical_acceleration
				= variometer.get_effective_vertical_acceleration();

    if( airborne_detector.is_airborne())
      d.flight_mode 		= main_ahrs().get_circling_state();
    else
      d.flight_mode		= ON_GROUND;

    d.turn_rate			= main_ahrs().get_turn_rate();
    d.slip_angle		= main_ahrs().getSlipAngle();
    d.pitch_angle		= main_ahrs().getPitchAngle();
    d.G_load			= main_ahrs().get_G_load();
    d.pressure_altitude		= - atmosphere.get_negative_pressure_altitude();
    d.magnetic_disturbance	= main_ahrs().getMagneticDisturbance();
    d.air_density		= atmosphere.get_density();
    d.nav_induction 	= main_ahrs().get_nav_induction();

#if DEVELOPMENT_ADDITIONS
    d.vario_pressure		= variometer.get_vario_pressure();
    d.speed_compensation_TAS 	= variometer.get_speed_compensation_IAS();
    d.vario_uncompensated_GNSS 	= variometer.get_vario_uncompensated_GNSS();
    d.speed_compensation_GNSS 	= variometer.get_speed_compensation_GNSS();

    d.nav_correction		= ahrs.get_nav_correction();
    d.gyro_correction		= ahrs.get_gyro_correction();
    // the ins_vel slot carries its acceleration NED with gravity removed
#if INS_VEL_2ND_AHRS && INS_VEL_MAIN_AHRS
    d.nav_acceleration_gnss 	= ahrs_magnetic.get_acceleration();
    d.nav_acceleration_mag 	= ahrs.get_nav_acceleration();
#elif INS_VEL_2ND_AHRS
    d.nav_acceleration_gnss 	= ahrs.get_nav_acceleration();
    d.nav_acceleration_mag 	= ahrs_magnetic.get_acceleration();
#else
    d.nav_acceleration_gnss 	= ahrs.get_nav_acceleration();
    d.nav_acceleration_mag 	= ahrs_magnetic.get_nav_acceleration();
#endif

    d.euler_magnetic		= second_ahrs().get_euler();
    d.q_magnetic		= second_ahrs().get_attitude();
    d.nav_induction_mag 	= second_ahrs().get_nav_induction();

    d.body_acc 			= get_body_acceleration();
    d.body_gyro 		= get_body_gyro();

    d.instant_wind		= internal_wind_observer.get_measurement();
    d.headwind 			= internal_wind_observer.get_headwind();
    d.crosswind			= internal_wind_observer.get_crosswind();
    d.instant_wind_100Hz_N	= instant_wind[NORTH];
    d.instant_wind_100Hz_E	= instant_wind[EAST];
    d.vario_wind_N		= internal_wind_observer.get_speed_compensator_wind()[NORTH];
    d.vario_wind_E		= internal_wind_observer.get_speed_compensator_wind()[EAST];
    d.body_induction		= main_ahrs().getBodyInduction();
    d.body_induction_error	= main_ahrs().getBodyInductionError();
    d.gyro_correction_power	= ahrs.getGyro_correction_Power(); // AHRS_type only
    d.expected_nav_induction	= main_ahrs().get_expected_nav_induction();

    for( unsigned i=0; i<3; ++i)
      d.speed_compensation[i]  	= variometer.get_speed_compensation(i);
#endif
}
