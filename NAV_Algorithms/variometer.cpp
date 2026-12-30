/***********************************************************************//**
 * @file		variometer.cpp
 * @brief		maintains important derived data for gliders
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

#include <variometer.h>
#include "system_configuration.h"
#include "embedded_math.h"

//! calculate variometer data, update @ 100 Hz
void variometer_t::update_at_100Hz (
    const float3vector &gnss_velocity,
    const float3vector &ahrs_acceleration,
    const float3vector &heading_vector,
    float GNSS_negative_altitude,
    const float3vector &speed_compensator_wind,
    bool GNSS_fix_available,
    bool GNSS_new,
    float GNSS_speed_accuracy,
    int GNSS_delay_deviation_ms
  )
{
  if( GNSS_fix_available)
      {
	if( GNSS_availability_counter < GNSS_FIX_USAGE_DELAY)
	  ++GNSS_availability_counter;
      }
    else
	GNSS_availability_counter = 0;

  // GNSS + INS vertical channel, NED: reports negative velocity if *climbing* !
  // Runs always: it predicts with the acceleration, fuses GNSS only at new epochs
  // and initializes itself at the first fix
  KalmanVario_GNSS.update( ahrs_acceleration[DOWN], GNSS_new, GNSS_fix_available,
			   GNSS_negative_altitude, gnss_velocity[DOWN], GNSS_speed_accuracy,
			   GNSS_delay_deviation_ms);

  // cross-fade weight of the active vario
  if( ( GNSS_availability_counter >= GNSS_FIX_USAGE_DELAY) && KalmanVario_GNSS.is_valid())
    {
      GNSS_vario_weight += FAST_SAMPLING_TIME / VARIO_BLEND_IN_TIME;
      if( GNSS_vario_weight > 1.0f)
	GNSS_vario_weight = 1.0f;
    }
  else
    {
      GNSS_vario_weight -= FAST_SAMPLING_TIME / VARIO_BLEND_OUT_TIME;
      if( GNSS_vario_weight < 0.0f)
	GNSS_vario_weight = 0.0f;
    }

  // prepare GNSS vario data if we have a stable sat fix
  if ( ( GNSS_availability_counter > GNSS_FIX_EVALUATION_DELAY) && KalmanVario_GNSS.is_valid())
    {
      // 3d acceleration from the AHRS and from the vertical Kalman filter
      float3vector acceleration = ahrs_acceleration;
      // the vertical component comes from the Kalman Vario or ins_vel, effective value without gravitation
      acceleration[DOWN] = vertical_acceleration_down();

      // velocity and acceleration in the air- (not ground) system:
      // horizontal from the INS-GNSS fusion (ins_vel), wind subtracted directly,
      // vertical from the GNSS vario. Without ins_vel: GNSS velocity and AHRS acceleration
      float3vector fused_air_velocity = ins_valid ? ins_velocity : gnss_velocity;
      fused_air_velocity[NORTH] -= speed_compensator_wind[NORTH];
      fused_air_velocity[EAST]  -= speed_compensator_wind[EAST];
      fused_air_velocity[DOWN]   = vertical_velocity_down();
      float3vector fused_acceleration = ins_valid ? ins_acceleration : ahrs_acceleration;
      fused_acceleration[DOWN]   = vertical_acceleration_down();

      // compute our kinetic energy in the air-system
      float specific_energy = (
            SQR( gnss_velocity[NORTH] - speed_compensator_wind[NORTH])
	  + SQR( gnss_velocity[EAST]  - speed_compensator_wind[EAST])
	  + SQR( gnss_velocity[DOWN]))
	  * ONE_DIV_BY_GRAVITY_TIMES_2;

      // speed-compensation type 1 = scalar product( air_velocity , acceleration) / g;
      // horizontal wind only, as everywhere in the speed compensation: the vertical component of the
      // wind estimate is dominated by the angle-of-attack error (several m/s), not by vertical air motion
      float3vector gnss_air_velocity = gnss_velocity;
      gnss_air_velocity[NORTH] -= speed_compensator_wind[NORTH];
      gnss_air_velocity[EAST]  -= speed_compensator_wind[EAST];
      speed_compensation_INS_GNSS_1 = gnss_air_velocity * acceleration * RECIP_GRAVITY;

      // speed compensation type 2 = air velocity * acceleration, both from the INS-GNSS fusion
      speed_compensation_kalman_2 = fused_air_velocity * fused_acceleration * RECIP_GRAVITY;

      // speed compensation type 3 comes from the derivative of the specific energy
      speed_compensation_energy_3 = specific_energy_differentiator.respond ( specific_energy);

      // speed-compensation type 4 is the product of acceleration and velocity, both calculated along the heading axis
      float air_velocity_projected = fused_air_velocity * heading_vector;
      float acceleration_projected = fused_acceleration * heading_vector;

      speed_compensation_projected_4 = air_velocity_projected * acceleration_projected * RECIP_GRAVITY;

      // complementary filter: type 2 for the high frequencies, type 3 for the low frequencies.
      // Type 1 is diagnostic only: the delayed GNSS velocity times the current acceleration gives a
      // circling bias (about -0.9 m/s), and its acceleration is not bias corrected: an inaccurate
      // sensor orientation leaks gravity into it (up to +2.5 m/s in straight flight).
      // Type 4 is diagnostic only: the projection on the body axis drops (v.z)(a.z) and (v.y)(a.y),
      // i.e. angle of attack / sideslip times normal / lateral acceleration. This leads the kinetic
      // energy rate by 300..500 ms in pull-ups and biases it in circling (about +0.8 / -1.0 m/s).
      // Type 2 alone would not need the complementary filter with an accurate sensor orientation,
      // the filter keeps it unbiased if the orientation is inaccurate or ins_vel is not available.
      GNSS_INS_speedcomp_fusioner.respond( speed_compensation_kalman_2, speed_compensation_energy_3);
      vario_averager_GNSS.respond ( GNSS_INS_speedcomp_fusioner.get_value() - vertical_velocity_down());
    }
}

//! pressure vario, update @ 100 Hz
void variometer_t::update_pressure_vario (
    float negative_pressure_altitude,
    const float3vector &ahrs_acceleration,
    const float3vector &heading_vector,
    float TAS
  )
{
  float vario_uncompensated_pressure = KalmanVario_pressure.update (
      negative_pressure_altitude, ahrs_acceleration[DOWN]);
  // d/dt( TAS^2 / 2g) alone picks up every horizontal gust ( TAS * d gust/dt / g), so it only provides
  // the low frequencies. The high frequencies come from TAS * inertial acceleration along the body x axis,
  // which gusts do not affect; its accelerometer bias is constant along the body axis and removed by the fusion.
  float3vector inertial_acceleration = ahrs_acceleration; // NAV frame, gravity included
  inertial_acceleration[DOWN] += GRAVITY;
  float speed_compensation_inertial = TAS * ( inertial_acceleration * heading_vector) * RECIP_GRAVITY;
  float speed_compensation_energy   = kinetic_energy_differentiator.respond ( TAS * TAS * ONE_DIV_BY_GRAVITY_TIMES_2);
  pressure_speedcomp_fusioner.respond( speed_compensation_inertial, speed_compensation_energy);
  vario_pressure_unfiltered = pressure_speedcomp_fusioner.get_value() - vario_uncompensated_pressure; // -> positive on positive energy gain
  vario_averager_pressure.respond ( vario_pressure_unfiltered);
}

void variometer_t::reset(float pressure_negative_altitude)
{
  KalmanVario_pressure.reset( pressure_negative_altitude, - GRAVITY);
}
