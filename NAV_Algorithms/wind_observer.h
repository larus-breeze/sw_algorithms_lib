/***********************************************************************//**
 * @file		wind_observer.h
 * @brief		wind measurement system (interface)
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

#ifndef NAV_ALGORITHMS_WIND_OBSERVER_H_
#define NAV_ALGORITHMS_WIND_OBSERVER_H_

#include "float3vector.h"
#include "pt2.h"
#include "soaring_flight_averager.h"
#include "accumulating_averager.h"
#include "persistent_data.h"
#include "NAV_tuning_parameters.h"

//! mechanisms to filter wind data
class wind_oberserver_t
{
public:
  wind_oberserver_t(float wind_average_TC)
    :wind_resampler_100_10Hz(0.04f),
     instant_wind_averager( configuration( WIND_TC)  < 0.25f
     ? configuration( WIND_TC)
     : (FAST_SAMPLING_TIME / configuration( WIND_TC) ) ),
    wind_average_observer( wind_average_TC), // hard-coded, not changeable
    relative_wind_observer( configuration( MEAN_WIND_TC) < 0.25f
     ? configuration( MEAN_WIND_TC) * 10.0f
     : (SLOW_SAMPLING_TIME / configuration( MEAN_WIND_TC) ) ),
    circling_wind_averager(),
    circling_state( STRAIGHT_FLIGHT),
    old_circling_state( STRAIGHT_FLIGHT),
    wind_correction_nav(),
    circle_mean_weight( 0.0f),
    circling_average_weight( 0.0f)
  {}

  void tune( void)
  {
    instant_wind_averager.tune( configuration( WIND_TC)  < 0.25f
    ? configuration( WIND_TC)
    : (FAST_SAMPLING_TIME / configuration( WIND_TC) ) );
   wind_average_observer.tune( configuration( MEAN_WIND_TC) < 0.25f
    ? configuration( MEAN_WIND_TC)
    : (SLOW_SAMPLING_TIME / configuration( MEAN_WIND_TC) ) );
   relative_wind_observer.tune( configuration( MEAN_WIND_TC) < 0.25f
    ? configuration( MEAN_WIND_TC) * 10.0f
    : (SLOW_SAMPLING_TIME / configuration( MEAN_WIND_TC) ) );
  }

  //! wind reported to the user: short-term average in straight flight, last circle mean otherwise.
  //! Crossfaded over WIND_BLEND_TIME, a hard switch made the output jump by up to 10 m/s
  float3vector get_instant_value( void) const
  {
    return blend( instant_wind_averager.get_output(), wind_average_observer.get_output(), circle_mean_weight);
  }

  //! average wind: circling wind average while circling, soaring flight average otherwise (crossfaded)
  float3vector get_average_value( void) const
  {
    return blend( wind_average_observer.get_output(), circling_wind_averager.get_average(), circling_average_weight);
  }

  void process_at_100_Hz( const float3vector &instant_wind)
  {
    wind_resampler_100_10Hz.respond( instant_wind);
    instant_wind_averager.respond( instant_wind);
  }

  //! AHRS_t: AHRS_type or AHRS_ins_vel_t
  template <class AHRS_t>
  void process_at_10_Hz( const AHRS_t & ahrs)
  {
    circling_state = ahrs.get_circling_state ();
    const float3vector shown_average = get_average_value(); // before this step, seed for a new circle
    step_weight( circle_mean_weight, circling_state != STRAIGHT_FLIGHT);
    step_weight( circling_average_weight, circling_state == CIRCLING);

    float3vector instant_wind = wind_resampler_100_10Hz.get_output();
    wind_average_observer.update(
	instant_wind,
	ahrs.get_euler ().yaw,
	circling_state);

    float3vector relative_wind_NAV  = wind_resampler_100_10Hz.get_output() - wind_average_observer.get_output();
    float3vector relative_wind_BODY =  ahrs.get_body2nav().reverse_map(relative_wind_NAV);

    if( circling_state == STRAIGHT_FLIGHT && old_circling_state == TRANSITION)
      relative_wind_observer.reset({0});

    if(( circling_state == CIRCLING))
      {
        if( old_circling_state == TRANSITION) // when starting to circle
  	{
	  // seed: the average shown so far (= soaring flight average unless circling resumes during the crossfade)
  	  circling_wind_averager.reset( shown_average, 100);
  	  relative_wind_observer.reset({0});
  	}
        else
          {
	    relative_wind_observer.update( relative_wind_BODY, ahrs.get_euler ().yaw, ahrs.get_circling_state ());
	    wind_correction_nav = ahrs.get_body2nav() * relative_wind_observer.get_output();
	    wind_correction_nav[DOWN]=0.0f;

	    circling_wind_averager.update( wind_resampler_100_10Hz.get_output() - wind_correction_nav);
          }
      }

    old_circling_state = circling_state;
  }

  float3vector get_measurement( void) const
  {
    return wind_resampler_100_10Hz.get_output();
  }

  float get_crosswind( void) const
  {
    return relative_wind_observer.get_output()[RIGHT];
  }

  float get_headwind( void) const
  {
    return relative_wind_observer.get_output()[FRONT];
  }

  float3vector get_speed_compensator_wind( void) const
  {
    return wind_average_observer.get_output();
  }


private:
  //! (1 - weight) * a + weight * b, exact a / b at the ends
  static float3vector blend( const float3vector &a, const float3vector &b, float weight)
  {
    if( weight <= 0.0f)
      return a;
    if( weight >= 1.0f)
      return b;
    return a * ( 1.0f - weight) + b * weight;
  }

  //! move weight towards 1 (target true) or 0 at 10 Hz, full range in WIND_BLEND_TIME
  static void step_weight( float &weight, bool target)
  {
    const float step = SLOW_SAMPLING_TIME / WIND_BLEND_TIME;
    if( target)
      weight = ( weight + step < 1.0f) ? weight + step : 1.0f;
    else
      weight = ( weight - step > 0.0f) ? weight - step : 0.0f;
  }

  pt2<float3vector,float> wind_resampler_100_10Hz;
  pt2<float3vector,float> instant_wind_averager;
  soaring_flight_averager< float3vector, true> wind_average_observer; // configure wind average clamping on first circle
  soaring_flight_averager< float3vector, true> relative_wind_observer;
  accumulating_averager < float3vector> circling_wind_averager;
  flight_state_t circling_state;
  flight_state_t old_circling_state;
  float3vector wind_correction_nav;
  float circle_mean_weight;	 //!< get_instant_value(): 0 short-term average, 1 last circle mean
  float circling_average_weight; //!< get_average_value(): 0 soaring flight average, 1 circling wind average
};

#endif /* NAV_ALGORITHMS_WIND_OBSERVER_H_ */
