/***********************************************************************//**
 * @file		atmosphere.h
 * @brief		computes properties of earth's atmosphere
 * @author		Dr. Klaus Schaefer
 * @copyright 		Copyright 2021 Dr. Klaus Schaefer. All rights reserved.
 * 			air density formula developed by Philipp Puetz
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

#ifndef APPLICATION_ATMOSPHERE_H_
#define APPLICATION_ATMOSPHERE_H_

#include "embedded_math.h"
#include "system_configuration.h"
#include "NAV_tuning_parameters.h"
#include <air_density_observer.h>
#include "air_density_rls.h"
#include "signal_flight_event.h"

#define RECIP_STD_DENSITY_TIMES_2 1.632f

/*! The density model in use follows the density measurements smoothly:
 *  first-order IIR filter on the model coefficients, update_density() is called at 10 Hz.
 *  The model is linear in its coefficients, so this equals filtering the model density at every altitude:
 *  altitude changes pass without delay, only the model updates are smoothed (no TAS steps). */
#define DENSITY_MODEL_TIME_CONSTANT	60.0f // seconds
#define DENSITY_MODEL_IIR_FACTOR	( 0.1f / DENSITY_MODEL_TIME_CONSTANT)

/*! density measurement: 0 = least-square fits over altitude windows (stage 1) and density over altitude (stage 2),
 *  1 = online fit of the static pressure over the whole flight (air_density_rls.h, includes c * q and lag) */
#ifndef AIR_DENSITY_RLS
#define AIR_DENSITY_RLS 1
#endif
//! the density model is extrapolated with the standard atmosphere shape beyond the fitted altitude range +- this
#define DENSITY_MODEL_EXTRAPOLATION	300.0f // m

/*! The gas constant of dry air in J/kg/K */
#define GAS_CONST_DRY_AIR	287.058f
/*! The gas constant of water vapor in J/kg/K */
#define GAS_CONST_WATER_VAPOR	461.523f
/*! The ratio of the gas constant of dry air to the gas contant of water vapor */
#define ONE_MINUS_RATIO_GAS_CONSTANTS 0.378f
/*! The offest for the conversion from degree celsius to kelvin */
#define CELSIUS_TO_KELVIN_OFFSET 273.15f

//! Maintenance of atmosphere data like pressure, density etc.
class atmosphere_t
{
public:
  atmosphere_t( float p_abs)
  :
    pressure ( p_abs),
    density_correction_factor( ONE),
    density_offset( ZERO),
    density_slope( ZERO),
    density_correction_target( ONE),
    density_offset_target( ZERO),
    density_slope_target( ZERO),
    linear_density_model_target_available( false),
    linear_density_model_active( false),
    GNSS_altitude_based_density_available(false),
    GNSS_altitude_based_density(1.2255f),
    weight_sum(0.0f),
    density_measurement_number(0),
    density_factor_weighed_sum(0.0f),
    model_min_altitude( -1e5f),
    model_max_altitude( 1e5f)
  {
  }
  //! call at 10 Hz
  void update_density( float GNSS_altitude, bool valid)
  {
    // let the model coefficients follow the measurement results
    density_correction_factor +=
	( density_correction_target - density_correction_factor) * DENSITY_MODEL_IIR_FACTOR;

    if( linear_density_model_target_available)
      {
	if( ( not linear_density_model_active) and valid)
	  {
	    // start the linear model as the tangent of the present model at the present altitude: no step
	    density_slope  = density_correction_factor * get_std_density_derivative( GNSS_altitude);
	    density_offset = density_correction_factor * get_std_density( GNSS_altitude)
			     - density_slope * GNSS_altitude;
	    linear_density_model_active = true;
	  }
	if( linear_density_model_active)
	  {
	    density_offset += ( density_offset_target - density_offset) * DENSITY_MODEL_IIR_FACTOR;
	    density_slope  += ( density_slope_target  - density_slope)  * DENSITY_MODEL_IIR_FACTOR;
	  }
      }

    if( valid)
      {
	if( linear_density_model_active) // density over altitude model available
	  {
	    float model_altitude = GNSS_altitude;
	    if( model_altitude < model_min_altitude)
	      model_altitude = model_min_altitude;
	    if( model_altitude > model_max_altitude)
	      model_altitude = model_max_altitude;
	    GNSS_altitude_based_density = density_offset + density_slope * model_altitude;
	    if( model_altitude != GNSS_altitude) // outside the fitted range: standard atmosphere shape
	      GNSS_altitude_based_density *= get_std_density( GNSS_altitude) / get_std_density( model_altitude);
	  }
	else
	  {
	    GNSS_altitude_based_density = get_std_density( GNSS_altitude) * density_correction_factor;
	  }
	GNSS_altitude_based_density_available = true;
      }
    else
      GNSS_altitude_based_density_available = false;
  }
  void initialize( float altitude)
  {
    air_density_observer.initialize(altitude);
#if AIR_DENSITY_RLS
    air_density_rls.reset();
#endif
  }
  void set_pressure( float p_abs)
  {
    pressure = p_abs;
  }
  float get_pressure( void) const
  {
    return pressure;
  }
  float get_std_density( float GNSS_altitude)
  {
    float std_density =
	0.000000003547494f * GNSS_altitude * GNSS_altitude
	-0.000115412739613f * GNSS_altitude + 1.224096628212817f;
    return std_density;
  }
  //! d std_density / d altitude
  float get_std_density_derivative( float GNSS_altitude)
  {
    return 2.0f * 0.000000003547494f * GNSS_altitude - 0.000115412739613f;
  }
  float get_pressure_density( float static_pressure)
  {
    return 1.0496346613e-5f * static_pressure + 0.1671546011f;
  }
  float get_density( void) const
  {
    if( GNSS_altitude_based_density_available)
      return GNSS_altitude_based_density;
    else
      return  (1.0496346613e-5f * pressure + 0.1671546011f) * density_correction_factor;
  }
  float get_negative_pressure_altitude( void) const
  {
    float tmp = 8.104381531e-4f * pressure;
    return - tmp * tmp  + 0.20867299170f * pressure - 14421.43945f;
  }
  float get_TAS_from_dynamic_pressure( float dynamic_pressure) const
  {
    return SQRT( 2 * dynamic_pressure / get_density());
  }
  float get_IAS_from_dynamic_pressure( float dynamic_pressure) const
  {
    return SQRT( dynamic_pressure * RECIP_STD_DENSITY_TIMES_2);
  }

  //! call at 10 Hz when airborne with GNSS fix
  void air_density_metering (float pressure, float MSL_altitude, float IAS, float dynamic_pressure, float climb_rate)
  {
#if AIR_DENSITY_RLS
    (void)IAS;
    bool new_model = air_density_rls.update( pressure, MSL_altitude, dynamic_pressure, climb_rate);
    if( air_density_rls.is_available())
      {
	// the fitted altitude range grows with every sample, also while no new model is published
	model_min_altitude = air_density_rls.get_min_altitude() - DENSITY_MODEL_EXTRAPOLATION;
	model_max_altitude = air_density_rls.get_max_altitude() + DENSITY_MODEL_EXTRAPOLATION;
      }
    if( new_model)
      {
	// new targets only, update_density() lets the model in use follow smoothly
	density_offset_target = air_density_rls.get_density_offset();
	density_slope_target = air_density_rls.get_density_slope();
	if( not linear_density_model_target_available)
	  signal_logger_event( AIR_DENSITY_MODIFIED | 0x300);
	linear_density_model_target_available = true;
      }
#else
    (void)dynamic_pressure;
    (void)climb_rate;
    air_data_result result = air_density_observer.feed_metering ( pressure, MSL_altitude, IAS);
    if (result.valid)
      {
	// new targets only, update_density() lets the model in use follow smoothly
	if( result.density_slope != ZERO) // we have at least three density measurements
	  {
	    density_offset_target = result.density_offset;
	    density_slope_target = result.density_slope;
	    linear_density_model_target_available = true;
	    signal_logger_event( AIR_DENSITY_MODIFIED | 0x200);
	  }
	else
	  {
	    density_correction_target = result.density_correction;
	    signal_logger_event( AIR_DENSITY_MODIFIED | 0x100);
	  }
      }
#endif
  }

private:
  float calculateGasConstantHumAir(
      float humidity, float pressure, float temperature);
  float calculateAirDensity(
      float humidity, float pressure, float temperature);
  float calculateSaturationVaporPressure(float temp);
  float pressure;
  float density_correction_factor;	//!< in use, follows density_correction_target
  float density_offset;			//!< in use, follows density_offset_target
  float density_slope;			//!< in use, follows density_slope_target
  float density_correction_target;	//!< latest measurement result
  float density_offset_target;		//!< latest density over altitude fit
  float density_slope_target;		//!< latest density over altitude fit
  bool linear_density_model_target_available;
  bool linear_density_model_active;
  air_density_observer_t air_density_observer;
#if AIR_DENSITY_RLS
  air_density_rls_t air_density_rls;
#endif
  bool GNSS_altitude_based_density_available;
  float GNSS_altitude_based_density;
  air_data_result first_result;
  float weight_sum;
  uint8_t density_measurement_number;
  float density_factor_weighed_sum;
  float model_min_altitude;	//!< density model: fitted altitude range - extrapolation margin
  float model_max_altitude;
};

#endif /* APPLICATION_ATMOSPHERE_H_ */
