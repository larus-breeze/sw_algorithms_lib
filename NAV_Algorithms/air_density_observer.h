/***********************************************************************//**
 * @file		air_density_observer.h
 * @brief		air-density measurement (interface)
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

#ifndef AIR_DENSITY_OBSERVER_H_
#define AIR_DENSITY_OBSERVER_H_

#include "pt2.h"
#include "Linear_Least_Square_Fit.h"
#include "trigger.h"

#define ALTITUDE_TRIGGER_HYSTERESIS	50.0f
#define MAX_ALLOWED_SLOPE_VARIANCE	1e-4f // (Pa/m)^2, pressure over altitude
#define MINIMUM_ALTITUDE_RANGE		250.0f
#define MAXIMUM_ALTITUDE_RANGE		500.0f
#define AIR_DENSITY_DECIMATION		20

// The static pressure error depends on the dynamic pressure (glider-specific, measured -0.1 ... +0.05 * q).
// Pressure samples are only taken at low airspeed: IAS <= gate * IAS reference,
// the reference being the lower envelope of the IAS (circling / slow-flight speed).
#define AIR_DENSITY_IAS_GATE		1.15f
#define IAS_REFERENCE_DOWN_FACTOR	0.01f		// @ 10 Hz: time constant 10 s
#define IAS_REFERENCE_UP_FACTOR		(1.0f / 3000.0f)	// @ 10 Hz: time constant 300 s

//! Maintains offset and slope of the air density measurement
class air_data_result
{
public:
  air_data_result( void)
    : density_correction( ONE),
      density_slope( ZERO),
      density_offset( ZERO),
      QFF(101325.0f),
      valid( false)
  {}
  float density_correction;
  float density_slope;
  float density_offset;
  float QFF;
  bool valid;
};

//! Measures air density and reference pressure
class air_density_observer_t
{
public:
  air_density_observer_t (void)
  : min_altitude( 10000.0f),
    max_altitude( ZERO),
    altitude_trigger( ALTITUDE_TRIGGER_HYSTERESIS),
    decimation_counter( 20),
    altitude_decimation_filter( 1.0f / AIR_DENSITY_DECIMATION * 0.25f),
    pressure_decimation_filter( 1.0f / AIR_DENSITY_DECIMATION * 0.25f),
    IAS_reference( ZERO)
  {
  }
  //! call at 10 Hz when airborne
  air_data_result feed_metering( float pressure, float MSL_altitude, float IAS);

  void initialize( float altitude)
  {
    altitude_trigger.initialize(altitude);
    min_altitude = max_altitude = altitude;
    density_QFF_calculator.reset();
    IAS_reference = ZERO;
  }
private:
  linear_least_square_fit< float> density_QFF_calculator;	//!< static pressure / Pa over GNSS altitude / m
  linear_least_square_fit< float> density_over_altitude_fit;	//!< density / kg/m^3 over altitude / m
    float min_altitude;
    float max_altitude;
    trigger altitude_trigger;
    unsigned decimation_counter;
    pt2 <float, float> altitude_decimation_filter;
    pt2 <float, float> pressure_decimation_filter;
    float IAS_reference; //!< lower envelope of the IAS
};

#endif /* AIR_DENSITY_OBSERVER_H_ */
