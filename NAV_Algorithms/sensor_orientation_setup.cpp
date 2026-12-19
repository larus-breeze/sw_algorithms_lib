/***********************************************************************//**
 * @file		sensor_orientation_setup.cpp
 * @brief		helper functions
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

#include "data_structures.h"
#include "navigator.h"
#include "sensor_orientation_setup.h"
#include "compass_calibrator_3D.h"
#include "abstract_EEPROM_storage.h"

  //! calibrations stored by firmware before the microtesla induction (expected field = unit vector)
  //! have a gain below gain_limit (which depends on the raw data unit of the sensor): scale them to the average earth field
  static void convert_legacy_calibration( float * c, float gain_limit)
  {
    float square_sum = ZERO;
    for( unsigned axis = 0; axis < 3; ++axis)
      for( unsigned k = 1; k < 4; ++k) // gains only, skip the offset
	square_sum += SQR( c[ axis * 4 + k]);

    if( SQRT( square_sum / 3.0f) < gain_limit)
      for( unsigned i = 0; i < 12; ++i)
	c[i] *= EARTH_INDUCTION_AVERAGE;
  }

  void setup_compass_calibrator_3d( void)
  {
    float compass_calibrator_3d_data [ 12];
    bool using_orientation_defaults = false;

    bool parameters_available = permanent_data_file.retrieve_data( MAG_SENSOR_XFER_MATRIX, 12, compass_calibrator_3d_data);

    if( not parameters_available) // use sensor orientation data as a first approximation for the sensor transfer matrix
	{
	  float roll, pitch, yaw;

	  permanent_data_file.retrieve_data( SENS_TILT_ROLL,  1, &roll);
	  permanent_data_file.retrieve_data( SENS_TILT_PITCH, 1, &pitch);
	  permanent_data_file.retrieve_data( SENS_TILT_YAW,   1, &yaw);

	  float3matrix rotation_matrix;
	  quaternion<float> q;
	  q.from_euler ( roll, pitch, yaw);
	  q.get_rotation_matrix ( rotation_matrix);

	  compass_calibrator_3d_data[0] = ZERO;
	  compass_calibrator_3d_data[1] = rotation_matrix.e[0][0];
	  compass_calibrator_3d_data[2] = rotation_matrix.e[0][1];
	  compass_calibrator_3d_data[3] = rotation_matrix.e[0][2];

	  compass_calibrator_3d_data[4] = ZERO;
	  compass_calibrator_3d_data[5] = rotation_matrix.e[1][0];
	  compass_calibrator_3d_data[6] = rotation_matrix.e[1][1];
	  compass_calibrator_3d_data[7] = rotation_matrix.e[1][2];

	  compass_calibrator_3d_data[8] = ZERO;
	  compass_calibrator_3d_data[9]  = rotation_matrix.e[2][0];
	  compass_calibrator_3d_data[10] = rotation_matrix.e[2][1];
	  compass_calibrator_3d_data[11] = rotation_matrix.e[2][2];

	  using_orientation_defaults = true; // unit gain: converted to microtesla below
	}
    convert_legacy_calibration( compass_calibrator_3d_data, LEGACY_CALIBRATION_GAIN_LIMIT);
    compass_calibrator_3D.set_current_parameters( compass_calibrator_3d_data, using_orientation_defaults);

    parameters_available = permanent_data_file.retrieve_data( EXT_MAG_SENSOR_XFER_MATRIX, 12, compass_calibrator_3d_data);
    if( parameters_available)
      {
	// the external magnetometer delivers microtesla: a valid calibration has gains of about 1
	convert_legacy_calibration( compass_calibrator_3d_data, LEGACY_EXT_CALIBRATION_GAIN_LIMIT);
	external_compass_calibrator_3D.set_current_parameters( compass_calibrator_3d_data);
      }

  }




