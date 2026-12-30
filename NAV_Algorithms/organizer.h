/***********************************************************************//**
 * @file		organizer.h
 * @brief		combine algorithms to be used by the flight sensor
 * @author		Dr. Klaus Schaefer
 * @copyright 		Copyright 2026 Dr. Klaus Schaefer. All rights reserved.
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

#ifndef ORGANIZER_H_
#define ORGANIZER_H_

#include <variometer.h>
#include "data_structures.h"
#include "navigator.h"
#include "GNSS_delay.h"
#include "earth_induction_model.h"
#include "sensor_orientation_setup.h"
#include "system_state.h"
#include "communicator_command.h"
#include "abstract_EEPROM_storage.h"
#include "flexible_file_format.h"

typedef enum
{
  FRONT_UP,
  FRONT_DOWN,
  RIGHT_UP,
  RIGHT_DOWN,
  BOTTOM_UP,
  BOTTOM_DOWN,
  INVALID
} attitude_t;

typedef enum
{
  WAITING,
  ACTIVE,
  DONE
} acceleration_calibrator_state;

class vector_average_organizer_t
{
public:
  vector_average_organizer_t( void)
  : source(0),
    destination(0),
    sum(0),
    counter(0)
  {}

  float3vector * source;
  float3vector * destination;
  float3vector sum;
  unsigned counter;

};

class input_data_t
{
public:
  flexible_log_file_record_type type;
  void * data;
};

//! set of algorithms and data to be used by Larus flight sensor
class organizer_t
{
public:
  organizer_t(   D_GNSS_coordinates_t &_coordinates, measurement_data_t &_observations);

  //! initialization of the AHRS taking configuration data
  void initialize_before_measurement( void);
  
  //! receiver accuracy estimates, not part of the logged GNSS record,
  //! call before on_new_information() with the GNSS record
  void update_GNSS_noise( const GNSS_noise_t &noise)
  {
    navigator.update_GNSS_noise( noise);
  }

  // poor man's RTTI input ;-)
  bool on_new_information( const input_data_t &input)
  {
    switch( input.type)
    {
      case IMU_DATA:
	{
	  imu_data_timed_t &my_data = *(imu_data_timed_t *)(input.data);
	  return on_new_information( my_data);
	}
	break;
      case MAGNETOMETER_DATA:
	{
	  magnetometer_data_timed_t &my_data = *(magnetometer_data_timed_t *)(input.data);
	  return on_new_information( my_data);
	}
	break;
      case PRESSURE_DATA:
	{
	  pressure_data_timed_t &my_data = *( pressure_data_timed_t *)(input.data);
	  return on_new_information( my_data);
	}
	break;
      case SUPPLEMENTARY_DATA:
	{
	  supplementary_data_t &my_data = *( supplementary_data_t *)(input.data);
	  return on_new_information( my_data);
	}
	break;
      case D_GNSS_DATA:
	{
	  D_GNSS_coordinates_t &my_data = *(D_GNSS_coordinates_t *)(input.data);
	  return on_new_information( my_data);
	}
	break;
      case SENSOR_STATUS:
	{
	  uint32_t &my_data = *(uint32_t *)(input.data);
	  return on_new_information( my_data);
	}
	break;
      case GNSS_ACC: // precedes the GNSS record of the same epoch, as in the firmware
	{
	  update_GNSS_noise( *(GNSS_noise_t *)(input.data));
	  return true;
	}
	break;
      // record types that are no input data for the organizer
      case FILE_FORMAT_VERSION:
      case LARUS_DESCRIPTION:
      case EEPROM_FILE:
      case EEPROM_FILE_RECORD:
      case RUNTIME_EVENT_MARKER:
      case FLIGHT_EVENT:
      case MEMORY_STATUS:
      case BASIC_SENSOR_DATA:
      case GNSS_DATA:
      case D_GNSS_ACC:
      case CRASH_LOG_REGISTERS:
      case RTOS_TRACE_DATA:
      case SYSTEM_STATE_VECTOR:
      case FLASH_DUMP_SECTION:
      default:
	return false;
	break;
    }
  }

  //! write the output data for the SIL environment
    void report_data ( state_vector_t &data)
    {
      navigator.report_data ( data);
      observations.static_sensor_temperature = sensor_temperature;
      observations.supply_voltage = supply_voltage;
    }

    const navigator_t & get_navigator( void) const
    {
      return navigator;
    }

    void cleanup_after_landing( void)
    {
      navigator.cleanup_after_landing();
    }

    //! handle external command
    //! @return true if significant changes in configuration were made
    bool on_command( communicator_command_t command);

    bool landing_has_been_detected( void)
    {
      if( landing_detected)
	{
	  landing_detected = false;
	  return true;
	}
      return false;
    }

// *************************************************************************************
private:

  bool on_new_information( const imu_data_timed_t &input)
  {
    update_at_100_Hz( input, external_mag_measurement);
    IMU_data_timestamp = input.timestamp;
    ++ counter_10Hz;
    if( counter_10Hz >= 10)
      {
	counter_10Hz = 0;
	update_status_flags();
	landing_detected = navigator.update_at_10Hz ();
	if( landing_detected)
	    cleanup_after_landing ();
      }
    return true;
  }

  bool on_new_information( const magnetometer_data_timed_t &input)
  {
    external_mag_measurement = input;
    return true;
  }

  bool on_new_information( const pressure_data_timed_t &input)
  {
    on_new_static_pressure( input.absolute_pressure);
    on_new_pitot_pressure( input.dynamic_pressure);
    pressure_data_timestamp = input.timestamp;
    return true;
  }

  bool on_new_information( const supplementary_data_t &input)
  {
    sensor_temperature = input.sensor_temperature;
    supply_voltage = input.supply_voltage;
    return true;
  }

  //! date for the magnetic model: the GNSS year is 2-digit (uint8_t, years since 2000)
  static float decimal_year( const D_GNSS_coordinates_t &c)
  {
    if( c.month < 1 || c.month > 12) // no plausible date: use the navigator default
      return 2027.0f;
    return 2000.0f + (float)c.year + ((float)c.month - 1.0f + ((float)c.day - 1.0f) / 31.0f) / 12.0f;
  }

  bool on_new_information( const D_GNSS_coordinates_t &input)
  {
    update_GNSS_data( input);
    if( (input.sat_fix_type & 0x03) > 0) // have sat fix ?
      {
	if( // we already have pressure measurements and IMU data
	      state == VIRGIN
	    and
	      IMU_data_timestamp != 0
	    and
	      pressure_data_timestamp != 0
	    )
	  {
	    state =INITIALIZED;
	    initialize_after_first_measurement();
	  }

	++magnetic_induction_update_counter;
	if( magnetic_induction_update_counter > MAGNETIC_UPDATE_TIME_TENTH_SECS)
	  {
	    magnetic_induction_update_counter=0;
	    navigator.update_geo_data( (float)(input.latitude), (float)(input.longitude), decimal_year( input));
	  }
      }
    return true;
  }

  bool on_new_information( const uint32_t)
  {
    return true;
  }

  void update_status_flags( void)
      {
        if ( navigator.get_speed_accuracy_bad_status() == true )
          update_system_state_set(GNSS_VELOCITY_ACCURACY_BAD);
        else
          {
    	update_system_state_clear(GNSS_VELOCITY_ACCURACY_BAD);

          }

        if ( navigator.get_magnetic_disturbance_bad_status() == true )
    	update_system_state_set(MAGNETIC_DISTURBANCE_BAD);
        else
          {
    	update_system_state_clear(MAGNETIC_DISTURBANCE_BAD);
          }

        bool GNSS_available = (system_state & GNSS_AVAILABLE) != 0;
        if( navigator.is_airborne() && navigator.get_system_error_condition( GNSS_available))
          {
    	if( system_error_counter < SYSTEM_ERROR_DELAY_TENTH_SECS)
    	  ++system_error_counter;
    	else
    	  update_system_state_set(SYSTEM_ERROR);
          }
        else
          {
    	system_error_counter = 0;
    	update_system_state_clear(SYSTEM_ERROR);
          }
      }

  void tune_pressure_gauges( void)
  {
    pitot_offset= configuration (PITOT_OFFSET);
    pitot_span 	= configuration (PITOT_SPAN);
    QNH_offset	= configuration (QNH_OFFSET);
  }

  void tune_filters( void)
  {
    navigator.tune();
  }

  //! attitude setup after getting the first set of acceleration an magnetic data
  void initialize_after_first_measurement( void);

  //! update the navigator taking the current pressure measurement
  void on_new_static_pressure( float static_pressure)
  {
    navigator.update_pressure( static_pressure - QNH_offset);
  }

  //! update the navigator taking the current pressure measurement
  void on_new_pitot_pressure( float pitot_pressure)
  {
    navigator.update_pitot ( ( pitot_pressure - pitot_offset) * pitot_span);
  }

  // initialization of the AHRS attitude if the roll pitch heading angles are known
  void set_attitude ( float roll, float pitch, float present_heading)
  {
    navigator.set_attitude ( roll, pitch, present_heading);
  }

  //! all that needs to be done when a new data set comes from the GNSS receiver
  void update_GNSS_data( const D_GNSS_coordinates_t &coordinates)
  {
    navigator.update_GNSS_data( coordinates, GNSS_delay_deviation_ms( IMU_data_timestamp, coordinates));
  }

  //! the "FAST" update of the observed properties
  void update_at_100_Hz( const imu_data_timed_t &m, const magnetometer_data_timed_t &x_mag);

private:
  void update_sensor_orientation_data( const vector_average_collection_t & values);
  void fine_tune_sensor_orientation( const vector_average_collection_t & values);
  acceleration_calibrator_state manage_acceleration_calibration( const float3vector &acceleration);
  bool manage_attitude_setup_in_progress( void);

  //! apply accelerometer calibration: per axis bias / g and sensitivity
  bool set_acceleration_calibration( const float calibration[6])
  {
    for( unsigned i=0; i<3; ++i)
      {
	float bias = calibration[2*i];
	float sensitivity = calibration[2*i + 1];
	if( ! ( ( bias > -MAX_ACCELERATION_BIAS) && ( bias < MAX_ACCELERATION_BIAS)
	    && ( sensitivity > MIN_ACCELERATION_SENSITIVITY) && ( sensitivity < MAX_ACCELERATION_SENSITIVITY) ) )
	  return false; // implausible (or NaN): keep present values
      }

    for( unsigned i=0; i<3; ++i)
      {
	accelerometer_offset[i] = calibration[2*i];
	accelerometer_gain[i] = calibration[2*i + 1];
      }
    return true;
  }

  float3vector calibrate_acceleration( const float3vector &acc_readings)
  {
    // acceleration sensor calibration
    float3vector acc = acc_readings;
    acc -= accelerometer_offset;
    acc = acc.element_wise_multiply( accelerometer_gain);
    return acc;
  }

  float3vector make_body_acceleration( const float3vector &acc_readings)
  {
    float3vector acc = calibrate_acceleration( acc_readings);

    // rotate sensor coordinates into airframe coordinates
    acc  = sensor_mapping * acc;

    return acc;
  }

  D_GNSS_coordinates_t &coordinates;
  measurement_data_t &observations;
  navigator_t navigator; 	//!< the container for all the algorithms
  float3matrix sensor_mapping; 	//!< sensor -> airframe rotation matrix
  float pitot_offset; 		//!< pitot pressure sensor offset
  float pitot_span;   		//!< pitot pressure sensor span factor
  float3vector accelerometer_offset;	//!< zero G reading of the accelerometers
  float3vector accelerometer_gain;	//!< gain factor to be applied to the accelerometers
  float QNH_offset;   		//!< static pressure sensor offset

  unsigned magnetic_induction_update_counter; //!< timer for declination+inclination update
  unsigned system_error_counter; //!< duration of the present in-flight error / 0.1s
  vector_average_organizer_t vector_average_organizer;
  vector_average_collection_t vector_average_collection;
  bool fine_tune_sensor_attitude_in_progress;

  unsigned acceleration_calibration_time_to_go;
  attitude_t attitude_in_progress;
  float acceleration_sums[6];

  unsigned acceleration_measurement_complete; //!< bitfield
  unsigned acceleration_count_down;

  magnetometer_data_timed_t external_mag_measurement;
  unsigned counter_10Hz;
  int32_t IMU_data_timestamp;
  int32_t pressure_data_timestamp;
  float sensor_temperature;
  float supply_voltage;
  enum
  {
    VIRGIN,
    INITIALIZED,
  } state;
  bool landing_detected;
  };
#endif /* ORGANIZER_H_ */
