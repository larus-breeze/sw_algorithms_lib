/***********************************************************************//**
 * @file		KalmanVario.h
 * @brief		Kalman filter for variometer (interface)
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

#ifndef APPLICATION_KALMANVARIO_H_
#define APPLICATION_KALMANVARIO_H_

#include "embedded_memory.h"
#include "embedded_math.h"
#include <stdint.h>
#include "system_configuration.h"

/**
 * @brief Kalman-filter-based sensor fusion observer for variometer
 *
 * Blend vertical acceleration inclusive gravity with altitude data
 * to provide UN-compensated variometer plus vertical net acceleration w/o gravity
 */
class KalmanVario_t
{
private:

  // constants
  enum
  {
    N = 4,  //!< size of state vector x = { altitude, vario, vertical-acceleration, acceleration-offset }
    L = 2,  //!< number of measurement channels = { altitude, vertical_acceleration_measurement }
    HISTORY = 64 //!< altitude history @ 100 Hz for the measurement delay compensation
  };
  static constexpr float Ta = 0.01f; 			//!< sampling rate
  static constexpr float Ta_s_2 = Ta * Ta / 2.0f; 	//!< sampling rate
  static ROM float Gain[N][L];				//!< Pre-computed Kalman Gain

  // variables
  float x[N];	//!< state vector: altitude, vario, acceleration, acceleration offset
  float history[HISTORY]; //!< predicted altitude of the last samples, corrected later on
  unsigned head;	//!< index of the newest history entry
  unsigned delay;	//!< altitude measurement delay in samples, 0 = none

public:
  typedef enum// state vector components
  {
    ALTITUDE, VARIO, ACCELERATION_OBSERVED, ACCELERATION_OFFSET
  }  state;

  KalmanVario_t ( float _x=ZERO, float v=ZERO, float a=ZERO, float a_offset=ZERO)
    : x{_x, v, a, a_offset},
      head( 0),
      delay( 0)
  {
    for( unsigned i = 0; i < HISTORY; ++i)
      history[i] = _x;
  }

  void reset(  const float altitude, const float acceleration_offset)
  {
    x[0] = altitude;
    x[1] = 0.0f;
    x[2] = 0.0f;
    x[3] = acceleration_offset;
    for( unsigned i = 0; i < HISTORY; ++i)
      history[i] = altitude;
  }

  /**
   * @brief delay of the altitude measurement (pneumatic lag of the static pressure)
   *
   * The altitude residual is formed against the estimate at the time of validity,
   * the correction is applied to the present state (as for the delayed GNSS data
   * in KalmanVario_UDU_t). 0 = no delay compensation.
   */
  void set_delay( float seconds)
  {
    int samples = (int)( seconds / Ta + 0.5f);
    if( samples < 0)
      samples = 0;
    if( samples > HISTORY - 4)
      samples = HISTORY - 4;
    delay = (unsigned)samples;
  }

  float update( const float altitude, const float acceleration);

  inline float get_x( state index) const
  {
    if( index <= ACCELERATION_OFFSET)
      return x[index];
    else
      return x[ACCELERATION_OBSERVED] + x[ACCELERATION_OFFSET]; // = acceleration minus offset
  };
};

#endif /* APPLICATION_KALMANVARIO_H_ */
