/***********************************************************************//**
 * @file		KalmanVario.cpp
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

#include <KalmanVario.h>

ROM float KalmanVario_t::Gain[N][L]= //!< Kalman Gain for 100Hz sampling rate
    {
	   0.022706480781195f,   0.000238300640696f,
	   0.026080120255934f,   0.008557096024865f,
	   0.012200483136450f,   0.282217429952530f,
	  -0.011857330213848f,   0.000264240373951f
    };

float KalmanVario_t::update( const float altitude, const float acceleration)
{
  // predict x[] by propagating it through the system model
  float x_est_0 = x[0] + Ta * x[1] + Ta_s_2 * x[2];
  float x_est_1 = x[1] + Ta * x[2];
  float x_est_2 = x[2];
  float x_est_3 = x[3];

  // the altitude measurement is compared with the estimate at its time of validity
  head = ( head + 1) % HISTORY;
  history[head] = x_est_0;
  float innovation_x = altitude     - history[ ( head + HISTORY - delay) % HISTORY];
  float innovation_a = acceleration - x_est_2 - x_est_3;

  // x[] correction
  x[0] = x_est_0 + Gain[0][0] * innovation_x + Gain[0][1] * innovation_a;
  x[1] = x_est_1 + Gain[1][0] * innovation_x + Gain[1][1] * innovation_a;
  x[2] = x_est_2 + Gain[2][0] * innovation_x + Gain[2][1] * innovation_a;
  x[3] = x_est_3 + Gain[3][0] * innovation_x + Gain[3][1] * innovation_a;

  if( delay > 0)
    {
      // the correction applies to the past estimates as well (error constant over the delay),
      // else the same residual would be corrected again in the next samples
      const float altitude_correction = x[0] - x_est_0;
      const float velocity_correction = x[1] - x_est_1;
      for( unsigned k = 0; k <= delay; ++k)
	history[ ( head + HISTORY - k) % HISTORY] += altitude_correction - (float)k * Ta * velocity_correction;
    }

  return x[1]; // return velocity
}
