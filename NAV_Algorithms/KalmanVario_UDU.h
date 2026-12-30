/***********************************************************************//**
 * @file		KalmanVario_UDU.h
 * @brief		GNSS vertical channel with time-varying Kalman gain (INSLIB UDU)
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

 * GNSS + INS vertical channel of the variometer (replaces the former
 * KalmanVario_PVA_t with fixed steady-state gain):
 *
 * - states (NED): negative altitude, velocity down,
 *   correction of the measured vertical acceleration (bias, attitude error)
 * - the vertical acceleration (gravity included) is the control input of the
 *   prediction @ 100 Hz, as in INSLIB baro_alt
 * - GNSS altitude and vertical velocity are fused only at real GNSS epochs,
 *   the velocity weighted with the receiver's speed accuracy
 * - GNSS measurements are delayed: their residual is formed against the state
 *   at the time of validity and fused into the present state (as ins_vel)
 * - covariance in UDU factors (INSLIB kalman_udu), outliers chi2-downweighted
 **************************************************************************/

#ifndef NAV_ALGORITHMS_KALMANVARIO_UDU_H_
#define NAV_ALGORITHMS_KALMANVARIO_UDU_H_

#include <stdint.h>

class KalmanVario_UDU_t
{
public:
  enum { N = 3, HISTORY = 64 }; //!< states, state history @ 100 Hz (> maximum GNSS delay)
  enum state { NEGATIVE_ALTITUDE, VELOCITY_DOWN, ACCELERATION_CORRECTION };

  //! tuning, continuous-time noise densities are scaled with the sampling time
  struct config_t
  {
    float acc_noise;		//!< vertical acceleration error density, m/s^2/sqrt(Hz)
    float acc_correction_drift;	//!< random walk of the acceleration correction, m/s^2/sqrt(Hz)
    float altitude_process_noise;	//!< small direct altitude noise, m/sqrt(Hz)
    float altitude_stddev;	//!< GNSS altitude measurement, m
    float velocity_stddev_factor;	//!< vertical velocity stddev = factor * speed accuracy
    float velocity_stddev_min;	//!< lower limit of the velocity stddev, m/s
    float chi2_threshold;	//!< innovation gate (downweighting), 0: off
  };
  static const config_t default_config;

  KalmanVario_UDU_t( const config_t &configuration = default_config);

  //! GNSS measurement age, 10 ms .. (HISTORY-1) * 10 ms
  void set_GNSS_delay_ms( unsigned delay_ms);

  /**
   * @brief update @ 100 Hz
   * @param acceleration_down	vertical specific force in NED incl. gravity (body2nav * acc)
   * @param GNSS_new		a new GNSS epoch has arrived since the last call
   * @param GNSS_fix		GNSS solution valid
   * @param delay_deviation_ms	added to the GNSS measurement age, for this epoch only
   */
  void update( float acceleration_down, bool GNSS_new, bool GNSS_fix,
	       float GNSS_negative_altitude, float GNSS_velocity_down, float speed_accuracy,
	       int delay_deviation_ms = 0);

  bool is_valid( void) const
  {
    return initialized;
  }
  float get_x( state index) const
  {
    return x[index];
  }
  //! net vertical acceleration down (gravity removed, correction applied, unfiltered:
  //! the vibration is real sensor motion, smoothing it here would delay the velocity)
  float get_acceleration_down( void) const
  {
    return net_acceleration_down;
  }
  //! 1 sigma of the vertical velocity, m/s
  float get_velocity_stddev( void) const;

private:
  void initialize( float negative_altitude, float velocity_down);
  void predict( float net_acceleration);
  bool fuse( unsigned index, float residual, float variance);
  void realign_altitude( float offset);

  config_t config;
  float x[N];
  float U[N * N];	//!< unit upper triangular covariance factor, column-major (INSLIB)
  float d[N];		//!< diagonal covariance factor
  float history[HISTORY][2]; //!< negative altitude and velocity down after each prediction
  unsigned head;	//!< index of the newest history entry
  unsigned GNSS_delay_ms;
  unsigned samples_without_fix;
  unsigned altitude_outlier_count;	//!< consecutive GNSS altitudes on the innovation gate ...
  int altitude_outlier_sign;		//!< ... with this residual sign
  bool initialized;
  float net_acceleration_down;
};

#endif /* NAV_ALGORITHMS_KALMANVARIO_UDU_H_ */
