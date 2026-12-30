/***********************************************************************//**
 * @file		variometer.h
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

#ifndef VARIOMETER_H_
#define VARIOMETER_H_

#include "system_configuration.h"
#include "GNSS.h"
#include "AHRS.h"
#include <differentiator.h>
#include "KalmanVario.h"
#include "KalmanVario_UDU.h"
#include "embedded_math.h"
#include "NAV_tuning_parameters.h"
#include "HP_LP_fusion.h"

#if USE_HARDWARE_EEPROM	== 0
#include "EEPROM_emulation.h"
#endif

#include "pt2.h"
#include "HP_LP_fusion.h"
#include "delay_line.h"

//! this class is responsible for all glider flight data
class variometer_t
{
public:
  variometer_t( void)
  :
    vario_averager_pressure( FAST_SAMPLING_TIME / configuration( VARIO_P_TC)),
    vario_averager_GNSS( FAST_SAMPLING_TIME / configuration( VARIO_TC)),
    kinetic_energy_differentiator( 1.0f, FAST_SAMPLING_TIME),
    KalmanVario_GNSS(),
    specific_energy_differentiator( 1.0f, FAST_SAMPLING_TIME),
    KalmanVario_pressure( 0.0f, 0.0f, 0.0f, - GRAVITY),
    GNSS_INS_speedcomp_fusioner(SPEED_COMPENSATION_FUSIONER_FEEDBACK),
    pressure_speedcomp_fusioner(SPEED_COMPENSATION_FUSIONER_FEEDBACK),
    GNSS_availability_counter(0),
    GNSS_vario_weight(0.0f),
    speed_compensation_INS_GNSS_1(0.0f),
    speed_compensation_kalman_2(0.0f),
    speed_compensation_energy_3(0.0f),
    speed_compensation_projected_4(0.0f),
    vario_pressure_unfiltered(0.0f),
    ins_velocity(),
    ins_acceleration(),
    ins_valid(false)
  {
  };

  void tune( void)
  {
    vario_averager_pressure.tune( FAST_SAMPLING_TIME / configuration( VARIO_P_TC));
    vario_averager_GNSS.tune( FAST_SAMPLING_TIME / configuration( VARIO_TC));
    // same GNSS delay as the AHRS delay lines (10 ms per tap)
    KalmanVario_GNSS.set_GNSS_delay_ms( 10 * ( configuration( GNSS_CONFIGURATION) > (float)GNSS_M9N
					      ? D_GNSS_GNSS_DELAY : SINGLE_GNSS_DELAY));
  }

    //! estimated correction of the vertical acceleration (bias, attitude error), m/s^2 down
    float get_vertical_acceleration_correction( void) const
    {
      return KalmanVario_GNSS.get_x( KalmanVario_UDU_t::ACCELERATION_CORRECTION);
    }

    void update_at_100Hz
    (
	const float3vector &gnss_velocity,
	const float3vector &ahrs_acceleration,	// NAV frame, gravity included
	const float3vector &heading_vector,
	float GNSS_negative_altitude,
	const float3vector &wind_average,
	bool GNSS_fix_avaliable,
	bool GNSS_new,				// new GNSS epoch since the last call
	float GNSS_speed_accuracy,
	int GNSS_delay_deviation_ms = 0		// added to the configured GNSS delay, see GNSS_delay.h
    );

    //! pressure vario, call @ 100 Hz; the AHRS signals may come from a GNSS-free AHRS
    void update_pressure_vario
    (
	float negative_pressure_altitude,
	const float3vector &ahrs_acceleration,	// NAV frame, gravity included
	const float3vector &heading_vector,	// body x axis in NAV frame
	float TAS
    );

    //! INS-GNSS fusion (ins_vel), NED: velocity, net acceleration (bias-corrected, gravity removed)
    //! call @ 100 Hz before update_at_100Hz(). Horizontal channels of the speed compensation,
    //! the vertical channel comes from KalmanVario_GNSS (ins_vel vertical: tested, worse)
    void set_ins_vel( const float3vector &velocity, const float3vector &acceleration, bool valid)
    {
      ins_velocity     = velocity;
      ins_acceleration = acceleration;
      ins_valid        = valid;
    }

    //! the GNSS vario needs no reset: it initializes itself at the first GNSS fix
    void reset(float pressure_negative_altitude);

    float get_pressure_altitude( void) const;

  float
  get_speed_compensation (unsigned index) const
  {
    switch (index)
      {
      case 0:
	return speed_compensation_INS_GNSS_1;
	break;
      case 1:
	return speed_compensation_kalman_2;
	break;

      case 2:
	return speed_compensation_energy_3;
	break;
      default:
	return speed_compensation_projected_4;
	break;
      }
  }

	//! speed compensation of the pressure vario: TAS * inertial acceleration, low frequencies from d/dt( TAS^2 / 2g)
	float get_speed_compensation_IAS( void ) const
	{
	  return pressure_speedcomp_fusioner.get_value();
	}

	float get_speed_compensation_GNSS( void ) const
	{
	  return GNSS_INS_speedcomp_fusioner.get_value();;
	}

	float get_vario_uncompensated_GNSS( void ) const
	{
	  return - vertical_velocity_down();
	}

	//! uncompensated vario from the ins_vel vertical velocity (diagnostic)
	float get_vario_uncompensated_ins( void ) const
	{
	  return - ins_velocity[DOWN];
	}

	//! pressure vario before vario_averager_pressure
	float get_vario_pressure_unfiltered( void ) const
	{
	  return vario_pressure_unfiltered;
	}

	float get_vario_pressure( void ) const
	{
	  return (float)( vario_averager_pressure.get_output());
	}

	float get_vario_GNSS( void ) const
	{
	  return vario_averager_GNSS.get_output();
	}

	//! GNSS + INS fused altitude MSL, up positive, 0 before the first GNSS fix
	float get_filtered_GNSS_altitude( void) const
	{
	  // the Kalman filter operates on *negative* altitude
	  return - KalmanVario_GNSS.get_x( KalmanVario_UDU_t::NEGATIVE_ALTITUDE);
	}

	float get_effective_vertical_acceleration( void) const
	{
	  return vertical_acceleration_down();
	}

	//! GNSS + INS vertical channel initialized and running
	bool is_GNSS_vario_valid( void) const
	{
	  return KalmanVario_GNSS.is_valid();
	}

	//! pneumatic lag of the static pressure, compensated in the pressure vario
	void set_pressure_lag( float seconds)
	{
	  KalmanVario_pressure.set_delay( seconds);
	}

	//! GNSS vario when usable, else the pressure vario, cross-faded (no steps at GNSS dropouts / recoveries)
	float get_active_vario( void) const
	{
	  if( GNSS_vario_weight <= 0.0f)
	    return vario_averager_pressure.get_output();
	  if( GNSS_vario_weight >= 1.0f)
	    return vario_averager_GNSS.get_output();
	  return GNSS_vario_weight * vario_averager_GNSS.get_output()
	      + ( 1.0f - GNSS_vario_weight) * vario_averager_pressure.get_output();
	}

	//! 1: the active vario is the GNSS vario, 0: the pressure vario
	float get_GNSS_vario_weight( void) const
	{
	  return GNSS_vario_weight;
	}

private:
	//! uncompensated vertical speed NED (positive = sinking)
	float vertical_velocity_down( void) const
	{
	  return KalmanVario_GNSS.get_x( KalmanVario_UDU_t::VELOCITY_DOWN);
	}
	//! net vertical acceleration NED, gravity removed, bias corrected
	float vertical_acceleration_down( void) const
	{
	  return KalmanVario_GNSS.get_acceleration_down();
	}

	// filter systems for variometer
	pt2<float,float> vario_averager_pressure;
	pt2<float,float> vario_averager_GNSS;
	differentiator<float,float>kinetic_energy_differentiator;
	KalmanVario_UDU_t KalmanVario_GNSS; //!< GNSS + INS vertical channel, time-varying gain, GNSS delay compensated

	differentiator<float,float>specific_energy_differentiator;
	KalmanVario_t KalmanVario_pressure;
	HP_LP_fusion <float, float> GNSS_INS_speedcomp_fusioner;
	HP_LP_fusion <float, float> pressure_speedcomp_fusioner;
	unsigned GNSS_availability_counter;
	float GNSS_vario_weight; //!< see get_active_vario()

	// variometer-related signals
	float speed_compensation_INS_GNSS_1;
	float speed_compensation_kalman_2;
	float speed_compensation_energy_3;
	float speed_compensation_projected_4;
	float vario_pressure_unfiltered;

	// INS-GNSS fusion (ins_vel), see set_ins_vel()
	float3vector ins_velocity;
	float3vector ins_acceleration;
	bool  ins_valid;
};

#endif /* VARIOMETER_H_ */
