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
#include "KalmanVario_PVA.h"
#include "Kalman_V_A_Aoff_observer.h"
#include "embedded_math.h"
#include "NAV_tuning_parameters.h"
#include "HP_LP_fusion.h"

#if USE_HARDWARE_EEPROM	== 0
#include "EEPROM_emulation.h"
#endif

#include "pt2.h"
#include "HP_LP_fusion.h"
#include "delay_line.h"

#ifndef UNCOMPENSATED_VARIO_FROM_INS_VEL
#define UNCOMPENSATED_VARIO_FROM_INS_VEL 0 //!< 1: vertical speed and net vertical acceleration from ins_vel instead of KalmanVario_GNSS
#endif

#ifndef KALMAN_VARIO_UDU
#define KALMAN_VARIO_UDU 0 //!< 1: run KalmanVario_UDU_t (time-varying gain) next to KalmanVario_GNSS, for comparison only
#endif

#if KALMAN_VARIO_UDU
#include "KalmanVario_UDU.h"
#endif

//! this class is responsible for all glider flight data
class variometer_t
{
public:
  variometer_t( void)
  :
    vario_averager_pressure( FAST_SAMPLING_TIME / configuration( VARIO_P_TC)),
    vario_averager_GNSS( FAST_SAMPLING_TIME / configuration( VARIO_TC)),
#if KALMAN_VARIO_UDU
    vario_averager_UDU( FAST_SAMPLING_TIME / configuration( VARIO_TC)),
#endif
    kinetic_energy_differentiator( 1.0f, FAST_SAMPLING_TIME),
    KalmanVario_GNSS( 0.0f, 0.0f, 0.0f, - GRAVITY),
    specific_energy_differentiator( 1.0f, FAST_SAMPLING_TIME),
#if USE_OLD_FASHIONED_PRESSURE_VARIO
    pressure_vario_differentiator( 1.0f, FAST_SAMPLING_TIME),
#else
    KalmanVario_pressure( 0.0f, 0.0f, 0.0f, - GRAVITY),
#endif
    Kalman_v_a_observer_N(),
    Kalman_v_a_observer_E(),
    GNSS_INS_speedcomp_fusioner(SPEED_COMPENSATION_FUSIONER_FEEDBACK),
    pressure_speedcomp_fusioner(SPEED_COMPENSATION_FUSIONER_FEEDBACK),
    GNSS_availability_counter(0),
    speed_compensation_INS_GNSS_1(0.0f),
    speed_compensation_kalman_2(0.0f),
    speed_compensation_energy_3(0.0f),
    speed_compensation_projected_4(0.0f),
    speed_compensation_ins_vel_5(0.0f),
    vario_pressure_unfiltered(0.0f),
    ins_velocity_down(0.0f),
    ins_acceleration_down(0.0f),
    ins_vertical_valid(false)
  {
  };

  void tune( void)
  {
    vario_averager_pressure.tune( FAST_SAMPLING_TIME / configuration( VARIO_P_TC));
    vario_averager_GNSS.tune( FAST_SAMPLING_TIME / configuration( VARIO_TC));
#if KALMAN_VARIO_UDU
    vario_averager_UDU.tune( FAST_SAMPLING_TIME / configuration( VARIO_TC));
    // same GNSS delay as the AHRS delay lines (10 ms per tap)
    KalmanVario_UDU.set_GNSS_delay_ms( 10 * ( configuration( GNSS_CONFIGURATION) > (float)GNSS_M9N
					     ? D_GNSS_GNSS_DELAY : SINGLE_GNSS_DELAY));
#endif
  }

#if KALMAN_VARIO_UDU
    //! experimental GNSS vertical channel with time-varying gain, call @ 100 Hz after update_at_100Hz()
    void update_KalmanVario_UDU(
	float ahrs_acceleration_down,	// NAV frame, gravity included
	bool GNSS_new,			// new GNSS epoch since the last call
	bool GNSS_fix,
	float GNSS_negative_altitude,
	float GNSS_velocity_down,
	float GNSS_speed_accuracy)
    {
      KalmanVario_UDU.update( ahrs_acceleration_down, GNSS_new, GNSS_fix,
			      GNSS_negative_altitude, GNSS_velocity_down, GNSS_speed_accuracy);

      // TEK vario: the same speed compensation as vario_averager_GNSS, gated the same way
      if( KalmanVario_UDU.is_valid() && ( GNSS_availability_counter > GNSS_FIX_EVALUATION_DELAY))
	vario_averager_UDU.respond( GNSS_INS_speedcomp_fusioner.get_value() + get_vario_uncompensated_UDU());
    }
    //! speed-compensated (TEK) vario from KalmanVario_UDU, VARIO_TC filtered,
    //! with the same fallback to the pressure vario as get_active_vario()
    float get_vario_UDU( void) const
    {
      if( GNSS_availability_counter < GNSS_FIX_USAGE_DELAY || ! KalmanVario_UDU.is_valid())
	return vario_averager_pressure.get_output();
      else
	return vario_averager_UDU.get_output();
    }
    //! uncompensated vario, positive = climbing, 0 if not initialized
    float get_vario_uncompensated_UDU( void) const
    {
      return KalmanVario_UDU.is_valid() ? - KalmanVario_UDU.get_x( KalmanVario_UDU_t::VELOCITY_DOWN) : 0.0f;
    }
    //! estimated correction of the vertical acceleration, m/s^2
    float get_acceleration_correction_UDU( void) const
    {
      return KalmanVario_UDU.get_x( KalmanVario_UDU_t::ACCELERATION_CORRECTION);
    }
#endif

    void update_at_100Hz
    (
	const float3vector &gnss_velocity,
	const float3vector &ahrs_acceleration,
	const float3vector &heading_vector,
	float GNSS_altitude,
	const float3vector &wind_average,
	bool GNSS_fix_avaliable
    );

    //! pressure vario, call @ 100 Hz; the AHRS signals may come from a GNSS-free AHRS
    void update_pressure_vario
    (
	float negative_pressure_altitude,
	const float3vector &ahrs_acceleration,	// NAV frame, gravity included
	const float3vector &heading_vector,	// body x axis in NAV frame
	float TAS
    );

    //! vertical channel from ins_vel, NED: velocity down, net acceleration down (gravity removed)
    //! call @ 100 Hz before update_at_100Hz(), used with UNCOMPENSATED_VARIO_FROM_INS_VEL
    void set_ins_vertical( float velocity_down, float acceleration_down, bool valid)
    {
      ins_velocity_down     = velocity_down;
      ins_acceleration_down = acceleration_down;
      ins_vertical_valid    = valid;
    }

    //! speed compensation type 5: ins_vel velocity and bias-corrected acceleration, call @ 100 Hz after update_at_100Hz()
    void update_speed_compensation_ins_vel
    (
	const float3vector &ins_velocity,	// NED, GNSS-aided
	const float3vector &ins_acceleration,	// NED, accelerometer bias and gravity removed
	const float3vector &wind,		// speed compensator wind (circle average when circling)
	bool ins_valid
    )
    {
      if( ins_valid && ( GNSS_availability_counter > GNSS_FIX_EVALUATION_DELAY))
	{
	  // horizontal wind only: the vertical air motion is what the vario shall show
	  float3vector air_velocity = ins_velocity;
	  air_velocity[NORTH] -= wind[NORTH];
	  air_velocity[EAST]  -= wind[EAST];
	  speed_compensation_ins_vel_5 = air_velocity * ins_acceleration * RECIP_GRAVITY;
	}
      else
	speed_compensation_ins_vel_5 = 0.0f;
    }

    void reset(float pressure_altitude, float GNSS_altitude);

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
      case 3:
	return speed_compensation_projected_4;
	break;
      default:
	return speed_compensation_ins_vel_5;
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

	//! uncompensated vario from the ins_vel vertical velocity, regardless of UNCOMPENSATED_VARIO_FROM_INS_VEL
	float get_vario_uncompensated_ins( void ) const
	{
	  return - ins_velocity_down;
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

	float get_filtered_GNSS_altitude( void) const
	{
	  // the Kalman filter operates on *negative* altitude
	  return - KalmanVario_GNSS.get_x( KalmanVario_PVA_t::ALTITUDE);
	}

	float get_effective_vertical_acceleration( void) const
	{
	  return vertical_acceleration_down();
	}

	float get_active_vario( void) const
	{
	  if( GNSS_availability_counter < GNSS_FIX_USAGE_DELAY)
	    return vario_averager_pressure.get_output();
	  else
	    return vario_averager_GNSS.get_output();
	}

private:
	bool use_ins_vertical( void) const
	{
	  return UNCOMPENSATED_VARIO_FROM_INS_VEL && ins_vertical_valid;
	}
	//! uncompensated vertical speed NED (positive = sinking)
	float vertical_velocity_down( void) const
	{
	  return use_ins_vertical() ? ins_velocity_down : KalmanVario_GNSS.get_x( KalmanVario_PVA_t::VARIO);
	}
	//! net vertical acceleration NED, gravity removed
	float vertical_acceleration_down( void) const
	{
	  return use_ins_vertical() ? ins_acceleration_down : KalmanVario_GNSS.get_x( KalmanVario_PVA_t::ACCELERATION_OBSERVED);
	}

	// filter systems for variometer
	pt2<float,float> vario_averager_pressure;
	pt2<float,float> vario_averager_GNSS;
#if KALMAN_VARIO_UDU
	pt2<float,float> vario_averager_UDU;
#endif
	differentiator<float,float>kinetic_energy_differentiator;
	KalmanVario_PVA_t KalmanVario_GNSS;
#if KALMAN_VARIO_UDU
	KalmanVario_UDU_t KalmanVario_UDU;
#endif

	differentiator<float,float>specific_energy_differentiator;
#if USE_OLD_FASHIONED_PRESSURE_VARIO
	differentiator<float,float>pressure_vario_differentiator;
#else
	KalmanVario_t KalmanVario_pressure;
#endif
	Kalman_V_A_Aoff_observer_t Kalman_v_a_observer_N;
	Kalman_V_A_Aoff_observer_t Kalman_v_a_observer_E;
	HP_LP_fusion <float, float> GNSS_INS_speedcomp_fusioner;
	HP_LP_fusion <float, float> pressure_speedcomp_fusioner;
	unsigned GNSS_availability_counter;

	// variometer-related signals
	float speed_compensation_INS_GNSS_1;
	float speed_compensation_kalman_2;
	float speed_compensation_energy_3;
	float speed_compensation_projected_4;
	float speed_compensation_ins_vel_5;
	float vario_pressure_unfiltered;

	// vertical channel from ins_vel, see set_ins_vertical()
	float ins_velocity_down;
	float ins_acceleration_down;
	bool  ins_vertical_valid;
};

#endif /* VARIOMETER_H_ */
