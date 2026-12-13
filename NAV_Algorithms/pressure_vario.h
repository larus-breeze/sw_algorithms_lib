/***********************************************************************//**
 * @file		pressure_vario.h
 * @brief		Old-fashioned pure pressure variometer, for comparison
 * @license 		This project is released under the GNU Public License GPL-3.0
 **************************************************************************/

#ifndef NAV_ALGORITHMS_PRESSURE_VARIO_H_
#define NAV_ALGORITHMS_PRESSURE_VARIO_H_

#include "embedded_math.h"
#include "pt2.h"
#include "NAV_tuning_parameters.h"

#define PURE_PRESSURE_VARIO_T63 2.0f //!< step response 63 % time / s, testing only

//! Butterworth pt2: t63 * fc = 0.279
#define PT2_T63_TIMES_FC 0.279f

//! Classic electronic TE vario without AHRS and GNSS:
//! derivative of the total-energy altitude h_pressure + TAS^2 / 2g, then the output filter.
class pressure_vario_t
{
public:
  pressure_vario_t( void)
  : last_energy_altitude( 0.0f),
    initialized( false),
    vario_averager( FAST_SAMPLING_TIME * PT2_T63_TIMES_FC / PURE_PRESSURE_VARIO_T63),
    vario_unfiltered( 0.0f)
  {}

  void tune( float t63)
  {
    vario_averager.tune( FAST_SAMPLING_TIME * PT2_T63_TIMES_FC / t63);
  }

  //! call @ 100 Hz
  void update( float pressure_altitude, float TAS)
  {
    float energy_altitude = pressure_altitude + TAS * TAS * ONE_DIV_BY_GRAVITY_TIMES_2;
    if( not initialized)
      {
	last_energy_altitude = energy_altitude;
	initialized = true;
      }
    vario_unfiltered = ( energy_altitude - last_energy_altitude) / FAST_SAMPLING_TIME;
    last_energy_altitude = energy_altitude;
    vario_averager.respond( vario_unfiltered);
  }

  float get_vario( void) const			{ return vario_averager.get_output(); }
  float get_vario_unfiltered( void) const	{ return vario_unfiltered; }

private:
  float last_energy_altitude;
  bool initialized;
  pt2<float,float> vario_averager;
  float vario_unfiltered;
};

#endif /* NAV_ALGORITHMS_PRESSURE_VARIO_H_ */
