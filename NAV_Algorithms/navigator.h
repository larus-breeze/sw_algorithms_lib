/***********************************************************************//**
 * @file		navigator.h
 * @brief		combine sensor observations to provide flight-relevant data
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

#ifndef NAVIGATORT_H_
#define NAVIGATORT_H_

#include <system_configuration.h>
#include <AHRS.h>
#include <soaring_flight_averager.h>
#include <variometer.h>
#include "GNSS.h"
#include "differentiator.h"
#include "atmosphere.h"
#include "data_structures.h"
#include "accumulating_averager.h"
#include "airborne_detector.h"
#include "wind_observer.h"
#include "magnetic_model.h"
#include "AHRS_ins_vel.h"
#include "netto_vario.h"
#include "pressure_vario.h"
#include "static_pressure_error.h"
#include "abstract_EEPROM_storage.h"

//! use of the learned static pressure error (the learning runs always):
//! 0 = none, 1 = static pressure corrected by c * q and lag compensated in the pressure vario,
//! 2 = lag compensation only, 3 = static pressure correction only
#ifndef STATIC_PRESSURE_ERROR_COMPENSATION
#define STATIC_PRESSURE_ERROR_COMPENSATION 0
#endif
#define STATIC_ERROR_APPLY_COEFFICIENT ( STATIC_PRESSURE_ERROR_COMPENSATION == 1 || STATIC_PRESSURE_ERROR_COMPENSATION == 3)
//! altitude for the density model: GNSS+INS fused altitude, during GNSS dropouts pressure altitude + last offset
#define DENSITY_ALTITUDE_OFFSET_IIR	0.01f // @ 10 Hz: time constant 10 s
#define STATIC_ERROR_APPLY_LAG ( STATIC_PRESSURE_ERROR_COMPENSATION == 1 || STATIC_PRESSURE_ERROR_COMPENSATION == 2)

//! navigator runs a second AHRS "ahrs_magnetic": AHRS_type for development,
//! or AHRS_ins_vel_t (which with INS_VEL_MAIN_AHRS is the main AHRS)
#define NAV_SECOND_AHRS ( DEVELOPMENT_ADDITIONS || INS_VEL_2ND_AHRS)

//! GNSS outage fallback, with INS_VEL_MAIN_AHRS: AHRS_type "ahrs" runs GNSS-free (update_blind) all the time.
//! If the GNSS fix is lost in flight, the outputs (attitude, flight state, pressure vario input) switch to it,
//! seeded with the last ins_vel attitude: no step. When GNSS is back, ins_vel restarts at the GNSS-free attitude
//! and takes over again after GNSS_OUTAGE_RECOVERY_HOLD with a smooth attitude transition.
#ifndef GNSS_OUTAGE_FALLBACK
#define GNSS_OUTAGE_FALLBACK INS_VEL_MAIN_AHRS
#endif
#if GNSS_OUTAGE_FALLBACK && ! INS_VEL_MAIN_AHRS
#error "GNSS_OUTAGE_FALLBACK needs INS_VEL_MAIN_AHRS"
#endif

//! AHRS_type "ahrs" runs as the main AHRS, as the GNSS outage fallback, or for comparison in development.
#define NAV_RUN_AHRS_TYPE ( DEVELOPMENT_ADDITIONS || ! INS_VEL_MAIN_AHRS || GNSS_OUTAGE_FALLBACK)

//! analysis: the pressure vario is always fed by the GNSS-free AHRS (not by the output attitude)
#ifndef BLIND_2ND_AHRS
#define BLIND_2ND_AHRS 0
#endif
#if BLIND_2ND_AHRS && ! ( INS_VEL_MAIN_AHRS && NAV_RUN_AHRS_TYPE)
#error "BLIND_2ND_AHRS needs INS_VEL_MAIN_AHRS and AHRS_type running as the second AHRS"
#endif

//! AHRS_type "ahrs" runs GNSS-free (update_blind)
#define AHRS_TYPE_BLIND ( INS_VEL_MAIN_AHRS && ( BLIND_2ND_AHRS || GNSS_OUTAGE_FALLBACK))

//! organizes horizontal navigation, wind observation and variometer
class navigator_t
{
public:
  navigator_t (void)
      : body_acceleration(float3vector()),
	body_gyro(float3vector()),
#if NAV_RUN_AHRS_TYPE
	ahrs (0.01f),
#endif
#if NAV_SECOND_AHRS
#if INS_VEL_2ND_AHRS
	 ahrs_magnetic (),
#else
	 ahrs_magnetic (0.01f),
#endif
#endif
	 atmosphere (101325.0f),
	 variometer(),
	 internal_wind_observer( SLOW_SAMPLING_TIME / 30.0f),
	 user_wind_observer( SLOW_SAMPLING_TIME / configuration( MEAN_WIND_TC) ),
	 airborne_detector(),
	 air_pressure_resampler_100Hz_10Hz(0.025f), // = 2.5 Hz @ 100Hz
	 pitot_pressure(0.0f),
	 raw_static_pressure(0.0f),
	 TAS( 0.0f),
	 IAS( 0.0f),
	 old_GNSS_timestamp_ms(0),
	 GNSS_velocity_3d(),
	 GNSS_speed(0),
	 GNSS_track(0),
	 GNSS_speed_accuracy(),
	 GNSS_noise(),
	 GNSS_acceleration(),
	 GNSS_heading(),
	 GNSS_negative_altitude( ZERO),
	 GNSS_fix_type( ),
	 GNSS_delay_deviation( 0),
	 GNSS_type( (GNSS_configuration_t)round( configuration( GNSS_CONFIGURATION))),
	 vario_integrator( SLOW_SAMPLING_TIME / configuration( VARIO_INT_TC) ),
	 TAS_averager(1.0f / 1.0f / 100.0f),
	 IAS_averager(1.0f / 1.0f / 100.0f)
#if INS_VEL_2ND_AHRS
	 , GNSS_velocity_new( false)
#endif
	 , GNSS_new_for_vario( false)
	 , density_altitude_offset( ZERO)
	 , density_altitude_offset_valid( false)
#if GNSS_OUTAGE_FALLBACK
	 , GNSS_outage( false)
	 , fallback_weight( ZERO)
	 , recovery_hold( 0)
	 , samples_without_fix( 0)
	 , GNSS_outages( 0)
	 , blind_acc_bias()
	 , blind_gyro_bias()
#endif
	 , output_attitude()
	 , output_body2nav()
	 , output_euler()
  {
#if INS_VEL_MAIN_AHRS
    // only the main AHRS may feed the shared compass calibrators
#if NAV_RUN_AHRS_TYPE
    ahrs.set_calibration_learning( false);
#endif
    ahrs_magnetic.set_calibration_learning( true);
#endif
  };

  void tune(void)
  {
    variometer.tune();
    pressure_vario.tune( PURE_PRESSURE_VARIO_T63);
    vario_integrator.tune( SLOW_SAMPLING_TIME / configuration( VARIO_INT_TC) );
    user_wind_observer.tune();
#if NAV_RUN_AHRS_TYPE
    ahrs.tune();
#endif
#if NAV_SECOND_AHRS
    ahrs_magnetic.tune();
#endif
  }

  void update_geo_data( float latitude_deg, float longitude_deg, float year = 2027.0)
  {
    float value[3];
    magnetic_field_ned_uT( latitude_deg, longitude_deg, year, value);
    float3vector vec_value( value);
#if NAV_RUN_AHRS_TYPE
    ahrs.update_magnetic_induction_data( vec_value);
    ahrs.set_earth_rotation( latitude_deg);
#endif
#if NAV_SECOND_AHRS
    ahrs_magnetic.update_magnetic_induction_data( vec_value);
    ahrs_magnetic.set_earth_rotation( latitude_deg);
#endif
  }

  float get_pressure_altitude( void) const
  {
    return - atmosphere.get_negative_pressure_altitude();
  }

  bool get_speed_accuracy_bad_status(void)
  {
    switch( GNSS_type)
    {
      case GNSS_M9N:
      {
	  return(GNSS_speed_accuracy > MAX_VELOCITY_ERROR_GNSS_M9N);
      }
      case GNSS_F9P_F9H:
      case GNSS_F9P_F9P:
      case GNSS_X20D:
      {
	  return (GNSS_speed_accuracy > MAX_VELOCITY_ERROR_GNSS_F9X);
      }
      case GNSS_TYPE_NOT_DEFINED:
      default:
	return false;
    }
  }

  //! the outputs come from the GNSS-free AHRS (GNSS outage in flight, or recovering from one)
  bool is_GNSS_fallback_active( void) const
  {
#if GNSS_OUTAGE_FALLBACK
    return fallback_weight > ZERO;
#else
    return false;
#endif
  }

  //! number of GNSS outages in flight handled by the fallback
  unsigned get_GNSS_outages( void) const
  {
#if GNSS_OUTAGE_FALLBACK
    return GNSS_outages;
#else
    return 0;
#endif
  }

  bool get_magnetic_disturbance_bad_status(void)
  {
    if (main_ahrs().getMagneticDisturbance() > MAGNETIC_DISTURBANCE_LIMIT)
	return true;
    return false;
  }

  //! momentary sensor health, without delay or flight-state gating
  bool get_system_error_condition( bool GNSS_available)
  {
    if( ! GNSS_available) // GNSS_fix_type and speed accuracy are stale then
      return true;

    if( get_speed_accuracy_bad_status())
      return true;

    if( GNSS_type == GNSS_M9N)
      return get_magnetic_disturbance_bad_status();

    // D-GNSS: heading comes from GNSS, the magnetometer is not essential
    return GNSS_fix_type != (SAT_FIX | SAT_HEADING);
  }

  bool is_airborne( void)
  {
    return airborne_detector.is_airborne();
  }

  float get_GNSS_speed( void) const
  {
    return GNSS_speed;
  }

  float get_GNSS_track( void) const
  {
    return GNSS_track;
  }

  void initialize_QFF_density_metering( float MSL_altitude)
  {
    atmosphere.initialize( MSL_altitude);
  }

  void report_data( state_vector_t &d);

  void set_from_acc_mag ( const float3vector &acc, const float3vector &mag)
  {
#if NAV_RUN_AHRS_TYPE
    ahrs.attitude_setup(acc, mag);
#if NAV_SECOND_AHRS
#if INS_VEL_2ND_AHRS
    eulerangle<ftype> e = ahrs.get_euler(); // start from AHRS_type's acc + calibrated mag setup
    ahrs_magnetic.set_from_euler( e.roll, e.pitch, e.yaw);
#else
    ahrs_magnetic.attitude_setup(acc, mag);
#endif
#endif
#else
    ahrs_magnetic.attitude_setup(acc, mag); // ins_vel is the only AHRS
#endif
  }
  void set_from_euler ( float r, float n, float y)
  {
#if NAV_RUN_AHRS_TYPE
    ahrs.set_from_euler(r, n, y);
#endif
#if NAV_SECOND_AHRS
    ahrs_magnetic.set_from_euler(r, n, y);
#endif
  }
  /**
   * @brief update absolute pressure
   * called @ 100 Hz
   */
  void update_pressure( float pressure)
  {
    raw_static_pressure = pressure;
#if STATIC_ERROR_APPLY_COEFFICIENT
    // pitot_pressure is 10 ms old here: negligible
    pressure -= static_pressure_error.get_coefficient() * pitot_pressure;
#endif
    atmosphere.set_pressure(pressure);
    air_pressure_resampler_100Hz_10Hz.respond(pressure);
  }

  //! learned static pressure error from the EEPROM
  void set_static_pressure_error( float coefficient, float lag, bool valid)
  {
    static_pressure_error.set_stored( coefficient, lag, valid);
  }

  const static_pressure_error_t & get_static_pressure_error( void) const
  {
    return static_pressure_error;
  }

  //! the GNSS vario initializes its altitude itself at the first GNSS fix
  void reset_altitude( float /* GNSS_altitude */)
  {
    variometer.reset( atmosphere.get_negative_pressure_altitude());
  }
  /**
   * @brief update pitot pressure
   * called @ 100 Hz
   *
   * Calculate actual TAS and IAS from pitot pressure and density
   */
  void update_pitot( float pressure)
  {
    pitot_pressure = pressure < 0.0f ? 0.0f : pressure;
    if( pitot_pressure > 4500.0f)
      return; // ignore implausible spikes

    TAS = atmosphere.get_TAS_from_dynamic_pressure ( pitot_pressure);
    TAS_averager.respond(TAS);

    IAS = atmosphere.get_IAS_from_dynamic_pressure ( pitot_pressure);
    IAS_averager.respond(IAS);
  }

  /**
   * @brief update AHRS from IMU
   *
   * to be called @ 100 Hz, triggers all fast calculations,
   * especially AHRS attitude data and fast flight-observer stuff
   */
  void update_at_100Hz (
      const float3vector &acc,
      const float3vector &mag,
      const float3vector &gyro,
      const float3vector &x_mag, bool x_mag_valid);

  /**
     * @brief slow update flight observer data
     *
     * to be called @ 10 Hz
     * calculate wind data and vario average for "vario integrator"
     * @return true if a landing has just been detected
     */
  bool update_at_10Hz( void);

    /**
       * @brief update on new navigation data from GNSS
       *
       * to be called @ 50 .. 100 Hz (GNSS-dependent)
       * set new position fix etc.
       */
  //! @param delay_deviation_ms	age of this epoch - configured GNSS delay, see GNSS_delay.h
  void update_GNSS_data( const D_GNSS_coordinates_t &coordinates, int delay_deviation_ms = 0);

  //! receiver accuracy estimates, call before update_GNSS_data()
  void update_GNSS_noise( const GNSS_noise_t &noise)
  {
    GNSS_noise = noise;
  }

  /**
   * @brief return aggregate flight observer
   */
//  const flight_observer_t &get_flight_observer( void) const
//    {
//    return flight_observer;
//    }

  void set_attitude( float roll, float pitch, float yaw)
  {
#if NAV_RUN_AHRS_TYPE
    ahrs.set_from_euler(roll, pitch, yaw);
#endif
#if NAV_SECOND_AHRS
    ahrs_magnetic.set_from_euler(roll, pitch, yaw);
#endif
  }

  void cleanup_after_landing( void)
  {
    main_ahrs().write_calibration_into_EEPROM();

    float static_error[2];
    if( static_pressure_error.merge_after_landing( static_error[0], static_error[1]))
      permanent_data_file.store_data( STATIC_PRESSURE_ERROR, 2, static_error);
  }

  const float3vector & get_body_acceleration( void) const
  {
    return body_acceleration;
  }

  const float3vector & get_body_gyro( void) const
  {
    return body_gyro;
  }

  const variometer_t & get_variometer( void) const
  {
    return variometer;
  }

  float3vector get_speed_compensator_wind( void) const
  {
    return internal_wind_observer.get_speed_compensator_wind();
  }

  const netto_vario_t & get_netto_vario( void) const
  {
    return netto_vario;
  }

  const pressure_vario_t & get_pressure_vario( void) const
  {
    return pressure_vario;
  }

private:
  float3vector		body_acceleration;
  float3vector		body_gyro;
#if NAV_RUN_AHRS_TYPE
  AHRS_type		ahrs;
#endif
#if NAV_SECOND_AHRS
#if INS_VEL_2ND_AHRS
  AHRS_ins_vel_t	ahrs_magnetic;
#else
  AHRS_type		ahrs_magnetic;
#endif
#endif
  atmosphere_t 		atmosphere;
  variometer_t 		variometer;
  netto_vario_t		netto_vario;	//!< experimental kinematic netto vario
  pressure_vario_t	pressure_vario;	//!< old-fashioned pure pressure vario, for comparison
  wind_oberserver_t 	internal_wind_observer;
  wind_oberserver_t 	user_wind_observer;
  airborne_detector_t	airborne_detector;

  pt2<float,float> 	air_pressure_resampler_100Hz_10Hz;
  float 		pitot_pressure;
  float 		raw_static_pressure;	//!< before the static error correction
  static_pressure_error_t static_pressure_error;
  float 		TAS;
  float 		IAS;

  int32_t 		old_GNSS_timestamp_ms;
  float3vector 		GNSS_velocity_3d; 	//!< 3-dim velocity
  float			GNSS_speed; 		//!< absolute speed over ground
  float 		GNSS_track;		//!< true ground track
  float			GNSS_speed_accuracy; 	//!< observing gnss quality for reporting
  GNSS_noise_t		GNSS_noise;		//!< receiver accuracy estimates, zero if unknown
  float3vector 		GNSS_acceleration;
  float 		GNSS_heading;
  float 		GNSS_negative_altitude;
  unsigned		GNSS_fix_type;
  int			GNSS_delay_deviation;	//!< of the latest epoch / ms, see GNSS_delay.h
  GNSS_configuration_t 	GNSS_type;

  soaring_flight_averager< float, false> vario_integrator;
  pt2<float,float> 	TAS_averager;
  pt2<float,float> 	IAS_averager;
  float3vector 		instant_wind;
#if INS_VEL_2ND_AHRS
  bool			GNSS_velocity_new; //!< fresh GNSS velocity for ahrs_magnetic
#endif
  bool			GNSS_new_for_vario; //!< fresh GNSS epoch for the GNSS vario
  float			density_altitude_offset; //!< GNSS+INS altitude - pressure altitude, bridges GNSS dropouts
  bool			density_altitude_offset_valid;
#if GNSS_OUTAGE_FALLBACK
  bool			GNSS_outage;	 //!< GNSS fix lost in flight: the GNSS-free AHRS is in charge
  float			fallback_weight; //!< output attitude: 0 = ins_vel, 1 = GNSS-free AHRS, cross-faded
  unsigned		recovery_hold;	 //!< 100 Hz ticks until ins_vel takes over after the recovery
  unsigned		samples_without_fix; //!< 100 Hz ticks since the GNSS fix was lost (saturating)
  unsigned		GNSS_outages;	 //!< count of handled outages
  float3vector		blind_acc_bias;	 //!< ins_vel's IMU bias estimates, removed from the GNSS-free AHRS input,
  float3vector		blind_gyro_bias; //!< taken while ins_vel is GNSS-aided, frozen during outages
#endif
  quaternion<ftype>	output_attitude; //!< attitude of all outputs, see update_output_attitude()
  float3matrix		output_body2nav;
  eulerangle<ftype>	output_euler;

  void handle_GNSS_outage( void);
  void update_output_attitude( void);

  //! outputs taken from one of the AHRS: the GNSS-free one if it dominates the output attitude
#if GNSS_OUTAGE_FALLBACK
#define OUTPUT_AHRS( call) ( fallback_weight >= 0.5f ? ahrs.call : main_ahrs().call)
#else
#define OUTPUT_AHRS( call) ( main_ahrs().call)
#endif

  // main_ahrs(): attitude, flight state, averagers, magnetometer calibration
  // and all main outputs; second_ahrs(): the *_magnetic outputs. With
  // INS_VEL_MAIN_AHRS AHRS_type "ahrs" only runs in development builds, for
  // comparison and its AHRS_type-specific diagnostics (nav/gyro correction,
  // D-GNSS heading difference); it does not feed the compass calibrators.
#if INS_VEL_MAIN_AHRS
  AHRS_ins_vel_t & main_ahrs (void) { return ahrs_magnetic; }
#if NAV_RUN_AHRS_TYPE
  AHRS_type & second_ahrs (void) { return ahrs; }
#endif
#else
  AHRS_type & main_ahrs (void) { return ahrs; }
#if NAV_SECOND_AHRS
  decltype(ahrs_magnetic) & second_ahrs (void) { return ahrs_magnetic; }
#endif
#endif
};

#endif /* NAVIGATORT_H_ */
