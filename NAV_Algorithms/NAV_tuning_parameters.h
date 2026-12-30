/***********************************************************************//**
 * @file		NAV_tuning_parameters.h
 * @brief		Tuning parameters for navigation, wind an variometer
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

#ifndef NAV_ALGORITHMS_NAV_TUNING_PARAMETERS_H_
#define NAV_ALGORITHMS_NAV_TUNING_PARAMETERS_H_

// max. age difference (ms) between the IMU sample and the external magnetometer
// sample: the ext. mag arrives via CAN at 100 Hz and is taken after the IMU update,
// its age at the IMU sample is 20..31 ms (median ~25 ms), so 11 ms never matched
#define MAX_XMAG_AGE 50

#define OMEGA_EARTH 7.2921150e-5f
#define MAGNETIC_UPDATE_TIME_TENTH_SECS 9000

// magnetic induction in microtesla, the limits as fractions of the average earth field
#define MAGNETIC_DISTURBANCE_LIMIT 	(0.1f * EARTH_INDUCTION_AVERAGE)  // warning flag, 5 uT
#define MAGNETIC_DISTURBANCE_ACCEPTABLE	(0.04f * EARTH_INDUCTION_AVERAGE) // above: immediately complete re-calibration required, 2 uT
// stored compass calibration with gains below the limit: made for a unit-length expected field (older firmware)
// internal magnetometer: raw data about unit length -> microtesla calibration gain ~ 50, legacy gain ~ 1
#define LEGACY_CALIBRATION_GAIN_LIMIT	(0.2f * EARTH_INDUCTION_AVERAGE)
// external magnetometer: raw data in microtesla (CAN listener) -> microtesla calibration gain ~ 1, legacy gain ~ 1/50
#define LEGACY_EXT_CALIBRATION_GAIN_LIMIT	0.2f

#define D_GNSS_GNSS_DELAY		8
#define D_GNSS_HEADING_DELAY		8
// AHRS_ins_vel: restart at the D-GNSS heading if the attitude disagrees persistently
// (the magnetometer can lock the filter onto a wrong heading, the yaw gate then rejects the D-GNSS heading)
#define D_GNSS_HEADING_REALIGN_LIMIT	(15.0f * M_PI_F / 180.0f)
#define D_GNSS_HEADING_REALIGN_EPOCHS	10 // consecutive GNSS epochs beyond the limit
// yaw stddev after a restart at the D-GNSS heading: the magnetometer must not pull it away again
#define D_GNSS_RESTART_HEADING_STDDEV	(2.0f * M_PI_F / 180.0f)
#define SINGLE_GNSS_DELAY		7  // M9N velocity latency measured 60..70 ms (vertical) on three aircraft
#define MAX_GNSS_DELAY			30
// correct the GNSS delays epoch by epoch with the IMU time stamps, see GNSS_delay.h. 0: fixed delays
#ifndef GNSS_DELAY_FROM_TIMESTAMP
#define GNSS_DELAY_FROM_TIMESTAMP	1
#endif
// IMU time stamp - epoch time: the firmware sets the clock 8 ms ahead of the epoch at its reception
// (GNSS_PACKET_DELAY_MS), and the epoch waits 5 ms on average for the next IMU sample
#define GNSS_CLOCK_AGE_MEAN_MS		13
#define GNSS_CLOCK_AGE_MIN_MS		1	// outside of these limits: clock not synchronized
#define GNSS_CLOCK_AGE_MAX_MS		60
#define MINIMUM_HORIZONTAL_ACCELERATION_AHRS 1.5f

#define MAG_CALIBRATION_LETHARGY	0.75f
// compass calibration solutions below are rejected (1 = gain * rotation): 883 good ones >= 0.43,
// solutions from data collected with a wrong attitude ~0 or mirrored (< 0)
#define MAG_CALIBRATION_MIN_ISOTROPY	0.25f
#define EARTH_INDUCTION_AVERAGE		50.0f // Microtesla
#define MAX_EXPECTED_INDUCTION_SLOPE	(1.1f * EARTH_INDUCTION_AVERAGE)
#define MAX_VELOCITY_ERROR_GNSS_M9N 	0.35f	// A M9N-GNSS shall be < 0.35m/s with a good reception
#define MAX_VELOCITY_ERROR_GNSS_F9X	0.15f  	// A F9P-GNSS shall be < 0.15m/s with a good reception
#define SYSTEM_ERROR_DELAY_TENTH_SECS	100	// error must persist this long in flight to raise SYSTEM_ERROR

#define ACCELERATION_CALIBRATION_COUNT	100 // number of measurements
#define ACCELERATION_CALIBRATION_WAIT	100 // delay time in 10ms units
#define ACCELERATION_CALIBRATION_TIMEOUT 2000 // activity time at system start in 10ms units
#define MAX_ACCELERATION_BIAS		0.2f // plausibility limit / g
#define MIN_ACCELERATION_SENSITIVITY	0.9f // plausibility limit
#define MAX_ACCELERATION_SENSITIVITY	1.1f // plausibility limit

#define CIRCLE_LIMIT (10 * 100) //!< 10 * 1/100 s delay into / out of circling state

// filters for CAN information (turn-coordinator, G-load ...)
#define ANGLE_F_BY_FS  ( 1.0f / 0.5f / 100.0f) 			// 0.5s
#define G_LOAD_F_BY_FS ( 1.0f / 0.25f / 100.0f) 		// 0.25s

// variometer tuning parameters, will be written into EEPROM as defaults if no config-file is given
#define DEFAULT_VARIO_TC       	2.0f
#define DEFAULT_AVG_VARIO_TC 	30.0f
#define DEFAULT_WIND_TC 	5.0f
#define DEFAULT_WIND_AVG_TC 	30.0f
#define NEGLECTABLE_WIND	0.5f
#define GNSS_FIX_EVALUATION_DELAY 200 // 2s
#define GNSS_FIX_USAGE_DELAY 	1000 // 10s
#define VARIO_BLEND_IN_TIME	3.0f //!< s, active vario: pressure vario -> GNSS vario when the GNSS vario becomes usable
#define VARIO_BLEND_OUT_TIME	1.0f //!< s, active vario: GNSS vario (frozen without fix) -> pressure vario
#define WIND_BLEND_TIME		3.0f //!< s, user wind outputs: crossfade between straight-flight and circling wind estimates

// GNSS outage fallback (navigator.h, GNSS_OUTAGE_FALLBACK)
#define GNSS_OUTAGE_BLEND_IN_TIME	1.0f	//!< s, outputs -> GNSS-free AHRS (seeded with the ins_vel attitude: no step)
#define GNSS_OUTAGE_SEED_MAX_AGE	100	//!< 1 s @ 100 Hz: seed the GNSS-free AHRS only from a GNSS-aided ins_vel
#define GNSS_OUTAGE_RECOVERY_HOLD	1000	//!< 10 s @ 100 Hz: ins_vel converges on GNSS before it takes over again
#define GNSS_OUTAGE_BLEND_OUT_TIME	5.0f	//!< s, outputs -> ins_vel after the recovery hold

// AHRS tuning parameters:
// These parameters have been tuned for the flight-dynamics of gliders
// and the use of the MTI high-precision IMU
#define P_GAIN 			0.03f			//!< Attitude controller: proportional gain
#define I_GAIN 			0.00006f 		//!< Attitude controller: integral gain
// GNSS-free AHRS (update_blind, emergency without GNSS): leveling by the centrifugally compensated acceleration,
// heading by the magnetometer with its own gain. Tuned on 62 flights with attitude kicks (2026-12):
// roll / pitch 0.9 / 1.2 deg rms vs. the GNSS-aided AHRS, tilt / heading recovery ~ 30 / 20 s.
#ifndef BLIND_GAIN // overridable for parameter sweeps
#define BLIND_GAIN 		0.005f			//!< GNSS-free AHRS: proportional gain (leveling)
#endif
#ifndef BLIND_I_GAIN
#define BLIND_I_GAIN 		I_GAIN			//!< GNSS-free AHRS: integral gain
#endif
#ifndef BLIND_MAG_WEIGHT
#define BLIND_MAG_WEIGHT 	2.5f			//!< GNSS-free AHRS: magnetic leveling weight (horizontal induction error)
#endif
#ifndef BLIND_HDG_WEIGHT
#define BLIND_HDG_WEIGHT 	100.0f			//!< GNSS-free AHRS: magnetic heading weight (relative to BLIND_GAIN)
#endif
#define BLIND_MAG_MAGNITUDE_OK	0.1f	//!< GNSS-free AHRS: magnetometer fully used within +-10 % of the expected field strength,
#define BLIND_MAG_MAGNITUDE_BAD	0.2f	//!< ... not at all beyond +-20 % (disturbed, or no geo data yet: expected field wrong)
#define H_GAIN 			38.0f			//!< Attitude controller: horizontal gain
#define M_H_GAIN 		6.0f			//!< Attitude controller: horizontal gain magnetic
#define CROSS_GAIN 		0.05f		//!< Attitude controller: cross-product gain
#define HIGH_TURN_RATE 		4.0f*M_PI_F/180.0f	//!< turn rate high limit
#define LOW_TURN_RATE  		0.5f*M_PI_F/180.0f	//!< turn rate low limit

#define SPEED_COMPENSATION_FUSIONER_FEEDBACK 	0.9995f // empirically tuned alpha

#define USE_ACCELERATION_CROSS_GAIN_ALONE_WHEN_CIRCLING 1 //!< if 1: do not use induction to control attitude while circling
#define DISABLE_CIRCLING_STATE		0	//!< for tests only: never use circling AHRS algorithm
#define SAVE_AND_RESTORE_GYRO_OFFSETS_WHILE_CIRCLING 0 //!< more precision while circling
#define USE_ONLY_DGNSS_HEADING		0

#define AIRBORNE_TRIGGER_SPEED_COMP	0.5f //!< speed-compensator vario value m/s
#define AIRBORNE_TRIGGER_SPEED		15.0f //!< ground speed / m/s

#define FAST_SAMPLING_REQUENCY 		100.0f
#define FAST_SAMPLING_TIME 		0.01f
#define SLOW_SAMPLING_REQUENCY 		10.0f
#define SLOW_SAMPLING_TIME 		0.1f

#define GRAVITY				9.81f
#define ONE_DIV_BY_GRAVITY_TIMES_2 0.0509684f
#define RECIP_GRAVITY 0.1019368f

#define VECTOR_AVERAGE_COUNT_SETUP	100 //!< average count for sensor orientation setup

#endif /* NAV_ALGORITHMS_NAV_TUNING_PARAMETERS_H_ */
