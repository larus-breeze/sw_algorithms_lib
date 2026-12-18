/***********************************************************************//**
 * @file 		GNSS.h
 * @brief 		uBlox GNSS + D-GNSS interface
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

#ifndef DRIVER_GPS_H_
#define DRIVER_GPS_H_

#include "system_configuration.h"
#include "float3vector.h"
#include "embedded_memory.h"
#include "reminder_flag.h"
#include "persistent_data.h" // GNSS_configration_t

extern uint64_t FAT_time; //!< DOS FAT time for file usage

extern reminder_flag GNSS_new_data_ready;

#define PVT_PREAMBLE 		0x070162b5
#define RELPOSNED_PREAMBLE 	0x3c0162b5
#define DAHEADING_PREAMBLE	0x450162b5

//! binary data stream coming from the Ublox GNSS receiver
typedef struct
{
  uint32_t iTOW; // time of week
  uint16_t year;
  uint8_t month;
  uint8_t day;
  int8_t hour;
  int8_t minute;
  int8_t second;
  uint8_t valid;	// bits MSB -> LSB mag-decl tim-res time data
  uint32_t tAcc; 	// timing accuracy
  int32_t nano; 	// time fraction, signed
  uint8_t fix_type;
  uint8_t fix_flags;
  uint8_t fix_flags2;
  uint8_t num_SV;
  int32_t longitude;	// 10^-7 deg
  int32_t latitude;
  int32_t height_ellip;	// WGS84 height / mm
  int32_t height; 	// MSL height / mm
  uint32_t hAcc;	// horizontal accuracy / mm
  uint32_t vAcc;	// vertical accuracy / mm
  int32_t speed[3]; 	// NED velocity mm/s
  uint32_t gSpeed; 	// Ground speed / mm/s
  uint32_t gTrack;	// track direction / 10^-5 deg
  uint32_t sAcc; 	// speed accuracy mm/s
  uint32_t headAcc;	// heading accuracy 10^-5 deg
  uint16_t pDOP;	// 0.01 units
  uint8_t reserved[14]; // useless
} uBlox_pvt;

//! binary data stream coming from the Ublox D-GNSS receiver
typedef struct
{
  uint8_t version; 	// =0x01
  uint8_t dummy;	// reserved
  uint16_t ref_ID;	// ref station ID=0..4095
  uint32_t TOW;		// time of week
  int32_t relPosN;	// rel pos N / cm
  int32_t relPosE;	// rel pos E / cm
  int32_t relPosD;	// rel pos D / cm
  int32_t relPoslength;	// rel pos length / cm
  int32_t relPosheading;// rel pos heading / 1E⁻5 degrees
  uint32_t dummy1;	// reserved
  int8_t relPosHP_N;	// high precision north component / 0.1mm
  int8_t relPosHP_E;	// high precision east  component / 0.1mm
  int8_t relPosHP_D;	// high precision down  component / 0.1mm
  int8_t relPosHP_len;	// high precision length / 0.1mm
  uint32_t accN;	// accuracy north / 0.1mm
  uint32_t accE;	// accuracy north / 0.1mm
  uint32_t accD;	// accuracy north / 0.1mm
  uint32_t acc_len;	// accuracy length / 0.1mm
  uint32_t acc_heading;	// accuracy heading / 1e-5 degrees
  uint32_t dummy2;	// reserved
  uint32_t flags;	// 0b1100110111 if optimal result
} uBlox_relpos_NED;

//! binary data stream coming from the Ublox D-GNSS receiver
typedef struct
{
  uint8_t version; 	// = 0x02
  uint8_t dummy[3];	// reserved
  uint32_t TOW;		// time of week
  int32_t relPosN;	// rel pos N / mm
  int32_t relPosE;	// rel pos E / mm
  int32_t relPosD;	// rel pos D / mm
  int32_t relPoslength;	// rel pos length / mm
  int32_t relPosheading;// rel pos heading / 1E⁻5 degrees
  uint32_t dummy1;	// reserved
  uint32_t accN;	// accuracy north / mm
  uint32_t accE;	// accuracy north / mm
  uint32_t accD;	// accuracy north / mm
  uint32_t acc_len;	// accuracy length / mm
  uint32_t acc_heading;	// accuracy heading / 1e-5 degrees
  uint32_t dummy2;	// reserved
  uint32_t flags;	// bit 0 : fix ok, bit2: rel pos valid
} uBlox_DAHEADING;

typedef enum { FIX_none, FIX_dead, FIX_2d, FIX_3d} FIX_TYPE;
typedef enum { GNSS_HAVE_FIX, GNSS_NO_FIX,
  GNSS_ERROR_1,
  GNSS_ERROR_2,
  GNSS_ERROR_3,
  GNSS_ERROR_4,
  GNSS_ERROR_5,
  GNSS_ERROR_6,
  GNSS_ERROR_7,
  GNSS_ERROR_8,
  GNSS_ERROR_9,
  GNSS_ERROR_10
} GNSS_Result;

// bits within sat_fix_type
#define SAT_FIX_NONE 	0
#define SAT_FIX 	1
#define SAT_HEADING 	2
#define DIFFERENTIAL_SOLUTION 4
#define CARRIER_SOLUTION_MASK 0b11000000

//! Contains all important data from the GNSS
typedef struct
{
  float3vector position;  	//!< NED / meters
  float3vector speed;  	//!< NED / m/s
  float3vector acceleration;  	//!< NED / m/s^2 (from GNSS velocity derivative)
  float  heading_motion;	//!< ground track in degrees
  float  speed_motion;		//!< ground speed m/s
  float3vector relPosNED;	//!< vector from primary to secondary GNSS antenna
  float relPosHeading;		//!< heading from D-GNSS
  float speed_acc;		//!< speed accuracy m/s

  double latitude;		//!< latitude / degrees
  double longitude;		//!< longitude / degrees

  uint8_t year;
  uint8_t month;
  uint8_t day;
  uint8_t hour;

  uint8_t minute;
  uint8_t second;
  uint8_t SATS_number;	//!< number of tracked satellites
  uint8_t sat_fix_type;	//!< bit 0: SAT FIX, bit 1: SAT HEADING available
  int32_t nano;		// nanoseconds offset to time above

  int16_t geo_sep_dm; 	//!< (WGS ellipsoid height - elevation MSL) in 0.1m units
  uint16_t dummy;
} legacy_coordinates_t;

//! Contains all important data from the D-GNSS
typedef struct
{
  double latitude;		//!< latitude / degrees
  double longitude;		//!< longitude / degrees
  float	GNSS_MSL_altitude;  	//!< altitude above mean sea level

  float3vector velocity;  	//!< NED / m/s
  float speed_acc;		//!< speed accuracy m/s


  uint8_t year;
  uint8_t month;
  uint8_t day;
  uint8_t hour;

  uint8_t minute;
  uint8_t second;
  uint8_t SATS_number;		//!< number of tracked satellites
  uint8_t sat_fix_type;		//!< bit 0: SAT FIX, bit 1: SAT HEADING available
  int32_t nano;			// nanoseconds offset to time above

  int16_t geo_sep_dm; 		//!< (WGS ellipsoid height - elevation MSL) in 0.1m units
  uint16_t pDOP;		//!< Position dilution of precision 0.01 units

  float3vector relPosNED;	//!< vector from primary to secondary GNSS antenna
  float relPosHeading;		//!< heading from D-GNSS
} D_GNSS_coordinates_t;

//! Receiver accuracy estimates (1-sigma), used as Kalman measurement noise.
//! Kept out of D_GNSS_coordinates_t, whose layout is logged and replayed.
//! Zero means "not reported".
typedef struct
{
  float hAcc;		//!< horizontal position accuracy / m (NAV-PVT)
  float vAcc;		//!< vertical position accuracy / m (NAV-PVT)
  float heading_acc;	//!< D-GNSS heading accuracy / rad
} GNSS_noise_t;

#if SUPPORT_D_GNSS_ACCURACY

typedef struct
{
  float relPosLength;		//!< D-GNSS baseline length / m
  float relPosAccN;		//!< D-GNSS baseline accuracy North / m
  float relPosAccE;		//!< D-GNSS baseline accuracy East / m
  float relPosAccD;		//!< D-GNSS baseline accuracy Down / m
  float relPosAccLen;		//!< D-GNSS baseline length accuracy / m
  float relPosHeadingAcc;	//!< D-GNSS heading accuracy / rad
} D_GNSS_accuracy_t;

#endif

//! Contains all important data from the GNSS
typedef struct
{
  double latitude;		//!< latitude / degrees
  double longitude;		//!< longitude / degrees
  float	GNSS_MSL_altitude;  	//!< altitude above mean sea level

  float3vector velocity;  	//!< NED / m/s
  float speed_acc;		//!< speed accuracy m/s

  uint8_t year;
  uint8_t month;
  uint8_t day;
  uint8_t hour;

  uint8_t minute;
  uint8_t second;
  uint8_t SATS_number;		//!< number of tracked satellites
  uint8_t sat_fix_type;		//!< bit 0: SAT FIX, bit 1: SAT HEADING available
  int32_t nano;			// nanoseconds offset to time above

  int16_t geo_sep_dm; 		//!< (WGS ellipsoid height - elevation MSL) in 0.1m units
  uint16_t pDOP;		//!< Position dilution of precision 0.01 units

} GNSS_coordinates_t;

//! Organizing the data transfer from a uBlox-GNSS receiver
class GNSS_type
{
public:
#if SUPPORT_D_GNSS_ACCURACY
  GNSS_type( D_GNSS_coordinates_t & coo, D_GNSS_accuracy_t &acc);
#else
  GNSS_type( D_GNSS_coordinates_t & coo);
#endif
  GNSS_Result update( const uint8_t * data);
  GNSS_Result update_delta_X20D( const uint8_t * data);
  GNSS_Result update_delta_F9x( const uint8_t * data);
  GNSS_Result update_combined ( const uint8_t *data, GNSS_configuration_t gnss);

  void report_dead_GNSS( void);

  uint64_t get_FAT_time( void) const
  {
    return FAT_time;
  }
  void clear_sat_fix_type( void)
  {
    coordinates.sat_fix_type = SAT_FIX_NONE;
  }

  //! read under GNSS_data_guard, like the coordinates
  const GNSS_noise_t & get_noise( void) const
  {
    return noise;
  }

private:
  D_GNSS_coordinates_t &coordinates;
  GNSS_noise_t noise;
#if SUPPORT_D_GNSS_ACCURACY
  D_GNSS_accuracy_t &accuracy;
#endif
  inline bool checkSumCheck ( const uint8_t *buffer, uint8_t length)
  {
    if( (buffer[2] != length) || (buffer[3] !=0))
        return false;

    //Checksum A and B
    uint8_t CK_A = 0, CK_B = 0;
    for (int i = 0; i < (length + 4); i++)
  	{
  	  CK_A = CK_A + buffer[i];
  	  CK_B = CK_B + CK_A;
  	}
   return ((CK_A == buffer[length + 4]) && (CK_B == buffer[length + 5]));
  }
};

extern GNSS_type GNSS;

#endif /* DRIVER_GPS_H_ */
