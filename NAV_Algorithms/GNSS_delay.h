/***********************************************************************//**
 * @file		GNSS_delay.h
 * @brief		age of a GNSS epoch, measured with the time-of-week clock
 * @license 		This project is released under the GNU Public License GPL-3.0
 **************************************************************************/

#ifndef GNSS_DELAY_H_
#define GNSS_DELAY_H_

#include <stdint.h>
#include "GNSS.h"
#include "NAV_tuning_parameters.h"

//! Deviation of the age of a GNSS epoch from its configured value (SINGLE_GNSS_DELAY,
//! D_GNSS_GNSS_DELAY, D_GNSS_HEADING_DELAY) / ms, to be added to that value.
//!
//! The arrival of an epoch scatters by several ms and it then waits up to 10 ms for the
//! next IMU sample. The IMU time stamps come from the time-of-week clock, which filters
//! this scatter out: IMU time - epoch time shows how late this epoch really is.
//! The mean receiver latency can't be seen here: the clock is set from the arrival time,
//! so it lags by that latency. It stays in the configured delays.
//!
//! @param IMU_timestamp_ms	UTC time of week of the last IMU sample before the epoch was taken
//! @return 			0 if the clock is not synchronized or the time stamp is not a real one
inline int GNSS_delay_deviation_ms( int32_t IMU_timestamp_ms, const D_GNSS_coordinates_t & coordinates)
{
#if GNSS_DELAY_FROM_TIMESTAMP
  const int32_t MS_PER_DAY = 86400000;

  int32_t epoch_ms = ( ( coordinates.hour * 60 + coordinates.minute) * 60 + coordinates.second) * 1000
      + coordinates.nano / 1000000; // nano is signed

  // the epoch has no day of the week: compare the time of day, across midnight
  int32_t age_ms = ( IMU_timestamp_ms % MS_PER_DAY - epoch_ms) % MS_PER_DAY;
  if( age_ms > MS_PER_DAY / 2)
    age_ms -= MS_PER_DAY;
  else if( age_ms < -MS_PER_DAY / 2)
    age_ms += MS_PER_DAY;

  // The analyzer makes up time stamps for logs without them: these are never later than the epoch.
  if( ( age_ms < GNSS_CLOCK_AGE_MIN_MS) || ( age_ms > GNSS_CLOCK_AGE_MAX_MS))
    return 0;
  return age_ms - GNSS_CLOCK_AGE_MEAN_MS;
#else
  (void) IMU_timestamp_ms;
  (void) coordinates;
  return 0;
#endif
}

#endif /* GNSS_DELAY_H_ */
