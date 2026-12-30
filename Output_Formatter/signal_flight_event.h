#ifndef SIGNAL_FLIGHT_EVENT_H_
#define SIGNAL_FLIGHT_EVENT_H_

enum event
{
  NO_EVENT,

  MAG_CALIBRATION_DONE,
  EXT_MAG_CALIBRATION_DONE,
  AIR_DENSITY_MODIFIED,

  EEPROM_CONFIGURATION_CHANGED,
  CAN_COMMAND_RECEIVED,
  DEBUGGER_DATA,

  ACCELERATION_CALIBRATION_DONE,
  GNSS_LOG,
};

typedef enum
{
  UNSPECIFIED_ERROR,
  GNSS_TIMEOUT_HALF,
  GNSS_TIMEOUT_FULL,
  GNSS_DATA_ERROR,
  GNSS_RECOVERED,	// receiver delivers epochs again after a timeout (appended: keeps old codes)
  GNSS_STALE_EPOCH,	// receiver repeats the last epoch (weak reception) -> treated as no data
  CAN_QUEUE_OVERFLOW,	// CAN packet(s) dropped, subscriber queue full: value 0 = drops start,
			// value n > 0 = drops ended, n packets lost (capped at 0x7fff)
  CAN_BUS_ERROR,	// CAN link lost (bus error, e.g. no ACK = no other node): driver off,
			// value = error status: bit 0 warning, 1 passive, 2 bus-off,
			// bits 4..6 last error code, bits 8..15 TX error counter
  CAN_BUS_OK,		// CAN link (back) up, frames get through: value = seconds since
			// CAN_BUS_ERROR (capped at 0x7fff), 0 = first time after power-up
  NMEA_TO_CAN,		// gateway: $PLARS,H / $g setting from NMEA put on CAN,
  CAN_TO_NMEA,		// gateway: CAN setting sent as $PLARS,L to NMEA,
			// value of both: see parameter_log_value() (parameter_setting.h),
			// logged only if changed (per parameter and direction)
  MAG_CALIBRATION_IMPLAUSIBLE // compass calibration result rejected by the plausibility check,
			// the calibration in use is kept: value = isotropy * 1000 (1000 = gain * rotation),
			// negative if mirrored (determinant <= 0), -32768 if not finite.
			// The (EXT_)MAG_CALIBRATION_DONE event that follows tells which magnetometer.
} debug_points;

void signal_logger_event( uint32_t event);

inline void signal_debug_event( debug_points event, int16_t value = 0)
{
  signal_logger_event( (uint32_t)(DEBUGGER_DATA | event << 8) | ((uint32_t)value << 16));
}

inline void signal_GNSS_log_event( uint32_t explanation)
{
  signal_logger_event( (uint32_t)GNSS_LOG | explanation << 8);
}


#endif /* SIGNAL_FLIGHT_EVENT_H_ */
