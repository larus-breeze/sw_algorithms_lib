/** ***********************************************************************
 * @file		parameter_setting.h
 * @brief		interface to set parameters via CAN and NMEA
 * @author		Dr. Klaus Schaefer
 **************************************************************************/

#ifndef PARAMETER_SETTING_H_
#define PARAMETER_SETTING_H_

#include "signal_flight_event.h"

typedef enum
{
  MC_CREADY,
  BALLAST,
  BUGS,
  QNH,
  VARIO_MODE
}
parameter_type;

typedef struct
{
  parameter_type type;
  float32_t value;
}
parameter_setting_message;

//! 16-bit log value of a setting passing the CAN <-> NMEA gateway, from CAN units:
//! bits 12..15 = parameter_type, bits 0..11 = value (clipped to 0 .. 4095):
//! MC_CREADY cm/s, BALLAST fraction * 1000, BUGS % (factor 1.0 .. 1.5 -> 0 .. 50),
//! QNH (hPa - 800) * 10, VARIO_MODE 0 = vario (circling), 1 = speed to fly
inline int16_t parameter_log_value( parameter_type type, float32_t value)
{
  float32_t scaled;
  switch( type)
    {
    case MC_CREADY:
      scaled = value * 100.0f;
      break;
    case BALLAST:
      scaled = value * 1000.0f;
      break;
    case BUGS:
      scaled = (value - 1.0f) * 100.0f;
      break;
    case QNH:
      scaled = (value - 80000.0f) * 0.1f; // Pa
      break;
    case VARIO_MODE:
    default:
      scaled = value;
      break;
    }
  if( ! (scaled >= 0.0f)) // also NaN
    scaled = 0.0f;
  if( scaled > 4095.0f)
    scaled = 4095.0f;
  return (int16_t)(uint16_t)( ((uint32_t)type << 12) | (uint32_t)( scaled + 0.5f));
}

//! logs a setting passing the gateway (direction NMEA_TO_CAN or CAN_TO_NMEA)
//! only if its log value differs from the one logged last for this parameter.
//! One instance per direction, as a local of the task (restricted tasks may
//! not write static data).
class gateway_event_logger
{
public:
  explicit gateway_event_logger( debug_points dir)
  : direction( dir)
  {
    for( unsigned i = 0; i < N_PARAMETERS; ++i)
      last[i] = NOTHING_LOGGED;
  }
  void log( parameter_type type, float32_t value)
  {
    unsigned i = (unsigned)type;
    if( i >= N_PARAMETERS)
      return;
    int16_t log_value = parameter_log_value( type, value);
    if( log_value == last[i])
      return; // unchanged
    last[i] = log_value;
    signal_debug_event( direction, log_value);
  }
private:
  enum { N_PARAMETERS = VARIO_MODE + 1 };
  static const int16_t NOTHING_LOGGED = -1; // 0xffff: no parameter_type 15
  debug_points direction;
  int16_t last[N_PARAMETERS];
};

#endif // PARAMETER_SETTING_H_
