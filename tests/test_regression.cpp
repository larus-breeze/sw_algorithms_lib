// Regression tests for the Larus algorithm library.
// Runs on the host and, via QEMU, on a Cortex-M4F (see tests/Makefile).
// Returns 0 if all checks pass.

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdint.h>

#include "embedded_math.h"
#include "float3matrix.h"
#include "quaternion.h"
#include "NAV_tuning_parameters.h" // Linear_Least_Square_Fit.h needs it but does not include it
#include "Linear_Least_Square_Fit.h"
#include "ascii_support.h"
#include "abstract_EEPROM_storage.h"
#include "flexible_log_file.h"
#include "CRC32.h"
#include "KalmanVario_UDU.h"
#include "microphone_analysis.h"
#include "organizer.h"
#include "NMEA_format.h"
#include "KalmanVario.h"
#include "static_pressure_error.h"
#include "air_density_rls.h"
#include "D_GNSS_baseline.h"
#include "GNSS_delay.h"
#if INS_VEL_2ND_AHRS
#include "AHRS_ins_vel.h"
#endif

// ---- environment stubs --------------------------------------------------
EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID> permanent_data_file;
uint32_t system_state;
void FLASH_write( uint32_t * dest, uint32_t * source, unsigned n_words, bool)
{
  memcpy( dest, source, n_words * sizeof( uint32_t));
}

bool read_EEPROM_value( EEPROM_PARAMETER_ID id, float &value) // returns true on error, like the firmware
{
  return not permanent_data_file.retrieve_data( id, 1, &value);
}
bool write_EEPROM_value( EEPROM_PARAMETER_ID id, float value)
{
  return permanent_data_file.store_data( id, 1, &value);
}
float configuration( EEPROM_PARAMETER_ID id)
{
  float value = 0.0f;
  if( read_EEPROM_value( id, value))
    for( const persistent_data_t * p = PERSISTENT_DATA; p < PERSISTENT_DATA + PERSISTENT_DATA_ENTRIES; ++p)
      if( p->id == id)
	value = p->default_value;
  return value;
}
static uint32_t last_logger_event = 0; // NO_EVENT
void signal_logger_event( uint32_t event) { last_logger_event = event; }
void trigger_compass_calibrator_3D_calculation( bool) {}
static magnetic_calculation_data_t magnetic_calculation_data;
compass_calibrator_3D_t compass_calibrator_3D( magnetic_calculation_data);
compass_calibrator_3D_t external_compass_calibrator_3D( magnetic_calculation_data);

static uint32_t log_buffer[512];
static unsigned log_words = 0;
bool write_block( uint32_t * begin, uint32_t size_words)
{
  memcpy( log_buffer + log_words, begin, size_words * sizeof( uint32_t));
  log_words += size_words;
  return true;
}

class test_log_file_t : public flexible_log_file_t
{
public:
  test_log_file_t( void) : flexible_log_file_t( log_buffer, 512) {}
  bool open( char *) { return true; }
  bool close( void) { return true; }
};

// ---- test helpers --------------------------------------------------------
static unsigned checks = 0, failures = 0;
static void check( bool ok, const char * what)
{
  ++checks;
  if( ! ok)
    {
      ++failures;
      printf( "FAIL: %s\n", what);
    }
}

// ---- tests ---------------------------------------------------------------
static void test_eeprom_file_system( void)
{
  static uint32_t storage[256];
  memset( storage, 0xff, sizeof storage);
  permanent_data_file.set_memory_to_existing_data( storage, storage + 256);

  float calibration[6] = { 0.01f, 1.01f, -0.02f, 0.99f, 0.03f, 1.02f };
  check( permanent_data_file.store_data( ACCELEROMETER_CALIBRATION, 6, calibration) != 0, "EEPROM: store data file");
  check( permanent_data_file.store_data( BOARD_ID, (uint8_t)42), "EEPROM: store direct value");
  calibration[0] = 0.5f; // newer version of the same entry
  check( permanent_data_file.store_data( ACCELEROMETER_CALIBRATION, 6, calibration) != 0, "EEPROM: store update");

  EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID> after_reboot;
  check( after_reboot.set_memory_to_existing_data( storage, storage + 256), "EEPROM: consistent after reboot");
  float read_back[6] = { 0 };
  check( after_reboot.retrieve_data( ACCELEROMETER_CALIBRATION, 6, read_back)
	 && memcmp( read_back, calibration, sizeof calibration) == 0, "EEPROM: newest data file read back");
  uint8_t board_id = 0;
  check( after_reboot.retrieve_data( BOARD_ID, board_id) && board_id == 42, "EEPROM: direct value read back");
  check( ! after_reboot.retrieve_data( MAG_SENSOR_XFER_MATRIX, 12, read_back), "EEPROM: missing entry reported");

  storage[2] ^= 0x00000001; // corrupt the first data file
  EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID> corrupted;
  corrupted.set_memory_to_existing_data( storage, storage + 256);
  check( corrupted.retrieve_data( ACCELEROMETER_CALIBRATION, 6, read_back), "EEPROM: newer entry still valid after corrupting an older one");
}

// EEPROM node word: id | size << 8 | data << 16 (size in words, including the node)
static uint32_t eeprom_node( unsigned id, unsigned size)
{
  return id | (size << 8);
}

static void test_eeprom_malformed_nodes( void)
{
  // the area is 16 words; the words behind it are not part of it
  static uint32_t storage[24];
  const unsigned id = ACCELEROMETER_CALIBRATION;

  // node with size 0: the scan used to loop forever on it during boot
  memset( storage, 0xff, sizeof storage);
  storage[0] = eeprom_node( id, 0);
  EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID> size_zero;
  check( ! size_zero.set_memory_to_existing_data( storage, storage + 16), "EEPROM: node with size 0 reported as inconsistent");

  // completely filled area: the free space is at its end, not behind it
  memset( storage, 0xff, sizeof storage);
  for( unsigned i = 0; i < 17; ++i) // one more node behind the area
    storage[i] = eeprom_node( id, 1);
  EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID> full;
  full.set_memory_to_existing_data( storage, storage + 16);
  check( full.get_remaining_space_words() == 0, "EEPROM: full area has no free space left");

  // node reaching beyond the area: not registered, area reported as inconsistent
  memset( storage, 0xff, sizeof storage);
  storage[0] = eeprom_node( id, 20);
  EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID> too_long;
  check( ! too_long.set_memory_to_existing_data( storage, storage + 16), "EEPROM: node beyond the area reported as inconsistent");
  check( too_long.find_datum( id) == 0, "EEPROM: node beyond the area not registered");
}

static void test_crc32( void)
{
  // STM32F4 CRC unit (CRC-32/MPEG-2, fed word by word): reference value for the word 0x12345678
  CRC32 crc;
  crc.update( 0x12345678);
  check( crc.get_value() == 0xDF8A8A2B, "CRC32: STM32 reference value");
}

static void test_log_record_headers( void)
{
  test_log_file_t log;
  uint32_t data[3] = { 1, 2, 3 };

  // format version 1: CRC16 over the record header only
  log_words = 0;
  log.append_record( (flexible_log_file_record_type)7, data, 3);
  check( log_words == 4, "log v1: header + data written");
  check( flexible_log_file_t::verify_record_get_size( log_buffer) == 3, "log v1: record size");
  log_buffer[0] ^= 0x00010000;
  check( flexible_log_file_t::verify_record_get_size( log_buffer) == 0, "log v1: corrupted CRC rejected");

  // format version 2: CRC32 over header and data, folded to 16 bits
  log_words = 0;
  log.append_record( EEPROM_FILE, data, 3, 2);
  // expected header computed independently (bitwise CRC-32/MPEG-2 over the words 0x0000040B, 1, 2, 3)
  check( log_buffer[0] == 0x0569040B, "log v2: header with CRC as written by the format");
  check( flexible_log_file_t::verify_record_get_size( log_buffer, 2) == 3, "log v2: record size");
  log_buffer[2] ^= 1;
  check( flexible_log_file_t::verify_record_get_size( log_buffer, 2) == 0, "log v2: corrupted data rejected");
  log_buffer[2] ^= 1;
  log_buffer[0] ^= 0x00010000;
  check( flexible_log_file_t::verify_record_get_size( log_buffer, 2) == 0, "log v2: corrupted CRC rejected");

  // size field 0 (corrupted header): rejected before the size is used.
  // 0x5E9B is the CRC16 that matches this header in format version 1.
  log_buffer[0] = 0x5E9B000B;
  check( flexible_log_file_t::verify_record_get_size( log_buffer) == 0, "log v1: size 0 rejected despite matching CRC");
  log_buffer[0] = 0x0000000B; // previously the CRC32 ran over 0xFFFFFFFF words here
  check( flexible_log_file_t::verify_record_get_size( log_buffer, 2) == 0, "log v2: size 0 rejected");
}

static void test_quaternion( void)
{
  const float angles[][3] = { { 0.1f, -0.2f, 0.3f }, { -1.0f, 0.5f, 2.5f }, { 0.0f, 0.0f, -3.0f } };
  for( auto &a : angles)
    {
      quaternion<float> q;
      q.from_euler( a[0], a[1], a[2]);
      eulerangle<float> e = q;
      check( fabsf( e.roll - a[0]) < 1e-5f && fabsf( e.pitch - a[1]) < 1e-5f && fabsf( e.yaw - a[2]) < 1e-5f,
	     "quaternion: euler round trip");

      float3matrix m;
      q.get_rotation_matrix( m);
      quaternion<float> q2;
      q2.from_rotation_matrix( m);
      eulerangle<float> e2 = q2;
      check( fabsf( e2.roll - a[0]) < 1e-4f && fabsf( e2.pitch - a[1]) < 1e-4f && fabsf( e2.yaw - a[2]) < 1e-4f,
	     "quaternion: rotation matrix round trip");
    }
}

static void test_least_square_fit( void)
{
  linear_least_square_fit<float> fit;
  for( int i = 0; i < 20; ++i)
    fit.add_value( (float)i, 3.0f + 0.5f * (float)i); // y = 3 + 0.5 x
  linear_least_square_result<float> r;
  check( fit.evaluate( r), "least squares: evaluation possible");
  check( fabsf( r.y_offset - 3.0f) < 1e-4f && fabsf( r.slope - 0.5f) < 1e-5f, "least squares: exact line recovered");

  // air density observer data: large offsets, small spread, good fit.
  // float32 must agree with double on the slope and on the residual-based slope variance
  linear_least_square_fit<float> f32;
  linear_least_square_fit<double> f64;
  uint32_t random = 12345;
  for( int i = 0; i < 200; ++i)
    {
      random = random * 1664525u + 1013904223u;
      float noise = (float)( random >> 8) / 8388608.0f - 1.0f; // uniform -1 .. 1
      float altitude = 4500.0f + 3.0f * (float)i;
      float pressure = 57000.0f - 7.5f * ( altitude - 4500.0f) + 3.0f * noise; // Pa
      f32.add_value( altitude, pressure);
      f64.add_value( altitude, pressure);
    }
  linear_least_square_result<float> r32;
  linear_least_square_result<double> r64;
  check( f32.evaluate( r32) && f64.evaluate( r64), "least squares: float32 evaluation possible");
  check( fabs( r32.slope / r64.slope - 1.0) < 1e-5, "least squares: float32 slope with large offsets");
  check( fabs( sqrt( r32.variance_slope / r64.variance_slope) - 1.0) < 1e-2, "least squares: float32 slope variance");
  check( fabs( r32.y_offset - r64.y_offset) < 2.0, "least squares: float32 offset");

  // weight 2 equals a duplicated sample, forgetting keeps the line
  linear_least_square_fit<double> twice, weighted;
  const double xs[] = { 1.0, 2.0, 4.0, 7.0}, ys[] = { 2.0, 2.9, 5.2, 7.9};
  for( unsigned i = 0; i < 4; ++i)
    {
      twice.add_value( xs[i], ys[i]);
      if( i == 2)
	twice.add_value( xs[i], ys[i]);
      weighted.add_value( xs[i], ys[i], i == 2 ? 2.0 : 1.0);
    }
  linear_least_square_result<double> rt, rw;
  twice.evaluate( rt);
  weighted.evaluate( rw);
  check( fabs( rt.slope - rw.slope) < 1e-12 && fabs( rt.variance_slope - rw.variance_slope) < 1e-12,
	 "least squares: weight 2 equals a duplicated sample");
  weighted.forget_older_data();
  weighted.evaluate( rt);
  check( fabs( rt.slope - rw.slope) < 1e-12 && weighted.get_count() == 2, "least squares: forgetting keeps the line");
}

static void test_ascii_formatting( void)
{
  // values that are formatted identically with truncation and with rounding
  struct { float value; unsigned decimals; const char * expected; } cases[] =
    { { 3.5f, 1, "3.5" }, { -12.5f, 1, "-12.5" }, { 0.25f, 2, "0.25" }, { 1013.25f, 2, "1013.25" }, { 42.0f, 3, "42.000" } };
  for( auto &c : cases)
    {
      char buffer[32];
      char * p = buffer;
      to_ascii_n_decimals( c.value, c.decimals, p);
      *p = 0;
      check( strcmp( buffer, c.expected) == 0, "ascii: to_ascii_n_decimals");
    }
}

// ---- GNSS + INS vertical channel (KalmanVario_UDU) ------------------------

//! synthetic flight: true net acceleration, accelerometer with bias, GNSS delayed and at 10 Hz
struct vertical_channel_simulation
{
  enum { DELAY = 7 }; // samples, as SINGLE_GNSS_DELAY
  KalmanVario_UDU_t filter;
  float h, v, a;			// truth, NED
  float past_h[DELAY + 1], past_v[DELAY + 1];
  unsigned sample;
  uint32_t noise_state;
  float noise_amplitude;
  float GNSS_altitude_error; // added to the reported (negative) altitude

  vertical_channel_simulation( float climb_rate)
    : h( -1000.0f), v( -climb_rate), a( 0.0f), sample( 0), noise_state( 12345u), noise_amplitude( 0.0f),
      GNSS_altitude_error( 0.0f)
  {
    filter.set_GNSS_delay_ms( DELAY * 10);
    for( unsigned i = 0; i <= DELAY; ++i)
      past_h[i] = h, past_v[i] = v;
  }
  float noise( void) // uniform -1 .. 1, reproducible on host and target
  {
    noise_state = noise_state * 1664525u + 1013904223u;
    return (float)( noise_state >> 8) / (float)( 1u << 23) - 1.0f;
  }
  void step( bool fix = true)
  {
    h += 0.01f * v + 0.00005f * a;
    v += 0.01f * a;
    for( unsigned i = DELAY; i > 0; --i)
      past_h[i] = past_h[i - 1], past_v[i] = past_v[i - 1];
    past_h[0] = h, past_v[0] = v;
    // measured + g = acceleration - correction, true correction -0.1 m/s^2
    float measured = a + 0.1f - GRAVITY + noise_amplitude * noise();
    bool GNSS_new = fix && ( sample % 10 == 0);
    filter.update( measured, GNSS_new, fix, past_h[DELAY] + GNSS_altitude_error, past_v[DELAY], 0.1f);
    ++sample;
  }
  void run( float seconds, bool fix = true)
  {
    for( unsigned i = 0; i < (unsigned)( seconds * 100.0f + 0.5f); ++i)
      step( fix);
  }
};

static void test_vertical_channel( void)
{
  {
    vertical_channel_simulation sim( 2.0f);
    sim.noise_amplitude = 1.0f; // rms 0.577 m/s^2
    sim.run( 110.0f);
    float sum = 0.0f;
    for( unsigned i = 0; i < 1000; ++i)
      {
	sim.step();
	sum += sim.filter.get_acceleration_down();
      }
    float acceleration_mean = sum / 1000.0f;
    check( sim.filter.is_valid(), "UDU vario: initialized at the first fix");
    check( fabsf( sim.filter.get_x( KalmanVario_UDU_t::VELOCITY_DOWN) + 2.0f) < 0.05f, "UDU vario: constant climb, velocity");
    check( fabsf( sim.filter.get_x( KalmanVario_UDU_t::ACCELERATION_CORRECTION) + 0.1f) < 0.03f, "UDU vario: accelerometer bias estimated");
    printf( "UDU vario: mean net acceleration %.3f m/s^2 (standard error of the noise 0.018)\n", (double)acceleration_mean);
    check( fabsf( acceleration_mean) < 0.07f, "UDU vario: net acceleration bias corrected");
    check( fabsf( sim.filter.get_x( KalmanVario_UDU_t::NEGATIVE_ALTITUDE) - sim.h) < 0.5f, "UDU vario: altitude");
  }
  {
    // pull-up: 2 m/s^2 for 1 s, noise-free
    vertical_channel_simulation sim( 0.0f);
    sim.run( 60.0f);
    float max_velocity_error = 0.0f, acceleration_after_200ms = 0.0f;
    sim.a = 2.0f;
    for( unsigned i = 0; i < 300; ++i)
      {
	if( i == 100)
	  sim.a = 0.0f;
	sim.step();
	if( i == 19)
	  acceleration_after_200ms = sim.filter.get_acceleration_down();	// unfiltered: immediate
	float error = fabsf( sim.filter.get_x( KalmanVario_UDU_t::VELOCITY_DOWN) - sim.v);
	if( error > max_velocity_error)
	  max_velocity_error = error;
      }
    printf( "UDU vario step: acceleration after 200 ms %.3f m/s^2, max velocity error %.3f m/s\n",
	    (double)acceleration_after_200ms, (double)max_velocity_error);
    check( fabsf( acceleration_after_200ms - 2.0f) < 0.02f, "UDU vario: acceleration step response");
    check( max_velocity_error < 0.1f, "UDU vario: velocity follows an acceleration step");
  }
  {
    vertical_channel_simulation sim( 1.0f);
    sim.run( 60.0f);
    sim.run( 5.0f, false);
    check( sim.filter.is_valid() && fabsf( sim.filter.get_x( KalmanVario_UDU_t::VELOCITY_DOWN) - sim.v) < 0.2f,
	   "UDU vario: dead reckoning during a short GNSS outage");
    sim.run( 6.0f, false);
    check( ! sim.filter.is_valid(), "UDU vario: invalid after a long GNSS outage");
    sim.run( 30.0f);
    check( sim.filter.is_valid() && fabsf( sim.filter.get_x( KalmanVario_UDU_t::VELOCITY_DOWN) - sim.v) < 0.05f,
	   "UDU vario: restart after the outage");
  }
  {
    // bad first fix: altitude 700 m wrong (as D-KCOM 260804: 0 m reported at 692 m), then correct
    vertical_channel_simulation sim( 1.0f);
    sim.GNSS_altitude_error = 700.0f;
    sim.run( 0.11f);
    sim.GNSS_altitude_error = 0.0f;
    sim.run( 2.0f);
    float error_after_2s = fabsf( sim.filter.get_x( KalmanVario_UDU_t::NEGATIVE_ALTITUDE) - sim.h);
    sim.run( 3.0f);
    float error_after_5s = fabsf( sim.filter.get_x( KalmanVario_UDU_t::NEGATIVE_ALTITUDE) - sim.h);
    printf( "UDU vario bad first fix: altitude error after 2 s %.1f m, after 5 s %.2f m\n",
	    (double)error_after_2s, (double)error_after_5s);
    check( error_after_5s < 1.0f, "UDU vario: realigned after a bad first fix");
    check( fabsf( sim.filter.get_x( KalmanVario_UDU_t::VELOCITY_DOWN) - sim.v) < 0.1f,
	   "UDU vario: velocity unaffected by the realignment");
  }
  {
    // a short GNSS altitude spike (0.5 s, 50 m) must not realign the altitude
    vertical_channel_simulation sim( 1.0f);
    sim.run( 60.0f);
    sim.GNSS_altitude_error = -50.0f;
    sim.run( 0.5f);
    sim.GNSS_altitude_error = 0.0f;
    float max_error = 0.0f;
    for( unsigned i = 0; i < 500; ++i)
      {
	sim.step();
	float error = fabsf( sim.filter.get_x( KalmanVario_UDU_t::NEGATIVE_ALTITUDE) - sim.h);
	if( error > max_error)
	  max_error = error;
      }
    printf( "UDU vario GNSS spike 50 m / 0.5 s: max altitude error afterwards %.2f m\n", (double)max_error);
    check( max_error < 5.0f, "UDU vario: short GNSS altitude spike rejected");
  }
}


// ---- static pressure error learning and pneumatic lag compensation -------
//! synthetic flight: thermal-like altitude and independent speed changes,
//! p = p0 - rho g h( t - lag) + c q + noise
struct static_error_simulation
{
  float t;
  uint32_t random_state;
  static_error_simulation( void) : t( 0.0f), random_state( 12345u) {}
  float noise( void) // uniform -1 .. 1
  {
    random_state = random_state * 1664525u + 1013904223u;
    return (float)( random_state >> 8) / 8388608.0f - 1.0f;
  }
  static float altitude( float time)
  {
    return 1500.0f + 120.0f * sinf( 2.0f * M_PI_F * time / 150.0f);
  }
  void run( static_pressure_error_t &learner, float minutes, float c, float lag,
	    float q_amplitude = 300.0f, float usable_period = 0.0f)
  {
    for( unsigned i = 0; i < (unsigned)( minutes * 6000.0f); ++i)
      {
	t += 0.01f;
	float h = altitude( t);
	float w = 120.0f * 2.0f * M_PI_F / 150.0f * cosf( 2.0f * M_PI_F * t / 150.0f);
	float q = 900.0f + q_amplitude * sinf( 2.0f * M_PI_F * t / 41.0f);
	float p = 90000.0f - 1.0f * 9.81f * altitude( t - lag) + c * q + 2.0f * noise();
	bool usable = usable_period <= 0.0f || fmodf( t, usable_period) > 1.0f;
	learner.update( p, q, h, w, usable);
      }
  }
};

static void test_static_pressure_error( void)
{
  {
    static_pressure_error_t learner;
    learner.set_stored( 0.0f, 0.0f, false);
    static_error_simulation sim;
    sim.run( learner, 40.0f, 0.03f, 0.25f);
    float c = 0.0f, lag = 0.0f;
    bool ok = learner.get_flight_result( c, lag);
    printf( "static error learning: %u blocks, c %.4f (0.03), lag %.3f s (0.25), active c %.4f lag %.3f s\n",
	    learner.get_block_count(), (double)c, (double)lag,
	    (double)learner.get_coefficient(), (double)learner.get_lag());
    check( ok && learner.get_block_count() >= 13, "static error: blocks qualify");
    check( fabsf( c - 0.03f) < 0.002f, "static error: coefficient learned");
    check( fabsf( lag - 0.25f) < 0.02f, "static error: lag learned");
    check( fabsf( learner.get_coefficient() - 0.03f) < 0.003f && fabsf( learner.get_lag() - 0.25f) < 0.03f,
	   "static error: active values follow the flight result");

    float stored_c, stored_lag;
    check( learner.merge_after_landing( stored_c, stored_lag) && fabsf( stored_c - c) < 1e-6f,
	   "static error: first flight result stored");
    sim.run( learner, 40.0f, -0.01f, 0.15f);
    check( learner.merge_after_landing( stored_c, stored_lag)
	   && fabsf( stored_c - 0.01f) < 0.002f && fabsf( stored_lag - 0.2f) < 0.02f,
	   "static error: flights averaged in the stored value");
  }
  {
    static_pressure_error_t learner;
    learner.set_stored( -0.05f, 0.3f, true);
    check( learner.get_coefficient() == -0.05f && learner.get_lag() == 0.3f, "static error: stored values active at once");
    static_error_simulation sim;
    sim.run( learner, 12.0f, 0.0f, 0.0f, 20.0f); // too little speed variation
    sim.run( learner, 12.0f, 0.0f, 0.0f, 300.0f, 120.0f); // interrupted every 2 min
    float c, lag;
    check( learner.get_block_count() == 0 && ! learner.get_flight_result( c, lag)
	   && learner.get_coefficient() == -0.05f, "static error: unsuitable data ignored");
    check( ! learner.merge_after_landing( c, lag), "static error: nothing stored without a flight result");
    learner.set_stored( NAN, 0.3f, true);
    check( learner.get_coefficient() == 0.0f && learner.get_lag() == 0.0f, "static error: implausible stored values rejected");
  }
  {
    // pressure vario: altitude measurement 0.3 s late, oscillating climb (thermal) +- 6.3 m/s
    float rms[2];
    for( unsigned compensated = 0; compensated < 2; ++compensated)
      {
	KalmanVario_t filter( -1000.0f, 0.0f, 0.0f, - GRAVITY);
	if( compensated)
	  filter.set_delay( 0.3f);
	float sum = 0.0f;
	unsigned n = 0;
	const float omega = 2.0f * M_PI_F / 30.0f;
	for( unsigned i = 0; i < 18000; ++i)
	  {
	    float t = 0.01f * (float)i;
	    float h_late = 1000.0f + 30.0f * sinf( omega * ( t - 0.3f));
	    float a_up = - 30.0f * omega * omega * sinf( omega * t);
	    float v_down = filter.update( - h_late, - a_up - GRAVITY);
	    float error = v_down + 30.0f * omega * cosf( omega * t);
	    if( i >= 12000)
	      {
		sum += error * error;
		++n;
	      }
	  }
	rms[compensated] = sqrtf( sum / (float)n);
      }
    printf( "pressure vario with 0.3 s lag: velocity error rms %.3f m/s, compensated %.3f m/s\n",
	    (double)rms[0], (double)rms[1]);
    check( rms[1] < 0.05f && rms[1] < 0.2f * rms[0], "pressure vario: lag compensated");
  }
}

// air density from the online whole-flight pressure fit: synthetic 4 h flight,
// density linear in altitude, static error 0.04 q, lag 0.2 s, 3 Pa noise,
// pressure drift linear (exactly representable) or with a 30 Pa / 3 h sine (curved drift)
static void simulate_air_density_rls( float drift_sine, float &first_result_s, float &max_error_after_10_min,
				      float &rms_after_30_min, float &c_learned, float &max_error_first_10_min)
{
  const float rho0 = 1.20f, k = 9.0e-5f;	// rho = rho0 ( 1 - k h)
  const float c = 0.04f, lag = 0.2f;
  air_density_rls_t rls;
  uint32_t random = 4711;
  float h = 400.0f, v = 30.0f;
  float h_history[8] = { 400.0f, 400.0f, 400.0f, 400.0f, 400.0f, 400.0f, 400.0f, 400.0f};
  float sum2 = 0.0f;
  unsigned n = 0;
  bool climbing = true;
  float top = 1000.0f, bottom = 0.0f;
  first_result_s = -1.0f;
  max_error_after_10_min = 0.0f;
  max_error_first_10_min = 0.0f;
  for( unsigned i = 0; i < 4 * 36000; ++i)
    {
      float t = 0.1f * (float)i;
      // tow to 1000 m, then thermals of 400..600 m and glides of 300 m in a slowly moving band
      float w;
      if( climbing)
	{
	  w = ( t < 300.0f) ? 2.5f : 2.0f;
	  v = ( t < 300.0f) ? 33.0f : 25.0f;
	  if( h > top)
	    {
	      climbing = false;
	      bottom = top - 300.0f;
	    }
	}
      else
	{
	  w = -1.2f;
	  v = 38.0f + 6.0f * sinf( t * 0.05f);
	  if( h < bottom)
	    {
	      climbing = true;
	      top = bottom + 400.0f + 200.0f * sinf( t * 0.0005f);
	    }
	}
      h += 0.1f * w;
      for( unsigned j = 7; j > 0; --j)
	h_history[j] = h_history[j - 1];
      h_history[0] = h;
      float h_late = h_history[(unsigned)( lag * 10.0f + 0.5f)];
      float q = 0.5f * rho0 * ( 1.0f - k * h) * v * v;
      random = random * 1664525u + 1013904223u;
      float noise = ((float)( random >> 8) / 16777216.0f - 0.5f) * 2.0f * 1.732f * 3.0f; // 3 Pa rms
      float p = 101000.0f + 60.0f * t / 3600.0f + drift_sine * sinf( t * 2.0f * M_PI_F / 10800.0f)
		- GRAVITY * rho0 * ( h_late - 0.5f * k * h_late * h_late) + c * q + noise;
      if( rls.update( p, h, q, w) && first_result_s < 0.0f)
	first_result_s = t;
      if( rls.is_available())
	{
	  float rho = rls.get_density_offset() + rls.get_density_slope() * h;
	  float error = rho / ( rho0 * ( 1.0f - k * h)) - 1.0f;
	  if( t > 600.0f && fabsf( error) > max_error_after_10_min)
	    max_error_after_10_min = fabsf( error);
	  if( t <= 600.0f && fabsf( error) > max_error_first_10_min)
	    max_error_first_10_min = fabsf( error);
	  if( t > 1800.0f)
	    {
	      sum2 += error * error;
	      ++n;
	    }
	}
    }
  rms_after_30_min = sqrtf( sum2 / (float)n);
  c_learned = rls.get_static_error_coefficient();
}

static void test_air_density_rls( void)
{
  float first, max_error, rms, c, max_error_start;
  simulate_air_density_rls( 0.0f, first, max_error, rms, c, max_error_start);
  printf( "air density RLS, linear drift: first result after %.0f s, max error until 10 min %.2f %% (rho/ISA 0.97..0.99), after 10 min %.3f %%, rms after 30 min %.3f %%, c %.4f (0.04)\n",
	  (double)first, (double)( max_error_start * 100.0f), (double)( max_error * 100.0f), (double)( rms * 100.0f), (double)c);
  check( first > 0.0f && first < 300.0f, "air density RLS: result during the tow");
  check( max_error_start < 0.02f, "air density RLS: start-up filter (ISA shape) within 2 %");
  check( max_error < 0.001f && rms < 0.0002f, "air density RLS: exact model recovered (float32)");
  check( fabsf( c - 0.04f) < 0.001f, "air density RLS: static error coefficient");
  simulate_air_density_rls( 30.0f, first, max_error, rms, c, max_error_start);
  printf( "air density RLS, curved drift: max error after 10 min %.3f %%, rms after 30 min %.3f %%, c %.4f (0.04)\n",
	  (double)( max_error * 100.0f), (double)( rms * 100.0f), (double)c);
  check( max_error < 0.01f && rms < 0.005f, "air density RLS: curved pressure drift");
}

// feed a sine (amplitude relative to full scale) plus tiny noise for 3 s
static microphone_record_t microphone_tone( float frequency, float amplitude, unsigned *records = 0)
{
  microphone_analysis_t analysis;
  uint32_t random = 12345;
  unsigned n_records = 0;
  for( unsigned i = 0; i < 3 * (unsigned)MIC_SAMPLE_RATE_HZ; ++i)
    {
      random = random * 1664525u + 1013904223u;
      float noise = ((float)(random >> 8) / 16777216.0f - 0.5f) * 2e-5f;
      float x = amplitude * sinf( 2.0f * (float)M_PI * frequency * (float)i / MIC_SAMPLE_RATE_HZ) + noise;
      if( analysis.update( (int32_t)( x * 2147483647.0f)))
	++n_records;
    }
  if( records)
    *records = n_records;
  return analysis.get_record();
}

static void test_microphone_analysis( void)
{
  unsigned records;
  microphone_record_t r = microphone_tone( 150.0f, 0.0f, &records);
  // 3 s = 0.5 s settling + 10 records of 250 ms
  check( records == 10, "microphone: record rate");
  check( r.ENL == ENL_BASELINE && r.status == 0, "microphone: baseline 010 without noise");

  {
    microphone_analysis_t analysis;
    for( unsigned i = 0; i < 8000; ++i)
      analysis.update( 0);
    check( analysis.get_ENL() == ENL_UNSERVICEABLE
	   && (analysis.get_record().status & MIC_STATUS_NO_SIGNAL), "microphone: no signal reported as 000");
  }

  r = microphone_tone( ENL_CENTER_FREQUENCY_HZ, 0.05012f); // -26 dBFS
  check( r.ENL >= 890 && r.ENL <= 910, "microphone: ENL calibration point");
  check( fabsf( r.ENL_band_dBFS + 26.0f) < 0.5f, "microphone: ENL band level");
  check( microphone_tone( ENL_CENTER_FREQUENCY_HZ, 0.5f).ENL == ENL_MAXIMUM, "microphone: ENL saturates at 999");

  // bell shaped sensitivity around the center frequency
  unsigned enl_center = microphone_tone( 150.0f, 0.03f).ENL;
  unsigned enl_50 = microphone_tone( 50.0f, 0.03f).ENL;
  unsigned enl_400 = microphone_tone( 400.0f, 0.03f).ENL;
  unsigned enl_2000 = microphone_tone( 2000.0f, 0.03f).ENL;
  check( enl_center > 2 * enl_50 && enl_center > 2 * enl_400 && enl_400 > enl_2000 && enl_2000 < 30,
	 "microphone: ENL band-pass");

  r = microphone_tone( 1000.0f, 0.5f); // -6 dBFS
  check( fabsf( r.broadband_dBFS + 6.0f) < 0.3f, "microphone: broadband level");
  check( fabsf( r.peak_dBFS + 6.0f) < 0.1f, "microphone: peak level");
  check( fabsf( r.band_dBFS[MIC_BAND_1KHZ] + 6.0f) < 0.3f, "microphone: 1 kHz band level");
  check( r.band_dBFS[MIC_BAND_1KHZ - 1] < -6.0f - 15.0f && r.band_dBFS[MIC_BAND_1KHZ + 1] < -6.0f - 15.0f,
	 "microphone: neighbour bands attenuated");
  check( r.record_count == 10, "microphone: record counter");

  // every band at its own center frequency, lowest and highest included
  bool all_bands_ok = true;
  for( unsigned i = 0; i < MIC_BANDS; ++i)
    {
      microphone_record_t b = microphone_tone( microphone_analysis_t::band_center_frequency( i), 0.1f); // -20 dBFS
      if( fabsf( b.band_dBFS[i] + 20.0f) > 0.3f)
	all_bands_ok = false;
    }
  check( all_bands_ok, "microphone: all third-octave bands calibrated");

  // the decimators must keep frequencies above an octave's band from
  // folding into it: 3 kHz would alias to 1 kHz at a 4 kHz rate
  r = microphone_tone( 3000.0f, 0.5f);
  check( r.band_dBFS[MIC_BAND_1KHZ] < -6.0f - 30.0f && r.band_dBFS[MIC_BAND_1KHZ - 3] < -6.0f - 30.0f,
	 "microphone: no aliasing into lower octaves");
}

// the organizer reads its configuration on initialization
static void setup_default_configuration( void)
{
  static uint32_t storage[256];
  memset( storage, 0xff, sizeof storage);
  permanent_data_file.set_memory_virgin( storage, storage + 256);
  check( ensure_EEPROM_parameter_integrity(), "default configuration stored");
}

// The organizer divides the 100 Hz IMU rate down to its 10 Hz part. That part
// clears GNSS_VELOCITY_ACCURACY_BAD (no GNSS data here), so setting the bit before
// every sample shows when it runs.
static void test_organizer_slow_update_rate( void)
{
  setup_default_configuration();

  static D_GNSS_coordinates_t coordinates;
  static measurement_data_t observations;
  static organizer_t organizer( coordinates, observations);
  organizer.initialize_before_measurement();

  imu_data_timed_t imu = {};
  imu.acc[2] = -GRAVITY;
  input_data_t input;
  input.type = IMU_DATA;
  input.data = &imu;

  unsigned updates = 0, samples_since_update = 0;
  bool period_ok = true;
  for( unsigned i = 0; i < 1000; ++i)
    {
      update_system_state_set( GNSS_VELOCITY_ACCURACY_BAD);
      imu.timestamp += 10;
      organizer.on_new_information( input);
      ++samples_since_update;
      if( (system_state & GNSS_VELOCITY_ACCURACY_BAD) == 0)
	{
	  ++updates;
	  if( samples_since_update != 10)
	    period_ok = false;
	  samples_since_update = 0;
	}
    }
  check( updates == 100, "organizer: 100 slow updates in 1000 IMU samples (10 Hz)");
  check( period_ok, "organizer: slow update on every 10th IMU sample");
}

// Supply voltage and sensor temperature reach the outputs only through the
// organizer: report_data() writes its copies into the observations.
static void test_organizer_supplementary_data( void)
{
  setup_default_configuration();

  static D_GNSS_coordinates_t coordinates;
  static measurement_data_t observations;
  static state_vector_t state;
  static organizer_t organizer( coordinates, observations);
  organizer.initialize_before_measurement();

  supplementary_data_t data = {};
  input_data_t input;
  input.type = SUPPLEMENTARY_DATA;
  input.data = &data;

  data.supply_voltage = 13.6f;
  data.sensor_temperature = 25.5f;
  check( organizer.on_new_information( input), "organizer: supplementary data accepted");
  organizer.report_data( state);
  check( observations.supply_voltage == 13.6f, "organizer: supply voltage reported");
  check( observations.static_sensor_temperature == 25.5f, "organizer: sensor temperature reported");

  static string_buffer_t NMEA;
  NMEA.length = 0;
  format_NMEA_string_slow( observations, coordinates, state, "test", NMEA);
  NMEA.string[NMEA.length] = 0;
  check( strstr( NMEA.string, "$PLARB,13.60*") != 0, "NMEA: supply voltage in $PLARB");
  check( strstr( NMEA.string, "$GPRMC,") != 0 && strstr( NMEA.string, "$GPGGA,") != 0, "NMEA: $GPRMC and $GPGGA by default");

  // EEPROM parameter GGA_RMC_off = 1: both sentences omitted, the rest unchanged
  NMEA.length = 0;
  format_NMEA_string_slow( observations, coordinates, state, "test", NMEA, false);
  NMEA.string[NMEA.length] = 0;
  check( strstr( NMEA.string, "$GPRMC,") == 0 && strstr( NMEA.string, "$GPGGA,") == 0, "NMEA: GGA_RMC_off omits $GPRMC and $GPGGA");
  check( strstr( NMEA.string, "$PLARB,13.60*") != 0, "NMEA: GGA_RMC_off keeps $PLARB");
  check( find_parameter_from_ID( NMEA_GGA_RMC_OFF) != 0
	 && find_parameter_from_ID( NMEA_GGA_RMC_OFF)->default_value == 0.0f, "EEPROM: GGA_RMC_off exists, default 0");

  // values must follow the input, also below 0 degrees
  data.supply_voltage = 11.2f;
  data.sensor_temperature = -10.25f;
  organizer.on_new_information( input);
  organizer.report_data( state);
  check( observations.supply_voltage == 11.2f, "organizer: supply voltage updated");
  check( observations.static_sensor_temperature == -10.25f, "organizer: sensor temperature updated");
}

//! compass calibration: a fit is accepted for a sensor with gain * rotation, rejected when the
//! solution is mirrored or strongly distorted (as from data collected with a wrong attitude)
static bool compass_calibration_accepted( const float A[3][3], float3vector *residual_check)
{
  compass_calibrator_3D_t calibrator( magnetic_calculation_data);
  const float offset[3] = { 12.0f, -30.0f, 65.0f };
  for( unsigned i = 0; i < compass_calibrator_3D_t::OBSERVATIONS; ++i)
    {
      bool right = i >= compass_calibrator_3D_t::OBSERVATIONS / 2;
      float heading = ( (float)( i % 20) + 0.5f) / 20.0f * 2.0f * (float)M_PI;
      float inclination = ( i % 2 ? 50.0f : 75.0f) * (float)M_PI / 180.0f; // banked: the body sees varying dip
      float3vector expected;
      expected[0] = 48.0f * cosf( inclination) * cosf( heading);
      expected[1] = 48.0f * cosf( inclination) * sinf( heading);
      expected[2] = 48.0f * sinf( inclination);
      float3vector raw;
      for( unsigned r = 0; r < 3; ++r)
	raw[r] = offset[r] + A[r][0] * expected[0] + A[r][1] * expected[1] + A[r][2] * expected[2];
      calibrator.learn( raw, expected, heading > (float)M_PI ? heading - 2.0f * (float)M_PI : heading, right, 0.01f, 0.0f);
      if( residual_check && i == 7)
	*residual_check = expected;
    }
  bool accepted = calibrator.calculate();
  if( accepted && residual_check)
    {
      // the calibration must map the raw data of sector 7 back to the expected field
      float3vector e = *residual_check, raw;
      for( unsigned r = 0; r < 3; ++r)
	raw[r] = offset[r] + A[r][0] * e[0] + A[r][1] * e[1] + A[r][2] * e[2];
      *residual_check = calibrator.calibrate( raw) - e;
    }
  return accepted;
}

static void test_compass_calibration_plausibility( void)
{
  // sensor: 1/1.05 microtesla per unit, rotated by 30 deg about down, 10 deg about front
  const float c30 = cosf( 0.5236f), s30 = sinf( 0.5236f), c10 = cosf( 0.1745f), s10 = sinf( 0.1745f);
  const float g = 1.05f;
  const float good[3][3] = { { g * c30, -g * s30 * c10, g * s30 * s10 }, { g * s30, g * c30 * c10, -g * c30 * s10 }, { 0.0f, g * s10, g * c10 } };
  float3vector residual;
  check( compass_calibration_accepted( good, &residual), "compass calibration: gain * rotation accepted");
  check( residual.abs() < 0.01f, "compass calibration: accepted solution reproduces the field");

  float mirrored[3][3], distorted[3][3];
  for( unsigned r = 0; r < 3; ++r)
    for( unsigned k = 0; k < 3; ++k)
      {
	mirrored[r][k] = ( r == 2 ? -1.0f : 1.0f) * good[r][k];
	distorted[r][k] = ( r == 0 ? 6.0f : 1.0f) * good[r][k];
      }
  last_logger_event = NO_EVENT;
  check( compass_calibration_accepted( good, 0) && last_logger_event == NO_EVENT, "compass calibration: no debug event when accepted");

  check( ! compass_calibration_accepted( mirrored, 0), "compass calibration: mirrored solution rejected");
  check( ( last_logger_event & 0xffff) == ( DEBUGGER_DATA | MAG_CALIBRATION_IMPLAUSIBLE << 8)
	 && (int16_t)( last_logger_event >> 16) < -900, "compass calibration: mirrored -> debug event, isotropy < 0");

  last_logger_event = NO_EVENT;
  check( ! compass_calibration_accepted( distorted, 0), "compass calibration: distorted solution (6 : 1 : 1) rejected");
  int16_t logged_isotropy = (int16_t)( last_logger_event >> 16);
  check( ( last_logger_event & 0xffff) == ( DEBUGGER_DATA | MAG_CALIBRATION_IMPLAUSIBLE << 8)
	 && logged_isotropy > 0 && logged_isotropy < 250, "compass calibration: distorted -> debug event, 0 < isotropy < 0.25");
}

//! D-GNSS heading -> yaw for any antenna geometry: the yaw recovered from the azimuth of the
//! rotated baseline must equal the true yaw, also for a secondary antenna behind the primary
static void test_D_GNSS_baseline( void)
{
  const float geometry[][3] = { // baselength, slave down, slave right / m
      { 1.34f, 0.12f, -0.047f}, { -4.7f, -1.3f, 0.0f}, { 4.7f, 1.3f, 0.0f}, { 2.0f, 0.0f, 1.9f}};
  unsigned seed = 12345;
  auto random = [&seed]( float range) // -range .. range
    {
      seed = seed * 1103515245u + 12345u;
      return range * ( (float)( ( seed >> 8) & 0xffff) / 32768.0f - 1.0f);
    };
  for( const auto &g : geometry)
    {
      D_GNSS_baseline_t baseline;
      baseline.configure( g[0], g[1], g[2]);
      float max_error = 0.0f;
      for( unsigned k = 0; k < 2000; ++k)
	{
	  float roll = random( 1.2f), pitch = random( 0.6f), yaw = random( 3.1f);
	  quaternion<float> q;
	  q.from_euler( roll, pitch, yaw);
	  float3matrix body2nav;
	  q.get_rotation_matrix( body2nav);
	  float3vector b_nav = body2nav * baseline.get_body();
	  if( SQR( b_nav[0]) + SQR( b_nav[1]) < 0.02f)
	    continue; // close to vertical
	  float heading = ATAN2( b_nav[1], b_nav[0]);
	  float error = baseline.yaw_from_heading( heading, roll, pitch) - yaw;
	  if( error > M_PI_F)
	    error -= 2.0f * M_PI_F;
	  if( error < -M_PI_F)
	    error += 2.0f * M_PI_F;
	  if( fabsf( error) > max_error)
	    max_error = fabsf( error);
	}
      char what[100];
      snprintf( what, sizeof( what), "D-GNSS baseline %+.2f %+.2f %+.2f: yaw from heading exact (max %.5f deg)",
		(double)g[0], (double)g[1], (double)g[2], (double)( max_error * 180.0f / M_PI_F));
      check( max_error < 0.01f * M_PI_F / 180.0f, what);
    }
  D_GNSS_baseline_t behind;
  behind.configure( -4.7f, -1.3f, 0.0f);
  check( behind.get_body()[0] < -0.9f && behind.get_body()[2] < -0.2f, "D-GNSS baseline: negative baselength = secondary antenna behind");
  D_GNSS_baseline_t unset;
  unset.configure( 0.0f, 0.0f, 0.0f);
  check( unset.get_body()[0] == 1.0f, "D-GNSS baseline: not configured = straight ahead");
}

// ---- age of the GNSS epochs from the IMU time stamps (GNSS_delay.h) -------

static D_GNSS_coordinates_t epoch_at( int32_t time_of_day_ms)
{
  D_GNSS_coordinates_t c = {};
  c.hour = time_of_day_ms / 3600000;
  c.minute = time_of_day_ms / 60000 % 60;
  c.second = time_of_day_ms / 1000 % 60;
  c.nano = time_of_day_ms % 1000 * 1000000;
  c.sat_fix_type = SAT_FIX;
  return c;
}

static void test_GNSS_delay_deviation( void)
{
  const int32_t day = 86400000, noon = 43200000;
  D_GNSS_coordinates_t c = epoch_at( noon);
  check( GNSS_delay_deviation_ms( 2 * day + noon + 13, c) == 0, "GNSS delay: mean age");
  check( GNSS_delay_deviation_ms( 2 * day + noon + 20, c) == 7, "GNSS delay: late epoch");
  check( GNSS_delay_deviation_ms( 2 * day + noon + 4, c) == -9, "GNSS delay: early epoch");
  check( GNSS_delay_deviation_ms( 3 * day + 10, epoch_at( day - 5)) == 2, "GNSS delay: across midnight");
  check( GNSS_delay_deviation_ms( 10, epoch_at( day - 5)) == 2, "GNSS delay: across the end of the week");
  c.nano = -4000000; // u-blox: nano may be negative
  check( GNSS_delay_deviation_ms( noon + 13, c) == 4, "GNSS delay: negative nano");
  c = epoch_at( noon);
  check( GNSS_delay_deviation_ms( 0, c) == 0, "GNSS delay: clock not yet set");
  check( GNSS_delay_deviation_ms( noon + 500, c) == 0, "GNSS delay: clock far off");
  check( GNSS_delay_deviation_ms( noon - 10, c) == 0 && GNSS_delay_deviation_ms( noon, c) == 0,
	 "GNSS delay: made-up time stamps of old logs");
}

//! 10 Hz epochs, arriving +-6 ms scattered, taken at the next 100 Hz IMU sample and used one
//! sample later, as in the firmware. The epochs drift slowly against the IMU samples.
//! Midnight falls into the run.
struct GNSS_arrival_simulation
{
  enum { DELAY = 70, RECEIVER_LATENCY = DELAY - 15}; // 15 ms = 5 ms mean wait + 10 ms to the next update
  float epoch, reception;	// ms
  unsigned seed;
  int deviation;		//!< of the epoch returned by take(), ms

  GNSS_arrival_simulation( void) : epoch( 0.0f), reception( RECEIVER_LATENCY), seed( 4711), deviation( 0) {}

  //! @return true if an epoch has arrived since the last IMU sample, epoch_time = its time / ms
  bool take( unsigned IMU_time, float & epoch_time)
  {
    if( reception > (float)IMU_time)
      return false;
    epoch_time = epoch;
    const int32_t start = 86400000 - 40000; // time of day at the start
    // the clock is set 8 ms ahead of the epoch at the mean reception: it lags by the rest of the latency
    deviation = GNSS_delay_deviation_ms( 3 * 86400000 + start + (int32_t)IMU_time - ( RECEIVER_LATENCY - 8),
					 epoch_at( ( start + (int32_t)( epoch + 0.5f)) % 86400000));
    epoch += 100.01f;
    seed = seed * 1103515245u + 12345u;
    reception = epoch + RECEIVER_LATENCY + 12.0f * (float)( ( seed >> 8) & 0xffff) / 65536.0f - 6.0f;
    return true;
  }
};

//! acceleration up to 5 m/s^2, period 10 s
static const float SWING_OMEGA = 0.628318f, SWING_VELOCITY = 5.0f / 0.628318f;
static float swing_velocity( float ms) { return SWING_VELOCITY * sinf( SWING_OMEGA * 0.001f * ms); }
static float swing_position( float ms) { return - SWING_VELOCITY / SWING_OMEGA * cosf( SWING_OMEGA * 0.001f * ms); }

//! @return rms velocity error, m/s
static float vertical_velocity_error( bool use_timestamps)
{
  KalmanVario_UDU_t filter;
  filter.set_GNSS_delay_ms( GNSS_arrival_simulation::DELAY);
  GNSS_arrival_simulation GNSS;
  float sum = 0.0f, epoch = 0.0f;
  unsigned count = 0;
  bool GNSS_new = false;
  for( unsigned t = 10; t <= 120000; t += 10)
    {
      float a = ( swing_velocity( t) - swing_velocity( t - 10)) * 100.0f;
      filter.update( a - GRAVITY, GNSS_new, true, swing_position( epoch), swing_velocity( epoch), 0.1f,
		     use_timestamps ? GNSS.deviation : 0);
      if( t > 30000)
	{
	  sum += SQR( filter.get_x( KalmanVario_UDU_t::VELOCITY_DOWN) - swing_velocity( t));
	  ++count;
	}
      GNSS_new = GNSS.take( t, epoch);
    }
  return sqrtf( sum / count);
}

#if INS_VEL_2ND_AHRS
//! level, accelerating to the north and back @return rms velocity error, m/s
static float horizontal_velocity_error( bool use_timestamps)
{
  static AHRS_ins_vel_t ahrs; // too large for the stack of the target
  ahrs.tune();
  ahrs.restart( 0.0f, 0.0f, 0.0f, float3vector(), 0.5f, 0.05f);
  GNSS_arrival_simulation GNSS;
  float3vector zero, acc, velocity;
  acc[DOWN] = - GRAVITY;
  GNSS_noise_t noise = {};
  float sum = 0.0f, epoch = 0.0f;
  unsigned count = 0;
  bool GNSS_new = false;
  for( unsigned t = 10; t <= 120000; t += 10)
    {
      acc[FRONT] = ( swing_velocity( t) - swing_velocity( t - 10)) * 100.0f;
      velocity[NORTH] = swing_velocity( epoch);
      ahrs.update( zero, acc, zero, zero, false, velocity, 0.1f, noise, GNSS_new, 0.0f, false, false,
		   use_timestamps ? GNSS.deviation : 0);
      if( t > 30000)
	{
	  sum += SQR( ahrs.get_velocity()[NORTH] - swing_velocity( t));
	  ++count;
	}
      GNSS_new = GNSS.take( t, epoch);
    }
  return sqrtf( sum / count);
}
#endif

static void test_GNSS_delay_from_timestamps( void)
{
  setup_default_configuration();

  float fixed = vertical_velocity_error( false), measured = vertical_velocity_error( true);
  printf( "GNSS delay, vertical channel: velocity error rms %.4f m/s fixed delay, %.4f m/s from time stamps\n",
	  (double)fixed, (double)measured);
  check( measured < 0.5f * fixed, "GNSS delay: vertical velocity error at least halved");
#if INS_VEL_2ND_AHRS
  fixed = horizontal_velocity_error( false), measured = horizontal_velocity_error( true);
  printf( "GNSS delay, ins_vel: velocity error rms %.4f m/s fixed delay, %.4f m/s from time stamps\n",
	  (double)fixed, (double)measured);
  check( measured < 0.5f * fixed, "GNSS delay: ins_vel velocity error at least halved");
#endif
}

int main( void)
{
  test_eeprom_file_system();
  test_eeprom_malformed_nodes();
  test_crc32();
  test_log_record_headers();
  test_quaternion();
  test_least_square_fit();
  test_ascii_formatting();
  test_vertical_channel();
  test_microphone_analysis();
  test_organizer_slow_update_rate();
  test_organizer_supplementary_data();
  test_static_pressure_error();
  test_air_density_rls();
  test_D_GNSS_baseline();
  if( GNSS_DELAY_FROM_TIMESTAMP)
    {
      test_GNSS_delay_deviation();
      test_GNSS_delay_from_timestamps();
    }
  test_compass_calibration_plausibility();

  printf( "%u checks, %u failed\n", checks, failures);
  return failures == 0 ? 0 : 1;
}
