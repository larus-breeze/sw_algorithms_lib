/***********************************************************************//**
 * @file		KalmanVario_UDU.cpp
 * @brief		GNSS vertical channel with time-varying Kalman gain (INSLIB UDU)
 * @license 		This project is released under the GNU Public License GPL-3.0
 **************************************************************************/

#include "KalmanVario_UDU.h"
#include "embedded_math.h"
#include "NAV_tuning_parameters.h" // GRAVITY
#include "kalman_udu.h"
#include "linalg.h"
#include <string.h>
#include <fenv.h>

// the analyzer traps floating-point exceptions, the firmware (newlib) has no FE_* flags
#if defined( FE_UNDERFLOW) && defined( FE_INEXACT)
#define MASK_FE_UNDERFLOW 1
#else
#define MASK_FE_UNDERFLOW 0
#endif

namespace
{
  constexpr float SAMPLE_TIME = 0.01f;		//!< 100 Hz
  constexpr float INITIAL_ALTITUDE_STDDEV = 5.0f;
  constexpr float INITIAL_VELOCITY_STDDEV = 1.0f;
  constexpr float INITIAL_CORRECTION_STDDEV = 0.5f;
  constexpr unsigned MAX_SAMPLES_WITHOUT_FIX = 1000; //!< 10 s dead reckoning, then restart at the next fix
  //! that many consecutive GNSS altitudes on the innovation gate with the same sign:
  //! the state is wrong, not the measurement (e.g. initialized at a bad first fix) -> realign the altitude
  constexpr unsigned ALTITUDE_REALIGN_EPOCHS = 20; //!< 2 s @ 10 Hz GNSS
}

const KalmanVario_UDU_t::config_t KalmanVario_UDU_t::default_config =
  {
    0.1f,	// acc_noise
    0.01f,	// acc_correction_drift
    0.01f,	// altitude_process_noise
    2.0f,	// altitude_stddev
    1.0f,	// velocity_stddev_factor
    0.03f,	// velocity_stddev_min
    9.0f	// chi2_threshold (3 sigma)
  };

KalmanVario_UDU_t::KalmanVario_UDU_t( const config_t &configuration)
  : config( configuration),
    x{ 0.0f },
    U{ 0.0f },
    d{ 0.0f },
    history{ { 0.0f } },
    head( 0),
    GNSS_delay_ms( 80),
    samples_without_fix( 0),
    altitude_outlier_count( 0),
    altitude_outlier_sign( 0),
    initialized( false),
    net_acceleration_down( 0.0f)
{
}

void KalmanVario_UDU_t::set_GNSS_delay_ms( unsigned delay_ms)
{
  GNSS_delay_ms = delay_ms;
}

void KalmanVario_UDU_t::initialize( float negative_altitude, float velocity_down)
{
  x[NEGATIVE_ALTITUDE] = negative_altitude;
  x[VELOCITY_DOWN] = velocity_down;
  x[ACCELERATION_CORRECTION] = 0.0f;

  mateye( U, N);
  d[NEGATIVE_ALTITUDE] = SQR( INITIAL_ALTITUDE_STDDEV);
  d[VELOCITY_DOWN] = SQR( INITIAL_VELOCITY_STDDEV);
  d[ACCELERATION_CORRECTION] = SQR( INITIAL_CORRECTION_STDDEV);

  for( unsigned i = 0; i < HISTORY; ++i)
    {
      history[i][0] = negative_altitude;
      history[i][1] = velocity_down;
    }
  altitude_outlier_count = 0;
  initialized = true;
}

//! shift the altitude (present and history) by 'offset', restart its variance, keep velocity and correction
void KalmanVario_UDU_t::realign_altitude( float offset)
{
  x[NEGATIVE_ALTITUDE] += offset;
  for( unsigned i = 0; i < HISTORY; ++i)
    history[i][0] += offset;
  // P = U diag(d) U': decouple the altitude from the other states and restart its variance
  for( unsigned k = NEGATIVE_ALTITUDE + 1; k < N; ++k)
    MAT_ELEM( U, NEGATIVE_ALTITUDE, k, N, N) = 0.0f;
  d[NEGATIVE_ALTITUDE] = SQR( INITIAL_ALTITUDE_STDDEV);
  altitude_outlier_count = 0;
}

//! x_k = Phi * x_k-1 + B * a, as INSLIB baro_alt_predict, NED instead of up
void KalmanVario_UDU_t::predict( float net_acceleration)
{
  const float dt = SAMPLE_TIME;
  const float dt2h = 0.5f * dt * dt;

  x[NEGATIVE_ALTITUDE] += dt * x[VELOCITY_DOWN] + dt2h * net_acceleration;
  x[VELOCITY_DOWN] += dt * net_acceleration;

  float Phi[N * N];
  float G[N * N];
  float Q[N];
  mateye( Phi, N);
  MAT_ELEM( Phi, 0, 1, N, N) = dt;
  MAT_ELEM( Phi, 0, 2, N, N) = dt2h;
  MAT_ELEM( Phi, 1, 2, N, N) = dt;
  mateye( G, N);
  Q[NEGATIVE_ALTITUDE] = SQR( config.altitude_process_noise) * dt;
  Q[VELOCITY_DOWN] = SQR( config.acc_noise) * dt;
  Q[ACCELERATION_CORRECTION] = SQR( config.acc_correction_drift) * dt;

  kalman_udu_predict( NULL, U, d, Phi, G, Q, N, N); // state propagated above
}

//! scalar fusion of a residual observing state 'index', chi2-downweighted
//! @return true if the residual was on the innovation gate (outlier)
bool KalmanVario_UDU_t::fuse( unsigned index, float residual, float variance)
{
  // H P H' with H = unit vector: row 'index' of U, weighted by d
  float HPHt = d[index];
  for( unsigned k = index + 1; k < N; ++k)
    HPHt += SQR( MAT_ELEM( U, index, k, N, N)) * d[k];

  bool gated = false;
  if( config.chi2_threshold > 0.0f)
    {
      float limit = config.chi2_threshold * (HPHt + variance);
      if( SQR( residual) > limit) // outlier: inflate the variance to put it onto the gate
	{
	  variance = SQR( residual) / config.chi2_threshold - HPHt;
	  gated = true;
	}
    }

  float H[N] = { 0.0f };
  H[index] = 1.0f;
  kalman_udu_scalar( x, U, d, residual, variance, H, N);
  return gated;
}

void KalmanVario_UDU_t::update( float acceleration_down, bool GNSS_new, bool GNSS_fix,
				float GNSS_negative_altitude, float GNSS_velocity_down, float speed_accuracy,
				int delay_deviation_ms)
{
  if( GNSS_fix)
    samples_without_fix = 0;
  else if( samples_without_fix < MAX_SAMPLES_WITHOUT_FIX)
    ++samples_without_fix;
  else
    initialized = false; // too long without GNSS: restart at the next fix

  if( not initialized)
    {
      net_acceleration_down = acceleration_down + GRAVITY;
      if( GNSS_new and GNSS_fix)
	initialize( GNSS_negative_altitude, GNSS_velocity_down);
      return;
    }

  // tiny covariance terms underflow harmlessly in the UDU math,
  // but the analyzer traps FE_UNDERFLOW: mask only that one here (as AHRS_ins_vel)
#if MASK_FE_UNDERFLOW
  fenv_t fp_environment;
  feholdexcept( &fp_environment);
#endif

  net_acceleration_down = acceleration_down + GRAVITY + x[ACCELERATION_CORRECTION];
  predict( net_acceleration_down);

  head = (head + 1) % HISTORY;
  history[head][0] = x[NEGATIVE_ALTITUDE];
  history[head][1] = x[VELOCITY_DOWN];

  if( GNSS_new and GNSS_fix)
    {
      // residuals against the state at the time of validity of the measurement
      // interpolated between the 100 Hz samples
      int delay_ms = (int)GNSS_delay_ms + delay_deviation_ms;
      if( delay_ms < 10)
	delay_ms = 10;
      if( delay_ms > (HISTORY - 1) * 10)
	delay_ms = (HISTORY - 1) * 10;
      const unsigned later = (head + HISTORY - delay_ms / 10) % HISTORY;
      float altitude_then = history[later][0];
      float velocity_then = history[later][1];
      if( delay_ms % 10 != 0)
	{
	  const unsigned earlier = (later + HISTORY - 1) % HISTORY;
	  const float weight = 0.1f * (float)( delay_ms % 10);
	  altitude_then += weight * ( history[earlier][0] - altitude_then);
	  velocity_then += weight * ( history[earlier][1] - velocity_then);
	}
      float velocity_stddev = config.velocity_stddev_factor * speed_accuracy;
      if( not ( velocity_stddev > config.velocity_stddev_min)) // also catches NaN
	velocity_stddev = config.velocity_stddev_min;

      // the error is assumed constant over the delay: a correction of the present state
      // by the first fusion also applies to the past state of the second one
      const float altitude_before = x[NEGATIVE_ALTITUDE];
      fuse( VELOCITY_DOWN, GNSS_velocity_down - velocity_then, SQR( velocity_stddev));
      const float altitude_residual =
	  GNSS_negative_altitude - altitude_then - (x[NEGATIVE_ALTITUDE] - altitude_before);
      const float altitude_before_fusion = x[NEGATIVE_ALTITUDE];
      if( fuse( NEGATIVE_ALTITUDE, altitude_residual, SQR( config.altitude_stddev)))
	{
	  // persistent outliers of one sign: the state is wrong, realign the altitude to GNSS
	  int sign = altitude_residual > 0.0f ? 1 : -1;
	  if( sign != altitude_outlier_sign)
	    altitude_outlier_count = 0;
	  altitude_outlier_sign = sign;
	  if( ++altitude_outlier_count >= ALTITUDE_REALIGN_EPOCHS)
	    realign_altitude( altitude_residual - ( x[NEGATIVE_ALTITUDE] - altitude_before_fusion));
	}
      else
	altitude_outlier_count = 0;
    }

#if MASK_FE_UNDERFLOW
  feclearexcept( FE_UNDERFLOW | FE_INEXACT);
  feupdateenv( &fp_environment);
#endif
}

float KalmanVario_UDU_t::get_velocity_stddev( void) const
{
  // P = U diag(d) U': P[1][1] = d[1] + U[1][2]^2 d[2]
  return SQRT( d[VELOCITY_DOWN] + SQR( MAT_ELEM( U, 1, 2, N, N)) * d[ACCELERATION_CORRECTION]);
}
