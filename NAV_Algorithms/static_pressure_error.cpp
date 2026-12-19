/***********************************************************************//**
 * @file		static_pressure_error.cpp
 * @brief		in-flight learning of the static pressure error and lag
 * @license 		This project is released under the GNU Public License GPL-3.0
 **************************************************************************/

#include "static_pressure_error.h"
#include "embedded_math.h"

namespace
{
  constexpr float GRAVITY_ACC = 9.81f;
  constexpr float MIN_ALTITUDE_SPAN = 50.0f;		//!< m per block
  constexpr float MIN_PITOT_VARIANCE = 60.0f * 60.0f;	//!< Pa^2 per block
  constexpr float MAX_ALTITUDE_PITOT_CORRELATION = 0.8f; //!< else energy exchange dominates
  constexpr float MIN_DETERMINANT = 0.01f;		//!< of the regressor correlation matrix
  constexpr float MIN_DENSITY = 0.3f;			//!< kg/m^3, plausibility of b = - rho g
  constexpr float MAX_DENSITY = 1.5f;
  constexpr float MAX_COEFFICIENT = 0.25f;		//!< plausibility of c
  constexpr float MIN_LAG = -0.5f;			//!< s, plausibility of a block result
  constexpr float MAX_LAG = 1.0f;
  constexpr float ACTIVATION_FACTOR = 0.1f / 60.0f;	//!< 60 s time constant @ 10 Hz
}

static_pressure_error_t::static_pressure_error_t( void)
  : sum_p( 0.0f), sum_q( 0.0f), sum_h( 0.0f), sum_w( 0.0f),
    decimation_count( 0),
    reference{ 0.0f },
    mean{ 0.0f },
    comoment{ { 0.0f } },
    h_min( 0.0f), h_max( 0.0f),
    samples( 0),
    block_coefficient{ 0.0f },
    block_lag{ 0.0f },
    blocks( 0),
    stored_coefficient( 0.0f), stored_lag( 0.0f),
    stored_valid( false),
    target_coefficient( 0.0f), target_lag( 0.0f),
    active_coefficient( 0.0f), active_lag( 0.0f)
{
}

void static_pressure_error_t::set_stored( float coefficient, float lag, bool valid)
{
  // reject implausible or NaN values
  valid = valid
      && ( coefficient > -MAX_COEFFICIENT) && ( coefficient < MAX_COEFFICIENT)
      && ( lag > MIN_LAG) && ( lag < MAX_LAG);
  stored_valid = valid;
  stored_coefficient = valid ? coefficient : 0.0f;
  stored_lag = valid ? lag : 0.0f;
  update_targets();
  // known from the start: no slow activation
  active_coefficient = target_coefficient;
  active_lag = target_lag;
}

void static_pressure_error_t::restart_block( void)
{
  samples = 0;
}

void static_pressure_error_t::add_sample( float p, float q, float h, float w)
{
  float x[VARIABLES] = { h, q, w, p };
  if( samples == 0)
    {
      for( unsigned i = 0; i < VARIABLES; ++i)
	{
	  reference[i] = x[i];
	  mean[i] = 0.0f;
	  for( unsigned k = 0; k < VARIABLES; ++k)
	    comoment[i][k] = 0.0f;
	}
      h_min = h_max = h;
    }
  if( h < h_min)
    h_min = h;
  if( h > h_max)
    h_max = h;

  ++samples;
  const float factor = 1.0f / (float)samples;
  float delta[VARIABLES];
  for( unsigned i = 0; i < VARIABLES; ++i)
    {
      x[i] -= reference[i];
      delta[i] = x[i] - mean[i];
      mean[i] += delta[i] * factor;
    }
  for( unsigned i = 0; i < VARIABLES; ++i)
    for( unsigned k = i; k < VARIABLES; ++k)
      comoment[i][k] += delta[i] * ( x[k] - mean[k]);

  if( samples >= BLOCK_SAMPLES)
    {
      finish_block();
      restart_block();
    }
}

//! regression p = a + b h + c q + d w over the block, store c and the lag if plausible
void static_pressure_error_t::finish_block( void)
{
  if( h_max - h_min < MIN_ALTITUDE_SPAN)
    return;
  const float n = (float)samples;
  if( comoment[Q][Q] < MIN_PITOT_VARIANCE * n || comoment[W][W] <= 0.0f || comoment[H][H] <= 0.0f)
    return;

  // regressors scaled to unit variance: correlation matrix R, right side r
  const float s[3] = { SQRT( comoment[H][H]), SQRT( comoment[Q][Q]), SQRT( comoment[W][W]) };
  const float r_hq = comoment[H][Q] / ( s[0] * s[1]);
  const float r_hw = comoment[H][W] / ( s[0] * s[2]);
  const float r_qw = comoment[Q][W] / ( s[1] * s[2]);
  if( r_hq > MAX_ALTITUDE_PITOT_CORRELATION || r_hq < - MAX_ALTITUDE_PITOT_CORRELATION)
    return;
  const float r[3] = { comoment[H][P] / s[0], comoment[Q][P] / s[1], comoment[W][P] / s[2] };

  // Cramer's rule, R = [ 1 r_hq r_hw; r_hq 1 r_qw; r_hw r_qw 1 ]
  const float det = 1.0f + 2.0f * r_hq * r_hw * r_qw - r_hq * r_hq - r_hw * r_hw - r_qw * r_qw;
  if( det < MIN_DETERMINANT)
    return;
  const float beta_h = ( r[0] * ( 1.0f - r_qw * r_qw)
		       - r_hq * ( r[1] - r_qw * r[2])
		       + r_hw * ( r[1] * r_qw - r[2])) / det;
  const float beta_q = ( ( r[1] - r_qw * r[2])
		       - r[0] * ( r_hq - r_qw * r_hw)
		       + r_hw * ( r_hq * r[2] - r_hw * r[1])) / det;
  const float beta_w = ( ( r[2] - r_qw * r[1])
		       - r_hq * ( r_hq * r[2] - r_hw * r[1])
		       + r[0] * ( r_hq * r_qw - r_hw)) / det;

  const float b = beta_h / s[0];
  const float c = beta_q / s[1];
  const float d = beta_w / s[2];

  const float density = - b / GRAVITY_ACC;
  if( ! ( density > MIN_DENSITY && density < MAX_DENSITY)) // also catches NaN
    return;
  const float lag = - d / b;
  if( ! ( c > - MAX_COEFFICIENT && c < MAX_COEFFICIENT && lag > MIN_LAG && lag < MAX_LAG))
    return;

  if( blocks < MAX_BLOCKS)
    {
      block_coefficient[blocks] = c;
      block_lag[blocks] = lag;
      ++blocks;
    }
  else // keep the latest results
    {
      for( unsigned i = 1; i < MAX_BLOCKS; ++i)
	{
	  block_coefficient[i - 1] = block_coefficient[i];
	  block_lag[i - 1] = block_lag[i];
	}
      block_coefficient[MAX_BLOCKS - 1] = c;
      block_lag[MAX_BLOCKS - 1] = lag;
    }
  update_targets();
}

float static_pressure_error_t::median( const float *data, unsigned n)
{
  float sorted[MAX_BLOCKS];
  for( unsigned i = 0; i < n; ++i) // insertion sort
    {
      float value = data[i];
      unsigned k = i;
      while( k > 0 && sorted[k - 1] > value)
	{
	  sorted[k] = sorted[k - 1];
	  --k;
	}
      sorted[k] = value;
    }
  return ( n & 1) ? sorted[n / 2] : 0.5f * ( sorted[n / 2 - 1] + sorted[n / 2]);
}

bool static_pressure_error_t::get_flight_result( float &coefficient, float &lag) const
{
  if( blocks < MIN_BLOCKS)
    return false;
  coefficient = median( block_coefficient, blocks);
  lag = median( block_lag, blocks);
  return true;
}

void static_pressure_error_t::update_targets( void)
{
  float coefficient, lag;
  if( ! get_flight_result( coefficient, lag))
    {
      coefficient = stored_coefficient; // zero if nothing stored
      lag = stored_lag;
    }
  target_coefficient = coefficient;
  // a negative lag cannot be compensated: physically it is zero within the scatter
  target_lag = lag < 0.0f ? 0.0f : ( lag > MAX_APPLIED_LAG ? MAX_APPLIED_LAG : lag);
}

void static_pressure_error_t::update( float static_pressure, float pitot_pressure,
				      float altitude, float climb_rate, bool usable)
{
  if( ! usable)
    {
      decimation_count = 0;
      sum_p = sum_q = sum_h = sum_w = 0.0f;
      restart_block();
      return;
    }

  sum_p += static_pressure;
  sum_q += pitot_pressure;
  sum_h += altitude;
  sum_w += climb_rate;
  if( ++decimation_count < DECIMATION)
    return;

  // 10 Hz from here on
  const float factor = 1.0f / (float)DECIMATION;
  add_sample( sum_p * factor, sum_q * factor, sum_h * factor, sum_w * factor);
  decimation_count = 0;
  sum_p = sum_q = sum_h = sum_w = 0.0f;

  active_coefficient += ( target_coefficient - active_coefficient) * ACTIVATION_FACTOR;
  active_lag += ( target_lag - active_lag) * ACTIVATION_FACTOR;
}

bool static_pressure_error_t::merge_after_landing( float &coefficient, float &lag)
{
  float flight_coefficient, flight_lag;
  bool have_result = get_flight_result( flight_coefficient, flight_lag);
  blocks = 0;
  restart_block();
  if( ! have_result)
    {
      update_targets();
      return false;
    }

  if( stored_valid) // the installation is constant: average over the flights
    {
      stored_coefficient = 0.5f * ( stored_coefficient + flight_coefficient);
      stored_lag = 0.5f * ( stored_lag + flight_lag);
    }
  else
    {
      stored_coefficient = flight_coefficient;
      stored_lag = flight_lag;
      stored_valid = true;
    }
  update_targets();
  coefficient = stored_coefficient;
  lag = stored_lag;
  return true;
}
