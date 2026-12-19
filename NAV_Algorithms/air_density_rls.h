/***********************************************************************//**
 * @file		air_density_rls.h
 * @brief		air density from an online fit of the static pressure over the flight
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

 * The static pressure is fitted at 1 Hz by recursive least squares with exponential forgetting:
 *
 *   p - P0 = a0 + a1 t + b1 x + b2 x^2 + c q + d w
 *
 *   t: hours (rebased every 15 min), x = altitude - H0 / km (GNSS + INS fused altitude),
 *   q: dynamic (pitot) pressure / kPa (static pressure error over airspeed),
 *   w: climb rate / m/s (pneumatic lag of the static pressure).
 *   a0 + a1 t follows the pressure tendency and the horizontal pressure gradient along the track.
 *
 * The air density is - dp/dh / g = - ( b1 + 2 b2 x) / 1000 / g, linear in altitude.
 * No airspeed gate is needed, all airborne samples are used.
 * During the first minutes a second, simpler filter bridges the time until the main filter is confident:
 *
 *   p - P0 = a0 + k ( P_ISA(h) - P_ISA(H0)) + c q + d w,   rho = k rho_ISA(h)
 *
 * (standard atmosphere pressure profile scaled by a density correction factor k, no drift term).
 * Its single shape parameter is robust over the short altitude range of the first climb.
 * In a monotonic climb (tow, wave) drift and altitude cannot be separated:
 * the main filter is used only after the altitude has changed its direction once (100 m hysteresis).
 *
 * Float32, U-D factorized covariance (Bierman update), as KalmanVario_UDU.
 * Validation against whole-flight reference fits, 61 flights (Python replay): rms density error 0.52 %
 * (altitude windows: 0.73 %), bias 0.15 % (0.26 %), first 30 min 0.83 % (1.34 %).
 **************************************************************************/

#ifndef AIR_DENSITY_RLS_H_
#define AIR_DENSITY_RLS_H_

#include "embedded_math.h"
#include "NAV_tuning_parameters.h"

#define AIR_DENSITY_RLS_TIME_CONSTANT	1800.0f	//!< forgetting time constant / s
#define AIR_DENSITY_RLS_RECIP_LAMBDA	1.000555710f //!< exp( 1 s / time constant): forgetting per 1 Hz step
#define AIR_DENSITY_RLS_MIN_RANGE	100.0f	//!< altitude range / m before a result is published
#define AIR_DENSITY_RLS_MAX_SIGMA	0.005f	//!< maximum relative standard deviation of the density
#define AIR_DENSITY_RLS_DECIMATION	10	//!< 10 Hz -> 1 Hz
#define AIR_DENSITY_RLS_REBASE_TIME	0.25f	//!< hours between time reference updates
#define AIR_DENSITY_RLS_REVERSAL	100.0f	//!< altitude change / m against the first direction to release the main filter

class air_density_rls_t
{
public:
  enum { OFFSET, DRIFT, SLOPE, CURVATURE, DYNAMIC_PRESSURE, CLIMB_RATE, N};

  air_density_rls_t( void)
  {
    reset();
  }

  void reset( void)
  {
    started = false;
    main_confident = false;
    direction = 0;
    altitude_reversed = false;
    extreme_altitude = ZERO;
    result_available = false;
    decimation_counter = 0;
    sum_pressure = sum_altitude = sum_dynamic_pressure = sum_climb_rate = ZERO;
    time_h = ZERO;
    min_altitude = max_altitude = ZERO;
    H0 = P0 = ZERO;
    result_offset = result_slope = ZERO;
    main_filter.initialize( ZERO, false);
    bridge_filter.initialize( ZERO, true);
  }

  /*! call at 10 Hz when airborne with a valid GNSS + INS altitude
   *  @return true if a new density model has been published (at most once per second)
   */
  bool update( float pressure, float altitude, float dynamic_pressure, float climb_rate)
  {
    sum_pressure += pressure;
    sum_altitude += altitude;
    sum_dynamic_pressure += dynamic_pressure;
    sum_climb_rate += climb_rate;
    if( ++decimation_counter < AIR_DENSITY_RLS_DECIMATION)
      return false;

    const float scale = ONE / (float)AIR_DENSITY_RLS_DECIMATION;
    float p = sum_pressure * scale;
    float h = sum_altitude * scale;
    float q = sum_dynamic_pressure * scale;
    float w = sum_climb_rate * scale;
    decimation_counter = 0;
    sum_pressure = sum_altitude = sum_dynamic_pressure = sum_climb_rate = ZERO;

    if( not started)
      {
	H0 = h;
	P0 = p;
	min_altitude = max_altitude = h;
	extreme_altitude = h;
	main_filter.initialize( h, false);
	bridge_filter.initialize( h, true);
	started = true;
      }

    time_h += ONE / 3600.0f;
    if( time_h > AIR_DENSITY_RLS_REBASE_TIME)
      {
	main_filter.rebase_time( time_h);
	bridge_filter.rebase_time( time_h);
	time_h = ZERO;
      }

    if( not altitude_reversed)
      detect_altitude_reversal( h);

    if( h < min_altitude)
      min_altitude = h;
    if( h > max_altitude)
      max_altitude = h;

    float x = ( h - H0) * 0.001f;
    float y = p - P0;
    float phi[N] = { ONE, time_h, x, x * x, q * 0.001f, w};
    main_filter.update( phi, y);
    if( not main_confident)
      {
	float phi_isa[N] = { ONE, ZERO, ( std_pressure_shape( h) - std_pressure_shape( H0)) * 0.001f, ZERO, q * 0.001f, w};
	bridge_filter.update( phi_isa, y);
      }

    if( max_altitude - min_altitude < AIR_DENSITY_RLS_MIN_RANGE)
      return false;

    if( altitude_reversed && ( main_filter.relative_density_sigma( x) < AIR_DENSITY_RLS_MAX_SIGMA))
      {
	main_confident = true;
	result_slope = - 2.0f * main_filter.theta[CURVATURE] * 1e-6f * RECIP_GRAVITY;
	result_offset = - main_filter.theta[SLOPE] * 0.001f * RECIP_GRAVITY - result_slope * H0;
	result_available = true;
	return true;
      }
    if( ( not main_confident) && ( bridge_filter.relative_density_sigma( x) < AIR_DENSITY_RLS_MAX_SIGMA))
      {
	// rho = k rho_ISA(h): tangent at the present altitude
	float k = bridge_filter.theta[SLOPE] * 0.001f;
	result_slope = k * std_density_derivative( h);
	result_offset = k * std_density( h) - result_slope * h;
	result_available = true;
	return true;
      }
    return false;
  }

  bool is_available( void) const
  {
    return result_available;
  }
  //! density model rho = offset + slope * altitude, kg/m^3
  float get_density_offset( void) const
  {
    return result_offset;
  }
  //! kg/m^3 per m
  float get_density_slope( void) const
  {
    return result_slope;
  }
  //! altitude range covered by the fit
  float get_min_altitude( void) const
  {
    return min_altitude;
  }
  float get_max_altitude( void) const
  {
    return max_altitude;
  }
  //! learned static pressure error coefficient (dp = c * q), diagnostic
  float get_static_error_coefficient( void) const
  {
    return main_filter.theta[DYNAMIC_PRESSURE] * 0.001f;
  }

private:
  //! RLS with exponential forgetting, covariance P = U D U^T (U unit upper triangular)
  class filter_t
  {
  public:
    //! isa_shape: bridge filter, regressor SLOPE = ISA pressure profile, theta[SLOPE] = 1000 k
    void initialize( float altitude, bool isa_shape_model)
    {
      for( unsigned i = 0; i < N; ++i)
	{
	  theta[i] = ZERO;
	  for( unsigned k = 0; k < N; ++k)
	    U[i][k] = ( i == k) ? ONE : ZERO;
	}
      // weak priors: Pa, Pa/h, Pa/km, Pa/km^2, Pa/kPa, Pa/(m/s)
      D[OFFSET] = 1e6f;
      D[DRIFT] = isa_shape_model ? ZERO : 1e6f;
      D[SLOPE] = isa_shape_model ? 1e4f : 1e8f;	// k = 1 +- 0.1
      D[CURVATURE] = isa_shape_model ? ZERO : 1e8f;
      D[DYNAMIC_PRESSURE] = 1e4f;
      D[CLIMB_RATE] = 1e4f;
      for( unsigned i = 0; i < N; ++i)
	D_max[i] = D[i];
      // start with the standard atmosphere density
      theta[SLOPE] = isa_shape_model ? 1000.0f : - std_density( altitude) * GRAVITY * 1000.0f;
      residual_variance = 100.0f;
      isa_shape = isa_shape_model;
    }

    //! unused regressors (zero prior) must be passed as zero
    void update( const float phi[N], float y)
    {
      // forgetting, limited to the prior uncertainty (no wind-up in unexcited directions)
      for( unsigned i = 0; i < N; ++i)
	{
	  D[i] *= AIR_DENSITY_RLS_RECIP_LAMBDA;
	  if( D[i] > D_max[i])
	    D[i] = D_max[i];
	}

      float innovation = y;
      for( unsigned i = 0; i < N; ++i)
	innovation -= phi[i] * theta[i];

      // Bierman scalar measurement update, measurement variance 1
      float f[N], v[N], b[N];
      for( unsigned j = 0; j < N; ++j)
	{
	  f[j] = phi[j];
	  for( unsigned i = 0; i < j; ++i)
	    f[j] += U[i][j] * phi[i];
	  v[j] = D[j] * f[j];
	}
      float alpha = ONE;
      for( unsigned j = 0; j < N; ++j)
	{
	  float alpha_old = alpha;
	  alpha += f[j] * v[j];
	  float lambda_j = - f[j] / alpha_old;
	  D[j] *= alpha_old / alpha;
	  b[j] = v[j];
	  for( unsigned i = 0; i < j; ++i)
	    {
	      float beta = U[i][j];
	      U[i][j] = beta + b[i] * lambda_j;
	      b[i] += beta * v[j];
	    }
	}
      float gain = innovation / alpha;
      for( unsigned i = 0; i < N; ++i)
	theta[i] += b[i] * gain;

      // normalized innovation -> residual variance (Pa^2)
      residual_variance += ( innovation * innovation / alpha - residual_variance) * 0.01f;
    }

    //! standard deviation of the density at x relative to the density
    float relative_density_sigma( float x) const
    {
      if( isa_shape) // density = theta[SLOPE] / 1000 * rho_ISA
	{
	  float variance = ZERO;
	  for( unsigned j = SLOPE; j < N; ++j)
	    variance += D[j] * U[SLOPE][j] * U[SLOPE][j];
	  if( theta[SLOPE] <= ZERO)
	    return 1e3f;
	  return SQRT( variance * residual_variance) / theta[SLOPE];
	}
      // g = d(dp/dx) / d theta = ( 0, 0, 1, 2x, 0, 0), variance = sum D_i ( U^T g)_i^2
      float variance = ZERO;
      for( unsigned j = 0; j < N; ++j)
	{
	  float f = ZERO;
	  if( j >= SLOPE)
	    f += U[SLOPE][j];
	  if( j >= CURVATURE)
	    f += 2.0f * x * U[CURVATURE][j];
	  variance += D[j] * f * f;
	}
      variance *= residual_variance;
      float dpdx = theta[SLOPE] + 2.0f * x * theta[CURVATURE];
      if( dpdx >= ZERO) // density must be positive
	return 1e3f;
      return SQRT( variance) / -dpdx;
    }

    //! move the time reference by dt hours: a0' = a0 + a1 dt, exact for state and covariance
    void rebase_time( float dt)
    {
      theta[OFFSET] += theta[DRIFT] * dt;
      for( unsigned j = DRIFT; j < N; ++j)
	U[OFFSET][j] += dt * U[DRIFT][j];
    }

    float U[N][N];
    float D[N];
    float D_max[N];
    float theta[N];
    float residual_variance;
    bool isa_shape;
  };

  //! standard atmosphere density / kg/m^3 (as atmosphere_t)
  static float std_density( float h)
  {
    return ( 3.547494e-9f * h - 1.15412739613e-4f) * h + 1.224096628212817f;
  }
  static float std_density_derivative( float h)
  {
    return 2.0f * 3.547494e-9f * h - 1.15412739613e-4f;
  }
  //! standard atmosphere pressure profile up to a constant: - g * integral of std_density
  static float std_pressure_shape( float h)
  {
    return - GRAVITY * ( ( 3.547494e-9f / 3.0f * h - 1.15412739613e-4f * 0.5f) * h + 1.224096628212817f) * h;
  }

  //! first altitude change of the hysteresis sets the direction, the next one against it is the reversal
  void detect_altitude_reversal( float h)
  {
    if( direction >= 0 && h > extreme_altitude)
      {
	if( direction == 0 && h > extreme_altitude + AIR_DENSITY_RLS_REVERSAL)
	  direction = 1;
	if( direction == 1)
	  extreme_altitude = h;
      }
    else if( direction <= 0 && h < extreme_altitude)
      {
	if( direction == 0 && h < extreme_altitude - AIR_DENSITY_RLS_REVERSAL)
	  direction = -1;
	if( direction == -1)
	  extreme_altitude = h;
      }
    if( ( direction == 1 && h < extreme_altitude - AIR_DENSITY_RLS_REVERSAL)
	|| ( direction == -1 && h > extreme_altitude + AIR_DENSITY_RLS_REVERSAL))
      altitude_reversed = true;
  }

  filter_t main_filter;
  filter_t bridge_filter;
  bool started;
  bool main_confident;
  int direction;		//!< first altitude change: 1 up, -1 down, 0 not yet
  bool altitude_reversed;	//!< altitude has changed its direction once: drift and altitude separable
  float extreme_altitude;	//!< start altitude, then the running extreme in the first direction
  bool result_available;
  unsigned decimation_counter;
  float sum_pressure, sum_altitude, sum_dynamic_pressure, sum_climb_rate;
  float time_h;		//!< hours since the last time reference update
  float min_altitude, max_altitude;
  float H0, P0;		//!< altitude and pressure references
  float result_offset, result_slope; //!< published density model, kg/m^3 and kg/m^3 per m
};

#endif /* AIR_DENSITY_RLS_H_ */
