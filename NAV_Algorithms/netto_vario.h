/***********************************************************************//**
 * @file		netto_vario.h
 * @brief		Experimental kinematic netto variometer
 * @license 		This project is released under the GNU Public License GPL-3.0
 **************************************************************************/

#ifndef NAV_ALGORITHMS_NETTO_VARIO_H_
#define NAV_ALGORITHMS_NETTO_VARIO_H_

#include "embedded_math.h"
#include "AHRS.h"	// FRONT/BOTTOM, NORTH/EAST/DOWN, float3matrix
#include "pt2.h"
#include "NAV_tuning_parameters.h"

//! Netto vario from kinematics: vertical air motion = vertical air velocity - vertical ground velocity.
//! The air velocity is TAS along the body x axis turned by alpha_eff (angle of attack + mounting),
//! no energy derivative involved. alpha_eff depends on the lift coefficient only (flaps assumed
//! to follow the flap schedule) and is learned per lift-coefficient bin against the reference
//! "TE vario - polar sink", which is used as a slow calibration only.
class netto_vario_t
{
public:
  netto_vario_t( void)
  : required_filter( FAST_SAMPLING_TIME / LEARNING_TC),
    front_filter( FAST_SAMPLING_TIME / LEARNING_TC),
    bottom_filter( FAST_SAMPLING_TIME / LEARNING_TC),
    x_filter( FAST_SAMPLING_TIME / LEARNING_TC),
    filters_settled( false),
    netto_raw( 0.0f),
    netto_reference( 0.0f),
    alpha_eff( 0.0f)
  {
    for( unsigned i = 0; i < BINS; ++i)
      {
	alpha[i] = ALPHA_INITIAL;
	weight[i] = 0.0f;
      }
  }

  //! polar sink rate (negative) at load factor n, true airspeed scale
  static float polar_sink( float IAS, float TAS, float n)
  {
    float sqrt_n = SQRT( n);
    float v = IAS / sqrt_n; // same lift coefficient at n = 1
    float sink = POLAR_A * v * v + POLAR_B * v + POLAR_C;
    return n * sqrt_n * sink * TAS / IAS;
  }

  //! call @ 100 Hz
  void update(
      float ground_velocity_down,	// NED
      const float3matrix &body2nav,
      float TAS, float IAS,
      float load_factor,		// in g
      float TE_vario_unfiltered,	// uncompensated vario + speed compensation
      bool learning_allowed)
  {
    if( IAS < IAS_MIN || load_factor < 0.3f)
      {
	netto_raw = netto_reference = 0.0f;
	filters_settled = false;
	return;
      }

    float x = lift_coefficient_proxy( IAS, load_factor);
    alpha_eff = interpolate( x);

    float3vector air_direction_body;
    air_direction_body[FRONT] = COS( alpha_eff);
    air_direction_body[RIGHT] = 0.0f;
    air_direction_body[BOTTOM] = SIN( alpha_eff);
    float air_velocity_down = TAS * ( body2nav * air_direction_body)[DOWN];

    netto_raw = air_velocity_down - ground_velocity_down;
    netto_reference = TE_vario_unfiltered - polar_sink( IAS, TAS, load_factor);

    // Observation of alpha that does not depend on the table (no feedback loop):
    // the air velocity the reference requires, TAS * ( R_DF cos(alpha) + R_DB sin(alpha)) = required,
    // all terms low-pass filtered alike against latency and dynamic mismatch
    float required = netto_reference + ground_velocity_down;
    float a_front  = TAS * body2nav.e[DOWN][FRONT];
    float a_bottom = TAS * body2nav.e[DOWN][BOTTOM];
    if( not filters_settled)
      {
	required_filter.settle( required);
	front_filter.settle( a_front);
	bottom_filter.settle( a_bottom);
	x_filter.settle( x);
	filters_settled = true;
      }
    required = required_filter.respond( required);
    a_front  = front_filter.respond( a_front);
    a_bottom = bottom_filter.respond( a_bottom);
    float x_filtered = x_filter.respond( x);

    if( ( not learning_allowed) || ( a_bottom < 5.0f))
      return;

    float alpha_observed = ( required - a_front) / a_bottom;
    for( unsigned iteration = 0; iteration < 2; ++iteration) // Newton steps on the exact equation
      alpha_observed -= ( a_front * COS( alpha_observed) + a_bottom * SIN( alpha_observed) - required)
	              / ( a_bottom * COS( alpha_observed) - a_front * SIN( alpha_observed));
    if( alpha_observed > ALPHA_LIMIT || alpha_observed < - ALPHA_LIMIT)
      return;

    // hat-function weights of the two neighbouring bins, running mean until WEIGHT_MAX is reached
    float position = ( x_filtered - X_MIN) / BIN_WIDTH;
    if( position < 0.0f || position > (float)( BINS - 1))
      return;
    unsigned i = (unsigned)position;
    if( i >= BINS - 1)
      i = BINS - 2;
    float h_high = position - (float)i;
    learn( i, 1.0f - h_high, alpha_observed);
    learn( i + 1, h_high, alpha_observed);
  }

  float get_netto_raw( void) const		{ return netto_raw; }
  float get_netto_reference( void) const	{ return netto_reference; }
  float get_alpha_eff( void) const		{ return alpha_eff; }

private:
  static float lift_coefficient_proxy( float IAS, float load_factor)
  {
    return 1000.0f * load_factor / ( IAS * IAS); // s^2/m^2, proportional to CL
  }

  float interpolate( float x) const
  {
    float position = ( x - X_MIN) / BIN_WIDTH;
    if( position <= 0.0f)
      return alpha[0];
    if( position >= (float)( BINS - 1))
      return alpha[BINS - 1];
    unsigned i = (unsigned)position;
    float h_high = position - (float)i;
    return alpha[i] * ( 1.0f - h_high) + alpha[i + 1] * h_high;
  }

  void learn( unsigned i, float h, float alpha_observed)
  {
    if( h < 0.01f)
      return;
    weight[i] += h;
    if( weight[i] > WEIGHT_MAX)
      weight[i] = WEIGHT_MAX;
    alpha[i] += h / weight[i] * ( alpha_observed - alpha[i]);
  }

  // experimental: polar of D-KCOM, sink(IAS) at n = 1, IAS in m/s, fitted to
  // 100..200 km/h -> -0.6 -0.65 -0.8 -1.1 -1.45 -2.0 m/s
  static constexpr float POLAR_A = -0.0019116f;
  static constexpr float POLAR_B =  0.10920f;
  static constexpr float POLAR_C = -2.1642f;

  static constexpr unsigned BINS = 12;
  static constexpr float X_MIN = 0.4f;		// 1000 n / IAS^2, about 170 km/h at n = 1
  static constexpr float BIN_WIDTH = 0.16f;	// up to 2.16, about 77 km/h
  static constexpr float IAS_MIN = 18.0f;
  static constexpr float ALPHA_INITIAL = 0.0f;
  static constexpr float LEARNING_TC = 5.0f;	// s, suppresses dynamic mismatch and latency
  static constexpr float ALPHA_LIMIT = 0.26f;	// rad, rejects implausible observations (15 deg)
  static constexpr float WEIGHT_MAX = 100.0f / FAST_SAMPLING_TIME; // adaptation time constant 100 s per bin

  float alpha[BINS];	//!< alpha_eff per lift-coefficient bin, rad
  float weight[BINS];	//!< accumulated learning weight per bin
  pt2<float,float> required_filter;
  pt2<float,float> front_filter;
  pt2<float,float> bottom_filter;
  pt2<float,float> x_filter;
  bool filters_settled;
  float netto_raw;
  float netto_reference;
  float alpha_eff;
};

#endif /* NAV_ALGORITHMS_NETTO_VARIO_H_ */
