/***********************************************************************//**
 * @file		Linear_Least_Square_Fit.h
 * @brief		linear least square fit for arbitrary data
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

#ifndef LINEAR_LEAST_SQUARE_FIT_H_
#define LINEAR_LEAST_SQUARE_FIT_H_

#include <stdint.h>
#include "embedded_math.h"

//! maintains result and precision data from a linear least square fit
template<typename sample_type>
  class linear_least_square_result
  {
  public:
    linear_least_square_result(void)
    : y_offset( sample_type()),
      slope( sample_type()),
      variance_offset( sample_type()),
      variance_slope( sample_type()),
      id(0)
      {}
    sample_type y_offset;
    sample_type slope;
    sample_type variance_offset;
    sample_type variance_slope;
    uint32_t id; //!< channel identifier (for logging)
  };

/**
 * @brief linear least square fit for  y = a + b * x, numerically stable in float32
 *
 * Raw power sums ( sum x^2 - (sum x)^2 / n ) cancel catastrophically when the data
 * have a large offset compared to their spread (e.g. pressure 85000 Pa varying by
 * a few 1000 Pa, altitude 1500 m varying by 300 m). Here the data are centered
 * on the fly (weighted Welford / West algorithm):
 *   means, Sxx = sum w (x - mean_x)^2 and Sxy = sum w (x - mean_x)(y - mean_y).
 * The residual sum of squares is accumulated from the recursive residuals
 *   SSE += w e^2 / ( 1 + w h),  e = a-priori prediction error of the new sample,
 *   h = 1 / W + (x - mean_x)^2 / Sxx (leverage before the update),
 * i.e. only from non-negative terms, instead of Syy - Sxy^2 / Sxx
 * (which loses all digits when the fit is good).
 * Exact in exact arithmetic, results identical to the textbook formulas.
 */
template<typename sample_type, typename evaluation_type=sample_type>
  class linear_least_square_fit
  {
  public:
    linear_least_square_fit (void)
    : weight_sum(ZERO),
      mean_x(ZERO),
      mean_y(ZERO),
      Sxx(ZERO),
      Sxy(ZERO),
      SSE(ZERO)
    {}

    //! add a sample, optionally weighted ( 2 = sample counted twice)
    void
    add_value (const sample_type x_sample, const sample_type y_sample, const evaluation_type weight = (evaluation_type)ONE)
    {
      const evaluation_type x = (evaluation_type)x_sample;
      const evaluation_type y = (evaluation_type)y_sample;
      const evaluation_type dx = x - mean_x; // deviation from the means before the update
      const evaluation_type dy = y - mean_y;

      if( weight_sum > (evaluation_type)ZERO)
	{
	  // a-priori residual against the present fit and its leverage
	  evaluation_type slope = (evaluation_type)ZERO;
	  evaluation_type leverage = (evaluation_type)ONE / weight_sum;
	  if( Sxx > (evaluation_type)ZERO)
	    {
	      slope = Sxy / Sxx;
	      leverage += dx * dx / Sxx;
	      SSE += weight * SQR( dy - slope * dx) / ( (evaluation_type)ONE + weight * leverage);
	    }
	  else if( dx == (evaluation_type)ZERO) // all x identical so far: the line is free in y only
	    SSE += weight * SQR( dy) / ( (evaluation_type)ONE + weight * leverage);
	  // else: the first sample with a new x defines the slope, no residual
	}

      weight_sum += weight;
      const evaluation_type fraction = weight / weight_sum;
      mean_x += dx * fraction;
      mean_y += dy * fraction;
      // dx * ( x - new mean_x) = dx^2 * ( 1 - fraction)
      const evaluation_type remaining = (evaluation_type)ONE - fraction;
      Sxx += weight * dx * dx * remaining;
      Sxy += weight * dx * dy * remaining;
    }

    void
    reset (void)
    {
      weight_sum = mean_x = mean_y = Sxx = Sxy = SSE = ZERO;
    }

    //! halve the weight of all samples collected so far (means unchanged)
    void forget_older_data( void)
    {
      const evaluation_type factor = (evaluation_type)0.5f;
      weight_sum *= factor;
      Sxx *= factor;
      Sxy *= factor;
      SSE *= factor;
    }

    bool evaluate (evaluation_type &a, evaluation_type &b, evaluation_type &variance_a, evaluation_type &variance_b) const
    {
      if( weight_sum < (evaluation_type)3)
	return false;
      if( Sxx < (evaluation_type)MIN_X_AC_POWER)
	return false;
      evaluation_type invSxx = (evaluation_type)ONE / Sxx;
      evaluation_type Vyx = SSE / ( weight_sum - (evaluation_type)TWO); // residual variance, never < 0
      b = Sxy * invSxx;
      a = mean_y - b * mean_x;
      variance_a = Vyx * ( (evaluation_type)ONE / weight_sum + SQR( mean_x) * invSxx);
      variance_b = Vyx * invSxx;
      return true;
    }

    bool evaluate (linear_least_square_result<evaluation_type> &r) const
    {
      return evaluate (r.y_offset, r.slope, r.variance_offset, r.variance_slope);
    }

    unsigned
    get_count (void) const
    {
      return (unsigned) weight_sum;
    }

    //! 0 without samples
    evaluation_type get_mean_y( void) const
    {
      return mean_y;
    }

    //! 0 without samples
    evaluation_type get_mean_x( void) const
    {
      return mean_x;
    }

  private:
    //! minimum x variance * n for a meaningful slope
    static constexpr float MIN_X_AC_POWER = 1.0f;

    evaluation_type weight_sum;	//!< number of samples, weighted
    evaluation_type mean_x;
    evaluation_type mean_y;
    evaluation_type Sxx;	//!< sum of weighted squared x deviations
    evaluation_type Sxy;	//!< sum of weighted x-y deviation products
    evaluation_type SSE;	//!< weighted residual sum of squares
  };

#endif /* LINEAR_LEAST_SQUARE_FIT_H_ */
