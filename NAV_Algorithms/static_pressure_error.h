/***********************************************************************//**
 * @file		static_pressure_error.h
 * @brief		in-flight learning of the static pressure error and lag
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

 * The static port of a glider sees p_measured = p_true + c * q (q = pitot pressure),
 * with a glider-specific coefficient c (installation, about -0.1 .. +0.1), and the
 * pneumatic system delays the static pressure by some 0 .. 0.4 s.
 *
 * Both are observed against the GNSS + INS fused altitude h and climb rate w
 * in blocks of 3 minutes:  p = a + b * h + c * q + d * w
 * with b = - rho * g and the lag tau = d / ( rho * g) = - d / b.
 * Blocks qualify with enough altitude and speed variation and without
 * a dominating energy exchange (|corr(h,q)| <= 0.8, else c and b are not separable).
 *
 * The flight result is the median of all block results. It becomes active
 * in flight after MIN_BLOCKS blocks, before that the stored result from previous
 * flights is used. After landing it is merged into the stored value (EEPROM).
 * The active values follow their targets slowly to avoid steps in the
 * pressure altitude and spikes in the pressure vario.
 **************************************************************************/

#ifndef NAV_ALGORITHMS_STATIC_PRESSURE_ERROR_H_
#define NAV_ALGORITHMS_STATIC_PRESSURE_ERROR_H_

class static_pressure_error_t
{
public:
  enum
  {
    DECIMATION = 10,		//!< 100 Hz -> 10 Hz
    BLOCK_SAMPLES = 1800,	//!< 3 min @ 10 Hz
    MAX_BLOCKS = 64,		//!< block results kept per flight
    MIN_BLOCKS = 5		//!< flight result valid from this many blocks on
  };
  static constexpr float MAX_APPLIED_LAG = 0.6f; //!< s, limited by the pressure vario history

  static_pressure_error_t( void);

  //! stored result from previous flights (EEPROM), activates it if valid
  void set_stored( float coefficient, float lag, bool valid);

  /**
   * @brief update @ 100 Hz
   * @param static_pressure	raw static pressure, Pa (uncorrected!)
   * @param pitot_pressure	dynamic pressure, Pa
   * @param altitude		GNSS + INS fused altitude, m up
   * @param climb_rate		GNSS + INS vertical velocity, m/s up
   * @param usable		airborne and the GNSS + INS vertical channel valid
   */
  void update( float static_pressure, float pitot_pressure, float altitude, float climb_rate, bool usable);

  //! active coefficient c: p_true = p_measured - c * q
  float get_coefficient( void) const
  {
    return active_coefficient;
  }
  //! active static pressure lag, s, 0 .. MAX_APPLIED_LAG
  float get_lag( void) const
  {
    return active_lag;
  }
  unsigned get_block_count( void) const
  {
    return blocks;
  }
  //! median over this flight's blocks, @return false if not enough blocks
  bool get_flight_result( float &coefficient, float &lag) const;

  /**
   * @brief merge the flight result into the stored value, start a new flight
   * @return true if 'coefficient' and 'lag' hold a new value to be written into the EEPROM
   */
  bool merge_after_landing( float &coefficient, float &lag);

private:
  void restart_block( void);
  void add_sample( float p, float q, float h, float w);
  void finish_block( void);
  void update_targets( void);
  static float median( const float *data, unsigned n);

  // decimation 100 Hz -> 10 Hz
  float sum_p, sum_q, sum_h, sum_w;
  unsigned decimation_count;

  // block statistics: Welford means and co-moments of (h, q, w, p),
  // relative to the first sample of the block for float32 resolution
  enum { H, Q, W, P, VARIABLES };
  float reference[VARIABLES];
  float mean[VARIABLES];
  float comoment[VARIABLES][VARIABLES]; //!< upper triangle used
  float h_min, h_max;
  unsigned samples;

  // results
  float block_coefficient[MAX_BLOCKS];
  float block_lag[MAX_BLOCKS];
  unsigned blocks;

  float stored_coefficient, stored_lag;
  bool stored_valid;
  float target_coefficient, target_lag;
  float active_coefficient, active_lag;
};

#endif /* NAV_ALGORITHMS_STATIC_PRESSURE_ERROR_H_ */
