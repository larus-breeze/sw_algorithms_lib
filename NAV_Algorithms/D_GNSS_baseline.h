/***********************************************************************//**
 * @file		D_GNSS_baseline.h
 * @brief		D-GNSS antenna baseline geometry: heading <-> yaw conversion
 * @license 		This project is released under the GNU Public License GPL-3.0
 **************************************************************************/

#ifndef D_GNSS_BASELINE_H_
#define D_GNSS_BASELINE_H_

#include "embedded_math.h"
#include "float3vector.h"

//! D-GNSS antenna baseline (primary -> secondary antenna) as a body-frame unit vector
//!
//! Configuration, all in m: ANT_BASELENGTH = distance between the antennas,
//! ANT_SLAVE_DOWN / ANT_SLAVE_RIGHT = secondary antenna lower / more right than the primary.
//! The front component follows from the length: front^2 = L^2 - down^2 - right^2.
//! ANT_BASELENGTH < 0: the secondary antenna is BEHIND the primary (e.g. in the tail unit).
//! Any baseline direction works (fore-aft, across the wings, large height difference),
//! as long as it is not close to vertical.
class D_GNSS_baseline_t
{
public:
  D_GNSS_baseline_t (void)
  {
    configure (1.0f, 0.0f, 0.0f);
  }

  void configure (float baselength, float slave_down, float slave_right)
  {
    float length = baselength < 0.0f ? -baselength : baselength;
    float front2 = SQR( length) - SQR( slave_down) - SQR( slave_right);
    float front = front2 > 0.0f ? SQRT( front2) : 0.0f; // offsets > length: inconsistent input
    b[0] = baselength < 0.0f ? -front : front;
    b[1] = slave_right;
    b[2] = slave_down;
    float abs = b.abs ();
    if (abs < 0.01f) // not configured: secondary antenna straight ahead
      {
	b[0] = 1.0f;
	b[1] = b[2] = 0.0f;
	return;
      }
    for (unsigned i = 0; i < 3; ++i)
      b[i] /= abs;
  }

  //! unit vector primary -> secondary antenna: front, right, down
  const float3vector& get_body (void) const
  {
    return b;
  }

  //! baseline azimuth - yaw for the given roll and pitch (ZYX Euler angles)
  float azimuth_offset (float roll, float pitch) const
  {
    // c = R_y(pitch) * R_x(roll) * b, then azimuth( R_z(yaw) * c) = yaw + atan2( c_y, c_x)
    float sr = SIN( roll), cr = COS( roll), sp = SIN( pitch), cp = COS( pitch);
    float y = b[1] * cr - b[2] * sr;
    float z = b[1] * sr + b[2] * cr;
    float x = cp * b[0] + sp * z;
    return ATAN2( y, x);
  }

  //! yaw from the measured D-GNSS heading (= baseline azimuth), in -PI .. PI
  float yaw_from_heading (float heading, float roll, float pitch) const
  {
    float yaw = heading - azimuth_offset (roll, pitch);
    while (yaw > M_PI_F)
      yaw -= 2.0f * M_PI_F;
    while (yaw < -M_PI_F)
      yaw += 2.0f * M_PI_F;
    return yaw;
  }

private:
  float3vector b;
};

#endif /* D_GNSS_BASELINE_H_ */
