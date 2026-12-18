/***********************************************************************//**
 * @file		quaternion.h
 * @brief		quaternion for 3d attitude representation (template)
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

#ifndef QUATERNION_H
#define QUATERNION_H

#include "embedded_math.h"
#include "vector.h"
#include "float3matrix.h"
#include "float3vector.h"
#include "euler.h"

//! maintain attitude and provide coordinate transformation services
template <class datatype > class quaternion: public vector <datatype, 4>
{
public:
	//! constructor from euler angle
	quaternion( const vector <datatype, 3> &init)
	{
		from_euler( init[0], init[1], init[2]);
	}

	//! default constructor: identity rotation
	quaternion( )
	: vector <datatype, 4>({0})
	  {
	    vector <datatype, 4>::e[0]=1;
	  };

	//! normalize quaternion absolute value to ONE
	inline void normalize(void)
	{
	  datatype tmp = this->e[0] * this->e[0]
		       + this->e[1] * this->e[1]
		       + this->e[2] * this->e[2]
		       + this->e[3] * this->e[3] ;
	  if( not ( tmp > (datatype)1e-30)) // no rotation defined (also NaN): identity
	    {
	      this->e[0] = ONE;
	      this->e[1] = this->e[2] = this->e[3] = ZERO;
	      return;
	    }
	  tmp = ONE / tmp;
	  tmp = SQRT( tmp);
	  for( int i = 0; i < 4; ++i)
		  this->e[i] *= tmp;
	};

	//! quaternion -> euler angle transformation
	operator eulerangle <datatype> () const
	{
		datatype e0 = this->e[0];
		datatype e1 = this->e[1];
		datatype e2 = this->e[2];
		datatype e3 = this->e[3];

		eulerangle <datatype> _euler;

		//! formula from roenbaeck p34
		_euler.roll  = ATAN2(  TWO * (e0*e1 + e2*e3) , e0*e0 - e1*e1 - e2*e2 + e3*e3 );
		datatype sin_pitch = TWO * (e0*e2 - e3*e1);
		// rounding can exceed +-1 near +-90 deg pitch -> NaN
		if( sin_pitch > ONE)
		  sin_pitch = ONE;
		else if( sin_pitch < -ONE)
		  sin_pitch = -ONE;
		_euler.pitch = ASIN( sin_pitch);
		_euler.yaw   = ATAN2(  TWO * (e0*e3 + e1*e2) , e0*e0 + e1*e1 - e2*e2 - e3*e3 );
		return _euler;
	}

	//! get north component of attitude
	inline datatype get_north( void) const
	{
		datatype e0 = this->e[0];
		datatype e1 = this->e[1];
		datatype e2 = this->e[2];
		datatype e3 = this->e[3];
		return e0*e0 + e1*e1 - e2*e2 - e3*e3;
	}

	//! get east component of attitude
	inline datatype get_east( void) const
	{
		datatype e0 = this->e[0];
		datatype e1 = this->e[1];
		datatype e2 = this->e[2];
		datatype e3 = this->e[3];
		return TWO * (e0*e3 + e1*e2);
	}

	//! get down component of attitude
	inline datatype get_down( void) const
	{
		datatype e0 = this->e[0];
		datatype e1 = this->e[1];
		datatype e2 = this->e[2];
		datatype e3 = this->e[3];
		return TWO * (e1*e3-e0*e2);
	}

	//! get heading component of attitude
	datatype get_heading( void) const
	{
		datatype e0 = this->e[0];
		datatype e1 = this->e[1];
		datatype e2 = this->e[2];
		datatype e3 = this->e[3];

		return ATAN2(  TWO * (e0*e3 + e1*e2) , e0*e0 + e1*e1 - e2*e2 - e3*e3 );
	}

	//! quaternion update using body rotation increments p, q, r (roll, pitch, yaw axis)
	void rotate( datatype p, datatype q, datatype r)
	{
		datatype e0 = this->e[0];
		datatype e1 = this->e[1];
		datatype e2 = this->e[2];
		datatype e3 = this->e[3];

		//! R.Rogers formula 2.92
		this->e[0] += (-e1*p -e2*q -e3*r);
		this->e[1] += ( e0*p +e2*r -e3*q);
		this->e[2] += ( e0*q -e1*r +e3*p);
		this->e[3] += ( e0*r +e1*q -e2*p);

		normalize();
	}

	//! rotation vector -> quaternion transformation
	void from_rotation_vector( const vector <datatype, 3> &r)
	{
	  datatype theta = r.abs();
	  if (theta < 1e-8)
	    {
	      this->e[0] = ONE;
	      this->e[1]=this->e[2]=this->e[3]=ZERO;
	    }
	  else
	    {
	      datatype theta_half = theta * HALF;
	      datatype s = SIN(theta_half);
	      datatype inv_theta = ONE / theta;
	      this->e[0] = COS( theta_half);
	      this->e[1] = r[0] * inv_theta * s;
	      this->e[2] = r[1] * inv_theta * s;
	      this->e[3] = r[2] * inv_theta * s;
	    }
	}

	//! euler angle -> quaternion transformation
	void from_euler( datatype roll, datatype pitch, datatype yaw)
	{
	// 3-2-1: yaw, then pitch, then roll
		roll *= HALF; pitch *= HALF; yaw *= HALF;
		datatype sinphi   = SIN( roll);
		datatype cosphi   = COS( roll);
		datatype sintheta = SIN( pitch);
		datatype costheta = COS( pitch);
		datatype sinpsi   = SIN( yaw);
		datatype cospsi   = COS( yaw);

		this->e[0] = cosphi*costheta*cospsi + sinphi*sintheta*sinpsi;
		this->e[1] = sinphi*costheta*cospsi - cosphi*sintheta*sinpsi;
		this->e[2] = cosphi*sintheta*cospsi + sinphi*costheta*sinpsi;
		this->e[3] = cosphi*costheta*sinpsi - sinphi*sintheta*cospsi;
	}

	//! quaternion -> rotation matrix transformation
	void get_rotation_matrix (matrix<datatype, 3> &m) const
	{
		//! R.Rogers formula 2.90
		datatype e0=this->e[0];
		datatype e1=this->e[1];
		datatype e2=this->e[2];
		datatype e3=this->e[3];

	    m.e[0][0] = TWO * (e0*e0+e1*e1) - ONE;
	    m.e[0][1] = TWO * (e1*e2-e0*e3);
	    m.e[0][2] = TWO * (e1*e3+e0*e2);

	    m.e[1][0] = TWO * (e1*e2+e0*e3);
	    m.e[1][1] = TWO * (e0*e0+e2*e2) - ONE;
	    m.e[1][2] = TWO * (e2*e3-e0*e1);

	    m.e[2][0] = TWO * (e1*e3-e0*e2);
	    m.e[2][1] = TWO * (e2*e3+e0*e1);
	    m.e[2][2] = TWO * (e0*e0+e3*e3) - ONE;
	}

	quaternion <datatype> operator * ( const quaternion <datatype> & right) const //!< quaternion multiplication
		{
		quaternion <datatype> result;
		datatype e0=this->e[0];
		datatype e1=this->e[1];
		datatype e2=this->e[2];
		datatype e3=this->e[3];
		datatype re0=right.e[0];
		datatype re1=right.e[1];
		datatype re2=right.e[2];
		datatype re3=right.e[3];
		result.e[0] = e0 * re0 - e1 * re1 - e2 * re2 - e3 * re3;
		result.e[1] = e1 * re0 + e2 * re3 - e3 * re2 + e0 * re1;
		result.e[2] = e3 * re1 + e0 * re2 - e1 * re3 + e2 * re0;
		result.e[3] = e1 * re2 - e2 * re1 + e0 * re3 + e3 * re0;
		return result;
		}

	quaternion <datatype> & operator *= ( const quaternion <datatype> & right) //!< quaternion multiplication
		{
		  *this = *this * right;
		  return *this;
		}

	void from_rotation_matrix (const matrix<datatype, 3> &m)
	{
	  datatype trace = m.e[0][0] + m.e[1][1] + m.e[2][2];

	  if (trace > ZERO)
	    {
	      datatype S = SQRT(trace + ONE) * TWO;
	      this->e[0] = QUARTER * S;
	      this->e[1] = (m.e[2][1] - m.e[1][2]) / S;
	      this->e[2] = (m.e[0][2] - m.e[2][0]) / S;
	      this->e[3] = (m.e[1][0] - m.e[0][1]) / S;
	    }
	  else if (m.e[0][0] > m.e[1][1] && m.e[0][0] > m.e[2][2])
	    {
	      datatype S = SQRT(ONE + m.e[0][0] - m.e[1][1] - m.e[2][2]) * TWO;
	      this->e[0] = (m.e[2][1] - m.e[1][2]) / S;
	      this->e[1] = QUARTER * S;
	      this->e[2] = (m.e[0][1] + m.e[1][0]) / S;
	      this->e[3] = (m.e[0][2] + m.e[2][0]) / S;
	    }
	  else if (m.e[1][1] > m.e[2][2])
	    {
	      datatype S = SQRT(ONE - m.e[0][0] + m.e[1][1] - m.e[2][2]) * TWO;
	      this->e[0] = (m.e[0][2] - m.e[2][0]) / S;
	      this->e[1] = (m.e[0][1] + m.e[1][0]) / S;
	      this->e[2] = QUARTER * S;
	      this->e[3] = (m.e[1][2] + m.e[2][1]) / S;
	    }
	  else
	    {
	      datatype S = SQRT(ONE - m.e[0][0] - m.e[1][1] + m.e[2][2]) * TWO;
	      this->e[0] = (m.e[1][0] - m.e[0][1]) / S;
	      this->e[1] = (m.e[0][2] + m.e[2][0]) / S;
	      this->e[2] = (m.e[1][2] + m.e[2][1]) / S;
	      this->e[3] = QUARTER * S;
	    }
	}

	quaternion <datatype> inverse( void) const
	{
	  quaternion <datatype> retv;
	  retv[0] = this->e[0];
	  retv[1] = -this->e[1];
	  retv[2] = -this->e[2];
	  retv[3] = -this->e[3];
	  retv.normalize();
	  return retv;
	}
};
#endif // QUATERNION_H
