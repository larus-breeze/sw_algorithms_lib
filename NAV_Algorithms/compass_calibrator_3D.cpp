/***********************************************************************//**
 * @file		compass_calibrator_3D.cpp
 * @brief		induction sensor calibration and magnetic disturbance compensation
 * @author		Dr. Klaus Schaefer
 * @copyright 		Copyright 20.8.2024 Dr. Klaus Schaefer. All rights reserved.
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

#include "system_configuration.h"
#include "embedded_math.h"
#include <matrix_functions.h>
#include "compass_calibrator_3D.h"
#include "NAV_tuning_parameters.h"
#include "signal_flight_event.h"

#if PRINT_3D_MAG_PARAMETERS
#include "stdio.h"
#endif

ROM float RECIP_SECTOR_SIZE = compass_calibrator_3D_t::OBSERVATIONS / M_PI_F / TWO / TWO;

//! A real sensor maps the field by about gain * rotation: all singular values of the 3x3 transfer
//! matrix similar, determinant > 0. Data collected with a wrong attitude can give a solution that
//! fits the samples but is distorted or mirrored, see documentation/compass_calibration_plausibility.md.
//! isotropy = 27 det^2 / ||M||_F^6: 1 for gain * rotation, 0.4 for singular values 2.6 : 2.6 : 1.
//! @return the isotropy, negative if mirrored (det <= 0), NaN for a degenerate matrix
float compass_calibrator_3D_t::transfer_matrix_isotropy( const computation_float_type p[AXES][PARAMETERS])
{
  // p[axis][0] is the offset, p[axis][1..3] the matrix row
  float det =
        p[0][1] * ( p[1][2] * p[2][3] - p[1][3] * p[2][2])
      - p[0][2] * ( p[1][1] * p[2][3] - p[1][3] * p[2][1])
      + p[0][3] * ( p[1][1] * p[2][2] - p[1][2] * p[2][1]);

  float frobenius_squared = ZERO;
  for( unsigned axis = 0; axis < AXES; ++axis)
    for( unsigned k = 1; k < PARAMETERS; ++k)
      frobenius_squared += SQR( p[axis][k]);

  // normalized by the gain: no overflow / underflow for any sensor unit
  float recip = ONE / frobenius_squared;
  float isotropy = 27.0f * SQR( det * recip) * recip;
  return ( det > ZERO) ? isotropy : -isotropy;
}

//! debug event value for MAG_CALIBRATION_IMPLAUSIBLE: isotropy * 1000, -32768 if not finite
static int16_t isotropy_log_value( float isotropy)
{
  if( not ( ( isotropy >= -2.0f) and ( isotropy <= 2.0f))) // also NaN
    return -32768;
  return (int16_t)( isotropy * 1000.0f + ( isotropy < ZERO ? -0.5f : 0.5f));
}

bool compass_calibrator_3D_t::learn (
    const float3vector &observed_induction,
    const float3vector &expected_induction,
    float present_heading,
    bool turning_right,
    float error_margin,
    float mag_disturbance)
{
  int sector_index;
  if( present_heading < ZERO)
	present_heading += M_PI_F * TWO;

  if( calibration_status == USING_ORIENTATION_DEFAULTS)
    // we need to be fast and therefore use only one circling direction
    sector_index = (unsigned)(present_heading * RECIP_SECTOR_SIZE * TWO);
  else
    sector_index = (turning_right ? OBSERVATIONS / 2 : 0) + (int)(present_heading * RECIP_SECTOR_SIZE);

  sector_index = CLIP( sector_index, 0, OBSERVATIONS - 1);

  // if we have just left the last sector to be collected: report ready for computation
  if( ( last_sector_collected != INVALID) && ( sector_index != last_sector_collected))
    return true;

  if ( heading_sector_error[sector_index] < error_margin)
    return false; // we have collected more precise data for this observation earlier

  if( heading_sector_error[sector_index] > 1e19f) // this sector has not been written before
    {
      ++populated_sectors;
      mag_disturbance_sum += mag_disturbance;
    }

  // so we take it and remember the precision
  heading_sector_error[sector_index] = error_margin;

  for( unsigned axis = 0; axis < AXES; ++axis)
    {
      target_vector[axis][sector_index] = expected_induction[axis];

      observation_matrix[axis][sector_index][0] = 1.0f;
      observation_matrix[axis][sector_index][1] = observed_induction[0];
      observation_matrix[axis][sector_index][2] = observed_induction[1];
      observation_matrix[axis][sector_index][3] = observed_induction[2];
    }

  if( (last_sector_collected == INVALID) && populated_sectors >= OBSERVATIONS)
    // now we are collecting data within the last sector to be collected
    last_sector_collected = sector_index;

  return false;
}

bool compass_calibrator_3D_t::calculate( void)
{
//  unsigned size = sizeof( magnetic_calculation_data_t);
//  unsigned obj_size = sizeof( *this);

  ARM_MATRIX_INSTANCE solution;
  solution.numCols=PARAMETERS;
  solution.numRows=PARAMETERS;
  solution.pData = (computation_float_type *)d.temporary_solution_matrix;

  ARM_MATRIX_INSTANCE  observations;
  observations.numCols=PARAMETERS;
  observations.numRows=OBSERVATIONS;

  ARM_MATRIX_INSTANCE observations_transposed;
  observations_transposed.numCols=OBSERVATIONS;
  observations_transposed.numRows=PARAMETERS;
  observations_transposed.pData = (computation_float_type *)d.transposed_matrix;

  ARM_MATRIX_INSTANCE matrix_to_be_inverted;
  matrix_to_be_inverted.numCols=PARAMETERS;
  matrix_to_be_inverted.numRows=PARAMETERS;
  matrix_to_be_inverted.pData = (computation_float_type *)d.matrix_to_be_inverted_data;

  ARM_MATRIX_INSTANCE solution_mapping;
  solution_mapping.numCols=OBSERVATIONS;
  solution_mapping.numRows=PARAMETERS;
  solution_mapping.pData = (computation_float_type *)d.solution_mapping_data;

  int next_buffer;
  if( buffer_used_for_calibration == 0)
    next_buffer = 1;
  else
    next_buffer = 0;

  for( unsigned axis = 0; axis < AXES; ++axis)
    {
      observations.pData = &(observation_matrix[axis][0][0]);

      // calculation, once per axis (FRONT, RIGHT, DOWN):
      // target vector:        T = ideal induction values for all observations
      // single measurement:   < 1 induction_x induction_y induction_z >
      // measurement matrix:   M = single measurement * OBSERVATIONS
      // solution matrix:      S = inverse( M_transposed * M) * M_transposed
      // axis parameter set:   P = S * T

      arm_status result = ARM_MAT_TRANS( &observations, &observations_transposed);
      if( result != ARM_MATH_SUCCESS)
	{
	  start_learning(); // discard data
	  return false;
	}

      result = ARM_MAT_MULT( &observations_transposed, &observations, &matrix_to_be_inverted);
      if( result != ARM_MATH_SUCCESS)
	{
	  start_learning(); // discard data
	  return false;
	}

      result = ARM_MAT_INVERSE( &matrix_to_be_inverted, &solution);
      if( result != ARM_MATH_SUCCESS)
	{
	  start_learning(); // discard data
	  return false;
	}

      result = ARM_MAT_MULT( &solution, &observations_transposed, &solution_mapping);
      if( result != ARM_MATH_SUCCESS)
	{
	  start_learning(); // discard data
	  return false;
	}

      ARM_MATRIX_INSTANCE target_vector_inst;
      target_vector_inst.numCols=1;
      target_vector_inst.numRows=OBSERVATIONS;
      target_vector_inst.pData=&(target_vector[axis][0]);

      ARM_MATRIX_INSTANCE axis_parameter_set;
      axis_parameter_set.numCols=1;
      axis_parameter_set.numRows=PARAMETERS;
      axis_parameter_set.pData=&(c[next_buffer][axis][0]);
      result = ARM_MAT_MULT( &solution_mapping, &target_vector_inst, &axis_parameter_set);
      if( result != ARM_MATH_SUCCESS)
	{
	  start_learning(); // discard data
	  return false;
	}
    }

  float isotropy = transfer_matrix_isotropy( c[next_buffer]);
  if( not ( isotropy > MAG_CALIBRATION_MIN_ISOTROPY)) // also NaN
    {
      signal_debug_event( MAG_CALIBRATION_IMPLAUSIBLE, isotropy_log_value( isotropy));
      start_learning(); // discard data, keep the calibration in use
      return false;
    }

  if(
      not ((mag_disturbance_sum / OBSERVATIONS) > MAGNETIC_DISTURBANCE_ACCEPTABLE) // not obviously bad calibration in use
      and
      ( ( calibration_status == INITIAL) or ( calibration_status == REGULAR) ) // having at least one old parameter set
    )
    {
      // we have old and new good calibration data, so we go for IIR averaging all the values
      unsigned other_buffer = next_buffer == 0 ? 1 : 0;
      for( unsigned axis = 0; axis < AXES; ++axis)
	for( unsigned k=0; k < PARAMETERS; ++k)
	  c[next_buffer][axis][k] = (ONE - MAG_CALIBRATION_LETHARGY) * c[next_buffer][axis][k] + MAG_CALIBRATION_LETHARGY * c[other_buffer][axis][k];
    }

  switch( calibration_status)
  {
	case CALIBRATION_INVALID:
	case USING_ORIENTATION_DEFAULTS:
	  calibration_status = INITIAL;
	  break;
	case INITIAL:
	  calibration_status = REGULAR;
	  break;
	case REGULAR:
	default:
	  break;
  };

#if PRINT_3D_MAG_PARAMETERS

  // gain of the transfer matrix: RMS of its 9 coefficients, = k for k * rotation matrix.
  // With the induction in microtesla it is about the earth field per raw sensor unit.
  float square_sum = 0.0f;
  for( unsigned k=0; k < AXES; ++k)
    for( unsigned i=1; i<PARAMETERS; ++i) // without the offset
      square_sum += SQR( c[next_buffer][k][i]);
  float gain = SQRT( square_sum / (float)AXES);
  if( not ( gain > 1e-6f))
    gain = ONE;

  float variance_sum = 0.0f;
  for( unsigned k=0; k < AXES; ++k)
	{
	  for( unsigned i=0; i<PARAMETERS; ++i)
	    {
	      printf("%e\t", (double)(c[next_buffer][k][i]));
	      variance_sum += SQR(c[0][k][i]-c[1][k][i]); // compute difference power
	    }
	}
  // relative to the gain: comparable to the logs from the time of the unit-length expected field
  printf(" Delta Std dev. = %e\n\n", SQRT( variance_sum / AXES / PARAMETERS) / gain);
  printf("Gain = %f\n", gain);

  // matrix diagonalization:
  // split the observed sensor transfer matrix into a pure rotation and nonorthogonality + gain
  // the quaternion extraction requires unit scale: divide by the gain
  float3matrix m;
  float recip_gain = ONE / gain;
  m.e[0][0]=c[next_buffer][0][1] * recip_gain; // we drop the offset components here ( [*][0] )
  m.e[0][1]=c[next_buffer][0][2] * recip_gain;
  m.e[0][2]=c[next_buffer][0][3] * recip_gain;

  m.e[1][0]=c[next_buffer][1][1] * recip_gain;
  m.e[1][1]=c[next_buffer][1][2] * recip_gain;
  m.e[1][2]=c[next_buffer][1][3] * recip_gain;

  m.e[2][0]=c[next_buffer][2][1] * recip_gain;
  m.e[2][1]=c[next_buffer][2][2] * recip_gain;
  m.e[2][2]=c[next_buffer][2][3] * recip_gain;

  quaternion<float> q1;
  q1.from_rotation_matrix(m);
  q1.normalize();
  eulerangle<float > e;
  e = q1;

  // now we have detected the rotation part
  printf("Rotation rpy = %f %f %f Degrees\n", e.roll * 180/M_PI, e.pitch * 180/M_PI, e.yaw * 180/M_PI);

  // remove the rotation part from the sensor transfer matrix
  quaternion <float>inverse_q;
  inverse_q = q1.inverse();
  float3matrix rot1;
  inverse_q.get_rotation_matrix( rot1);

  ARM_MATRIX_INSTANCE sensor_matrix;
  sensor_matrix.numCols=3;
  sensor_matrix.numRows=3;
  sensor_matrix.pData = (computation_float_type *)m.e;

  ARM_MATRIX_INSTANCE inverse_rotation_matrix;
  inverse_rotation_matrix.numCols=3;
  inverse_rotation_matrix.numRows=3;
  inverse_rotation_matrix.pData = (computation_float_type *)rot1.e;

  float3matrix  ptm;
  ARM_MATRIX_INSTANCE pure_transfer_matrix;
  pure_transfer_matrix.numCols=3;
  pure_transfer_matrix.numRows=3;
  pure_transfer_matrix.pData = (computation_float_type *)ptm.e;

  arm_status result = ARM_MAT_MULT( &inverse_rotation_matrix, &sensor_matrix, &pure_transfer_matrix);

  printf("Pure_sensor_Matrix = %f %f %f\n", ptm.e[0][0], ptm.e[0][1], ptm.e[0][2]);
  printf("                     %f %f %f\n", ptm.e[1][0], ptm.e[1][1], ptm.e[1][2]);
  printf("                     %f %f %f\n", ptm.e[2][0], ptm.e[2][1], ptm.e[2][2]);
  printf("Offsets = %f %f %f\n", c[next_buffer][0][0], c[next_buffer][1][0], c[next_buffer][2][0]);

  quaternion<float> q2;
  q2.from_rotation_matrix( ptm);
  q2.normalize();
  e = q2;
  printf("Residual rotation = %f %f %f Degrees\n\n",  e.roll * 180/M_PI, e.pitch * 180/M_PI, e.yaw * 180/M_PI);

  // one more iteration to remove the residual rotation component from the pure transfer matrix

  float3matrix rot2;
  inverse_q = q2.inverse();
  inverse_q.get_rotation_matrix( rot2);

  float3matrix upsm;
  sensor_matrix.pData = (computation_float_type *)upsm.e;
  inverse_rotation_matrix.pData = (computation_float_type *)rot2.e;

  result = ARM_MAT_MULT( &inverse_rotation_matrix, &pure_transfer_matrix, &sensor_matrix);

  printf("Ultra-Pure_sensor_Matrix = %f %f %f\n", upsm.e[0][0], upsm.e[0][1], upsm.e[0][2]);
  printf("                           %f %f %f\n", upsm.e[1][0], upsm.e[1][1], upsm.e[1][2]);
  printf("                           %f %f %f\n", upsm.e[2][0], upsm.e[2][1], upsm.e[2][2]);

  quaternion<float> q3;
  q3.from_rotation_matrix( upsm);
  q3.normalize();
  e = q3;
  printf("Residual rotation = %f %f %f Degrees\n\n",  e.roll * 180/M_PI, e.pitch * 180/M_PI, e.yaw * 180/M_PI);

  // final check
  quaternion <float> q_complete;
  q_complete = q1 * q2 * q3;
  q_complete.normalize(); // avoid numeric instability
  float3matrix m_complete;
  q_complete.get_rotation_matrix( m_complete);

  inverse_rotation_matrix.pData = (computation_float_type *)m_complete.e;
  result = ARM_MAT_MULT( &inverse_rotation_matrix, &sensor_matrix , &pure_transfer_matrix);

  e = q_complete;
  printf("Final rotation = %f %f %f Degrees\n\n",  e.roll * 180/M_PI, e.pitch * 180/M_PI, e.yaw * 180/M_PI);

#endif

  buffer_used_for_calibration = next_buffer; // switch now in a thread-save manner

  start_learning(); // ... again

  return true;
}

float3vector compass_calibrator_3D_t::calibrate( const float3vector &induction)
  {
    if( calibration_status == CALIBRATION_INVALID) // we do not have a valid calibration
      return induction;

    unsigned b=buffer_used_for_calibration; // just to save expensive characters ...

    float3vector retv;
    for( int i = 0; i < AXES; ++i)
      {
	retv[i] =
	    c[b][i][0] +
	    c[b][i][1] * induction[0] +
	    c[b][i][2] * induction[1] +
	    c[b][i][3] * induction[2];
      }

    return retv;
  }
