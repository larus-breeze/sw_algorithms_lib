#ifndef GENERIC_ALGORITHMS_MEAN_AND_VARIANCE_FINDER_H_
#define GENERIC_ALGORITHMS_MEAN_AND_VARIANCE_FINDER_H_

#include "embedded_math.h"

//! generic statistics class for average and variance data
template <class sample_data>class mean_and_variance_finder_t
{
public:
  mean_and_variance_finder_t( void)
  : sum(0),
    square_sum(0),
    samples(0)
  {}
  void reset( void)
  {
    sum = 0;
    square_sum = 0;
    samples = 0;
  }
  void feed( sample_data value)
  {
    sum += value;
    square_sum += SQR( value);
    ++samples;
  }
  unsigned get_samples( void ) const
  {
    return samples;
  }
  //! 0 without samples
  sample_data get_mean( void) const
  {
    if( samples == 0)
      return sample_data();
    return sum / samples;
  }
  //! 0 with less than two samples, never negative
  sample_data get_variance( void) const
  {
    if( samples < 2)
      return sample_data();
    sample_data mean = sum / samples;
    sample_data variance = square_sum / samples - mean * mean;
    return variance > sample_data() ? variance : sample_data(); // rounding
  }

private:
  sample_data sum;
  sample_data square_sum;
  unsigned samples;
};

#endif /* GENERIC_ALGORITHMS_MEAN_AND_VARIANCE_FINDER_H_ */
