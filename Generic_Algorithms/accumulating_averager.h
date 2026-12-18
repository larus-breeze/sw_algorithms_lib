#ifndef GENERIC_ALGORITHMS_ACCUMULATING_AVERAGER_H_
#define GENERIC_ALGORITHMS_ACCUMULATING_AVERAGER_H_

//! simple average mechanism using the sum of input values
//! scale_type: type of the 1 / samples factor, double for double precision data
template <typename type, typename scale_type = float> class accumulating_averager
{
public:
  accumulating_averager(void)
  : sum(0), samples(0)
  {}
  void update( type input)
  {
    sum += input;
    ++samples;
  }
  type get_average( void) const
  {
    if( samples == 0)
      return { 0};

    scale_type tmp = (scale_type)1 / (scale_type)samples;
    return sum * tmp;
  }
  void reset( type set_this_value, unsigned set_this_count)
  {
    sum = set_this_value * set_this_count;
    samples = set_this_count;
  }
private:
  type sum;
  unsigned samples;
};

#endif /* GENERIC_ALGORITHMS_ACCUMULATING_AVERAGER_H_ */
