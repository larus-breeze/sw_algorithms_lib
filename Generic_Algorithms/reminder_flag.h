#ifndef REMINDER_FLAG_H_
#define REMINDER_FLAG_H_

//! event flag set by one task / ISR and consumed by another
class reminder_flag
{
public:
  reminder_flag( void)
  : status( false)
  {}
  void set( void)
  {
    __atomic_store_n( &status, true, __ATOMIC_SEQ_CST);
  }
  //! atomic: a set() between test and reset must not get lost
  bool test_and_reset( void)
  {
    return __atomic_exchange_n( &status, false, __ATOMIC_SEQ_CST);
  }

private:
  bool status;
};

#endif /* REMINDER_FLAG_H_ */
