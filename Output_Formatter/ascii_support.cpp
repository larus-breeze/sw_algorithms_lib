/***********************************************************************//**
 * @file		ascii_support.cpp
 * @brief		Simple and fast ASCII converters (implementation)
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

#include "embedded_memory.h"
#include "embedded_math.h"
#include "ascii_support.h"
#include <stdlib.h>

static ROM char ASCIItable[]="zyxwvutsrqponmlkjihgfedcba9876543210123456789abcdefghijklmnopqrstuvwxyz";
ROM char HEX[]="0123456789ABCDEF";

//! format a float into ASCII with 1 to 9 digits after the decimal point, rounded
void to_ascii_n_decimals( float number, unsigned decimals, char * &s)
{
  static ROM uint32_t power_of_ten[] =
    { 1, 10, 100, 1000, 10000, 100000, 1000000, 10000000, 100000000, 1000000000 };

  if (decimals < 1 || decimals > 9)
    return;

  uint32_t scale = power_of_ten[decimals];
  bool negative = number < 0.0f;
  float magnitude = negative ? -number : number;

  // split into whole and fraction (exact), then round the fraction to the requested resolution
  uint32_t whole, fraction;
  if( magnitude != magnitude) // NaN
    whole = fraction = 0;
  else if( magnitude >= 2147483648.0f) // saturate instead of overflowing
    {
      whole = 2147483647u;
      fraction = 0;
    }
  else
    {
      whole = (uint32_t)magnitude;
      fraction = (uint32_t)((magnitude - (float)whole) * (float)scale + 0.5f);
      if( fraction >= scale) // rounding carries into the whole part
	{
	  fraction -= scale;
	  ++whole;
	}
    }

  if( negative && (whole != 0 || fraction != 0)) // avoid "-0.00"
    *s++ = '-';
  format_integer( s, (int32_t)whole);
  *s++ = '.';

  for( uint32_t digit = scale / 10; digit > 0; digit /= 10) // with leading zeros
    {
      *s++ = (char)('0' + fraction / digit);
      fraction %= digit;
    }
  *s = 0;
}

char* itoa( int value, char* result, int base)
{
	// check that the base if valid
	if (base < 2 || base > 36) { *result = '\0'; return result; }

	char* ptr = result, *ptr1 = result, tmp_char;
	int tmp_value;

	do {
		tmp_value = value;
		value /= base;
		*ptr++ = ASCIItable[35 + (tmp_value - value * base)];
	} while ( value );

	// Apply negative sign
	if (tmp_value < 0) *ptr++ = '-';
	*ptr-- = '\0';
	while(ptr1 < ptr) {
		tmp_char = *ptr;
		*ptr--= *ptr1;
		*ptr1++ = tmp_char;
	}
	return result;
}

static ROM char hexdigits[] = "0123456789abcdef";

void utox( char* &result, uint32_t value, uint8_t nibbles)
{
	for( int i=0; i < nibbles; ++i)
	{
		*result = hexdigits[(value >> 4*(nibbles-1)) & 0x0f];
		value <<= 4;
		++result;
	}
	*result=0;
}

void lutox( char* &result, uint64_t value)
{
  utox(  result, (uint32_t)(value >> 32), 8);
  utox( result, value & 0xffffffff, 8);
}

char * my_itoa( char * target, int value)
 {
 	if( value < 0)
 	{
 		*target++ = '-';
 		return my_itoa( target, -value);
 	}
 	if( value < 10)
 	{
 		*target++ = (char)(value + '0');
 		*target=0;
 		return target;
 	}
 	else
 	{
 		target = my_itoa( target, value / 10);
 		return my_itoa( target, value % 10);
 	}
 }

char * my_ftoa( char * target, float value)
 {
 	if( value < 0.0f)
 	{
 		*target++='-';
 		value = -value;
 	}
 	if( value < 0.0000001f)
 	{
 		*target++='0';
 		*target++='.';
 		*target++='0';
 		*target=0;
 		return target;
 	}

 	int exponent=0;

 	while( value >= 10.0f)
 	{
 		value /= 10.0f;
 		++exponent;
 	}

 	while( value < 1.0f)
 	{
 		value *= 10.0f;
 		--exponent;
 	}

 	uint8_t digit = (uint8_t)value;
 	value -= (float)digit;
 	*target++ = (char)(digit + '0');
 	*target++ = '.';

 	for( unsigned i=0; i<7; ++i)
 	  {
 	    value *= 10.0f;
	    digit = (uint8_t)value;
	    value -= (float)digit;
	    *target++ = (char)(digit + '0');
 	  }

 	*target++='e';
 	return( my_itoa( target, (int)exponent));
 }

//! signed integer to ASCII returning the string end
void format_integer( char * &s, int32_t value)
{
  if( value < 0)
    {
      *s++='-';
      format_integer( s, -value);
      return;
    }
  if( value < 10)
      *s++ = (char)( value + '0');
    else
    {
      format_integer( s, value / 10);
      *s++ = (char)( value % 10 + '0');
    }
  *s=0;
}

inline bool is_digit(char c)
{
  return c >= '0' && c <= '9';
}

float my_atof(const char* s)
{
    int sign = 1;
    if (*s == '+' || *s == '-')
      {
        if (*s == '-') sign = -1;
        ++s;
      }

    float v = 0.0f;
    while (is_digit(*s))
      {
        v = (float)( v * 10.0 + (*s - '0'));
        ++s;
      }

    if (*s == '.')
      {
        double p = 0.1;
        ++s;
        while (is_digit(*s))
          {
            v = (float)( v + (*s - '0') * p);
            p *= 0.1;
            ++s;
          }
      }

    if (*s == 'e' || *s == 'E')
      {
            ++s;
            int es = 1;
            if (*s == '+' || *s == '-')
              {
                if (*s == '-') es = -1;
                ++s;
              }

            int e = 0;
            while (is_digit(*s))
              {
                e = e * 10 + (*s - '0');
                ++s;
              }

            float scale = 1.0f;
            e *= es;
            while (e > 0) { scale = (float)( scale * 10.0); --e; }
            while (e < 0) { scale = (float)( scale * 0.1); ++e; }
            v *= scale;
        }

    return (float)sign * v;
}

