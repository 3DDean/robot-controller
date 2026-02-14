#pragma once
#include <stdint.h>
#ifndef FIXED_POINT_INCLUDE
#define FIXED_POINT_INCLUDE

#include <stdint.h>
#define NUMBER_BITS 31
// Currently setting fraction bit's to 12 because seems to be the optimal range for
#define INTEGER_BITS  11
#define FRACTION_BITS (NUMBER_BITS - INTEGER_BITS)

/**
 * @brief Magic Number for conversion a floating point to a fixed point
 * 2 ^ FRACTION_BITS
 */
#define FIXED_FLOAT_CONVERSION_RATIO (1 << FRACTION_BITS)

// fixed1
#define SQRT_3 float_to_fixed(1.73205080757)

typedef int32_t fixed_point;

typedef uint16_t ufixed_half;

#define UFIXED_HALF_FRACTIONAL_BITS		   15
#define UFIXED_HALF_FLOAT_CONVERSION_RATIO (1 << UFIXED_HALF_FRACTIONAL_BITS)
// typedef signed int fixed_point;

// https://courses.cs.washington.edu/courses/cse467/08au/labs/l5/fp.pdf
// https://vanhunteradams.com/FixedPoint/FixedPoint.html

/**
 * @brief Multiply a fixed point number
 *
 * @param multiplicand
 * @param multiplier
 * @return fixed_point
 */
#define fixed_multiplication(multiplicand, multiplier) ((fixed_point)(((int64_t)(multiplicand) * (int64_t)(multiplier)) >> FRACTION_BITS))

/**
 * @brief Divide a fixed point variables
 */
#define fixed_division(dividend, divisor) ((fixed_point)(((int64_t)(dividend) << FRACTION_BITS) / divisor))

/**
 * @brief Convert a fixed point number to an integer representations
 *
 * @return int32_t
 */
#define fixed_to_int(value) (int32_t)(value >> FRACTION_BITS)

/**
 * @brief Convert a fixed point number to an integer representations
 *
 * @return int32_t
 */
#define int_to_fix(value) ((value) << FRACTION_BITS)

#define float_to_fixed(value) ((fixed_point)(value * FIXED_FLOAT_CONVERSION_RATIO))

#define fixed_to_float(value) ((float)(value) / FIXED_FLOAT_CONVERSION_RATIO)

#define float_to_ufixed_half(value) ((ufixed_half)(value * UFIXED_HALF_FLOAT_CONVERSION_RATIO))
#define ufixed_half_to_fixed(value) (value << (FRACTION_BITS - UFIXED_HALF_FRACTIONAL_BITS))

// static_assert(32 == fixed_to_int(fixed_multiplication(float_to_fixed(0.5f), float_to_fixed(64.0123f))), "Error in int to fixed point conversion");

#endif

// struct fixed_point
// {
// 	explicit fixed_point(float value)
// 		: value(float_to_fixed(value))
// 	{
// 	}

//   private:
// 	int32_t value;
// };