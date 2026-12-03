/*
 * servo.c
 *
 * @brief Conversion of a normalised steering command into the PWM compare value
 *        of an RC servo. See servo.h.
 */

#include "servo.h"

#include <math.h>

int16_t servoScale(float input)
{
	// Limit to the valid steering range (also catches NaN: neutral position)
	if (input > SERVO_INPUT_MAX)
		input = SERVO_INPUT_MAX;
	else if (input < -SERVO_INPUT_MAX)
		input = -SERVO_INPUT_MAX;
	else if (isnan(input))
		input = 0.0f;

	// Neutral position plus the deflection of the active side (both sides may
	// have a different span)
	if (input > 0.0f)
		return (int16_t)(SERVONEUTRAL + SERVOPOSSPAN * input);
	else
		return (int16_t)(SERVONEUTRAL - SERVONEGSPAN * fabsf(input));
}
