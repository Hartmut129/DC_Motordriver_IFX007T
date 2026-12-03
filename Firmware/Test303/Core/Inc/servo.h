/*
 * servo.h
 *
 *  Created on: Sep 1, 2025
 *      Author: Laptop
 *
 * @brief Conversion of a normalised steering command into the PWM compare value
 *        of an RC servo (TIM8 channel 1).
 */

#ifndef INC_SERVO_H_
#define INC_SERVO_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SERVONEUTRAL 4909   ///< Compare value for the servo centre position.
#define SERVOPOSSPAN 1636   ///< Compare value offset for full positive deflection (+1.0).
#define SERVONEGSPAN 1636   ///< Compare value offset for full negative deflection (-1.0).
#define SERVO_INPUT_MAX 1.0f ///< Full deflection of the steering command (range -max .. +max).

/**
 * @brief Scale a steering command to a servo PWM compare value.
 *
 * @param input Steering command in the range -1.0 (full negative) .. +1.0 (full positive),
 *              0.0 = neutral. Values outside the range are limited to it.
 * @return Compare value to be written to the servo timer's CCR register
 *         (SERVONEUTRAL - SERVONEGSPAN .. SERVONEUTRAL + SERVOPOSSPAN).
 */
int16_t servoScale(float input);

#ifdef __cplusplus
}
#endif

#endif /* INC_SERVO_H_ */
