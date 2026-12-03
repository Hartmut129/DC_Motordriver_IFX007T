/*
 * current_control.hpp
 *
 * @brief Inner motor current loop (PI) of the cascaded speed control.
 *
 * The speed PID (main loop, 40..320 ms) sets the current target in mA. Once
 * per PWM period (10 kHz) the DMA interrupt passes the measured on-phase motor
 * current to currentControlStep(), which runs a PI step and writes the new
 * duty cycle through BTS7960::Update(). The current is measured only in the
 * driving direction (one-directional shunt amplifier), so the loop only drives
 * and never brakes; the direction is selected with TurnLeft()/TurnRight().
 *
 * Callable from C (DMA interrupt in stm32f3xx_it.c) and C++.
 */

#ifndef INC_CURRENT_CONTROL_HPP_
#define INC_CURRENT_CONTROL_HPP_

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/// Current loop rate = PWM frequency: 72 MHz / (2 * ARR 3600), centre-aligned TIM3.
#define CURRENT_LOOP_HZ 10000.0f
/// Upper limit of the current target [mA] (also the default of the "imax" command).
#define CURRENT_LIMIT_MA 7000.0f

/**
 * @brief Configure the current PI (output = duty 0..32767 for BTS7960::Update()).
 * @param kp Proportional gain [duty counts per mA].
 * @param ki Integral gain [duty counts per mA and second].
 */
void currentControlInit(float kp, float ki);

/**
 * @brief Change the PI gains (USB "ckp", "cki").
 * @return true on success, false if a gain is negative or not finite.
 */
bool currentControlSetGains(float kp, float ki);

/**
 * @brief Set the current target [mA], clamped to 0 .. current limit.
 * Called by the speed PID.
 */
void currentControlSetTarget(float targetmA);

/**
 * @brief Set the current limit [mA], clamped to 0 .. CURRENT_LIMIT_MA (USB "imax").
 */
void currentControlSetLimit(float limitmA);

/**
 * @brief Enable or disable the loop. Enabling after a pause starts from a
 * cleared PI (duty ramps up from 0). While disabled the duty is not touched.
 */
void currentControlEnable(bool enable);

/**
 * @brief One PI step. Called from the DMA interrupt once per PWM period.
 * @param measuredmA Motor current in the on-phase [mA].
 */
void currentControlStep(float measuredmA);

#ifdef __cplusplus
}
#endif

#endif /* INC_CURRENT_CONTROL_HPP_ */
