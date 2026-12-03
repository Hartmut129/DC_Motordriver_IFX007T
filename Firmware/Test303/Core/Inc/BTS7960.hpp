/*
 * BTS7960.hpp
 *
 *  Created on: Mar 18, 2025
 *      Author: Laptop
 *
 * @brief Driver class for a half-bridge pair (H-bridge) motor driver such as the
 *        BTS7960 or IFX007T.
 *
 * The H-bridge is controlled by two PWM inputs (one per half-bridge / direction)
 * and one or two enable (INH) pins. The direction is selected by driving only
 * one of the two PWM channels while the other one is held at 0 % duty cycle.
 * The duty cycle is written directly to the timer's capture/compare register,
 * so the timers keep running unchanged while speed or direction are modified.
 */

#ifndef INC_BTS7960_HPP_
#define INC_BTS7960_HPP_

#include "stdint.h"
#include "main.h"

/**
 * @brief Describes a single GPIO pin (port + pin mask).
 */
struct Pin{
	GPIO_TypeDef *GPIO_Port; ///< GPIO port, e.g. GPIOB.
	uint16_t GPIO_Pin;       ///< Pin mask, e.g. GPIO_PIN_5.
};

/**
 * @brief PWM channel identifiers for struct Pwm.
 *
 * Unlike the HAL aliases TIM_CHANNEL_x (0x0, 0x4, 0x8, 0xC), these are the
 * CCxE output-enable bits of the TIMx_CCER register, so they are real bit
 * masks: several channels of one timer can be combined with '|' and written
 * to CCER in a single access. Do NOT pass them to HAL_TIM_xxx() functions.
 */
#define MOTOR_PWM_CHANNEL_1  TIM_CCER_CC1E
#define MOTOR_PWM_CHANNEL_2  TIM_CCER_CC2E
#define MOTOR_PWM_CHANNEL_3  TIM_CCER_CC3E
#define MOTOR_PWM_CHANNEL_4  TIM_CCER_CC4E

/**
 * @brief Full scale of the duty cycle passed to BTS7960::Update().
 *
 * Update() takes 0 .. MOTOR_PWM_INPUT_RANGE-1 for 0 .. 100 % and scales it to
 * the timer period, so callers (PID, "pwm" command) do not depend on the PWM
 * frequency. Power of two, so the scaling compiles to a shift.
 */
#define MOTOR_PWM_INPUT_RANGE  32768U

/**
 * @brief Describes a PWM output (timer + channel + compare register).
 */
struct Pwm{
	TIM_HandleTypeDef *Timer;  ///< HAL handle of the timer generating the PWM.
	uint32_t Channel;          ///< Channel bit mask (MOTOR_PWM_CHANNEL_x), not a HAL TIM_CHANNEL_x value.
	volatile uint32_t*  value; ///< Pointer to the channel's CCRx register (duty cycle).
};


/**
 * @brief H-bridge motor driver (BTS7960 / IFX007T style).
 *
 * Typical usage:
 * @code
 *   motor.Enable();      // start PWM timers, set enable pins
 *   motor.TurnLeft();    // select direction (duty cycle reset to 0)
 *   motor.Update(1500);  // set duty cycle of the active channel
 *   motor.Stop();        // both channels 0 % -> motor free-wheels / brakes
 *   motor.Disable();     // stop PWM, clear enable pins
 * @endcode
 */
class BTS7960
{
  public:
	/**
	 * @brief Constructor for drivers with a single, shared enable pin.
	 * @param enablePin    Shared enable pin (used for both half-bridges).
	 * @param leftPwmOut   PWM output for the "left" direction.
	 * @param rightPwmOut  PWM output for the "right" direction.
	 * @param timerUnused  Not used (kept for interface compatibility).
	 */
	BTS7960(Pin enablePin, Pwm leftPwmOut, Pwm rightPwmOut, Pwm timerUnused);

	/**
	 * @brief Constructor for drivers with separate enable pins per half-bridge.
	 * @param leftEnablePin   Enable pin of the left half-bridge.
	 * @param rightEnablePin  Enable pin of the right half-bridge (may be the same as the left one).
	 * @param leftPwmOut      PWM output for the "left" direction.
	 * @param rightPwmOut     PWM output for the "right" direction.
	 */
	BTS7960(Pin leftEnablePin, Pin rightEnablePin, Pwm leftPwmOut, Pwm rightPwmOut);

	/** @brief Start the PWM channels and set the enable pins high. */
    void Enable(void);
	/** @brief Stop the PWM channels and set the enable pins low (bridge off). */
    void Disable(void);
	/** @brief Select the left PWM channel as active direction; duty cycle is reset to 0. */
	void TurnLeft(void);
	/** @brief Select the right PWM channel as active direction; duty cycle is reset to 0. */
	void TurnRight(void);
	/** @brief Set the duty cycle of both channels to 0 (motor stops), driver stays enabled. */
	void Stop(void);
	/**
	 * @brief Write a new duty cycle to the active PWM channel.
	 * @param pwm Duty cycle 0 .. MOTOR_PWM_INPUT_RANGE-1 (0 .. 100 %), independent
	 *            of the timer period; scaled to the timer's ARR internally.
	 *            Values >= MOTOR_PWM_INPUT_RANGE give 100 %. Ignored until a
	 *            direction was selected and the driver is running.
	 */
	void Update(uint16_t pwm);

  private:
	Pin leftEnable;       ///< Enable pin, left half-bridge.
	Pin rightEnable;      ///< Enable pin, right half-bridge.
	Pwm leftPwm;          ///< PWM output, left direction.
	Pwm rightPwm;         ///< PWM output, right direction.
	Pwm active;           ///< Currently active PWM output (copy of leftPwm or rightPwm).
	uint8_t initialised;  ///< 1 once a direction has been selected (or Stop() called).
	uint8_t running = 0;  ///< 1 while the driver is enabled.
};

#endif /* INC_BTS7960_HPP_ */
