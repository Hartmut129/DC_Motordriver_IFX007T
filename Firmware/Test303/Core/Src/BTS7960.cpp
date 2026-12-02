/*
 * BTS7960.cpp
 *
 *  Created on: Mar 18, 2025
 *      Author: Laptop
 *
 * @brief Implementation of the BTS7960 / IFX007T H-bridge driver class.
 *        See BTS7960.h for a description of the control scheme.
 */




#include "BTS7960.h"
#include "main.h"

/**
 * @brief Construct a driver with separate enable pins for both half-bridges.
 *
 * Only stores the pin/PWM descriptions. The peripherals (GPIO, timers) must
 * already be initialised by the CubeMX code. No direction is active afterwards,
 * so Update() has no effect until TurnLeft()/TurnRight() is called.
 *
 * @param L_EN  Enable pin of the left half-bridge.
 * @param R_EN  Enable pin of the right half-bridge.
 * @param L_PWM PWM output for the left direction.
 * @param R_PWM PWM output for the right direction.
 */
BTS7960::BTS7960(Pin L_EN, Pin R_EN, Pwm L_PWM, Pwm R_PWM){
	_R_PWM = R_PWM;
	_L_PWM = L_PWM;
	_L_EN = L_EN;
	_R_EN = R_EN;
	// No active direction yet
	active.Timer = nullptr;
	active.value = nullptr;
	active.Channel = 0;
	initialised = 0;
}

/**
 * @brief Construct a driver with a single shared enable pin.
 *
 * Note: only _R_EN is set; _L_EN stays uninitialised, but Enable()/Disable()
 * still write to it.
 *
 * @param EN    Shared enable pin.
 * @param L_PWM PWM output for the left direction.
 * @param R_PWM PWM output for the right direction.
 * @param timer Unused.
 */
BTS7960::BTS7960(Pin EN, Pwm L_PWM, Pwm R_PWM,Pwm timer){
	_R_PWM = R_PWM;
	_L_PWM = L_PWM;
	_R_EN = EN;
	active.Timer = nullptr;
	active.value = nullptr;
	active.Channel = 0;
	initialised = 0;
}

/**
 * @brief Select the right PWM channel as the active direction.
 *
 * Both duty cycles are set to 0 first, so the bridge never drives both
 * directions at the same time. The new speed has to be set with Update().
 */
void BTS7960::TurnRight(){
	/*
	 * The active PWM is set via the CCRx register of the timer channel.
	 * The timer itself keeps running unchanged. If the channels had to be
	 * driven permanently LOW, the pin would first have to be re-initialised as
	 * a GPIO output, and for reuse as PWM the pin/timer would have to be
	 * de-initialised and re-initialised again.
	 * (Original note in German:)
	 * Aktive pwm wird über das CCR1 bzw CCR2 Register eingestelll.
	 * Der Timer selber kann hierbei unverändert weiterlaufen. Sollen die Kanäle LOW
	 * geschaltet werden, muss der entsprechende pin zuerst als  Output ireinitialisiert werden und bei wiederverwenung als pwm der Pin der Timer?
	 * zuerst deinitialisiert und dan reinitialisiert werden.
	 */
	*_L_PWM.value = 0;
	*_R_PWM.value = 0;
	active = _R_PWM;
	initialised = 1;
}

/**
 * @brief Select the left PWM channel as the active direction.
 *
 * Both duty cycles are set to 0 first. The new speed has to be set with Update().
 */
void BTS7960::TurnLeft(){

	*_L_PWM.value = 0;
	*_R_PWM.value = 0;
	active = _L_PWM;
	initialised = 1;
}

/**
 * @brief Enable PWM outputs of a timer by direct register access.
 *
 * Register equivalent of HAL_TIM_PWM_Start(), but accepting a bit mask of
 * several channels: sets the CCxE bits in CCER, sets MOE for advanced timers
 * (TIM1/TIM8/...) and starts the counter.
 *
 * @param tim  Timer instance, e.g. TIM3.
 * @param mask OR-combination of MOTOR_PWM_CHANNEL_x (TIM_CCER_CCxE bits).
 */
static void pwmOutputsEnable(TIM_TypeDef *tim, uint32_t mask){
	tim->CCER |= mask;                 // enable the channel outputs
	if (IS_TIM_BREAK_INSTANCE(tim))
		tim->BDTR |= TIM_BDTR_MOE;     // main output enable (advanced timers only)
	tim->CR1 |= TIM_CR1_CEN;           // start counter (no effect if already running)
}

/**
 * @brief Disable PWM outputs of a timer by direct register access.
 *
 * Register equivalent of HAL_TIM_PWM_Stop(), but accepting a bit mask of
 * several channels: clears the CCxE bits in CCER. MOE is switched off when no
 * channel of the timer is enabled anymore. Unlike the HAL, the counter keeps
 * running: TIM3 also triggers the ADC (current and battery measurement).
 *
 * @param tim  Timer instance, e.g. TIM3.
 * @param mask OR-combination of MOTOR_PWM_CHANNEL_x (TIM_CCER_CCxE bits).
 */
static void pwmOutputsDisable(TIM_TypeDef *tim, uint32_t mask){
	tim->CCER &= ~mask;                // disable the channel outputs
	if ((tim->CCER & TIM_CCER_CCxE_MASK) == 0U){
		if (IS_TIM_BREAK_INSTANCE(tim))
			tim->BDTR &= ~TIM_BDTR_MOE;
	}
}

/**
 * @brief Enable the H-bridge.
 *
 * Enables the PWM outputs of both channels (direct register access, see
 * pwmOutputsEnable()) and drives the enable pins high. If both channels are
 * on the same timer, both are enabled with a single CCER write.
 * Calling Enable() while already running is harmless.
 */
void BTS7960::Enable(){

	TIM_TypeDef *ltim = _L_PWM.Timer->Instance;
	TIM_TypeDef *rtim = _R_PWM.Timer->Instance;

	if(ltim == rtim){
		// Both PWM channels on the same timer (TIM3 CH3/CH4 on this board)
		pwmOutputsEnable(ltim, _L_PWM.Channel | _R_PWM.Channel);
	}else{
		// PWM channels on different timers
		pwmOutputsEnable(ltim, _L_PWM.Channel);
		pwmOutputsEnable(rtim, _R_PWM.Channel);
	}
	// Activate both half-bridges
	HAL_GPIO_WritePin(_L_EN.GPIO_Port, _L_EN.GPIO_Pin, (GPIO_PinState)SET);
	HAL_GPIO_WritePin(_R_EN.GPIO_Port, _R_EN.GPIO_Pin, (GPIO_PinState)SET);
	running = 1;

}

/**
 * @brief Disable the H-bridge.
 *
 * Disables the PWM outputs of both channels (direct register access, see
 * pwmOutputsDisable()) and drives the enable pins low, which switches both
 * half-bridges off (outputs high impedance, motor coasts).
 */
void BTS7960::Disable(){

	TIM_TypeDef *ltim = _L_PWM.Timer->Instance;
	TIM_TypeDef *rtim = _R_PWM.Timer->Instance;

	if(ltim == rtim){
		// Both PWM channels on the same timer (TIM3 CH3/CH4 on this board)
		pwmOutputsDisable(ltim, _L_PWM.Channel | _R_PWM.Channel);
	}else{
		// PWM channels on different timers
		pwmOutputsDisable(ltim, _L_PWM.Channel);
		pwmOutputsDisable(rtim, _R_PWM.Channel);
	}

	// Deactivate both half-bridges
	HAL_GPIO_WritePin(_L_EN.GPIO_Port, _L_EN.GPIO_Pin, (GPIO_PinState)RESET);
	HAL_GPIO_WritePin(_R_EN.GPIO_Port, _R_EN.GPIO_Pin, (GPIO_PinState)RESET);
	running = 0;
}

/**
 * @brief Stop the motor while keeping the driver enabled.
 *
 * Sets both duty cycles to 0, so both motor terminals are pulled to the same
 * potential (low-side active -> braking). The active direction is kept, so
 * Update() can restart the motor in the same direction.
 */
void BTS7960::Stop(){

	*_L_PWM.value = 0;
	*_R_PWM.value = 0;

	initialised = 1;
	running = 1;
}

/**
 * @brief Write a new duty cycle to the active PWM channel.
 *
 * Only has an effect if a direction has been selected (TurnLeft/TurnRight/Stop)
 * and the driver is running (Enable/Stop).
 *
 * @param pwm Duty cycle 0 .. MOTOR_PWM_INPUT_RANGE-1 (0 .. 100 %).
 */
void BTS7960::Update(uint16_t pwm){
	if(active.value != nullptr && initialised && running){
		// Scale the frequency independent duty cycle to the timer period:
		// CCR = pwm * (ARR + 1) / MOTOR_PWM_INPUT_RANGE  (CCR > ARR means 100 %)
		uint32_t period = active.Timer->Instance->ARR + 1U;
		*active.value = (uint32_t)pwm * period / MOTOR_PWM_INPUT_RANGE;
	}
}
