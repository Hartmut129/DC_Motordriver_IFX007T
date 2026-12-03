/*
 * current_control.cpp
 *
 * @brief Inner motor current loop (PI, 10 kHz). See current_control.hpp.
 */

#include "current_control.hpp"

#include "main.h"
#include "FastPID.hpp"
#include "BTS7960.hpp"

/// Output width of the current PI: unsigned 16 bit -> duty 0..32767 (BTS7960::Update input range).
#define CURRENT_DUTY_BITS 16
/// With target 0, readings below this value are raised to it so the duty always
/// decays to 0 (with cki 500: about 50000 duty counts/s = full duty in 0.65 s) [mA].
#define CURRENT_ZERO_DECAY_MA 100.0f

extern BTS7960 motor; ///< Motor driver (main.cpp).

static FastPID currentPid; ///< PI controller, current [mA] -> duty.

/* Written by the main loop, read by the DMA interrupt -> volatile. */
static volatile bool _loopEnabled = false;   ///< PI runs and writes the duty.
static volatile float _targetmA = 0.0f;      ///< Current target [mA].
static volatile float _limitmA = CURRENT_LIMIT_MA; ///< Current limit [mA].

void currentControlInit(float kp, float ki)
{
	// kd = 0: pure PI. Output range 0..32767 = duty 0..100 %.
	currentPid.configure(kp, ki, 0.0f, CURRENT_LOOP_HZ, CURRENT_DUTY_BITS, false);
}

bool currentControlSetGains(float kp, float ki)
{
	// Short lock: the 10 kHz interrupt must not run a step with half-updated gains
	NVIC_DisableIRQ(DMA1_Channel1_IRQn);
	bool ok = currentPid.setCoefficients(kp, ki, 0.0f, CURRENT_LOOP_HZ);
	NVIC_EnableIRQ(DMA1_Channel1_IRQn);
	return ok;
}

void currentControlSetTarget(float targetmA)
{
	// Only driving currents: 0 .. limit (also catches NaN by the comparisons)
	if (!(targetmA > 0.0f))
		targetmA = 0.0f;
	else if (targetmA > _limitmA)
		targetmA = _limitmA;
	_targetmA = targetmA;
}

void currentControlSetLimit(float limitmA)
{
	if (!(limitmA > 0.0f))
		limitmA = 0.0f;
	else if (limitmA > CURRENT_LIMIT_MA)
		limitmA = CURRENT_LIMIT_MA;
	_limitmA = limitmA;
	if (_targetmA > limitmA)
		_targetmA = limitmA;
}

void currentControlEnable(bool enable)
{
	if (enable && !_loopEnabled)
	{
		// Start from a cleared PI: no stored integrator from the last run
		NVIC_DisableIRQ(DMA1_Channel1_IRQn);
		currentPid.clear();
		_loopEnabled = true;
		NVIC_EnableIRQ(DMA1_Channel1_IRQn);
	}
	else if (!enable)
	{
		_loopEnabled = false;
	}
}

void currentControlStep(float measuredmA)
{
	if (!_loopEnabled)
		return;

	// With very short pulses the samples can only read too low (never outside a
	// pulse -> never too high), so the PI raises the duty until the pulse is long
	// enough. With target 0 such a reading of ~0 mA would freeze the duty (error
	// ~0, motor keeps turning slowly): then a minimum reading lets the duty decay.
	float feedbackmA = measuredmA;
	if (!(_targetmA > 0.0f) && feedbackmA < CURRENT_ZERO_DECAY_MA)
		feedbackmA = CURRENT_ZERO_DECAY_MA;
	float duty = currentPid.stepf(_targetmA, feedbackmA);
	motor.Update((uint16_t)duty);
}
