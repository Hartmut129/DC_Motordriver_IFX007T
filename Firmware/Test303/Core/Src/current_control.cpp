/*
 * current_control.cpp
 *
 * @brief Inner motor current loop (PI, 10 kHz). See current_control.hpp.
 */

#include "current_control.hpp"

#include "main.h"
#include "FastPID.h"
#include "BTS7960.h"

/// Output width of the current PI: unsigned 16 bit -> duty 0..32767 (BTS7960::Update input range).
#define CURRENT_DUTY_BITS 16

extern BTS7960 motor; ///< Motor driver (main.cpp).

static FastPID currentPid; ///< PI controller, current [mA] -> duty.

/* Written by the main loop, read by the DMA interrupt -> volatile. */
static volatile bool _loopEnabled = false;   ///< PI runs and writes the duty.
static volatile float _targetMa = 0.0f;      ///< Current target [mA].
static volatile float _limitMa = CURRENT_LIMIT_MA; ///< Current limit [mA].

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

void currentControlSetTarget(float targetMa)
{
	// Only driving currents: 0 .. limit (also catches NaN by the comparisons)
	if (!(targetMa > 0.0f))
		targetMa = 0.0f;
	if (targetMa > _limitMa)
		targetMa = _limitMa;
	_targetMa = targetMa;
}

void currentControlSetLimit(float limitMa)
{
	if (!(limitMa > 0.0f))
		limitMa = 0.0f;
	if (limitMa > CURRENT_LIMIT_MA)
		limitMa = CURRENT_LIMIT_MA;
	_limitMa = limitMa;
	if (_targetMa > limitMa)
		_targetMa = limitMa;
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

void currentControlStep(float measuredMa)
{
	if (!_loopEnabled)
		return;

	// The measurement is always used: with very short pulses the samples can
	// only read too low (never outside a pulse -> never too high), so the PI
	// raises the duty until the pulse is long enough. It cannot get stuck.
	float duty = currentPid.stepf(_targetMa, measuredMa);
	motor.Update((uint16_t)duty);
}
