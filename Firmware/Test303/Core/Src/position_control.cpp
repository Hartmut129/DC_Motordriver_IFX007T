/*
 * position_control.cpp
 *
 * @brief Outer position loop (position -> speed setpoint). See position_control.hpp.
 */

#include "position_control.hpp"

#include <math.h>
#include "FastPID.hpp"

#define SECONDS_PER_MINUTE 60.0f
/// Factor 2 of the braking distance s = v^2 / (2 * a).
#define BRAKING_DISTANCE_FACTOR 2.0f
/// Output width for configure(); the range is replaced by +-maxRpm right after.
#define POSITION_OUTPUT_BITS 16

static FastPID positionPid;        ///< PID: position [rev] -> speed [rpm].
static float targetRev = 0.0f;     ///< Target position [revolutions].
static float maxSpeedRpm = POSITION_MAX_RPM_DEFAULT;      ///< Output limit (vmax) [rpm].
static float accelerationRpmPerS = POSITION_ACCEL_DEFAULT; ///< Ramp up [rpm/s].
static float decelerationRpmPerS = POSITION_DECEL_DEFAULT; ///< Ramp down and braking [rpm/s].
static float stepRateHz = 1.0f;    ///< Rate of positionControlStep() [Hz].
static float lastSpeedRpm = 0.0f;  ///< Output of the previous step (ramp reference) [rpm].
static bool atTarget = false;      ///< Target reached, output 0.
/// Reaction time of the speed loop [s], counted into the braking distance
/// (volatile: tunable at runtime over SWD).
static volatile float _brakingLagSeconds = POSITION_BRAKING_LAG_S;
static float positionPropGain = 0.0f;     ///< Kp [rpm/rev] (kept for rate changes).
static float positionIntegralGain = 0.0f; ///< Ki [rpm/(rev*s)].
static float positionDerivGain = 0.0f;    ///< Kd [rpm*s/rev].
/// Approach mode: minimum speed towards the target [rpm], 0 = off.
static float approachSpeedRpm = POSITION_APPROACH_RPM_DEFAULT;
/// Brake lead distance [rev] at POSITION_BRAKE_LEAD_REFERENCE_RPM (linear in the speed).
static float brakeLeadRev = POSITION_BRAKE_LEAD_REV_DEFAULT;
static float previousError = 0.0f; ///< Position error of the previous step (target passed detection).
static bool stoppedWhileMoving = false; ///< Target reached at speed (passed or braked in the window).

void positionControlInit(float propGain, float integralGain, float derivGain, float rateHz)
{
	stepRateHz = rateHz;
	positionPropGain = propGain;
	positionIntegralGain = integralGain;
	positionDerivGain = derivGain;
	positionPid.configure(propGain, integralGain, derivGain, rateHz, POSITION_OUTPUT_BITS, true);
	positionControlSetMaxSpeed(maxSpeedRpm);
}

bool positionControlSetGains(float propGain, float integralGain, float derivGain)
{
	bool ok = positionPid.setCoefficients(propGain, integralGain, derivGain, stepRateHz);
	if (ok)
	{
		positionPropGain = propGain;
		positionIntegralGain = integralGain;
		positionDerivGain = derivGain;
	}
	return ok;
}

void positionControlSetRate(float rateHz)
{
	stepRateHz = rateHz;
	// Reload the per-step gains for the new rate (Ki / rate, Kd * rate)
	positionPid.setCoefficients(positionPropGain, positionIntegralGain, positionDerivGain, rateHz);
}

void positionControlSetMaxSpeed(float maxRpm)
{
	// 1 .. POSITION_SPEED_LIMIT_RPM (FastPID needs minimum < maximum; also catches NaN)
	if (!(maxRpm >= 1.0f))
		maxRpm = 1.0f;
	else if (maxRpm > POSITION_SPEED_LIMIT_RPM)
		maxRpm = POSITION_SPEED_LIMIT_RPM;
	maxSpeedRpm = maxRpm;
	// Output and integrator limited to +-vmax
	positionPid.setOutputRange((int16_t)-maxRpm, (int16_t)maxRpm);
}

void positionControlSetRamps(float accelerationRpm, float decelerationRpm)
{
	if (accelerationRpm > 0.0f)
		accelerationRpmPerS = accelerationRpm;
	if (decelerationRpm > 0.0f)
		decelerationRpmPerS = decelerationRpm;
}

void positionControlSetTarget(float target)
{
	if (isnan(target))
		return;
	// A new target always starts a new approach (also inside the release distance)
	if (target != targetRev)
	{
		atTarget = false;
		previousError = 0.0f;
	}
	targetRev = target;
}

void positionControlSetApproachSpeed(float speedRpm)
{
	// 0 .. vmax; negative or NaN switches the approach mode off
	if (!(speedRpm > 0.0f))
		speedRpm = 0.0f;
	else if (speedRpm > maxSpeedRpm)
		speedRpm = maxSpeedRpm;
	approachSpeedRpm = speedRpm;
}

void positionControlSetBrakeLead(float leadRev)
{
	// Negative or NaN: no lead (stop at the target)
	if (!(leadRev > 0.0f))
		leadRev = 0.0f;
	brakeLeadRev = leadRev;
}

void positionControlReset(float speedRpm)
{
	positionPid.clear();
	// Ramp starts at the current speed (limited to vmax)
	if (speedRpm > maxSpeedRpm)
		speedRpm = maxSpeedRpm;
	else if (speedRpm < -maxSpeedRpm)
		speedRpm = -maxSpeedRpm;
	lastSpeedRpm = speedRpm;
	atTarget = false;
	previousError = 0.0f;
}

bool positionControlAtTarget(void)
{
	return atTarget;
}

/**
 * @brief Highest speed towards the target from which the motor can still stop
 *        at the target with the deceleration ramp, if it runs at this speed for
 *        one more step plus the speed loop reaction time first:
 *        d - v * (dt + lag) >= v^2 / (2 * a), solved for v.
 * @param distanceRev Remaining distance [revolutions] (>= 0).
 * @return Speed limit [rpm] (>= 0).
 */
static float brakingSpeedLimit(float distanceRev)
{
	float decelerationRevPerS2 = decelerationRpmPerS / SECONDS_PER_MINUTE;
	float stepSeconds = 1.0f / stepRateHz + _brakingLagSeconds; // time at the current speed before braking
	// Positive root of v^2 / (2a) + v * t - d = 0
	float speedRevPerS = decelerationRevPerS2 *
						 (sqrtf(stepSeconds * stepSeconds + BRAKING_DISTANCE_FACTOR * distanceRev / decelerationRevPerS2) -
						  stepSeconds);
	return speedRevPerS * SECONDS_PER_MINUTE;
}

float positionControlStep(float positionRev, float measuredRpm)
{
	float error = targetRev - positionRev;
	float distance = fabsf(error);
	float accelerationStep = accelerationRpmPerS / stepRateHz; // max speed increase per step
	float decelerationStep = decelerationRpmPerS / stepRateHz; // max speed decrease per step

	// Brake trigger point: tolerance + lead distance, which grows linearly with
	// the measured speed towards the target (moving away: no lead)
	float approachRpm = 0.0f;
	if (error > 0.0f && measuredRpm > 0.0f)
		approachRpm = measuredRpm;
	else if (error < 0.0f && measuredRpm < 0.0f)
		approachRpm = -measuredRpm;
	float triggerRev = POSITION_TOLERANCE_REV + brakeLeadRev * approachRpm / POSITION_BRAKE_LEAD_REFERENCE_RPM;

	// Target passed between two steps: sign change of the error
	bool passed = error * previousError < 0.0f;
	previousError = error;

	// Target reached as soon as the motor is inside the brake trigger point or
	// has passed the target, at any speed: the output 0 brakes the motor at once (main:
	// motor.Stop(), PID integrators cleared), so no integral part drives it on.
	// Left again beyond the release distance; after a stop while moving the
	// motor slides on, so the larger release distance applies then.
	if (atTarget)
	{
		float releaseRev = POSITION_TOLERANCE_REV * POSITION_RELEASE_FACTOR;
		if (stoppedWhileMoving)
			releaseRev = fmaxf(releaseRev, POSITION_PASSED_RELEASE_REV);
		if (distance > releaseRev)
			atTarget = false;
	}
	else if (distance <= triggerRev || passed)
	{
		atTarget = true;
		// Moving: passed, or the commanded speed was above what one ramp step removes
		stoppedWhileMoving = passed || fabsf(lastSpeedRpm) > decelerationStep;
	}
	if (atTarget)
	{
		positionPid.clear();
		lastSpeedRpm = 0.0f;
		return 0.0f;
	}

	// Ramp window around the last output: magnitude rises with the
	// acceleration ramp and falls with the deceleration ramp
	float lower;
	float upper;
	if (lastSpeedRpm > 0.0f)
	{
		upper = lastSpeedRpm + accelerationStep;
		lower = lastSpeedRpm - decelerationStep;
	}
	else if (lastSpeedRpm < 0.0f)
	{
		upper = lastSpeedRpm + decelerationStep;
		lower = lastSpeedRpm - accelerationStep;
	}
	else
	{
		upper = accelerationStep;
		lower = -accelerationStep;
	}

	// Braking distance: towards the target not faster than the motor can still
	// stop; the ramp has priority (never brake harder than the deceleration ramp)
	float brakingRpm = brakingSpeedLimit(distance);
	if (error > 0.0f && upper > brakingRpm)
		upper = fmaxf(brakingRpm, lower);
	else if (error < 0.0f && lower < -brakingRpm)
		lower = fminf(-brakingRpm, upper);

	float speedRpm = positionPid.stepfLimited(targetRev, positionRev, lower, upper);

	// Approach mode: never slower than the approach speed towards the target, so
	// the final approach does not stall in the stick-slip range (the braking
	// distance and the ramp are overruled here, reaching the target stops the motor)
	if (approachSpeedRpm > 0.0f)
	{
		if (error > 0.0f && speedRpm < approachSpeedRpm)
			speedRpm = approachSpeedRpm;
		else if (error < 0.0f && speedRpm > -approachSpeedRpm)
			speedRpm = -approachSpeedRpm;
	}
	lastSpeedRpm = speedRpm;
	return lastSpeedRpm;
}
