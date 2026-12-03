/*
 * position_control.hpp
 *
 * @brief Outer position loop of the cascade position -> speed -> current.
 *
 * Runs in the speed PID cycle. Its output is the speed setpoint [rpm] for the
 * speed PID, limited per cycle by
 *  - the maximum speed (vmax): output range +-vmax; the integrator is clamped
 *    to it and does not integrate further while any limit holds the output
 *    back (conditional integration), so it cannot speed the motor up,
 *  - the acceleration / deceleration ramp: the speed magnitude rises by at most
 *    acc / rate and falls by at most dec / rate per cycle,
 *  - the braking distance: towards the target at most the speed from which
 *    the motor can still stop at the target with dec (including the distance
 *    travelled during the next cycle).
 * The target counts as reached as soon as the motor is inside
 * POSITION_TOLERANCE_REV or has passed the target, at any speed: the output 0
 * stops and brakes the motor at once (BTS7960::Stop(), PID integrators cleared),
 * so no integral part can drive it on. Control resumes beyond
 * POSITION_RELEASE_FACTOR * tolerance, or beyond POSITION_PASSED_RELEASE_REV if
 * the motor was stopped while moving (it slides on after the stop).
 *
 * Approach mode (approach speed > 0, off by default): towards the target the
 * speed never falls below the approach speed (no stall in the stick-slip range).
 *
 * Brake lead (> 0, off by default): the stop is triggered early, when the
 * remaining distance is within the tolerance plus a lead distance that grows
 * linearly with the measured speed towards the target (lead distance given
 * at POSITION_BRAKE_LEAD_REFERENCE_RPM), so the slide after braking ends at
 * the target.
 *
 * Positions are in motor revolutions, in the frame of the encoder (getRotations(),
 * telemetry "dist"); the returned speed is in the same frame (positive =
 * position increasing).
 */

#ifndef INC_POSITION_CONTROL_HPP_
#define INC_POSITION_CONTROL_HPP_

#include <stdbool.h>
#include "config.h"

/**
 * @brief Configure the position PID.
 * @param propGain     Proportional gain [rpm per revolution].
 * @param integralGain Integral gain [rpm per revolution and second].
 * @param derivGain    Derivative gain [rpm per revolution/second].
 * @param rateHz       Rate of positionControlStep() calls (speed PID cycle) [Hz].
 */
void positionControlInit(float propGain, float integralGain, float derivGain, float rateHz);

/** @brief Set new gains (state is kept). @return false if a gain is invalid. */
bool positionControlSetGains(float propGain, float integralGain, float derivGain);

/** @brief Set a new step rate [Hz] (speed PID period changed). */
void positionControlSetRate(float rateHz);

/** @brief Set the maximum speed [rpm] (> 0, limited to POSITION_SPEED_LIMIT_RPM). */
void positionControlSetMaxSpeed(float maxRpm);

/**
 * @brief Set the ramps [rpm/s] (values <= 0 or NaN are ignored).
 * @param accelerationRpmPerS Increase of the speed magnitude per second.
 * @param decelerationRpmPerS Decrease of the speed magnitude per second (also braking distance).
 */
void positionControlSetRamps(float accelerationRpmPerS, float decelerationRpmPerS);

/** @brief Set the target position [revolutions] (NaN is ignored); a new target starts a new approach. */
void positionControlSetTarget(float targetRev);

/**
 * @brief Set the approach speed [rpm] (approach mode); 0 = off.
 *        Limited to the maximum speed.
 */
void positionControlSetApproachSpeed(float speedRpm);

/**
 * @brief Set the brake lead distance [rev] at POSITION_BRAKE_LEAD_REFERENCE_RPM
 *        (brake trigger point = tolerance + lead * speed / reference speed);
 *        0 = stop at the target, negative or NaN = 0.
 */
void positionControlSetBrakeLead(float leadRev);

/**
 * @brief Restart the controller: clear the PID and start the ramp at the
 *        current speed [rpm] (call when position control is switched on).
 */
void positionControlReset(float speedRpm);

/**
 * @brief One controller step (speed PID cycle).
 * @param positionRev Measured position [revolutions].
 * @param measuredRpm Measured speed [rpm], same frame (brake trigger point).
 * @return Speed setpoint [rpm], 0 at the target.
 */
float positionControlStep(float positionRev, float measuredRpm);

/** @brief true while the target is reached (inside the tolerance). */
bool positionControlAtTarget(void);

#endif /* INC_POSITION_CONTROL_HPP_ */
