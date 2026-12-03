/*
 * motor_rpm.h
 *
 *  Created on: Aug 15, 2025
 *      Author: Laptop
 *
 * @brief Speed (RPM) and travelled distance measurement of the motor.
 *
 * Two encoder types are supported, selected by a define in main.h:
 *  - ENCODER_AS5047: AS5047P absolute magnetic encoder read over SPI.
 *  - ENCODER_AB:     Incremental A/B quadrature encoder counted by TIM1 in
 *                    encoder mode.
 *
 * The update function (updateISR() or updateEncoderISR()) has to be called
 * periodically from a timer interrupt (TIM4). Speed is computed from the
 * position change between two calls and the known call period.
 */

#ifndef INC_MOTOR_RPM_H_
#define INC_MOTOR_RPM_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "stdint.h"
#include <stdbool.h>
#include "as5047p.h"

#define DEGREES_PER_TURN 360.0f                    ///< Angle of one revolution [deg].
#define TURNS_PER_DEGREE (1.0f / DEGREES_PER_TURN)  ///< Converts degrees to revolutions.
#ifdef ENCODER_AS5047
#define ENCODERPULSES  (uint32_t)16384 ///< AS5047P resolution: 14 bit = 16384 counts per revolution.
#endif
#ifdef ENCODER_AB
#define ENCODERPULSES  (float)2000.0f  ///< Counts per revolution of the A/B encoder (TIM1 encoder mode TI1 = 2x counting).
#endif



/**
 * @brief Measurement state of the motor/encoder.
 *
 * Fields with a leading underscore are written in the TIM4 ISR and read
 * from the main loop (volatile).
 */
 typedef struct  {
	as5047p_handle_t *encoder; ///< AS5047P handle, NULL when using the A/B encoder.
	volatile float _displacement; ///< Travelled distance in revolutions (signed, fractional).
	volatile int32_t _rpm;            ///< Current speed in revolutions per minute (signed).
	float currentAngle;        ///< Latest angle reading [deg] (AS5047P angle mode).
	float lastAngle;            ///< Angle reading of the previous call [deg].
	uint32_t currentCounts;    ///< Latest raw position (AS5047P count mode).
	uint32_t lastCounts;       ///< Raw position of the previous call.
	float updatePeriod;        ///< Time of one interrupt cycle [s].
}Motordata;

	/**
	 * @brief Initialise the RPM measurement.
	 * @param encoderhandle AS5047P handle, or NULL when the A/B encoder is used.
	 * @param timing        Period of the update interrupt in timer clock ticks
	 *                      (72 MHz), i.e. (PSC + 1) * (ARR + 1) of the update timer.
	 * @param motordata     Storage for the measurement state (must stay valid).
	 */
	void initMotorRPM(as5047p_handle_t*,int timing, Motordata* motordata);
	/** @brief Periodic update for the AS5047P encoder (raw counts). Call from timer ISR. */
	void updateISR(void);
	/** @brief Periodic update for the AS5047P encoder (angle in degrees). Alternative to updateISR(). */
	void updateAngleISR(void);
	/** @brief Periodic update for the A/B encoder (TIM1 encoder mode). Call from timer ISR. */
	void  updateEncoderISR(void);
	/** @brief Return the last measured speed in RPM (0 if not initialised). */
	int getRpm(void);
	/** @brief Return the number of completed revolutions (integer part of displacement). */
	int64_t getFullRotations(void);
	/** @brief Set the current AS5047P position as zero position (no effect with the A/B encoder). */
	void setZero(void);
	/** @brief Return the travelled distance in revolutions (with fraction). */
	float getRotations(void);

/* ---------------------------------------------------------------------------
 * Adaptive speed sampling (A/B encoder)
 *
 * The speed is the sum of the encoder counts over a sliding window of
 * N update ticks (TIM4, ~5 ms each). Once per PID cycle adaptSpeedSampling()
 * adjusts N and the PID period:
 *  - fewer than SPEED_COUNTS_MIN counts in the window: double N (up to half
 *    the PID period); if N is already at that limit, double the PID period
 *  - more than SPEED_COUNTS_MAX counts: halve N
 *  - PID period more than SPEED_PID_WINDOW_RATIO times the window: halve the
 *    PID period (not in the same cycle in which it was increased)
 *  - no counts at all (motor stopped, e.g. at start-up): nothing is lengthened
 *  - control inactive (setpoint 0): back to nominal (1 tick, shortest period),
 *    so the next start always begins with fast sampling
 * ------------------------------------------------------------------------- */
#define SPEED_COUNTS_MIN        50U   ///< Below this count per window the window is lengthened.
#define SPEED_COUNTS_MAX        1500U ///< Above this count per window the window is shortened.
#define SPEED_RING_SIZE         32U   ///< Count history length (power of 2); window max = SPEED_RING_SIZE-1 ticks.
#define SPEED_PID_PERIOD_MIN_MS 40U   ///< Shortest (nominal) PID period [ms].
/// Longest PID period [ms] (window max = half of it). 40 ms = no extension:
/// with the inner current loop the speed loop has to stay fast at low speed to
/// catch stick-slip (at 100 rpm a 20 ms window still holds ~65 encoder counts).
#define SPEED_PID_PERIOD_MAX_MS 40U
#define SPEED_PID_WINDOW_RATIO  3U    ///< PID period is shortened when it exceeds this multiple of the window.

/* ---------------------------------------------------------------------------
 * Edge timing at low speed (A/B encoder)
 *
 * Below EDGE_MODE_ENTER_RPM the speed is taken from the time between encoder
 * edges instead of the counts per window: an EXTI interrupt on encoder A
 * (PA8, both edges, in parallel to TIM1) stores a DWT cycle counter time stamp
 * per edge. Speed = 2 counts / time over the last 2 edges (one full A period,
 * independent of the A duty cycle). If more time has passed since the last
 * edge than one count period, that time is used (speed falls immediately when
 * the motor slows down). No edge for EDGE_TIMEOUT_MS -> speed 0.
 * Above EDGE_MODE_EXIT_RPM the EXTI interrupt is switched off (edge rate).
 * ------------------------------------------------------------------------- */
#define EDGE_TIMEOUT_MS       250U  ///< No encoder edge for this time -> speed 0.
#define EDGE_MODE_ENTER_RPM   400   ///< Below this window speed [rpm] use edge timing.
#define EDGE_MODE_EXIT_RPM    600   ///< Above this window speed [rpm] use window counting.
#define EDGE_EXTI_LINE        8U    ///< EXTI line of encoder A (PA8).

	/**
	 * @brief Encoder A edge interrupt work (time stamp). Called from EXTI9_5_IRQHandler().
	 */
	void encoderEdgeInterrupt(void);

	/**
	 * @brief Adapt speed window and PID period to the current speed.
	 * Call once per PID cycle (A/B encoder; returns the period unchanged otherwise).
	 * @param pidPeriodms   Current PID period [ms].
	 * @param controlActive false while the speed setpoint is 0 (resets to nominal).
	 * @return PID period to use from now on [ms].
	 */
	uint32_t adaptSpeedSampling(uint32_t pidPeriodms, bool controlActive);
	/** @brief Current speed window length [ms] (for diagnostics). */
	uint32_t getSpeedWindowms(void);



#ifdef __cplusplus
}
#endif


#endif /* INC_MOTOR_RPM_H_ */
