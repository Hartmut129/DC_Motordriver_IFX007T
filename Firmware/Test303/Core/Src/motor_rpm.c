/*
 * motor_rpm.cpp
 *
 *  Created on: Aug 15, 2025
 *      Author: Laptop
 *
 * @brief Speed (RPM) and distance measurement of the motor based on either an
 *        AS5047P absolute encoder or an incremental A/B encoder.
 *        See motor_rpm.h for an overview.
 */

#include "motor_rpm.h"
#include <stdbool.h>
#include <math.h>
#include "usbd_cdc_if.h"

/// Measurement state, set by initMotorRPM(). All functions of this module work on it.
Motordata *motorData = NULL;
#define SECONDS_PER_MINUTE 60.0f
#define MILLISECONDS_PER_SECOND 1000.0f
#define SPEED_RING_MASK (SPEED_RING_SIZE - 1U)
#define QUARTERS_PER_TURN 4U                    ///< Zero crossing detection: first / last quarter of a turn.
#define WINDOW_PARTS_PER_PID_PERIOD 2.0f        ///< Speed window at most 1/2 of the PID period.
#define ADAPT_STEP_FACTOR 2U                    ///< Window / PID period are doubled or halved per step.
#define ENCODER_COUNTER_MASK 0xFFFFU            ///< TIM1 is a 16 bit counter.
#define ENCODER_COUNTER_RANGE 0x10000           ///< Number of TIM1 counter values (2^16).
#define ENCODER_COUNTER_HALF (ENCODER_COUNTER_RANGE / 2) ///< Larger changes per tick are counter overflows.
#define EXTI_LINES_PER_EXTICR 4U                ///< SYSCFG_EXTICRx registers hold 4 EXTI lines each.

/* Sliding speed window (A/B encoder). Written in the TIM4 ISR and, with the
 * TIM4 interrupt disabled, in setSpeedWindow() -> volatile. */
static volatile int16_t _speedRing[SPEED_RING_SIZE]; ///< Count change of the last update ticks.
static volatile uint8_t _speedRingIndex = 0;         ///< Next slot to write in _speedRing.
static volatile uint8_t _speedWindowTicks = 1;       ///< Window length N [update ticks].
static volatile int32_t _speedWindowSum = 0;         ///< Sum of the newest N entries of _speedRing.
static volatile float _speedRpmFactor = 0.0f;        ///< rpm per count in the window: 60 / (ENCODERPULSES * N * updatePeriod).

/**
 * @brief Set a new window length and rebuild sum and scaling factor.
 * Runs with the TIM4 interrupt disabled so the ISR never sees a half update.
 */
static void setSpeedWindow(uint8_t ticks)
{
	NVIC_DisableIRQ(TIM4_IRQn);
	int32_t sum = 0;
	// Sum of the newest 'ticks' entries (the newest is just before the write index)
	for (uint8_t age = 1; age <= ticks; age++)
		sum += _speedRing[(uint8_t)(_speedRingIndex - age) & SPEED_RING_MASK];
	_speedWindowSum = sum;
	_speedWindowTicks = ticks;
	_speedRpmFactor = SECONDS_PER_MINUTE / ((float)ENCODERPULSES * (float)ticks * motorData->updatePeriod);
	NVIC_EnableIRQ(TIM4_IRQn);
}

/* Median filter of the speed (all encoder types). Used only in the update ISR
 * and in initMotorRPM() before the interrupt runs. */
static int32_t medianRing[SPEED_MEDIAN_SAMPLES]; ///< Last unfiltered speed values [rpm].
static uint8_t medianIndex = 0;                   ///< Next slot to write in medianRing.

/** @brief Store a new unfiltered speed and return the median of the last SPEED_MEDIAN_SAMPLES values [rpm]. */
static int32_t medianSpeed(int32_t rawRpm)
{
	medianRing[medianIndex] = rawRpm;
	medianIndex++;
	if (medianIndex >= SPEED_MEDIAN_SAMPLES)
		medianIndex = 0;

	// Insertion sort of a copy (few values); the middle element is the median
	int32_t sorted[SPEED_MEDIAN_SAMPLES];
	for (uint8_t index = 0; index < SPEED_MEDIAN_SAMPLES; index++)
	{
		int32_t value = medianRing[index];
		uint8_t position = index;
		// Shift larger values one place up until the insert position is free
		while (position > 0U && sorted[position - 1U] > value)
		{
			sorted[position] = sorted[position - 1U];
			position--;
		}
		sorted[position] = value;
	}
	return sorted[SPEED_MEDIAN_SAMPLES / 2U];
}

/* Edge timing (A/B encoder, low speed). Written in the EXTI ISR, read in the
 * TIM4 ISR; both run at priority 0 and never preempt each other. */
#define EDGE_EXTI_MASK (1UL << EDGE_EXTI_LINE)
#define EDGE_STAMPS_NEEDED 3U ///< Time stamps for one full A period (2 counts).
#define EDGE_COUNTS_PER_PERIOD 2.0f ///< Encoder counts between the newest and the oldest stamp.
static volatile uint32_t _edgeNewest = 0; ///< DWT time stamp of the last edge.
static volatile uint32_t _edgeMiddle = 0; ///< Time stamp one edge before.
static volatile uint32_t _edgeOldest = 0; ///< Time stamp two edges before.
static volatile uint8_t _edgeStamps = 0;  ///< Valid stamps since edge timing was enabled (max EDGE_STAMPS_NEEDED).
static volatile bool _edgeMode = false;   ///< Speed from edge timing (true) or window counting (false).

/** @brief Enable / disable the encoder A edge interrupt (edge timing). */
static void setEdgeMode(bool enable)
{
	if (enable)
	{
		_edgeStamps = 0;              // old stamps are not valid anymore
		EXTI->PR = EDGE_EXTI_MASK;    // drop a pending edge
		EXTI->IMR |= EDGE_EXTI_MASK;
	}
	else
	{
		EXTI->IMR &= ~EDGE_EXTI_MASK;
	}
	_edgeMode = enable;
}

/**
 * @brief Speed from encoder edge timing [rpm, magnitude].
 *
 * Cycles per count from the last full A period (2 counts); if the time since
 * the last edge is longer, the motor is slowing down and that time is used.
 * No edge for EDGE_TIMEOUT_MS -> 0.
 */
static float edgeSpeed(void)
{
	uint32_t sinceLast = DWT->CYCCNT - _edgeNewest; // wrap-around safe (unsigned)
	uint32_t timeoutCycles = SystemCoreClock / (uint32_t)MILLISECONDS_PER_SECOND * EDGE_TIMEOUT_MS;
	if (_edgeStamps == 0U || sinceLast > timeoutCycles)
		return 0.0f;

	// Cycles per encoder count: measured over 2 counts, or only the elapsed time
	// as an upper bound while fewer stamps are available
	float countCycles = (float)sinceLast;
	if (_edgeStamps >= EDGE_STAMPS_NEEDED)
	{
		float measured = (float)(_edgeNewest - _edgeOldest) / EDGE_COUNTS_PER_PERIOD;
		if (measured > countCycles)
			countCycles = measured;
	}
	// rpm = counts per minute / counts per revolution
	return SECONDS_PER_MINUTE * (float)SystemCoreClock / ((float)ENCODERPULSES * countCycles);
}

void encoderEdgeInterrupt(void)
{
	uint32_t now = DWT->CYCCNT;
	EXTI->PR = EDGE_EXTI_MASK; // clear the pending bit (write 1)
	_edgeOldest = _edgeMiddle;
	_edgeMiddle = _edgeNewest;
	_edgeNewest = now;
	if (_edgeStamps < EDGE_STAMPS_NEEDED)
		_edgeStamps++;
}

//_________________________________________________________________________________________________________
/// @brief Initialise the RPM measurement.
///
/// Stores the state pointer, resets distance and speed and, if an AS5047P
/// handle is given, configures the encoder and reads the start position so the
/// first update does not produce a jump. Finally the period of the update
/// interrupt is computed from the timer ticks (timer clock 72 MHz).
///
/// @param encoderhandle AS5047P handle, or NULL when the A/B encoder is used.
/// @param timing        Interrupt period in timer clock ticks (72 MHz).
/// @param motordata     Storage for the measurement state (must stay valid).
void initMotorRPM(as5047p_handle_t *encoderhandle, int timing, Motordata *motordata)
{

	if (motordata)
	{
		motorData = motordata;

		// Configure SETTINGS1 and SETTINGS2.

		float startAngle = 0;
		uint16_t startPosition = 0;
		motorData->_displacement = 0;
		motorData->_rpm = 0;
		motorData->encoder = NULL;

		// Median filter: start from standstill
		for (uint8_t index = 0; index < SPEED_MEDIAN_SAMPLES; index++)
			medianRing[index] = 0;
		medianIndex = 0;

		// Interrupt period [s] = timer ticks / 72 MHz
		motorData->updatePeriod = (float)timing / (float)SystemCoreClock;

		// Speed window: empty history, shortest window (1 tick)
		for (uint8_t index = 0; index < SPEED_RING_SIZE; index++)
			_speedRing[index] = 0;
		_speedRingIndex = 0;
		setSpeedWindow(1);


		if (encoderhandle)
		{
			motorData->encoder = encoderhandle;
			// SETTINGS1 = 0b00100101, SETTINGS2 = 0 (see AS5047P datasheet)
			as5047p_config(motorData->encoder, AS5047P_SETTINGS1_VALUE, AS5047P_SETTINGS2_VALUE);
			// Read the start position as reference for the first delta calculation
			as5047p_get_angle(motorData->encoder, without_daec, &startAngle);
			as5047p_get_position(motorData->encoder, without_daec, &startPosition);
			motorData->currentCounts = startPosition;
			motorData->lastCounts = startPosition;
			motorData->currentAngle = startAngle;
			motorData->lastAngle = startAngle;
		}
		else
		{
			// Edge timing for the A/B encoder: DWT cycle counter as time base
			CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
			DWT->CYCCNT = 0;
			DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
			// EXTI8 = PA8 (encoder A, also TIM1_CH1), both edges, enabled by the TIM4 ISR at low speed
			SYSCFG->EXTICR[EDGE_EXTI_LINE / EXTI_LINES_PER_EXTICR] &= ~SYSCFG_EXTICR3_EXTI8; // port A
			EXTI->RTSR |= EDGE_EXTI_MASK;
			EXTI->FTSR |= EDGE_EXTI_MASK;
			setEdgeMode(false);
			HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
			HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
		}
	}
}
//_________________________________________________________________________________________________________

//_________________________________________________________________________________________________________
/// @brief Periodic speed/distance update for the AS5047P using raw counts.
///
/// Must be called with a constant period (updatePeriod) from the timer ISR.
/// Reads the raw 14-bit position, computes the signed count difference to the
/// previous call (taking the wrap-around at 0/16383 into account), and updates
/// displacement [revolutions] and rpm.
///
/// Limitation: the motor must turn less than a quarter revolution between two
/// calls (zero crossing detection uses the first/last quarter), otherwise the
/// direction cannot be determined unambiguously (aliasing).
/// At 5 ms update period this is 3000 rpm at the encoder.
void updateISR(void)
{

	uint8_t zeroCrossing = 0;
	int32_t countChange = 0; // signed position change since last call
	uint16_t position = 0;

	if (!motorData || !motorData->encoder)
		return;

	int8_t error = as5047p_get_position(motorData->encoder, without_daec, &position);
	if (error == 0)
	{
		motorData->currentCounts = position;

		//-------------------------------Detect Encoder Zerocrossing-------------------------------------------------------
		// A zero crossing is assumed if the position jumps between the first and
		// the last quarter of a revolution.
		if ((motorData->currentCounts < (ENCODERPULSES / QUARTERS_PER_TURN)) &&
			(motorData->lastCounts > (ENCODERPULSES - (ENCODERPULSES / QUARTERS_PER_TURN))))
		{ // Positive crosssing zero
			// motor direction is inverted in gearbox therefor  clockwise countdirection is negative

			// motorData->displacement++;      //full rotations are used to calculate the distance travelled
			zeroCrossing = 1;
		}
		else if (motorData->currentCounts > (ENCODERPULSES - ENCODERPULSES / QUARTERS_PER_TURN) &&
				 (motorData->lastCounts < ENCODERPULSES / QUARTERS_PER_TURN))
		{ // negative crossing zero

			// motorData->displacement--;
			zeroCrossing = 1;
		}
		// everything else should not be crossing zero;
		// only if rpm is too high to process at least two samples per revolution there might be a zeroCrossing
		// as the nyquist theorem states this causes aliasing and will result in a lower speed to be calculated

		// there are four cases wich have to be taken care off
		//  1: rotating clockwise, the encodercount increases between calls;
		//  2: rotating counterclockwise, the encodercount decreases between calls;
		//  3: Clockwise zero crossing, counts are increasing, but got reset due to full rotation;
		//  4: Counterclockwise zero crossing, counts are decreasing but got set to maximum encoder counts due to full rotation;

		// Case 1:
		if ((motorData->currentCounts > motorData->lastCounts) && !zeroCrossing)
		{
			countChange = (motorData->currentCounts - motorData->lastCounts); // gives  positive counts

			// Case 2:
		}
		else if ((motorData->currentCounts < motorData->lastCounts) && !zeroCrossing)
		{
			countChange = motorData->currentCounts - motorData->lastCounts; // gives negative counts

			// Case 3:
		}
		else if ((motorData->currentCounts < motorData->lastCounts) && zeroCrossing)
		{
			countChange = ((motorData->currentCounts + ENCODERPULSES) - motorData->lastCounts); // gives  positive counts

			// Case 4:
		}
		else if ((motorData->currentCounts > motorData->lastCounts) && zeroCrossing)
		{
			countChange = (motorData->currentCounts - (motorData->lastCounts + ENCODERPULSES));
		}
		// equal counts: no movement, countChange stays 0
		if ((countChange >= -AS5047P_NOISE_COUNTS) && (countChange <= AS5047P_NOISE_COUNTS))
		{ // ignore small changes to reduce noise
			countChange = 0;
		}

		motorData->lastCounts = motorData->currentCounts;
		// distance [rev] += counts / counts-per-revolution
		motorData->_displacement += (float)countChange * (float)(1.0 / ENCODERPULSES);
		// rpm = revolutions per interrupt period * 60 s / period [s]
		motorData->_rpm = medianSpeed((int32_t)(((float)countChange / (float)ENCODERPULSES * SECONDS_PER_MINUTE) / motorData->updatePeriod));
	}
}
//_________________________________________________________________________________________________________

//_________________________________________________________________________________________________________
/// @brief Periodic speed/distance update for the AS5047P using the angle in degrees.
///
/// Alternative to updateISR() (currently not called). Works like updateISR()
/// but on the angle value [0..360) instead of raw counts. Angle changes below
/// 0.5 deg are treated as noise (standstill, rpm = 0).
void updateAngleISR(void)
{

	if (!motorData || !motorData->encoder)
		return;

	int8_t error = as5047p_get_angle(motorData->encoder, without_daec, &motorData->currentAngle);
	if (error == 0)
	{
		uint8_t zeroCrossing = 0;
		float angleChange = 0; // signed angle change since last call [deg]
		// Zero crossing: jump between the last and the first quarter of a revolution.
		// The full revolution is contained in angleChange (cases 3/4), so the
		// displacement is not changed here.
		if (motorData->lastAngle > DEGREES_PER_TURN - DEGREES_PER_TURN / QUARTERS_PER_TURN &&
			motorData->currentAngle < DEGREES_PER_TURN / QUARTERS_PER_TURN)
		{ // positive zero crossing
			zeroCrossing = 1;
		}
		else if (motorData->lastAngle < DEGREES_PER_TURN / QUARTERS_PER_TURN &&
				 motorData->currentAngle > DEGREES_PER_TURN - DEGREES_PER_TURN / QUARTERS_PER_TURN)
		{ // negative zero crossing
			zeroCrossing = 1;
		}

		// everything else should not be crossing zero;
		// only if rpm is too high to process at least two samples per revolution there might be a zeroCrossing
		// as the nyquist theorem states this causes aliasing and will result in a lower speed to be calculated

		// there are four cases wich have to be taken care off
		//  1: rotating clockwise, the encodercount increases between calls;
		//  2: rotating counterclockwise, the encodercount decreases between calls;
		//  3: Clockwise zero crossing, counts are increasing, but got reset due to full rotation;
		//  4: Counterclockwise zero crossing, counts are decreasing but got set to maximum encoder counts due to full rotation;

		// Case 1:
		if ((motorData->currentAngle > motorData->lastAngle) && !zeroCrossing)
		{
			angleChange = (motorData->currentAngle - motorData->lastAngle); // gives  positive counts

			// Case 2:
		}
		else if ((motorData->currentAngle < motorData->lastAngle) && !zeroCrossing)
		{
			angleChange = motorData->currentAngle - motorData->lastAngle; // gives negative counts

			// Case 3:
		}
		else if ((motorData->currentAngle < motorData->lastAngle) && zeroCrossing)
		{
			angleChange = ((motorData->currentAngle + DEGREES_PER_TURN) - motorData->lastAngle);

			// Case 4:
		}
		else if ((motorData->currentAngle > motorData->lastAngle) && zeroCrossing)
		{
			angleChange = (motorData->currentAngle - (motorData->lastAngle + DEGREES_PER_TURN));
		}

		// Ignore changes below 0.5 deg (noise / standstill)
		if (angleChange < ANGLE_NOISE_DEG && angleChange > -ANGLE_NOISE_DEG)
			angleChange = 0;
		motorData->_rpm = medianSpeed((int32_t)((angleChange * TURNS_PER_DEGREE * SECONDS_PER_MINUTE) / motorData->updatePeriod));

		motorData->_displacement += angleChange * TURNS_PER_DEGREE; // angles as fraction of revolution
		motorData->lastAngle = motorData->currentAngle;
	}
}
//_________________________________________________________________________________________________________

//_________________________________________________________________________________________________________
/// @brief Periodic speed/distance update for the incremental A/B encoder.
///
void updateEncoderISR(void)
{
	/*
	 * Code for incrementalencodermode based rpm calculations
	 */
	static uint32_t lastCounterValue = 0;
	if (motorData)
	{
		// register access is 32bit anyway so keep it; mask to the 16 bit counter
		// (bit 31 = UIFCPY if UIFREMAP is ever enabled in TIM1->CR1)
		uint32_t counterValue = TIM1->CNT & ENCODER_COUNTER_MASK;
		/*
			TIM1 is a 16 bit counter (0..0xFFFF), so the raw difference is in
			-0xFFFF..+0xFFFF. A change larger than half the counter range can
			only be an overflow (valid for < 32768 counts per period):
			  up counting   0xFFFF -> 0 : old close to 0xFFFF, new close to 0
			                              -> large negative diff, add 0x10000
			  down counting 0 -> 0xFFFF : old close to 0, new close to 0xFFFF
			                              -> large positive diff, subtract 0x10000
		*/
		int32_t delta = (int32_t)counterValue - (int32_t)lastCounterValue;
		if (delta < -ENCODER_COUNTER_HALF)
			delta += ENCODER_COUNTER_RANGE;	// overflow while counting up
		else if (delta >= ENCODER_COUNTER_HALF)
			delta -= ENCODER_COUNTER_RANGE;	// underflow while counting down
		lastCounterValue = counterValue;
		counter += delta;

		// Sliding window over the newest N ticks: add the new change, drop the
		// one that leaves the window (N < SPEED_RING_SIZE, so it is still stored)
		uint8_t index = _speedRingIndex;
		_speedWindowSum += delta - _speedRing[(uint8_t)(index - _speedWindowTicks) & SPEED_RING_MASK];
		_speedRing[index] = (int16_t)delta;
		_speedRingIndex = (index + 1U) & SPEED_RING_MASK;

		int32_t windowRpm = (int32_t)((float)_speedWindowSum * _speedRpmFactor);

		// Low speed: edge timing (fine resolution), high speed: window counting.
		// Hysteresis between EDGE_MODE_ENTER_RPM and EDGE_MODE_EXIT_RPM.
		int32_t windowMagnitude = windowRpm;
		if (windowMagnitude < 0)
			windowMagnitude = -windowMagnitude;
		if (!_edgeMode && windowMagnitude < EDGE_MODE_ENTER_RPM)
			setEdgeMode(true);
		else if (_edgeMode && windowMagnitude > EDGE_MODE_EXIT_RPM)
			setEdgeMode(false);

		int32_t rawRpm = windowRpm;
		if (_edgeMode)
		{
			// Magnitude from the edge times, sign from the TIM1 counting direction
			rawRpm = (int32_t)edgeSpeed();
			if (TIM1->CR1 & TIM_CR1_DIR)
				rawRpm = -rawRpm; // counting down
		}
		// Median of the last samples removes single spikes (e.g. edge jitter at standstill)
		motorData->_rpm = medianSpeed(rawRpm);
		motorData->_displacement = (float)counter * (1.0f / ENCODERPULSES);
	}
}
//_________________________________________________________________________________________________________

//_________________________________________________________________________________________________________
/// @brief Adapt speed window and PID period to the current speed (see motor_rpm.h).
uint32_t adaptSpeedSampling(uint32_t pidPeriodms, bool controlActive)
{
	if (!motorData || motorData->encoder)
		return pidPeriodms; // only for the A/B encoder

	// No speed control running: back to nominal so the next start reacts fast
	if (!controlActive)
	{
		if (_speedWindowTicks != 1U)
			setSpeedWindow(1U);
		return SPEED_PID_PERIOD_MIN_MS;
	}

	float tickms = motorData->updatePeriod * MILLISECONDS_PER_SECOND;
	int32_t sum = _speedWindowSum;
	// counts in the window, either direction
	uint32_t counts;
	if (sum < 0)
		counts = (uint32_t)(-sum);
	else
		counts = (uint32_t)sum;
	uint32_t ticks = _speedWindowTicks;
	bool periodIncreased = false;

	// Longest window allowed by the PID period: half of it, limited by the history length
	uint32_t maxTicks = (uint32_t)((float)pidPeriodms / WINDOW_PARTS_PER_PID_PERIOD / tickms);
	if (maxTicks > SPEED_RING_SIZE - 1U)
		maxTicks = SPEED_RING_SIZE - 1U;
	else if (maxTicks < 1U)
		maxTicks = 1U;

	if (counts > 0U && counts < SPEED_COUNTS_MIN)
	{
		// Too few counts while turning: longer window, or longer PID period if the
		// window is at its limit. 0 counts = motor stopped: keep fast sampling.
		if (ticks < maxTicks)
		{
			ticks *= ADAPT_STEP_FACTOR;
			if (ticks > maxTicks)
				ticks = maxTicks;
		}
		else if (pidPeriodms < SPEED_PID_PERIOD_MAX_MS)
		{
			pidPeriodms *= ADAPT_STEP_FACTOR;
			periodIncreased = true;
		}
	}
	else if (counts > SPEED_COUNTS_MAX && ticks > 1U)
	{
		ticks /= ADAPT_STEP_FACTOR; // too many counts: shorter window, faster reaction
	}

	// PID period much longer than the window: shorten it again (towards nominal)
	if (!periodIncreased && pidPeriodms > SPEED_PID_PERIOD_MIN_MS &&
		(float)pidPeriodms > (float)SPEED_PID_WINDOW_RATIO * (float)ticks * tickms)
	{
		pidPeriodms /= ADAPT_STEP_FACTOR;
		if (pidPeriodms < SPEED_PID_PERIOD_MIN_MS)
			pidPeriodms = SPEED_PID_PERIOD_MIN_MS;
		// keep the window within half of the new period
		uint32_t limit = (uint32_t)((float)pidPeriodms / WINDOW_PARTS_PER_PID_PERIOD / tickms);
		if (limit < 1U)
			limit = 1U;
		if (ticks > limit)
			ticks = limit;
	}

	if (ticks != _speedWindowTicks)
		setSpeedWindow((uint8_t)ticks);
	return pidPeriodms;
}

uint32_t getSpeedWindowms(void)
{
	if (!motorData)
		return 0;
	return (uint32_t)lroundf((float)_speedWindowTicks * motorData->updatePeriod * MILLISECONDS_PER_SECOND);
}
//_________________________________________________________________________________________________________

//_________________________________________________________________________________________________________
/// @brief Get the last measured motor speed.
///
/// @return Speed in revolutions per minute (signed), 0 if not initialised.
int getRpm(void)
{
	if (motorData)
		return motorData->_rpm;
	else
		return 0;
}
//_________________________________________________________________________________________________________

//_________________________________________________________________________________________________________
/// @brief Get the number of completed revolutions.
///
/// @return Integer part of the travelled distance in revolutions, 0 if not initialised.
int64_t getFullRotations(void)
{
	if (motorData)
		return (int64_t)motorData->_displacement;
	else
		return 0;
}
//_________________________________________________________________________________________________________

//_________________________________________________________________________________________________________
/// @brief Set the current position of the AS5047P as zero position.
///
/// Only meaningful with the AS5047P encoder; does nothing with the A/B encoder.
/// The zero offset is first cleared, then the current raw position is read and
/// written as new zero position. The TIM4 update interrupt (which also uses
/// the SPI bus) is blocked meanwhile, and the reference values of the speed
/// calculation are moved to the new zero so no speed spike occurs.
/// The zero position is stored in volatile sensor registers (lost on power off).
void setZero(void)
{
	if (!motorData || !motorData->encoder)
		return;

	uint16_t position = 0;
	float angle = 0;

	NVIC_DisableIRQ(TIM4_IRQn);
	as5047p_set_zero(motorData->encoder, 0); // clear old offset -> raw position
	if (as5047p_get_position(motorData->encoder, without_daec, &position) == 0)
	{
		as5047p_set_zero(motorData->encoder, position);
	}
	// New reference for the next update (no jump in rpm/displacement)
	if (as5047p_get_position(motorData->encoder, without_daec, &position) == 0)
	{
		motorData->currentCounts = position;
		motorData->lastCounts = position;
	}
	if (as5047p_get_angle(motorData->encoder, without_daec, &angle) == 0)
	{
		motorData->currentAngle = angle;
		motorData->lastAngle = angle;
	}
	NVIC_EnableIRQ(TIM4_IRQn);
}
//_________________________________________________________________________________________________________

//_________________________________________________________________________________________________________
/// @brief Get the travelled distance.
///
/// @return Distance in revolutions including the fractional part, 0 if not initialised.
float getRotations(void)
{
	if (motorData)
		return motorData->_displacement;
	else
		return 0;
}
//_________________________________________________________________________________________________________
