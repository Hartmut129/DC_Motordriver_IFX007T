/*
 * telemetry.h
 *
 * @brief Measured values on request over USB: one-shot or continuous streams.
 *
 * Every topic is sampled where its value is calculated (no own timing):
 *   amp      motor current [A]         current interrupt, every PWM period (10 kHz)
 *   volt     battery voltage [V]       injected ADC interrupt (1 kHz)
 *   rpm      motor speed [rpm], int    TIM4 speed interrupt (~200 Hz)
 *   dist     distance [revolutions]    TIM4 speed interrupt (~200 Hz)
 *   y        current target [mA], int  speed PID cycle (25 Hz)
 *   setpoint speed setpoint [rpm], int speed PID cycle
 *   ts       speed window [ms], int    speed PID cycle
 *   tp       speed PID period [ms], int speed PID cycle
 *
 * Request (rate in Hz): 0 = one-shot (the next calculated value),
 * > 0 = stream, < 0 = stop the stream. A stream sends every N-th calculation,
 * N = round(calculation rate / requested rate) >= 1, so the actual rate is the
 * calculation rate divided by an integer (never faster than the calculation).
 * Stream values of amp, volt and rpm are the mean over the N calculations,
 * the other topics send the latest value.
 *
 * Output: one line per value, "<key>:<value>\n", e.g. "amp:1.234".
 *
 * Data path: the producer (interrupt or main loop) calls telemetrySample(); the
 * values go into a ring buffer per topic (one producer per topic, lock-free),
 * telemetrySend() in the main loop formats and sends them.
 */

#ifndef INC_TELEMETRY_H_
#define INC_TELEMETRY_H_

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/// Request value that stops a stream (any negative rate does).
#define TELEMETRY_STOP (-1.0f)
/// Request value for a one-shot value.
#define TELEMETRY_ONE_SHOT 0.0f

/// Topics that can be requested (see the table above).
typedef enum
{
	TELEMETRY_CURRENT,
	TELEMETRY_VOLTAGE,
	TELEMETRY_SPEED,
	TELEMETRY_DISTANCE,
	TELEMETRY_TARGET,
	TELEMETRY_SETPOINT,
	TELEMETRY_WINDOW,
	TELEMETRY_PERIOD,
	TELEMETRY_TOPIC_COUNT ///< Number of topics (not a topic).
} TelemetryTopic;

/// Send function for the output (e.g. vcp_send); returns < 0 if the data does not fit.
typedef int (*TelemetrySendFunction)(const uint8_t *data, uint16_t length);

/**
 * @brief Set the rate at which a topic's value is calculated [Hz].
 *        Must be set before a stream is requested; a running stream keeps its
 *        requested rate (the divider is recalculated).
 */
void telemetrySetSourceRate(TelemetryTopic topic, float rateHz);

/**
 * @brief Request a topic.
 * @param rateHz 0 = one-shot, > 0 = stream rate [Hz], < 0 = stop the stream.
 */
void telemetryRequest(TelemetryTopic topic, float rateHz);

/** @brief Same request for all topics (e.g. debug mode on / off). */
void telemetryRequestAll(float rateHz);

/**
 * @brief true if the topic currently needs values (stream or one-shot pending).
 *        Lets the producer skip calculations that are only needed for telemetry.
 */
bool telemetryWanted(TelemetryTopic topic);

/**
 * @brief Hand over a newly calculated value. Call only from the topic's
 *        producer context (always the same interrupt or the main loop).
 *        Returns immediately if the topic is not requested.
 */
void telemetrySample(TelemetryTopic topic, float value);

/**
 * @brief Format all queued values and pass them to the send function
 *        (main loop). Values that do not fit into the output are dropped.
 */
void telemetrySend(TelemetrySendFunction send);

#ifdef __cplusplus
}
#endif

#endif /* INC_TELEMETRY_H_ */
