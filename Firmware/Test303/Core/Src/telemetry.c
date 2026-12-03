/*
 * telemetry.c
 *
 * @brief Measured values on request over USB: one-shot or continuous streams.
 *        See telemetry.h.
 */

#include "telemetry.h"

#include <math.h>
#include "stm32f3xx.h" // __DMB

/// Values per topic that can wait for telemetrySend() (power of 2): 12.8 ms of
/// current values at 10 kHz.
#define TELEMETRY_RING_SIZE 128U
#define TELEMETRY_RING_MASK (TELEMETRY_RING_SIZE - 1U)
/// Collected output text per send call [bytes].
#define OUTPUT_BUFFER_SIZE 256U
/// Longest output line: key (8) + ':' + '-' + 10 digits + '.' + 4 decimals + '\n' = 26 [bytes].
#define LINE_LENGTH_MAX 32U
/// Digits of the largest uint32_t value (4294967295).
#define UINT32_DIGITS_MAX 10U
#define DECIMAL_BASE 10U
/// Largest float below 2^32: larger values are limited to it for the output.
#define OUTPUT_MAGNITUDE_MAX 4294967040.0f
#define MILLIAMPERE_PER_AMPERE 1000.0f

#define DECIMALS_INTEGER 0U  ///< Integer output (rpm, mA, ms).
#define DECIMALS_MILLI 3U    ///< 1/1000 resolution (A, V).
#define DECIMALS_DISTANCE 4U ///< Distance [revolutions]: encoder resolution 1/2000 rev.

/// Output format of a topic.
typedef struct
{
	const char *key;  ///< Key of the request and of the output line.
	uint32_t decimals; ///< Decimal places of the output (0 = integer).
	bool average;     ///< Stream: mean over the divider (true) or latest value (false).
	float scale;      ///< Output value = sample * scale.
} TopicFormat;

/// Format per topic, in TelemetryTopic order.
static const TopicFormat topicFormats[TELEMETRY_TOPIC_COUNT] = {
	{"amp", DECIMALS_MILLI, true, 1.0f / MILLIAMPERE_PER_AMPERE}, // samples in mA, output in A
	{"volt", DECIMALS_MILLI, true, 1.0f},
	{"rpm", DECIMALS_INTEGER, true, 1.0f},
	{"dist", DECIMALS_DISTANCE, false, 1.0f},
	{"y", DECIMALS_INTEGER, false, 1.0f},
	{"setpoint", DECIMALS_INTEGER, false, 1.0f},
	{"ts", DECIMALS_INTEGER, false, 1.0f},
	{"tp", DECIMALS_INTEGER, false, 1.0f},
};

/// 10^decimals for DECIMALS_INTEGER .. DECIMALS_DISTANCE.
static const uint32_t decimalMultipliers[DECIMALS_DISTANCE + 1U] = {1U, 10U, 100U, 1000U, 10000U};

/// State of one topic. Producer = interrupt or main loop that calls
/// telemetrySample(), consumer = telemetrySend() in the main loop.
typedef struct
{
	volatile bool _streaming;     ///< Stream active (written by the main loop).
	volatile bool _oneShot;       ///< One-shot pending (set by the main loop, cleared by the producer).
	volatile uint32_t _decimation; ///< Calculations per streamed value (written only while not streaming).
	float requestedHz;            ///< Requested stream rate [Hz] (main loop only).
	float sourceHz;               ///< Calculation rate [Hz] (main loop only).
	float sum;                    ///< Sum (or latest value) of the current divider period (producer only while streaming).
	uint32_t count;               ///< Calculations in the current divider period (producer only while streaming).
	float ring[TELEMETRY_RING_SIZE]; ///< Values waiting for the output.
	volatile uint32_t _head;      ///< Next write index (producer).
	volatile uint32_t _tail;      ///< Next read index (consumer).
} TopicStream;

static TopicStream streams[TELEMETRY_TOPIC_COUNT];

static char outputBuffer[OUTPUT_BUFFER_SIZE]; ///< Output text of one telemetrySend() call.

/** @brief Queue a value (producer side); dropped if the ring buffer is full. */
static void pushValue(TopicStream *stream, float value)
{
	uint32_t head = stream->_head;
	uint32_t next = (head + 1U) & TELEMETRY_RING_MASK; // ring index wraps at the buffer size
	if (next == stream->_tail)
		return; // full: the output does not keep up
	stream->ring[head] = value;
	__DMB(); // value is stored before the consumer sees the new head
	stream->_head = next;
}

/** @brief (Re)start a stream with the requested rate and the current source rate. */
static void startStream(TopicStream *stream)
{
	stream->_streaming = false; // the producer leaves sum/count alone from now on

	// Calculations per streamed value: nearest integer, at least 1 (never
	// faster than the value is calculated)
	uint32_t decimation = 1U;
	float ratio = stream->sourceHz / stream->requestedHz;
	if (ratio > 1.0f)
		decimation = (uint32_t)lroundf(ratio);

	stream->sum = 0.0f;
	stream->count = 0U;
	stream->_decimation = decimation;
	__DMB(); // settings are complete before the producer sees the stream active
	stream->_streaming = true;
}

void telemetrySetSourceRate(TelemetryTopic topic, float rateHz)
{
	TopicStream *stream = &streams[topic];
	stream->sourceHz = rateHz;
	if (stream->_streaming)
		startStream(stream); // keep the requested rate with the new source rate
}

void telemetryRequest(TelemetryTopic topic, float rateHz)
{
	TopicStream *stream = &streams[topic];
	if (isnan(rateHz))
		return;
	if (rateHz < TELEMETRY_ONE_SHOT)
	{
		stream->_streaming = false;
	}
	else if (rateHz == TELEMETRY_ONE_SHOT)
	{
		stream->_oneShot = true;
	}
	else
	{
		stream->requestedHz = rateHz;
		startStream(stream);
	}
}

void telemetryRequestAll(float rateHz)
{
	for (uint32_t topic = 0; topic < TELEMETRY_TOPIC_COUNT; topic++)
		telemetryRequest((TelemetryTopic)topic, rateHz);
}

bool telemetryWanted(TelemetryTopic topic)
{
	return streams[topic]._streaming || streams[topic]._oneShot;
}

void telemetrySample(TelemetryTopic topic, float value)
{
	TopicStream *stream = &streams[topic];

	// One-shot: the next calculated value as it is
	if (stream->_oneShot)
	{
		pushValue(stream, value);
		stream->_oneShot = false;
	}
	if (!stream->_streaming)
		return;

	// Stream: collect the divider period (sum for the mean, or the latest value)
	if (topicFormats[topic].average)
		stream->sum += value;
	else
		stream->sum = value;
	stream->count++;

	if (stream->count >= stream->_decimation)
	{
		float output = stream->sum;
		if (topicFormats[topic].average)
			output /= (float)stream->count; // mean over the divider period
		pushValue(stream, output);
		stream->sum = 0.0f;
		stream->count = 0U;
	}
}

/**
 * @brief Write an unsigned number as decimal digits.
 * @param minimumDigits Leading zeros up to this number of digits.
 * @return Number of characters written.
 */
static uint32_t formatUnsigned(char *text, uint32_t number, uint32_t minimumDigits)
{
	char digits[UINT32_DIGITS_MAX];
	uint32_t length = 0;
	// Collect the digits from the lowest one, at least minimumDigits
	do
	{
		digits[length++] = (char)('0' + number % DECIMAL_BASE);
		number /= DECIMAL_BASE;
	} while ((number != 0U || length < minimumDigits) && length < UINT32_DIGITS_MAX);

	// Reverse order: highest digit first
	for (uint32_t index = 0; index < length; index++)
		text[index] = digits[length - 1U - index];
	return length;
}

/**
 * @brief Format one output line "<key>:<value>\n" (fixed point, no printf).
 * @return Number of characters written (at most LINE_LENGTH_MAX).
 */
static uint32_t formatLine(char *text, const TopicFormat *format, float value)
{
	uint32_t length = 0;
	for (const char *key = format->key; *key != '\0'; key++)
		text[length++] = *key;
	text[length++] = ':';

	value *= format->scale;
	if (isnan(value))
		value = 0.0f;
	bool negative = value < 0.0f;
	float magnitude = fabsf(value);
	if (magnitude > OUTPUT_MAGNITUDE_MAX)
		magnitude = OUTPUT_MAGNITUDE_MAX;

	// Round to the output resolution: integer part and fractional digits, a
	// fraction that rounds up to 1 carries into the integer part
	uint32_t multiplier = decimalMultipliers[format->decimals];
	uint32_t whole = (uint32_t)magnitude;
	uint32_t fraction = (uint32_t)lroundf((magnitude - (float)whole) * (float)multiplier);
	if (fraction >= multiplier)
	{
		whole++;
		fraction -= multiplier;
	}

	// No sign for values that round to zero ("-0")
	if (negative && (whole != 0U || fraction != 0U))
		text[length++] = '-';
	length += formatUnsigned(&text[length], whole, 1U);
	if (format->decimals > 0U)
	{
		text[length++] = '.';
		length += formatUnsigned(&text[length], fraction, format->decimals);
	}
	text[length++] = '\n';
	return length;
}

void telemetrySend(TelemetrySendFunction send)
{
	uint32_t used = 0;
	for (uint32_t topic = 0; topic < TELEMETRY_TOPIC_COUNT; topic++)
	{
		TopicStream *stream = &streams[topic];
		uint32_t tail = stream->_tail;
		while (tail != stream->_head)
		{
			// Send the collected lines before the buffer could overflow
			if (used > OUTPUT_BUFFER_SIZE - LINE_LENGTH_MAX)
			{
				send((const uint8_t *)outputBuffer, (uint16_t)used);
				used = 0;
			}
			used += formatLine(&outputBuffer[used], &topicFormats[topic], stream->ring[tail]);
			tail = (tail + 1U) & TELEMETRY_RING_MASK; // ring index wraps at the buffer size
			stream->_tail = tail;
		}
	}
	if (used > 0U)
		send((const uint8_t *)outputBuffer, (uint16_t)used);
}
