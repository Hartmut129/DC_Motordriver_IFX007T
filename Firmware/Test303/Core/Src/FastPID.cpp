/*
 * FastPID.cpp - single precision floating point PID controller for the
 * STM32F303 (Cortex-M4F). See FastPID.hpp for the interface description.
 */
#include "FastPID.hpp"
#include "stm32f3xx.h"   // CMSIS core: __SSAT

#include <math.h>

#if !defined(__FPU_PRESENT) || (__FPU_PRESENT != 1U) || !defined(__ARM_FP)
#error "FastPID requires the Cortex-M4 hardware FPU (-mfpu=fpv4-sp-d16 -mfloat-abi=hard)"
#endif

#define TWO_PI 6.28318530718f   ///< 2 * pi (low pass: omega = 2 * pi * f).

/* ---------------------------------------------------------------------------
 * Cortex-M4F FPU / DSP primitives
 * ------------------------------------------------------------------------- */

/** @brief accumulator + multiplicand * multiplier in one fused VFMA.F32 instruction (single rounding). */
static inline __attribute__((always_inline)) float fmac(float accumulator, float multiplicand, float multiplier)
{
  __asm__ ("vfma.f32 %0, %1, %2" : "+t"(accumulator) : "t"(multiplicand), "t"(multiplier));
  return accumulator;
}

/** @brief Clamp value to [lower, upper] (compiles to VCMP + conditional VMOV). */
static inline __attribute__((always_inline)) float clampf(float value, float lower, float upper)
{
  if (value > upper)
    value = upper;
  else if (value < lower)
    value = lower;
  return value;
}

/** @brief Round to nearest (VCVTR.S32.F32, FPSCR default mode) and saturate to int16 (SSAT). */
static inline __attribute__((always_inline)) int16_t roundSat16(float value)
{
  int32_t rounded;
  __asm__ ("vcvtr.s32.f32 %0, %0" : "+t"(value));
  __asm__ ("vmov %0, %1" : "=r"(rounded) : "t"(value));
  return (int16_t)__SSAT(rounded, PID_OUTPUT_BITS_MAX);
}

/* ------------------------------------------------------------------------- */

/** @brief Create an unconfigured controller (call configure() before use). */
FastPID::FastPID() {
  configFailed = false;
  stepPropGain = 0.0f;
  stepIntegralGain = 0.0f;
  stepDerivGain = 0.0f;
  sampleRateHz = 1.0f;
  cutoffHz = 0.0f;
  alpha = 1.0f;
  outputMin = 0.0f;
  outputMax = 0.0f;
  rateLimit = 0.0f;
  maxStep = 0.0f;
  clear();
}

/** @brief Create and configure a controller (see configure()). */
FastPID::FastPID(float propGain, float integralGain, float derivGain, float sampleRate,
                 int bits, bool isSigned) {
  // Filter and rate limit off; configure() keeps both settings
  cutoffHz = 0.0f;
  rateLimit = 0.0f;
  maxStep = 0.0f;
  configure(propGain, integralGain, derivGain, sampleRate, bits, isSigned);
}

/** @brief Destructor (nothing to release). */
FastPID::~FastPID() {
}

/** @brief Current derivative filter cutoff [Hz] (0 = off). */
float FastPID::derivativeFilter() const {
  return cutoffHz;
}

/** @brief Return true if a configuration error occurred. */
bool FastPID::configError() const {
  return configFailed;
}

/**
 * @brief Reset the controller state.
 *
 * Clears the integrator and the derivative filter. Gains, filter cutoff and
 * output range are not changed.
 */
void FastPID::clear() {
  integrator = 0.0f;
  errorFiltered = 0.0f;
  firstStep = true;
  lastOutput = 0.0f;   // rate limit ramps up from 0 after a reset
}

/**
 * @brief Set the PID gains.
 *
 * The integral gain is divided and the derivative gain multiplied by the
 * sample rate, so step() works with per-step values and needs no time
 * information.
 *
 * @param propGain     Proportional gain.
 * @param integralGain Integral gain [1/s].
 * @param derivGain    Derivative gain [s].
 * @param sampleRate   Call rate of step() [Hz].
 * @return true if all gains are valid, false otherwise.
 */
bool FastPID::setCoefficients(float propGain, float integralGain, float derivGain, float sampleRate) {
  if (!(sampleRate > 0.0f) || !isfinite(sampleRate) ||
      !(propGain >= 0.0f) || !isfinite(propGain) ||
      !(integralGain >= 0.0f) || !isfinite(integralGain) ||
      !(derivGain >= 0.0f) || !isfinite(derivGain)) {
    setConfigError();
    return false;
  }
  sampleRateHz = sampleRate;
  stepPropGain = propGain;
  stepIntegralGain = integralGain / sampleRate; // per step: Ki * dt
  stepDerivGain = derivGain * sampleRate;       // per step: Kd / dt
  updateAlpha();
  updateRateStep();
  return ! configFailed;
}

/**
 * @brief Limit the output change per second.
 *
 * @param perSecond Maximum change [output units/s]; <= 0 disables the limit.
 * @return true on success, false if perSecond is not finite.
 */
bool FastPID::setOutputRateLimit(float perSecond) {
  if (!isfinite(perSecond)) {
    setConfigError();
    return false;
  }
  if (perSecond > 0.0f)
    rateLimit = perSecond;
  else
    rateLimit = 0.0f;
  updateRateStep();
  return ! configFailed;
}

/**
 * @brief maxStep = rateLimit / sample rate, so the limit per second does not
 *        depend on the step rate (the PID period may be changed at runtime).
 */
void FastPID::updateRateStep() {
  maxStep = rateLimit / sampleRateHz;
}

/**
 * @brief Set the cutoff frequency of the derivative low pass.
 *
 * The filter acts on the error before it is differentiated. Values at or
 * above the Nyquist frequency (sample rate / 2) give only weak filtering.
 *
 * @param cutoff Cutoff frequency [Hz]; <= 0 disables the filter.
 * @return true on success, false if cutoff is not finite.
 */
bool FastPID::setDerivativeFilter(float cutoff) {
  if (!isfinite(cutoff)) {
    setConfigError();
    return false;
  }
  if (cutoff > 0.0f)
    cutoffHz = cutoff;
  else
    cutoffHz = 0.0f;
  updateAlpha();
  return ! configFailed;
}

/**
 * @brief alpha = dt / (tau + dt) with tau = 1/(2*pi*fc), dt = 1/hz.
 *        Equivalent: alpha = omega / (1 + omega) with omega = 2*pi*fc/hz.
 */
void FastPID::updateAlpha() {
  if (cutoffHz <= 0.0f) {
    alpha = 1.0f;          // filter off: e_f = e
    return;
  }
  // Normalised cutoff (cutoff angular frequency times sample time)
  const float omega = TWO_PI * cutoffHz / sampleRateHz;
  alpha = omega / (1.0f + omega);
}

/**
 * @brief Set the output range from a bit width.
 *
 * unsigned: 0 .. 2^bits - 1
 * signed:   -2^(bits-1) .. 2^(bits-1) - 1
 * (for bits == PID_OUTPUT_BITS_MAX the unsigned maximum is limited to
 * INT16_MAX to fit int16_t).
 *
 * @param bits     Output width in bits (PID_OUTPUT_BITS_MIN..PID_OUTPUT_BITS_MAX).
 * @param isSigned true for a signed output.
 * @return true on success, false if bits is out of range.
 */
bool FastPID::setOutputConfig(int bits, bool isSigned) {
  if (bits > PID_OUTPUT_BITS_MAX || bits < PID_OUTPUT_BITS_MIN) {
    setConfigError();
    return false;
  }
  if (isSigned) {
    // Two's complement range of 'bits' bits
    outputMax = (float)((1L << (bits - 1)) - 1);
    outputMin = -(float)(1L << (bits - 1));
  }
  else {
    // 0 .. 2^bits - 1, at full width limited to the int16_t result range
    if (bits == PID_OUTPUT_BITS_MAX)
      outputMax = (float)INT16_MAX;
    else
      outputMax = (float)((1L << bits) - 1);
    outputMin = 0.0f;
  }
  return ! configFailed;
}

/**
 * @brief Set an explicit output range.
 *
 * @param minimum Minimum output value.
 * @param maximum Maximum output value (must be greater than minimum).
 * @return true on success, false if minimum >= maximum.
 */
bool FastPID::setOutputRange(int16_t minimum, int16_t maximum)
{
  if (minimum >= maximum) {
    setConfigError();
    return false;
  }
  outputMin = (float)minimum;
  outputMax = (float)maximum;
  return ! configFailed;
}

/**
 * @brief Fully (re-)configure the controller.
 *
 * Resets the state and the error flag, then applies gains and output config.
 * The derivative filter cutoff is kept.
 *
 * @return true on success, false on any configuration error.
 */
bool FastPID::configure(float propGain, float integralGain, float derivGain, float sampleRate, int bits, bool isSigned) {
  clear();
  configFailed = false;
  setCoefficients(propGain, integralGain, derivGain, sampleRate);
  setOutputConfig(bits, isSigned);
  return ! configFailed;
}

/**
 * @brief Execute one PID step in floating point.
 *
 * Must be called at the sample rate given in the configuration.
 *
 * @param setpoint Setpoint.
 * @param feedback Feedback (measured value).
 * @return Controller output, saturated to the configured range.
 */
float FastPID::stepf(float setpoint, float feedback) {
  return stepWindow(setpoint, feedback, outputMin, outputMax, false);
}

/**
 * @brief Execute one PID step with an additional output window (see FastPID.hpp).
 */
float FastPID::stepfLimited(float setpoint, float feedback, float lower, float upper) {
  return stepWindow(setpoint, feedback, lower, upper, true);
}

/**
 * @brief Common PID step of stepf() and stepfLimited().
 *
 * @param lower    Lower output limit of this step (only with windowed = true).
 * @param upper    Upper output limit of this step (only with windowed = true).
 * @param windowed Apply the window and conditional integration at the window
 *                 and output range limits.
 */
float FastPID::stepWindow(float setpoint, float feedback, float lower, float upper, bool windowed) {
  const float error = setpoint - feedback;

  // P
  float output = stepPropGain * error;

  // I: integrator += Ki/hz * error, clamped to the output range (anti wind-up)
  const float integratorBefore = integrator;   // for undoing this step's integration at the rate limit
  if (stepIntegralGain != 0.0f) {
    integrator = clampf(fmac(integrator, stepIntegralGain, error), outputMin, outputMax);
    output += integrator;
  }

  // D: low pass on the error, then backward difference
  //    e_f = e_f + alpha * (error - e_f)
  if (firstStep) {
    errorFiltered = error;   // start the filter at the current error: no kick
    firstStep = false;
  }
  else if (stepDerivGain != 0.0f) {
    const float errorFilteredNew = fmac(errorFiltered, alpha, error - errorFiltered);
    output = fmac(output, stepDerivGain, errorFilteredNew - errorFiltered);   // output += Kd*hz * delta(e_f)
    errorFiltered = errorFilteredNew;
  }
  else {
    errorFiltered = fmac(errorFiltered, alpha, error - errorFiltered);  // keep filter tracking for kd changes
  }

  const float unlimited = output;   // PID sum before any limit (for the windowed anti wind-up)
  output = clampf(output, outputMin, outputMax);

  // Rate limit: change by at most maxStep against the previous output
  if (maxStep > 0.0f) {
    const float limited = clampf(output, lastOutput - maxStep, lastOutput + maxStep);
    // Anti wind-up (conditional integration): while the limit holds the output
    // back, undo this step's integration if it pushes further in that direction
    if ((output > limited && integrator > integratorBefore) || (output < limited && integrator < integratorBefore))
      integrator = integratorBefore;
    output = limited;
  }

  // Window of this step (within the output range); conditional integration
  // against the PID sum, so the output range limit is covered as well
  if (windowed) {
    output = clampf(output, fmaxf(lower, outputMin), fminf(upper, outputMax));
    if ((unlimited > output && integrator > integratorBefore) || (unlimited < output && integrator < integratorBefore))
      integrator = integratorBefore;
  }
  lastOutput = output;
  return output;
}

/**
 * @brief Execute one PID step (integer interface).
 *
 * @param setpoint Setpoint.
 * @param feedback Feedback (measured value).
 * @return Controller output, rounded to nearest and limited to the configured range.
 */
int16_t FastPID::step(int16_t setpoint, int16_t feedback) {
  return roundSat16(stepf((float)setpoint, (float)feedback));
}

/**
 * @brief Mark a configuration error.
 *
 * Sets the error flag and zeroes all gains, so step() returns (clamped) 0
 * until the controller is reconfigured.
 */
void FastPID::setConfigError() {
  configFailed = true;
  stepPropGain = stepIntegralGain = stepDerivGain = 0.0f;
}
