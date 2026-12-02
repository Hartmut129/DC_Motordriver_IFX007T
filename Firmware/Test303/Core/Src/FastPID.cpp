/*
 * FastPID.cpp - single precision floating point PID controller for the
 * STM32F303 (Cortex-M4F). See FastPID.h for the interface description.
 */
#include "FastPID.h"
#include "stm32f3xx.h"   // CMSIS core: __SSAT

#include <math.h>

#if !defined(__FPU_PRESENT) || (__FPU_PRESENT != 1U) || !defined(__ARM_FP)
#error "FastPID requires the Cortex-M4 hardware FPU (-mfpu=fpv4-sp-d16 -mfloat-abi=hard)"
#endif

/* ---------------------------------------------------------------------------
 * Cortex-M4F FPU / DSP primitives
 * ------------------------------------------------------------------------- */

/** @brief acc + a * b in one fused VFMA.F32 instruction (single rounding). */
static inline __attribute__((always_inline)) float fmac(float acc, float a, float b)
{
  __asm__ ("vfma.f32 %0, %1, %2" : "+t"(acc) : "t"(a), "t"(b));
  return acc;
}

/** @brief Clamp x to [lo, hi] (VCMP + conditional VMOV). */
static inline __attribute__((always_inline)) float clampf(float x, float lo, float hi)
{
  x = (x > hi) ? hi : x;
  x = (x < lo) ? lo : x;
  return x;
}

/** @brief Round to nearest (VCVTR.S32.F32, FPSCR default mode) and saturate to int16 (SSAT). */
static inline __attribute__((always_inline)) int16_t roundSat16(float x)
{
  int32_t i;
  __asm__ ("vcvtr.s32.f32 %0, %0" : "+t"(x));
  __asm__ ("vmov %0, %1" : "=r"(i) : "t"(x));
  return (int16_t)__SSAT(i, 16);
}

/* ------------------------------------------------------------------------- */

/** @brief Destructor (nothing to release). */
FastPID::~FastPID() {
}

/**
 * @brief Reset the controller state.
 *
 * Clears the integrator and the derivative filter. Coefficients, filter
 * cutoff and output range are not changed.
 */
void FastPID::clear() {
  sum = 0.0f;
  errFilt = 0.0f;
  first = true;
  lastOut = 0.0f;   // rate limit ramps up from 0 after a reset
}

/**
 * @brief Set the PID gains.
 *
 * Ki is divided and Kd multiplied by the sample rate, so step() works with
 * per-sample values and needs no time information.
 *
 * @param kp Proportional gain.
 * @param ki Integral gain [1/s].
 * @param kd Derivative gain [s].
 * @param hz Call rate of step() [Hz].
 * @return true if all coefficients are valid, false otherwise.
 */
bool FastPID::setCoefficients(float kp, float ki, float kd, float hz) {
  if (!(hz > 0.0f) || !isfinite(hz) ||
      !(kp >= 0.0f) || !isfinite(kp) ||
      !(ki >= 0.0f) || !isfinite(ki) ||
      !(kd >= 0.0f) || !isfinite(kd)) {
    setCfgErr();
    return false;
  }
  rate = hz;
  gainP = kp;
  gainI = ki / hz;
  gainD = kd * hz;
  updateAlpha();
  updateRateStep();
  return ! cfgErr;
}

/**
 * @brief Limit the output change per second.
 *
 * @param perSecond Maximum change [output units/s]; <= 0 disables the limit.
 * @return true on success, false if perSecond is not finite.
 */
bool FastPID::setOutputRateLimit(float perSecond) {
  if (!isfinite(perSecond)) {
    setCfgErr();
    return false;
  }
  if (perSecond > 0.0f)
    rateLimit = perSecond;
  else
    rateLimit = 0.0f;
  updateRateStep();
  return ! cfgErr;
}

/**
 * @brief maxStep = rateLimit / rate, so the limit per second does not depend
 *        on the step rate (the PID period may be changed at runtime).
 */
void FastPID::updateRateStep() {
  maxStep = rateLimit / rate;
}

/**
 * @brief Set the cutoff frequency of the derivative low pass.
 *
 * The filter acts on the error before it is differentiated. Values at or
 * above the Nyquist frequency (hz/2) give only weak filtering.
 *
 * @param fc Cutoff frequency [Hz]; <= 0 disables the filter.
 * @return true on success, false if fc is not finite.
 */
bool FastPID::setDerivativeFilter(float fc) {
  if (!isfinite(fc)) {
    setCfgErr();
    return false;
  }
  cutoff = (fc > 0.0f) ? fc : 0.0f;
  updateAlpha();
  return ! cfgErr;
}

/**
 * @brief alpha = dt / (tau + dt) with tau = 1/(2*pi*fc), dt = 1/hz.
 *        Equivalent: alpha = w / (1 + w) with w = 2*pi*fc/hz.
 */
void FastPID::updateAlpha() {
  if (cutoff <= 0.0f) {
    alpha = 1.0f;          // filter off: e_f = e
    return;
  }
  const float w = 6.28318530718f * cutoff / rate;
  alpha = w / (1.0f + w);
}

/**
 * @brief Set the output range from a bit width.
 *
 * unsigned: 0 .. 2^bits - 1
 * signed:   -2^(bits-1) .. 2^(bits-1) - 1
 * (for bits == 16 the unsigned maximum is limited to 32767 to fit int16_t).
 *
 * @param bits Output width in bits (1..16).
 * @param sign true for a signed output.
 * @return true on success, false if bits is out of range.
 */
bool FastPID::setOutputConfig(int bits, bool sign) {
  if (bits > 16 || bits < 1) {
    setCfgErr();
    return false;
  }
  if (sign) {
    outMax = (float)((1L << (bits - 1)) - 1);
    outMin = -(float)(1L << (bits - 1));
  }
  else {
    outMax = (bits == 16) ? 32767.0f : (float)((1L << bits) - 1);
    outMin = 0.0f;
  }
  return ! cfgErr;
}

/**
 * @brief Set an explicit output range.
 *
 * @param min Minimum output value.
 * @param max Maximum output value (must be greater than min).
 * @return true on success, false if min >= max.
 */
bool FastPID::setOutputRange(int16_t min, int16_t max)
{
  if (min >= max) {
    setCfgErr();
    return false;
  }
  outMin = (float)min;
  outMax = (float)max;
  return ! cfgErr;
}

/**
 * @brief Fully (re-)configure the controller.
 *
 * Resets the state and the error flag, then applies gains and output config.
 * The derivative filter cutoff is kept.
 *
 * @return true on success, false on any configuration error.
 */
bool FastPID::configure(float kp, float ki, float kd, float hz, int bits, bool sign) {
  clear();
  cfgErr = false;
  setCoefficients(kp, ki, kd, hz);
  setOutputConfig(bits, sign);
  return ! cfgErr;
}

/**
 * @brief Execute one PID step in floating point.
 *
 * Must be called at the rate 'hz' given in the configuration.
 *
 * @param sp Setpoint.
 * @param fb Feedback (measured value).
 * @return Controller output, saturated to the configured range.
 */
float FastPID::stepf(float sp, float fb) {
  const float err = sp - fb;

  // P
  float out = gainP * err;

  // I: sum += Ki/hz * err, clamped to the output range (anti wind-up)
  const float sumBefore = sum;   // for undoing this step's integration at the rate limit
  if (gainI != 0.0f) {
    sum = clampf(fmac(sum, gainI, err), outMin, outMax);
    out += sum;
  }

  // D: low pass on the error, then backward difference
  //    e_f = e_f + alpha * (err - e_f)
  if (first) {
    errFilt = err;           // start the filter at the current error: no kick
    first = false;
  }
  else if (gainD != 0.0f) {
    const float errFiltNew = fmac(errFilt, alpha, err - errFilt);
    out = fmac(out, gainD, errFiltNew - errFilt);   // out += Kd*hz * delta(e_f)
    errFilt = errFiltNew;
  }
  else {
    errFilt = fmac(errFilt, alpha, err - errFilt);  // keep filter tracking for kd changes
  }

  out = clampf(out, outMin, outMax);

  // Rate limit: change by at most maxStep against the previous output
  if (maxStep > 0.0f) {
    const float limited = clampf(out, lastOut - maxStep, lastOut + maxStep);
    // Anti wind-up (conditional integration): while the limit holds the output
    // back, undo this step's integration if it pushes further in that direction
    if ((out > limited && sum > sumBefore) || (out < limited && sum < sumBefore))
      sum = sumBefore;
    out = limited;
  }
  lastOut = out;
  return out;
}

/**
 * @brief Execute one PID step (integer interface).
 *
 * @param sp Setpoint.
 * @param fb Feedback (measured value).
 * @return Controller output, rounded to nearest and limited to the configured range.
 */
int16_t FastPID::step(int16_t sp, int16_t fb) {
  return roundSat16(stepf((float)sp, (float)fb));
}

/**
 * @brief Mark a configuration error.
 *
 * Sets the error flag and zeroes all coefficients, so step() returns
 * (clamped) 0 until the controller is reconfigured.
 */
void FastPID::setCfgErr() {
  cfgErr = true;
  gainP = gainI = gainD = 0.0f;
}
