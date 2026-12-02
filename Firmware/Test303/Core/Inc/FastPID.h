#ifndef FastPID_H
#define FastPID_H

/*
 * FastPID - single precision floating point PID controller for STM32F303
 * (Cortex-M4F). Interface compatible with the former fixed point port of the
 * Arduino "FastPID" library (Mike Matera).
 *
 * The inner loop uses the M4F FPU / DSP instructions directly:
 *   VFMA.F32  fused multiply-accumulate (filter, integrator, PID sum)
 *   VCVTR     float -> int conversion with round-to-nearest
 *   SSAT      saturation of the result to int16
 *
 * Derivative path:
 *   e_f[k] = e_f[k-1] + alpha * (e[k] - e_f[k-1])     first order low pass
 *   D[k]   = Kd * hz * (e_f[k] - e_f[k-1])
 *   alpha  = dt / (tau + dt),  tau = 1 / (2*pi*fc),  dt = 1 / hz
 * fc is set with setDerivativeFilter(); fc <= 0 disables the filter.
 *
 * Anti wind-up: the integrator is clamped to the output range.
 *
 * Optional output rate limit (setOutputRateLimit()): the output changes by at
 * most 'perSecond / hz' per step. While the limit holds the output back, the
 * integrator does not integrate further in that direction (conditional
 * integration), so it does not wind up during the ramp.
 */

#include <stdint.h>

class FastPID {

public:
  /** @brief Create an unconfigured controller (call configure() before use). */
  FastPID()
  {
    cfgErr = false;
    gainP = gainI = gainD = 0.0f;
    rate = 1.0f;
    cutoff = 0.0f;
    alpha = 1.0f;
    outMin = 0.0f;
    outMax = 0.0f;
    rateLimit = 0.0f;
    maxStep = 0.0f;
    clear();
  }

  /**
   * @brief Create and configure a controller.
   * @param kp   Proportional gain (>= 0).
   * @param ki   Integral gain per second (>= 0).
   * @param kd   Derivative gain in seconds (>= 0).
   * @param hz   Rate at which step() is called [Hz] (> 0).
   * @param bits Output width in bits (1..16).
   * @param sign true for a signed output range, false for 0 .. 2^bits-1.
   */
  FastPID(float kp, float ki, float kd, float hz, int bits=16, bool sign=false)
  {
    cutoff = 0.0f;
    rateLimit = 0.0f;
    maxStep = 0.0f;
    configure(kp, ki, kd, hz, bits, sign);
  }

  ~FastPID();

  /**
   * @brief Set new PID gains (state is kept).
   * @return true on success, false if a coefficient is negative/not finite or hz <= 0.
   */
  bool setCoefficients(float kp, float ki, float kd, float hz);
  /**
   * @brief Set the cutoff frequency of the low pass in the derivative path.
   * @param fc Cutoff frequency [Hz]; <= 0 disables the filter.
   * @return true on success, false if fc is not finite.
   */
  bool setDerivativeFilter(float fc);
  /** @brief Current derivative filter cutoff [Hz] (0 = off). */
  float derivativeFilter() const { return cutoff; }
  /**
   * @brief Limit how fast the output may change.
   * @param perSecond Maximum output change per second (output units/s);
   *                  <= 0 disables the limit. Independent of the step rate.
   * @return true on success, false if perSecond is not finite.
   */
  bool setOutputRateLimit(float perSecond);
  /**
   * @brief Set the output range by bit width and signedness.
   * @return true on success, false if bits is outside 1..16.
   */
  bool setOutputConfig(int bits, bool sign);
  /**
   * @brief Set an explicit output range [min, max].
   * @return true on success, false if min >= max.
   */
  bool setOutputRange(int16_t min, int16_t max);
  /** @brief Reset the controller state (integrator, filter, last error). */
  void clear();
  /**
   * @brief Reset state, clear the error flag and set gains and output config.
   * The derivative filter setting is kept.
   * @return true on success, false on configuration error.
   */
  bool configure(float kp, float ki, float kd, float hz, int bits=16, bool sign=false);
  /**
   * @brief Execute one controller step (integer interface).
   * @param sp Setpoint.
   * @param fb Feedback (measured value).
   * @return Controller output, rounded and saturated to the output range.
   */
  int16_t step(int16_t sp, int16_t fb);
  /**
   * @brief Execute one controller step (float interface).
   * @return Controller output, saturated to the output range (not rounded).
   */
  float stepf(float sp, float fb);

  /** @brief Return true if a configuration error occurred. */
  bool err() {
    return cfgErr;
  }

private:
  /** @brief Recompute the filter coefficient from cutoff and rate. */
  void updateAlpha();
  /** @brief Recompute the maximum output change per step from rateLimit and rate. */
  void updateRateStep();
  /** @brief Set the error flag and zero all coefficients (output becomes 0). */
  void setCfgErr();

private:
  // Configuration
  float gainP, gainI, gainD;          ///< Kp, Ki/hz, Kd*hz (per-sample coefficients).
  float rate;                 ///< Sample rate [Hz].
  float cutoff;                 ///< Derivative low pass cutoff [Hz] (0 = off).
  float alpha;              ///< Derivative low pass coefficient (1 = no filtering).
  float outMax, outMin;    ///< Output limits.
  float rateLimit;         ///< Maximum output change per second (0 = off).
  float maxStep;           ///< Maximum output change per step = rateLimit / rate (0 = off).
  bool cfgErr;             ///< Configuration error flag.

  // State
  float sum;                ///< Integrator (clamped to output range).
  float errFilt;              ///< Low pass filtered error of the previous step.
  bool first;               ///< First step after clear(): no derivative yet.
  float lastOut;            ///< Output of the previous step (reference for the rate limit).
};

#endif
