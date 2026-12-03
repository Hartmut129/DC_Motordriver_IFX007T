#ifndef FastPID_HPP
#define FastPID_HPP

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

#define PID_OUTPUT_BITS_MIN 1  ///< Smallest output width [bits].
#define PID_OUTPUT_BITS_MAX 16 ///< Largest output width [bits] (int16_t result).

class FastPID {

public:
  /** @brief Create an unconfigured controller (call configure() before use). */
  FastPID();

  /**
   * @brief Create and configure a controller.
   * @param propGain     Proportional gain (>= 0).
   * @param integralGain Integral gain per second (>= 0).
   * @param derivGain    Derivative gain in seconds (>= 0).
   * @param sampleRate   Rate at which step() is called [Hz] (> 0).
   * @param bits         Output width in bits (PID_OUTPUT_BITS_MIN..PID_OUTPUT_BITS_MAX).
   * @param isSigned     true for a signed output range, false for 0 .. 2^bits-1.
   */
  FastPID(float propGain, float integralGain, float derivGain, float sampleRate,
          int bits = PID_OUTPUT_BITS_MAX, bool isSigned = false);

  ~FastPID();

  /**
   * @brief Set new PID gains (state is kept).
   * @return true on success, false if a gain is negative/not finite or sampleRate <= 0.
   */
  bool setCoefficients(float propGain, float integralGain, float derivGain, float sampleRate);
  /**
   * @brief Set the cutoff frequency of the low pass in the derivative path.
   * @param cutoff Cutoff frequency [Hz]; <= 0 disables the filter.
   * @return true on success, false if cutoff is not finite.
   */
  bool setDerivativeFilter(float cutoff);
  /** @brief Current derivative filter cutoff [Hz] (0 = off). */
  float derivativeFilter() const;
  /**
   * @brief Limit how fast the output may change.
   * @param perSecond Maximum output change per second (output units/s);
   *                  <= 0 disables the limit. Independent of the step rate.
   * @return true on success, false if perSecond is not finite.
   */
  bool setOutputRateLimit(float perSecond);
  /**
   * @brief Set the output range by bit width and signedness.
   * @return true on success, false if bits is outside PID_OUTPUT_BITS_MIN..MAX.
   */
  bool setOutputConfig(int bits, bool isSigned);
  /**
   * @brief Set an explicit output range [minimum, maximum].
   * @return true on success, false if minimum >= maximum.
   */
  bool setOutputRange(int16_t minimum, int16_t maximum);
  /** @brief Reset the controller state (integrator, filter, last error). */
  void clear();
  /**
   * @brief Reset state, clear the error flag and set gains and output config.
   * The derivative filter setting is kept.
   * @return true on success, false on configuration error.
   */
  bool configure(float propGain, float integralGain, float derivGain, float sampleRate,
                 int bits = PID_OUTPUT_BITS_MAX, bool isSigned = false);
  /**
   * @brief Execute one controller step (integer interface).
   * @param setpoint Setpoint.
   * @param feedback Feedback (measured value).
   * @return Controller output, rounded and saturated to the output range.
   */
  int16_t step(int16_t setpoint, int16_t feedback);
  /**
   * @brief Execute one controller step (float interface).
   * @return Controller output, saturated to the output range (not rounded).
   */
  float stepf(float setpoint, float feedback);
  /**
   * @brief Execute one controller step with an additional output window for
   *        this step (e.g. acceleration ramp, braking distance).
   *
   * The output is limited to [lower, upper] within the output range. While the
   * window or the output range holds the output back, the integrator does not
   * integrate further in that direction (conditional integration), so it does
   * not wind up during ramps or at the range limit.
   * @return Controller output, limited to the window and the output range.
   */
  float stepfLimited(float setpoint, float feedback, float lower, float upper);

  /** @brief Return true if a configuration error occurred. */
  bool configError() const;

private:
  /**
   * @brief Common controller step: PID, output range, rate limit and, with
   *        windowed = true, the window [lower, upper] with conditional integration.
   */
  float stepWindow(float setpoint, float feedback, float lower, float upper, bool windowed);
  /** @brief Recompute the filter coefficient from cutoffHz and sampleRateHz. */
  void updateAlpha();
  /** @brief Recompute the maximum output change per step from rateLimit and sampleRateHz. */
  void updateRateStep();
  /** @brief Set the error flag and zero all gains (output becomes 0). */
  void setConfigError();

private:
  // Configuration
  float stepPropGain;      ///< Kp (per step).
  float stepIntegralGain;  ///< Ki / sample rate (per step).
  float stepDerivGain;     ///< Kd * sample rate (per step).
  float sampleRateHz;      ///< Sample rate [Hz].
  float cutoffHz;          ///< Derivative low pass cutoff [Hz] (0 = off).
  float alpha;             ///< Derivative low pass coefficient (1 = no filtering).
  float outputMax, outputMin; ///< Output limits.
  float rateLimit;         ///< Maximum output change per second (0 = off).
  float maxStep;           ///< Maximum output change per step = rateLimit / sample rate (0 = off).
  bool configFailed;       ///< Configuration error flag.

  // State
  float integrator;        ///< Integral part (clamped to output range).
  float errorFiltered;     ///< Low pass filtered error of the previous step.
  bool firstStep;          ///< First step after clear(): no derivative yet.
  float lastOutput;        ///< Output of the previous step (reference for the rate limit).
};

#endif
