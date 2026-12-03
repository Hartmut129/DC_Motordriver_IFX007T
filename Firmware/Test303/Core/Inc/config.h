/*
 * config.h
 *
 * @brief Central configuration of the motor driver firmware: hardware
 *        selection, component values and all tunable settings, grouped by
 *        function. Derived values, unit conversions and implementation
 *        constants stay in their modules.
 *
 * Included by main.h, so every module that includes main.h sees it.
 */

#ifndef INC_CONFIG_H_
#define INC_CONFIG_H_

#include <stdint.h>

/* ===========================================================================
 * Encoder
 * ======================================================================== */

/* Encoder selection - define exactly one:
 *  ENCODER_AB     : incremental A/B encoder on TIM1 (encoder mode)
 *  ENCODER_AS5047 : AS5047P absolute magnetic encoder on SPI1 */
#define ENCODER_AB
//#define ENCODER_AS5047

#ifdef ENCODER_AS5047
#define ENCODERPULSES  (uint32_t)16384 ///< AS5047P resolution: 14 bit = 16384 counts per revolution.
#endif
#ifdef ENCODER_AB
#define ENCODERPULSES  (float)2000.0f  ///< Counts per revolution of the A/B encoder (TIM1 encoder mode TI1 = 2x counting).
#endif

#define AS5047P_SETTINGS1_VALUE 0b00100101U ///< AS5047P SETTINGS1 register value (see datasheet).
#define AS5047P_SETTINGS2_VALUE 0b00000000U ///< AS5047P SETTINGS2 register value (see datasheet).
#define AS5047P_NOISE_COUNTS 5         ///< AS5047P count changes up to this value are treated as noise.
#define ANGLE_NOISE_DEG 0.5f           ///< AS5047P angle changes below this value are treated as noise [deg].

#define EDGE_EXTI_LINE 8U              ///< EXTI line of encoder A (PA8) for the edge timing.

/* ===========================================================================
 * Speed measurement (motor_rpm.c, see motor_rpm.h for the method)
 * ======================================================================== */

/* Adaptive counting window */
#define SPEED_COUNTS_MIN        50U    ///< Below this count per window the window is lengthened.
#define SPEED_COUNTS_MAX        1500U  ///< Above this count per window the window is shortened.
#define SPEED_RING_SIZE         32U    ///< Count history length (power of 2); window max = SPEED_RING_SIZE-1 ticks.
/// Median filter of the speed over the last N update ticks (odd, 1 = off);
/// removes single spikes, delay (N-1)/2 ticks.
#define SPEED_MEDIAN_SAMPLES    5U
#define SPEED_PID_PERIOD_MIN_MS 40U    ///< Shortest (nominal) PID period [ms].
/// Longest PID period [ms] (window max = half of it). 40 ms = no extension:
/// with the inner current loop the speed loop has to stay fast at low speed to
/// catch stick-slip (at 100 rpm a 20 ms window still holds ~65 encoder counts).
#define SPEED_PID_PERIOD_MAX_MS 40U
#define SPEED_PID_WINDOW_RATIO  3U     ///< PID period is shortened when it exceeds this multiple of the window.

/* Edge timing at low speed (A/B encoder) */
#define EDGE_TIMEOUT_MS       250U     ///< No encoder edge for this time -> speed 0.
#define EDGE_MODE_ENTER_RPM   400      ///< Below this window speed [rpm] use edge timing.
#define EDGE_MODE_EXIT_RPM    600      ///< Above this window speed [rpm] use window counting.

/* ===========================================================================
 * Position controller (outermost loop, position_control.cpp)
 * ======================================================================== */

/// Direction of the encoder relative to the motor: +1 if a positive speed/pwm
/// command makes the encoder count up (rpm and dist > 0), -1 if it counts down
/// (motor leads or encoder swapped). Only position control depends on it.
/// Check: "pwm:5000;rpm:0;" -> sign of rpm. Test setup board 3: -1.
#define MOTOR_ENCODER_POLARITY (-1)

#define POSITION_KP_DEFAULT 600.0f     ///< Proportional gain [rpm per revolution] (USB "pkp").
#define POSITION_KI_DEFAULT 0.0f       ///< Integral gain [rpm per revolution*s] (USB "pki").
#define POSITION_KD_DEFAULT 0.0f       ///< Derivative gain [rpm*s per revolution] (USB "pkd").
#define POSITION_MAX_RPM_DEFAULT 3000.0f ///< Maximum speed [rpm], also integrator limit (USB "vmax").
#define POSITION_SPEED_LIMIT_RPM 8000.0f ///< Highest allowed vmax [rpm].
#define POSITION_ACCEL_DEFAULT 3000.0f ///< Acceleration ramp [rpm/s] (USB "acc").
#define POSITION_DECEL_DEFAULT 3000.0f ///< Deceleration ramp and braking distance [rpm/s] (USB "dec").
/// Target reached (motor stopped and braked) inside +-this distance or when
/// passed [revolutions] (20 counts).
#define POSITION_TOLERANCE_REV 0.01f
#define POSITION_RELEASE_FACTOR 2.0f   ///< Control resumes beyond this multiple of the tolerance.
/// Approach mode: minimum speed towards the target [rpm]; 0 = off (USB "pmin").
/// For tuning with load.
#define POSITION_APPROACH_RPM_DEFAULT 0.0f
/// Brake trigger point: the motor is stopped when the remaining distance is
/// within tolerance + lead distance * measured speed / reference speed;
/// compensates the slide after braking. Lead distance [rev] at the reference
/// speed (USB "blead"); 0 = stop at the target.
#define POSITION_BRAKE_LEAD_REV_DEFAULT 0.0f
#define POSITION_BRAKE_LEAD_REFERENCE_RPM 1000.0f ///< Speed [rpm] at which the lead distance applies.
/// After a stop while moving (the motor slides on), control resumes beyond
/// this distance [revolutions].
#define POSITION_PASSED_RELEASE_REV 0.1f
/// Reaction time of the speed loop [s] counted into the braking distance: braking
/// starts this much earlier, so the lagging motor speed does not overshoot.
#define POSITION_BRAKING_LAG_S 0.2f

/* ===========================================================================
 * Speed controller (middle loop, main.cpp)
 * ======================================================================== */

#define SPEED_KP_DEFAULT 2.0f          ///< Proportional gain [mA/rpm] (USB "kp").
#define SPEED_KI_DEFAULT 10.0f         ///< Integral gain [mA/(rpm*s)] (USB "ki").
#define SPEED_KD_DEFAULT 0.0f          ///< Derivative gain [mA*s/rpm] (USB "kd").
#define DERIV_CUTOFF_DEFAULT_HZ 5.0f   ///< Cutoff of the low pass in the derivative path [Hz] (USB "kdf").
/// Maximum change of the speed PID output (= current target) per second [mA/s]
/// (0 -> 7 A in 0.35 s).
#define PID_OUTPUT_RATE_LIMIT 20000.0f
/// Default friction feed-forward current [mA], added to the current target at low speed (USB "iff").
#define FRICTION_FF_DEFAULT_MA 300.0f
/// Speed setpoint [rpm] at which the friction feed-forward has faded out to 0.
#define FRICTION_FF_FADE_RPM 600.0f

/* ===========================================================================
 * Current controller (inner loop, current_control.cpp)
 * ======================================================================== */

/// Current loop rate = PWM frequency: 72 MHz / (2 * ARR 3600), centre-aligned TIM3.
#define CURRENT_LOOP_HZ 10000.0f
/// Upper limit of the current target [mA] (also the default of the "imax" command).
#define CURRENT_LIMIT_MA 7000.0f
#define CURRENT_KP_DEFAULT 0.5f        ///< Proportional gain [duty counts per mA] (USB "ckp").
#define CURRENT_KI_DEFAULT 500.0f      ///< Integral gain [duty counts per mA*s] (USB "cki").
/// With target 0, readings below this value are raised to it so the duty always
/// decays to 0 (with cki 500: about 50000 duty counts/s = full duty in 0.65 s) [mA].
#define CURRENT_ZERO_DECAY_MA 100.0f

/* ===========================================================================
 * Analog measurement hardware (analog.c)
 * ======================================================================== */

/* Motor current sense path (schematic):
 *   R1 shunt (4-wire) carries the motor current during the PWM on-phase.
 *   IC3 (MCP6006) differential amplifier, symmetric for both inputs:
 *     input resistors R4 / R5, feedback / reference R6+R7 / R37+R40 (2 x 100k each)
 *   U_adc = I_motor * RSHUNT * GAIN  ->  I_motor = U_adc / (RSHUNT * GAIN)
 */
#define CURR_R1 0.005f                 ///< Current shunt [Ohm] (R1).
#define CURR_R_INPUT 10000.0f          ///< Amplifier input resistor [Ohm] (R4, R5).
#define CURR_R_FEEDBACK 200000.0f      ///< Amplifier feedback/reference resistor [Ohm] (R6+R7, R37+R40: 2 x 100k).

/* Battery voltage sense path (schematic):
 *   +BATT -- R14 -- R15 --+-- R16 -- GND        divider, filtered by C18, clamped by D3
 *                         |
 *                         +-- IC6 (MCP6006) +IN   non-inverting amplifier,
 *                             OUT -> Batt_Sense   feedback R17 (OUT -> -IN), R18 (-IN -> GND)
 *   U_adc = U_batt / R_DIVIDER * BATTGAIN  ->  U_batt = U_adc * R_DIVIDER / BATTGAIN
 */
#define BATT_R14 10000.0f              ///< Divider upper resistor 1 [Ohm] (R14).
#define BATT_R15 10000.0f              ///< Divider upper resistor 2 [Ohm] (R15).
#define BATT_R16 1000.0f               ///< Divider lower resistor [Ohm] (R16).
#define BATT_R17 100000.0f             ///< Op-amp feedback resistor OUT -> -IN [Ohm] (R17).
#define BATT_R18 100000.0f             ///< Op-amp resistor -IN -> GND [Ohm] (R18).

/* ===========================================================================
 * ADC sampling (analog.c)
 * ======================================================================== */

/// ADC trigger (TIM3 CCR1) position relative to the commanded end of the motor
/// pulse [timer ticks, 72 MHz]; positive = before, negative = after the end.
/// The shunt current rises nearly linearly from ~0 during the real on-phase
/// (inductive ramp, the driver switches on 3..4 us late) and the measured
/// signal peaks ~1.4 us after the commanded end (driver switch-off delay),
/// for every duty cycle (measured: maxima at -91..-117 ticks for pwm 4000..8000;
/// both directions read within 0..4 % at -100).
/// -100 ticks samples this peak, so the current loop regulates the peak motor
/// current of each PWM period (peak current mode).
#define ADC_TRIGGER_LEAD_TICKS (-100)
/// PWM periods between two battery/VREFINT conversions (10 at 10 kHz = 1 ms).
#define ANALOG_INJECTED_PERIODS 10U

/* ===========================================================================
 * USB communication (main.cpp)
 * ======================================================================== */

#define RX_BUFFER_SIZE 100U            ///< Size of the USB command buffer [bytes].
#define COMMAND_POLL_PERIOD_MS 75U     ///< Interval of the USB command polling [ms].
#define HOST_KEEPALIVE_MS 1000         ///< Motor keeps running this long after the last command [ms].
#define USB_INIT_ATTEMPTS 5            ///< Attempts to start the USB virtual COM port.
#define USB_INIT_RETRY_DELAY_MS 750U   ///< Wait time after every USB start attempt [ms].
#define TELEMETRY_DEBUG_RATE_HZ 20.0f  ///< Rate of all telemetry streams after debug:1 [Hz].

/* ===========================================================================
 * Servo (servo.c)
 * ======================================================================== */

#define SERVONEUTRAL 4909              ///< Compare value for the servo centre position.
#define SERVOPOSSPAN 1636              ///< Compare value offset for full positive deflection (+1.0).
#define SERVONEGSPAN 1636              ///< Compare value offset for full negative deflection (-1.0).

#endif /* INC_CONFIG_H_ */
