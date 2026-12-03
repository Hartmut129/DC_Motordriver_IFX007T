/*
 * commands.hpp
 *
 * @brief Decoding of the ASCII commands received over the USB virtual COM port.
 *
 * The received text ("key:value;key:value;...") is split by parseString()
 * (communication.hpp) and every known key is stored in a CommandSet. This module
 * has no knowledge of the motor, controller or servo; the caller decides what
 * to do with the decoded values.
 *
 * Known keys:
 *   speed    - speed setpoint [RPM], sign selects direction
 *   steering - servo position -1..1
 *   active   - on: enable motor driver, off: disable
 *   brake    - on: stop motor (braked), reset PID, clear speed setpoint and pwm;
 *              off: enable driver
 *   kp/ki/kd - PID gains
 *   kdf      - cutoff [Hz] of the low pass in the PID derivative path (0 = off)
 *   pwm      - open-loop PWM compare value (sign = direction), 0 = back to PID
 *   debug    - on: all telemetry streams at 20 Hz, run without keep-alive;
 *              off: all streams off (only on a change of the debug state)
 *   ckp/cki  - gains of the inner current PI (duty counts per mA, per mA*s)
 *   imax     - current limit [A] of the speed control (0 .. 7 A)
 *   iff      - friction feed-forward current [A] at low speed (0 = off)
 * Position control (see position_control.hpp):
 *   pos      - target position [motor revolutions, frame of "dist"]; switches
 *              to position control (speed or pwm switch back)
 *   pkp/pki/pkd - position PID gains [rpm/rev, rpm/(rev*s), rpm*s/rev]
 *   vmax     - maximum speed [rpm] of position control (integrator limit too)
 *   acc/dec  - acceleration / deceleration ramp [rpm/s]
 *   pmin     - approach speed [rpm]: minimum speed towards the target (0 = off)
 *   blead    - brake lead distance [rev] at 1000 rpm: the motor is stopped this
 *              far before the target, linear in the measured speed (0 = at the target)
 * Telemetry requests (see telemetry.h), value = rate [Hz]: 0 = one-shot,
 * > 0 = stream, < 0 = stop the stream:
 *   amp      - motor current [A]
 *   volt     - battery voltage [V]
 *   rpm      - motor speed [rpm]
 *   dist     - distance [revolutions]
 *   y        - current target of the speed PID [mA]
 *   setpoint - speed setpoint [rpm]
 *   ts / tp  - speed window / speed PID period [ms]
 * A switch value counts as "on" when it is >= COMMAND_SWITCH_THRESHOLD.
 * Unknown keys are ignored. If a key appears more than once, the last value wins.
 */

#ifndef INC_COMMANDS_HPP_
#define INC_COMMANDS_HPP_

#include <stdint.h>

/// Switch commands (active, brake, debug) are "on" at or above this value.
#define COMMAND_SWITCH_THRESHOLD 0.5f

/// Identifier of every known command key (index into CommandSet::value).
enum CommandId : uint8_t
{
	CMD_SPEED,
	CMD_STEERING,
	CMD_ACTIVE,
	CMD_BRAKE,
	CMD_KP,
	CMD_KI,
	CMD_KD,
	CMD_KDF,
	CMD_PWM,
	CMD_DEBUG,
	CMD_CKP,
	CMD_CKI,
	CMD_IMAX,
	CMD_IFF,
	CMD_AMP,
	CMD_VOLT,
	CMD_RPM,
	CMD_DIST,
	CMD_Y,
	CMD_SETPOINT,
	CMD_TS,
	CMD_TP,
	CMD_POS,
	CMD_PKP,
	CMD_PKI,
	CMD_PKD,
	CMD_VMAX,
	CMD_ACC,
	CMD_DEC,
	CMD_PMIN,
	CMD_BLEAD,
	CMD_COUNT ///< Number of known commands (not a command).
};

/**
 * @brief Decoded command values of one received command string.
 */
struct CommandSet
{
	uint32_t receivedMask;  ///< Bit n set = command with CommandId n was received.
	float value[CMD_COUNT]; ///< Value per command; valid only if its bit is set.

	/** @brief true if the command was contained in the received string. */
	bool has(CommandId id) const { return (receivedMask >> id) & 1U; }
	/** @brief Received value of the command (only valid if has(id)). */
	float get(CommandId id) const { return value[id]; }
	/** @brief Switch interpretation of the value: true if >= COMMAND_SWITCH_THRESHOLD. */
	bool isOn(CommandId id) const { return value[id] >= COMMAND_SWITCH_THRESHOLD; }
};

/**
 * @brief Decode a received command string.
 * @param text     Null-terminated command string "key:value;...".
 * @param commands Output; cleared first, then filled with all known keys found.
 * @return Number of known commands found (unknown keys are not counted).
 */
uint8_t parseCommands(const char *text, CommandSet &commands);

#endif /* INC_COMMANDS_HPP_ */
