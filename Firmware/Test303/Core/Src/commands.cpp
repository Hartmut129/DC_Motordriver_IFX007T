/*
 * commands.cpp
 *
 * @brief Decoding of the ASCII commands received over the USB virtual COM port.
 *        See commands.hpp for the list of known keys.
 */

#include "commands.hpp"

#include <string.h>
#include <limits.h>

#include "communication.hpp"

// Every command needs its own bit in receivedMask
static_assert(CMD_COUNT <= sizeof(CommandSet::receivedMask) * CHAR_BIT, "receivedMask has one bit per command");

/// Key string of every command, in CommandId order.
static const char *const commandKeys[CMD_COUNT] = {
	"speed",	// CMD_SPEED
	"steering", // CMD_STEERING
	"active",	// CMD_ACTIVE
	"brake",	// CMD_BRAKE
	"kp",		// CMD_KP
	"ki",		// CMD_KI
	"kd",		// CMD_KD
	"kdf",		// CMD_KDF
	"pwm",		// CMD_PWM
	"debug",	// CMD_DEBUG
	"ckp",		// CMD_CKP
	"cki",		// CMD_CKI
	"imax",		// CMD_IMAX
	"iff",		// CMD_IFF
	"amp",		// CMD_AMP
	"volt",		// CMD_VOLT
	"rpm",		// CMD_RPM
	"dist",		// CMD_DIST
	"y",		// CMD_Y
	"setpoint", // CMD_SETPOINT
	"ts",		// CMD_TS
	"tp",		// CMD_TP
	"pos",		// CMD_POS
	"pkp",		// CMD_PKP
	"pki",		// CMD_PKI
	"pkd",		// CMD_PKD
	"vmax",		// CMD_VMAX
	"acc",		// CMD_ACC
	"dec",		// CMD_DEC
	"pmin",		// CMD_PMIN
	"blead",	// CMD_BLEAD
};

/// Split key/value pairs of the last command string.
static KeyValueList pairList;

uint8_t parseCommands(const char *text, CommandSet &commands)
{
	commands.receivedMask = 0;
	uint8_t knownCount = 0;

	size_t pairCount = (size_t)parseString(text, &pairList);

	// Look up every received key in the command table and store its value
	for (size_t pairIndex = 0; pairIndex < pairCount; pairIndex++)
	{
		const KeyValue &pair = pairList.pairs[pairIndex];
		for (uint8_t id = 0; id < CMD_COUNT; id++)
		{
			if (strcmp(pair.key, commandKeys[id]) == 0)
			{
				commands.value[id] = pair.value;
				commands.receivedMask |= (uint32_t)(1UL << id); // mark command as received
				knownCount++;
				break;
			}
		}
	}

	return knownCount;
}
