/*
 * communication.hpp
 *
 *  Created on: Aug 18, 2025
 *      Author: Laptop
 *
 * @brief Parser for the ASCII command protocol received over the USB virtual
 *        COM port.
 *
 * Command format: a sequence of "key:value;" pairs, e.g.
 *     "speed:120;active:1;kp:3.5;"
 * Every pair must be terminated by ';'. The value is parsed as float.
 */

#ifndef INC_COMMUNICATION_HPP_
#define INC_COMMUNICATION_HPP_

#include <stdlib.h>
#include <string.h>
#include <ctype.h>

#define MAX_PAIRS 100           ///< Maximum number of key/value pairs stored per command string.
#define MAX_KEY_LENGTH 25       ///< Maximum key length including the terminating '\0'.
#define MAX_SEGMENT_LENGTH 20   ///< Buffer for one "key:value" segment incl. '\0'; longer segments are skipped.

/**
 * @brief A single parsed "key:value" pair.
 */
typedef struct {
    char key[MAX_KEY_LENGTH]; ///< Null-terminated key string, e.g. "speed".
    float value;              ///< Numeric value following the ':'.
} KeyValue;

/**
 * @brief List of parsed key/value pairs.
 */
typedef struct {
    KeyValue pairs[MAX_PAIRS]; ///< Parsed pairs in order of appearance.
    size_t count;              ///< Number of valid entries in pairs[].
} KeyValueList;

/**
 * @brief Parse a command string of the form "key1:val1;key2:val2;..." into a list.
 *
 * @param command Null-terminated input string.
 * @param list    Output list; it is cleared before parsing.
 * @return Number of key/value pairs found.
 */
int parseString(const char* command, KeyValueList* list);

#endif /* INC_COMMUNICATION_HPP_ */
