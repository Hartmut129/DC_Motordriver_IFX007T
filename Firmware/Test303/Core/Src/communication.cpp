/*
 * communication.cpp
 *
 *  Created on: Aug 18, 2025
 *      Author: Laptop
 *
 * @brief Implementation of the "key:value;" command parser (see communication.h).
 */


#include "communication.h"

/**
 * @brief Parse a command string of the form "key1:val1;key2:val2;..." into a list.
 *
 * Processing rules:
 *  - The string is split at every ';'. Text after the last ';' is ignored.
 *  - Empty segments (";;") are skipped.
 *  - Segments of 20 characters or more are skipped (local buffer size).
 *  - Segments without ':' are skipped.
 *  - The value is converted with strtof(); invalid numbers result in 0.0.
 *  - Keys longer than MAX_KEY_LENGTH-1 are truncated.
 *  - At most MAX_PAIRS pairs are stored, further pairs are ignored.
 *
 * @param command Null-terminated input string.
 * @param list    Output list; list->count is reset to 0 before parsing.
 * @return Number of key/value pairs stored in the list.
 */
int parseString(const char* command, KeyValueList* list) {

    list->count = 0;

    const char* start = command;   // start of the current segment
    const char* end;               // position of the ';' terminating the segment

    while ((end = strchr(start, ';')) != NULL) {
        size_t segment_length = end - start;
        if (segment_length == 0) {          // empty segment, e.g. ";;"
            start = end + 1;
            continue;
        }

        // Local copy of the segment so it can be split in place
        char segment[20];
        if (segment_length >= sizeof(segment)) { //test for bufferoverflow
            start = end + 1;
            continue;
        }

        strncpy(segment, start, segment_length);
        segment[segment_length] = '\0';

        // Split "key:value" at the ':'
        char* delimiter = strchr(segment, ':');
        if (delimiter) {
            *delimiter = '\0';              // terminate the key
            char* key = segment;
            char* value_str = delimiter + 1;

            float value = strtof(value_str, NULL);
            if (list->count < MAX_PAIRS) {
                // Store the pair, key truncated to MAX_KEY_LENGTH-1 characters
                strncpy(list->pairs[list->count].key, key, MAX_KEY_LENGTH - 1);
                list->pairs[list->count].key[MAX_KEY_LENGTH - 1] = '\0';
                list->pairs[list->count].value = value;
                list->count++;
            }
        }
        start = end + 1;                    // continue after the ';'
    }

    return list->count;
}
