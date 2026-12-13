/*
 * Firmware for the discovery-drive satellite dish rotator.
 * Logger - Enable logging levels and logging to the web UI and over serial.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "logger.h"
#include <esp_random.h>

// =============================================================================
// CONSTRUCTOR AND INITIALIZATION
// =============================================================================

Logger::Logger(Preferences& prefs) : _preferences(prefs) {
}

void Logger::begin() {
    // Create mutex for thread-safe log access
    _logMessagesMutex = xSemaphoreCreateMutex();

    // Web log boot id (never 0, the page's "no position yet"). The bootloader mixes
    // hardware noise into the random number generator at every boot, so it differs
    // from boot to boot even before the WiFi start.
    uint32_t bootId = esp_random();
    _logBootId = (bootId != 0) ? bootId : 1;
    
    // Load saved debug level from preferences
    int savedDebugLevel = _preferences.getInt("debugLevel", 1);
    _currentDebugLevel = savedDebugLevel;
    
    // Load saved serial output setting from preferences (set directly, don't use setter during init)
    bool savedSerialOutputDisabled = _preferences.getBool("serialDisabled", false);
    _serialOutputDisabled = savedSerialOutputDisabled;
    
    info("Logger initialized with debug level: " + String(savedDebugLevel) + 
         ", serial output " + String(savedSerialOutputDisabled ? "disabled" : "enabled"));
}

// =============================================================================
// CORE FUNCTIONALITY
// =============================================================================

void Logger::logMessage(LogLevel level, const String& message) {
    // Check if message should be logged based on current debug level
    if (level > _currentDebugLevel) {
        return;
    }
    
    String levelStr = getLevelString(level);
    String fullMessage = levelStr + message;
    
    // Output to Serial console only if not disabled
    if (!_serialOutputDisabled) {
        Serial.println(fullMessage);
    }
    
    // Add to web log buffer for web interface
    addToWebLog(fullMessage);
}

// =============================================================================
// DEBUG LEVEL MANAGEMENT
// =============================================================================

void Logger::setDebugLevel(int level) {
    if (level >= LOG_NONE && level <= LOG_VERBOSE) {
        _currentDebugLevel = level;
        _preferences.putInt("debugLevel", level);
        info("Debug level changed to: " + String(level));
    }
}

int Logger::getDebugLevel() {
    return _currentDebugLevel;
}

// =============================================================================
// SERIAL OUTPUT CONTROL
// =============================================================================

void Logger::setSerialOutputDisabled(bool disabled) {
    _serialOutputDisabled = disabled;
    _preferences.putBool("serialDisabled", disabled);
    info("Serial output " + String(disabled ? "disabled" : "enabled"));
}

bool Logger::getSerialOutputDisabled() {
    return _serialOutputDisabled;
}

// =============================================================================
// WEB INTERFACE METHODS
// =============================================================================

// The buffer holds positions [start, total), start = total - held. Positions are
// compared modulo 2^32: pos up to 2^31 ahead of total is "ahead" (not from this log),
// anything else is behind total by (total - pos).
String Logger::readLogLocked(uint32_t pos, uint32_t& newPos, uint32_t& missed) {
    const uint32_t total = _logTotal;
    const uint32_t held = _logFull ? (uint32_t)LOG_BUFFER_SIZE : total;
    const uint32_t start = total - held;
    newPos = total;
    missed = 0;

    uint32_t from = pos;
    bool older = false;    // pos was overwritten before it was read
    bool fromStart = false;
    uint32_t ahead = pos - total;
    if (ahead != 0 && ahead < 0x80000000u) {
        fromStart = true;                      // not a position of this log (be safe)
    } else if (total - pos > held) {
        older = true;
        fromStart = true;
        missed = (total - pos) - held;
    }
    if (fromStart) from = start;

    uint32_t len = total - from;
    // The oldest byte of a full buffer can be in the middle of a line (the start of
    // that line was overwritten): skip to just after the first '\n'. A position that
    // was handed out is always at a line boundary, so pos == start is read as it is.
    if (fromStart && _logFull) {
        uint32_t skip = len;   // no '\n' at all: nothing complete to return
        for (uint32_t k = 0; k < len; k++) {
            if (_logBuffer[(from + k) % LOG_BUFFER_SIZE] == '\n') {
                skip = k + 1;
                break;
            }
        }
        from += skip;
        len -= skip;
        if (older) missed += skip;
    }

    String result;
    if (len > 0) {
        result.reserve(len);
        uint32_t index = from % LOG_BUFFER_SIZE;
        uint32_t first = (uint32_t)LOG_BUFFER_SIZE - index;   // up to the end of the array
        if (first > len) first = len;
        result.concat(_logBuffer + index, first);
        if (len > first) result.concat(_logBuffer, len - first);
    }
    return result;
}

String Logger::getLogSince(uint32_t pos, uint32_t& newPos, uint32_t& missed) {
    newPos = pos;   // mutex busy: nothing read, the caller asks again from pos
    missed = 0;
    String result;
    if (_logMessagesMutex != NULL && xSemaphoreTake(_logMessagesMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        result = readLogLocked(pos, newPos, missed);
        xSemaphoreGive(_logMessagesMutex);
    }
    return result;
}

String Logger::getNewLogMessages(uint32_t* newPos) {
    String result;
    if (_logMessagesMutex != NULL && xSemaphoreTake(_logMessagesMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        uint32_t next = 0, missed = 0;
        result = readLogLocked(_logLegacyPos, next, missed);
        _logLegacyPos = next;
        if (newPos != nullptr) *newPos = next;
        xSemaphoreGive(_logMessagesMutex);
    } else if (newPos != nullptr) {
        *newPos = 0;
    }
    return result;
}

void Logger::addToWebLog(const String& message) {
    if (_logMessagesMutex == NULL) {
        return;
    }

    if (xSemaphoreTake(_logMessagesMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        // Format: "[millis] message\n"
        char prefix[16];
        int prefixLen = snprintf(prefix, sizeof(prefix), "[%lu] ", millis());

        // Write prefix + message + newline into circular buffer
        const char* parts[] = { prefix, message.c_str(), "\n" };
        size_t lengths[] = { (size_t)prefixLen, message.length(), 1 };

        for (int p = 0; p < 3; p++) {
            const char* src = parts[p];
            size_t len = lengths[p];
            for (size_t i = 0; i < len; i++) {
                _logBuffer[_logTotal % LOG_BUFFER_SIZE] = src[i];
                _logTotal++;
                if (_logTotal >= LOG_BUFFER_SIZE) _logFull = true;
            }
        }

        xSemaphoreGive(_logMessagesMutex);
    }
}

// =============================================================================
// UTILITY METHODS
// =============================================================================

String Logger::getLevelString(LogLevel level) {
    switch (level) {
        case LOG_ERROR:   return "[ERROR] ";
        case LOG_WARN:    return "[WARN]  ";
        case LOG_INFO:    return "[INFO]  ";
        case LOG_DEBUG:   return "[DEBUG] ";
        case LOG_VERBOSE: return "[VERB]  ";
        default:          return "[LOG]   ";
    }
}