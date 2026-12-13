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

#ifndef LOGGER_H
#define LOGGER_H

// System includes
#include <Arduino.h>
#include <Preferences.h>
#include <atomic>

// Log level enumeration
enum LogLevel {
    LOG_NONE = 0,
    LOG_ERROR = 1,
    LOG_WARN = 2,
    LOG_INFO = 3,
    LOG_DEBUG = 4,
    LOG_VERBOSE = 5
};

class Logger {
public:
    // Constructor
    Logger(Preferences& prefs);

    // Core functionality
    void begin();
    void logMessage(LogLevel level, const String& message);

    // Debug level management
    void setDebugLevel(int level);
    int getDebugLevel();

    // Serial output control
    void setSerialOutputDisabled(bool disabled);
    bool getSerialOutputDisabled();

    // Web interface methods. The web log is read by position, without removing
    // anything: every reader (browser tab, script) keeps its own position, so a lost
    // reply or a second tab no longer loses lines. A position counts the bytes ever
    // written to the web log this boot (uint32_t, wraps after 4 GB; the arithmetic
    // is modulo 2^32).
    // Lines written since pos, up to now; newPos = the position to ask for next time.
    // missed = bytes between pos and the oldest byte still held (overwritten before
    // they were read). A read that starts at the oldest byte of a full buffer skips
    // the partial first line. A pos ahead of the log is read from the oldest byte.
    String getLogSince(uint32_t pos, uint32_t& newPos, uint32_t& missed);
    // For callers without a position (an older cached page, curl): what was written
    // since the last call of this function (one shared cursor). Optionally the
    // position after the read.
    String getNewLogMessages(uint32_t* newPos = nullptr);
    // Random per boot, never 0: a position is only valid with the boot id it came with
    uint32_t getLogBootId() const { return _logBootId.load(); }

    // Convenience logging methods
    void error(const String& message) { logMessage(LOG_ERROR, message); }
    void warn(const String& message) { logMessage(LOG_WARN, message); }
    void info(const String& message) { logMessage(LOG_INFO, message); }
    void debug(const String& message) { logMessage(LOG_DEBUG, message); }
    void verbose(const String& message) { logMessage(LOG_VERBOSE, message); }

private:
    // Dependencies
    Preferences& _preferences;

    // Configuration
    std::atomic<int> _currentDebugLevel = 1;  // Default to ERROR level
    std::atomic<bool> _serialOutputDisabled = false;  // Default to enabled

    // Thread synchronization
    SemaphoreHandle_t _logMessagesMutex = NULL;

    // Web log state — fixed circular buffer (no heap fragmentation), never cleared by
    // a read. It holds the last min(bytes written, LOG_BUFFER_SIZE) bytes; the byte at
    // position p is _logBuffer[p % LOG_BUFFER_SIZE]. All under _logMessagesMutex.
    static constexpr size_t LOG_BUFFER_SIZE = 4096;   // a power of two (divides 2^32)
    static_assert((LOG_BUFFER_SIZE & (LOG_BUFFER_SIZE - 1)) == 0, "LOG_BUFFER_SIZE must be a power of two");
    char _logBuffer[LOG_BUFFER_SIZE];
    uint32_t _logTotal = 0;       // bytes ever written (the next write position)
    bool _logFull = false;        // true once LOG_BUFFER_SIZE bytes were written
    uint32_t _logLegacyPos = 0;   // getNewLogMessages() cursor
    std::atomic<uint32_t> _logBootId{0};   // set in begin()

    // getLogSince() with the mutex held
    String readLogLocked(uint32_t pos, uint32_t& newPos, uint32_t& missed);

    // Utility methods
    void addToWebLog(const String& message);
    String getLevelString(LogLevel level);
};

// Helper to safely copy strings into fixed-size char buffers
static inline void safeCopy(char* dst, const char* src, size_t dstSize) {
    if (dstSize == 0) return;
    strncpy(dst, src ? src : "", dstSize - 1);
    dst[dstSize - 1] = '\0';
}

#endif // LOGGER_H