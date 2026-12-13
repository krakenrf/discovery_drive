/*
 * Firmware for the discovery-drive satellite dish rotator.
 * Stellarium Poller - Poll the stellarium web data interface and send
 * control information to the motors.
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

#ifndef STELLARIUM_POLLER_H
#define STELLARIUM_POLLER_H

// System includes
#include <Preferences.h>
#include <HTTPClient.h>
#include <atomic>

// Custom includes
#include "motor_controller.h"
#include "logger.h"

class StellariumPoller {
public:
    // Constructor
    StellariumPoller(Preferences& prefs, MotorSensorController& motorController, Logger& logger);

    // Core functionality
    void begin();
    void runStellariumLoop(bool serialActive, bool rotctlClientActive, bool wifiConnected);

    // Connection status getters and setters
    bool getStellariumConnActive();
    void setStellariumConnActive(bool on);

    // Stellarium mode getters and setters
    bool getStellariumOn();
    void setStellariumOn(bool on);

private:
    // Dependencies
    Preferences& _preferences;
    MotorSensorController& _motorSensorCtrl;
    Logger& _logger;

    // State variables (thread-safe)
    std::atomic<bool> _stellariumOn = false;
    std::atomic<bool> _stellariumConnActive = false;

    // Poll problems, logged through shouldLogPollProblem() (PollStellarium task only,
    // so plain members). POLL_PROBLEM_NONE = nothing logged since the last good poll.
    enum PollProblem : uint8_t {
        POLL_PROBLEM_NONE = 0,
        POLL_PROBLEM_WIFI,         // WiFi disconnected
        POLL_PROBLEM_HTTP_BEGIN,   // HTTP begin failed
        POLL_PROBLEM_HTTP_REQUEST, // HTTP request failed
        POLL_PROBLEM_NO_DATA,      // no Az./Alt. in the response
        POLL_PROBLEM_FORMAT,       // Az./Alt. without '/'
        POLL_PROBLEM_NOT_USABLE    // Az./Alt. that does not parse or is out of range
    };
    static constexpr unsigned long POLL_PROBLEM_LOG_INTERVAL_MS = 60000;
    PollProblem _lastLoggedProblem = POLL_PROBLEM_NONE;
    unsigned long _lastProblemLogMs = 0;

    // Core functionality helpers
    bool shouldLogPollProblem(PollProblem kind);
    bool shouldPollStellarium(bool serialActive, bool rotctlClientActive);
    bool pollStellariumData();
    bool processApiResponse(const String& payload);

    // Utility methods
    String getValue(String data, String start, String end);
    static bool parseDMS(String dms, double& out);
    static bool parsePlainNumber(const String& s, double& out);
};

#endif // STELLARIUM_POLLER_H