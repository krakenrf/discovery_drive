/*
 * Firmware for the discovery-drive satellite dish rotator.
 * Serial Manager - Manage serial rotctl connections.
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

#ifndef SERIAL_MANAGER_H
#define SERIAL_MANAGER_H

// System includes
#include <Arduino.h>
#include <Preferences.h>

// Custom includes
#include "motor_controller.h"
#include "logger.h"

class WiFiManager;
class WeatherPoller;
class WebServerManager;  // web_server.h includes this header, so only declared here

class SerialManager {
public:
    // Constructor
    SerialManager(Preferences& prefs, MotorSensorController& motorController, Logger& logger);

    // Core functionality
    void begin();
    void runSerialLoop();
    void setWiFiManager(WiFiManager* wm);
    void setWeatherPoller(WeatherPoller* wp);
    void setWebServerManager(WebServerManager* ws);   // for RESET_WEB_PW (live login clear)

    // Public state variables
    std::atomic<bool> serialActive = false;

private:
    // Dependencies
    Preferences& _preferences;
    MotorSensorController& _motorSensorCtrl;
    Logger& _logger;
    WiFiManager* _wifiManager = nullptr;
    WeatherPoller* _weatherPoller = nullptr;
    WebServerManager* _webServerManager = nullptr;

    // Core functionality helpers
    void readSerialInput();
    void processCommand();
    void updateSerialActivityStatus();
    void resetInputBuffer();

    // Command processing methods
    bool processStopCommands();
    bool processPositionQueries();
    bool processPositionCommands();
    bool processCalibrationCommands();
    bool refuseIfHardStop(const char* what);
    bool processWiFiCommands(const String& input);
    bool processSystemCommands();

    // Utility methods
    void parseAndSetPosition();
    static bool parsePositionCommand(const String& line, bool& hasAz, float& az, bool& hasEl, float& el);
    static int positionQueryMask(const String& line);  // 1 = AZ, 2 = EL, 3 = both, 0 = not a query
    float validateAndCleanAzimuth(float az);
    float validateAndCleanElevation(float el);
    float displayElevation(float internalEl);
    void printStatusInfo();
    void printTaskStacks();   // STACKS
    void updateSerialActivity();

    // Configuration constants
    static constexpr unsigned long _serialActiveTimeout = 10000;  // 10 seconds timeout

    // Serial communication state
    String _inputString = "";
    bool _stringComplete = false;
    bool _inputOverflow = false;            // current line exceeded the buffer; drop it
    unsigned long _lastSerialActivity = 0;  // Timestamp of last serial activity
};

#endif // SERIAL_MANAGER_H