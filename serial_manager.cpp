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

// Implements the EasyComm II Serial Protocol

#include "serial_manager.h"
#include "wifi_manager.h"
#include "weather_poller.h"
#include "web_server.h"
#include "net_ports.h"
#include "storage_status.h"
#include "restart_request.h"
#include <esp_heap_caps.h>   // heap_caps_get_allocated_size (STACKS)

// =============================================================================
// CONSTRUCTOR AND INITIALIZATION
// =============================================================================

SerialManager::SerialManager(Preferences& prefs, MotorSensorController& motorSensorCtrl, Logger& logger)
    : _preferences(prefs), _motorSensorCtrl(motorSensorCtrl), _logger(logger) {
}

void SerialManager::begin() {
    _inputString.reserve(64);  // Reserve space for input string
    _stringComplete = false;
    _logger.info("SerialManager initialized");
}

// =============================================================================
// CORE FUNCTIONALITY
// =============================================================================

void SerialManager::runSerialLoop() {
    readSerialInput();
    
    if (_stringComplete) {
        if (_inputOverflow) {
            // Never execute a truncated line (it may end mid-number)
            _inputString.trim();
            if (_inputString.startsWith("AZ") || _inputString.startsWith("EL")) {
                updateSerialActivity();  // a position client is clearly present
            }
            _logger.warn("Serial line longer than 63 characters dropped: " + _inputString + "...");
        } else {
            processCommand();
        }
        resetInputBuffer();
    }

    updateSerialActivityStatus();
}

void SerialManager::readSerialInput() {
    while (Serial.available()) {
        char inChar = (char)Serial.read();

        if (inChar == '\n' || inChar == '\r') {
            _stringComplete = true;
            break;
        }

        if (_inputString.length() < 63) {  // Prevent overflow
            _inputString += inChar;
        } else {
            _inputOverflow = true;  // keep discarding until the terminator
        }
    }
}

void SerialManager::processCommand() {
    _inputString.trim();
    
    if (_inputString.length() == 0) {
        return;
    }

    // Process different command types (stop commands first: never refused)
    if (processStopCommands()) return;
    if (processPositionQueries()) return;
    if (processPositionCommands()) return;
    if (processCalibrationCommands()) return;
    if (processWiFiCommands(_inputString)) return;
    if (processSystemCommands()) return;
    
    // If no command matched, log unknown command
    _logger.warn("Unknown serial command: " + _inputString);
}

// =============================================================================
// COMMAND PROCESSING METHODS
// =============================================================================

bool SerialManager::processPositionQueries() {
    // A line made only of the keywords AZ and/or EL (any whitespace between) is a query
    int query = positionQueryMask(_inputString);

    if (query == 3) {
        Serial.print("AZ");
        Serial.print(_motorSensorCtrl.getCorrectedAngleAz());
        Serial.print(" EL");
        Serial.println(displayElevation(_motorSensorCtrl.getCorrectedAngleEl()));
        updateSerialActivity();
        return true;
    }

    if (query == 1) {
        Serial.print("AZ");
        Serial.println(_motorSensorCtrl.getCorrectedAngleAz());
        updateSerialActivity();
        return true;
    }

    if (query == 2) {
        Serial.print("EL");
        Serial.println(displayElevation(_motorSensorCtrl.getCorrectedAngleEl()));
        updateSerialActivity();
        return true;
    }
    
    if (_inputString.startsWith("STATUS")) {
        printStatusInfo();
        updateSerialActivity();
        return true;
    }
    
    return false;
}

// Stop commands: accepted in safe mode and while the hard stop is latched.
// SA SE / SA / SE stop both axes / AZ only / EL only (each also pauses both
// motors for 100 ms); HARDSTOP ON / HARDSTOP OFF latch / release the hard stop.
bool SerialManager::processStopCommands() {
    if (_inputString == "HARDSTOP ON") {
        updateSerialActivity();
        _motorSensorCtrl.setHardStop(true, "serial");
        Serial.println("HARD STOP ON");
        return true;
    }

    if (_inputString == "HARDSTOP OFF") {
        updateSerialActivity();
        _motorSensorCtrl.setHardStop(false, "serial");
        Serial.println("HARD STOP OFF");
        return true;
    }

    if (_inputString.startsWith("HARDSTOP")) {
        updateSerialActivity();
        Serial.println("Usage: HARDSTOP ON | HARDSTOP OFF");
        return true;
    }

    if (_inputString.startsWith("SA SE")) {
        updateSerialActivity();
        _motorSensorCtrl.haltMotion("serial");
        return true;
    }

    if (_inputString.startsWith("SA")) {
        updateSerialActivity();
        _motorSensorCtrl.haltMotion("serial", true, false);
        return true;
    }

    if (_inputString.startsWith("SE")) {
        updateSerialActivity();
        _motorSensorCtrl.haltMotion("serial", false, true);
        return true;
    }

    return false;
}

// Position commands are refused while the hard stop is latched (prints the reason)
bool SerialManager::refuseIfHardStop(const char* what) {
    if (!_motorSensorCtrl.isHardStop()) return false;
    _motorSensorCtrl.noteHardStopRefusal(what);
    Serial.println("HARD STOP - command blocked");
    return true;
}

bool SerialManager::processPositionCommands() {
    if ((_inputString.startsWith("AZ") && _inputString.length() > 2) || (_inputString.startsWith("EL") && _inputString.length() > 2)) {
        updateSerialActivity();
        if (refuseIfHardStop("serial position command")) return true;
        if (_motorSensorCtrl.isSafeMode()) {
            Serial.println("SAFE MODE - command blocked");
            return true;
        }
        parseAndSetPosition();
        return true;
    }

    if (_inputString.startsWith("HOME")) {
        updateSerialActivity();
        if (refuseIfHardStop("serial HOME command")) return true;
        if (_motorSensorCtrl.isSafeMode()) {
            Serial.println("SAFE MODE - command blocked");
            return true;
        }
        _motorSensorCtrl.setSetPointAz(0);
        _motorSensorCtrl.setSetPointEl(_motorSensorCtrl.getHomeElInternal());
        return true;
    }

    return false;
}

bool SerialManager::processCalibrationCommands() {
    if (_inputString.startsWith("MV_EL")) {
        updateSerialActivity();
        if (refuseIfHardStop("serial calibration jog")) return true;
        if (_motorSensorCtrl.isSafeMode()) {
            Serial.println("SAFE MODE - command blocked");
            return true;
        }
        MotorSensorController::CalJogResult r = _motorSensorCtrl.calMoveMotor(_inputString.substring(5).c_str(), "EL");
        if (r.reason != nullptr) Serial.println(r.reason);
        return true;
    }

    if (_inputString.startsWith("MV_AZ")) {
        updateSerialActivity();
        if (refuseIfHardStop("serial calibration jog")) return true;
        if (_motorSensorCtrl.isSafeMode()) {
            Serial.println("SAFE MODE - command blocked");
            return true;
        }
        MotorSensorController::CalJogResult r = _motorSensorCtrl.calMoveMotor(_inputString.substring(5).c_str(), "AZ");
        if (r.reason != nullptr) Serial.println(r.reason);
        return true;
    }

    if (_inputString.startsWith("CAL_ON")) {
        updateSerialActivity();
        if (_motorSensorCtrl.isSafeMode()) {
            Serial.println("SAFE MODE - command blocked");
            return true;
        }
        _logger.info("CAL MODE ON");
        _motorSensorCtrl.activateCalMode(true);
        return true;
    }

    if (_inputString.startsWith("CAL_OFF")) {
        updateSerialActivity();
        if (_motorSensorCtrl.isSafeMode()) {
            Serial.println("SAFE MODE - command blocked");
            return true;
        }
        _logger.info("CAL MODE OFF");
        _motorSensorCtrl.activateCalMode(false);
        return true;
    }

    if (_inputString.startsWith("CAL_EL")) {
        updateSerialActivity();
        if (_motorSensorCtrl.isSafeMode()) {
            Serial.println("SAFE MODE - command blocked");
            return true;
        }
        _motorSensorCtrl.calibrate_elevation();
        return true;
    }

    return false;
}

void SerialManager::setWiFiManager(WiFiManager* wm) {
    _wifiManager = wm;
}

void SerialManager::setWeatherPoller(WeatherPoller* wp) {
    _weatherPoller = wp;
}

void SerialManager::setWebServerManager(WebServerManager* ws) {
    _webServerManager = ws;
}

bool SerialManager::processWiFiCommands(const String& input) {
    // WIFI_RESET only touches Preferences, so it is handled before the
    // _wifiManager null guard. Its prefix does not overlap WIFI_ON*/WIFI_OFF*.
    if (input.startsWith("WIFI_RESET")) {
        const char* apSsid = _wifiManager ? _wifiManager->getApSsid() : "discoverydrive_HOTSPOT";
        const char* apPassword = _wifiManager ? _wifiManager->getApPassword() : "discoverydrive";

        _preferences.putString("wifi_ssid", "");
        _preferences.putString("wifi_password", "");
        _preferences.putBool("wifiDisabled", false);
        _logger.info("WiFi credentials reset via serial");

        Serial.println("WiFi credentials cleared. Restarting in hotspot mode...");
        Serial.println("Connect to WiFi network: " + String(apSsid));
        Serial.println("Hotspot password: " + String(apPassword));
        Serial.println("Then open http://192.168.4.1" + httpPortSuffix(getNetPorts(_preferences).http) +
                       " and enter new credentials under WiFi Setup.");
        Serial.flush();
        // Through the web task, so it closes its connections first (restart_request.h)
        RestartRequest::restartFromTask();
        return true;
    }

    // PORTS_RESET: HTTP and rotctl ports back to the defaults, then restart. Only
    // touches Preferences and moves nothing, so like WIFI_RESET it is handled
    // before the null guard and never refused (safe mode / hard stop). Exact
    // match: no other serial command starts with "PORTS" (the earlier handlers
    // only take AZ/EL/HOME/STATUS/HARDSTOP/SA/SE/MV_/CAL_ lines).
    if (input == "PORTS_RESET") {
        bool httpOk = _preferences.putInt("http_port", DEFAULT_HTTP_PORT) != 0;
        bool rotctlOk = _preferences.putInt("rotctl_port", DEFAULT_ROTCTL_PORT) != 0;
        if (!httpOk || !rotctlOk) {
            _logger.error("PORTS_RESET: saving the default ports failed");
            Serial.println("Saving the default ports failed - not restarting.");
            return true;
        }
        String hostname = _preferences.getString("hostname", "discoverydrive");
        _logger.info("Ports reset to the defaults via serial (HTTP " + String(DEFAULT_HTTP_PORT) +
                     ", rotctl " + String(DEFAULT_ROTCTL_PORT) + ")");

        Serial.println("Ports reset to the defaults: HTTP " + String(DEFAULT_HTTP_PORT) + ", rotctl " +
                       String(DEFAULT_ROTCTL_PORT) + ". Restarting...");
        Serial.println("Then open http://" + hostname + ".local or http://<device IP> " +
                       "(hotspot mode: http://192.168.4.1).");
        Serial.flush();
        RestartRequest::restartFromTask();
        return true;
    }

    if (!_wifiManager) return false;

    if (input.startsWith("WIFI_OFF_P")) {
        _wifiManager->disableWiFi(true);
        Serial.println("WiFi permanently disabled. Use WIFI_ON_P to re-enable.");
        updateSerialActivity();
        return true;
    }
    if (input.startsWith("WIFI_ON_P")) {
        _wifiManager->enableWiFi(true);
        Serial.println("WiFi permanently enabled.");
        updateSerialActivity();
        return true;
    }
    if (input.startsWith("WIFI_OFF")) {
        _wifiManager->disableWiFi(false);
        Serial.println("WiFi disabled until reboot. Use WIFI_ON to re-enable.");
        updateSerialActivity();
        return true;
    }
    if (input.startsWith("WIFI_ON")) {
        _wifiManager->enableWiFi(false);
        Serial.println("WiFi enabled.");
        updateSerialActivity();
        return true;
    }
    return false;
}

bool SerialManager::processSystemCommands() {
    if (_inputString.startsWith("RESET_WEB_PW")) {
        _preferences.putString("loginUser", "");
        _preferences.putString("loginPassword", "");
        // Also clear the login the web server is using, so it is off at once (the
        // setters take the login mutex, which the web task's login check also takes;
        // a request between the two calls sees one blank field, i.e. login off too)
        bool live = _webServerManager != nullptr &&
                    _webServerManager->setLoginUser("") && _webServerManager->setLoginPassword("");
        _logger.info("Web Interface Password Reset!");
        if (live) {
            Serial.println("Web login cleared - the web interface is open now, no login needed");
        } else {
            Serial.println("Web login cleared from storage - restart the device for it to take effect");
        }
        updateSerialActivity();
        return true;
    }
    
    // Every task's lowest free stack (not part of STATUS: see printTaskStacks())
    if (_inputString == "STACKS") {
        printTaskStacks();
        updateSerialActivity();
        return true;
    }

    if (_inputString.startsWith("PLAY_ODE")) {
        // Enters cal mode and drives the AZ motor: refused like MV_AZ (hard stop, then safe mode)
        if (!refuseIfHardStop("PLAY_ODE")) {
            if (_motorSensorCtrl.isSafeMode()) {
                Serial.println("SAFE MODE - command blocked");
            } else {
                _motorSensorCtrl.playOdeToJoy();
            }
        }
        updateSerialActivity();
        return true;
    }
    
    return false;
}

// =============================================================================
// UTILITY METHODS
// =============================================================================

static bool isSerialSpace(char c) {
    return c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '\v' || c == '\f';
}

static bool startsWithPosKeyword(const char* s) {
    return (s[0] == 'A' && s[1] == 'Z') || (s[0] == 'E' && s[1] == 'L');
}

// Value right after a keyword: optional spaces, then a maximal run of [0-9+-.] that
// strtof must consume completely and that must be finite. No exponents, inf or nan
// (those letters are not in the run, so e.g. "1e39" leaves "e39" behind and fails).
static bool parseSerialValue(const char* s, size_t& i, float& out) {
    while (s[i] == ' ' || s[i] == '\t') i++;
    size_t start = i;
    while ((s[i] >= '0' && s[i] <= '9') || s[i] == '+' || s[i] == '-' || s[i] == '.') i++;
    size_t len = i - start;
    if (len == 0 || len > 31) return false;
    char buf[32];
    memcpy(buf, s + start, len);
    buf[len] = '\0';
    char* end = nullptr;
    float v = strtof(buf, &end);
    if (end != buf + len || !isfinite(v)) return false;
    out = v;
    return true;
}

// Parses a whole position set line (it starts with AZ or EL). AZ and EL may each
// appear at most once, in either order. After each value comes end of line,
// whitespace or the other keyword; after a value and whitespace, anything that is
// not a keyword ends parsing and is ignored (EasyComm "UP000 XXX DN000 XXX").
// Returns false if any keyword present has an invalid value.
bool SerialManager::parsePositionCommand(const String& line, bool& hasAz, float& az, bool& hasEl, float& el) {
    const char* s = line.c_str();
    size_t i = 0;
    hasAz = false;
    hasEl = false;

    for (;;) {
        if (!startsWithPosKeyword(s + i)) return false;
        bool isAz = (s[i] == 'A');
        if (isAz ? hasAz : hasEl) return false;  // keyword repeated
        i += 2;

        float v;
        if (!parseSerialValue(s, i, v)) return false;
        if (isAz) { hasAz = true; az = v; } else { hasEl = true; el = v; }

        if (s[i] == '\0') return true;
        if (startsWithPosKeyword(s + i)) continue;  // e.g. "AZ180EL45"
        if (!isSerialSpace(s[i])) return false;      // junk right after the number
        while (isSerialSpace(s[i])) i++;
        if (s[i] == '\0') return true;
        if (startsWithPosKeyword(s + i)) continue;
        return true;                                  // trailing tokens ignored
    }
}

// 1 = "AZ", 2 = "EL", 3 = both (either order); 0 if the line has anything else.
int SerialManager::positionQueryMask(const String& line) {
    const char* s = line.c_str();
    size_t i = 0;
    int mask = 0;
    while (isSerialSpace(s[i])) i++;
    if (s[i] == '\0') return 0;
    while (s[i] != '\0') {
        if (!startsWithPosKeyword(s + i)) return 0;
        int bit = (s[i] == 'A') ? 1 : 2;
        if (mask & bit) return 0;
        mask |= bit;
        i += 2;
        if (s[i] != '\0' && !isSerialSpace(s[i])) return 0;  // "AZEL", "AZ?"
        while (isSerialSpace(s[i])) i++;
    }
    return mask;
}

void SerialManager::parseAndSetPosition() {
    // Parse the whole line first; apply nothing unless every keyword present is valid
    bool hasAz = false, hasEl = false;
    float azRaw = 0.0f, elRaw = 0.0f;
    if (!parsePositionCommand(_inputString, hasAz, azRaw, hasEl, elRaw)) {
        _logger.warn("Rejected malformed serial position command: " + _inputString);
        return;
    }

    if (hasAz) {
        float az = validateAndCleanAzimuth(azRaw);
        _motorSensorCtrl.setSetPointAz(az);
        _logger.info("Serial AZ command - Az: " + String(az, 2) + "°");
    }

    if (hasEl) {
        float el = validateAndCleanElevation(elRaw);
        _motorSensorCtrl.setSetPointEl(el);
        _logger.info("Serial EL command - El: " + String(el, 2) + "°");
    }
}

float SerialManager::validateAndCleanAzimuth(float az) {
    if (isnan(az)) az = 0;
    
    // Normalize azimuth to 0-360 range
    az = fmod(az, 360.0);
    if (az < 0) {
        az += 360.0;
    }
    
    return az;
}

float SerialManager::validateAndCleanElevation(float el) {
    if (isnan(el)) el = 0;

    if (_motorSensorCtrl.isFlipModeEnabled()) {
        // Client speaks flip [0, 180]; clamp on that scale, then translate to internal.
        if (el < 0.0f) el = 0.0f;
        if (el > 180.0f) el = 180.0f;
        return MotorSensorController::flipToInternal(el);
    }

    // Clamp elevation respecting extended elevation mode
    float minEl = _motorSensorCtrl.isExtendedElEnabled() ? -90.0f : 0.0f;
    if (el < minEl) el = minEl;
    if (el > 90) el = 90;

    return el;
}

float SerialManager::displayElevation(float internalEl) {
    if (!_motorSensorCtrl.isFlipModeEnabled()) return internalEl;
    // Sensor angles wrap at 360°; normalize to (-180, 180] before flipping so
    // values like 359.5° (≈ -0.5° internal) emit ~90.5° in flip rather than -269.5°.
    if (internalEl > 180.0f) internalEl -= 360.0f;
    return MotorSensorController::internalToFlip(internalEl);
}

void SerialManager::printStatusInfo() {
    Serial.println("===============================================");
    Serial.println("=== DISCOVERY DISH ROTATOR STATUS ===");
    Serial.println("===============================================");
    
    // === CURRENT POSITION & SETPOINTS ===
    Serial.println("--- Current Position & Setpoints ---");
    Serial.println("Corrected Angle Elevation: " + String(displayElevation(_motorSensorCtrl.getCorrectedAngleEl()), 2) + "°");
    Serial.println("Corrected Angle Azimuth: " + String(_motorSensorCtrl.getCorrectedAngleAz(), 2) + "°");
    Serial.println("Azimuth Setpoint: " + String(_motorSensorCtrl.getSetPointAz(), 2) + "°");
    Serial.println("Elevation Setpoint: " + String(displayElevation(_motorSensorCtrl.getSetPointEl()), 2) + "°");
    Serial.println("Azimuth State: " + String(_motorSensorCtrl.setPointState_az ? "ACTIVE" : "STOPPED"));
    Serial.println("Elevation State: " + String(_motorSensorCtrl.setPointState_el ? "ACTIVE" : "STOPPED"));
    Serial.println("Azimuth Error: " + String(_motorSensorCtrl.getErrorAz(), 3) + "°");
    Serial.println("Elevation Error: " + String(_motorSensorCtrl.getErrorEl(), 3) + "°");
    Serial.println("Elevation Tare Angle: " + String(_motorSensorCtrl.getElStartAngle(), 2) + "°");
    Serial.println("Needs Unwind: " + String(_motorSensorCtrl.needs_unwind));
    Serial.println("Cable Wrap Saved: " + MotorSensorController::azWrapText(_motorSensorCtrl.getAzWrapSavedPacked()));
    Serial.println("Azimuth Angle Offset: " + String(_motorSensorCtrl.getAzOffset(), 3) + "°");
    Serial.println("Elevation Angle Offset: " + String(_motorSensorCtrl.getElOffset(), 3) + "°");
    
    // === SYSTEM STATUS & ERRORS ===
    Serial.println("--- System Status & Errors ---");
    Serial.println("Cal Mode: " + String(_motorSensorCtrl.calMode ? "ON" : "OFF"));
    Serial.println("Hall AZ Sensor Hold (I2C, live): " + String(_motorSensorCtrl.i2cErrorFlag_az ? "TRUE" : "FALSE"));
    Serial.println("Hall EL Sensor Hold (I2C, live): " + String(_motorSensorCtrl.i2cErrorFlag_el ? "TRUE" : "FALSE"));
    Serial.println("Low Voltage Hold: " + String(_motorSensorCtrl.lowVoltageHold ? "TRUE" : "FALSE"));
    Serial.println("Low Voltage Holds: " + String(_motorSensorCtrl.lowVoltageHoldCount.load()));
    Serial.println("Hard Stop: " + String(_motorSensorCtrl.isHardStop() ? "TRUE" : "FALSE"));
    Serial.println("Hall AZ Sensor I2C Error Count: " + String(_motorSensorCtrl.i2cErrorCount_az.load()));
    Serial.println("Hall EL Sensor I2C Error Count: " + String(_motorSensorCtrl.i2cErrorCount_el.load()));
    Serial.println("I2C Bus Recoveries: " + String(_motorSensorCtrl.i2cBusRecoveries.load()));
    Serial.println("AZ Sensor Address Repairs: " + String(_motorSensorCtrl.azAddressRepairs.load()));
    Serial.println("INA219 Read Error Count: " + String(_motorSensorCtrl.getIna219ErrorCount()));
    Serial.println("Hall AZ Sensor Ready: " + String(_motorSensorCtrl.azSensorReady ? "TRUE" : "FALSE"));
    Serial.println("Hall EL Sensor Ready: " + String(_motorSensorCtrl.elSensorReady ? "TRUE" : "FALSE"));
    Serial.println("INA219 Available: " + String(_motorSensorCtrl.isIna219Available() ? "TRUE" : "FALSE"));
    Serial.println("Filesystem: " + String(StorageStatus::fsMounted() ? "OK" : "MOUNT FAILED"));
    Serial.println("Settings Storage: " + String(StorageStatus::nvsOk() ? "OK" : "FAILED"));
    Serial.println("Free Heap: " + String(ESP.getFreeHeap()) + " bytes");
    Serial.println("Min Free Heap Since Boot: " + String(ESP.getMinFreeHeap()) + " bytes");
    Serial.println("Largest Free Heap Block: " + String(ESP.getMaxAllocHeap()) + " bytes");
    Serial.println("Heap Size: " + String(ESP.getHeapSize()) + " bytes");
    Serial.println("Bad Angle Error: " + String(_motorSensorCtrl.badAngleFlag ? "TRUE" : "FALSE"));
    Serial.println("Magnet Error: " + String(_motorSensorCtrl.magnetFault ? "TRUE" : "FALSE"));
    Serial.println("Fault Tripped: " + String(_motorSensorCtrl.global_fault ? "TRUE" : "FALSE"));
    Serial.println("Wind Stow Active: " + String(_motorSensorCtrl.isWindStowActive() ? "TRUE" : "FALSE"));
    Serial.println("Wind Stow Status: " + String(_motorSensorCtrl.getWindStowStatus()));
    if (_weatherPoller) {
        long windAgeS = _weatherPoller->getWindDataAgeS();
        Serial.println("Wind Data Age: " + (windAgeS < 0 ? String("never") : String(windAgeS) + " s") +
                       " (" + String(_weatherPoller->getWindDataStateString()) + ")");
        Serial.println("Wind Stow Offset: " + String(_weatherPoller->getWindStowOffset()) + " deg");
    }
    Serial.println("AZ Motor Latched: " + String(_motorSensorCtrl._isAzMotorLatched ? "TRUE" : "FALSE"));
    Serial.println("EL Motor Latched: " + String(_motorSensorCtrl._isElMotorLatched ? "TRUE" : "FALSE"));
    Serial.println("Serial Active: " + String(serialActive ? "TRUE" : "FALSE"));
    
    // === MOTOR CONFIGURATION ===
    Serial.println("--- Motor Configuration ---");
    Serial.println("Tolerance AZ: " + String(_motorSensorCtrl.getMinAzTolerance(), 3) + "°");
    Serial.println("Tolerance EL: " + String(_motorSensorCtrl.getMinElTolerance(), 3) + "°");
    Serial.println("Single Motor Mode: " + String(_motorSensorCtrl.singleMotorMode ? "ON" : "OFF"));
    Serial.println("Max Dual Motor AZ Speed: " + String(_motorSensorCtrl.getMaxSpeedPercent(true, true), 1) + "%");
    Serial.println("Max Dual Motor EL Speed: " + String(_motorSensorCtrl.getMaxSpeedPercent(true, false), 1) + "%");
    Serial.println("Max Single Motor AZ Speed: " + String(_motorSensorCtrl.getMaxSpeedPercent(false, true), 1) + "%");
    Serial.println("Max Single Motor EL Speed: " + String(_motorSensorCtrl.getMaxSpeedPercent(false, false), 1) + "%");
    
    // === ADVANCED PARAMETERS ===
    Serial.println("--- Advanced Parameters ---");
    Serial.println("P_el (Elevation P-Gain): " + String(_motorSensorCtrl.getPEl()));
    Serial.println("P_az (Azimuth P-Gain): " + String(_motorSensorCtrl.getPAz()));
    Serial.println("MIN_EL_SPEED: " + String(_motorSensorCtrl.getMinElSpeed()));
    Serial.println("MIN_AZ_SPEED: " + String(_motorSensorCtrl.getMinAzSpeed()));
    Serial.println("MIN_AZ_TOLERANCE: " + String(_motorSensorCtrl.getMinAzTolerance(), 3) + "°");
    Serial.println("MIN_EL_TOLERANCE: " + String(_motorSensorCtrl.getMinElTolerance(), 3) + "°");
    Serial.println("MAX_FAULT_POWER_AZ: " + String(_motorSensorCtrl.getMaxPowerFaultAz()) + "W");
    Serial.println("MAX_FAULT_POWER_EL: " + String(_motorSensorCtrl.getMaxPowerFaultEl()) + "W");
    Serial.println("MAX_FAULT_POWER_TOTAL: " + String(_motorSensorCtrl.getMaxPowerFaultTotal()) + "W");
    
    // === NETWORK CONFIGURATION ===
    Serial.println("--- Network Configuration ---");
    if (_wifiManager) {
        Serial.println("WiFi Mode: " + String(_wifiManager->getWiFiModeString()));
        if (!_wifiManager->wifiDisabled.load()) {
            Serial.println("IP Address: " + String(_wifiManager->ip_addr));
        }
        Serial.println("MAC Address: " + String(_wifiManager->getMacAddress()));   // also with WiFi disabled
        if (_wifiManager->isApActive()) {
            Serial.println("Hotspot SSID: " + String(_wifiManager->getApSsid()));
        }
    }
    NetPorts ports = getNetPorts(_preferences);
    Serial.println("HTTP Port: " + String(ports.http));
    Serial.println("Rotctl Port: " + String(ports.rotctl));
    Serial.println("Stop Port: " + String(ports.stop));
    Serial.println(String("Rotctl over WiFi: ") + (_preferences.getBool("rotctlOn", true) ? "ON" : "OFF"));
    // Front door counters of the main web server and the STOP lane
    for (int lane = 0; lane < 2; lane++) {
        const char* label = lane ? "Stop Lane Front Door: " : "Web Front Door: ";
        FrontDoorStats st;
        if (_webServerManager != nullptr && _webServerManager->getFrontDoorStats(lane != 0, st)) {
            Serial.println(String(label) + "accepted " + String(st.accepted) + ", served " + String(st.served) +
                           ", timed out " + String(st.timedOut) + ", evicted " + String(st.evicted) +
                           ", rejected " + String(st.rejected) + ", closed " + String(st.closed));
        } else {
            Serial.println(String(label) + "not started");
        }
    }
    if (ports.corrected) {
        Serial.println("Stored ports invalid (HTTP " + String(ports.storedHttp) + ", rotctl " +
                       String(ports.storedRotctl) + ") - defaults in use, PORTS_RESET clears them");
    }
    // getString returns "" (not the default) when hotspot mode saved an empty SSID
    String savedSsid = _preferences.getString("wifi_ssid", "");
    Serial.println("Saved WiFi SSID: " + (savedSsid.length() != 0 ? savedSsid : String("(none saved - hotspot mode)")));
    
    // === STELLARIUM SETTINGS ===
    Serial.println("--- Stellarium Settings ---");
    Serial.println("Stellarium Polling: " + String(_preferences.getBool("stellariumOn", false) ? "ON" : "OFF"));
    Serial.println("Stellarium Server IP: " + _preferences.getString("stelServIP", "NO IP SET"));
    Serial.println("Stellarium Server Port: " + _preferences.getString("stelServPort", "8090"));
    
    // === AUTHENTICATION ===
    Serial.println("--- Authentication ---");
    Serial.println("Login User: " + _preferences.getString("loginUser", "(none)"));
    String passwordStatus = (_preferences.getString("loginUser", "").length() != 0 && 
                           _preferences.getString("loginPassword", "").length() != 0) ? "SET" : "NOT SET";
    Serial.println("Password Status: " + passwordStatus);
    
    // === LOGGING ===
    Serial.println("--- Logging ---");
    Serial.println("Current Debug Level: " + String(_logger.getDebugLevel()));
    String levelNames[] = {"NONE", "ERROR", "WARN", "INFO", "DEBUG", "VERBOSE"};
    int currentLevel = _logger.getDebugLevel();
    if (currentLevel >= 0 && currentLevel <= 5) {
        Serial.println("Debug Level Name: " + String(levelNames[currentLevel]));
    }
    
    Serial.println("===============================================");
}

// STACKS: each task's lowest free stack since boot and its stack size, tightest first.
// A command of its own, not part of STATUS: uxTaskGetSystemState() takes the kernel
// lock (interrupts off on this core) while it scans every stack for its high-water
// mark, an estimated 2-3 ms, and the list is about 25 lines.
void SerialManager::printTaskStacks() {
    UBaseType_t capacity = uxTaskGetNumberOfTasks() + 4;   // room for tasks created meanwhile
    // On the heap: the serial task's own stack is 4084 bytes
    TaskStatus_t* tasks = (TaskStatus_t*)malloc(capacity * sizeof(TaskStatus_t));
    uint32_t* sizes = (uint32_t*)malloc(capacity * sizeof(uint32_t));
    if (tasks == nullptr || sizes == nullptr) {
        free(tasks);
        free(sizes);
        Serial.println("Task Stacks: not enough memory for the task list");
        return;
    }

    uint32_t t0 = micros();
    UBaseType_t count = uxTaskGetSystemState(tasks, capacity, nullptr);
    uint32_t tookUs = micros() - t0;
    if (count == 0) {   // the array was too small (tasks created in between)
        free(tasks);
        free(sizes);
        Serial.println("Task Stacks: the task list changed while it was read - try again");
        return;
    }

    // Stack sizes straight after the snapshot. Every task stack here is a heap block
    // (the idle and timer tasks' too), so its allocated size is the stack size; the
    // TaskStatus_t of this port has no end-of-stack field. heap_caps_get_allocated_size()
    // asserts on a pointer that is not a live heap block (heap poisoning is on), so a
    // task that is already deleted (eDeleted: the idle task may free its stack at any
    // moment) gets no size. The firmware's own tasks never exit.
    for (UBaseType_t i = 0; i < count; i++) {
        bool live = (tasks[i].eCurrentState != eDeleted && tasks[i].pxStackBase != nullptr);
        sizes[i] = live ? (uint32_t)heap_caps_get_allocated_size(tasks[i].pxStackBase) : 0;
    }

    // Lowest free first (insertion sort, both arrays together)
    for (UBaseType_t i = 1; i < count; i++) {
        TaskStatus_t task = tasks[i];
        uint32_t size = sizes[i];
        UBaseType_t j = i;
        while (j > 0 && tasks[j - 1].usStackHighWaterMark > task.usStackHighWaterMark) {
            tasks[j] = tasks[j - 1];
            sizes[j] = sizes[j - 1];
            j--;
        }
        tasks[j] = task;
        sizes[j] = size;
    }

    char line[96];
    snprintf(line, sizeof(line), "Task Stacks: %u tasks, lowest free / size in bytes (list took %lu us)",
             (unsigned)count, (unsigned long)tookUs);
    Serial.println(line);
    for (UBaseType_t i = 0; i < count; i++) {
        char size[12];
        if (sizes[i] != 0) snprintf(size, sizeof(size), "%lu", (unsigned long)sizes[i]);
        else snprintf(size, sizeof(size), "?");
        char core[8];
        if (tasks[i].xCoreID == tskNO_AFFINITY) snprintf(core, sizeof(core), "any");
        else snprintf(core, sizeof(core), "%d", (int)tasks[i].xCoreID);
        // usStackHighWaterMark is in bytes on this port (StackType_t is uint8_t). Names
        // are at most 15 characters (configMAX_TASK_NAME_LEN 16); the pointer is only
        // valid while the task exists, so the length is bounded anyway.
        snprintf(line, sizeof(line), "  %-15.15s %6lu / %-6s prio %u core %s",
                 tasks[i].pcTaskName != nullptr ? tasks[i].pcTaskName : "?",
                 (unsigned long)tasks[i].usStackHighWaterMark, size,
                 (unsigned)tasks[i].uxCurrentPriority, core);
        Serial.println(line);
    }

    free(tasks);
    free(sizes);
}

void SerialManager::updateSerialActivity() {
    _lastSerialActivity = millis();
}

void SerialManager::updateSerialActivityStatus() {
    if (millis() - _lastSerialActivity > _serialActiveTimeout) {
        serialActive = false;
        delay(1000);  // Throttle when inactive
    } else {
        serialActive = true;
    }
}

void SerialManager::resetInputBuffer() {
    _inputString = "";
    _stringComplete = false;
    _inputOverflow = false;
}