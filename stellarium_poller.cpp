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

#include "stellarium_poller.h"

// =============================================================================
// CONSTRUCTOR AND INITIALIZATION
// =============================================================================

StellariumPoller::StellariumPoller(Preferences& prefs, MotorSensorController& motorSensorCtrl, Logger& logger)
    : _preferences(prefs), _motorSensorCtrl(motorSensorCtrl), _logger(logger) {
}

void StellariumPoller::begin() {
    // Initialize any required resources here
    _logger.info("StellariumPoller initialized");
}

// =============================================================================
// CORE FUNCTIONALITY
// =============================================================================

void StellariumPoller::runStellariumLoop(bool serialActive, bool rotctlClientActive, bool wifiConnected) {
    // Check if Stellarium polling should be active
    if (!shouldPollStellarium(serialActive, rotctlClientActive)) {
        setStellariumConnActive(false);
        // Not polling: the first problem after polling starts again is logged at once
        _lastLoggedProblem = POLL_PROBLEM_NONE;
        return;
    }

    if (!wifiConnected) {
        if (shouldLogPollProblem(POLL_PROBLEM_WIFI)) _logger.error("Stellarium: WiFi disconnected");
        setStellariumConnActive(false);
        return;
    }

    // Attempt to poll Stellarium data
    if (pollStellariumData()) {
        setStellariumConnActive(true);
        if (_lastLoggedProblem != POLL_PROBLEM_NONE) {
            _logger.info("Stellarium position data OK again");
            _lastLoggedProblem = POLL_PROBLEM_NONE;
        }
    } else {
        setStellariumConnActive(false);
    }
}

// Poll problems repeat on every pass (every 250 ms while polling): a problem line is
// logged when its kind differs from the last one logged, or when
// POLL_PROBLEM_LOG_INTERVAL_MS have passed since the last logged line; otherwise it is
// dropped. Returns true when the caller should log its line (level and text are the
// caller's).
bool StellariumPoller::shouldLogPollProblem(PollProblem kind) {
    unsigned long now = millis();
    if (kind == _lastLoggedProblem && now - _lastProblemLogMs < POLL_PROBLEM_LOG_INTERVAL_MS) {
        return false;
    }
    _lastLoggedProblem = kind;
    _lastProblemLogMs = now;
    return true;
}

bool StellariumPoller::shouldPollStellarium(bool serialActive, bool rotctlClientActive) {
    // Only poll if Stellarium is enabled, no other connections are active and
    // position commands are accepted (no safe mode, no hard stop)
    return (getStellariumOn() &&
            !serialActive &&
            !rotctlClientActive &&
            !_motorSensorCtrl.isSafeMode() &&
            !_motorSensorCtrl.isHardStop());
}

bool StellariumPoller::pollStellariumData() {
    HTTPClient http;
    
    String stellariumServerIP = _preferences.getString("stelServIP", "NO IP SET");
    String stellariumServerPort = _preferences.getString("stelServPort", "8090");
    String stellariumURL = "http://" + stellariumServerIP + ":" + stellariumServerPort + "/api/objects/info";

    if (!http.begin(stellariumURL)) {
        if (shouldLogPollProblem(POLL_PROBLEM_HTTP_BEGIN)) _logger.error("HTTP begin failed for: " + stellariumURL);
        return false;
    }

    // Configure HTTP client
    http.setConnectTimeout(5000);
    http.setTimeout(5000);
    
    int httpResponseCode = http.GET();
    bool success = false;

    if (httpResponseCode > 0) {
        String payload = http.getString();
        success = processApiResponse(payload);
    } else {
        if (shouldLogPollProblem(POLL_PROBLEM_HTTP_REQUEST)) {
            _logger.error("HTTP request failed with code: " + String(httpResponseCode));
        }
    }

    http.end();
    return success;
}

bool StellariumPoller::processApiResponse(const String& payload) {
    // Extract Azimuth and Altitude from payload
    String azAltStr = getValue(payload, "Az./Alt.: ", " ");
    
    if (azAltStr == "") {
        if (shouldLogPollProblem(POLL_PROBLEM_NO_DATA)) _logger.info("No Az./Alt. data found in Stellarium response");
        return false;
    }

    // getValue() stops at the next space, so HTML that directly follows the altitude
    // (e.g. `...+45°07'24.4"<br/>Gal.`) can be part of the token: cut at the first '<'
    // (this also keeps the '/' of "<br/>" from being used as the separator).
    int tagIndex = azAltStr.indexOf('<');
    if (tagIndex != -1) {
        azAltStr = azAltStr.substring(0, tagIndex);
        azAltStr.trim();
    }

    // Parse azimuth and elevation values
    int separatorIndex = azAltStr.indexOf('/');
    if (separatorIndex == -1) {
        if (shouldLogPollProblem(POLL_PROBLEM_FORMAT)) _logger.error("Invalid Az./Alt. format: " + azAltStr);
        return false;
    }

    double azD = 0.0, elD = 0.0;
    bool azOk = parseDMS(azAltStr.substring(0, separatorIndex), azD);
    bool elOk = parseDMS(azAltStr.substring(separatorIndex + 1), elD);
    float az = (float)azD;
    float el = (float)elD;

    // Never command a position that did not parse: keep the current setpoints
    if (!azOk || !elOk || !isfinite(az) || !isfinite(el) || el < -90.0f || el > 90.0f) {
        if (shouldLogPollProblem(POLL_PROBLEM_NOT_USABLE)) {
            _logger.warn("Stellarium Az./Alt. not usable, position ignored: " + azAltStr);
        }
        return false;
    }

    // Validate and clean up azimuth
    az = fmod(az, 360.0);
    if (az < 0) {
        az += 360.0;
    }

    // Validate and clean up elevation (respect extended elevation + flip mode)
    float elInternal;
    if (_motorSensorCtrl.isFlipModeEnabled()) {
        // Stellarium speaks flip [0, 180]; clamp on that scale, then translate.
        if (el < 0.0f) el = 0.0f;
        if (el > 180.0f) el = 180.0f;
        elInternal = MotorSensorController::flipToInternal(el);
    } else {
        float minEl = _motorSensorCtrl.isExtendedElEnabled() ? -90.0f : 0.0f;
        if (el < minEl) el = minEl;
        if (el > 90) el = 90;
        elInternal = el;
    }

    // Update motor controller setpoints
    _motorSensorCtrl.setSetPointAz(az);
    _motorSensorCtrl.setSetPointEl(elInternal);

    _logger.debug("Stellarium target - Az: " + String(az, 2) + "°, El: " + String(el, 2) + "°");
    
    return true;
}

// =============================================================================
// UTILITY METHODS
// =============================================================================

String StellariumPoller::getValue(String data, String start, String end) {
    int startIndex = data.indexOf(start);
    if (startIndex == -1) return "";
    
    startIndex += start.length();
    int endIndex = data.indexOf(end, startIndex);
    if (endIndex == -1) return "";
    
    return data.substring(startIndex, endIndex);
}

// Unsigned decimal number: digits with at most one '.', at least one digit, nothing
// else (no sign, spaces, exponent, inf/nan). Parsed with strtod, fully consumed.
bool StellariumPoller::parsePlainNumber(const String& s, double& out) {
    if (s.length() == 0) return false;
    bool digit = false, dot = false;
    for (unsigned int i = 0; i < s.length(); i++) {
        char c = s[i];
        if (c >= '0' && c <= '9') digit = true;
        else if (c == '.' && !dot) dot = true;
        else return false;
    }
    if (!digit) return false;
    const char* begin = s.c_str();
    char* end = nullptr;
    double v = strtod(begin, &end);
    if (end != begin + s.length() || !isfinite(v)) return false;
    out = v;
    return true;
}

// Accepts exactly, with an optional leading '+' or '-':
//   DMS:             D\u00b0M'S"   (minutes and seconds in [0, 60))
//   decimal degrees: D.ddd\u00b0   (nothing after the degree sign)
// Returns false (out unchanged) for anything else.
bool StellariumPoller::parseDMS(String dms, double& out) {
    dms.trim();

    bool negative = false;
    if (dms.startsWith("-") || dms.startsWith("+")) {
        negative = dms.startsWith("-");
        dms = dms.substring(1);
    }

    // Degree sign is the two-byte UTF-8 sequence C2 B0
    const String degSign = "\u00b0";
    int degIndex = dms.indexOf(degSign);
    if (degIndex <= 0) return false;

    double degrees;
    if (!parsePlainNumber(dms.substring(0, degIndex), degrees)) return false;

    String rest = dms.substring(degIndex + degSign.length());
    double decimalDegrees;
    if (rest.length() == 0) {
        // Decimal degrees form
        decimalDegrees = degrees;
    } else {
        // DMS form: rest must be exactly M'S"
        int minIndex = rest.indexOf('\'');
        if (minIndex <= 0) return false;
        int secIndex = rest.indexOf('"', minIndex + 1);
        if (secIndex <= minIndex + 1 || secIndex != (int)rest.length() - 1) return false;

        double minutes, seconds;
        if (!parsePlainNumber(rest.substring(0, minIndex), minutes)) return false;
        if (!parsePlainNumber(rest.substring(minIndex + 1, secIndex), seconds)) return false;
        if (minutes >= 60.0 || seconds >= 60.0) return false;

        decimalDegrees = degrees + (minutes / 60.0) + (seconds / 3600.0);
    }

    // Sign applies to the whole value (e.g. -0\u00b030'00" = -0.5)
    out = negative ? -decimalDegrees : decimalDegrees;
    return true;
}

// =============================================================================
// GETTER AND SETTER METHODS
// =============================================================================

bool StellariumPoller::getStellariumConnActive() {
    return _stellariumConnActive;
}

void StellariumPoller::setStellariumConnActive(bool on) {
    _stellariumConnActive = on;
}

bool StellariumPoller::getStellariumOn() {
    return _stellariumOn;
}

void StellariumPoller::setStellariumOn(bool on) {
    _stellariumOn = on;
    _logger.info("Stellarium polling " + String(on ? "enabled" : "disabled"));
}