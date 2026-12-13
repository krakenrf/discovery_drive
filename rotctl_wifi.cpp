/*
 * Firmware for the discovery-drive satellite dish rotator.
 * rotctl WiFi - Allow for direct rotctl connections over WiFi.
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

 // Implements the Rotctl NET Protocol

#include "rotctl_wifi.h"
#include "restart_request.h"

RotctlWifi::RotctlWifi(Preferences& prefs, MotorSensorController& motorSensorCtrl, Logger& logger)
    : _preferences(prefs), _motorSensorCtrl(motorSensorCtrl), _logger(logger) {
}

// The server object is always created (isInitialized() must become true, or the
// ReadWiFi task calls begin() again); it listens only while rotctl over WiFi is on
void RotctlWifi::begin() {
    _enabled = _preferences.getBool("rotctlOn", true);
    _port = getNetPorts(_preferences).rotctl;
    _rotator_server = new WiFiServer(_port);
    if (_enabled.load()) {
        startListening();   // on failure rotctlWifiLoop() tries again
    } else {
        _logger.info("rotctl over WiFi is off - TCP port " + String(_port) + " closed");
    }
}

void RotctlWifi::setEnabled(bool on) {
    _enabled = on;
    _preferences.putBool("rotctlOn", on);
    _logger.info(String("rotctl over WiFi ") + (on ? "enabled" : "disabled"));
}

// Opens the TCP port (begin() keeps the port the server was made with). On a failed
// bind/listen the core leaves the socket open, so end() closes it; the caller tries
// again on a later pass. One ERROR per enable.
bool RotctlWifi::startListening() {
    _rotator_server->begin();
    if (*_rotator_server) {
        _listening = true;
        _listenErrorLogged = false;
        _logger.info("Rotator rotctl TCP server listening on port " + String(_port));
        return true;
    }
    _rotator_server->end();
    if (!_listenErrorLogged) {
        _listenErrorLogged = true;
        _logger.error("Rotator rotctl TCP server could not listen on port " + String(_port) + " - retrying");
    }
    return false;
}

void RotctlWifi::rotctlWifiLoop(bool serialActive, bool stellariumOn) {
    // Switched off (setEnabled()): drop the client and close the port
    if (!_enabled.load()) {
        if (_clientAttached.load()) {
            _logger.info("rotctl over WiFi switched off - disconnecting client (" + String(_clientIpText) + ")");
            disconnectClient();
        }
        if (_listening) {
            _rotator_server->end();
            _listening = false;
            _logger.info("rotctl over WiFi is off - TCP port " + String(_port) + " closed");
        }
        _listenErrorLogged = false;
        return;
    }
    // Switched on (or the port could not be opened yet): open it
    if (!_listening && !startListening()) return;

    // If stellarium polling is on, or serial is active, disconnect rotctl client
    if (stellariumOn || serialActive) {
        if (_clientAttached.load()) {
            disconnectClient();
        }
        return;
    }

    // Handle rotator control for GPredict and Look4Sat direct control
    handleClientConnection();
    handleClientCommands();

    // Lost client: clean up at once. NetworkClient::connected() is sticky - once
    // it has returned false (peer closed or reset the connection, or the TCP
    // keepalive gave up) it never returns true again for that socket, so there
    // is nothing to wait for. (A WiFi roam/mesh handoff does not make it false:
    // TCP just retransmits.) Commands the client sent before closing are read
    // first. The dish finishes the last command it was given.
    if (_clientAttached.load() && !_rotator_client.connected() && _rotator_client.available() <= 0) {
        _logger.info("Client disconnected (" + String(_clientIpText) + ")");
        disconnectClient();
    }
}

void RotctlWifi::handleClientConnection() {
    WiFiClient newClient = _rotator_server->available();

    if (newClient) {
        // A new connection is pending — accept it
        if (_clientAttached.load()) {
            // Replace the existing client (only one is served)
            _logger.warn("New client connecting while existing client present — replacing (old: " + String(_clientIpText) + ")");
            _rotator_client.stop();
        }
        _rotator_client = newClient;
        IPAddress remote = _rotator_client.remoteIP();
        safeCopy(_clientIpText, remote.toString().c_str(), sizeof(_clientIpText));
        _clientAddr = (uint32_t)remote;   // 0 for an IPv6 client
        _clientAttached = true;
        _rotator_client.setTimeout(60);
        enableTcpKeepalive();
        _logger.info("Client connected from " + String(_clientIpText));
    }
}

void RotctlWifi::handleClientCommands() {
    // Data the client sent is still read after it has closed (connected() false);
    // rotctlWifiLoop() cleans up once nothing is left
    if (!_clientAttached.load()) {
        return;
    }

    if (_rotator_client.available() <= 0) {
        return;
    }
    
    String request = readCommandFromClient();
    if (request.length() == 0) {
        return;
    }
    
    _logger.debug("Received message: " + request);
    
    // Handle different rotctl commands
    if (request.startsWith("\\P") || request.startsWith("P") || request.startsWith("\\set_pos") || request.startsWith("set_pos")) {
        if (_motorSensorCtrl.isHardStop()) {
            _motorSensorCtrl.noteHardStopRefusal("rotctl position command");
            _rotator_client.print("RPRT -1\n");
        } else if (_motorSensorCtrl.isSafeMode()) {
            _logger.info("SAFE MODE - position command blocked (rotctl WiFi)");
            _rotator_client.print("RPRT -1\n");
        } else {
            handlePositionCommand(request);
        }
    } else if (request == "p" || request == "\\get_pos") {
        handleGetPositionCommand();
    } else if (request == "S" || request == "\\stop") {
        // A stop is never refused (safe mode, hard stop)
        handleStopCommand();
        _rotator_client.print("RPRT 0\n");
    } else if (request.startsWith("R") || request.startsWith("\\reset")) {
        if (_motorSensorCtrl.isHardStop()) {
            // A restart would clear the hard stop and home the dish
            _motorSensorCtrl.noteHardStopRefusal("rotctl reset command");
            _rotator_client.print("RPRT -1\n");
        } else if (_motorSensorCtrl.isSafeMode()) {
            _logger.info("SAFE MODE - reset command blocked (rotctl WiFi)");
            _rotator_client.print("RPRT -1\n");
        } else {
            // Reply first: handleResetCommand() does not return
            _rotator_client.print("RPRT 0\n");
            handleResetCommand();
        }
    } else if (request == "K" || request == "\\park") {
        if (_motorSensorCtrl.isHardStop()) {
            _motorSensorCtrl.noteHardStopRefusal("rotctl park command");
            _rotator_client.print("RPRT -1\n");
        } else if (_motorSensorCtrl.isSafeMode()) {
            _logger.info("SAFE MODE - park command blocked (rotctl WiFi)");
            _rotator_client.print("RPRT -1\n");
        } else {
            _rotator_client.print(handleParkCommand() ? "RPRT 0\n" : "RPRT -1\n");
        }
    } else if (request == "_" || request == "\\get_info") {
        _rotator_client.print("Discovery Drive V1.0\n");
    } else if (request == "?" || request == "dump_state" || request == "\\dump_state") {
        handleDumpStateCommand();
    } else if (request == "1" || request == "dump_caps" || request == "\\dump_caps") {
        handleDumpCapsCommand();
    } else {
        _logger.error("Unexpected message format: " + request);
        _rotator_client.print("RPRT -1\n");         // better than silence
    }
}

String RotctlWifi::readCommandFromClient() {
    String request = "";
    unsigned long startMillis = millis();

    while (millis() - startMillis < READ_TIMEOUT) {
        while (_rotator_client.available()) {
            char c = _rotator_client.read();
            if (c == '\n') {
                request.trim();  // Strip \r and any whitespace
                return request;
            }
            if (request.length() < 256) {
                request += c;
            }
        }
        delay(1);  // Yield CPU to other tasks while waiting for more data
    }

    request.trim();
    return request;
}

void RotctlWifi::handleDumpStateCommand() {
    // NET rotctl expects:
    // 1) protocol version
    // 2) rotator model number behind the server
    // 3-6) min/max az/el
    //
    // Protocol "0" uses plain numeric min/max lines.
    // Protocol "1" tends to use key=value lines (min_az=..., etc.).

    const int protoVer = 0;

    // If you are the rotator directly (not a proxy to a serial rotator),
    // you can return "0" or "2" here. Returning "0" is commonly used to mean "unknown".
    const int backendModel = 2;

    const float minAz = -360.0f;
    const float maxAz =  360.0f;
    const float minEl =    0.0f;
    const float maxEl =   90.0f;

    String resp;
    resp.reserve(120);

    resp += String(protoVer);    resp += "\n";
    resp += String(backendModel);resp += "\n";

    resp += String(minAz, 6);    resp += "\n";
    resp += String(maxAz, 6);    resp += "\n";
    resp += String(minEl, 6);    resp += "\n";
    resp += String(maxEl, 6);    resp += "\n";

    _rotator_client.print(resp);
    _logger.info("Responded dump_state:\n" + resp);
}

void RotctlWifi::handleDumpCapsCommand() {
    String resp;
    resp.reserve(800);

    resp += "Caps dump for model: 2\n";
    resp += "Model name:\tDiscovery Drive\n";
    resp += "Mfg name:\tKrakenRF\n";
    resp += "Backend version:\t1.0\n";
    resp += "Backend copyright:\tGPL\n";
    resp += "Backend status:\tStable\n";
    resp += "Rot type:\tAz/El\n";
    resp += "Port type:\tNetwork link\n";
    resp += "Write delay:\t0mS, timeout 2000mS, 3 retries\n";
    resp += "Post Write delay:\t0mS\n";
    resp += "Status flags:\tNone\n";
    resp += "Get functions:\n";
    resp += "Set functions:\n";
    resp += "Extra functions:\n";
    resp += "Get level:\n";
    resp += "Set level:\n";
    resp += "Extra levels:\n";
    resp += "Get parameters:\n";
    resp += "Set parameters:\n";
    resp += "Extra parameters:\n";
    resp += "Min Azimuth:\t-360.00\n";
    resp += "Max Azimuth:\t360.00\n";
    resp += "Min Elevation:\t0.00\n";
    resp += "Max Elevation:\t90.00\n";
    resp += "Has priv data:\tN\n";
    resp += "Has Init:\tN\n";
    resp += "Has Cleanup:\tN\n";
    resp += "Has Open:\tY\n";
    resp += "Has Close:\tY\n";
    resp += "Can set Conf:\tN\n";
    resp += "Can get Conf:\tN\n";
    resp += "Can set Position:\tY\n";
    resp += "Can get Position:\tY\n";
    resp += "Can Stop:\tY\n";
    resp += "Can Park:\tY\n";
    resp += "Can Reset:\tY\n";
    resp += "Can Move:\tN\n";
    resp += "Can get Info:\tY\n";
    resp += "Can get Status:\tN\n";
    resp += "Can set Func:\tN\n";
    resp += "Can get Func:\tN\n";
    resp += "Can set Level:\tN\n";
    resp += "Can get Level:\tN\n";
    resp += "Can set Param:\tN\n";
    resp += "Can get Param:\tN\n";

    _rotator_client.print(resp);
    _logger.info("Responded dump_caps");
}

void RotctlWifi::handlePositionCommand(const String& request) {
    float az = 0.0f, el = 0.0f;
    
    // Find first space, parse numbers after it
    int spaceIdx = request.indexOf(' ');
    if (spaceIdx < 0 || sscanf(request.c_str() + spaceIdx, " %f %f", &az, &el) != 2) {
        _logger.error("Failed to parse position command: " + request);
        _rotator_client.print("RPRT -1\n");
        return;
    }

    // inf/nan (e.g. "P 1e39 0", "P nan 0"): refuse the whole command, neither axis moves
    if (!isfinite(az) || !isfinite(el)) {
        _logger.warn("Position command with a non-finite value refused: " + request);
        _rotator_client.print("RPRT -1\n");
        return;
    }
    
    az = cleanupAzimuth(az);
    el = cleanupElevation(el);
    
    // RPRT 0 only when both setpoints were accepted (refused e.g. during a wind stow
    // or an over-power backoff; the setter logs why)
    bool azOk = _motorSensorCtrl.setSetPointAz(az);
    bool elOk = _motorSensorCtrl.setSetPointEl(el);
    
    // What was asked (cleaned; in flip mode EL is the internal angle passed on) and
    // the outcome - not the setpoints afterwards, which for a refused command are
    // e.g. the stow position
    _logger.debug("Position command Az " + String(az, 2) + ", El " + String(el, 2) +
                  (_motorSensorCtrl.isFlipModeEnabled() ? " (internal, flip mode)" : "") +
                  ((azOk && elOk) ? " - accepted" : " - refused"));
    
    _rotator_client.print((azOk && elOk) ? "RPRT 0\n" : "RPRT -1\n");
}

void RotctlWifi::handleGetPositionCommand() {
    float el = _motorSensorCtrl.getCorrectedAngleEl();

    // Hack to stop it breaking displays in satdump when el sits at ~359.99 instead of 0
    if (el > 359) {
        el = 0;
    }

    if (_motorSensorCtrl.isFlipModeEnabled()) {
        // Normalize internal angle to (-180, 180] before translating, otherwise
        // sensor readings near 360° (e.g. 359.5 = -0.5°) would emit absurd flip values.
        if (el > 180.0f) el -= 360.0f;
        el = MotorSensorController::internalToFlip(el);
    }

    String response = String(_motorSensorCtrl.getCorrectedAngleAz(), 2) + "\n" +
                     String(el, 2) + "\n";
    _rotator_client.print(response);
    _logger.debug("Responded with position: " + response);
}

void RotctlWifi::handleStopCommand() {
    _motorSensorCtrl.haltMotion("rotctl");
}

// rotctl R, after its reply: close this client and the rotctl port, then restart
// through the web task (RestartRequest), which closes its connections first. Does
// not return.
void RotctlWifi::handleResetCommand() {
    _logger.info("Rotator reset requested");
    // Drop anything else the client sent: closing with unread data sends a reset,
    // which can make the client lose the reply
    _rotator_client.clear();
    disconnectClient();
    _rotator_server->end();
    _listening = false;
    RestartRequest::restartFromTask();
}

// rotctl K: true when both home setpoints were accepted
bool RotctlWifi::handleParkCommand() {
    float homeEl = _motorSensorCtrl.getHomeElInternal();
    bool azOk = _motorSensorCtrl.setSetPointAz(0);
    bool elOk = _motorSensorCtrl.setSetPointEl(homeEl);
    if (!azOk || !elOk) return false;
    _logger.info("Parking rotator to home position (0, " + String(homeEl, 1) + ")");
    return true;
}

float RotctlWifi::cleanupAzimuth(float az) {
    if (isnan(az)) {
        az = 0;
    }
    
    az = fmod(az, 360.0);
    if (az < 0) {
        az += 360.0;
    }
    
    return az;
}

float RotctlWifi::cleanupElevation(float el) {
    if (isnan(el)) {
        el = 0;
    }

    if (_motorSensorCtrl.isFlipModeEnabled()) {
        // Client speaks flip [0, 180]; clamp on that scale, then translate to internal.
        if (el < 0.0f) el = 0.0f;
        if (el > 180.0f) el = 180.0f;
        return MotorSensorController::flipToInternal(el);
    }

    float minEl = _motorSensorCtrl.isExtendedElEnabled() ? -90.0f : 0.0f;
    if (el < minEl) el = minEl;
    if (el > 90) el = 90;

    return el;
}

void RotctlWifi::enableTcpKeepalive() {
    int fd = _rotator_client.fd();
    if (fd < 0) return;

    int keepAlive = 1;
    int keepIdle = 5;       // Start probing after 5s idle
    int keepInterval = 5;   // Probe every 5s
    int keepCount = 3;      // Drop after 3 failed probes (~20s total)

    setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &keepAlive, sizeof(keepAlive));
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &keepIdle, sizeof(keepIdle));
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &keepInterval, sizeof(keepInterval));
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &keepCount, sizeof(keepCount));

    _logger.debug("TCP keepalive enabled (idle=5s, interval=5s, count=3)");
}

void RotctlWifi::disconnectClient() {
    _clientAttached = false;   // _clientAddr is left as it is: unused while detached
    _rotator_client.stop();
    _rotator_client = WiFiClient();
}

String RotctlWifi::getRotctlClientIP() {
    if (!_enabled.load()) {
        return "ROTCTL DISABLED";
    }
    if (!_clientAttached.load()) {
        return "NO ROTCTL CONNECTION";
    }
    uint32_t addr = _clientAddr.load();
    if (addr == 0) {
        return "IPv6 client";   // no IPv4 form to show
    }
    return IPAddress(addr).toString();
}