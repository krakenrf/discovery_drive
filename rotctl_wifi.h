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

#ifndef ROTCTL_WIFI_H
#define ROTCTL_WIFI_H

//#include <Arduino.h>
#include <Preferences.h>
#include <WiFiServer.h>
#include <WiFiClient.h>
#include <lwip/sockets.h>
#include <atomic>

#include "motor_controller.h"
#include "logger.h"
#include "net_ports.h"

class RotctlWifi {
public:
    RotctlWifi(Preferences& prefs, MotorSensorController& motorController, Logger& logger);

    void begin();
    void rotctlWifiLoop(bool serialActive, bool stellariumOn);

    // Any task: client address text, "ROTCTL DISABLED" while rotctl over WiFi is
    // switched off, "NO ROTCTL CONNECTION" when there is no client
    String getRotctlClientIP();
    // Any task: a rotctl client is attached (accepted and not yet cleaned up)
    bool hasClient() const { return _clientAttached.load(); }
    // True once begin() has run (the server object exists even while switched off)
    bool isInitialized() { return _rotator_server != nullptr; }

    // rotctl over WiFi on/off (NVS "rotctlOn", default on). Set from the web task;
    // the ReadWiFi task opens or closes the TCP port on its next pass (within ~1 s).
    void setEnabled(bool on);
    bool isEnabled() const { return _enabled.load(); }

private:
    static const unsigned long READ_TIMEOUT = 1000;     // 1 second read timeout
    
    void handleClientConnection();
    void handleClientCommands();
    void handlePositionCommand(const String& request);
    void handleGetPositionCommand();
    void handleStopCommand();
    void handleResetCommand();
    void handleParkCommand();
    void handleDumpStateCommand();
    void handleDumpCapsCommand();
    void disconnectClient();
    bool startListening();
    void enableTcpKeepalive();
    String readCommandFromClient();
    float cleanupAzimuth(float az);
    float cleanupElevation(float el);
    
    Logger& _logger;
    MotorSensorController& _motorSensorCtrl;
    Preferences& _preferences;
    
    WiFiServer* _rotator_server = nullptr;
    std::atomic<bool> _enabled{true};                // wanted state, see setEnabled()
    // Server state, begin() and then the ReadWiFi task only
    int _port = 0;
    bool _listening = false;
    bool _listenErrorLogged = false;                 // one ERROR per enable
    WiFiClient _rotator_client;                      // ReadWiFi task only
    // Set on accept, cleared in disconnectClient() (ReadWiFi task); read by the
    // web and Stellarium tasks. _clientAddr is the IPv4 address of the attached
    // client (0 for an IPv6 client) and is only meaningful while attached.
    std::atomic<bool> _clientAttached{false};
    std::atomic<uint32_t> _clientAddr{0};
    char _clientIpText[48] = "";                     // ReadWiFi task only (log text)
};

#endif