/*
 * Firmware for the discovery-drive satellite dish rotator.
 * Web Server - Creates a browser based UI for the discovery-drive.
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
 
#ifndef WEB_SERVER_H
#define WEB_SERVER_H

// System includes
#include <Arduino.h>
#include <WebServer.h>
#include <Preferences.h>
#include <LittleFS.h>
#include <ESPmDNS.h>
#include <ArduinoJson.h>
#include <atomic>
#include <Update.h>

// Custom includes
#include "motor_controller.h"
#include "INA219_manager.h"
#include "stellarium_poller.h"
#include "serial_manager.h"
#include "wifi_manager.h"
#include "rotctl_wifi.h"
#include "logger.h"
#include "weather_poller.h"
#include "restart_request.h"

// The core WebServer plus hasUpload() and the restart handling.
// hasUpload(): core 3.3.5 calls a route's upload callback (/fileupdate, /firmware)
// for any POST to it that is not multipart/form-data, through its raw-body path
// (RAW_START/WRITE/END), and then there is no upload object: upload() would
// dereference a null pointer and crash the firmware. The upload callbacks return at
// once when hasUpload() is false.
class UploadAwareWebServer : public WebServer {
public:
    using WebServer::WebServer;
    bool hasUpload() const { return (bool)_currentUpload; }

    // A restart asked for by another task (RestartRequest: serial WIFI_RESET /
    // PORTS_RESET, rotctl R) is carried out here, in the web task, between requests.
    // The sketch calls server->handleClient() through this class, so this runs.
    void handleClient() override {
        if (RestartRequest::pending()) closeAndRestart();
        WebServer::handleClient();
    }

    // Close the current connection and the listening socket, wait 1 s, restart
    // (see WebServerManager::restartAfterResponse() for why). Does not return.
    void closeAndRestart() {
        NetworkClient& current = client();
        current.clear();
        current.stop();
        close();
        delay(1000);
        ESP.restart();
    }
};

class WebServerManager {
public:
    // Constructor
    WebServerManager(Preferences& prefs, MotorSensorController& motorController, INA219Manager& ina219Manager, 
                StellariumPoller& stellariumPoller, WeatherPoller& weatherPoller, SerialManager& serialManager, 
                WiFiManager& wifiManager, RotctlWifi& rotctlWifi, Logger& logger);

    // Core functionality
    void begin();
    void setupRoutes();
    
    // Content and response methods
    String createRestartResponse(const String& title, const String& message);
    // cacheControl goes out only with a served file; a 404 or 503 is sent no-store
    void handleStaticFile(const String& filePath, const String& contentType, const char* cacheControl = nullptr);

    // Authentication setters: return false if the login mutex could not be taken
    // (nothing changed); safe from any task (serial RESET_WEB_PW uses them)
    bool setLoginUser(const char* loginUser);
    bool setLoginPassword(const char* loginPassword);

    // Public members
    UploadAwareWebServer* server = nullptr;
    const char* firmwareVersion = "unknown";
    char wifi_ssid[33] = "";
    char wifi_password[65] = "";

private:
    // Dependencies
    Preferences& preferences;
    MotorSensorController& msc;
    INA219Manager& ina219Manager;
    StellariumPoller& stellariumPoller;
    WiFiManager& wifiManager;
    SerialManager& serialManager;
    RotctlWifi& rotctlWifi;
    Logger& _logger;
    WeatherPoller& weatherPoller;

    // Authentication configuration (the login is on only when both are set)
    char _loginUser[33] = "";
    char _loginPassword[65] = "";

    // Firmware update state
    bool _firmwareUpdateSuccess = false;
    char _firmwareUpdateError[128] = "";

    // Web-file upload result (/fileupdate reply), same pattern: set by
    // handleFileUpload(), cleared at each upload start and after each reply.
    // The longest reason is 162 chars (the saved-web-page text for the logo).
    bool _fileUploadSuccess = false;
    char _fileUploadError[192] = "";

    // Thread synchronization
    SemaphoreHandle_t _fileMutex = NULL;
    SemaphoreHandle_t _loginUserMutex = NULL;

    // STOP lane: a second, plain web server on its own port (NetPorts::stop) and
    // task, serving only POST /stopMotors and /hardStopOn, so the page's STOP does
    // not wait behind the main server (one connection at a time: an idle browser
    // connection, an upload, a slow client). Each request needs the per-boot token
    // in the form field "t"; the page reads port and token from /status (behind
    // the login gate). Port and token are set in begin() before either server
    // starts and never change.
    static constexpr size_t STOP_TOKEN_LEN = 16;                  // hex characters
    static constexpr unsigned long STOP_LANE_WARN_MS = 10000;     // bad-token WARN interval
    WebServer* _stopLane = nullptr;
    int _stopPort = 0;
    char _stopToken[STOP_TOKEN_LEN + 1] = "";
    unsigned long _stopLaneWarnMs = 0;                            // lane task only (0 = none yet)
    void beginStopLane(int port);
    bool checkStopLaneToken();                                    // lane task; sends the 403 itself
    static void stopLaneTask(void* param);

    // Route setup methods
    void setupStaticRoutes();
    void setupMainPageRoutes();
    void setupSystemControlRoutes();
    void setupMotorControlRoutes();
    void setupConfigurationRoutes();
    void setupAPIRoutes();
    void setupDebugRoutes();
    void setupFileUploadRoute();
    void setupFirmwareUploadRoute();

    // OTA update methods
    void handleOTAUpload();
    void handleFileUpload();
    void handleFirmwareUpload();
    bool updateFirmware(uint8_t* firmwareData, size_t firmwareSize);
    bool isValidUpdateFile(const String& filename);
    void sendOTAResponse(const String& message, bool success = true);
    
    // Utility methods for file handling and HTML generation
    bool streamStaticFile(const String& filePath, const String& contentType, const char* cacheControl = nullptr);
    void sendFallbackPage();
    bool verifyUploadedFile(const String& filename, size_t expectedSize);
    String generateOTAUploadHTML();
    String generateUploadJavaScript();
    String generateProgressBarHTML();
    bool parseFloat(const String& str, float& outValue);
    // Sends 409 and returns true while the hard stop is latched (motion requests)
    bool refuseIfHardStop(const char* what);
    // The web login check for the current request: true when the login is off
    // (username or password blank) or the request carries the right credentials
    bool isRequestAuthorized();
    // End of a handler that restarts: closes its connection and the listening
    // socket (no connection left waiting for a reply), waits 1 s, restarts
    void restartAfterResponse();
};

#endif // WEB_SERVER_H