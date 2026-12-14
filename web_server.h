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

// What the front door decided about one waiting connection (see FrontDoorWebServer)
enum class FrontDoorVerdict : uint8_t {
    Wait,       // nothing yet, or an incomplete request that may still grow
    Ready,      // hand it to the core parser
    Closed,     // the peer closed or reset it before sending a request
    NotHttp,    // the first bytes are not an HTTP method and a space
    TimedOut    // not ready within FrontDoorWebServer::READY_TIMEOUT_MS of being accepted
};

// Counters of one front door (read by the serial task: copied from atomics)
struct FrontDoorStats {
    uint32_t accepted = 0;    // connections taken from the listening socket
    uint32_t served = 0;      // handed to the core WebServer
    uint32_t timedOut = 0;    // dropped: not ready in time
    uint32_t evicted = 0;     // dropped to make room for a newer connection
    uint32_t rejected = 0;    // dropped: not an HTTP request
    uint32_t closed = 0;      // closed or reset by the peer while waiting
};

// The core WebServer serves one connection at a time: handleClient() accepts one and
// holds it up to HTTP_MAX_DATA_WAIT (5 s) waiting for its first byte, and a client
// that sends part of a header and stalls keeps the parser busy for ~20 s. Idle
// browser preconnects cause the 5 s case in normal use. The front door accepts up
// to SLOTS connections itself and hands one to the core only once its request has
// arrived (one per handleClient() call, oldest first, as the core serves one request
// per call). Waiting connections are looked at with a non-consuming peek
// (MSG_PEEK) and FIONREAD only: no data is read and no buffer is allocated, so the
// core parser later reads the whole request, upload bodies included, from the same
// socket as before. When all slots are taken (and none can be evicted), new
// connections stay in the lwIP backlog. Not covered: once handed over, an upload or a
// client that does not read a large reply still holds the server (hence the STOP
// lane). The slots and the peek buffer are used only by the task that calls
// handleClient() (and close(), from that task); the counters are atomics.
// lwIP returns only the first queued segment to a peek, while FIONREAD counts all
// queued bytes; a request split over segments is therefore recognised by its byte
// count settling (SPLIT_SETTLE_MS), not by its contents.
class FrontDoorWebServer : public WebServer {
public:
    static constexpr int SLOTS = 4;                             // waiting connections per server
    static constexpr size_t PEEK_BUF_SIZE = 1460;               // >= one segment (lwIP MSS 1436)
    static constexpr int READY_TOTAL_BYTES = 2048;              // this much queued: let the core parse it
    static constexpr int SMALL_BODY_MAX = 1024;                 // Content-Length waited for ...
    static constexpr int SMALL_REQUEST_MAX = 2048;              // ... if header + body is at most this
    static constexpr unsigned long SPLIT_SETTLE_MS = 250;       // more segments queued, count unchanged this long
    static constexpr unsigned long READY_TIMEOUT_MS = 10000;    // from accept: not ready by then -> dropped
    static constexpr unsigned long EVICT_MIN_AGE_MS = 1000;     // a waiting slot may be evicted after this
    static constexpr int MAX_ACCEPTS_PER_CALL = 8;              // bound on the accept loop per handleClient()

    explicit FrontDoorWebServer(int port) : WebServer(port) {}

    void handleClient() override;
    void close() override;                                      // also drops every waiting connection
    FrontDoorStats stats() const;

    // The decision for one waiting connection, from one peek. n: the peek's result
    // (bytes in buf, 0 = peer closed, < 0 = error); wouldBlock: n < 0 because no data
    // is there yet; total: bytes queued (FIONREAD, -1 if unknown); bufSize: the peek
    // buffer's size; ageMs: since accept; stableMs: since total last changed.
    // No side effects (a host model of it is tested).
    static FrontDoorVerdict decide(const uint8_t* buf, int n, bool wouldBlock, int total,
                                   size_t bufSize, unsigned long ageMs, unsigned long stableMs);

private:
    struct Slot {
        NetworkClient client;          // empty (no reference) while the slot is free
        bool used = false;
        bool ready = false;
        uint32_t seq = 0;              // accept order: hand-over and eviction take the lowest
        unsigned long acceptedMs = 0;
        unsigned long changedMs = 0;   // when lastTotal last changed
        int lastTotal = -1;
    };
    Slot _slots[SLOTS];
    uint8_t _peekBuf[PEEK_BUF_SIZE];
    uint32_t _nextSeq = 0;

    std::atomic<uint32_t> _accepted{0};
    std::atomic<uint32_t> _served{0};
    std::atomic<uint32_t> _timedOut{0};
    std::atomic<uint32_t> _evicted{0};
    std::atomic<uint32_t> _rejected{0};
    std::atomic<uint32_t> _closed{0};

    void serviceSlot(int i, unsigned long now);
    int freeSlotIndex() const;
    // Oldest used slot with ready == wantReady that has waited at least minAgeMs; -1 if none
    int oldestSlot(bool wantReady, unsigned long now, unsigned long minAgeMs) const;
    void dropSlot(int i);       // closes the connection (stop()) and frees the slot
    void releaseSlot(int i);    // frees the slot without closing (handed over)
};

// The core WebServer plus hasUpload() and the restart handling.
// hasUpload(): core 3.3.5 calls a route's upload callback (/fileupdate, /firmware)
// for any POST to it that is not multipart/form-data, through its raw-body path
// (RAW_START/WRITE/END), and then there is no upload object: upload() would
// dereference a null pointer and crash the firmware. The upload callbacks return at
// once when hasUpload() is false.
class UploadAwareWebServer : public FrontDoorWebServer {
public:
    using FrontDoorWebServer::FrontDoorWebServer;
    bool hasUpload() const { return (bool)_currentUpload; }

    // A restart asked for by another task (RestartRequest: serial WIFI_RESET /
    // PORTS_RESET, rotctl R) is carried out here, in the web task, between requests.
    // The sketch calls server->handleClient() through this class, so this runs.
    void handleClient() override {
        if (RestartRequest::pending()) closeAndRestart();
        FrontDoorWebServer::handleClient();
    }

    // Close the current connection, the waiting ones (front door) and the listening
    // socket, wait 1 s, restart (see WebServerManager::restartAfterResponse() for
    // why). Does not return.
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

    // Front door counters of the main server (lane = false) or the STOP lane (true);
    // false before that server exists. Safe from any task (serial STATUS).
    bool getFrontDoorStats(bool lane, FrontDoorStats& out) const;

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

    // The two servers for getFrontDoorStats() (another task): set once each server
    // object exists; `server` and `_stopLane` are plain pointers of the web tasks
    std::atomic<FrontDoorWebServer*> _mainDoor{nullptr};
    std::atomic<FrontDoorWebServer*> _laneDoor{nullptr};

    // Thread synchronization
    SemaphoreHandle_t _fileMutex = NULL;
    SemaphoreHandle_t _loginUserMutex = NULL;

    // STOP lane: a second, plain web server on its own port (NetPorts::stop) and
    // task, serving only POST /stopMotors and /hardStopOn, so the page's STOP does
    // not wait behind the main server (one request at a time: the front door keeps
    // idle and incomplete connections out of its way, but an upload or a client that
    // reads a large reply slowly still holds it). Each request needs the per-boot token
    // in the form field "t"; the page reads port and token from /status (behind
    // the login gate). Port and token are set in begin() before either server
    // starts and never change.
    static constexpr size_t STOP_TOKEN_LEN = 16;                  // hex characters
    static constexpr unsigned long STOP_LANE_WARN_MS = 10000;     // bad-token WARN interval
    FrontDoorWebServer* _stopLane = nullptr;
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