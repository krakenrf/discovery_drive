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
 
#include "web_server.h"
#include "emc_test.h"  // EMC_TEST_BUILD
#include "net_ports.h"
#include "storage_status.h"
#include <errno.h>
#include <esp_random.h>
#include <lwip/sockets.h>   // lwip_recv / lwip_ioctl for the front door's peek

// Rounding helpers — control JSON precision without String heap allocations
static inline float r2(float v) { return roundf(v * 100.0f) / 100.0f; }
static inline float r1(float v) { return roundf(v * 10.0f) / 10.0f; }
static inline float r3(float v) { return roundf(v * 1000.0f) / 1000.0f; }

// A request argument as an unsigned 32-bit number: digits only, 1..10 characters,
// at most 4294967295 (the web log position and boot id in /status, /setWindStowOffset)
static bool parseUint32Digits(const String& text, uint32_t& value) {
    if (text.length() < 1 || text.length() > 10) return false;
    uint64_t v = 0;
    for (unsigned int i = 0; i < text.length(); i++) {
        char c = text[i];
        if (c < '0' || c > '9') return false;
        v = v * 10 + (uint64_t)(c - '0');
    }
    if (v > 0xFFFFFFFFull) return false;
    value = (uint32_t)v;
    return true;
}

// =============================================================================
// FRONT DOOR (see FrontDoorWebServer in web_server.h)
// =============================================================================

static inline bool fdUpper(uint8_t c) { return c >= 'A' && c <= 'Z'; }
static inline uint8_t fdLower(uint8_t c) { return (c >= 'A' && c <= 'Z') ? (uint8_t)(c + 32) : c; }

// True if buf[pos..end) starts with text (lower case), ASCII case ignored
static bool fdStartsWithNoCase(const uint8_t* buf, int pos, int end, const char* text) {
    for (int k = 0; text[k] != '\0'; k++) {
        if (pos + k >= end || fdLower(buf[pos + k]) != (uint8_t)text[k]) return false;
    }
    return true;
}

FrontDoorVerdict FrontDoorWebServer::decide(const uint8_t* buf, int n, bool wouldBlock, int total,
                                            size_t bufSize, unsigned long ageMs, unsigned long stableMs) {
    // "Not yet" turns into a timeout once the connection has waited too long
    const FrontDoorVerdict waitOrTimeout =
        (ageMs >= READY_TIMEOUT_MS) ? FrontDoorVerdict::TimedOut : FrontDoorVerdict::Wait;

    if (n == 0) return FrontDoorVerdict::Closed;                                  // FIN, nothing sent
    if (n < 0) return wouldBlock ? waitOrTimeout : FrontDoorVerdict::Closed;      // no data yet / reset, error
    if (total < n) total = n;                                                     // FIONREAD failed: what was seen

    // Request line: 1..7 upper-case letters, then a space (fewer bytes that can
    // still become one: not decided yet)
    int i = 0;
    while (i < n && i < 7 && fdUpper(buf[i])) i++;
    if (i < n && (i == 0 || buf[i] != ' ')) return FrontDoorVerdict::NotHttp;

    // End of the header within the peeked bytes
    int headerLen = -1;
    for (int k = 3; k < n; k++) {
        if (buf[k - 3] == '\r' && buf[k - 2] == '\n' && buf[k - 1] == '\r' && buf[k] == '\n') {
            headerLen = k + 1;
            break;
        }
    }

    if (headerLen > 0) {
        // A small body (form fields, the lane's token) that may come in a later
        // segment is waited for, so the core parser finds it queued. Anything else
        // (no body, a large or multipart one, an unusable Content-Length) goes at once.
        long contentLength = -1;    // -1: none; -2: unusable (malformed, repeated, > 9 digits)
        bool multipart = false;
        for (int p = 0; p + 4 < headerLen; p++) {     // each CRLF before the empty line starts a header line
            if (buf[p] != '\r' || buf[p + 1] != '\n') continue;
            int s = p + 2;
            if (fdStartsWithNoCase(buf, s, headerLen, "content-length:")) {
                int v = s + 15;
                while (v < headerLen && (buf[v] == ' ' || buf[v] == '\t')) v++;
                long value = 0;
                int digits = 0;
                while (v < headerLen && buf[v] >= '0' && buf[v] <= '9') {
                    if (digits < 9) value = value * 10 + (buf[v] - '0');
                    digits++;
                    v++;
                }
                while (v < headerLen && (buf[v] == ' ' || buf[v] == '\t')) v++;
                bool ok = (digits >= 1 && digits <= 9 && v < headerLen && buf[v] == '\r');
                contentLength = (ok && contentLength == -1) ? value : -2;
            } else if (fdStartsWithNoCase(buf, s, headerLen, "content-type:")) {
                int v = s + 13;
                while (v < headerLen && (buf[v] == ' ' || buf[v] == '\t')) v++;
                if (fdStartsWithNoCase(buf, v, headerLen, "multipart/form-data")) multipart = true;
            }
        }
        if (!multipart && contentLength >= 1 && contentLength <= SMALL_BODY_MAX &&
            headerLen + contentLength <= SMALL_REQUEST_MAX) {
            return (total >= headerLen + contentLength) ? FrontDoorVerdict::Ready : waitOrTimeout;
        }
        return FrontDoorVerdict::Ready;
    }

    // No end of header in the peeked bytes
    if ((size_t)n >= bufSize || total >= READY_TOTAL_BYTES) return FrontDoorVerdict::Ready;  // large: the core parses it, as before
    if (total > n && stableMs >= SPLIT_SETTLE_MS) return FrontDoorVerdict::Ready;           // split over segments, no more coming
    return waitOrTimeout;
}

// Called every 20 ms by the task that owns this server
void FrontDoorWebServer::handleClient() {
    unsigned long now = millis();

    // 1. The waiting connections
    for (int i = 0; i < SLOTS; i++) {
        if (_slots[i].used && !_slots[i].ready) serviceSlot(i, now);
    }

    // 2. New connections, while a slot is free, or one can be evicted for a connection
    //    that is really there (hasClient() takes it from the backlog and accept()
    //    returns it). Otherwise they stay in the lwIP backlog.
    for (int k = 0; k < MAX_ACCEPTS_PER_CALL; k++) {
        int i = freeSlotIndex();
        if (i < 0) {
            int victim = oldestSlot(false, now, EVICT_MIN_AGE_MS);
            if (victim < 0 || !_server.hasClient()) break;
            dropSlot(victim);
            _evicted++;
            i = victim;
        }
        NetworkClient incoming = _server.accept();
        if (incoming.fd() < 0) break;       // nothing waiting
        Slot& s = _slots[i];
        s.client = incoming;
        s.used = true;
        s.ready = false;
        s.seq = _nextSeq++;
        s.acceptedMs = now;
        s.changedMs = now;
        s.lastTotal = -1;
        _accepted++;
        serviceSlot(i, now);                // a request that came with the connection: ready now
    }

    // 3. The oldest ready connection goes to the core, which parses and answers it in
    //    this same call (HC_WAIT_READ with data available). While the core is still on
    //    a connection, it just carries on with that one.
    if (_currentStatus == HC_NONE) {
        int r = oldestSlot(true, now, 0);
        if (r < 0) return;                  // (the core would accept() by itself)
        _currentClient = _slots[r].client;
        releaseSlot(r);
        _currentStatus = HC_WAIT_READ;
        _statusChange = millis();
        _served++;
    }
    WebServer::handleClient();
}

// One peek and FIONREAD: nothing is read from the socket and nothing is allocated
void FrontDoorWebServer::serviceSlot(int i, unsigned long now) {
    Slot& s = _slots[i];
    int fd = s.client.fd();
    int n = -1;
    bool wouldBlock = false;
    int total = -1;
    if (fd >= 0) {
        n = (int)lwip_recv(fd, _peekBuf, sizeof(_peekBuf), MSG_PEEK | MSG_DONTWAIT);
        wouldBlock = (n < 0) && (errno == EWOULDBLOCK || errno == EAGAIN);
        if (n > 0 && lwip_ioctl(fd, FIONREAD, &total) < 0) total = -1;
    }
    if (total != s.lastTotal) {
        s.lastTotal = total;
        s.changedMs = now;
    }
    switch (decide(_peekBuf, n, wouldBlock, total, sizeof(_peekBuf), now - s.acceptedMs, now - s.changedMs)) {
        case FrontDoorVerdict::Wait:     break;
        case FrontDoorVerdict::Ready:    s.ready = true; break;
        case FrontDoorVerdict::Closed:   _closed++;   dropSlot(i); break;
        case FrontDoorVerdict::NotHttp:  _rejected++; dropSlot(i); break;
        case FrontDoorVerdict::TimedOut: _timedOut++; dropSlot(i); break;
    }
}

int FrontDoorWebServer::freeSlotIndex() const {
    for (int i = 0; i < SLOTS; i++) {
        if (!_slots[i].used) return i;
    }
    return -1;
}

int FrontDoorWebServer::oldestSlot(bool wantReady, unsigned long now, unsigned long minAgeMs) const {
    int best = -1;
    for (int i = 0; i < SLOTS; i++) {
        const Slot& s = _slots[i];
        if (!s.used || s.ready != wantReady || now - s.acceptedMs < minAgeMs) continue;
        if (best < 0 || (int32_t)(s.seq - _slots[best].seq) < 0) best = i;
    }
    return best;
}

void FrontDoorWebServer::dropSlot(int i) {
    _slots[i].client.stop();                // closes the socket (a reset if data is unread)
    releaseSlot(i);
}

void FrontDoorWebServer::releaseSlot(int i) {
    _slots[i].client = NetworkClient();     // gives up this slot's reference
    _slots[i].used = false;
    _slots[i].ready = false;
}

// From the owning task only (begin(), closeAndRestart())
void FrontDoorWebServer::close() {
    for (int i = 0; i < SLOTS; i++) {
        if (_slots[i].used) dropSlot(i);
    }
    WebServer::close();
}

FrontDoorStats FrontDoorWebServer::stats() const {
    FrontDoorStats st;
    st.accepted = _accepted.load();
    st.served = _served.load();
    st.timedOut = _timedOut.load();
    st.evicted = _evicted.load();
    st.rejected = _rejected.load();
    st.closed = _closed.load();
    return st;
}

bool WebServerManager::getFrontDoorStats(bool lane, FrontDoorStats& out) const {
    FrontDoorWebServer* door = lane ? _laneDoor.load() : _mainDoor.load();
    if (door == nullptr) return false;
    out = door->stats();
    return true;
}

// =============================================================================
// CONSTRUCTOR AND INITIALIZATION
// =============================================================================

WebServerManager::WebServerManager(Preferences& prefs, MotorSensorController& motorController, INA219Manager& ina219Manager, 
                StellariumPoller& stellariumPoller, WeatherPoller& weatherPoller, SerialManager& serialManager, 
                WiFiManager& wifiManager, RotctlWifi& rotctlWifi, Logger& logger)
    : preferences(prefs), msc(motorController), ina219Manager(ina219Manager), stellariumPoller(stellariumPoller),
      weatherPoller(weatherPoller), serialManager(serialManager), wifiManager(wifiManager), rotctlWifi(rotctlWifi), _logger(logger) {
    
    _fileMutex = xSemaphoreCreateMutex();
    _loginUserMutex = xSemaphoreCreateMutex();
}

void WebServerManager::begin() {
    NetPorts ports = getNetPorts(preferences);
    int httpPort = ports.http;

    // STOP lane port and token, set before either server starts (the token is
    // 64 random bits; begin() runs after the WiFi start, so the radio feeds the
    // hardware random number generator)
    _stopPort = ports.stop;
    snprintf(_stopToken, sizeof(_stopToken), "%08lx%08lx",
             (unsigned long)esp_random(), (unsigned long)esp_random());

    server = new UploadAwareWebServer(httpPort);
    _mainDoor.store(server);

    // Data replies are not stored by the browser: "Cache-Control: no-store" on every
    // GET reply except the page ("/") and its static files, which keep their own
    // Cache-Control (sendHeader() appends, so they must not get a second one).
    // Runs before the route handler; the core clears response headers per request.
    server->addMiddleware([](WebServer& srv, Middleware::Callback next) {
        if (srv.method() == HTTP_GET) {
            String uri = srv.uri();
            if (uri != "/" && uri != "/styles.css" && uri != "/script.js" && uri != "/Logo-Circle-Cream.png") {
                srv.sendHeader("Cache-Control", "no-store");
            }
        }
        return next();
    });

    // The web login gate: when a login is set, every request needs it - all routes,
    // the static files and unknown paths alike. Added after the no-store middleware,
    // so a 401 to a GET carries no-store too. Ordinary 401s are not logged (a browser's
    // first request never has credentials). Uploads are also checked in their upload
    // callbacks, which the core runs while it parses the body, before this chain.
    server->addMiddleware([this](WebServer& srv, Middleware::Callback next) {
        if (!isRequestAuthorized()) {
            srv.requestAuthentication();   // 401, basic auth; the route handler does not run
            return false;
        }
        return next();
    });

    safeCopy(wifi_ssid, preferences.getString("wifi_ssid", "").c_str(), sizeof(wifi_ssid));
    safeCopy(wifi_password, preferences.getString("wifi_password", "").c_str(), sizeof(wifi_password));
    safeCopy(_loginUser, preferences.getString("loginUser", "").c_str(), sizeof(_loginUser));
    safeCopy(_loginPassword, preferences.getString("loginPassword", "").c_str(), sizeof(_loginPassword));

    setupRoutes();

    server->begin();
    _logger.info("HTTP server started on port " + String(httpPort));

    beginStopLane(_stopPort);
}

// =============================================================================
// STOP LANE
// =============================================================================

// A second, plain core WebServer for the page's STOP and HARD STOP (see web_server.h).
// The page sends each to both servers; both actions are safe to receive twice. The
// lane checks no web login: its token is only readable through /status, behind the
// gate. Its replies carry "Access-Control-Allow-Origin: *" (enableCORS()), because
// the page (main port) is another origin; the page sends a form-encoded POST, a
// CORS "simple request", so there is no preflight.
void WebServerManager::beginStopLane(int port) {
    _stopLane = new FrontDoorWebServer(port);   // same front door as the main server
    _laneDoor.store(_stopLane);
    _stopLane->enableCORS(true);

    // STOP: never refused (safe mode, hard stop); does not latch
    _stopLane->on("/stopMotors", HTTP_POST, [this]() {
        if (!checkStopLaneToken()) return;
        msc.haltMotion("web stop lane");
        _stopLane->send(204);
    });

    // HARD STOP on (release only on the main server)
    _stopLane->on("/hardStopOn", HTTP_POST, [this]() {
        if (!checkStopLaneToken()) return;
        msc.setHardStop(true, "web stop lane");
        _stopLane->send(200, "text/plain", "Hard stop ON");
    });

    _stopLane->onNotFound([this]() {
        _stopLane->send(404, "text/plain", "Not found");
    });

    _stopLane->begin();
    _logger.info("STOP lane web server started on port " + String(port));

    xTaskCreatePinnedToCore(
        stopLaneTask
        ,  "Web Stop Lane"
        ,  5108  // peak 2584 (STOP through the lane); size rule: see the task creation in discovery_drive.ino
        ,  this
        ,  1   // Priority (same as the main web task)
        ,  NULL
        ,  1   // Core
    );
}

// Lane task: the token check. Constant time over the token length, so the reply
// time does not tell how much of a guess was right. A wrong or missing token gets
// 403; the WARN is logged at most every STOP_LANE_WARN_MS.
bool WebServerManager::checkStopLaneToken() {
    const String& given = _stopLane->arg("t");
    bool ok = (given.length() == STOP_TOKEN_LEN);
    if (ok) {
        uint8_t diff = 0;
        for (size_t i = 0; i < STOP_TOKEN_LEN; i++) {
            diff |= (uint8_t)given[i] ^ (uint8_t)_stopToken[i];
        }
        ok = (diff == 0);
    }
    if (ok) return true;

    unsigned long now = millis();
    if (_stopLaneWarnMs == 0 || now - _stopLaneWarnMs >= STOP_LANE_WARN_MS) {
        _stopLaneWarnMs = (now == 0) ? 1 : now;
        _logger.warn("STOP lane: request to " + _stopLane->uri() + " from " +
                     _stopLane->client().remoteIP().toString() + " refused - token missing or wrong");
    }
    _stopLane->send(403, "text/plain", "Stop token missing or wrong");
    return false;
}

void WebServerManager::stopLaneTask(void* param) {
    WebServerManager* self = static_cast<WebServerManager*>(param);
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = 20 / portTICK_PERIOD_MS;
    for (;;) {
        // WiFi switched off: nothing to serve (as the sketch's web task does)
        if (self->wifiManager.wifiDisabled.load()) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            xLastWakeTime = xTaskGetTickCount();
            continue;
        }
        self->_stopLane->handleClient();
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

// =============================================================================
// ROUTE SETUP
// =============================================================================

void WebServerManager::setupRoutes() {
    // Static file routes
    setupStaticRoutes();
    
    // Main page and OTA routes
    setupMainPageRoutes();
    
    // System control routes
    setupSystemControlRoutes();
    
    // Motor control routes  
    setupMotorControlRoutes();
    
    // Configuration routes
    setupConfigurationRoutes();
    
    // API and data routes
    setupAPIRoutes();
    
    // Debug and error handling
    setupDebugRoutes();
    
    _logger.debug("All routes registered");
}

void WebServerManager::setupStaticRoutes() {
    // Cache static assets for 1 hour — on page refresh, the browser serves
    // these from cache instead of hitting the ESP32, which can only handle
    // one request per handleClient() tick. The max-age goes out only with a
    // served file: a 404 or 503 is no-store, so it is not kept once the file is
    // there (the no-store middleware skips these URLs; this is their only header).
    server->on("/styles.css", HTTP_GET, [this]() {
        handleStaticFile("/styles.css", "text/css", "max-age=3600");
    });

    server->on("/script.js", HTTP_GET, [this]() {
        handleStaticFile("/script.js", "application/javascript", "max-age=3600");
    });

    server->on("/Logo-Circle-Cream.png", HTTP_GET, [this]() {
        handleStaticFile("/Logo-Circle-Cream.png", "image/png", "max-age=86400");
    });
}

void WebServerManager::setupMainPageRoutes() {
    // Main page route (the login is checked by the gate middleware in begin())
    server->on("/", HTTP_GET, [this]() {
        // Stream HTML directly from LittleFS — no ~40KB heap allocation.
        // Checkbox states are synced by JavaScript via /config and /status.
        // Filesystem not mounted or /index.html missing: the built-in fallback page.
        // Served page: no Cache-Control (as before); fallback page and 503: no-store.
        if (!streamStaticFile("/index.html", "text/html")) sendFallbackPage();
    });

    // OTA Update routes
    server->on("/ota", HTTP_GET, [this]() {
        handleOTAUpload();
    });

    setupFileUploadRoute();
    setupFirmwareUploadRoute();
}

void WebServerManager::setupSystemControlRoutes() {
    server->on("/restart", HTTP_POST, [this]() {
        String htmlResponse = createRestartResponse("Restarting", "Restarting...");
        server->send(200, "text/html", htmlResponse);
        restartAfterResponse();
    });

    server->on("/resetNeedsUnwind", HTTP_POST, [this]() {
        String htmlResponse = createRestartResponse("Restarting", "Restarting...");
        server->send(200, "text/html", htmlResponse);
        // Next boot: count 0 (old key, the fallback without "az_wrap"), side from the first reading.
        // The hard stop goes on first (not persisted), so no motor moves until the
        // restart and the control task cannot save "az_wrap" again after it is removed
        // (it saves when the dish passes a boundary margin). The short wait lets a
        // dish that is still coasting come to rest, so any save that coasting
        // triggers happens before the keys are cleared, not after.
        msc.setHardStop(true, "Reset Needs Unwind");
        delay(200);
        bool removed = !preferences.isKey("az_wrap") || preferences.remove("az_wrap");
        bool zeroed = preferences.putInt("needs_unwind", 0) != 0;
        if (!removed || !zeroed) _logger.error("Reset Needs Unwind: clearing the saved cable-wrap count failed");
        restartAfterResponse();
    });

#if EMC_TEST_BUILD
    // Deliberately not exposed in the UI — EMC test labs enter test mode by
    // visiting this URL directly in a browser (hence HTTP_ANY, not just POST)
    server->on("/enterEmcMode", HTTP_ANY, [this]() {
        String htmlResponse = createRestartResponse("EMC Test Mode", "Rebooting into EMC test mode...");
        server->send(200, "text/html", htmlResponse);
        preferences.putBool("emc_mode", true);
        restartAfterResponse();
    });
#else
    // Standard firmware: the EMC test mode is only in the EMC test build
    // (EMC_TEST_BUILD in emc_test.h)
    server->on("/enterEmcMode", HTTP_ANY, [this]() {
        server->send(404, "text/plain",
                     "EMC test mode is not included in this firmware. It needs the EMC test build "
                     "(EMC_TEST_BUILD set to 1 in emc_test.h).");
    });
#endif

    server->on("/resetEEPROM", HTTP_POST, [this]() {
        String htmlResponse = createRestartResponse("Restarting", "Restarting...");
        server->send(200, "text/html", htmlResponse);

        // Erase everything except the elevation tare ("el_cal") and the cable-wrap
        // state ("az_wrap", count + side; "needs_unwind", count only, while the side
        // is not known yet). The hard stop goes on first, so no motor moves until
        // the restart: the cable-wrap state cannot change, and the control task has
        // nothing to persist, while the namespace is cleared and written back.
        msc.setHardStop(true, "Reset EEPROM");

        // el_cal from NVS: setElStartAngle() writes memory and NVS together, and
        // getElStartAngle() returns 0 on a mutex timeout. A unit that never had
        // el_cal keeps none (EL start angle from the first valid reading at boot).
        bool hadElCal = preferences.isKey("el_cal");
        float elCal = preferences.getFloat("el_cal", 0.0f);
        bool hadUnwind = preferences.isKey("needs_unwind") || preferences.isKey("az_wrap");

        // Write back straight after the clear (no delay in between)
        bool cleared = preferences.clear();
        // Live state: NVS is only updated by the control task (on change, away from
        // the 0/180 boundaries, and not in cal mode)
        int wrap = msc.getAzWrapPacked();
        int unwind = 0;
        int side = 0;
        bool sideKnown = MotorSensorController::decodeAzWrap(wrap, unwind, side);
        if (!sideKnown) unwind = msc.needs_unwind.load();
        bool keepUnwind = sideKnown || hadUnwind || unwind != 0;   // a missing key reads as 0
        bool elCalOk = !hadElCal || preferences.putFloat("el_cal", elCal) != 0;
        bool unwindOk = true;
        if (sideKnown) unwindOk = preferences.putInt("az_wrap", wrap) != 0;
        else if (keepUnwind) unwindOk = preferences.putInt("needs_unwind", unwind) != 0;
        preferences.end();

        if (!cleared) _logger.error("Reset EEPROM: clearing the saved settings failed");
        if (!elCalOk) _logger.error("Reset EEPROM: writing back el_cal (" + String(elCal, 2) + ") failed");
        if (!unwindOk) _logger.error("Reset EEPROM: writing back the cable-wrap count (" + String(unwind) + ") failed");
        String kept;
        if (hadElCal) kept = "el_cal = " + String(elCal, 2);
        else kept = "el_cal not set";
        if (sideKnown) kept += ", needs_unwind = " + String(unwind) + ", side " + String(side ? "high" : "low");
        else if (keepUnwind) kept += ", needs_unwind = " + String(unwind) + " (side not known yet)";
        else kept += ", needs_unwind not set (0)";
        _logger.info("Reset EEPROM: all saved settings erased except the elevation tare and cable-wrap counter (" +
                     kept + ") - restarting");
        restartAfterResponse();
    });

    server->on("/setDebugLevel", HTTP_POST, [this]() {
        if (server->hasArg("debugLevel")) {
            int debugLevel = server->arg("debugLevel").toInt();
            _logger.setDebugLevel(debugLevel);
            _logger.info("Debug level changed via web interface to: " + String(debugLevel));
        }
        server->send(204);
    });

    server->on("/setSerialOutputDisabled", HTTP_GET, [this]() {
        if (server->hasArg("disabled")) {
            String disabledStr = server->arg("disabled");
            bool disabled = (disabledStr == "true");
            _logger.setSerialOutputDisabled(disabled);
            _logger.info("Serial output " + String(disabled ? "disabled" : "enabled") + " via web interface");
            server->send(200, "text/plain", "Serial output " + String(disabled ? "disabled" : "enabled"));
        } else {
            server->send(400, "text/plain", "Missing disabled parameter");
        }
    });

    server->on("/version", HTTP_GET, [this]() {
        server->send(200, "text/plain", firmwareVersion);
    });
}

void WebServerManager::setupMotorControlRoutes() {
    server->on("/update_variable", HTTP_POST, [this]() {
        if (refuseIfHardStop("web setpoint change")) return;

        if (server->hasArg("new_setpoint_el")) {
            String update_var = server->arg("new_setpoint_el");
            if (update_var.length() != 0) {
                float el;
                bool flipMode = msc.isFlipModeEnabled();
                float minEl = flipMode ? 0.0f : (msc.isExtendedElEnabled() ? -90.0f : 0.0f);
                float maxEl = flipMode ? 180.0f : 90.0f;
                if (parseFloat(update_var, el) && el >= minEl && el <= maxEl) {
                    msc.setSetPointEl(flipMode ? MotorSensorController::flipToInternal(el) : el);
                }
            }
        }

        if (server->hasArg("new_setpoint_az")) {
            String update_var = server->arg("new_setpoint_az");
            float az;
            if (parseFloat(update_var, az)) {
                az = fmod(az, 360.0);
                if (az < 0) {
                    az += 360.0;
                }
                msc.setSetPointAz(az);
            }
        }
        server->send(204);
    });


    // In the motor control routes section, update the home function:
    server->on("/submitHome", HTTP_POST, [this]() {
        if (refuseIfHardStop("web home command")) return;

        float homeAz = 0.0;
        float homeEl = msc.getHomeElInternal();

        // Check if wind-based home is enabled
        if (weatherPoller.isWindBasedHomeEnabled()) {
            homeAz = weatherPoller.getWindBasedHomePosition();
            _logger.info("Using wind-based home position: " + String(homeAz, 1) + "°");
        }

        msc.forceStopMs(100);
        msc.setSetPointAz(homeAz);
        msc.setSetPointEl(homeEl);
        server->send(204);
    });

    // STOP: never refused (safe mode, hard stop); does not latch
    server->on("/stopMotors", HTTP_POST, [this]() {
        msc.haltMotion("web");
        server->send(204);
    });

    // HARD STOP: latched until released here, over serial or by a restart
    server->on("/hardStopOn", HTTP_POST, [this]() {
        msc.setHardStop(true, "web");
        server->send(200, "text/plain", "Hard stop ON");
    });
    server->on("/hardStopOff", HTTP_POST, [this]() {
        msc.setHardStop(false, "web");
        server->send(200, "text/plain", "Hard stop OFF");
    });

    server->on("/calon", HTTP_GET, [this]() {
        msc.activateCalMode(true);
        server->send(200, "text/plain", "Cal is On");
    });

    server->on("/caloff", HTTP_GET, [this]() {
        msc.activateCalMode(false);
        server->send(200, "text/plain", "Cal is Off");
    });

    server->on("/calEl", HTTP_GET, [this]() {
        if (msc.calibrate_elevation()) {
            server->send(200, "text/plain", "Cal Complete");
        } else if (!msc.calMode) {
            server->send(200, "text/plain", "Cal Mode OFF");
        } else {
            server->send(503, "text/plain", "Cal Failed - EL sensor unreadable");
        }
    });

    server->on("/moveAz", HTTP_GET, [this]() {
        if (refuseIfHardStop("web calibration jog")) return;
        if (server->hasArg("value")) {
            if (msc.calMode) {
                String value = server->arg("value");
                // Refused (bad value 400, hold/busy 409) -> the page alerts the reason
                MotorSensorController::CalJogResult r = msc.calMoveMotor(value.c_str(), "AZ");
                if (r.reason != nullptr) {
                    server->send(r.status, "text/plain", r.reason);
                } else {
                    server->send(200, "text/plain", "Azimuth moved to: " + value);
                }
            } else {
                server->send(200, "text/plain", "Cal Mode OFF");
            }
        } else {
            server->send(400, "text/plain", "Value parameter missing");
        }
    });

    server->on("/moveEl", HTTP_GET, [this]() {
        if (refuseIfHardStop("web calibration jog")) return;
        if (server->hasArg("value")) {
            if (msc.calMode) {
                String value = server->arg("value");
                // Refused (bad value 400, hold/busy 409) -> the page alerts the reason
                MotorSensorController::CalJogResult r = msc.calMoveMotor(value.c_str(), "EL");
                if (r.reason != nullptr) {
                    server->send(r.status, "text/plain", r.reason);
                } else {
                    server->send(200, "text/plain", "Elevation moved to: " + value);
                }
            } else {
                server->send(200, "text/plain", "Cal Mode OFF");
            }
        } else {
            server->send(400, "text/plain", "Value parameter missing");
        }
    });

    server->on("/setSingleMotorModeOn", HTTP_GET, [this]() {
        msc.singleMotorMode = true;
        preferences.putBool("singleMotorMode", msc.singleMotorMode);
        _logger.debug("SingleMotorMode On");
        server->send(200, "text/plain", "SingleMotorMode ON");
    });

    server->on("/setSingleMotorModeOff", HTTP_GET, [this]() {
        msc.singleMotorMode = false;
        preferences.putBool("singleMotorMode", msc.singleMotorMode);
        _logger.debug("SingleMotorMode OFF");
        server->send(200, "text/plain", "SingleMotorMode OFF");
    });

    server->on("/directionLockOn", HTTP_GET, [this]() {
        msc.setDirectionLockEnabled(true);
        server->send(200, "text/plain", "Direction lock ON");
    });

    server->on("/directionLockOff", HTTP_GET, [this]() {
        msc.setDirectionLockEnabled(false);
        server->send(200, "text/plain", "Direction lock OFF");
    });

    server->on("/extendedElOn", HTTP_GET, [this]() {
        msc.setExtendedElEnabled(true);
        server->send(200, "text/plain", "Extended elevation ON");
    });
    server->on("/extendedElOff", HTTP_GET, [this]() {
        // Refused (409, reason) while it could latch the EL bounds fault
        String r = msc.setExtendedElEnabled(false);
        if (r.length() > 0) {
            server->send(409, "text/plain", r);
            return;
        }
        server->send(200, "text/plain", "Extended elevation OFF");
    });

    server->on("/flipModeOn", HTTP_GET, [this]() {
        msc.setFlipModeEnabled(true);
        server->send(200, "text/plain", msc.isFlipModeEnabled() ? "Flip mode ON" : "Flip mode rejected (Negative Elevation off)");
    });
    server->on("/flipModeOff", HTTP_GET, [this]() {
        msc.setFlipModeEnabled(false);
        server->send(200, "text/plain", "Flip mode OFF");
    });

    server->on("/autoHomeOn", HTTP_GET, [this]() {
        msc.setAutoHomeEnabled(true);
        server->send(200, "text/plain", "Auto-home ON");
    });
    server->on("/autoHomeOff", HTTP_GET, [this]() {
        msc.setAutoHomeEnabled(false);
        server->send(200, "text/plain", "Auto-home OFF");
    });

    server->on("/smoothTrackingOn", HTTP_GET, [this]() {
        msc.setSmoothTrackingEnabled(true);
        server->send(200, "text/plain", "Smooth tracking ON");
    });
    server->on("/smoothTrackingOff", HTTP_GET, [this]() {
        msc.setSmoothTrackingEnabled(false);
        server->send(200, "text/plain", "Smooth tracking OFF");
    });

    server->on("/safeModeOn", HTTP_GET, [this]() {
        msc.setSafeMode(true);
        server->send(200, "text/plain", "Safe mode ON");
    });
    server->on("/safeModeOff", HTTP_GET, [this]() {
        msc.setSafeMode(false);
        server->send(200, "text/plain", "Safe mode OFF");
    });

}

void WebServerManager::setupConfigurationRoutes() {
    server->on("/setPassword", HTTP_POST, [this]() {
        // Every web request needs the login once it is set, so a mistake here locks the
        // web interface until serial RESET_WEB_PW: everything is checked before anything
        // is saved, and nothing changes on a 400. Both blank = login off.
        if (!server->hasArg("loginUser") || !server->hasArg("loginPassword")) {
            server->send(400, "text/plain", "Both the username and the password field are required");
            return;
        }
        String newUser = server->arg("loginUser");
        String newPass = server->arg("loginPassword");
        if (newUser.isEmpty() != newPass.isEmpty()) {
            server->send(400, "text/plain", "Enter both a username and a password, or leave both blank to disable the login");
            return;
        }
        if (newUser.indexOf(':') >= 0) {   // basic auth splits user and password at the first ':'
            server->send(400, "text/plain", "The username must not contain ':'");
            return;
        }
        if (newUser.length() > sizeof(_loginUser) - 1) {
            server->send(400, "text/plain", "The username is too long (at most 32 bytes)");
            return;
        }
        if (newPass.length() > sizeof(_loginPassword) - 1) {
            server->send(400, "text/plain", "The password is too long (at most 64 bytes)");
            return;
        }

        // putString() returns the length written, which is 0 for an empty string even
        // when it worked, so the result is checked by reading both keys back. On a
        // failure the previous pair is written back. Either way the login in use is
        // then set from what is stored, so it is the same after a restart.
        String oldUser = preferences.getString("loginUser", "");
        String oldPass = preferences.getString("loginPassword", "");
        preferences.putString("loginUser", newUser);
        preferences.putString("loginPassword", newPass);
        bool saved = preferences.getString("loginUser", "") == newUser &&
                     preferences.getString("loginPassword", "") == newPass;
        if (!saved) {
            preferences.putString("loginUser", oldUser);
            preferences.putString("loginPassword", oldPass);
        }
        String storedUser = preferences.getString("loginUser", "");
        String storedPass = preferences.getString("loginPassword", "");
        setLoginUser(storedUser.c_str());
        setLoginPassword(storedPass.c_str());

        if (!saved) {
            bool unchanged = (storedUser == oldUser && storedPass == oldPass);
            _logger.error(String("Web login: saving failed - ") +
                          (unchanged ? "the previous login is kept" : "the stored login may be incomplete"));
            server->send(500, "text/plain", unchanged ? "Saving the login failed - the login was not changed"
                                                      : "Saving the login failed - serial RESET_WEB_PW clears the login");
            return;
        }
        _logger.info(newUser.isEmpty() ? "Web login disabled" : "Web login set");
        // The browser goes to the main page, which asks for the new login once
        server->sendHeader("Location", "/");
        server->send(303);
    });

    server->on("/setWiFi", HTTP_POST, [this]() {
        bool hotspotMode = server->hasArg("hotspot");

        // WiFi channel lock for CE testing (0 = auto, 1-13 = locked)
        bool channelChanged = false;
        if (server->hasArg("wifi_chan_lock")) {
            int channel = server->arg("wifi_chan_lock").toInt();
            if (channel >= 0 && channel <= 13 && channel != preferences.getInt("wifi_chan_lock", 0)) {
                preferences.putInt("wifi_chan_lock", channel);
                channelChanged = true;
            }
        }

        if (hotspotMode) {
            wifi_ssid[0] = '\0';
            wifi_password[0] = '\0';
        } else if (server->hasArg("ssid") && server->hasArg("password")) {
            safeCopy(wifi_ssid, server->arg("ssid").c_str(), sizeof(wifi_ssid));
            safeCopy(wifi_password, server->arg("password").c_str(), sizeof(wifi_password));
        }

        if ((wifi_ssid[0] != '\0' && wifi_password[0] != '\0') || hotspotMode) {
            preferences.putString("wifi_ssid", wifi_ssid);
            preferences.putString("wifi_password", wifi_password);
            String htmlResponse = createRestartResponse("WiFi Credentials Updated!", "WiFi Credentials Updated! Restarting...");
            server->send(200, "text/html", htmlResponse);
            restartAfterResponse();
        } else if (channelChanged) {
            String htmlResponse = createRestartResponse("WiFi Channel Updated!", "WiFi Channel Updated! Restarting...");
            server->send(200, "text/html", htmlResponse);
            restartAfterResponse();
        } else {
            server->send(204);
        }
    });

    server->on("/setHostname", HTTP_POST, [this]() {
        if (server->hasArg("hostname")) {
            String hostname = server->arg("hostname");
            hostname.trim();
            if (hostname.length() > 0 && hostname.length() <= 32) {
                preferences.putString("hostname", hostname);
                String newUrl = "http://" + hostname + ".local:" + String(getNetPorts(preferences).http);
                String htmlResponse = "<!DOCTYPE html>\n"
                    "<html>\n<head>\n<title>Hostname Updated!</title>\n"
                    "<script>\n"
                    "  function enableButton() {\n"
                    "    var countdown = 10;\n"
                    "    var button = document.getElementById('backButton');\n"
                    "    var timer = setInterval(function() {\n"
                    "      button.innerHTML = 'Go Back (' + countdown + ')';\n"
                    "      countdown--;\n"
                    "      if (countdown < 0) {\n"
                    "        clearInterval(timer);\n"
                    "        button.innerHTML = 'Go Back';\n"
                    "        button.disabled = false;\n"
                    "      }\n"
                    "    }, 1000);\n"
                    "  }\n"
                    "</script>\n</head>\n"
                    "<body onload=\"enableButton()\">\n"
                    "<h1>Hostname Updated! Restarting...</h1>\n"
                    "<button id='backButton' onclick=\"window.location.href='" + newUrl + "'\" disabled>Go Back (10)</button>\n"
                    "</body>\n</html>\n";
                server->send(200, "text/html", htmlResponse);
                restartAfterResponse();
            } else {
                server->send(400, "text/plain", "Hostname must be 1-32 characters");
            }
        } else {
            server->send(400, "text/plain", "Missing hostname parameter");
        }
    });

    // Each port sent (present and not empty) must be a whole number 1..65535, and
    // the resulting pair (a port not sent keeps its effective value) must differ;
    // otherwise 400 and nothing is saved. An unchanged pair with valid stored
    // values is a 204 without a restart. Both ports are written, so invalid
    // stored values (see net_ports.h) end up replaced by valid ones.
    server->on("/setPorts", HTTP_POST, [this]() {
        NetPorts current = getNetPorts(preferences);
        const char* args[2] = { "http_port", "rotctl_port" };
        int ports[2] = { current.http, current.rotctl };
        for (int i = 0; i < 2; i++) {
            if (!server->hasArg(args[i])) continue;
            String value = server->arg(args[i]);
            value.trim();
            if (value.length() == 0) continue;
            if (!parseNetPort(value, ports[i])) {
                server->send(400, "text/plain", "Port must be a whole number from 1 to 65535");
                return;
            }
        }
        if (ports[0] == ports[1]) {
            server->send(400, "text/plain", "HTTP port and rotctl port must be different");
            return;
        }
        if (ports[0] == current.http && ports[1] == current.rotctl && !current.corrected) {
            server->send(204);
            return;
        }

        bool httpOk = preferences.putInt("http_port", ports[0]) != 0;
        bool rotctlOk = preferences.putInt("rotctl_port", ports[1]) != 0;
        if (httpOk && rotctlOk) {
            _logger.info("Ports set: HTTP " + String(ports[0]) + ", rotctl " + String(ports[1]) + " - restarting");
        } else {
            _logger.error("Saving the ports failed (HTTP " + String(ports[0]) + ", rotctl " + String(ports[1]) + ")");
        }
        // The Go Back button points at the port read back (what the next boot uses)
        String htmlResponse = createRestartResponse("Port Parameters Updated!", "Ports Updated! Restarting...");
        server->send(200, "text/html", htmlResponse);
        restartAfterResponse();
    });

    // Max speed limits in percent (0..100), set through setMaxSpeedPercent(). Every
    // argument that is present and not empty is checked first: one bad value
    // refuses the request (400) and applies none.
    auto setMaxSpeeds = [this](bool dualMotor, const char* azArg, const char* elArg) {
        const char* args[2] = { azArg, elArg };
        bool present[2] = { false, false };
        float percent[2] = { 0.0f, 0.0f };
        for (int i = 0; i < 2; i++) {
            if (!server->hasArg(args[i])) continue;
            String value = server->arg(args[i]);
            if (value.length() == 0) continue;
            if (!parseFloat(value, percent[i]) || percent[i] < 0.0f || percent[i] > 100.0f) {
                server->send(400, "text/plain", "Max speed must be a number from 0 to 100 (percent)");
                return;
            }
            present[i] = true;
        }
        for (int i = 0; i < 2; i++) {
            if (present[i]) msc.setMaxSpeedPercent(dualMotor, i == 0, percent[i]);
        }
        server->send(204);
    };

    server->on("/setDualMotorMaxSpeed", HTTP_POST, [setMaxSpeeds]() {
        setMaxSpeeds(true, "maxDualMotorAzSpeed", "maxDualMotorElSpeed");
    });

    server->on("/setSingleMotorMaxSpeed", HTTP_POST, [setMaxSpeeds]() {
        setMaxSpeeds(false, "maxSingleMotorAzSpeed", "maxSingleMotorElSpeed");
    });

    server->on("/setStellarium", HTTP_POST, [this]() {
        if (server->hasArg("stellariumServerIP")) {
            String serverIP = server->arg("stellariumServerIP");
            if (serverIP.length() > 0) {
                preferences.putString("stelServIP", serverIP);
            }
        }

        if (server->hasArg("stellariumServerPort")) {
            String serverPort = server->arg("stellariumServerPort");
            if (serverPort.length() > 0) {
                preferences.putString("stelServPort", serverPort);
            }
        }
        server->send(204);
    });

    server->on("/setAdvancedParams", HTTP_POST, [this]() {
        bool updated = false;
        
        // Helper lambda for parameter validation and setting
        auto setIntParam = [&](const String& argName, auto setter, int minVal, int maxVal) {
            if (server->hasArg(argName)) {
                String argValue = server->arg(argName);
                argValue.trim();
                if (argValue.length() > 0) {
                    int value = argValue.toInt();
                    if (value >= minVal && value <= maxVal) {
                        setter(value);
                        updated = true;
                    }
                }
            }
        };

        auto setFloatParam = [&](const String& argName, auto setter, float minVal, float maxVal) {
            if (server->hasArg(argName)) {
                String argValue = server->arg(argName);
                argValue.trim();
                if (argValue.length() > 0) {
                    float value = argValue.toFloat();
                    if (value >= minVal && value <= maxVal) {
                        setter(value);
                        updated = true;
                    }
                }
            }
        };

        setIntParam("P_el", [this](int v) { msc.setPEl(v); }, 0, 1000);
        setIntParam("P_az", [this](int v) { msc.setPAz(v); }, 0, 1000);
        setIntParam("MIN_EL_SPEED", [this](int v) { msc.setMinElSpeed(v); }, 0, 255);
        setIntParam("MIN_AZ_SPEED", [this](int v) { msc.setMinAzSpeed(v); }, 0, 255);
        setIntParam("MAX_FAULT_POWER_AZ", [this](int v) { msc.setMaxPowerFaultAz(v); }, 1, 25);
        setIntParam("MAX_FAULT_POWER_EL", [this](int v) { msc.setMaxPowerFaultEl(v); }, 1, 25);
        setIntParam("MAX_FAULT_POWER_TOTAL", [this](int v) { msc.setMaxPowerFaultTotal(v); }, 1, 25);
        setIntParam("MIN_VOLTAGE_THRESHOLD", [this](int v) { msc.setMinVoltageThreshold(v); }, 1, 20);
        
        setFloatParam("MIN_AZ_TOLERANCE", [this](float v) { msc.setMinAzTolerance(v); }, 0.01f, 10.0f);
        setFloatParam("MIN_EL_TOLERANCE", [this](float v) { msc.setMinElTolerance(v); }, 0.01f, 10.0f);
        setFloatParam("I_el", [this](float v) { msc.setIEl(v); }, 0.0f, 1000.0f);
        setFloatParam("I_az", [this](float v) { msc.setIAz(v); }, 0.0f, 1000.0f);
        setFloatParam("D_el", [this](float v) { msc.setDEl(v); }, 0.0f, 1000.0f);
        setFloatParam("D_az", [this](float v) { msc.setDAz(v); }, 0.0f, 1000.0f);
        setIntParam("autoHomeMins", [this](int v) { msc.setAutoHomeTimeout(v); }, 1, 60);

        setFloatParam("smKalQ", [this](float v) { msc.setKalmanQ(v); }, 0.01f, 100.0f);
        setFloatParam("smKalR", [this](float v) { msc.setKalmanR(v); }, 0.01f, 100.0f);
        setIntParam("smMinAzSpd", [this](int v) { msc.setMinSmoothAzSpeed(v); }, 0, 255);
        setIntParam("smMinElSpd", [this](int v) { msc.setMinSmoothElSpeed(v); }, 0, 255);

        if (updated) {
            _logger.info("Advanced parameters updated via web interface");
        }
        
        server->send(204);
    });

    // Weather configuration routes

    server->on("/setWeatherApiKey", HTTP_POST, [this]() {
        if (server->hasArg("weatherApiKey")) {
            String apiKey = server->arg("weatherApiKey");
            apiKey.trim();
            
            if (apiKey.length() == 0) {
                // Allow clearing the API key
                weatherPoller.setApiKey("");
                _logger.info("Weather API key cleared via web interface");
                server->send(200, "text/plain", "API key cleared");
            } else if (weatherPoller.setApiKey(apiKey)) {
                _logger.info("Weather API key updated via web interface");
                server->send(204);
            } else {
                server->send(400, "text/plain", "Invalid API key format");
            }
        } else {
            server->send(400, "text/plain", "Missing API key parameter");
        }
    });


    server->on("/setWeatherLocation", HTTP_POST, [this]() {
        bool updated = false;
        
        if (server->hasArg("latitude") && server->hasArg("longitude")) {
            String latStr = server->arg("latitude");
            String lonStr = server->arg("longitude");
            
            latStr.trim();
            lonStr.trim();
            
            if (latStr.length() > 0 && lonStr.length() > 0) {
                float lat = latStr.toFloat();
                float lon = lonStr.toFloat();
                
                _logger.debug("Received weather location: " + String(lat, 6) + ", " + String(lon, 6));
                
                if (weatherPoller.setLocation(lat, lon)) {
                    updated = true;
                    _logger.info("Weather location updated via web interface: " + 
                                String(lat, 6) + ", " + String(lon, 6));
                } else {
                    _logger.error("Invalid coordinates received: " + String(lat, 6) + ", " + String(lon, 6));
                    server->send(400, "text/plain", "Invalid coordinates");
                    return;
                }
            }
        } else {
            _logger.error("Missing latitude or longitude parameters");
        }
        
        if (updated) {
            server->send(204);
        } else {
            server->send(400, "text/plain", "Missing or invalid coordinates");
        }
    });

    server->on("/weatherOn", HTTP_GET, [this]() {
        weatherPoller.setPollingEnabled(true);
        server->send(200, "text/plain", "Weather polling ON");
    });

    server->on("/weatherOff", HTTP_GET, [this]() {
        weatherPoller.setPollingEnabled(false);
        server->send(200, "text/plain", "Weather polling OFF");
    });

    server->on("/forceWeatherUpdate", HTTP_GET, [this]() {
        if (weatherPoller.isLocationConfigured()) {
            weatherPoller.forceUpdate();
            server->send(200, "text/plain", "Weather update forced");
        } else {
            server->send(400, "text/plain", "Location not configured");
        }
    });


    // Wind safety configuration routes
    server->on("/windSafetyOn", HTTP_GET, [this]() {
        weatherPoller.setWindSafetyEnabled(true);
        server->send(200, "text/plain", "Wind safety ON");
    });

    server->on("/windSafetyOff", HTTP_GET, [this]() {
        weatherPoller.setWindSafetyEnabled(false);
        server->send(200, "text/plain", "Wind safety OFF");
    });

    server->on("/windBasedHomeOn", HTTP_GET, [this]() {
        weatherPoller.setWindBasedHomeEnabled(true);
        server->send(200, "text/plain", "Wind-based home positioning ON");
    });

    server->on("/windBasedHomeOff", HTTP_GET, [this]() {
        weatherPoller.setWindBasedHomeEnabled(false);
        server->send(200, "text/plain", "Wind-based home positioning OFF");
    });

    server->on("/showSunMoonOn", HTTP_GET, [this]() {
        weatherPoller.setShowSunMoon(true);
        server->send(200, "text/plain", "Sun/Moon compass display ON");
    });

    server->on("/showSunMoonOff", HTTP_GET, [this]() {
        weatherPoller.setShowSunMoon(false);
        server->send(200, "text/plain", "Sun/Moon compass display OFF");
    });

    server->on("/unitsImperial", HTTP_GET, [this]() {
        weatherPoller.setUseImperial(true);
        server->send(200, "text/plain", "Weather units set to Imperial");
    });

    server->on("/unitsMetric", HTTP_GET, [this]() {
        weatherPoller.setUseImperial(false);
        server->send(200, "text/plain", "Weather units set to Metric");
    });

    server->on("/setWindThresholds", HTTP_POST, [this]() {
        bool updated = false;
        
        if (server->hasArg("windSpeedThreshold")) {
            String speedStr = server->arg("windSpeedThreshold");
            speedStr.trim();
            if (speedStr.length() > 0) {
                float speed = speedStr.toFloat();
                if (speed >= 10.0 && speed <= 200.0) {
                    weatherPoller.setWindSpeedThreshold(speed);
                    updated = true;
                    _logger.info("Wind speed threshold set to: " + String(speed, 1) + " km/h");
                }
            }
        }
        
        if (server->hasArg("windGustThreshold")) {
            String gustStr = server->arg("windGustThreshold");
            gustStr.trim();
            if (gustStr.length() > 0) {
                float gust = gustStr.toFloat();
                if (gust >= 10.0 && gust <= 200.0) {
                    weatherPoller.setWindGustThreshold(gust);
                    updated = true;
                    _logger.info("Wind gust threshold set to: " + String(gust, 1) + " km/h");
                }
            }
        }
        
        if (updated) {
            server->send(204);
        } else {
            server->send(400, "text/plain", "Invalid threshold values");
        }
    });

    // Wind stow direction offset: whole degrees 0..359 from the wind direction
    server->on("/setWindStowOffset", HTTP_POST, [this]() {
        String text = server->arg("windStowOffset");
        text.trim();
        uint32_t degrees = 0;
        if (!parseUint32Digits(text, degrees) || degrees > 359) {
            server->send(400, "text/plain", "Wind stow direction must be a whole number of degrees from 0 to 359");
            return;
        }
        weatherPoller.setWindStowOffset((int)degrees);
        server->send(204);
    });

    server->on("/setAngleOffsets", HTTP_POST, [this]() {
        bool updated = false;
        
        if (server->hasArg("azOffset")) {
            String azOffsetStr = server->arg("azOffset");
            azOffsetStr.trim();
            if (azOffsetStr.length() > 0) {
                float azOffset = azOffsetStr.toFloat();
                if (azOffset >= -180.0 && azOffset <= 180.0) {
                    msc.setAzOffset(azOffset);
                    updated = true;
                    _logger.info("AZ angle offset set to: " + String(azOffset, 3) + "° via web interface");
                } else {
                    _logger.warn("AZ offset out of range: " + String(azOffset, 3) + "°");
                }
            }
        }
        
        if (server->hasArg("elOffset")) {
            String elOffsetStr = server->arg("elOffset");
            elOffsetStr.trim();
            if (elOffsetStr.length() > 0) {
                float elOffset = elOffsetStr.toFloat();
                if (elOffset >= -5.0 && elOffset <= 5.0) {
                    msc.setElOffset(elOffset);
                    updated = true;
                    _logger.info("EL angle offset set to: " + String(elOffset, 3) + "° via web interface");
                } else {
                    _logger.warn("EL offset out of range: " + String(elOffset, 3) + "°");
                }
            }
        }
        
        if (updated) {
            server->send(204); // Success, no content
        } else {
            server->send(400, "text/plain", "Invalid offset values or out of range");
        }
    });



}

void WebServerManager::setupAPIRoutes() {
    server->on("/stellariumOn", HTTP_GET, [this]() {
        stellariumPoller.setStellariumOn(true);
        preferences.putBool("stellariumOn", true);
        server->send(200, "text/plain", "Stellarium ON");
    });

    server->on("/stellariumOff", HTTP_GET, [this]() {
        stellariumPoller.setStellariumOn(false);
        preferences.putBool("stellariumOn", false);
        server->send(200, "text/plain", "Stellarium OFF");
    });

    // rotctl over WiFi: saved by setEnabled(); the ReadWiFi task opens or closes the
    // port on its next pass, no restart
    server->on("/rotctlOn", HTTP_GET, [this]() {
        rotctlWifi.setEnabled(true);
        server->send(200, "text/plain", "Rotctl over WiFi ON");
    });

    server->on("/rotctlOff", HTTP_GET, [this]() {
        rotctlWifi.setEnabled(false);
        server->send(200, "text/plain", "Rotctl over WiFi OFF");
    });

    // Real-time status endpoint - polled frequently, no NVS reads
    server->on("/status", HTTP_GET, [this]() {
        static DynamicJsonDocument doc(4096);
        doc.clear();

        // Motor and control data — use native numeric types to avoid String heap allocations
        float displayEl = msc.getCorrectedAngleEl();
        if (displayEl > 180.0f) displayEl -= 360.0f;
        float setpointEl = msc.getSetPointEl();
        // In flip mode the user-facing axis is [0, 180] = 90° - internal. The frontend
        // also receives the raw internal values so the polar plot can stay correct.
        bool flipMode = msc.isFlipModeEnabled();
        doc["correctedAngle_el"] = r2(flipMode ? MotorSensorController::internalToFlip(displayEl) : displayEl);
        doc["correctedAngle_el_internal"] = r2(displayEl);
        doc["correctedAngle_az"] = r2(msc.getCorrectedAngleAz());
        doc["setpoint_az"] = r2(msc.getSetPointAz());
        doc["setpoint_el"] = r2(flipMode ? MotorSensorController::internalToFlip(setpointEl) : setpointEl);
        doc["setpoint_el_internal"] = r2(setpointEl);
        doc["setPointState_az"] = (int)msc.setPointState_az.load();
        doc["setPointState_el"] = (int)msc.setPointState_el.load();
        doc["error_az"] = r2((float)msc.getErrorAz());
        // Flip mode reverses the EL axis (flip = 90 - internal), so error sign
        // flips too — keep the displayed error consistent with the displayed
        // setpoint and corrected angle.
        doc["error_el"] = r2((float)msc.getErrorEl() * (flipMode ? -1.0f : 1.0f));
        doc["el_startAngle"] = r2(msc.getElStartAngle());
        doc["needs_unwind"] = msc.needs_unwind.load();
        doc["azWrapSaved"] = MotorSensorController::azWrapText(msc.getAzWrapSavedPacked());

        // Status flags
        doc["i2cErrorFlag_az"] = (int)msc.i2cErrorFlag_az.load();
        doc["i2cErrorFlag_el"] = (int)msc.i2cErrorFlag_el.load();
        doc["lowVoltageHold"] = (int)msc.lowVoltageHold.load();
        doc["lowVoltageHoldCount"] = msc.lowVoltageHoldCount.load();
        doc["hardStop"] = msc.isHardStop();
        // STOP lane (second port) for the page's STOP / HARD STOP: port and per-boot token
        doc["stopPort"] = _stopPort;
        doc["stopToken"] = (const char*)_stopToken;
        // ... and the address this browser reached (station or hotspot), which the page
        // uses for the lane when it was opened by a .local name: a browser can take
        // seconds to resolve that name again for a connection to a new port. IPv4 only:
        // the core listens on a dual-stack IPv6 socket, and localIP() reports an IPv4
        // connection (an IPv4-mapped address there) as IPv4 (NetworkClient::localIP()).
        IPAddress hereIp = server->client().localIP();
        if (hereIp.type() == IPv4 && (uint32_t)hereIp != 0) {
            doc["stopHost"] = hereIp.toString();
        }
        doc["i2cErrorCount_az"] = msc.i2cErrorCount_az.load();
        doc["i2cErrorCount_el"] = msc.i2cErrorCount_el.load();
        doc["i2cBusRecoveries"] = msc.i2cBusRecoveries.load();
        doc["azAddressRepairs"] = msc.azAddressRepairs.load();
        doc["ina219ErrorCount"] = ina219Manager.getReadErrorCount();
        doc["azSensorReady"] = (int)msc.azSensorReady.load();
        doc["elSensorReady"] = (int)msc.elSensorReady.load();
        doc["ina219Available"] = (int)ina219Manager.isSensorAvailable();
        doc["fsMounted"] = (int)StorageStatus::fsMounted();   // LittleFS (web page files)
        doc["nvsOk"] = (int)StorageStatus::nvsOk();           // settings store opened at boot
        // Heap statistics (bytes)
        doc["freeHeap"] = ESP.getFreeHeap();
        doc["minFreeHeap"] = ESP.getMinFreeHeap();     // low-water mark since boot
        doc["maxAllocHeap"] = ESP.getMaxAllocHeap();   // largest free block (fragmentation)
        doc["heapSize"] = ESP.getHeapSize();
        doc["faultTripped"] = (int)msc.global_fault.load();
        doc["badAngleFlag"] = (int)msc.badAngleFlag.load();
        doc["magnetFault"] = (int)msc.magnetFault.load();
        doc["isAzMotorLatched"] = (int)msc._isAzMotorLatched.load();
        doc["isElMotorLatched"] = (int)msc._isElMotorLatched.load();
        doc["motorSpeedPctAz"] = msc.getMotorSpeedPctAz();
        doc["motorSpeedPctEl"] = msc.getMotorSpeedPctEl();
        // Power data
        doc["inputVoltage"] = r2(ina219Manager.getLoadVoltage());
        doc["currentDraw"] = r2(ina219Manager.getCurrent() / 1000);
        doc["rotatorPowerDraw"] = r2(ina219Manager.getPower());

        // Log lines, read by position without removing anything (Logger::getLogSince()),
        // so a reply that is lost (e.g. a poll the browser gave up on, served later) or
        // a second tab does not lose lines: the page sends the position it has (lp)
        // with the boot id it came with (lb); a position from another boot, or none
        // that parses, reads from the oldest line held. The reply gives the next
        // position and the boot id, and logMissed (bytes) when lines were overwritten
        // before this reader got them. Without lp (an older cached page, curl): the
        // shared cursor of getNewLogMessages(). The buffer is bounded (4 KB), no
        // truncation needed.
        {
            uint32_t logBoot = _logger.getLogBootId();
            uint32_t logPos = 0, logMissed = 0;
            String logMsgs;
            if (server->hasArg("lp")) {
                uint32_t lp = 0, lb = 0;
                if (!parseUint32Digits(server->arg("lp"), lp)) lp = 0;
                if (!parseUint32Digits(server->arg("lb"), lb) || lb != logBoot) lp = 0;
                logMsgs = _logger.getLogSince(lp, logPos, logMissed);
            } else {
                logMsgs = _logger.getNewLogMessages(&logPos);
            }
            doc["newLogMessages"] = logMsgs;
            doc["logPos"] = logPos;
            doc["logBoot"] = logBoot;
            if (logMissed > 0) doc["logMissed"] = logMissed;
        }
        doc["currentDebugLevel"] = _logger.getDebugLevel();

        if (msc.isSmoothTrackingEnabled()) {
            float kalmanEl = msc.getKalmanElPos();
            doc["kalmanAzPos"] = r2(msc.getKalmanAzPos());
            // -1.0f is the literal sentinel for "Kalman not initialized" — pass through
            // untranslated so the frontend's existing sentinel handling still works.
            doc["kalmanElPos"] = r2((flipMode && kalmanEl != -1.0f) ? MotorSensorController::internalToFlip(kalmanEl) : kalmanEl);
            doc["kalmanElPos_internal"] = r2(kalmanEl);
            doc["kalmanAzVel"] = r2(msc.getKalmanAzVel());
            doc["kalmanElVel"] = r2(msc.getKalmanElVel());
        }

        static String json;
        json = "";                             // keep buffer, reset length
        json.reserve(measureJson(doc) + 1);    // no-op once buffer is large enough
        serializeJson(doc, json);
        server->send(200, "application/json", json);
    });

    // Slow-changing status endpoint - polled at 2s interval
    server->on("/info", HTTP_GET, [this]() {
        static DynamicJsonDocument doc(6144);
        doc.clear();

        // Network data
        int rssi = wifiManager.getRSSI();
        doc["rssi"] = rssi;
        doc["level"] = wifiManager.getSignalStrengthLevel(rssi);
        doc["ip_addr"] = wifiManager.ip_addr;
        doc["mac_addr"] = wifiManager.getMacAddress();
        doc["rotctl_client_ip"] = rotctlWifi.getRotctlClientIP();
        doc["bssid"] = wifiManager.getCurrentBSSID();
        doc["wifi_channel"] = wifiManager.getCurrentWiFiChannel();
        doc["wifi_mode"] = wifiManager.getWiFiModeString();
        doc["ap_fallback"] = wifiManager.isApFallbackActive();
        doc["ap_ssid"] = wifiManager.isApActive() ? wifiManager.getApSsid() : "";

        // Slow-changing status flags
        doc["extendedElEnabled"] = msc.isExtendedElEnabled() ? "ON" : "OFF";
        doc["flipModeEnabled"] = msc.isFlipModeEnabled() ? "ON" : "OFF";
        doc["stellariumConnActive"] = stellariumPoller.getStellariumConnActive() ? "Connected" : "Disconnected";
        doc["serialOutputDisabled"] = _logger.getSerialOutputDisabled();
        doc["calMode"] = msc.calMode ? "ON" : "OFF";
        doc["serialActive"] = (int)serialManager.serialActive.load();
        doc["singleMotorModeText"] = msc.singleMotorMode ? "ON" : "OFF";
        doc["directionLockEnabled"] = msc.isDirectionLockEnabled() ? "ON" : "OFF";
        doc["safeMode"] = msc.isSafeMode() ? "ON" : "OFF";
        doc["smoothTrackingActive"] = msc.isSmoothTrackingEnabled() ? "ON" : "OFF";

        // Weather data (in-memory via mutex)
        WeatherData weatherData = weatherPoller.getWeatherData();
        if (weatherData.dataValid) {
            doc["weatherDataValid"] = "YES";
            doc["currentWindSpeed"] = r1(weatherData.currentWindSpeed);
            doc["currentWindDirection"] = r1(weatherData.currentWindDirection);
            doc["currentWindGust"] = r1(weatherData.currentWindGust);
            doc["currentWeatherTime"] = weatherData.currentTime;
            doc["currentTempC"] = r1(weatherData.currentTempC);
            doc["currentPrecipMm"] = r1(weatherData.currentPrecipMm);
            doc["currentHumidity"] = weatherData.currentHumidity;
            doc["currentConditionText"] = weatherData.currentConditionText;
            doc["currentIsThunderstorm"] = weatherData.currentIsThunderstorm ? "YES" : "NO";

            JsonArray forecastWindSpeed = doc.createNestedArray("forecastWindSpeed");
            JsonArray forecastWindDirection = doc.createNestedArray("forecastWindDirection");
            JsonArray forecastWindGust = doc.createNestedArray("forecastWindGust");
            JsonArray forecastTimes = doc.createNestedArray("forecastTimes");
            JsonArray forecastTempC = doc.createNestedArray("forecastTempC");
            JsonArray forecastPrecipMm = doc.createNestedArray("forecastPrecipMm");
            JsonArray forecastSnowCm = doc.createNestedArray("forecastSnowCm");
            JsonArray forecastHumidity = doc.createNestedArray("forecastHumidity");
            JsonArray forecastConditionText = doc.createNestedArray("forecastConditionText");
            JsonArray forecastIsThunderstorm = doc.createNestedArray("forecastIsThunderstorm");
            for (int i = 0; i < 3; i++) {
                forecastWindSpeed.add(r1(weatherData.forecastWindSpeed[i]));
                forecastWindDirection.add(r1(weatherData.forecastWindDirection[i]));
                forecastWindGust.add(r1(weatherData.forecastWindGust[i]));
                forecastTimes.add(weatherData.forecastTimes[i]);
                forecastTempC.add(r1(weatherData.forecastTempC[i]));
                forecastPrecipMm.add(r1(weatherData.forecastPrecipMm[i]));
                forecastSnowCm.add(r1(weatherData.forecastSnowCm[i]));
                forecastHumidity.add(weatherData.forecastHumidity[i]);
                forecastConditionText.add(weatherData.forecastConditionText[i]);
                forecastIsThunderstorm.add(weatherData.forecastIsThunderstorm[i] ? "YES" : "NO");
            }

            doc["weatherLastUpdate"] = weatherData.lastUpdateTime;
            doc["weatherError"] = "";
        } else {
            doc["weatherDataValid"] = "NO";
            doc["currentWindSpeed"] = "N/A";
            doc["currentWindDirection"] = "N/A";
            doc["currentWindGust"] = "N/A";
            doc["currentWeatherTime"] = "N/A";
            doc["weatherLastUpdate"] = "Never";
            doc["weatherError"] = weatherData.errorMessage;  // char array: ArduinoJson copies it
        }

        // Wind safety data (in-memory via mutex)
        auto windSafetyData = weatherPoller.getWindSafetyData();
        WindStowState windStowState = msc.getWindStowState();
        doc["windStowActive"] = windStowState.active ? "YES" : "NO";
        doc["windStowReason"] = windStowState.reason;
        doc["windStowStatus"] = msc.getWindStowStatus();
        doc["windDataAgeS"] = weatherPoller.getWindDataAgeS();        // -1 = never fetched
        doc["windDataState"] = weatherPoller.getWindDataStateString();
        doc["stowDirection"] = r1(windSafetyData.currentStowDirection);
        doc["windTrackingActive"] = msc.isWindTrackingActive() ? "YES" : "NO";
        doc["emergencyStowActive"] = windSafetyData.emergencyStowActive ? "YES" : "NO";

        static String json;
        json = "";                             // keep buffer, reset length
        json.reserve(measureJson(doc) + 1);    // no-op once buffer is large enough
        serializeJson(doc, json);
        server->send(200, "application/json", json);
    });

    // Configuration endpoint - fetched once on page load and after settings changes
    server->on("/config", HTTP_GET, [this]() {
        static DynamicJsonDocument doc(6144);
        doc.clear();

        // Network configuration (NVS reads)
        NetPorts ports = getNetPorts(preferences);   // effective values (what the servers use)
        doc["http_port"] = ports.http;
        doc["rotctl_port"] = ports.rotctl;
        doc["rotctlEnabled"] = rotctlWifi.isEnabled() ? "ON" : "OFF";
        doc["hostname"] = preferences.getString("hostname", "discoverydrive");
        // getString returns "" (not the default) when hotspot mode saved an empty SSID
        String savedSsid = preferences.getString("wifi_ssid", "");
        doc["wifissid"] = savedSsid.length() != 0 ? savedSsid : String(wifiManager.getApSsid());
        doc["wifiChanLock"] = preferences.getInt("wifi_chan_lock", 0);

        // Authentication (NVS reads)
        doc["loginUser"] = preferences.getString("loginUser", "");
        bool hasAuth = (preferences.getString("loginUser", "").length() != 0 &&
                        preferences.getString("loginPassword", "").length() != 0);
        doc["passwordStatus"] = hasAuth ? "True" : "False";

        // Motor speed configuration
        // The percents as set (a number: 75 stays 75)
        doc["maxDualMotorAzSpeed"] = r1(msc.getMaxSpeedPercent(true, true));
        doc["maxDualMotorElSpeed"] = r1(msc.getMaxSpeedPercent(true, false));
        doc["maxSingleMotorAzSpeed"] = r1(msc.getMaxSpeedPercent(false, true));
        doc["maxSingleMotorElSpeed"] = r1(msc.getMaxSpeedPercent(false, false));

        // Stellarium configuration (NVS reads)
        doc["stellariumPollingOn"] = preferences.getBool("stellariumOn", false) ? "ON" : "OFF";
        doc["stellariumServerIPText"] = preferences.getString("stelServIP", "NO IP SET");
        doc["stellariumServerPortText"] = preferences.getString("stelServPort", "8090");

        // Motor tuning parameters (in-memory)
        doc["toleranceAz"] = r2(msc.getMinAzTolerance());
        doc["toleranceEl"] = r2(msc.getMinElTolerance());
        doc["P_el"] = msc.getPEl();
        doc["P_az"] = msc.getPAz();
        doc["MIN_EL_SPEED"] = msc.getMinElSpeed();
        doc["MIN_AZ_SPEED"] = msc.getMinAzSpeed();
        doc["MIN_AZ_TOLERANCE"] = r2(msc.getMinAzTolerance());
        doc["MIN_EL_TOLERANCE"] = r2(msc.getMinElTolerance());
        doc["MAX_FAULT_POWER_AZ"] = msc.getMaxPowerFaultAz();
        doc["MAX_FAULT_POWER_EL"] = msc.getMaxPowerFaultEl();
        doc["MAX_FAULT_POWER_TOTAL"] = msc.getMaxPowerFaultTotal();
        doc["MIN_VOLTAGE_THRESHOLD"] = msc.getMinVoltageThreshold();
        doc["I_el"] = r2(msc.getIEl());
        doc["I_az"] = r2(msc.getIAz());
        doc["D_el"] = r2(msc.getDEl());
        doc["D_az"] = r2(msc.getDAz());
        doc["azOffset"] = r3(msc.getAzOffset());
        doc["elOffset"] = r3(msc.getElOffset());
        doc["singleMotorModeText"] = msc.singleMotorMode ? "ON" : "OFF";
        doc["directionLockEnabled"] = msc.isDirectionLockEnabled() ? "ON" : "OFF";
        doc["safeMode"] = msc.isSafeMode() ? "ON" : "OFF";
        doc["smoothTrackingActive"] = msc.isSmoothTrackingEnabled() ? "ON" : "OFF";
        doc["autoHomeEnabled"] = msc.isAutoHomeEnabled() ? "ON" : "OFF";
        doc["autoHomeMins"] = msc.getAutoHomeTimeout();
        doc["smoothTrackingEnabled"] = msc.isSmoothTrackingEnabled() ? "ON" : "OFF";
        doc["smKalQ"] = r2(msc.getKalmanQ());
        doc["smKalR"] = r2(msc.getKalmanR());
        doc["smMinAzSpd"] = msc.getMinSmoothAzSpeed();
        doc["smMinElSpd"] = msc.getMinSmoothElSpeed();

        // Weather configuration
        doc["weatherEnabled"] = weatherPoller.isPollingEnabled() ? "ON" : "OFF";
        doc["weatherApiKeyConfigured"] = weatherPoller.isApiKeyConfigured() ? "YES" : "NO";
        doc["weatherLocationConfigured"] = weatherPoller.isLocationConfigured() ? "YES" : "NO";
        doc["weatherLatitude"] = weatherPoller.getLatitude();
        doc["weatherLongitude"] = weatherPoller.getLongitude();

        // Sun/Moon display
        doc["showSunMoon"] = weatherPoller.isShowSunMoon() ? "ON" : "OFF";

        // Weather units
        doc["weatherUnits"] = weatherPoller.isUseImperial() ? "Imperial" : "Metric";

        // Wind safety configuration
        doc["windSafetyEnabled"] = weatherPoller.isWindSafetyEnabled() ? "ON" : "OFF";
        doc["windBasedHomeEnabled"] = weatherPoller.isWindBasedHomeEnabled() ? "ON" : "OFF";
        doc["windStowOffset"] = weatherPoller.getWindStowOffset();
        doc["windSpeedThreshold"] = r1(weatherPoller.getWindSpeedThreshold());
        doc["windGustThreshold"] = r1(weatherPoller.getWindGustThreshold());

        static String json;
        json = "";                             // keep buffer, reset length
        json.reserve(measureJson(doc) + 1);    // no-op once buffer is large enough
        serializeJson(doc, json);
        server->send(200, "application/json", json);
    });
}

void WebServerManager::setupDebugRoutes() {
    // Catch-all handler for debugging
    server->onNotFound([this]() {
        String method = (server->method() == HTTP_GET) ? "GET" : 
                       (server->method() == HTTP_POST) ? "POST" : "OTHER";
        
        _logger.debug("404 - " + method + " " + server->uri());
        
        if (server->method() == HTTP_POST) {
            String contentType = server->header("Content-Type");
            _logger.debug("Content-Type: " + contentType);
        }
        
        server->send(404, "text/plain", "Not Found: " + method + " " + server->uri());
    });
}

// [Rest of the file remains the same - all the OTA upload methods, utility methods, etc.]
// =============================================================================
// UPLOAD ROUTE SETUP METHODS
// =============================================================================

void WebServerManager::setupFileUploadRoute() {
    server->on("/fileupdate", HTTP_POST, 
        [this]() {
            // 200 only when handleFileUpload() wrote the file and checked its size;
            // otherwise 400 with the reason (shown by the update page)
            if (_fileUploadSuccess) {
                String html = "<!DOCTYPE html><html><head><title>Upload Complete</title>";
                html += "<style>body{font-family:Arial;margin:40px;text-align:center;}";
                html += ".success{background:#d4edda;color:#155724;padding:20px;border-radius:5px;margin:20px 0;}";
                html += ".error{background:#f8d7da;color:#721c24;padding:20px;border-radius:5px;margin:20px 0;}";
                html += "button{background:#4CAF50;color:white;padding:10px 20px;border:none;border-radius:5px;cursor:pointer;margin:10px;}";
                html += "button:hover{background:#45a049;}</style></head><body>";
                html += "<h1>Upload Complete</h1>";
                html += "<div class='success'>File uploaded successfully!</div>";
                html += "<button onclick=\"window.location.href='/ota'\">Upload Another</button>";
                html += "<button onclick=\"window.location.href='/'\">Home</button>";
                html += "</body></html>";

                server->send(200, "text/html", html);
            } else {
                // No reason: the request had no file part, so the upload handler never ran
                const char* reason = (_fileUploadError[0] != '\0') ? _fileUploadError : "No file received.";
                String html = "<!DOCTYPE html><html><head><title>Upload Failed</title>";
                html += "<style>body{font-family:Arial;margin:40px;text-align:center;}";
                html += ".error{background:#f8d7da;color:#721c24;padding:20px;border-radius:5px;margin:20px 0;}";
                html += "button{background:#4CAF50;color:white;padding:10px 20px;border:none;border-radius:5px;cursor:pointer;margin:10px;}";
                html += "button:hover{background:#45a049;}</style></head><body>";
                html += "<h1>Upload Failed</h1>";
                html += "<div class='error'>" + String(reason) + "</div>";
                html += "<button onclick=\"window.location.href='/ota'\">Upload Another</button>";
                html += "<button onclick=\"window.location.href='/'\">Home</button>";
                html += "</body></html>";

                server->send(400, "text/html", html);
            }
            // A later POST without a file must not report this upload's result
            _fileUploadSuccess = false;
            _fileUploadError[0] = '\0';
        }, 
        [this]() {
            handleFileUpload();
        }
    );
}

void WebServerManager::setupFirmwareUploadRoute() {
    server->on("/firmware", HTTP_POST,
        [this]() {
            if (_firmwareUpdateSuccess) {
                String html = "<!DOCTYPE html><html><head><title>Firmware Update</title>";
                html += "<style>body{font-family:Arial;margin:40px;text-align:center;}";
                html += ".success{background:#d4edda;color:#155724;padding:20px;border-radius:5px;margin:20px 0;}";
                html += "</style></head><body>";
                html += "<h1>Firmware Update Complete</h1>";
                html += "<div class='success'>Firmware updated successfully! Device will restart...</div>";
                html += "<script>setTimeout(function(){ window.location.href='/'; }, 3000);</script>";
                html += "</body></html>";

                server->send(200, "text/html", html);

                restartAfterResponse();
            } else {
                String html = "<!DOCTYPE html><html><head><title>Firmware Update Failed</title>";
                html += "<style>body{font-family:Arial;margin:40px;text-align:center;}";
                html += ".error{background:#f8d7da;color:#721c24;padding:20px;border-radius:5px;margin:20px 0;}";
                html += "button{background:#4CAF50;color:white;padding:10px 20px;border:none;border-radius:5px;cursor:pointer;font-size:16px;margin:10px;}";
                html += "button:hover{background:#45a049;}</style></head><body>";
                html += "<h1>Firmware Update Failed</h1>";
                // No reason: the request had no file part, so the upload handler never ran
                const char* reason = (_firmwareUpdateError[0] != '\0') ? _firmwareUpdateError : "No firmware file received.";
                html += "<div class='error'>" + String(reason) + "</div>";
                html += "<button onclick=\"window.location.href='/ota'\">Try Again</button>";
                html += "<button onclick=\"window.location.href='/'\">Back to Main</button>";
                html += "</body></html>";

                server->send(400, "text/html", html);
                // A later POST without a file must not report this failure
                _firmwareUpdateError[0] = '\0';
            }
        },
        [this]() {
            handleFirmwareUpload();
        }
    );
}

// =============================================================================
// OTA UPDATE METHODS
// =============================================================================

void WebServerManager::handleOTAUpload() {
    // The login is checked by the gate middleware in begin()
    String html = generateOTAUploadHTML();
    server->send(200, "text/html", html);
}

// LittleFS on the page partition: 4 KB blocks (the flash sector; the image is built
// with mklittlefs -b 4096). A file is a CTZ skip-list: its block 0 holds 4096 data
// bytes, block i >= 1 starts with ctz(i)+1 four-byte pointers. Used for the space
// pre-check in handleFileUpload().
static constexpr size_t PAGE_FS_BLOCK_SIZE = 4096;

// Data bytes that fit in this many blocks
static size_t pageFsCapacity(size_t blocks) {
    size_t bytes = 0;
    for (size_t i = 0; i < blocks; i++) {
        bytes += PAGE_FS_BLOCK_SIZE - (i == 0 ? 0 : 4 * ((size_t)__builtin_ctz((unsigned)i) + 1));
    }
    return bytes;
}

// Blocks a file of this size occupies
static size_t pageFsBlocks(size_t size) {
    size_t blocks = 0;
    size_t bytes = 0;
    while (bytes < size) {
        bytes += PAGE_FS_BLOCK_SIZE - (blocks == 0 ? 0 : 4 * ((size_t)__builtin_ctz((unsigned)blocks) + 1));
        blocks++;
    }
    return blocks;
}

// Largest file littlefs keeps inline in its directory block, with no data block of
// its own: min(cache_size, block_size / 8) = min(512, 512) with the core's
// CONFIG_LITTLEFS_CACHE_SIZE=512. Such a file fits even with no free block, so the
// exact size pre-check does not refuse it.
static constexpr size_t PAGE_FS_INLINE_MAX = 512;

// File size the update page declares in the upload address (/fileupdate?size=<bytes>):
// digits only, 1..maxSize. 0 = not usable.
static size_t parseDeclaredUploadSize(const String& text, size_t maxSize) {
    if (text.length() == 0) return 0;
    size_t value = 0;
    for (size_t i = 0; i < text.length(); i++) {
        char c = text[i];
        if (c < '0' || c > '9') return 0;
        value = value * 10 + (size_t)(c - '0');
        if (value > maxSize) return 0;  // also keeps value from overflowing
    }
    return value;
}

// Storage state after a failed write of a web-file upload. Read while the file is
// still open: littlefs counts an open file's blocks in usedBytes() (lfs_fs_size)
// only until it is closed, and closing a file whose write failed frees them again.
// Out of space when the write failed with ENOSPC (esp_littlefs maps LFS_ERR_NOSPC
// to it) or less than one block is free.
struct PageFsWriteFailure {
    int err;       // errno of the failed write (0 = none)
    size_t used;   // filesystem bytes in use (whole blocks)
    size_t total;  // filesystem size (0 = unknown)
    bool noSpace;
};

static PageFsWriteFailure readPageFsWriteFailure(int err) {
    PageFsWriteFailure f;
    f.err = err;
    f.total = LittleFS.totalBytes();
    f.used = LittleFS.usedBytes();
    bool lessThanABlock = f.total > 0 && (f.used >= f.total || f.total - f.used < PAGE_FS_BLOCK_SIZE);
    f.noSpace = (err == ENOSPC) || lessThanABlock;
    return f;
}

// The evidence for the log line, e.g. "errno 28, filesystem 131072 of 131072 bytes in use"
static String pageFsWriteFailureText(const PageFsWriteFailure& f) {
    String text = "errno " + String(f.err);
    text += ", filesystem " + String((unsigned)f.used) + " of " + String((unsigned)f.total) + " bytes in use";
    return text;
}

// Text every real index.html has within its first HTTP_UPLOAD_BUFLEN bytes (the
// <title>). Changing the title means older firmware refuses the new page.
static const char PAGE_INDEX_MARKER[] = "Discovery Dish Rotator Web Control";

enum PageContentCheck { PAGE_CONTENT_OK = 0, PAGE_CONTENT_WEB_PAGE, PAGE_CONTENT_NOT_PNG };

// Content check of a web-file upload, on its first data chunk (the first
// HTTP_UPLOAD_BUFLEN = 1436 bytes of the file, or all of it if shorter; not
// NUL-terminated). A browser's "Save link as" on GitHub's file list saves GitHub's
// HTML page under the file's name; this refuses that before the copy on the
// device is touched:
//  - index.html must contain PAGE_INDEX_MARKER;
//  - script.js and styles.css must not start with '<' (after an optional UTF-8
//    BOM and whitespace; a chunk that is only that passes);
//  - Logo-Circle-Cream.png must start with the PNG signature (WEB_PAGE if it
//    starts with '<' instead, otherwise NOT_PNG).
static PageContentCheck checkPageFileContent(const String& filename, const uint8_t* data, size_t len) {
    size_t i = 0;
    if (len >= 3 && data[0] == 0xEF && data[1] == 0xBB && data[2] == 0xBF) i = 3;  // UTF-8 BOM
    while (i < len && (data[i] == ' ' || data[i] == '\t' || data[i] == '\r' || data[i] == '\n')) i++;
    bool startsWithTag = (i < len && data[i] == '<');

    if (filename == "index.html") {
        const size_t markerLen = sizeof(PAGE_INDEX_MARKER) - 1;
        for (size_t pos = 0; pos + markerLen <= len; pos++) {
            if (memcmp(data + pos, PAGE_INDEX_MARKER, markerLen) == 0) return PAGE_CONTENT_OK;
        }
        return PAGE_CONTENT_WEB_PAGE;
    }
    if (filename == "Logo-Circle-Cream.png") {
        static const uint8_t PNG_SIGNATURE[8] = {0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A};
        if (len >= sizeof(PNG_SIGNATURE) && memcmp(data, PNG_SIGNATURE, sizeof(PNG_SIGNATURE)) == 0) {
            return PAGE_CONTENT_OK;
        }
        return startsWithTag ? PAGE_CONTENT_WEB_PAGE : PAGE_CONTENT_NOT_PNG;
    }
    return startsWithTag ? PAGE_CONTENT_WEB_PAGE : PAGE_CONTENT_OK;  // script.js, styles.css
}

void WebServerManager::handleFileUpload() {
    // Not a multipart file upload (raw-body path, no upload object - see
    // UploadAwareWebServer): nothing to do; the reply is then "No file received."
    if (!server->hasUpload()) return;
    HTTPUpload& upload = server->upload();

    // Login: checked here as well, because the core runs this callback while it
    // parses the body, before the gate middleware answers 401. A refused upload
    // opens, writes and removes nothing, keeps no result, and the rest of its
    // callbacks (chunks, end, abort) are ignored.
    static bool refused = false;
    if (upload.status == UPLOAD_FILE_START) {
        refused = !isRequestAuthorized();
        if (refused) {
            _logger.warn("Upload refused - login required (/fileupdate)");
            _fileUploadSuccess = false;
            _fileUploadError[0] = '\0';
        }
    }
    if (refused) return;
    
    // Group all state into a struct for cleaner management
    struct UploadState {
        String filename;
        File file;
        bool success;
        bool hadOldCopy;   // the file was on the device before this upload changed it
                           // (noted at the first data chunk, under the file mutex)
        bool fileChanged;  // this upload removed the old copy or created the file, so a
                           // failure leaves no file (cleanup removes what is left)
        bool awaitingData; // START passed (file mutex held), nothing removed or opened
                           // yet: the first data chunk is checked first
        size_t bytesWritten;
        bool mutexHeld;
        
        void reset() {
            if (file) {
                file.close();
            }
            filename = "";
            file = File();
            success = false;
            hadOldCopy = false;
            fileChanged = false;
            awaitingData = false;
            bytesWritten = 0;
            mutexHeld = false;
        }
    };
    
    static UploadState state;
    static const size_t MAX_UPLOAD_SIZE = 3 * 1024 * 1024;
    // Multipart framing in the request size (boundaries, part headers): without a
    // declared file size (?size=), the size pre-check refuses a file only when it is
    // too large even without this much
    static const size_t UPLOAD_FRAMING_SLACK = 1024;

    // Records a failure, saying what is on the device now: if this upload removed
    // the old copy or created the file, the file is not there any more (cleanup
    // removes what is left); otherwise nothing was changed. what <= 124 chars, so
    // the longest text fits _fileUploadError[192].
    auto setChangedFailure = [this](const char* what) {
        snprintf(_fileUploadError, sizeof(_fileUploadError), "%s %s", what,
                 !state.fileChanged ? "Nothing was changed."
                 : state.hadOldCopy ? "The previous copy was removed; the file is not on the device now."
                                    : "The file is not on the device.");
    };

    // For the log line of a cleanup: what removing this upload's leftovers leaves
    auto cleanupNote = []() -> String {
        if (!state.fileChanged) return String("");
        return String(state.hadOldCopy ? " - the previous copy was removed, the file is not on the device now"
                                       : " - the partial file was removed");
    };

    // No time limit between the callbacks of one upload: the core itself aborts the
    // request when no byte arrives for 5 s (HTTP_MAX_SEND_WAIT, then ABORTED below),
    // and an upload that is slow but still sending is let finish - by then the old
    // copy is already gone.

    if (upload.status == UPLOAD_FILE_START) {
        _logger.info("Starting upload: " + String(upload.filename.c_str()));

        // New result for the /fileupdate reply; every failure below records a
        // reason (fixed text, it goes into the HTML reply as is: no '<' or '&'; a
        // bare '>' as in "Code > Download ZIP" is plain text in HTML)
        _fileUploadSuccess = false;
        _fileUploadError[0] = '\0';
        
        // Left over from an upload that got neither END nor ABORTED. Not expected (the
        // core ends every file part with one of them), so this is only a safety net:
        // clean up as ABORTED does - close the file, remove what that upload changed,
        // release the mutex.
        if (state.filename.length() > 0 || state.file || state.mutexHeld) {
            _logger.warn("Cleaning up an unfinished upload: " + state.filename + cleanupNote());
            if (state.file) {
                state.file.close();
                state.file = File();
            }
            if (state.fileChanged && StorageStatus::fsMounted()) LittleFS.remove("/" + state.filename);
            if (state.mutexHeld && _fileMutex != NULL) {
                xSemaphoreGive(_fileMutex);
                state.mutexHeld = false;
            }
        }
        
        // Reset all state for new upload
        state.reset();
        state.filename = upload.filename;
        
        if (!isValidUpdateFile(upload.filename)) {
            _logger.error("Invalid file type: " + upload.filename);
            safeCopy(_fileUploadError, "Invalid filename. Allowed: index.html, script.js, styles.css, Logo-Circle-Cream.png",
                     sizeof(_fileUploadError));
            return;
        }

        // Filesystem not mounted (boot mount failed): try once more for this upload,
        // formatting it if the mount fails. On failure nothing is opened and the
        // upload fails like any other (error logged, nothing written).
        if (!StorageStatus::fsMounted()) {
            if (LittleFS.begin(true)) {
                StorageStatus::setFsMounted(true);
                _logger.info("Filesystem (LittleFS) mounted on upload retry");
            } else {
                _logger.error("Cannot store " + upload.filename +
                              " - filesystem (LittleFS) could not be mounted or formatted");
                safeCopy(_fileUploadError, "The filesystem could not be mounted or formatted.", sizeof(_fileUploadError));
                return;
            }
        }
        
        if (_fileMutex != NULL && xSemaphoreTake(_fileMutex, pdMS_TO_TICKS(5000)) == pdTRUE) {
            state.mutexHeld = true;

            // Nothing on the device is touched yet: the first data chunk gets the
            // content check (checkPageFileContent), then the size pre-check, and only
            // then is the old copy removed and the file opened. The file mutex stays
            // held until END / ABORTED, so the filesystem does not change meanwhile.
            state.awaitingData = true;
        } else {
            _logger.error("Cannot acquire file mutex (timeout)");
            safeCopy(_fileUploadError, "The filesystem is busy. Nothing was changed - try again.", sizeof(_fileUploadError));
        }
        
    } else if (upload.status == UPLOAD_FILE_WRITE) {
        // Already failed (reason recorded): drop the rest of the data quietly
        if (_fileUploadError[0] != '\0') return;
        
        _logger.debug("Writing " + String(upload.currentSize) + " bytes (total: " + 
                     String(state.bytesWritten + upload.currentSize) + ")");

        // Check file size limit
        if (state.bytesWritten + upload.currentSize > MAX_UPLOAD_SIZE) {
            _logger.error("File too large - exceeds " + String(MAX_UPLOAD_SIZE) + " byte limit");
            setChangedFailure("File too large. Maximum size is 3MB.");
            state.success = false;
            
            // Clean up immediately (the removal at the end is then a no-op)
            if (state.file) {
                state.file.close();
                state.file = File();
                LittleFS.remove("/" + state.filename);  // Delete partial file
            }
            if (state.mutexHeld && _fileMutex != NULL) {
                xSemaphoreGive(_fileMutex);
                state.mutexHeld = false;
            }
            return;
        }

        // First data of the file: check what it is, then whether it fits, before
        // anything on the device is touched; then replace the old copy. The content
        // reason comes first: a saved web page is usually too large as well.
        if (state.awaitingData) {
            if (upload.currentSize == 0) return;  // empty file: nothing removed or opened, END reports it
            state.awaitingData = false;

            PageContentCheck content = checkPageFileContent(state.filename, upload.buf, upload.currentSize);
            if (content != PAGE_CONTENT_OK) {
                if (content == PAGE_CONTENT_NOT_PNG) {
                    _logger.error("Upload refused: " + state.filename + " is not a PNG image");
                    safeCopy(_fileUploadError, "This is not a PNG image. Nothing was changed.", sizeof(_fileUploadError));
                } else {
                    _logger.error("Upload refused: " + state.filename + " is not the real file (" +
                                  (state.filename == "index.html" ? "marker text missing" : "starts like a web page") + ")");
                    // filename is one of the four valid names, so it is safe in the HTML reply
                    snprintf(_fileUploadError, sizeof(_fileUploadError),
                             "This is not the real %s - it looks like a web page saved from a browser. "
                             "Get the files with Code > Download ZIP on GitHub. Nothing was changed.",
                             state.filename.c_str());
                }
                if (state.mutexHeld && _fileMutex != NULL) {
                    xSemaphoreGive(_fileMutex);
                    state.mutexHeld = false;
                }
                return;
            }

            String filepath = "/" + state.filename;

            // The copy on the device now, if any, and the blocks it holds
            size_t oldSize = 0;
            bool oldSizeKnown = true;
            state.hadOldCopy = LittleFS.exists(filepath);
            if (state.hadOldCopy) {
                File old = LittleFS.open(filepath, "r");
                if (old) {
                    oldSize = old.size();
                    old.close();
                } else {
                    oldSizeKnown = false;
                }
            }

            // Size pre-check, after the content check and before the old copy is
            // touched: refuse a file that cannot fit even on its own, i.e. in the free
            // blocks plus the old copy's blocks (an inline old copy is counted as one
            // block, which only makes this lenient). Skipped when the old copy's size
            // is unknown.
            //  - With the file size the update page declares (?size=<bytes>) the check
            //    is exact: refused when declaredSize > availBytes, which is the same as
            //    pageFsBlocks(declaredSize) > availBlocks. A file of at most
            //    PAGE_FS_INLINE_MAX bytes needs no block and is never refused. A
            //    declared size that is too small just lets the file through to the
            //    write failure below.
            //  - Without it (other clients) only the request size is known, which
            //    includes the multipart framing, so the check is lenient: a file up to
            //    UPLOAD_FRAMING_SLACK bytes too large gets through and fails while
            //    writing. Skipped when the request size is unknown.
            int contentLength = server->clientContentLength();
            size_t declaredSize = server->hasArg("size") ? parseDeclaredUploadSize(server->arg("size"), MAX_UPLOAD_SIZE) : 0;
            if (declaredSize > 0 && contentLength > 0 && declaredSize > (size_t)contentLength) {
                declaredSize = 0;  // larger than its own request: not usable
            }
            if (declaredSize == 0 && server->hasArg("size")) {
                _logger.debug("Upload of " + state.filename + ": size argument not usable, request size used instead");
            }
            size_t totalBytes = LittleFS.totalBytes();
            size_t usedBytes = LittleFS.usedBytes();
            if ((declaredSize > 0 || contentLength > 0) && oldSizeKnown && totalBytes > 0) {
                size_t freeBlocks = (totalBytes > usedBytes ? totalBytes - usedBytes : 0) / PAGE_FS_BLOCK_SIZE;
                size_t availBlocks = freeBlocks + pageFsBlocks(oldSize);
                size_t availBytes = pageFsCapacity(availBlocks);
                size_t minFileSize = ((size_t)contentLength > UPLOAD_FRAMING_SLACK) ? (size_t)contentLength - UPLOAD_FRAMING_SLACK : 0;
                bool tooLarge = (declaredSize > 0) ? (declaredSize > PAGE_FS_INLINE_MAX && declaredSize > availBytes)
                                                   : (minFileSize > availBytes);
                if (tooLarge) {
                    _logger.error("Upload refused: " + state.filename +
                                  (declaredSize > 0 ? " (" + String(declaredSize) + " bytes)"
                                                    : " (request " + String(contentLength) + " bytes)") +
                                  " does not fit - " + String(freeBlocks) + " free blocks + " +
                                  String(availBlocks - freeBlocks) + " of the old copy = " + String(availBytes) + " bytes");
                    if (declaredSize > 0) {
                        snprintf(_fileUploadError, sizeof(_fileUploadError),
                                 "File too large for the page storage: %u bytes, at most %u bytes available. Nothing was changed.",
                                 (unsigned)declaredSize, (unsigned)availBytes);
                    } else {
                        snprintf(_fileUploadError, sizeof(_fileUploadError),
                                 "File too large for the page storage: about %d bytes, at most %u bytes available. Nothing was changed.",
                                 contentLength, (unsigned)availBytes);
                    }
                    if (state.mutexHeld && _fileMutex != NULL) {
                        xSemaphoreGive(_fileMutex);
                        state.mutexHeld = false;
                    }
                    return;
                }
            }

            // Remove the old copy first. Opening with "w" frees it at once anyway
            // (esp_littlefs syncs right after the open), and there is seldom room for
            // two copies on this partition; removing it here keeps that from
            // depending on the library. From here on the old copy is gone.
            if (state.hadOldCopy) {
                if (!LittleFS.remove(filepath)) {
                    _logger.error("Cannot remove the old copy of " + filepath);
                    safeCopy(_fileUploadError, "Cannot replace the file on the device.", sizeof(_fileUploadError));
                    if (state.mutexHeld && _fileMutex != NULL) {
                        xSemaphoreGive(_fileMutex);
                        state.mutexHeld = false;
                    }
                    return;
                }
                state.fileChanged = true;
            }

            state.file = LittleFS.open(filepath, "w");

            if (state.file) {
                _logger.debug("File opened for writing: " + filepath);
                state.success = true;
                state.fileChanged = true;
            } else {
                _logger.error("Cannot open file: " + filepath);
                setChangedFailure("Cannot open the file for writing.");
                if (state.mutexHeld && _fileMutex != NULL) {
                    xSemaphoreGive(_fileMutex);
                    state.mutexHeld = false;
                }
                return;
            }
        }
        
        if (state.file && state.success && upload.currentSize > 0) {
            errno = 0;
            size_t written = state.file.write(upload.buf, upload.currentSize);
            if (written != upload.currentSize) {
                // File::write() goes through a stdio buffer, so the failed write to
                // littlefs can hold data of earlier chunks. Storage state read now,
                // while the file is still open.
                PageFsWriteFailure failure = readPageFsWriteFailure(errno);
                _logger.error("Write failed - expected " + String(upload.currentSize) +
                             ", wrote " + String(written) + " (" + pageFsWriteFailureText(failure) + ")");
                // Out of space although the size pre-check passed: no declared size (the
                // lenient check), or a declared size that was too small
                setChangedFailure(failure.noSpace ? "Write failed - the file does not fit in the page storage."
                                                  : "Write failed - storage error.");
                state.success = false;
            } else {
                state.bytesWritten += written;
            }
        } else if (!state.file) {
            // Not reached in any known way: from the first data chunk on the file stays
            // open until END / ABORTED, and every failure that closes it records a
            // reason, so the chunks after it are dropped above. Kept as a safety net;
            // END removes what this upload changed.
            _logger.error("File handle invalid during write");
            setChangedFailure("Upload failed - file not open.");
            state.success = false;
        }
        
    } else if (upload.status == UPLOAD_FILE_END) {
        _logger.debug("Upload finished: " + state.filename + ", total: " + 
                     String(upload.totalSize) + " bytes (written: " + 
                     String(state.bytesWritten) + ")");

        // Close the file first. Before that, flush it (stdio buffer into littlefs, then
        // sync): a write failure there is not reported by File::flush() or close(), so
        // errno and the storage state are read now, while the file is still open (see
        // readPageFsWriteFailure). Used only when the size check below fails.
        PageFsWriteFailure flushState = {0, 0, 0, false};
        if (state.file) {
            if (_fileUploadError[0] == '\0' && state.success) {
                errno = 0;
                state.file.flush();
                flushState = readPageFsWriteFailure(errno);
            }
            state.file.close();
            state.file = File();
        }
        
        // Release mutex
        if (state.mutexHeld && _fileMutex != NULL) {
            xSemaphoreGive(_fileMutex);
            state.mutexHeld = false;
        }
        
        // Success needs the data written, no recorded error and the size on the device
        // checked: the last data reaches littlefs only at the flush above, and a
        // failure there is not reported
        if (_fileUploadError[0] == '\0' && state.bytesWritten == 0) {
            // Empty file: no data chunk came, so nothing was removed or opened
            setChangedFailure("No data received.");
        }
        if (_fileUploadError[0] == '\0' && state.success && !verifyUploadedFile(state.filename, state.bytesWritten)) {
            _logger.error("Stored file incomplete: " + state.filename + " - " + String(state.bytesWritten) +
                          " bytes written (at the final flush: " + pageFsWriteFailureText(flushState) + ")");
            // Removed below, like any failed upload
            setChangedFailure(flushState.noSpace ? "The stored file came out incomplete (not enough space)."
                                                 : "The stored file came out incomplete.");
        }
        bool uploadOk = state.success && state.bytesWritten > 0 && _fileUploadError[0] == '\0';
        if (!uploadOk && _fileUploadError[0] == '\0') {
            setChangedFailure("Upload failed.");  // not expected: every failure records a reason
        }

        if (uploadOk) {
            _logger.info("File uploaded: " + state.filename + " (" + 
                        String(state.bytesWritten) + " bytes)");
            _fileUploadSuccess = true;
        } else {
            _logger.error("Upload failed: " + state.filename + " - " + String(_fileUploadError));
            // Remove only what this upload changed (old copy removed, file created). A
            // refused upload (bad name, busy, no filesystem, too large, not the real
            // file, remove failed) or an empty one never touched the file on the
            // device, so it is left as it is.
            if (state.fileChanged && StorageStatus::fsMounted()) LittleFS.remove("/" + state.filename);
        }
        
        // Reset state for next upload
        state.reset();
        
    } else if (upload.status == UPLOAD_FILE_ABORTED) {
        // Nothing in progress: the core also sends ABORTED right after END when the
        // client has gone after the file part, and END has already finished and reset
        // this upload (the file stays as END left it). No reply goes out and the
        // /fileupdate handler does not run, so its result is cleared all the same: a
        // later request must not pick it up.
        if (state.filename.length() == 0 && !state.file && !state.mutexHeld) {
            _logger.debug("Upload request ended without a reply - no upload in progress, nothing to clean up");
            _fileUploadSuccess = false;
            _fileUploadError[0] = '\0';
            return;
        }

        // No reply goes out (below), so the log says what is on the device now
        _logger.warn("Upload aborted: " + state.filename + cleanupNote());
        
        // Close and delete what this upload left (partial file)
        if (state.file) {
            state.file.close();
            state.file = File();
        }
        if (state.fileChanged && StorageStatus::fsMounted()) LittleFS.remove("/" + state.filename);
        
        // Release mutex
        if (state.mutexHeld && _fileMutex != NULL) {
            xSemaphoreGive(_fileMutex);
            state.mutexHeld = false;
        }

        // The core sends no reply to an aborted upload (the request is dropped, the
        // /fileupdate handler does not run), so no result is kept for a later request
        _fileUploadSuccess = false;
        _fileUploadError[0] = '\0';
        
        // Reset state
        state.reset();
    }
}

void WebServerManager::handleFirmwareUpload() {
    // Not a multipart file upload (raw-body path, no upload object - see
    // UploadAwareWebServer): nothing to do; the reply is then "No firmware file received."
    if (!server->hasUpload()) return;
    HTTPUpload& upload = server->upload();

    // Login: checked here as well, because the core runs this callback while it
    // parses the body, before the gate middleware answers 401. A refused upload never
    // starts an update, keeps no result, and the rest of its callbacks are ignored.
    static bool refused = false;
    if (upload.status == UPLOAD_FILE_START) {
        refused = !isRequestAuthorized();
        if (refused) {
            _logger.warn("Upload refused - login required (/firmware)");
            _firmwareUpdateSuccess = false;
            _firmwareUpdateError[0] = '\0';
        }
    }
    if (refused) return;

    static bool updateStarted = false;
    static bool inProgress = false;   // START seen, END / ABORTED not yet
    static size_t totalSize = 0;
    static const size_t MAX_FIRMWARE_SIZE = 3 * 1024 * 1024; // 3MB limit

    _logger.debug("Firmware upload status: " + String(upload.status) + ", size: " + String(upload.currentSize));

    if (upload.status == UPLOAD_FILE_START) {
        _logger.info("Starting firmware upload: " + upload.filename);

        _firmwareUpdateSuccess = false;
        _firmwareUpdateError[0] = '\0';
        updateStarted = false;
        inProgress = true;
        totalSize = 0;

        if (upload.filename != "discovery_drive.ino.bin") {
            _logger.error("Invalid firmware filename: " + upload.filename);
            safeCopy(_firmwareUpdateError, "Invalid filename. Please upload discovery_drive.ino.bin", sizeof(_firmwareUpdateError));
            return;
        }

    } else if (upload.status == UPLOAD_FILE_WRITE) {
        // Skip writing if we already have an error
        if (_firmwareUpdateError[0] != '\0') return;

        // Check size limit
        if (totalSize + upload.currentSize > MAX_FIRMWARE_SIZE) {
            _logger.error("Firmware too large - " + String(totalSize + upload.currentSize) + " bytes exceeds " + String(MAX_FIRMWARE_SIZE) + " byte limit");
            safeCopy(_firmwareUpdateError, "Firmware file too large. Maximum size is 3MB.", sizeof(_firmwareUpdateError));
            if (updateStarted) {
                Update.abort();
                updateStarted = false;
            }
            return;
        }

        if (!updateStarted) {
            _logger.debug("Starting firmware update");
            if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
                _logger.error("Cannot start firmware update");
                safeCopy(_firmwareUpdateError, "Cannot start firmware update. Not enough space or flash error.", sizeof(_firmwareUpdateError));
                return;
            }
            updateStarted = true;
        }

        if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
            _logger.error("Firmware write failed");
            safeCopy(_firmwareUpdateError, "Firmware write failed during upload.", sizeof(_firmwareUpdateError));
            Update.abort();
            updateStarted = false;
            return;
        }

        totalSize += upload.currentSize;
        _logger.debug("Firmware written: " + String(upload.currentSize) + " bytes (total: " + String(totalSize) + ")");

    } else if (upload.status == UPLOAD_FILE_END) {
        if (updateStarted) {
            if (Update.end(true)) {
                _logger.info("Firmware update completed: " + String(totalSize) + " bytes");
                _firmwareUpdateSuccess = true;
            } else {
                _logger.error("Firmware update finalization failed");
                safeCopy(_firmwareUpdateError, "Firmware update failed during finalization. Current firmware unchanged.", sizeof(_firmwareUpdateError));
            }
        } else if (_firmwareUpdateError[0] == '\0') {
            safeCopy(_firmwareUpdateError, "Firmware update was not started. Upload may have been invalid.", sizeof(_firmwareUpdateError));
        }
        updateStarted = false;
        inProgress = false;

    } else if (upload.status == UPLOAD_FILE_ABORTED) {
        // ABORTED right after END (client gone after the file part): END has finished
        // the update, so "aborted" would be wrong. No reply goes out and the /firmware
        // handler (and its restart) does not run, so the result is not kept for a
        // later request.
        if (!inProgress) {
            if (_firmwareUpdateSuccess) {
                _logger.warn("Firmware received, but the client disconnected before the reply - "
                             "the new firmware runs after the next restart");
            }
            _firmwareUpdateSuccess = false;
            _firmwareUpdateError[0] = '\0';
            return;
        }
        inProgress = false;
        _logger.debug("Firmware upload aborted");
        safeCopy(_firmwareUpdateError, "Firmware upload was aborted.", sizeof(_firmwareUpdateError));
        if (updateStarted) {
            Update.abort();
            updateStarted = false;
        }
    }
}

bool WebServerManager::updateFirmware(uint8_t* firmwareData, size_t firmwareSize) {
    _logger.info("Updating firmware: " + String(firmwareSize) + " bytes");

    if (!Update.begin(firmwareSize)) {
        _logger.error("Not enough space for firmware update");
        return false;
    }

    size_t written = Update.write(firmwareData, firmwareSize);
    if (written != firmwareSize) {
        _logger.error("Firmware write failed: " + String(written) + "/" + String(firmwareSize) + " bytes");
        Update.abort();
        return false;
    }

    if (!Update.end(true)) {
        _logger.error("Firmware update failed");
        return false;
    }

    _logger.info("Firmware update successful");
    return true;
}

bool WebServerManager::isValidUpdateFile(const String& filename) {
    if (filename.length() == 0) return false;

    return filename == "index.html" ||
           filename == "script.js" ||
           filename == "styles.css" ||
           filename == "Logo-Circle-Cream.png";
}

void WebServerManager::sendOTAResponse(const String& message, bool success) {
    String html = "<!DOCTYPE html><html><head><title>OTA Update</title>";
    html += "<style>body{font-family:Arial;margin:40px;text-align:center;}";
    html += ".message{padding:20px;margin:20px auto;max-width:500px;border-radius:5px;}";
    html += ".success{background:#d4edda;color:#155724;border:1px solid #c3e6cb;}";
    html += ".error{background:#f8d7da;color:#721c24;border:1px solid #f5c6cb;}";
    html += "button{background:#4CAF50;color:white;padding:10px 20px;border:none;border-radius:5px;cursor:pointer;font-size:16px;margin-top:20px;}";
    html += "button:hover{background:#45a049;}</style></head><body>";
    html += "<h1>OTA Update</h1>";
    html += "<div class='message " + String(success ? "success" : "error") + "'>";
    html += message;
    html += "</div>";
    if (!success) {
        html += "<button onclick=\"window.location.href='/ota'\">Try Again</button>";
        html += "<button onclick=\"window.location.href='/'\">Back to Main</button>";
    }
    html += "</body></html>";

    server->send(success ? 200 : 400, "text/html", html);
}

// =============================================================================
// UTILITY METHODS
// =============================================================================

// Motion requests are refused while the hard stop is latched: 409 + a short text
// (shown by script.js). Returns true if the request was answered.
bool WebServerManager::refuseIfHardStop(const char* what) {
    if (!msc.isHardStop()) return false;
    msc.noteHardStopRefusal(what);
    server->send(409, "text/plain", "HARD STOP is on - release it to move the dish");
    return true;
}

// The login is on only when both a username and a password are set. Read under the
// login mutex; if that cannot be taken the request is refused (never let through).
bool WebServerManager::isRequestAuthorized() {
    char user[sizeof(_loginUser)];
    char pass[sizeof(_loginPassword)];
    if (_loginUserMutex == NULL || xSemaphoreTake(_loginUserMutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return false;
    }
    safeCopy(user, _loginUser, sizeof(user));
    safeCopy(pass, _loginPassword, sizeof(pass));
    xSemaphoreGive(_loginUserMutex);
    if (user[0] == '\0' || pass[0] == '\0') return true;   // login off
    return server->authenticate(user, pass);
}

// Last step of a handler that restarts the device, called after its reply has been
// sent (send() returns once the reply is queued in lwIP). Without it, a request that
// arrives just after (e.g. the page's next /status poll) is accepted by the TCP stack
// but never answered, and the browser waits for it until its keepalive gives up
// (Chrome: ~45 s), holding back later requests to the same URL.
//  1. Read and drop anything the browser sent beyond the request: closing a socket
//     with unread data sends a reset, which can make the browser drop the reply.
//  2. Close the reply's connection: lwIP sends the queued reply, then FIN.
//  3. Close the connections waiting in the front door (FIN, or a reset if a request
//     is unread) and the listening socket: lwIP resets the connections still in
//     its backlog, and new attempts are refused at once.
//  4. Wait as before, so lwIP can deliver the reply, then restart.
// The steps are UploadAwareWebServer::closeAndRestart(), which also carries out a
// restart requested by another task (RestartRequest).
void WebServerManager::restartAfterResponse() {
    server->closeAndRestart();
}

// Returns true if string represents a valid float and stores result in outValue
// Safe for situations where text is accidentally input as a number
bool WebServerManager::parseFloat(const String& str, float& outValue) {
    if (str.length() == 0) return false;
    
    const char* cstr = str.c_str();
    char* endPtr = nullptr;
    float value = strtof(cstr, &endPtr);
    
    // Check if entire string was consumed (valid number)
    // and that we actually parsed something
    if (endPtr == cstr || *endPtr != '\0') {
        return false;  // Invalid: no conversion or trailing garbage
    }
    
    if (isnan(value) || isinf(value)) {
        return false;  // Invalid: NaN or infinity
    }
    
    outValue = value;
    return true;
}



String WebServerManager::createRestartResponse(const String& title, const String& message) {
    return "<!DOCTYPE html>\n"
           "<html>\n"
           "<head>\n"
           "<title>" + title + "</title>\n"
           "<script>\n"
           "  function enableButton() {\n"
           "    var countdown = 10;\n"
           "    var button = document.getElementById('backButton');\n"
           "    var timer = setInterval(function() {\n"
           "      button.innerHTML = 'Go Back (' + countdown + ')';\n"
           "      countdown--;\n"
           "      if (countdown < 0) {\n"
           "        clearInterval(timer);\n"
           "        button.innerHTML = 'Go Back';\n"
           "        button.disabled = false;\n"
           "      }\n"
           "    }, 1000);\n"
           "  }\n"
           "</script>\n"
           "</head>\n"
           "<body onload=\"enableButton()\">\n"
           "<h1>" + message + "</h1>\n"
           "<button id='backButton' onclick=\"window.location.href='http://' + window.location.hostname + ':" + 
           String(getNetPorts(preferences).http) + "'\" disabled>Go Back (10)</button>\n"
           "</body>\n"
           "</html>\n";
}

void WebServerManager::handleStaticFile(const String& filePath, const String& contentType, const char* cacheControl) {
    if (!streamStaticFile(filePath, contentType, cacheControl)) {
        server->sendHeader("Cache-Control", "no-store");   // not kept once the file is there
        server->send(404, "text/plain", "File not found: " + filePath);
    }
}

// Streams a file from LittleFS, with cacheControl (if given) as its only
// Cache-Control header. Returns false, having sent nothing, if the file cannot be
// served (filesystem not mounted - LittleFS is then not touched at all - or file
// missing); the caller answers. A busy file mutex is answered here (503, no-store).
bool WebServerManager::streamStaticFile(const String& filePath, const String& contentType, const char* cacheControl) {
    if (!StorageStatus::fsMounted()) return false;
    if (xSemaphoreTake(_fileMutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        server->sendHeader("Cache-Control", "no-store");
        server->send(503, "text/plain", "Server busy");
        return true;
    }
    File file = LittleFS.open(filePath, "r");
    bool found = (bool)file;
    if (found) {
        if (cacheControl != nullptr && cacheControl[0] != '\0') server->sendHeader("Cache-Control", cacheControl);
        server->streamFile(file, contentType);
        file.close();
    }
    xSemaphoreGive(_fileMutex);
    return found;
}

// "/" when the dashboard cannot be served from LittleFS. Built into the firmware
// (no other files, no polling). 200 so every browser shows it as a normal page;
// no-store (the middleware skips "/") so the dashboard is back on the first
// reload once the files are. STOP is the dashboard's call: POST /stopMotors.
static const char FALLBACK_PAGE[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Discovery Drive</title>
<style>body{font-family:Arial,sans-serif;max-width:560px;margin:40px auto;padding:0 16px;line-height:1.5}button{background:#d32f2f;color:#fff;border:0;border-radius:6px;padding:12px 40px;font-size:1.2em}</style>
</head><body>
<h1>Web page files missing</h1>
<p>The web page files are missing, or the filesystem could not be mounted. The rotator itself is running: rotctl, serial, safety and wind stow work as normal.</p>
<p><button onclick="stp()">STOP</button> <span id="m"></span></p>
<p>Upload index.html, script.js, styles.css and Logo-Circle-Cream.png on the <a href="/ota">update page</a>, then reload this page.</p>
<script>function stp(){var m=document.getElementById('m');fetch('/stopMotors',{method:'POST'}).then(function(r){m.textContent=r.ok?'Stop sent':'Stop failed ('+r.status+')'},function(){m.textContent='No reply'})}</script>
</body></html>
)rawliteral";

void WebServerManager::sendFallbackPage() {
    server->sendHeader("Cache-Control", "no-store");
    server->send_P(200, "text/html", FALLBACK_PAGE);
}

// After an upload: false only when the file is missing or its size on the device
// differs from what was written. If the file mutex is busy the check is skipped
// (WARN) and the upload counts as good.
bool WebServerManager::verifyUploadedFile(const String& filename, size_t expectedSize) {
    if (!StorageStatus::fsMounted()) return false;   // only reached after a write, so mounted
    if (xSemaphoreTake(_fileMutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        _logger.warn("File verification - " + filename + " could not be verified (file system busy)");
        return true;
    }
    bool ok = false;
    File verifyFile = LittleFS.open("/" + filename, "r");
    if (verifyFile) {
        size_t fileSize = verifyFile.size();
        verifyFile.close();
        _logger.debug("File verification - size on disk: " + String(fileSize) + " bytes");
        if (fileSize != expectedSize) {
            _logger.warn("File size mismatch - expected " + String(expectedSize) + ", got " + String(fileSize));
        } else {
            ok = true;
        }
    } else {
        _logger.warn("File verification - " + filename + " not found after upload");
    }
    xSemaphoreGive(_fileMutex);
    return ok;
}

String WebServerManager::generateOTAUploadHTML() {
    String html = "<!DOCTYPE html><html><head><title>OTA Update</title>";
    html += "<style>body{font-family:Arial;margin:40px;text-align:center;}";
    html += ".upload-box{border:2px dashed #ccc;padding:40px;margin:20px auto;max-width:600px;}";
    html += ".upload-section{margin:30px 0;padding:20px;border:1px solid #ddd;border-radius:5px;}";
    html += "input[type=file]{margin:20px;}";
    html += "button{background:#4CAF50;color:white;padding:10px 20px;border:none;border-radius:5px;cursor:pointer;font-size:16px;margin:5px;}";
    html += "button:hover{background:#45a049;}";
    html += ".firmware-btn{background:#ff9800;}";
    html += ".firmware-btn:hover{background:#f57c00;}";
    html += ".warning{color:#d32f2f;font-weight:bold;margin:10px 0;}";
    html += ".progress-container{margin:20px 0;display:none;}";
    html += ".progress-bar{width:100%;height:30px;background-color:#f0f0f0;border-radius:15px;overflow:hidden;border:1px solid #ddd;}";
    html += ".progress-fill{height:100%;background:linear-gradient(90deg,#4CAF50 0%,#45a049 100%);width:0%;transition:width 0.3s ease;border-radius:15px;position:relative;}";
    html += ".progress-text{position:absolute;width:100%;text-align:center;line-height:30px;color:white;font-weight:bold;font-size:14px;}";
    html += ".upload-status{margin:10px 0;font-weight:bold;}";
    html += ".status-uploading{color:#ff9800;}";
    html += ".status-success{color:#4CAF50;}";
    html += ".status-error{color:#d32f2f;}";
    html += "</style>";
    
    html += generateUploadJavaScript();
    
    html += "</head><body>";
    html += "<h1>OTA Update</h1>";
    
    // Firmware Update Section
    html += "<div class='upload-section'>";
    html += "<h2>Firmware Update</h2>";
    html += "<p>Upload discovery_drive.ino.bin to update the ESP32 firmware</p>";
    html += "<div class='warning'>Device will restart after firmware update</div>";
    html += "<div class='upload-box'>";
    html += "<form id='firmwareForm' onsubmit='return uploadFile(\"firmwareForm\", \"/firmware\", false);'>";
    html += "<input type='file' name='firmware' accept='.bin' required>";
    html += generateProgressBarHTML();
    html += "<br><button type='submit' class='firmware-btn'>Upload Firmware</button>";
    html += "</form></div></div>";
    
    // File Update Section
    html += "<div class='upload-section'>";
    html += "<h2>Web Assets Update</h2>";
    html += "<p>Upload individual files to update web interface</p>";
    html += "<p><strong>Allowed files:</strong> index.html, script.js, styles.css, Logo-Circle-Cream.png</p>";
    html += "<div class='upload-box'>";
    html += "<form id='fileForm' onsubmit='return uploadFile(\"fileForm\", \"/fileupdate\", true);'>";
    html += "<input type='file' name='webfile' accept='.html,.css,.js,.png' required>";
    html += generateProgressBarHTML();
    html += "<br><button type='submit'>Upload File</button>";
    html += "</form></div></div>";
    
    html += "<p><strong>Note:</strong> Maximum file size is 3MB per upload.</p>";
    html += "<p><a href='/'>Back to Main Page</a></p>";
    html += "</body></html>";
    
    return html;
}

String WebServerManager::generateUploadJavaScript() {
    return "<script>"
           "function uploadFile(formId, url, isRegular) {"
           "  var form = document.getElementById(formId);"
           "  var fileInput = form.querySelector('input[type=file]');"
           "  var progressContainer = form.querySelector('.progress-container');"
           "  var progressFill = form.querySelector('.progress-fill');"
           "  var progressText = form.querySelector('.progress-text');"
           "  var statusDiv = form.querySelector('.upload-status');"
           "  var submitBtn = form.querySelector('button[type=submit]');"
           "  "
           "  if (!fileInput.files[0]) {"
           "    alert('Please select a file');"
           "    return false;"
           "  }"
           "  "
           "  var file = fileInput.files[0];"
           "  var maxSize = 3 * 1024 * 1024;"
           "  "
           "  if (file.size > maxSize) {"
           "    alert('File too large. Maximum size is 3MB.');"
           "    return false;"
           "  }"
           "  "
           "  if (isRegular) {"
           "    var allowed = ['index.html','script.js','styles.css','Logo-Circle-Cream.png'];"
           "    if (allowed.indexOf(file.name) === -1) {"
           "      alert('Invalid filename: ' + file.name + '. Allowed: ' + allowed.join(', '));"
           "      return false;"
           "    }"
           "  } else {"
           "    if (file.name !== 'discovery_drive.ino.bin') {"
           "      alert('Invalid filename: ' + file.name + '. Please upload discovery_drive.ino.bin');"
           "      return false;"
           "    }"
           "  }"
           "  "
           "  progressContainer.style.display = 'block';"
           "  statusDiv.innerHTML = 'Uploading...';"
           "  statusDiv.className = 'upload-status status-uploading';"
           "  submitBtn.disabled = true;"
           "  submitBtn.innerHTML = 'Uploading...';"
           "  "
           "  var formData = new FormData(form);"
           "  var xhr = new XMLHttpRequest();"
           "  "
           "  xhr.upload.addEventListener('progress', function(e) {"
           "    if (e.lengthComputable) {"
           "      var percentComplete = (e.loaded / e.total) * 100;"
           "      progressFill.style.width = percentComplete + '%';"
           "      progressText.innerHTML = Math.round(percentComplete) + '%';"
           "      var mbLoaded = (e.loaded / 1024 / 1024).toFixed(1);"
           "      var mbTotal = (e.total / 1024 / 1024).toFixed(1);"
           "      statusDiv.innerHTML = 'Uploading: ' + mbLoaded + ' / ' + mbTotal + ' MB';"
           "    }"
           "  });"
           "  "
           "  xhr.onload = function() {"
           "    if (xhr.status === 200) {"
           "      progressFill.style.width = '100%';"
           "      progressText.innerHTML = '100%';"
           "      statusDiv.innerHTML = 'Upload successful!';"
           "      statusDiv.className = 'upload-status status-success';"
           "      "
           "      if (!isRegular) {"
           "        statusDiv.innerHTML = 'Firmware update successful! Restarting device...';"
           "        setTimeout(function() { window.location.href = '/'; }, 5000);"
           "      } else {"
           "        setTimeout(function() { window.location.href = '/ota'; }, 2000);"
           "      }"
           "    } else {"
           "      var m = 'Upload failed. Please try again.';"
           "      try {"
           "        var e = new DOMParser().parseFromString(xhr.responseText, 'text/html').querySelector('.error');"
           "        if (e && e.textContent) m = 'Upload failed: ' + e.textContent;"
           "      } catch (x) {}"
           "      statusDiv.textContent = m;"
           "      statusDiv.className = 'upload-status status-error';"
           "      submitBtn.disabled = false;"
           "      submitBtn.innerHTML = isRegular ? 'Upload File' : 'Upload Firmware';"
           "    }"
           "  };"
           "  "
           "  xhr.onerror = function() {"
           "    statusDiv.innerHTML = 'Upload failed. Please check your connection.';"
           "    statusDiv.className = 'upload-status status-error';"
           "    submitBtn.disabled = false;"
           "    submitBtn.innerHTML = isRegular ? 'Upload File' : 'Upload Firmware';"
           "  };"
           "  "
           "  xhr.open('POST', isRegular ? url + '?size=' + file.size : url);"
           "  xhr.send(formData);"
           "  return false;"
           "}"
           "</script>";
}

String WebServerManager::generateProgressBarHTML() {
    return "<div class='progress-container'>"
           "<div class='progress-bar'>"
           "<div class='progress-fill'>"
           "<div class='progress-text'>0%</div>"
           "</div></div>"
           "<div class='upload-status'></div>"
           "</div>";
}

// =============================================================================
// AUTHENTICATION METHODS
// =============================================================================

bool WebServerManager::setLoginUser(const char* loginUser) {
    if (_loginUserMutex != NULL && xSemaphoreTake(_loginUserMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        safeCopy(_loginUser, loginUser, sizeof(_loginUser));
        xSemaphoreGive(_loginUserMutex);
        return true;
    }
    return false;
}

bool WebServerManager::setLoginPassword(const char* loginPassword) {
    if (_loginUserMutex != NULL && xSemaphoreTake(_loginUserMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        safeCopy(_loginPassword, loginPassword, sizeof(_loginPassword));
        xSemaphoreGive(_loginUserMutex);
        return true;
    }
    return false;
}

