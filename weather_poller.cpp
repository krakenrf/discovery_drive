/*
 * Firmware for the discovery-drive satellite dish rotator.
 * Weather Poller - Poll the WeatherAPI.com API for wind data and forecasts.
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

#include "weather_poller.h"
#include <esp_heap_caps.h>

// ArduinoJson allocator that counts the heap held by the documents it serves
// (JsonDocument::memoryUsage() always returns 0 in ArduinoJson 7) and refuses
// to grow past a limit, which the parser reports as NoMemory. Lives on the
// weather task's stack for one poll only.
class CountingJsonAllocator : public ArduinoJson::Allocator {
    size_t _limit;
    size_t _inUse = 0;
    size_t _peak = 0;
    void track(void* p) {
        _inUse += heap_caps_get_allocated_size(p);
        if (_inUse > _peak) _peak = _inUse;
    }
public:
    explicit CountingJsonAllocator(size_t limit) : _limit(limit) {}
    void* allocate(size_t size) override {
        if (_inUse + size > _limit) return nullptr;
        void* p = malloc(size);
        if (p != nullptr) track(p);
        return p;
    }
    void deallocate(void* ptr) override {
        if (ptr != nullptr) _inUse -= heap_caps_get_allocated_size(ptr);
        free(ptr);
    }
    void* reallocate(void* ptr, size_t newSize) override {
        size_t oldSize = (ptr != nullptr) ? heap_caps_get_allocated_size(ptr) : 0;
        if (newSize > oldSize && _inUse - oldSize + newSize > _limit) return nullptr;
        void* p = realloc(ptr, newSize);
        if (p != nullptr || newSize == 0) _inUse -= oldSize;  // size 0 frees the block
        if (p != nullptr) track(p);
        return p;
    }
    size_t inUse() const { return _inUse; }
    size_t peak() const { return _peak; }
};

// Copy a URL for logging with the value of its key= parameter replaced by ***
static void maskApiKey(const char* url, char* out, size_t outSize) {
    const char* key = strstr(url, "key=");
    if (key == nullptr) {
        snprintf(out, outSize, "%s", url);
        return;
    }
    const char* rest = strchr(key, '&');  // the parameters after the key, if any
    snprintf(out, outSize, "%.*s***%s", (int)(key + 4 - url), url, rest ? rest : "");
}

// The API host (plain HTTP, port 80) and the size of the request target
// buffer ("/v1/forecast.json?key=..." is at most ~135 bytes)
static const char WEATHER_API_HOST[] = "api.weatherapi.com";
static constexpr size_t WEATHER_PATH_SIZE = 192;

// Non-blocking reader for the reply: the status line and headers are read
// through it, then the body, as an ArduinoJson reader (any class with
// read()/readBytes() works). It reads the client in small chunks and ends the
// input (read() returns -1) when:
//  - the peer has closed and everything it sent has been consumed. A read that
//    returns 0 means nothing is buffered locally or in the socket; connected()
//    then peeks the socket, so data that arrived meanwhile keeps it "connected"
//    and is read on the next pass - nothing sent before the close is lost;
//  - no data has arrived for stallMs;
//  - the current phase has taken longer than totalMs.
// startPhase() sets new limits, counted from then (headers, then body); bytes
// already buffered carry over to the next phase. It yields while waiting and
// records why it stopped. Weather task stack only.
class ReplyReader {
public:
    enum StopReason { NONE = 0, CLOSED, STALLED, TOO_SLOW };

    ReplyReader(NetworkClient& client, unsigned long stallMs, unsigned long totalMs)
        : _client(client) {
        startPhase(stallMs, totalMs);
    }

    void startPhase(unsigned long stallMs, unsigned long totalMs) {
        _stallMs = stallMs;
        _totalMs = totalMs;
        _startMs = millis();
        _lastDataMs = _startMs;
        _stop = NONE;
    }

    int read() {
        if (_pos == _len && !refill()) return -1;
        return _buf[_pos++];
    }

    size_t readBytes(char* buffer, size_t length) {
        size_t n = 0;
        while (n < length) {
            if (_pos == _len && !refill()) break;
            size_t chunk = _len - _pos;
            if (chunk > length - n) chunk = length - n;
            memcpy(buffer + n, _buf + _pos, chunk);
            _pos += chunk;
            n += chunk;
        }
        return n;
    }

    StopReason stopReason() const { return _stop; }

private:
    NetworkClient& _client;
    unsigned long _stallMs;
    unsigned long _totalMs;
    unsigned long _startMs;
    unsigned long _lastDataMs;
    StopReason _stop = NONE;
    uint8_t _buf[128];
    size_t _pos = 0;
    size_t _len = 0;

    // Waits for the next chunk; false = end of input (reason in _stop)
    bool refill() {
        if (_stop != NONE) return false;
        for (;;) {
            unsigned long now = millis();
            if (now - _startMs >= _totalMs) {
                _stop = TOO_SLOW;
                return false;
            }
            int n = _client.read(_buf, sizeof(_buf));  // non-blocking
            if (n > 0) {
                _pos = 0;
                _len = (size_t)n;
                _lastDataMs = millis();
                return true;
            }
            // n < 0: socket error (the client has already stopped itself);
            // n == 0 and not connected: closed by the peer, all data consumed
            if (n < 0 || !_client.connected()) {
                _stop = CLOSED;
                return false;
            }
            if (now - _lastDataMs >= _stallMs) {
                _stop = STALLED;
                return false;
            }
            delay(2);
        }
    }
};

// "HTTP/1.1 200 OK" -> 200. False if line is not an HTTP status line.
static bool parseStatusLine(const char* line, int& status) {
    if (strncmp(line, "HTTP/", 5) != 0) return false;
    const char* p = line + 5;
    while (*p != '\0' && *p != ' ') p++;  // protocol version
    if (*p != ' ') return false;
    while (*p == ' ') p++;
    for (int i = 0; i < 3; i++) {
        if (!isdigit((unsigned char)p[i])) return false;
    }
    if (p[3] != '\0' && p[3] != ' ') return false;
    status = (p[0] - '0') * 100 + (p[1] - '0') * 10 + (p[2] - '0');
    return status >= 100;
}

// True if line is the header `name` (any case) with a value other than
// "identity": that body would need decoding, which is not done here. cut =
// only the start of the line was kept; the value is then unknown, so true.
static bool headerNeedsDecoding(const char* line, const char* name, bool cut) {
    size_t n = strlen(name);
    if (strncasecmp(line, name, n) != 0 || line[n] != ':') return false;
    if (cut) return true;
    const char* value = line + n + 1;
    while (*value == ' ' || *value == '\t') value++;
    size_t len = strlen(value);
    while (len > 0 && (value[len - 1] == ' ' || value[len - 1] == '\t')) len--;
    return len > 0 && !(len == 8 && strncasecmp(value, "identity", 8) == 0);
}

// Sends the GET request in one write. NetworkClient::write() waits at most 1 s
// per try for the socket to take data and gives up after 10 tries without
// progress, so this is bounded (~10 s); the request (~250 bytes) normally goes
// into the empty send buffer at once. The User-Agent is the generic one the
// core's HTTPClient sends.
static bool sendWeatherRequest(NetworkClient& client, const char* path) {
    char request[WEATHER_PATH_SIZE + 128];  // the fixed text below is 118 bytes
    int len = snprintf(request, sizeof(request),
                       "GET %s HTTP/1.0\r\n"
                       "Host: %s\r\n"
                       "User-Agent: ESP32HTTPClient\r\n"
                       "Connection: close\r\n"
                       "Accept-Encoding: identity\r\n"
                       "\r\n",
                       path, WEATHER_API_HOST);
    if (len <= 0 || (size_t)len >= sizeof(request)) return false;
    return client.write((const uint8_t*)request, (size_t)len) == (size_t)len;
}

// Parse filter for the forecast.json reply: every key path read by
// extractCurrentWeather(), extractForecastWeather() and the "error" check.
// Keep it in step with those functions - a field missing here reads as 0/null.
// [0] in a filter applies to every element of the array.
static void buildResponseFilter(JsonDocument& filter) {
    filter["error"] = true;  // whole object (code + message)

    JsonObject current = filter["current"].to<JsonObject>();
    current["last_updated"] = true;
    current["wind_kph"] = true;
    current["wind_degree"] = true;
    current["gust_kph"] = true;
    current["temp_c"] = true;
    current["precip_mm"] = true;
    current["humidity"] = true;
    current["condition"]["code"] = true;
    current["condition"]["text"] = true;

    JsonObject hour = filter["forecast"]["forecastday"][0]["hour"][0].to<JsonObject>();
    hour["time"] = true;
    hour["wind_kph"] = true;
    hour["wind_degree"] = true;
    hour["gust_kph"] = true;
    hour["temp_c"] = true;
    hour["precip_mm"] = true;
    hour["snow_cm"] = true;
    hour["humidity"] = true;
    hour["condition"]["code"] = true;
    hour["condition"]["text"] = true;
}

// =============================================================================
// CONSTRUCTOR AND INITIALIZATION
// =============================================================================

WeatherPoller::WeatherPoller(Preferences& prefs, Logger& logger)
    : _preferences(prefs), _logger(logger) {
}

void WeatherPoller::begin() {
    // Create mutexes for thread-safe access
    _weatherDataMutex = xSemaphoreCreateMutex();
    _apiKeyMutex = xSemaphoreCreateMutex();
    _windSafetyMutex = xSemaphoreCreateMutex();

    // Load saved configuration
    _latitude = _preferences.getFloat("weather_lat", 0.0);
    _longitude = _preferences.getFloat("weather_lon", 0.0);
    _pollingEnabled = _preferences.getBool("weather_enabled", false);
    String savedKey = _preferences.getString("weather_api_key", "");
    safeCopy(_apiKey, savedKey.c_str(), sizeof(_apiKey));
    
    // Load sun/moon display preference
    _showSunMoon = _preferences.getBool("showSunMoon", true);

    // Load unit display preference
    _useImperial = _preferences.getBool("useImperial", false);

    // Load wind safety configuration
    _windSafetyEnabled = _preferences.getBool("wind_safety_en", false);
    _windSpeedThreshold = _preferences.getFloat("wind_speed_thr", 50.0);
    _windGustThreshold = _preferences.getFloat("wind_gust_thr", 60.0);
    _windBasedHomeEnabled = _preferences.getBool("wind_based_home", false);
    int stowOffset = _preferences.getInt("wind_stow_off", DEFAULT_WIND_STOW_OFFSET);
    if (stowOffset < 0 || stowOffset > 359) {
        _logger.warn("Stored wind stow direction offset " + String(stowOffset) + " deg is outside 0..359 - using " +
                     String(DEFAULT_WIND_STOW_OFFSET) + " deg");
        stowOffset = DEFAULT_WIND_STOW_OFFSET;
    }
    _windStowOffset = stowOffset;
    
    // Initialize weather data
    clearWeatherData();
    
    String configStatus = "Weather poller initialized - ";
    if (isFullyConfigured()) {
        configStatus += "Fully configured (Location: " + String(_latitude.load(), 6) + ", " + 
                       String(_longitude.load(), 6) + ", API key: SET)";
        
        // Force immediate update on first boot if fully configured
        if (_pollingEnabled) {
            _forceUpdate = true;
            _logger.info("Weather system configured - will fetch data immediately");
        }
    } else if (isLocationConfigured() && !isApiKeyConfigured()) {
        configStatus += "Location set but API key missing";
    } else if (!isLocationConfigured() && isApiKeyConfigured()) {
        configStatus += "API key set but location missing";
    } else {
        configStatus += "Not configured (missing location and API key)";
    }
    
    _logger.info(configStatus);
    
    // Log wind safety configuration
    if (_windSafetyEnabled) {
        _logger.info("Wind safety enabled - Speed threshold: " + String(_windSpeedThreshold.load(), 1) + 
                    " km/h, Gust threshold: " + String(_windGustThreshold.load(), 1) + " km/h");
    }
}

// =============================================================================
// CORE FUNCTIONALITY
// =============================================================================

void WeatherPoller::runWeatherLoop(bool wifiConnected) {
    // Poll when due, then (on every call, whether or not a poll was due or
    // possible) re-check wind safety against the age of the data we have
    if (shouldPollWeather()) {
        pollAndUpdate(wifiConnected);
    }
    evaluateWindSafety();
}

void WeatherPoller::pollAndUpdate(bool wifiConnected) {
    if (!wifiConnected) {
        setErrorState("WiFi disconnected");
        return;
    }
    
    if (!isFullyConfigured()) {
        if (!isLocationConfigured()) {
            setErrorState("Location not configured");
        } else if (!isApiKeyConfigured()) {
            setErrorState("API key not configured");
        } else {
            setErrorState("Configuration incomplete");
        }
        return;
    }
    
    // Attempt to poll weather data (0 is kept to mean "never attempted")
    if (_lastPollTime.load() == 0) {
        _logger.debug("First weather poll attempt after boot");
    }
    unsigned long pollStart = millis();
    _lastPollTime = (pollStart == 0) ? 1 : pollStart;

    if (pollWeatherData()) {
        _lastSuccessTime = millis();
        _lastLoggedError[0] = '\0';   // the next failure is logged at once
        updateWindSafetyStatus(true); // Update wind safety after successful poll
        _lastWindEvalMs = millis();   // the periodic check need not repeat it now
        _logger.info("Weather data updated successfully (free heap: " + String(ESP.getFreeHeap()) + ")");
    } else {
        _logger.warn("Failed to update weather data (free heap: " + String(ESP.getFreeHeap()) + ")");
    }
    
    _forceUpdate = false;
}

bool WeatherPoller::shouldPollWeather() {
    if (!_pollingEnabled) {
        return false;
    }
    
    // Force update requested
    if (_forceUpdate) {
        return true;
    }
    
    unsigned long lastPoll = _lastPollTime.load();
    unsigned long lastSuccess = _lastSuccessTime.load();
    unsigned long currentTime = millis();

    // Very first attempt - wait 5 seconds after boot for the system to settle
    // (the WiFi/config checks in pollAndUpdate() keep this firing until a
    // real attempt is made, so the fetch starts as soon as they pass)
    if (lastPoll == 0) {
        return currentTime >= FIRST_POLL_DELAY_MS;
    }

    unsigned long timeSinceLastPoll = currentTime - lastPoll;

    // Regular interval polling
    if (timeSinceLastPoll >= POLL_INTERVAL_MS) {
        return true;
    }

    // Retry a failed fetch every RETRY_INTERVAL_MS, including before the first success
    bool fetchOverdue = (lastSuccess == 0) || (currentTime - lastSuccess >= POLL_INTERVAL_MS);
    if (fetchOverdue && timeSinceLastPoll >= RETRY_INTERVAL_MS) {
        return true;
    }

    return false;
}

// One fetch: a plain HTTP/1.0 GET written by hand (no HTTPClient, whose header
// read restarts its timeout on every line and grows each line in a String
// without limit), with a limit on every phase. Worst case, all on the weather
// task:
//  - DNS lookup (inside connect()): bounded by lwIP, 4 tries per DNS server
//    over about 7 s, up to 3 servers: ~21 s. Twice that (~42 s) if the
//    interface has a global IPv6 address (an IPv6-only lookup goes first);
//  - TCP connect: HTTP_CONNECT_TIMEOUT_MS (15 s);
//  - request: one write, at most ~10 s (see sendWeatherRequest());
//  - status line + headers: WEATHER_HEADER_TOTAL_MS (10 s);
//  - body: WEATHER_REPLY_TOTAL_MS (15 s), counted from the end of the headers.
// About 71 s in all (~92 s with a global IPv6 address).
bool WeatherPoller::pollWeatherData() {
    char path[WEATHER_PATH_SIZE];  // request target, API key included
    if (!buildApiPath(path, sizeof(path))) {
        setErrorState("Failed to build API URL");
        return false;
    }

    // Log the URL with the API key masked (the real path buffer is left alone)
    {
        char logUrl[256];
        int prefix = snprintf(logUrl, sizeof(logUrl), "http://%s", WEATHER_API_HOST);
        maskApiKey(path, logUrl + prefix, sizeof(logUrl) - prefix);
        _logger.debug("Polling weather API: " + String(logUrl));
    }

    bool success = false;

    // A fresh client for each request (no stale sockets); every exit below
    // stops it
    WiFiClient client;

    if (!client.connect(WEATHER_API_HOST, 80, HTTP_CONNECT_TIMEOUT_MS)) {
        client.stop();
        setErrorState("Connection failed");
        return false;
    }

    if (!sendWeatherRequest(client, path)) {
        client.stop();
        setErrorState("Request send failed");
        return false;
    }

    // The status line and headers, then the body, go through one reader, so
    // body bytes already read with the headers reach the parser
    ReplyReader reply(client, WEATHER_HEADER_STALL_MS, WEATHER_HEADER_TOTAL_MS);
    int httpResponseCode = 0;
    const char* headerError = readReplyHeaders(reply, httpResponseCode);
    if (headerError != nullptr) {
        client.stop();
        setErrorState(headerError);
        return false;
    }

    if (httpResponseCode == 200) {
        // Stream-parse the reply, keeping only the fields the extract helpers
        // read, so the size of the full reply does not matter. The filtered
        // document holds ~50 forecast hours (roughly 10-15 KB of heap).
        CountingJsonAllocator jsonAlloc(JSON_HEAP_LIMIT);
        JsonDocument filter(&jsonAlloc);
        buildResponseFilter(filter);
        JsonDocument doc(&jsonAlloc);

        // The body has its own limits, counted from here: the input ends at
        // once when the peer has closed, after WEATHER_REPLY_STALL_MS without
        // data, or when the body takes over WEATHER_REPLY_TOTAL_MS. A complete
        // reply parses fine: the parser stops at the end of the JSON document.
        reply.startPhase(WEATHER_REPLY_STALL_MS, WEATHER_REPLY_TOTAL_MS);

        uint32_t heapBefore = ESP.getFreeHeap();
        DeserializationError error = deserializeJson(doc, reply, DeserializationOption::Filter(filter));
        uint32_t heapAfterParse = ESP.getFreeHeap();

        // Done reading - close the connection and free the filter before extracting
        client.stop();
        filter.clear();

        _logger.debug("Weather API reply parsed: JSON heap " + String(jsonAlloc.inUse()) +
                      " bytes (peak " + String(jsonAlloc.peak()) + "), free heap " +
                      String(heapBefore) + " before parse, " + String(heapAfterParse) + " after, " +
                      String(ESP.getFreeHeap()) + " now (largest block " + String(ESP.getMaxAllocHeap()) + ")");

        if (error) {
            char errBuf[128];
            if (error == DeserializationError::IncompleteInput ||
                error == DeserializationError::EmptyInput) {
                // The input ended early - say why the reader stopped
                switch (reply.stopReason()) {
                    case ReplyReader::STALLED:
                        snprintf(errBuf, sizeof(errBuf), "Reply stalled (no data for %lu s)",
                                 WEATHER_REPLY_STALL_MS / 1000);
                        break;
                    case ReplyReader::TOO_SLOW:
                        snprintf(errBuf, sizeof(errBuf), "Reply too slow (over %lu s)",
                                 WEATHER_REPLY_TOTAL_MS / 1000);
                        break;
                    default:  // CLOSED (or no reason recorded)
                        snprintf(errBuf, sizeof(errBuf), "Reply cut off (connection closed early)");
                        break;
                }
            } else if (error == DeserializationError::NoMemory) {
                snprintf(errBuf, sizeof(errBuf), "JSON parse error: reply too large for JSON buffer");
            } else {
                snprintf(errBuf, sizeof(errBuf), "JSON parse error: %s", error.c_str());
            }
            setErrorState(errBuf);
        } else {
            if (doc.containsKey("error")) {
                char errBuf[128];
                const char* apiError = doc["error"]["message"].as<const char*>();
                snprintf(errBuf, sizeof(errBuf), "API error: %s", apiError ? apiError : "unknown");
                setErrorState(errBuf);
            } else {
                bool currentOk = extractCurrentWeather(doc);
                bool forecastOk = extractForecastWeather(doc);

                if (currentOk || forecastOk) {
                    if (_weatherDataMutex != NULL && xSemaphoreTake(_weatherDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                        _weatherData.dataValid = true;
                        _weatherData.errorMessage[0] = '\0';
                        xSemaphoreGive(_weatherDataMutex);
                    }
                    success = true;
                } else {
                    setErrorState("Failed to extract weather data");
                }
            }
        }
    } else {
        client.stop();

        // The detail lines follow setErrorState()'s once-per-10-min rule.
        // Redirects (3xx) are not followed - an "HTTP error" like any other.
        if (httpResponseCode == 401) {
            if (setErrorState("Invalid API key")) {
                _logger.error("WeatherAPI authentication failed - check API key");
            }
        } else if (httpResponseCode == 403) {
            if (setErrorState("API key quota exceeded")) {
                _logger.error("WeatherAPI quota exceeded");
            }
        } else {
            char errBuf[64];
            snprintf(errBuf, sizeof(errBuf), "HTTP error: %d", httpResponseCode);
            if (setErrorState(errBuf)) {
                _logger.error("WeatherAPI HTTP error: " + String(httpResponseCode));
            }
        }
    }

    return success;
}

// Reads the status line and the header lines up to the blank line that ends
// them, through reader (its limits set by the caller). Only the first
// WEATHER_HEADER_LINE_MAX bytes of a line are kept in a fixed buffer; the rest
// of a longer header line is read and skipped, so one long header (a CDN can
// add one at any time) does not fail the fetch. An over-long status line is
// "Malformed reply", and more than WEATHER_HEADER_BYTES_MAX bytes in all (every
// byte counts, skipped or not) is an error. Header values are not used, except
// that a reply that would need decoding (Transfer-Encoding or Content-Encoding
// other than identity, or one of those two cut short) is refused.
// Returns nullptr with the HTTP status in status, or the error text for
// setErrorState(). Weather task only.
const char* WeatherPoller::readReplyHeaders(ReplyReader& reader, int& status) {
    char line[WEATHER_HEADER_LINE_MAX + 1];
    size_t len = 0;           // bytes kept in line
    size_t lineBytes = 0;     // bytes of this line before its LF, kept or skipped
    int prev = -1;            // the byte before the LF
    size_t total = 0;         // bytes read so far, line endings included
    bool statusLine = true;
    status = 0;

    for (;;) {
        int c = reader.read();
        if (c < 0) {
            bool closed = (reader.stopReason() == ReplyReader::CLOSED);
            if (total == 0) {
                return closed ? "No reply (connection closed)" : "No reply (headers timed out)";
            }
            return closed ? "Reply cut off (connection closed in headers)" : "Reply headers too slow";
        }
        if (++total > WEATHER_HEADER_BYTES_MAX) {
            return "Reply headers too large";
        }
        if (c != '\n') {
            if (len < WEATHER_HEADER_LINE_MAX) {
                line[len++] = (char)c;
            }
            lineBytes++;
            prev = c;
            continue;
        }
        bool crlf = (prev == '\r');
        if (crlf && len == lineBytes) len--;               // the CR was kept: drop it
        bool cut = (lineBytes - (crlf ? 1 : 0)) > len;      // part of the line was skipped
        line[len] = '\0';

        if (statusLine) {
            if (cut || !parseStatusLine(line, status)) {
                return "Malformed reply";
            }
            statusLine = false;
        } else if (len == 0) {
            return nullptr;  // blank line: end of the headers
        } else if (headerNeedsDecoding(line, "Transfer-Encoding", cut) ||
                   headerNeedsDecoding(line, "Content-Encoding", cut)) {
            return "Unsupported reply encoding";
        }
        len = 0;
        lineBytes = 0;
        prev = -1;
    }
}


// =============================================================================
// WIND SAFETY METHODS
// =============================================================================

// Periodic wind safety check (weather task). Runs whether or not polling is
// enabled, WiFi is up or the configuration is complete, so a decision based
// on old data cannot stand forever.
void WeatherPoller::evaluateWindSafety() {
    unsigned long now = millis();
    if (_lastWindEvalMs != 0 && now - _lastWindEvalMs < WIND_EVAL_INTERVAL_MS) {
        return;
    }
    _lastWindEvalMs = now;
    if (_lastWindEvalMs == 0) _lastWindEvalMs = 1;  // keep 0 meaning "not evaluated yet"
    updateWindSafetyStatus(false);
}

// Age of the wind data: time since the last successful fetch, or since boot
// if there has never been one
unsigned long WeatherPoller::windDataAgeMs() {
    unsigned long last = _lastSuccessTime.load();  // load before millis() so the subtraction cannot wrap
    unsigned long now = millis();
    return (last == 0) ? now : now - last;
}

int WeatherPoller::classifyWindDataAge(unsigned long ageMs) {
    if (ageMs >= WIND_DATA_EXPIRED_MS) return WIND_DATA_EXPIRED;
    if (ageMs >= WIND_DATA_STALE_MS) return WIND_DATA_STALE;
    return WIND_DATA_FRESH;
}

long WeatherPoller::getWindDataAgeS() {
    if (_lastSuccessTime.load() == 0) return -1;
    return (long)(windDataAgeMs() / 1000);
}

const char* WeatherPoller::getWindDataStateString() {
    if (!_windSafetyEnabled.load()) return "OFF";
    switch (classifyWindDataAge(windDataAgeMs())) {
        case WIND_DATA_EXPIRED: return "EXPIRED";
        case WIND_DATA_STALE:   return "STALE";
        default:                return "FRESH";
    }
}

// Log data-age transitions (weather task only; wind safety enabled)
void WeatherPoller::logWindDataState(int state, unsigned long ageMs, bool everFetched) {
    unsigned long now = millis();
    bool changed = (state != _loggedWindDataState);
    bool reminder = !changed && state == WIND_DATA_STALE &&
                    (now - _lastStaleLogMs >= WIND_DATA_STALE_LOG_INTERVAL_MS);

    if ((changed || reminder) && state == WIND_DATA_STALE) {
        if (everFetched) {
            _logger.warn("Wind data is " + String(ageMs / 60000) +
                         " min old (weather updates failing) - wind safety is using the stored forecast");
        } else {
            _logger.warn("No weather data since boot (" + String(ageMs / 60000) +
                         " min) - wind safety cannot check the wind");
        }
        _lastStaleLogMs = now;
    } else if (changed && state == WIND_DATA_EXPIRED) {
        _logger.warn("No weather data for " + String(ageMs / 60000) + " min - wind unknown, wind stow required");
    } else if (changed && state == WIND_DATA_FRESH &&
               (_loggedWindDataState == WIND_DATA_STALE || _loggedWindDataState == WIND_DATA_EXPIRED)) {
        _logger.info("Wind data is fresh again - wind safety is using live conditions");
    }
    _loggedWindDataState = state;
}

void WeatherPoller::updateWindSafetyStatus(bool afterPoll) {
    if (!_windSafetyEnabled) {
        setEmergencyStowState(false, "");
        _loggedWindDataState = WIND_DATA_OFF;
        return;
    }

    unsigned long ageMs = windDataAgeMs();
    bool everFetched = (_lastSuccessTime.load() != 0);
    int state = classifyWindDataAge(ageMs);
    logWindDataState(state, ageMs, everFetched);

    if (state == WIND_DATA_EXPIRED) {
        applyExpiredWindData();
        return;
    }
    if (state == WIND_DATA_STALE) {
        if (everFetched) applyStaleWindData(ageMs);
        return;
    }

    // FRESH
    if (!isDataValid()) {
        // Waiting for the first fetch is normal; data cleared since (polling
        // disabled, location or key changed) is worth one line
        if (everFetched && !_noDataLogged) {
            _logger.warn("Cannot update wind safety - no valid weather data");
            _noDataLogged = true;
        }
        return;
    }
    _noDataLogged = false;

    bool currentConditionsTriggered = checkCurrentWindConditions(afterPoll);
    bool forecastConditionsTriggered = checkForecastWindConditions(afterPoll);
    
    if (currentConditionsTriggered || forecastConditionsTriggered) {
        const char* reason;
        if (currentConditionsTriggered && forecastConditionsTriggered) {
            reason = "Current and forecast wind conditions exceed thresholds";
        } else if (currentConditionsTriggered) {
            reason = "Current wind conditions exceed thresholds";
        } else {
            reason = "Forecast wind conditions exceed thresholds";
        }

        setEmergencyStowState(true, reason);
    } else {
        // SIMPLIFIED: No hysteresis - deactivate immediately when conditions improve
        setEmergencyStowState(false, "");
    }
}


// Stored data is STALE: the stow can only be added, never cleared. Forecast
// index i was "next hour + i" at fetch time, and hour boundaries are not
// aligned with the fetch, so with j = whole hours since the fetch the hours
// that can be "now" or "next" are indices j-1, j and j+1 (clipped to 0..2).
void WeatherPoller::applyStaleWindData(unsigned long ageMs) {
    if (getWindSafetyData().emergencyStowActive) return;  // an active stow stays as it is

    WeatherData data = getWeatherData();
    if (!data.dataValid) return;  // stored data cleared: nothing to go on

    float speedThreshold = _windSpeedThreshold.load();
    float gustThreshold = _windGustThreshold.load();
    int j = (int)(ageMs / HOUR_MS);
    int first = max(0, j - 1);
    int last = min(2, j + 1);
    for (int i = first; i <= last; i++) {
        if (data.forecastTimes[i][0] == '\0') continue;  // no entry
        if (data.forecastWindSpeed[i] > speedThreshold || data.forecastWindGust[i] > gustThreshold) {
            _logger.info("Stored forecast for " + String(data.forecastTimes[i]) + " exceeds thresholds - Speed: " +
                         String(data.forecastWindSpeed[i], 1) + " km/h (limit: " + String(speedThreshold, 1) +
                         "), Gust: " + String(data.forecastWindGust[i], 1) + " km/h (limit: " +
                         String(gustThreshold, 1) + ")");
            char reason[64];
            snprintf(reason, sizeof(reason), "Weather data %lu min old - forecast wind exceeds thresholds",
                     ageMs / 60000UL);
            setEmergencyStowState(true, reason, true,
                                  calculateOptimalStowDirection(data.forecastWindDirection[i]));
            return;
        }
    }
}

// Stored data is EXPIRED: wind unknown -> stow. An already active stow keeps
// its reason and direction. Direction: the most recent one we have (last
// forecast entry, else the current conditions); none if there is no data.
void WeatherPoller::applyExpiredWindData() {
    if (getWindSafetyData().emergencyStowActive) return;

    WeatherData data = getWeatherData();
    bool directionValid = false;
    float windDirection = 0.0f;
    if (data.dataValid) {
        for (int i = 2; i >= 0; i--) {
            if (data.forecastTimes[i][0] != '\0') {
                windDirection = data.forecastWindDirection[i];
                directionValid = true;
                break;
            }
        }
        if (!directionValid && data.currentTime[0] != '\0') {
            windDirection = data.currentWindDirection;
            directionValid = true;
        }
    }

    char reason[64];
    snprintf(reason, sizeof(reason), "No weather data for %lu h - wind unknown", WIND_DATA_EXPIRED_MS / HOUR_MS);
    setEmergencyStowState(true, reason, directionValid,
                          directionValid ? calculateOptimalStowDirection(windDirection) : 0.0f);
}

bool WeatherPoller::checkCurrentWindConditions(bool logDetails) {
    WeatherData data = getWeatherData();

    float speedThreshold = _windSpeedThreshold.load();
    float gustThreshold = _windGustThreshold.load();

    bool speedExceeded = data.currentWindSpeed > speedThreshold;
    bool gustExceeded = data.currentWindGust > gustThreshold;

    if (speedExceeded || gustExceeded) {
        if (logDetails) _logger.info("Current wind conditions exceed thresholds - Speed: " + 
                    String(data.currentWindSpeed, 1) + " km/h (limit: " + String(speedThreshold, 1) + 
                    "), Gust: " + String(data.currentWindGust, 1) + " km/h (limit: " + String(gustThreshold, 1) + ")");
        return true;
    }
    
    return false;
}

bool WeatherPoller::checkForecastWindConditions(bool logDetails) {
    WeatherData data = getWeatherData();

    float speedThreshold = _windSpeedThreshold.load();
    float gustThreshold = _windGustThreshold.load();

    // Check next hour forecast (index 0)
    if (data.forecastWindSpeed[0] > speedThreshold || data.forecastWindGust[0] > gustThreshold) {
        if (logDetails) _logger.info("Next hour forecast exceeds thresholds - Speed: " + 
                    String(data.forecastWindSpeed[0], 1) + " km/h (limit: " + String(speedThreshold, 1) + 
                    "), Gust: " + String(data.forecastWindGust[0], 1) + " km/h (limit: " + String(gustThreshold, 1) + ")");
        return true;
    }
    
    return false;
}

void WeatherPoller::setEmergencyStowState(bool active, const char* reason) {
    // FIXED: Get weather data BEFORE taking _windSafetyMutex to avoid nested locking.
    // This eliminates potential deadlock if another thread acquires these mutexes
    // in reverse order (_weatherDataMutex -> _windSafetyMutex).
    float stowDirection = 0.0;
    if (active) {
        WeatherData data = getWeatherData();  // Takes and releases _weatherDataMutex
        stowDirection = calculateOptimalStowDirection(data.currentWindDirection);
    }
    setEmergencyStowState(active, reason, true, stowDirection);
}

// Takes only _windSafetyMutex: callers fetch any weather data beforehand
void WeatherPoller::setEmergencyStowState(bool active, const char* reason, bool directionValid, float stowDirection) {
    if (_windSafetyMutex != NULL && xSemaphoreTake(_windSafetyMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        bool wasActive = _windSafetyData.emergencyStowActive;

        _windSafetyData.emergencyStowActive = active;
        safeCopy(_windSafetyData.stowReason, reason, sizeof(_windSafetyData.stowReason));

        if (active) {
            _windSafetyData.currentStowDirection = directionValid ? stowDirection : 0.0f;
            _windSafetyData.stowDirectionValid = directionValid;

            if (!wasActive) {
                _logger.warn("EMERGENCY WIND STOW ACTIVATED: " + String(reason) +
                           (directionValid ? " - Stow direction: " + String(stowDirection, 1) + "°"
                                           : String(" - wind direction unknown, AZ holds its current position")));
            }
        } else {
            if (wasActive) {
                _logger.info("Emergency wind stow deactivated - conditions have improved");
            }
            _windSafetyData.currentStowDirection = 0.0;
            _windSafetyData.stowDirectionValid = true;
        }
        
        xSemaphoreGive(_windSafetyMutex);
    }
}


// Stow / wind-based home azimuth for a wind direction (WeatherAPI wind_degree: where
// the wind comes FROM), turned by the wind stow direction offset: 90 = edge-on to
// the wind (a dish, least wind load), 180 = pointing downwind (a Yagi, boom along
// the wind), 0 = pointing into the wind. Read each time a direction is calculated.
float WeatherPoller::calculateOptimalStowDirection(float windDirection) {
    return normalizeAngle(windDirection + (float)_windStowOffset.load());
}

float WeatherPoller::getWindBasedHomePosition() {
    if (!_windBasedHomeEnabled || !isDataValid()) {
        return 0.0; // Default home position
    }
    
    WeatherData data = getWeatherData();
    return calculateOptimalStowDirection(data.currentWindDirection);
}

WindSafetyData WeatherPoller::getWindSafetyData() {
    WindSafetyData data;
    
    if (_windSafetyMutex != NULL && xSemaphoreTake(_windSafetyMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        data = _windSafetyData;
        xSemaphoreGive(_windSafetyMutex);
    }
    
    return data;
}

bool WeatherPoller::shouldActivateEmergencyStow() {
    WindSafetyData safetyData = getWindSafetyData();
    return safetyData.emergencyStowActive;
}

// =============================================================================
// WIND SAFETY CONFIGURATION METHODS
// =============================================================================

void WeatherPoller::setWindSafetyEnabled(bool enabled) {
    _windSafetyEnabled = enabled;
    _preferences.putBool("wind_safety_en", enabled);
    _logger.info("Wind safety " + String(enabled ? "enabled" : "disabled"));
    
    if (!enabled) {
        setEmergencyStowState(false, "");
    }
}

bool WeatherPoller::isWindSafetyEnabled() {
    return _windSafetyEnabled.load();
}

void WeatherPoller::setWindSpeedThreshold(float threshold) {
    if (threshold > 0 && threshold <= 200) {
        _windSpeedThreshold = threshold;
        _preferences.putFloat("wind_speed_thr", threshold);
        _logger.info("Wind speed threshold set to: " + String(threshold, 1) + " km/h");
    }
}

float WeatherPoller::getWindSpeedThreshold() {
    return _windSpeedThreshold.load();
}

void WeatherPoller::setWindGustThreshold(float threshold) {
    if (threshold > 0 && threshold <= 200) {
        _windGustThreshold = threshold;
        _preferences.putFloat("wind_gust_thr", threshold);
        _logger.info("Wind gust threshold set to: " + String(threshold, 1) + " km/h");
    }
}

float WeatherPoller::getWindGustThreshold() {
    return _windGustThreshold.load();
}

void WeatherPoller::setWindBasedHomeEnabled(bool enabled) {
    _windBasedHomeEnabled = enabled;
    _preferences.putBool("wind_based_home", enabled);
    _logger.info("Wind-based home positioning " + String(enabled ? "enabled" : "disabled"));
}

bool WeatherPoller::isWindBasedHomeEnabled() {
    return _windBasedHomeEnabled.load();
}

bool WeatherPoller::setWindStowOffset(int degrees) {
    if (degrees < 0 || degrees > 359) return false;
    _windStowOffset = degrees;
    _preferences.putInt("wind_stow_off", degrees);
    _logger.info("Wind stow direction offset set to " + String(degrees) + " deg from the wind direction");
    return true;
}

int WeatherPoller::getWindStowOffset() {
    return _windStowOffset.load();
}

// =============================================================================
// DATA PROCESSING HELPERS
// =============================================================================

bool WeatherPoller::extractCurrentWeather(JsonDocument& doc) {
    if (!doc.containsKey("current")) {
        _logger.warn("No current weather data in WeatherAPI response");
        return false;
    }
    
    JsonObject current = doc["current"];
    
    if (_weatherDataMutex != NULL && xSemaphoreTake(_weatherDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        // Extract current weather values with validation
        _weatherData.currentWindSpeed = validateWindSpeed(current["wind_kph"]);
        _weatherData.currentWindDirection = validateWindDirection(current["wind_degree"]);
        _weatherData.currentWindGust = validateWindSpeed(current["gust_kph"]);

        // Extract non-wind current conditions
        // Use .as<T>() instead of | default — the | operator checks is<T>() first,
        // which fails when JSON stores an integer but we expect float (e.g. temp_c: 22 vs 22.0)
        _weatherData.currentTempC = current["temp_c"].as<float>();
        _weatherData.currentPrecipMm = current["precip_mm"].as<float>();
        _weatherData.currentHumidity = current["humidity"].as<int>();
        int condCode = current["condition"]["code"].as<int>();
        _weatherData.currentConditionCode = condCode;
        const char* condText = current["condition"]["text"];
        safeCopy(_weatherData.currentConditionText, condText, sizeof(_weatherData.currentConditionText));
        _weatherData.currentIsThunderstorm = isThunderstormCode(condCode);

        // Handle time strings
        const char* timeStr = current["last_updated"];
        if (timeStr != nullptr) {
            safeCopy(_weatherData.currentTime, timeStr, sizeof(_weatherData.currentTime));
            formatWeatherApiTime(_weatherData.currentTime, _weatherData.lastUpdateTime, sizeof(_weatherData.lastUpdateTime));
        } else {
            safeCopy(_weatherData.currentTime, "Unknown", sizeof(_weatherData.currentTime));
            safeCopy(_weatherData.lastUpdateTime, "Unknown", sizeof(_weatherData.lastUpdateTime));
        }

        xSemaphoreGive(_weatherDataMutex);
        
        _logger.debug("Current wind: " + String(_weatherData.currentWindSpeed, 1) + " km/h, " +
                     "Direction: " + String(lroundf(_weatherData.currentWindDirection)) + "°, " +
                     "Gusts: " + String(_weatherData.currentWindGust, 1) + " km/h");
        return true;
    }
    
    return false;
}

bool WeatherPoller::extractForecastWeather(JsonDocument& doc) {
    if (!doc.containsKey("forecast") || !doc["forecast"].containsKey("forecastday")) {
        _logger.warn("No forecast data in WeatherAPI response");
        return false;
    }
    
    JsonArray forecastDays = doc["forecast"]["forecastday"];
    if (forecastDays.size() == 0) {
        _logger.warn("Empty forecast array");
        return false;
    }
    
    // Get current time from the API response to find our position
    const char* currentTimeStr = "";
    if (doc.containsKey("current") && doc["current"].containsKey("last_updated")) {
        const char* timeStr = doc["current"]["last_updated"];
        if (timeStr != nullptr) {
            currentTimeStr = timeStr;
        }
    }

    // Local structure for parsing outside mutex
    struct ForecastEntry {
        char time[24];
        float windSpeed;
        float windDirection;
        float windGust;
        float tempC;
        float precipMm;
        float snowCm;
        int humidity;
        int conditionCode;
        char conditionText[64];
        bool isThunderstorm;
    };
    ForecastEntry localForecast[3];
    memset(localForecast, 0, sizeof(localForecast));
    int forecastCount = 0;

    int currentHour = getCurrentHourFromTime(currentTimeStr);
    _logger.debug("Current hour: " + String(currentHour));

    // Scan all forecast days (today + tomorrow) for the next 3 future hours
    for (size_t d = 0; d < forecastDays.size() && forecastCount < 3; d++) {
        JsonObject day = forecastDays[d];
        if (!day.containsKey("hour")) continue;
        JsonArray dayHours = day["hour"];

        for (size_t i = 0; i < dayHours.size() && forecastCount < 3; i++) {
            JsonObject hour = dayHours[i];

            const char* hourTimeStr = hour["time"];
            if (hourTimeStr == nullptr) continue;

            // For today (d==0), skip past/current hours; for tomorrow, include all
            if (d == 0) {
                int hourValue = getHourFromTimeString(hourTimeStr);
                if (hourValue <= currentHour) continue;
            }

            safeCopy(localForecast[forecastCount].time, hourTimeStr, sizeof(localForecast[forecastCount].time));
            localForecast[forecastCount].windSpeed = validateWindSpeed(hour["wind_kph"]);
            localForecast[forecastCount].windDirection = validateWindDirection(hour["wind_degree"]);
            localForecast[forecastCount].windGust = validateWindSpeed(hour["gust_kph"]);
            localForecast[forecastCount].tempC = hour["temp_c"].as<float>();
            localForecast[forecastCount].precipMm = hour["precip_mm"].as<float>();
            localForecast[forecastCount].snowCm = hour["snow_cm"].as<float>();
            localForecast[forecastCount].humidity = hour["humidity"].as<int>();
            int fc = hour["condition"]["code"].as<int>();
            localForecast[forecastCount].conditionCode = fc;
            const char* ft = hour["condition"]["text"];
            safeCopy(localForecast[forecastCount].conditionText, ft, sizeof(localForecast[forecastCount].conditionText));
            localForecast[forecastCount].isThunderstorm = isThunderstormCode(fc);

            _logger.debug("Forecast " + String(forecastCount) + ": " +
                         String(localForecast[forecastCount].time) + " - Wind: " +
                         String(localForecast[forecastCount].windSpeed, 1) + " km/h");

            forecastCount++;
        }
    }
    
    // Warn if we couldn't get enough forecast entries
    if (forecastCount < 3) {
        _logger.warn("Only got " + String(forecastCount) + " forecast entries (expected 3)");
    }
    
    // Quick atomic update of shared data
    if (_weatherDataMutex != NULL && xSemaphoreTake(_weatherDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        for (int i = 0; i < 3; i++) {
            if (i < forecastCount) {
                safeCopy(_weatherData.forecastTimes[i], localForecast[i].time, sizeof(_weatherData.forecastTimes[i]));
                _weatherData.forecastWindSpeed[i] = localForecast[i].windSpeed;
                _weatherData.forecastWindDirection[i] = localForecast[i].windDirection;
                _weatherData.forecastWindGust[i] = localForecast[i].windGust;
                _weatherData.forecastTempC[i] = localForecast[i].tempC;
                _weatherData.forecastPrecipMm[i] = localForecast[i].precipMm;
                _weatherData.forecastSnowCm[i] = localForecast[i].snowCm;
                _weatherData.forecastHumidity[i] = localForecast[i].humidity;
                _weatherData.forecastConditionCode[i] = localForecast[i].conditionCode;
                safeCopy(_weatherData.forecastConditionText[i], localForecast[i].conditionText, sizeof(_weatherData.forecastConditionText[i]));
                _weatherData.forecastIsThunderstorm[i] = localForecast[i].isThunderstorm;
            } else {
                _weatherData.forecastTimes[i][0] = '\0';
                _weatherData.forecastWindSpeed[i] = 0.0f;
                _weatherData.forecastWindDirection[i] = 0.0f;
                _weatherData.forecastWindGust[i] = 0.0f;
                _weatherData.forecastTempC[i] = 0.0f;
                _weatherData.forecastPrecipMm[i] = 0.0f;
                _weatherData.forecastSnowCm[i] = 0.0f;
                _weatherData.forecastHumidity[i] = 0;
                _weatherData.forecastConditionCode[i] = 0;
                _weatherData.forecastConditionText[i][0] = '\0';
                _weatherData.forecastIsThunderstorm[i] = false;
            }
        }
        xSemaphoreGive(_weatherDataMutex);
    } else {
        _logger.error("Failed to acquire weather data mutex");
        return false;
    }
    
    _logger.debug("Forecast extracted for next " + String(forecastCount) + " hours");
    return (forecastCount > 0);
}

void WeatherPoller::clearWeatherData() {
    if (_weatherDataMutex != NULL && xSemaphoreTake(_weatherDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        _weatherData.currentWindSpeed = 0.0;
        _weatherData.currentWindGust = 0.0;
        _weatherData.currentWindDirection = 0.0;
        _weatherData.currentTime[0] = '\0';
        safeCopy(_weatherData.lastUpdateTime, "Never", sizeof(_weatherData.lastUpdateTime));
        _weatherData.errorMessage[0] = '\0';
        _weatherData.dataValid = false;

        // Clear current non-wind fields
        _weatherData.currentTempC = 0.0;
        _weatherData.currentPrecipMm = 0.0;
        _weatherData.currentHumidity = 0;
        _weatherData.currentConditionCode = 0;
        _weatherData.currentConditionText[0] = '\0';
        _weatherData.currentIsThunderstorm = false;

        // Clear forecast arrays
        for (int i = 0; i < 3; i++) {
            _weatherData.forecastWindSpeed[i] = 0.0;
            _weatherData.forecastWindGust[i] = 0.0;
            _weatherData.forecastWindDirection[i] = 0.0;
            _weatherData.forecastTimes[i][0] = '\0';
            _weatherData.forecastTempC[i] = 0.0;
            _weatherData.forecastPrecipMm[i] = 0.0;
            _weatherData.forecastSnowCm[i] = 0.0;
            _weatherData.forecastHumidity[i] = 0;
            _weatherData.forecastConditionCode[i] = 0;
            _weatherData.forecastConditionText[i][0] = '\0';
            _weatherData.forecastIsThunderstorm[i] = false;
        }

        xSemaphoreGive(_weatherDataMutex);
    }
}

// Stores the error for the web UI every time, but logs it only when it differs
// from the last error logged or WEATHER_ERROR_REPEAT_LOG_MS has passed since.
// Called only from the weather task (pollAndUpdate / pollWeatherData), so the
// log bookkeeping needs no lock. Returns true if the error was logged.
bool WeatherPoller::setErrorState(const char* error) {
    if (_weatherDataMutex != NULL && xSemaphoreTake(_weatherDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        safeCopy(_weatherData.errorMessage, error, sizeof(_weatherData.errorMessage));
        // Keep previous data valid on transient failures so wind safety
        // continues working with stale-but-usable data.
        // Only invalidate if we never had a successful update.
        if (_lastSuccessTime == 0) {
            _weatherData.dataValid = false;
        }
        xSemaphoreGive(_weatherDataMutex);
    }

    unsigned long now = millis();
    if (strcmp(_lastLoggedError, error) == 0 && now - _lastErrorLogMs < WEATHER_ERROR_REPEAT_LOG_MS) {
        return false;
    }
    safeCopy(_lastLoggedError, error, sizeof(_lastLoggedError));
    _lastErrorLogMs = now;
    _logger.error("Weather polling error: " + String(error));
    return true;
}

// =============================================================================
// CONFIGURATION METHODS
// =============================================================================

bool WeatherPoller::setLocation(float latitude, float longitude) {
    if (!isValidCoordinate(latitude, longitude)) {
        _logger.error("Invalid coordinates: " + String(latitude, 6) + ", " + String(longitude, 6));
        return false;
    }
    
    _latitude = latitude;
    _longitude = longitude;
    
    // Save to preferences
    _preferences.putFloat("weather_lat", latitude);
    _preferences.putFloat("weather_lon", longitude);
    
    _logger.info("Weather location set to: " + String(latitude, 6) + ", " + String(longitude, 6));
    
    // Clear old data and force update if now fully configured
    if (isFullyConfigured() && _pollingEnabled) {
        clearWeatherData();
        forceUpdate();
    }
    
    return true;
}

bool WeatherPoller::setApiKey(const String& apiKey) {
    String trimmedKey = apiKey;
    trimmedKey.trim();

    if (!isValidApiKey(trimmedKey.c_str())) {
        _logger.error("Invalid API key format");
        return false;
    }

    if (_apiKeyMutex != NULL && xSemaphoreTake(_apiKeyMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        safeCopy(_apiKey, trimmedKey.c_str(), sizeof(_apiKey));
        xSemaphoreGive(_apiKeyMutex);
    }

    // Save to preferences
    _preferences.putString("weather_api_key", trimmedKey);

    _logger.info("WeatherAPI key configured");

    // Clear old data and force update if now fully configured
    if (isFullyConfigured() && _pollingEnabled) {
        clearWeatherData();
        forceUpdate();
    }

    return true;
}

float WeatherPoller::getLatitude() {
    return _latitude.load();
}

float WeatherPoller::getLongitude() {
    return _longitude.load();
}

// Copies the API key into out ("" if the key's lock cannot be taken)
void WeatherPoller::getApiKey(char* out, size_t outSize) {
    if (out == nullptr || outSize == 0) return;
    out[0] = '\0';
    if (_apiKeyMutex != NULL && xSemaphoreTake(_apiKeyMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        safeCopy(out, _apiKey, outSize);
        xSemaphoreGive(_apiKeyMutex);
    }
}

bool WeatherPoller::isLocationConfigured() {
    float lat = _latitude.load();
    float lon = _longitude.load();
    return isValidCoordinate(lat, lon);
}

bool WeatherPoller::isApiKeyConfigured() {
    char key[sizeof(_apiKey)];
    getApiKey(key, sizeof(key));
    return isValidApiKey(key);
}

bool WeatherPoller::isFullyConfigured() {
    return isLocationConfigured() && isApiKeyConfigured();
}

// =============================================================================
// DATA ACCESS METHODS
// =============================================================================

WeatherData WeatherPoller::getWeatherData() {
    WeatherData data;
    
    if (_weatherDataMutex != NULL && xSemaphoreTake(_weatherDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        data = _weatherData;
        xSemaphoreGive(_weatherDataMutex);
    }
    
    return data;
}

bool WeatherPoller::isDataValid() {
    bool valid = false;
    
    if (_weatherDataMutex != NULL && xSemaphoreTake(_weatherDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        valid = _weatherData.dataValid;
        xSemaphoreGive(_weatherDataMutex);
    }
    
    return valid;
}

// Copies the last error text into out ("" if there is none or the data's
// lock cannot be taken)
void WeatherPoller::getLastError(char* out, size_t outSize) {
    if (out == nullptr || outSize == 0) return;
    out[0] = '\0';

    if (_weatherDataMutex != NULL && xSemaphoreTake(_weatherDataMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        safeCopy(out, _weatherData.errorMessage, outSize);
        xSemaphoreGive(_weatherDataMutex);
    }
}

unsigned long WeatherPoller::getLastUpdateTime() {
    return _lastSuccessTime.load();
}

// =============================================================================
// CONTROL METHODS
// =============================================================================

void WeatherPoller::forceUpdate() {
    _forceUpdate = true;
    _logger.debug("Weather update forced");
}

bool WeatherPoller::isPollingEnabled() {
    return _pollingEnabled.load();
}

void WeatherPoller::setPollingEnabled(bool enabled) {
    _pollingEnabled = enabled;
    _preferences.putBool("weather_enabled", enabled);
    _logger.info("Weather polling " + String(enabled ? "enabled" : "disabled"));
    
    if (!enabled) {
        clearWeatherData();
        setEmergencyStowState(false, "");
    }
}

// =============================================================================
// SUN/MOON DISPLAY METHODS
// =============================================================================

void WeatherPoller::setShowSunMoon(bool enabled) {
    _showSunMoon = enabled;
    _preferences.putBool("showSunMoon", enabled);
    _logger.info("Sun/Moon compass display " + String(enabled ? "enabled" : "disabled"));
}

bool WeatherPoller::isShowSunMoon() {
    return _showSunMoon.load();
}

void WeatherPoller::setUseImperial(bool enabled) {
    _useImperial = enabled;
    _preferences.putBool("useImperial", enabled);
    _logger.info("Weather units set to " + String(enabled ? "Imperial" : "Metric"));
}

bool WeatherPoller::isUseImperial() {
    return _useImperial.load();
}

// =============================================================================
// WEATHER CONDITION HELPERS
// =============================================================================

bool WeatherPoller::isThunderstormCode(int code) {
    // WeatherAPI.com condition codes for thunderstorm-related weather
    return (code == 1087 || code == 1273 || code == 1276 || code == 1279 || code == 1282);
}

// =============================================================================
// UTILITY METHODS
// =============================================================================

// Writes the request target ("/v1/forecast.json?key=...") into out, from one
// copy of the key and one read of the location. False if either is not valid
// or out is too small.
bool WeatherPoller::buildApiPath(char* out, size_t outSize) {
    char apiKey[sizeof(_apiKey)];
    getApiKey(apiKey, sizeof(apiKey));
    float lat = _latitude.load();
    float lon = _longitude.load();
    if (!isValidApiKey(apiKey) || !isValidCoordinate(lat, lon)) {
        return false;
    }

    int len = snprintf(out, outSize,
                       "/v1/forecast.json?key=%s&q=%.6f,%.6f&days=2&aqi=no&alerts=no",
                       apiKey, lat, lon);
    return len > 0 && (size_t)len < outSize;
}

float WeatherPoller::validateWindSpeed(float speed) {
    if (isnan(speed) || speed < 0) {
        return 0.0;
    }
    // Cap at reasonable maximum (500 km/h)
    return min(speed, 500.0f);
}

float WeatherPoller::validateWindDirection(float direction) {
    if (isnan(direction)) {
        return 0.0;
    }
    // Normalize to 0-360 range
    while (direction < 0) direction += 360;
    while (direction >= 360) direction -= 360;
    return direction;
}

float WeatherPoller::normalizeAngle(float angle) {
    while (angle < 0) angle += 360;
    while (angle >= 360) angle -= 360;
    return angle;
}

int WeatherPoller::getCurrentHourFromTime(const char* timeStr) {
    // Parse time string like "2024-01-15 17:30" to extract hour (17)
    if (timeStr == nullptr || timeStr[0] == '\0') {
        return -1;
    }

    const char* space = strchr(timeStr, ' ');
    if (space == nullptr) {
        return -1;
    }

    const char* timePart = space + 1;  // "17:30"
    return atoi(timePart);  // atoi stops at ':'
}

int WeatherPoller::getHourFromTimeString(const char* timeStr) {
    return getCurrentHourFromTime(timeStr);
}

void WeatherPoller::formatWeatherApiTime(const char* apiTime, char* out, size_t outSize) {
    // WeatherAPI returns time like "2024-01-15 14:30" (local time at location)
    if (apiTime == nullptr || apiTime[0] == '\0') {
        safeCopy(out, "Unknown", outSize);
        return;
    }

    const char* space = strchr(apiTime, ' ');
    if (space == nullptr) {
        safeCopy(out, apiTime, outSize);
        return;
    }

    const char* timePart = space + 1;  // "14:30"
    snprintf(out, outSize, "%s (local)", timePart);
}

bool WeatherPoller::isValidCoordinate(float lat, float lon) {
    return (lat >= -90.0 && lat <= 90.0 && lon >= -180.0 && lon <= 180.0 && 
            (lat != 0.0 || lon != 0.0)); // Exclude 0,0 as it's likely unset
}

bool WeatherPoller::isValidApiKey(const char* key) {
    if (key == nullptr) return false;
    size_t len = strlen(key);
    if (len < 16 || len > 64) {
        return false;
    }

    for (size_t i = 0; i < len; i++) {
        char c = key[i];
        if (!isAlphaNumeric(c) && c != '_' && c != '-') {
            return false;
        }
    }

    return true;
}