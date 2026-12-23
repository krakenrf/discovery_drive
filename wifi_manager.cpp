/*
 * Firmware for the discovery-drive satellite dish rotator.
 * WiFi manager - Manages WiFi connections. We use ESP-IDF instead of 
 * the Arduino library as the Arduino library appears to be unstable 
 * with mesh networks. When the arduino method is used, there are 
 * constant disconnections on mesh networks.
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
 
#include "wifi_manager.h"
#include "net_ports.h"

// Static member initialization
WiFiManager* WiFiManager::_instance = nullptr;

// Constructor
WiFiManager::WiFiManager(Preferences& prefs, Logger& logger) : _preferences(prefs), _logger(logger) {
    _instance = this;
    _wifiStateMutex = xSemaphoreCreateMutex();
}

// Log a failed ESP-IDF call without aborting (runtime paths must never panic-reboot)
static void logEspError(Logger& logger, const char* what, esp_err_t err) {
    if (err != ESP_OK) {
        logger.error(String(what) + " failed: " + String(esp_err_to_name(err)));
    }
}

// Core functionality methods
void WiFiManager::begin() {
    safeCopy(_hostname, _preferences.getString("hostname", "discoverydrive").c_str(), sizeof(_hostname));
    _httpPort = getNetPorts(_preferences).http;

    // Station MAC from the chip's eFuse: needs no WiFi driver, so it is known with WiFi
    // disabled and in hotspot mode too
    uint8_t mac[6];
    esp_err_t macErr = esp_read_mac(mac, ESP_MAC_WIFI_STA);
    if (macErr == ESP_OK) {
        snprintf(_macAddr, sizeof(_macAddr), "%02X:%02X:%02X:%02X:%02X:%02X",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    } else {
        logEspError(_logger, "Reading the MAC address", macErr);
    }

    if (_preferences.getBool("wifiDisabled", false)) {
        wifiDisabled = true;
        _logger.info("WiFi permanently disabled by user preference");
        return;
    }

    connectToWiFi();
}

// WiFi driver buffers. The core's defaults are 8 static RX, 32 dynamic RX and 8
// static TX buffers (1.6 KB each) and an RX block-ack window of 16. Fewer static
// buffers free 12.8 KB of heap for good (4 RX + 4 TX), and fewer dynamic RX buffers
// halve the worst-case burst of RX buffers allocated on demand. Throughput stays far
// above what the dashboard and a 1.5 MB firmware upload need. The TX buffer type stays
// static (the core's setting). The RX block-ack window must not exceed the smaller of
// 2 x static RX and dynamic RX (Espressif's rule).
static constexpr int WIFI_BUF_STATIC_RX = 4;
static constexpr int WIFI_BUF_DYNAMIC_RX = 16;
static constexpr int WIFI_BUF_STATIC_TX = 4;
static constexpr int WIFI_BUF_RX_BA_WIN = 8;
static_assert(WIFI_BUF_RX_BA_WIN <= 2 * WIFI_BUF_STATIC_RX && WIFI_BUF_RX_BA_WIN <= WIFI_BUF_DYNAMIC_RX,
              "RX block-ack window larger than the RX buffers allow");

void WiFiManager::connectToWiFi() {
    safeCopy(wifi_ssid, _preferences.getString("wifi_ssid", "").c_str(), sizeof(wifi_ssid));
    safeCopy(wifi_password, _preferences.getString("wifi_password", "").c_str(), sizeof(wifi_password));
    _wifiChannelLock = _preferences.getInt("wifi_chan_lock", 0);
    if (_wifiChannelLock < 0 || _wifiChannelLock > 13) _wifiChannelLock = 0;

    // Channel the saved network was on when it last worked. The fallback
    // hotspot starts on it, so a later STA reconnect does not move the hotspot.
    _savedStaChannel = _preferences.getInt("wifi_last_ch", 0);
    if (_savedStaChannel < 1 || _savedStaChannel > 13) _savedStaChannel = 0;
    _staChannel = _savedStaChannel;

    // Initialize ESP-IDF networking stack
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    sta_netif = esp_netif_create_default_wifi_sta();
    
    // Configure WiFi with advanced settings
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    cfg.nvs_enable = true;
    cfg.ampdu_rx_enable = true;
    cfg.static_rx_buf_num = WIFI_BUF_STATIC_RX;
    cfg.dynamic_rx_buf_num = WIFI_BUF_DYNAMIC_RX;
    cfg.static_tx_buf_num = WIFI_BUF_STATIC_TX;
    cfg.rx_ba_win = WIFI_BUF_RX_BA_WIN;
    
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    
    // Register event handlers
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                        ESP_EVENT_ANY_ID,
                                                        &WiFiManager::wifi_event_handler,
                                                        NULL,
                                                        &instance_any_id));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                                        IP_EVENT_STA_GOT_IP,
                                                        &WiFiManager::wifi_event_handler,
                                                        NULL,
                                                        &instance_got_ip));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                                        IP_EVENT_STA_LOST_IP,
                                                        &WiFiManager::wifi_event_handler,
                                                        NULL,
                                                        &instance_lost_ip));

    if (wifi_ssid[0] != '\0' && wifi_password[0] != '\0') {
        _logger.info("Connecting to Wi-Fi...");

        // Configure WiFi station mode
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
        
        // Setup WiFi configuration
        wifi_config_t wifi_config;
        memset(&wifi_config, 0, sizeof(wifi_config_t));
        
        // Authentication and security settings
        wifi_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
        wifi_config.sta.pmf_cfg.capable = true;
        wifi_config.sta.pmf_cfg.required = false;
        
        // Network credentials
        strcpy((char*)wifi_config.sta.ssid, wifi_ssid);
        strcpy((char*)wifi_config.sta.password, wifi_password);
        
        // Roaming and scanning configuration
        wifi_config.sta.bssid_set = 0;
        wifi_config.sta.listen_interval = 3;
        wifi_config.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;

        if (_wifiChannelLock >= 1 && _wifiChannelLock <= 13) {
            // Channel lock (CE/EMC testing): prefer the locked channel and
            // disable 802.11k/v/r roaming so the radio stays on it
            wifi_config.sta.channel = _wifiChannelLock;
            wifi_config.sta.scan_method = WIFI_FAST_SCAN;
            wifi_config.sta.rm_enabled = 0;
            wifi_config.sta.btm_enabled = 0;
            wifi_config.sta.ft_enabled = 0;
            _logger.info("WiFi channel locked to " + String(_wifiChannelLock) + " (roaming disabled)");
        } else {
            wifi_config.sta.rm_enabled = 1;    // 802.11k
            wifi_config.sta.btm_enabled = 1;   // 802.11v
            wifi_config.sta.ft_enabled = 1;    // 802.11r
            wifi_config.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
        }

        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
        ESP_ERROR_CHECK(esp_wifi_start());

        // Increase beacon timeout for mesh network compatibility (default 6s)
        // Google Mesh/Nest WiFi aggressively steers clients between nodes,
        // which can cause brief beacon gaps that trigger reason-200 disconnects.
        // 10s is a compromise: short enough to detect a dead node reasonably fast,
        // long enough to tolerate normal mesh steering gaps.
        ESP_ERROR_CHECK(esp_wifi_set_inactive_time(WIFI_IF_STA, 10));

        // Enable proactive roaming: ESP-IDF fires WIFI_EVENT_STA_BSS_RSSI_LOW
        // when signal drops below this threshold, letting us scan for a better AP
        // before the current one becomes unreachable
        if (_wifiChannelLock == 0) {
            esp_wifi_set_rssi_threshold(ROAMING_RSSI_THRESHOLD);
        }

        // Optimize WiFi performance
        ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20));
        ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(84));

        // Watch for a STA that never (re)connects and bring up the hotspot
        // so the user can fix the credentials (also covers EMC web UI mode)
        _hasCredentials = true;
        startMonitorTask();
    } else {
        _logger.info("No Wi-Fi credentials found, starting AP mode");
        startAPMode();
    }
}

void WiFiManager::startAPMode() {
    _logger.info("Starting Access Point...");

    esp_netif_t* ap_netif = ensureApNetif();

    // Configure access point
    wifi_config_t wifi_config;
    fillApConfig(wifi_config);

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    // Get and store IP address
    esp_netif_ip_info_t ip_info;
    esp_netif_get_ip_info(ap_netif, &ip_info);
    safeCopy(_apIpAddr, IPAddress(ip_info.ip.addr).toString().c_str(), sizeof(_apIpAddr));
    safeCopy(ip_addr, _apIpAddr, sizeof(ip_addr));
    _apActive = true;

    _logger.info("AP IP address: " + String(ip_addr));
}

// Create the soft-AP netif once; it is reused by hotspot-only mode and fallback
esp_netif_t* WiFiManager::ensureApNetif() {
    if (_ap_netif == NULL) {
        _ap_netif = esp_netif_create_default_wifi_ap();
    }
    return _ap_netif;
}

// Shared soft-AP settings for hotspot-only mode and AP fallback
void WiFiManager::fillApConfig(wifi_config_t& wifi_config) {
    memset(&wifi_config, 0, sizeof(wifi_config_t));

    strcpy((char*)wifi_config.ap.ssid, _ap_ssid);
    strcpy((char*)wifi_config.ap.password, _ap_password);
    wifi_config.ap.authmode = WIFI_AUTH_WPA2_PSK;
    wifi_config.ap.max_connection = 4;
    wifi_config.ap.beacon_interval = 100;

    if (_wifiChannelLock >= 1 && _wifiChannelLock <= 13) {
        // Channel lock (CE/EMC testing) — in AP mode the ESP32 owns the channel
        // (in AP+STA mode the AP follows the STA channel once STA connects)
        wifi_config.ap.channel = _wifiChannelLock;
        _logger.info("AP channel locked to " + String(_wifiChannelLock));
    }
}

// Re-apply the runtime STA radio settings from connectToWiFi() after the
// driver has been restarted. Errors are logged, never fatal.
void WiFiManager::applyStaRadioSettings() {
    logEspError(_logger, "esp_wifi_set_inactive_time", esp_wifi_set_inactive_time(WIFI_IF_STA, 10));
    if (_wifiChannelLock == 0) {
        esp_wifi_set_rssi_threshold(ROAMING_RSSI_THRESHOLD);
    }
    logEspError(_logger, "esp_wifi_set_bandwidth", esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20));
    logEspError(_logger, "esp_wifi_set_max_tx_power", esp_wifi_set_max_tx_power(84));
}

// AP fallback monitor
void WiFiManager::startMonitorTask() {
    if (_monitorTask != NULL) return;  // enableWiFi() may re-enter connectToWiFi()

    _lastStaOkMs = millis();  // no-connection timer starts now
    BaseType_t ok = xTaskCreatePinnedToCore(
        &WiFiManager::monitorTask
        ,  "WiFi Monitor"
        ,  6132  // peak 888 without the fallback-hotspot path, which runs esp_wifi stop/set_mode/set_config/start (may write NVS) plus String logging (not measured); size rule: see discovery_drive.ino
        ,  this
        ,  1  // Priority
        ,  &_monitorTask
        ,  1); // Run on core 1
    if (ok != pdPASS) {
        _monitorTask = NULL;
        _logger.error("Failed to create WiFi monitor task - hotspot fallback unavailable");
    }
}

void WiFiManager::monitorTask(void* param) {
    WiFiManager* self = static_cast<WiFiManager*>(param);
    for (;;) {
        self->monitorTick();
        vTaskDelay(pdMS_TO_TICKS(AP_FALLBACK_MONITOR_PERIOD_MS));
    }
}

void WiFiManager::monitorTick() {
    // Skip this tick if disableWiFi()/enableWiFi() is mid-transition
    if (_wifiStateMutex == NULL || xSemaphoreTake(_wifiStateMutex, 0) != pdTRUE) return;

    if (wifiDisabled.load() || !_hasCredentials.load()) {
        xSemaphoreGive(_wifiStateMutex);
        return;
    }

    bool hasIp = _staHasIp.load();
    if (hasIp) {
        _lastStaOkMs = millis();
        _staAttemptActive = false;

        // Remember the working network's channel across reboots (written
        // only when it changes)
        int ch = _staChannel.load();
        if (ch >= 1 && ch <= 13 && ch != _savedStaChannel) {
            _savedStaChannel = ch;
            _preferences.putInt("wifi_last_ch", ch);
        }
    }

    if (!_apFallbackActive.load()) {
        // Load the timestamp before reading millis() so a concurrent update
        // from the event handler can never make the subtraction wrap
        unsigned long lastOk = _lastStaOkMs.load();
        unsigned long now = millis();
        if (!hasIp && (now - lastOk) >= AP_FALLBACK_TIMEOUT_MS &&
            (now - _lastFallbackActionMs) >= AP_FALLBACK_ACTION_RETRY_MS) {
            _lastFallbackActionMs = now;
            enterApFallback();
        }
    } else {
        syncApClientCount();
        int clients = _apClientCount.load();

        if (hasIp) {
            // STA is back — drop the hotspot once it has been stable for a
            // short grace period and nobody is using it (or after a hard cap)
            unsigned long ipSince = _staIpSinceMs.load();
            unsigned long now = millis();
            unsigned long ipAge = now - ipSince;
            bool idleExit = (ipAge >= AP_FALLBACK_EXIT_GRACE_MS) && (clients == 0);
            bool forcedExit = (ipAge >= AP_FALLBACK_EXIT_MAX_MS);
            if ((idleExit || forcedExit) &&
                (now - _lastFallbackActionMs) >= AP_FALLBACK_ACTION_RETRY_MS) {
                _lastFallbackActionMs = now;
                exitApFallback(clients);
            }
        } else {
            // Paced background STA retries. The hotspot and the STA share one
            // radio: an attempt scans all channels (hotspot off-channel for a
            // few seconds) and, if the network is found on another channel,
            // moves the hotspot there and drops its clients. So: never while
            // somebody has just joined or left, and rarely while it is in use.
            // (Timestamp loaded before millis() so the subtraction cannot wrap.)
            unsigned long lastClientEvent = _lastApClientEventMs.load();
            unsigned long now = millis();
            unsigned long sinceRetry = now - _lastStaRetryMs;
            unsigned long sinceClient = now - lastClientEvent;

            if (_staAttemptActive.load() && (now - _staAttemptStartMs) >= AP_FALLBACK_ATTEMPT_TIMEOUT_MS) {
                // Still trying and no IP (e.g. associated but no DHCP lease,
                // or working through several access points): give up for now
                _staAttemptActive = false;
                _logger.info("WiFi network '" + String(wifi_ssid) + "' attempt timed out - hotspot stays up");
                esp_wifi_disconnect();
            }

            bool due;
            if (clients > 0) {
                due = (sinceRetry >= AP_FALLBACK_RETRY_BUSY_MS) && (sinceClient >= AP_FALLBACK_RETRY_BUSY_MS);
            } else {
                due = (sinceRetry >= AP_FALLBACK_RETRY_IDLE_MS) && (sinceClient >= AP_FALLBACK_CLIENT_QUIET_MS);
            }
            if (sinceRetry >= AP_FALLBACK_RETRY_MAX_DEFER_MS) {
                due = true;  // a client that keeps joining and leaving must not block recovery forever
            }

            if (due && !_staAttemptActive.load()) {
                _lastStaRetryMs = now;
                _logger.info("Retrying WiFi network '" + String(wifi_ssid) + "' (hotspot clients: " +
                             String(clients) + ")");
                esp_err_t result = esp_wifi_connect();
                if (result == ESP_OK || result == ESP_ERR_WIFI_CONN) {
                    _staAttemptActive = true;
                    _staAttemptStartMs = now;
                } else {
                    _logger.error("WiFi reconnect failed: " + String(result));
                }
            }
        }
    }

    xSemaphoreGive(_wifiStateMutex);
}

// Event counting can drift (e.g. stations dropped by a mode change), so
// periodically resync with the driver's station list
void WiFiManager::syncApClientCount() {
    wifi_sta_list_t sta_list;
    if (esp_wifi_ap_get_sta_list(&sta_list) == ESP_OK) {
        _apClientCount = sta_list.num;
    }
}

// Switch to AP+STA. Called from the monitor task with _wifiStateMutex held.
bool WiFiManager::enterApFallback() {
    unsigned long lastOk = _lastStaOkMs.load();
    unsigned long downSec = (millis() - lastOk) / 1000;
    _logger.warn("No connection to WiFi network '" + String(wifi_ssid) + "' for " + String(downSec) +
                 " s - starting fallback hotspot");

    esp_netif_t* ap_netif = ensureApNetif();
    if (ap_netif == NULL) {
        _logger.error("Failed to create AP network interface - will retry");
        return false;
    }

    wifi_config_t ap_config;
    fillApConfig(ap_config);

    // Start the hotspot on the saved network's channel when it is known. In
    // AP+STA mode the hotspot must follow the STA's channel, so starting
    // anywhere else means the first STA attempt that finds the network moves
    // the hotspot and drops whoever is connected to it.
    int staChannel = _staChannel.load();
    if (_wifiChannelLock == 0 && staChannel >= 1 && staChannel <= 13) {
        ap_config.ap.channel = staChannel;
        _logger.info("Fallback hotspot will use channel " + String(staChannel) + " (channel of '" +
                     String(wifi_ssid) + "')");
    }

    // Set before stopping so the STA disconnect/start events this transition
    // generates don't trigger an immediate reconnect
    _apClientCount = 0;
    _staAttemptActive = false;
    _apFallbackActive = true;

    // Stop -> reconfigure -> start, so the soft-AP comes up with our SSID and
    // password from its first beacon. Switching mode on a running driver would
    // briefly start it with whatever AP config NVS holds (IDF default: open network).
    esp_err_t err = esp_wifi_stop();
    if (err == ESP_OK) err = esp_wifi_set_mode(WIFI_MODE_APSTA);
    if (err == ESP_OK) err = esp_wifi_set_config(WIFI_IF_AP, &ap_config);
    if (err == ESP_OK) err = esp_wifi_start();

    if (err != ESP_OK) {
        _logger.error("Failed to start fallback hotspot: " + String(esp_err_to_name(err)) + " - will retry");
        // Restore plain STA operation so the normal reconnect loop keeps running
        _apFallbackActive = false;
        logEspError(_logger, "esp_wifi_set_mode(STA)", esp_wifi_set_mode(WIFI_MODE_STA));
        esp_err_t startErr = esp_wifi_start();
        logEspError(_logger, "esp_wifi_start", startErr);
        if (startErr == ESP_OK) {
            applyStaRadioSettings();
            esp_wifi_connect();
        }
        return false;
    }

    applyStaRadioSettings();

    esp_netif_ip_info_t ip_info;
    if (esp_netif_get_ip_info(ap_netif, &ip_info) == ESP_OK && ip_info.ip.addr != 0) {
        safeCopy(_apIpAddr, IPAddress(ip_info.ip.addr).toString().c_str(), sizeof(_apIpAddr));
    }
    if (!_staHasIp.load()) {
        safeCopy(ip_addr, _apIpAddr, sizeof(ip_addr));
    }
    _apActive = true;
    _lastStaRetryMs = millis();  // first background retry one interval from now

    _logger.warn("Fallback hotspot '" + String(_ap_ssid) + "' active at http://" + String(_apIpAddr) +
                 httpPortSuffix(_httpPort) + " - still retrying '" + String(wifi_ssid) + "' every " +
                 String(AP_FALLBACK_RETRY_IDLE_MS / 1000) + " s while the hotspot is unused (held off for " +
                 String(AP_FALLBACK_RETRY_BUSY_MS / 60000) + " min after a client joins)");
    return true;
}

// Return to STA-only. Called from the monitor task with _wifiStateMutex held.
bool WiFiManager::exitApFallback(int clients) {
    // Clear first so an STA blip during the mode change reconnects immediately
    _apFallbackActive = false;
    esp_err_t err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err != ESP_OK) {
        _apFallbackActive = true;
        _logger.error("Failed to stop fallback hotspot: " + String(esp_err_to_name(err)) + " - will retry");
        return false;
    }

    _apActive = false;
    _apClientCount = 0;
    _lastStaOkMs = millis();

    // Report the STA address now that the hotspot is gone
    esp_netif_ip_info_t ip_info;
    if (sta_netif != NULL && esp_netif_get_ip_info(sta_netif, &ip_info) == ESP_OK && ip_info.ip.addr != 0) {
        safeCopy(ip_addr, IPAddress(ip_info.ip.addr).toString().c_str(), sizeof(ip_addr));
    }

    if (clients > 0) {
        _logger.warn("WiFi network '" + String(wifi_ssid) + "' stable - stopping fallback hotspot (disconnecting " +
                     String(clients) + " client(s)). IP: " + String(ip_addr));
    } else {
        _logger.warn("WiFi network '" + String(wifi_ssid) + "' reconnected - fallback hotspot stopped. IP: " +
                     String(ip_addr));
    }
    return true;
}

// STA no longer has an IP: start the no-connection timer from this moment.
// Called from the event loop task.
void WiFiManager::markStaIpLost() {
    if (_staHasIp.exchange(false)) {
        _lastStaOkMs = millis();
        if (_apFallbackActive.load()) {
            // STA address is gone — report the hotspot address instead
            safeCopy(ip_addr, _apIpAddr, sizeof(ip_addr));
        }
    }
}

// AP fallback status
bool WiFiManager::isApActive() const {
    return _apActive.load() && !wifiDisabled.load();
}

bool WiFiManager::isApFallbackActive() const {
    return _apFallbackActive.load();
}

const char* WiFiManager::getApSsid() const {
    return _ap_ssid;
}

const char* WiFiManager::getApPassword() const {
    return _ap_password;
}

const char* WiFiManager::getWiFiModeString() const {
    if (wifiDisabled.load()) return "DISABLED";
    if (_apFallbackActive.load()) return "AP_FALLBACK";
    if (_apActive.load()) return "AP";
    return "STA";
}

// Status and information methods
const char* WiFiManager::getCurrentBSSID() {
    static char bssid_str[18];
    wifi_ap_record_t ap_info;
    esp_err_t err = esp_wifi_sta_get_ap_info(&ap_info);

    if (err == ESP_OK) {
        sprintf(bssid_str, "%02X:%02X:%02X:%02X:%02X:%02X",
                ap_info.bssid[0], ap_info.bssid[1], ap_info.bssid[2],
                ap_info.bssid[3], ap_info.bssid[4], ap_info.bssid[5]);
        return bssid_str;
    }
    return "Not connected";
}

const char* WiFiManager::getCurrentWiFiChannel() {
    static char channel_str[4];
    wifi_ap_record_t ap_info;
    esp_err_t err = esp_wifi_sta_get_ap_info(&ap_info);

    if (err == ESP_OK) {
        snprintf(channel_str, sizeof(channel_str), "%d", ap_info.primary);
        return channel_str;
    }
    return "N/A";
}

int32_t WiFiManager::getRSSI() {
    // Check if WiFi is in station mode
    wifi_mode_t mode;
    if (esp_wifi_get_mode(&mode) != ESP_OK) {
        return 0;
    }
    
    if (mode != WIFI_MODE_STA && mode != WIFI_MODE_APSTA) {
        return 0;
    }
    
    // Get AP info including RSSI
    wifi_ap_record_t ap_info;
    esp_err_t err = esp_wifi_sta_get_ap_info(&ap_info);
    
    return (err == ESP_OK) ? ap_info.rssi : 0;
}

void WiFiManager::printCurrentBSSID() {
    wifi_ap_record_t ap_info;
    esp_err_t err = esp_wifi_sta_get_ap_info(&ap_info);
    
    if (err == ESP_OK) {
        char bssid_str[18];
        sprintf(bssid_str, "%02X:%02X:%02X:%02X:%02X:%02X", 
                ap_info.bssid[0], ap_info.bssid[1], ap_info.bssid[2], 
                ap_info.bssid[3], ap_info.bssid[4], ap_info.bssid[5]);
        
        _logger.info("Connected to BSSID: " + String(bssid_str) + 
                    ", RSSI: " + String(ap_info.rssi) + " dBm" +
                    ", Channel: " + String(ap_info.primary));
    } else {
        _logger.info("Failed to get AP info");
    }
}

int WiFiManager::getSignalStrengthLevel(int32_t rssi) {
    if (rssi >= -50) return 4;      // Full signal (4 bars)
    if (rssi >= -60) return 3;      // 3 bars
    if (rssi >= -70) return 2;      // 2 bars
    if (rssi >= -80) return 1;      // 1 bar
    return 0;                       // No signal
}

const char* WiFiManager::getHostname() {
    return _hostname;
}

const char* WiFiManager::getMacAddress() const {
    return _macAddr;
}

// WiFi disable/enable methods
void WiFiManager::disableWiFi(bool persistent) {
    xSemaphoreTake(_wifiStateMutex, portMAX_DELAY);
    wifiDisabled = true;
    if (persistent) {
        _preferences.putBool("wifiDisabled", true);
    }
    esp_wifi_disconnect();
    esp_wifi_stop();

    if (_apFallbackActive.load()) {
        // Drop back to plain STA so enableWiFi() restarts cleanly; the fallback
        // timer brings the hotspot back later if it is still needed. If the
        // mode change fails, keep the fallback flags so they match the driver.
        esp_err_t err = esp_wifi_set_mode(WIFI_MODE_STA);
        if (err == ESP_OK) {
            _apFallbackActive = false;
            _apActive = false;
            safeCopy(ip_addr, "0.0.0.0", sizeof(ip_addr));
        } else {
            logEspError(_logger, "esp_wifi_set_mode(STA)", err);
        }
    }
    _apClientCount = 0;
    _staHasIp = false;  // DISCONNECTED handler returns early while disabled
    wifiConnected = false;
    _logger.info("WiFi disabled" + String(persistent ? " (persistent)" : " (until reboot)"));
    xSemaphoreGive(_wifiStateMutex);
}

void WiFiManager::enableWiFi(bool persistent) {
    xSemaphoreTake(_wifiStateMutex, portMAX_DELAY);
    if (persistent) {
        _preferences.putBool("wifiDisabled", false);
    }
    // Restart the no-connection timer so the hotspot fallback doesn't fire instantly
    _lastStaOkMs = millis();
    wifiDisabled = false;
    if (sta_netif == NULL) {
        // WiFi was never initialized (persistent disable at boot) — full init
        connectToWiFi();
    } else {
        // WiFi was previously running — just restart
        esp_wifi_start();
        esp_wifi_connect();
        if (_hasCredentials.load()) {
            applyStaRadioSettings();
        }
    }
    _logger.info("WiFi enabled" + String(persistent ? " (persistent)" : " (until reboot)"));
    xSemaphoreGive(_wifiStateMutex);
}

// Static event handler
void WiFiManager::wifi_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data) {
    WiFiManager* inst = _instance;  // Local copy
    if (inst == nullptr) return;

    if (event_base == WIFI_EVENT) {
        switch (event_id) {
            case WIFI_EVENT_STA_START: {
                inst->_logger.info("WiFi station mode started");
                // In hotspot fallback the monitor task paces STA attempts
                if (inst->_apFallbackActive.load()) break;
                esp_err_t result = esp_wifi_connect();
                if (result != ESP_OK && result != ESP_ERR_WIFI_CONN) {
                    inst->_logger.error("WiFi connect failed: " + String(result));
                }
                break;
            }
            
            case WIFI_EVENT_STA_CONNECTED: {
                wifi_event_sta_connected_t* event = (wifi_event_sta_connected_t*)event_data;
                char bssid_str[18];
                sprintf(bssid_str, "%02x:%02x:%02x:%02x:%02x:%02x", 
                        event->bssid[0], event->bssid[1], event->bssid[2], 
                        event->bssid[3], event->bssid[4], event->bssid[5]);
                
                inst->_logger.info("Connected to AP BSSID: " + String(bssid_str) + 
                                       ", Channel: " + String(event->channel));
                inst->wifiConnected = true;
                // The channel the fallback hotspot should sit on (saved to
                // Preferences by the monitor task once an IP is obtained)
                inst->_staChannel = event->channel;
                break;
            }
            
            case WIFI_EVENT_STA_BSS_RSSI_LOW: {
                if (inst->_wifiChannelLock != 0) break;  // no roaming while channel is locked
                unsigned long now = millis();
                if (now - inst->_lastRoamingAttemptMs > ROAMING_COOLDOWN_MS) {
                    inst->_lastRoamingAttemptMs = now;
                    inst->_logger.warn("Low RSSI (below " + String(ROAMING_RSSI_THRESHOLD) +
                                       " dBm) — disconnecting to scan for better AP");
                    esp_wifi_disconnect();  // triggers DISCONNECTED event which reconnects to strongest AP
                } else {
                    inst->_logger.debug("Low RSSI detected but roaming cooldown active");
                }
                break;
            }

            case WIFI_EVENT_STA_DISCONNECTED: {
                wifi_event_sta_disconnected_t* event = (wifi_event_sta_disconnected_t*)event_data;
                uint8_t reason = event->reason;
                inst->_logger.error("WiFi disconnected. Reason: " + String(reason));
                inst->_staAttemptActive = false;  // any fallback STA attempt has ended

                // Don't reconnect if WiFi was intentionally disabled
                if (inst->wifiDisabled.load()) return;

                // Roaming-related reasons — the ESP-IDF 802.11k/v/r stack is
                // transitioning to a new AP.  Don't mark WiFi as down; just
                // trigger reconnect as a safety net.
                bool isRoaming = (reason == WIFI_REASON_ASSOC_LEAVE  // 8
                               || reason == WIFI_REASON_BEACON_TIMEOUT);   // 200 (beacon timeout, not roaming)
                bool hadIp = inst->_staHasIp.load();

                if (isRoaming) {
                    inst->_logger.info("Roaming event (reason " + String(reason) + ") — reconnecting to best AP");
                } else {
                    inst->wifiConnected = false;
                    inst->markStaIpLost();
                }

                // In hotspot fallback, continuous reconnects (each an all-channel
                // scan) would make the soft-AP unusable — let the monitor task
                // pace them. Exception: roaming away from a working link.
                if (inst->_apFallbackActive.load() && !(isRoaming && hadIp)) {
                    break;
                }

                // Attempt reconnection (safe even during roaming)
                esp_err_t result = esp_wifi_connect();
                if (result != ESP_OK && result != ESP_ERR_WIFI_CONN) {
                    inst->_logger.error("WiFi reconnect failed: " + String(result));
                }
                break;
            }

            case WIFI_EVENT_AP_STACONNECTED: {
                wifi_event_ap_staconnected_t* event = (wifi_event_ap_staconnected_t*)event_data;
                int clients = inst->_apClientCount.fetch_add(1) + 1;
                inst->_lastApClientEventMs = millis();  // holds off STA retries
                char mac_str[18];
                sprintf(mac_str, "%02x:%02x:%02x:%02x:%02x:%02x",
                        event->mac[0], event->mac[1], event->mac[2],
                        event->mac[3], event->mac[4], event->mac[5]);
                inst->_logger.info("Hotspot client connected: " + String(mac_str) + " (clients: " + String(clients) + ")");
                break;
            }

            case WIFI_EVENT_AP_STADISCONNECTED: {
                wifi_event_ap_stadisconnected_t* event = (wifi_event_ap_stadisconnected_t*)event_data;
                // Decrement, clamped at zero (count is also resynced by the monitor)
                int clients = inst->_apClientCount.load();
                while (clients > 0 && !inst->_apClientCount.compare_exchange_weak(clients, clients - 1)) {
                }
                inst->_lastApClientEventMs = millis();  // it may be about to rejoin
                char mac_str[18];
                sprintf(mac_str, "%02x:%02x:%02x:%02x:%02x:%02x",
                        event->mac[0], event->mac[1], event->mac[2],
                        event->mac[3], event->mac[4], event->mac[5]);
                inst->_logger.info("Hotspot client disconnected: " + String(mac_str) +
                                   " (clients: " + String(inst->_apClientCount.load()) + ")");
                break;
            }
        }
    }
    else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_LOST_IP) {
        inst->_logger.warn("Station IP address lost");
        inst->markStaIpLost();
    }
    else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*)event_data;
        inst->_logger.info("Got IP: " + IPAddress(event->ip_info.ip.addr).toString());

        safeCopy(inst->ip_addr, IPAddress(event->ip_info.ip.addr).toString().c_str(), sizeof(inst->ip_addr));
        inst->wifiConnected = true;

        // Fallback timer bookkeeping (since-timestamp written before the flag)
        unsigned long now = millis();
        if (!inst->_staHasIp.load()) {
            inst->_staIpSinceMs = now;
        }
        inst->_lastStaOkMs = now;
        inst->_staHasIp = true;
        if (inst->_apFallbackActive.load()) {
            inst->_logger.info("WiFi network '" + String(inst->wifi_ssid) +
                               "' reachable again - hotspot will stop once it is idle");
        }

        // (Re)start mDNS every time we get an IP
        MDNS.end();
        if (MDNS.begin(inst->_hostname)) {
            inst->_logger.info("mDNS responder started: http://" + String(inst->_hostname) + ".local" +
                               httpPortSuffix(inst->_httpPort));
            MDNS.addService("http", "tcp", inst->_httpPort);
        } else {
            inst->_logger.error("mDNS failed to start");
        }
    }
}