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

#ifndef WIFI_MANAGER_H
#define WIFI_MANAGER_H

// Arduino/System includes
#include <Arduino.h>
#include <Preferences.h>
#include <ESPmDNS.h>
#include <atomic>

// ESP-IDF includes
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi_types.h"
#include "esp_mac.h"

// Custom includes
#include "logger.h"

class WiFiManager {
public:
    // Constructor
    WiFiManager(Preferences& prefs, Logger& logger);
    
    // Core functionality
    void begin();
    void connectToWiFi();
    void startAPMode();
    
    // Status and information methods
    const char* getCurrentBSSID();
    const char* getCurrentWiFiChannel();
    int32_t getRSSI();
    void printCurrentBSSID();
    int getSignalStrengthLevel(int32_t rssi);
    const char* getHostname();
    const char* getMacAddress() const;  // the rotator's own station MAC (not the access point's: getCurrentBSSID())
    
    // WiFi disable/enable (for S-band interference avoidance)
    void disableWiFi(bool persistent);
    void enableWiFi(bool persistent);

    // Hotspot / AP fallback status
    bool isApActive() const;            // soft-AP interface is up (hotspot-only mode OR fallback)
    bool isApFallbackActive() const;    // AP is up because STA could not connect (credentials exist)
    const char* getApSsid() const;
    const char* getApPassword() const;
    const char* getWiFiModeString() const;  // "DISABLED", "AP", "AP_FALLBACK" or "STA"

    // Bring up the hotspot alongside STA after this long without a station IP
    static constexpr unsigned long AP_FALLBACK_TIMEOUT_MS = 180000;

    // Public state variables
    char ip_addr[16] = "0.0.0.0";
    std::atomic<bool> wifiConnected{false};
    std::atomic<bool> wifiDisabled{false};

private:
    // Core references
    Preferences& _preferences;
    Logger& _logger;
    
    // WiFi credentials
    char wifi_ssid[33] = "";
    char wifi_password[65] = "";

    // WiFi channel lock for CE/EMC testing (0 = auto, 1-13 = locked)
    int _wifiChannelLock = 0;
    
    // Roaming configuration
    static constexpr int32_t ROAMING_RSSI_THRESHOLD = -75;       // dBm — trigger roaming scan below this
    static constexpr unsigned long ROAMING_COOLDOWN_MS = 30000;   // 30s between roaming attempts
    unsigned long _lastRoamingAttemptMs = 0;

    // AP fallback configuration (see AP_FALLBACK_TIMEOUT_MS above)
    static constexpr unsigned long AP_FALLBACK_MONITOR_PERIOD_MS = 1000;    // monitor task tick
    static constexpr unsigned long AP_FALLBACK_RETRY_IDLE_MS = 120000;      // STA retry while no hotspot client (also the delay before the first retry, when the user is most likely joining)
    static constexpr unsigned long AP_FALLBACK_RETRY_BUSY_MS = 600000;      // STA retry while hotspot client(s) connected (also: min time since the last client joined/left)
    static constexpr unsigned long AP_FALLBACK_CLIENT_QUIET_MS = 60000;     // no STA retry this soon after a hotspot client joined/left (it may be rejoining)
    static constexpr unsigned long AP_FALLBACK_RETRY_MAX_DEFER_MS = 1800000; // retry STA at least this often whatever the hotspot is doing
    static constexpr unsigned long AP_FALLBACK_ATTEMPT_TIMEOUT_MS = 20000;  // abandon an STA attempt that has no IP after this long
    static constexpr unsigned long AP_FALLBACK_EXIT_GRACE_MS = 30000;       // STA must hold an IP this long before AP drops
    static constexpr unsigned long AP_FALLBACK_EXIT_MAX_MS = 600000;        // drop AP after this long on STA even with clients
    static constexpr unsigned long AP_FALLBACK_ACTION_RETRY_MS = 10000;     // min gap between enter/exit attempts

    // Access Point configuration
    const char* _ap_ssid = "discoverydrive_HOTSPOT";
    const char* _ap_password = "discoverydrive";
    char _apIpAddr[16] = "192.168.4.1";

    // AP fallback state (shared between event loop, monitor task and web/serial getters)
    std::atomic<bool> _hasCredentials{false};
    std::atomic<bool> _apActive{false};
    std::atomic<bool> _apFallbackActive{false};
    std::atomic<int> _apClientCount{0};
    std::atomic<bool> _staHasIp{false};
    std::atomic<unsigned long> _staIpSinceMs{0};    // when STA last acquired its IP
    std::atomic<unsigned long> _lastStaOkMs{0};     // last time STA was known to have an IP
    std::atomic<unsigned long> _lastApClientEventMs{0}; // last time a hotspot client joined or left
    std::atomic<int> _staChannel{0};                // channel the saved network was last seen on (0 = unknown)
    int _savedStaChannel = 0;                       // value of "wifi_last_ch" in Preferences; monitor task only
    unsigned long _lastStaRetryMs = 0;              // monitor task only
    unsigned long _staAttemptStartMs = 0;           // monitor task only
    std::atomic<bool> _staAttemptActive{false};     // a fallback STA attempt is in progress (cleared when it fails or gets an IP)
    unsigned long _lastFallbackActionMs = 0;        // monitor task only
    SemaphoreHandle_t _wifiStateMutex = NULL;       // serialises monitor transitions vs disable/enable
    TaskHandle_t _monitorTask = NULL;

    // Network configuration
    char _hostname[33] = "discoverydrive";
    int _httpPort = 80;
    char _macAddr[18] = "N/A";      // written once in begin(), before any task reads it

    // ESP-IDF network interface
    esp_netif_t* sta_netif = NULL;
    esp_netif_t* _ap_netif = NULL;
    esp_event_handler_instance_t instance_any_id;
    esp_event_handler_instance_t instance_got_ip;
    esp_event_handler_instance_t instance_lost_ip;

    // AP fallback helpers
    esp_netif_t* ensureApNetif();
    void fillApConfig(wifi_config_t& wifi_config);
    void applyStaRadioSettings();
    void startMonitorTask();
    void monitorTick();
    void syncApClientCount();
    bool enterApFallback();
    bool exitApFallback(int clients);
    void markStaIpLost();
    static void monitorTask(void* param);

    // Static members
    static WiFiManager* _instance;
    static void wifi_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data);
};

#endif