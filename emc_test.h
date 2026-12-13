/*
 * Firmware for the discovery-drive satellite dish rotator.
 * EMC test mode - Minimal boot mode for EMC compliance testing. Serves a
 * standalone test page from which a continuous test transmission (CW carrier
 * or modulated 802.11b/g/n packets) can be emitted on a chosen WiFi channel
 * using Espressif's RF certification test API.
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

#ifndef EMC_TEST_H
#define EMC_TEST_H

// Build switch for the EMC test mode.
//   0 = standard firmware (default). No EMC test mode: /enterEmcMode reports
//       that it is unavailable, and the EMC_RFTest library is not needed.
//   1 = EMC test build. /enterEmcMode, the EMC test page and the CW /
//       modulated test transmissions are available.
// The RF certification test library (librftest.a) reserves about 42 KB of RAM
// for as long as it is linked, in every boot mode. That leaves the normal
// firmware too little free memory for WiFi, so it is only linked into the EMC
// test build. Change the value here, or pass -DEMC_TEST_BUILD=1 to the compiler.
#ifndef EMC_TEST_BUILD
#define EMC_TEST_BUILD 0
#endif

// Arduino/System includes
#include <Arduino.h>
#include <WebServer.h>
#include <Preferences.h>

#if EMC_TEST_BUILD
// Espressif RF certification test API. The implementation is the precompiled
// librftest.a provided by the EMC_RFTest library (see arduino_libraries/),
// which must match the PHY libraries of the installed arduino-esp32 core.
#include <EMC_RFTest.h>
#endif

// Custom includes
#include "wifi_manager.h"
#include "logger.h"

class EmcTestMode {
public:
    EmcTestMode(Preferences& prefs, WiFiManager& wifiManager, Logger& logger);

    // True when the persistent EMC test mode flag ("emc_mode") is set.
    // In a standard build (EMC_TEST_BUILD 0) this is always false, and a flag
    // left behind by an EMC test build is cleared.
    bool isEnabled();

    // Boot into EMC test mode. Never returns.
    // Either transmits a test signal (one-shot "emc_cw" flag, cleared on read
    // so any reboot stops the transmission) or serves the EMC test web page.
    void run();

    // Test signal selection, stored in the "emc_txmode" preference
    enum TxMode : int {
        TX_MODE_CW  = 0,  // Unmodulated carrier
        TX_MODE_11B = 1,  // 802.11b, 11 Mbps CCK packets
        TX_MODE_11G = 2,  // 802.11g, 54 Mbps OFDM packets
        TX_MODE_11N = 3,  // 802.11n, MCS7 HT20 packets
    };

private:
    Preferences& _preferences;
    WiFiManager& _wifiManager;
    Logger& _logger;

#if EMC_TEST_BUILD
    WebServer* _server = nullptr;

    // Authentication (shared with the normal web UI credentials)
    char _loginUser[33] = "";
    char _loginPassword[65] = "";

    void parkMotorPins();
    bool checkAuth();
    void setupRoutes();
    void runTransmitForever();
    void runWebUiForever();

    // Serial RESET_WEB_PW in the web-UI mode (see the .cpp); web task only
    char _serialLine[32] = "";
    size_t _serialLineLen = 0;
    bool _serialLineTooLong = false;
    void pollSerialForLoginReset();

    static void WebTask(void* param);
#endif
};

#endif // EMC_TEST_H
