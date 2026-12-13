/*
 * Firmware for the discovery-drive satellite dish rotator.
 * Restart request - a restart asked for by a task other than the web server task.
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

#ifndef RESTART_REQUEST_H
#define RESTART_REQUEST_H

#include <Arduino.h>
#include <atomic>

// Serial WIFI_RESET / PORTS_RESET and rotctl R restart the device from their own
// task. Calling ESP.restart() there at once would leave the web server's listening
// socket and its current connection open: a browser request that arrives just
// before is accepted by lwIP and never answered, and the browser holds later
// requests back behind it (the reason restartAfterResponse() exists for web
// handlers). So the requesting task calls restartFromTask(): it sets the flag and
// waits; the web server task sees the flag at its next handleClient()
// (UploadAwareWebServer, every 20 ms), closes its connection and the listening
// socket and restarts. If the web task does not do it within RESTART_FALLBACK_MS
// (WiFi disabled, web server not created, or busy with a slow request), the
// requesting task restarts the device itself. The flag never goes back to false.
class RestartRequest {
public:
    static constexpr unsigned long RESTART_FALLBACK_MS = 3000;

    static bool pending() { return _pending.load(); }
    static void request() { _pending.store(true); }

    // Requesting task: ask the web task to restart, then restart here as the
    // fallback. Does not return.
    static void restartFromTask() {
        request();
        delay(RESTART_FALLBACK_MS);
        ESP.restart();
    }

private:
    static inline std::atomic<bool> _pending{false};
};

#endif // RESTART_REQUEST_H
