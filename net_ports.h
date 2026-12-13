/*
 * Firmware for the discovery-drive satellite dish rotator.
 * Network ports - the effective HTTP, rotctl and stop-lane TCP ports, shared by
 * every reader of the stored port settings.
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

#ifndef NET_PORTS_H
#define NET_PORTS_H

#include <Arduino.h>
#include <Preferences.h>

// Stored under "http_port" / "rotctl_port". Every reader goes through
// getNetPorts(): a stored value outside 1..65535 falls back to its default, and
// if the two ports are then equal both fall back to the defaults, so a bad
// setting can never keep the web server from starting. Pure read: nothing is
// written to NVS here (/setPorts and serial PORTS_RESET write the ports).
static constexpr int DEFAULT_HTTP_PORT = 80;
static constexpr int DEFAULT_ROTCTL_PORT = 4533;

struct NetPorts {
    int http;           // effective ports: valid and different
    int rotctl;
    int stop;           // the web server's STOP lane, derived (see stopLanePort())
    int storedHttp;     // as stored (the default when the key is missing)
    int storedRotctl;
    bool corrected;     // the stored values could not be used as they are
};

inline bool isValidNetPort(long port) {
    return port >= 1 && port <= 65535;
}

// The STOP lane port (a second small web server for STOP / HARD STOP, see
// WebServerManager) is not stored and not a setting: it follows the HTTP port.
// The first of http+1, http+2, http-1, http-2 that is within 1..65535 and is not
// the rotctl port (81 with the defaults). Only one candidate can be the rotctl port
// and at most two can be out of range, so one is always left.
inline int stopLanePort(int http, int rotctl) {
    const int offsets[] = {1, 2, -1, -2};
    for (int offset : offsets) {
        int port = http + offset;
        if (isValidNetPort(port) && port != rotctl) return port;
    }
    return http + 1;   // not reached for valid, different http/rotctl ports
}

inline NetPorts getNetPorts(Preferences& prefs) {
    NetPorts p;
    p.storedHttp = prefs.getInt("http_port", DEFAULT_HTTP_PORT);
    p.storedRotctl = prefs.getInt("rotctl_port", DEFAULT_ROTCTL_PORT);
    p.http = isValidNetPort(p.storedHttp) ? p.storedHttp : DEFAULT_HTTP_PORT;
    p.rotctl = isValidNetPort(p.storedRotctl) ? p.storedRotctl : DEFAULT_ROTCTL_PORT;
    if (p.http == p.rotctl) {
        p.http = DEFAULT_HTTP_PORT;
        p.rotctl = DEFAULT_ROTCTL_PORT;
    }
    p.corrected = (p.http != p.storedHttp) || (p.rotctl != p.storedRotctl);
    p.stop = stopLanePort(p.http, p.rotctl);
    return p;
}

// A port as typed (already trimmed): digits only, 1-5 characters, 1..65535
inline bool parseNetPort(const String& text, int& port) {
    if (text.length() < 1 || text.length() > 5) return false;
    long value = 0;
    for (unsigned int i = 0; i < text.length(); i++) {
        char c = text[i];
        if (c < '0' || c > '9') return false;
        value = value * 10 + (c - '0');
    }
    if (!isValidNetPort(value)) return false;
    port = (int)value;
    return true;
}

// ":<port>" for an address, "" for the default HTTP port 80
inline String httpPortSuffix(int port) {
    if (port == DEFAULT_HTTP_PORT) return String();
    return ":" + String(port);
}

#endif // NET_PORTS_H
