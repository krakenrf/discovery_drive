/*
 * Firmware for the discovery-drive satellite dish rotator.
 * Storage status - whether the settings store (NVS) opened and the LittleFS
 * filesystem mounted at boot.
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

#ifndef STORAGE_STATUS_H
#define STORAGE_STATUS_H

#include <atomic>

// The one record of both results, set in setup() from preferences.begin() and
// LittleFS.begin(true). Neither failure stops the firmware: without the settings
// store it runs on defaults and cannot save changes; without the filesystem only
// the web page files are missing ("/" answers with a page built into the
// firmware). The filesystem flag is also set when a web-file upload mounts the
// filesystem on its retry; it never goes back to false. Read by the web server
// (/status, static files, uploads) and the serial STATUS output.
class StorageStatus {
public:
    static bool nvsOk() { return _nvsOk.load(); }
    static bool fsMounted() { return _fsMounted.load(); }
    static void setNvsOk(bool ok) { _nvsOk.store(ok); }
    static void setFsMounted(bool mounted) { _fsMounted.store(mounted); }

private:
    static inline std::atomic<bool> _nvsOk{false};
    static inline std::atomic<bool> _fsMounted{false};
};

#endif // STORAGE_STATUS_H
