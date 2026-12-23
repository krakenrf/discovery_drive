# Discovery Drive Firmware

Firmware for the Discovery Drive rotator

For the ESP32-S3. (Select ESP32S3 Dev Module in Arduno IDE)

Enable USB-CDC On Boot, and USB Mode: USB-OTG (TinyUSB) to enable serial over USB

Partition Scheme - Minimal SPIFFS (1.9MB APP with OTA/128KB SPIFFS)

## WiFi recovery

If the device cannot join its saved WiFi network (wrong password, network
renamed, router replaced), use one of the following.

**Automatic hotspot fallback.** After about 3 minutes without a WiFi
connection the device starts its own hotspot, `discoverydrive_HOTSPOT`
(password `discoverydrive`). Connect to it, browse to `http://192.168.4.1`, and
re-enter your network credentials under WiFi Setup. The device keeps retrying
the saved network in the background and turns the hotspot off again once it
reconnects, so a router that is merely slow to boot after a power cut needs no
action.

**USB serial recovery.** Connect the device over USB and open a serial terminal
at 19200 baud. Send `WIFI_RESET` to clear the saved WiFi credentials (and any
persistent `WIFI_OFF_P` setting); the device restarts straight into hotspot
mode and prints the hotspot name and password. Other useful commands:
`STATUS` shows the current WiFi mode, IP address and MAC address, and `RESET_WEB_PW` clears
a forgotten web interface login. When a login is set, the whole web interface
needs it, including STOP and file and firmware uploads; the rotctl port does
not use it. Rotctl over WiFi can be switched off under "Web Connection Setup"
(it is on by default), which closes that port. If the web interface does not
answer after the HTTP or rotctl port was changed, `PORTS_RESET` sets both back
to the defaults (HTTP 80, rotctl 4533) and restarts. The page's STOP and HARD
STOP buttons also send their request to a second port, normally the HTTP
port + 1 (81 by default; `STATUS` shows it as "Stop Port"), so they get through
while the main web server is busy, e.g. during an upload. If only the HTTP port
is reachable (firewall, port forward), they still work through it as before.

**Last resort.** Reflash the firmware from the Arduino IDE with Tools > "Erase
All Flash Before Sketch Upload" set to Enabled. This wipes all settings,
including calibration and offsets, so the device must be set up again
afterwards, and the web UI files must be uploaded again with the LittleFS
upload tool.

## Updating firmware from the command line

`scripts/dd_update_firmware.py` installs a firmware file,
`discovery_drive.ino.bin`, over USB without the Arduino IDE. It needs Python 3
and esptool (`pip install esptool`). Connect the device with a USB data cable
and run:

```
python scripts/dd_update_firmware.py          (finds the port by itself)
python scripts/dd_update_firmware.py COM5     (or /dev/ttyACM0 on Linux)
```

The script asks where `discovery_drive.ino.bin` is. Press Enter to use the one
next to the script, or type or drag in its path (a folder containing it also
works). To skip the question, give the file with
`--app path/to/discovery_drive.ino.bin`. When the script is not run from a
terminal, it uses the file next to the script.

Only the application and the boot-slot selector are written, so settings,
calibration and the web UI files are kept. The rotator restarts and the motors
stop during the update. Add `--dry-run` to check the file and print the
esptool command without running it. If flashing fails, hold the BOOT button
while plugging in the USB cable and run the command again; afterwards
power-cycle the rotator if it does not start by itself.

To update over WiFi instead, see "Updating over WiFi" below.

## Updating over WiFi

Get the files with the green "Code" button > "Download ZIP" on the GitHub
repository page (or with `git clone`). The firmware is
`build/esp32.esp32.esp32s3/discovery_drive.ino.bin`, and the web interface
files are the four files in `data/`: `index.html`, `script.js`, `styles.css`
and `Logo-Circle-Cream.png`. Do not use the browser's "Save link as" or "Save
page as" on GitHub's file list: that saves a GitHub web page under the file's
name, not the file itself. To download a single file, open it on GitHub and
use its "Download raw file" button.

Open `http://<device>/ota`. Under Firmware Update, choose
`discovery_drive.ino.bin` and press "Upload Firmware". Wait for the rotator to
restart, open `http://<device>/ota` again and, under Web Assets Update, upload
the web interface files one at a time with "Upload File". Then reload the main
page with Ctrl+F5.

The rotator refuses a file that is a saved web page or that does not fit. A 
refused file leaves the copy on the rotator unchanged.

## Wind stow direction

With Emergency Wind Stow on, the rotator moves to elevation 0 and turns to an
azimuth worked out from the wind direction (the direction the wind comes from,
as WeatherAPI.com reports it) when the wind is over the thresholds. Wind-Based
Home Position uses the same azimuth for HOME, auto-home and wind tracking.
"Wind Stow Direction" in the Wind Safety Configuration table sets how far that
azimuth is turned from the wind direction: 90 (the default, "Dish") puts a dish
edge-on to the wind, 180 ("Yagi") points the antenna downwind with the boom
along the wind, and 0 points it into the wind. Any whole number from 0 to 359
can be set under "Custom...". `STATUS` on the serial port shows it as "Wind
Stow Offset".

## EMC test mode

The EMC test mode is only present in a special EMC test build. The standard
firmware leaves it out, because the RF test library it needs reserves about
42 KB of RAM whenever it is linked, which leaves too little free memory for
WiFi in normal operation. To make the EMC test build, set `EMC_TEST_BUILD` to
`1` in `emc_test.h` (or pass `-DEMC_TEST_BUILD=1` to the compiler), install the
EMC_RFTest library (see below) and build as usual. In the standard firmware
`/enterEmcMode` answers that the mode is not included.

With the EMC test build, browse to `http://<device>/enterEmcMode` (e.g.
`http://discoverydrive.local/enterEmcMode`). The device reboots into a minimal
test interface (motors disabled) from which a continuous test transmission can
be started on a chosen 2.4 GHz channel with 0-20 dB TX attenuation. Selectable
test signals: CW carrier (unmodulated), 802.11b (11 Mbps CCK), 802.11g
(54 Mbps OFDM), or 802.11n (MCS7 HT20) modulated packets at continuous duty
cycle. The signal transmits until power cycle; the "Clear EMC Test Mode Flag"
button followed by Reboot returns the device to the normal interface. There is
deliberately no button for this in the main UI.

## Library for the EMC test build: EMC_RFTest

The standard firmware does not need this library. The EMC test build
(`EMC_TEST_BUILD` set to `1`) links against Espressif's precompiled RF
certification test library. Before building it, copy
`arduino_libraries/EMC_RFTest` into your Arduino sketchbook libraries folder
(e.g. `Documents/Arduino/libraries/EMC_RFTest`).

The bundled `librftest.a` matches arduino-esp32 core 3.3.5 (ESP-IDF v5.5). If
the core is updated, re-fetch it from the `esp_phy` submodule commit of the
matching ESP-IDF revision (see `arduino_libraries/EMC_RFTest/src/EMC_RFTest.h`).
