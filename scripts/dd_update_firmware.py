#!/usr/bin/env python3
"""
Discovery Drive - update the firmware over USB.

Writes a new discovery_drive.ino.bin to the Discovery Drive with esptool.
Settings, calibration and the web UI files are kept. (To update over WiFi,
use the web interface's firmware update page, http://<device>/ota.)

The rotator restarts during the update: the motors stop and any tracking
session (rotctl, Gpredict, Stellarium) is interrupted.

Usage:
    python dd_update_firmware.py                  (auto-detect the USB port)
    python dd_update_firmware.py COM3             (Windows)
    python dd_update_firmware.py /dev/ttyACM0     (Linux; macOS: /dev/cu.usbmodem...)
    python dd_update_firmware.py --app path/to/discovery_drive.ino.bin
    python dd_update_firmware.py --dry-run        (show the esptool command only)

Give the port the device normally shows up on. The script restarts the
device into its bootloader by itself; the bootloader shows up as a different
port, which the script finds on its own.

The script asks where discovery_drive.ino.bin is; press Enter to use the
one next to this script. With --app it does not ask, and when its input is
not a terminal it uses the file next to the script.

Requires esptool >= 4 (pip install esptool). Port auto-detection uses
pyserial, which esptool installs.
"""
import argparse
import os
import re
import shlex
import struct
import subprocess
import sys
import tempfile
import time

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
APP_NAME = "discovery_drive.ino.bin"
DEFAULT_APP = os.path.join(SCRIPT_DIR, APP_NAME)

CHIP = "esp32s3"
ESP32S3_CHIP_ID = 9          # chip id field of the ESP image header
ESPRESSIF_VID = 0x303A       # USB vendor id of the board (app and ROM bootloader)
DEFAULT_BAUD = 921600

IMAGE_MAGIC = 0xE9
APP_DESC_MAGIC = 0xABCD5432  # esp_app_desc_t, at offset 0x20 of an app image

# Flash layout (partitions.csv): 0x9000 NVS (settings, calibration),
# 0xE000 otadata, 0x10000 app0, 0x1F0000 app1, 0x3D0000 LittleFS (web UI).
# Only otadata and app0 are written; NVS and LittleFS are not touched.
OTADATA_OFFSET = 0xE000
OTADATA_SIZE = 0x2000
APP_OFFSET = 0x10000
APP_SLOT_SIZE = 0x1E0000

WARNING = """\
NOTE: the Discovery Drive restarts during the update. The motors stop and any
tracking session (rotctl, Gpredict, Stellarium) is interrupted. Make sure the
dish can safely stop where it is.
"""

RECOVERY = """\
If the USB update keeps failing:
  1. Close every program that may have the port open (Arduino IDE Serial
     Monitor, rotctld, Gpredict, a terminal program) and try again.
  2. Use a short USB data cable plugged straight into the computer. The
     bootloader's USB connection is less tolerant of long cables and hubs
     than the firmware's.
  3. Unplug the USB cable. Hold down the BOOT button, plug the cable back in,
     then release BOOT. The device is now in its bootloader (motors off).
  4. Run the same command again. The port name may have changed, so leave
     the port out to auto-detect it.
  5. After flashing, unplug USB and power-cycle the rotator if it does not
     start by itself - a chip started into the bootloader with the BOOT
     button can stay there until it is power-cycled.
"""


# --------------------------------------------------------------------------
# Firmware file
# --------------------------------------------------------------------------

def clean_path(text):
    """Normalise a typed or dropped path: quotes, ~, or a folder holding the file."""
    text = text.strip()
    if len(text) >= 2 and text[0] == text[-1] and text[0] in "\"'":
        text = text[1:-1].strip()
    path = os.path.expanduser(text)
    if os.path.isdir(path):
        path = os.path.join(path, APP_NAME)
    return os.path.abspath(path)


def choose_app(a):
    if a.app:
        return clean_path(a.app)
    if not sys.stdin.isatty():
        return DEFAULT_APP
    try:
        answer = input("Location of %s [%s]: " % (APP_NAME, DEFAULT_APP))
    except EOFError:
        # No answer to read (on Windows, stdin redirected from NUL still
        # counts as a terminal): use the default, as for piped input.
        print()
        answer = ""
    except KeyboardInterrupt:
        print()
        raise SystemExit("Cancelled - nothing was written.")
    return clean_path(answer) if answer.strip() else DEFAULT_APP


def check_app(path):
    """Exit with a clear message unless path is an ESP32-S3 application image."""
    if not os.path.isfile(path):
        raise SystemExit("%s not found at:\n  %s\nPut %s next to this script "
                         "(%s),\nor give its path:  python dd_update_firmware.py "
                         "--app PATH\nNothing was written."
                         % (APP_NAME, path, APP_NAME, SCRIPT_DIR))
    size = os.path.getsize(path)
    with open(path, "rb") as f:
        head = f.read(0x30)
    problem = None
    if size > APP_SLOT_SIZE:
        problem = ("is %d bytes, larger than the %d-byte application slot "
                   "(is this the merged image? use %s)" % (size, APP_SLOT_SIZE, APP_NAME))
    elif not head or head[0] != IMAGE_MAGIC:
        problem = "is not an ESP32 firmware image (first byte is not 0xE9)"
    elif len(head) < 14 or struct.unpack_from("<H", head, 12)[0] != ESP32S3_CHIP_ID:
        problem = "was not built for the ESP32-S3"
    elif len(head) < 0x24 or struct.unpack_from("<I", head, 0x20)[0] != APP_DESC_MAGIC:
        problem = "is not an application image (a bootloader or other file?)"
    if problem:
        raise SystemExit("%s %s.\nNothing was written." % (path, problem))
    return size


# --------------------------------------------------------------------------
# esptool
# --------------------------------------------------------------------------

def find_esptool():
    """Return (command prefix, major version) of a working esptool, or (None, None)."""
    for cmd in (["esptool"], [sys.executable, "-m", "esptool"]):
        try:
            r = subprocess.run(cmd + ["version"], stdout=subprocess.PIPE,
                               stderr=subprocess.STDOUT, encoding="utf-8",
                               errors="replace")
        except OSError:
            continue
        if r.returncode != 0:
            continue
        m = re.search(r"(\d+)\.\d+", r.stdout)
        return cmd, (int(m.group(1)) if m else 4)
    return None, None


def esptool_args(major, port, baud, files):
    """Arguments for one write-flash run, in the style of the Arduino IDE upload.

    esptool v5 renamed commands and options to dashed spellings (write-flash,
    --flash-mode, default-reset); v4 only knows the underscore spellings. v5
    still accepts the old ones with a deprecation warning, so anything not
    recognised as v5 gets the v4 spelling.
    """
    if major >= 5:
        write, fm, ff, fs = "write-flash", "--flash-mode", "--flash-freq", "--flash-size"
        before, after = "default-reset", "hard-reset"
    else:
        write, fm, ff, fs = "write_flash", "--flash_mode", "--flash_freq", "--flash_size"
        before, after = "default_reset", "hard_reset"
    args = ["--chip", CHIP, "--port", port, "--baud", str(baud),
            "--before", before, "--after", after, write,
            "-z", fm, "keep", ff, "keep", fs, "keep"]
    for off, path in files:
        args += ["0x%x" % off, path]
    return args


def show_cmd(cmd):
    if os.name == "nt":
        return subprocess.list2cmdline(cmd)
    return " ".join(shlex.quote(c) for c in cmd)


def make_blank_otadata():
    """Write OTADATA_SIZE bytes of 0xFF to a temp file and return its path.

    Why: once the device has been updated over WiFi, otadata selects app1
    (0x1F0000). An app written only to app0 (0x10000) would then never run -
    the old firmware keeps booting with no error. With both otadata entries
    blank (all 0xFF) and no factory partition in this layout, the ESP-IDF
    bootloader boots app0 and records that choice itself ("No factory image,
    trying OTA 0" in bootloader_utility.c); this is also the initial otadata
    ESP-IDF itself flashes (ota_data_initial.bin), so a later WiFi update
    works as on a new device. It is written in the same esptool run as the
    app because every extra esptool connection is another USB re-enumeration
    on this native-USB board.
    """
    fd, path = tempfile.mkstemp(prefix="dd_otadata_blank_", suffix=".bin")
    with os.fdopen(fd, "wb") as f:
        f.write(b"\xff" * OTADATA_SIZE)
    return path


# --------------------------------------------------------------------------
# Serial port
# --------------------------------------------------------------------------

def list_espressif_ports():
    """Serial ports with the Espressif USB vendor id; None if pyserial is missing."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return None
    return [p for p in list_ports.comports() if p.vid == ESPRESSIF_VID]


def describe_port(p):
    return "%s  (%s, USB %04X:%04X, serial %s)" % (
        p.device, p.description, p.vid or 0, p.pid or 0, p.serial_number or "none")


# The firmware's USB port (TinyUSB CDC) and the chip's ROM bootloader are two
# different USB devices, so they get different port names (e.g. COM3 and COM4
# on Windows). esptool cannot switch the running firmware into the bootloader:
# both report USB id 303A:1001, so esptool sends the reset sequence meant for
# the chip's built-in USB-Serial/JTAG, which the firmware does not act on.
# What the firmware does act on is the port being opened at 1200 baud (the
# same "touch" the Arduino IDE uses): it restarts into the bootloader. The
# two devices are told apart by their serial number: the firmware reports the
# MAC as 1CDBD48B9698, the bootloader as 1C:DB:D4:8B:96:98.

def is_bootloader(p):
    return ":" in (p.serial_number or "")


def mac_of(p):
    return (p.serial_number or "").replace(":", "").upper()


def same_name(a, b):
    return a.lower() == b.lower() if sys.platform == "win32" else a == b


def touch_1200(port):
    """Open the port at 1200 baud: the firmware restarts into the bootloader."""
    import serial
    try:
        s = serial.Serial()
        s.port = port
        s.baudrate = 1200
        s.dtr = False
        s.open()
        time.sleep(0.2)
        s.close()
    except (serial.SerialException, OSError) as e:
        # Expected: the port disappears under us while the device restarts.
        return str(e)
    return None


def enter_bootloader(port, timeout=15):
    """Return the port esptool should use, with the chip in its bootloader."""
    before = list_espressif_ports()
    if before is None:
        print("pyserial is not installed (pip install pyserial): cannot switch "
              "the device into its\nbootloader automatically. Trying", port,
              "as it is.")
        return port
    me = next((p for p in before if same_name(p.device, port)), None)
    if me is None:
        # Not listed as an Espressif USB port (USB-UART adapter, unusual
        # name): leave bootloader entry to esptool's own reset.
        return port
    if is_bootloader(me):
        print("The device is already in its bootloader on", describe_port(me))
        return me.device

    print("Restarting the device into its bootloader (the motors stop)...")
    known = set((p.device, p.serial_number) for p in before)
    err = touch_1200(me.device)

    deadline = time.time() + timeout
    cur = before
    while time.time() < deadline:
        time.sleep(0.25)
        cur = list_espressif_ports() or []
        boot = [p for p in cur if is_bootloader(p)
                and (p.device, p.serial_number) not in known]
        match = [p for p in boot if mac_of(p) == mac_of(me)]
        if boot:
            found = (match or boot)[0]
            print("Bootloader found on", describe_port(found))
            time.sleep(1.5)  # let the OS finish setting the new port up
            return found.device

    if any((p.device, p.serial_number) == (me.device, me.serial_number) for p in cur):
        raise SystemExit("The device did not restart into its bootloader"
                         + (" (%s)" % err if err else "")
                         + ". Nothing was written.\n\n" + RECOVERY)
    raise SystemExit("The device restarted, but its bootloader did not come up "
                     "properly on USB"
                     + (" (seen: %s)" % ", ".join(describe_port(p) for p in cur) if cur else "")
                     + ".\nNothing was written. Unplug it from USB and power, "
                     "plug it back in, and try again.\n\n" + RECOVERY)


def detect_port(dry_run):
    ports = list_espressif_ports()
    if ports is None:
        msg = ("Cannot auto-detect the port: pyserial is not installed "
               "(pip install pyserial).")
    elif len(ports) == 1:
        print("Found the Discovery Drive on", describe_port(ports[0]))
        return ports[0].device
    elif not ports:
        msg = ("No Espressif USB device (VID 303A) found. Check that the "
               "Discovery Drive is\nconnected with a USB data cable (not a "
               "charge-only cable). If it still does\nnot appear, hold the "
               "BOOT button while plugging in the USB cable.")
    else:
        msg = ("More than one Espressif USB device is connected:\n  "
               + "\n  ".join(describe_port(p) for p in ports)
               + "\nUnplug the others, or name the port.")
    if dry_run:
        print(msg + "\n(dry run: showing the command with <PORT>)\n")
        return "<PORT>"
    raise SystemExit(msg + "\nGive the port explicitly, e.g.:\n"
                     "    python dd_update_firmware.py COM3\n"
                     "    python dd_update_firmware.py /dev/ttyACM0")


# --------------------------------------------------------------------------

def flash(build, port):
    """Switch the device into its bootloader and run esptool there.

    Returns esptool's exit code.
    """
    port = enter_bootloader(port)
    print("Running:", show_cmd(build(port)), "\n")
    return subprocess.run(build(port)).returncode


def main():
    # Keep our messages in order with esptool's when output is piped/logged
    try:
        sys.stdout.reconfigure(line_buffering=True)
    except AttributeError:
        pass
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?",
                    help="serial port, e.g. COM3 or /dev/ttyACM0 (default: auto-detect)")
    ap.add_argument("--app", metavar="FILE",
                    help="the %s to install, or the folder holding it "
                    "(default: ask; Enter means the one next to this script)" % APP_NAME)
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD,
                    help="baud rate (default %d)" % DEFAULT_BAUD)
    ap.add_argument("--dry-run", action="store_true",
                    help="check the file and print the esptool command "
                    "without running it")
    a = ap.parse_args()

    app = choose_app(a)
    size = check_app(app)

    print()
    print(WARNING)
    print("Firmware: %s  (%d bytes)" % (app, size))
    print("The script also resets the boot-slot selector, so that the new "
          "firmware is the\none that starts.\n")

    esptool, major = find_esptool()
    if esptool is None:
        if not a.dry_run:
            raise SystemExit("esptool not found - install it with: pip install esptool")
        print("(esptool is not installed; showing the esptool v4 spelling, "
              "which v5 also accepts)")
        esptool, major = [sys.executable, "-m", "esptool"], 4

    port = a.port or detect_port(a.dry_run)

    if a.dry_run:
        files = [(OTADATA_OFFSET, "<temp file: %d bytes of 0xFF>" % OTADATA_SIZE),
                 (APP_OFFSET, app)]
        cmd = esptool + esptool_args(major, port, a.baud, files)
        print("Dry run - would run (esptool v%d):\n  %s" % (major, show_cmd(cmd)))
        print("(The real run first restarts the device into its bootloader "
              "and uses the\nbootloader's port, which usually has a different "
              "name.)")
        return

    otadata = make_blank_otadata()
    try:
        files = [(OTADATA_OFFSET, otadata), (APP_OFFSET, app)]
        rc = flash(lambda p: esptool + esptool_args(major, p, a.baud, files), port)
    except KeyboardInterrupt:
        print("\nInterrupted. If flashing had started, run the command again "
              "before using the\nrotator.\n\n" + RECOVERY)
        raise SystemExit(1)
    finally:
        try:
            os.remove(otadata)
        except OSError:
            pass

    if rc != 0:
        print("\n" + RECOVERY)
        raise SystemExit("Firmware update over USB failed.")

    print("\nDone. The Discovery Drive is restarting with the new firmware.")
    print("If it does not come back within a minute (no web UI, no serial "
          "output), unplug\nUSB and power-cycle the rotator - after a USB "
          "flash the chip can stay in the\nbootloader until it is "
          "power-cycled.")


if __name__ == "__main__":
    main()
