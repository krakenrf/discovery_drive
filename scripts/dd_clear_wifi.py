#!/usr/bin/env python3
"""
Discovery Drive - clear saved WiFi credentials only.

Reads the NVS partition from the device, marks the "wifi_ssid" and
"wifi_password" entries (namespace "dd") as erased, and writes the partition
back. All other settings (calibration, web password, ports, ...) are kept.
On the next boot the firmware finds no credentials and starts its
"discoverydrive_HOTSPOT" access point.

Usage:
    python dd_clear_wifi.py                 (auto-detect the USB port)
    python dd_clear_wifi.py COM3            (Windows)
    python dd_clear_wifi.py /dev/ttyACM0    (Linux/macOS)
    python dd_clear_wifi.py --file nvs.bin  (patch a dump offline, no device)

Give the port the device normally shows up on. The script restarts the
device into its bootloader by itself (the motors stop); the bootloader shows
up as a different port, which the script finds on its own.

Requires esptool >= 4 (pip install esptool). A backup of the original NVS
partition is saved as nvs_backup_<timestamp>.bin before anything is written.
"""
import argparse
import datetime
import re
import struct
import subprocess
import sys
import time

NVS_OFFSET = 0x9000
NVS_SIZE = 0x5000
NAMESPACE = b"dd"
TARGET_KEYS = {b"wifi_ssid", b"wifi_password"}

PAGE_SIZE = 4096
ENTRY_SIZE = 32
ENTRIES_PER_PAGE = 126
BITMAP_OFFSET = 32
FIRST_ENTRY_OFFSET = 64

PAGE_ACTIVE = 0xFFFFFFFE
PAGE_FULL = 0xFFFFFFFC

STATE_EMPTY = 0b11
STATE_WRITTEN = 0b10
STATE_ERASED = 0b00

ESPRESSIF_VID = 0x303A

RECOVERY = """\
If this keeps failing:
  1. Close every program that may have the port open (Arduino IDE Serial
     Monitor, rotctld, Gpredict, a terminal program) and try again.
  2. Use a short USB data cable plugged straight into the computer. The
     bootloader's USB connection is less tolerant of long cables and hubs
     than the firmware's.
  3. Unplug the USB cable. Hold down the BOOT button, plug the cable back in,
     then release BOOT. Run the script again without a port name.
"""


# --------------------------------------------------------------------------
# NVS patching
# --------------------------------------------------------------------------

def entry_state(page, i):
    byte = page[BITMAP_OFFSET + i // 4]
    return (byte >> ((i % 4) * 2)) & 0b11


def set_entry_erased(page, i):
    idx = BITMAP_OFFSET + i // 4
    page[idx] &= ~(0b11 << ((i % 4) * 2)) & 0xFF


def iter_entries(data):
    """Yield (page_no, entry_index, entry_bytes) for every written entry."""
    for p in range(len(data) // PAGE_SIZE):
        base = p * PAGE_SIZE
        state = struct.unpack_from("<I", data, base)[0]
        if state not in (PAGE_ACTIVE, PAGE_FULL):
            continue
        page = data[base:base + PAGE_SIZE]
        i = 0
        while i < ENTRIES_PER_PAGE:
            if entry_state(page, i) != STATE_WRITTEN:
                i += 1
                continue
            off = FIRST_ENTRY_OFFSET + i * ENTRY_SIZE
            e = page[off:off + ENTRY_SIZE]
            span = e[2] if 1 <= e[2] <= ENTRIES_PER_PAGE - i else 1
            yield p, i, e, span
            i += span


def key_of(e):
    return bytes(e[8:24]).split(b"\x00", 1)[0]


def patch(data):
    data = bytearray(data)
    # 1. Find the namespace index for "dd"
    ns_index = None
    for _p, _i, e, _span in iter_entries(data):
        if e[0] == 0 and e[1] == 0x01 and key_of(e) == NAMESPACE:
            ns_index = e[24]
            break
    if ns_index is None:
        raise SystemExit("Namespace 'dd' not found in NVS - nothing to do "
                         "(is this a Discovery Drive NVS partition?)")

    # 2. Mark every written entry (and its span) for the target keys erased
    cleared = []
    for p, i, e, span in list(iter_entries(data)):
        if e[0] == ns_index and key_of(e) in TARGET_KEYS:
            base = p * PAGE_SIZE
            page = data[base:base + PAGE_SIZE]
            for j in range(i, i + span):
                set_entry_erased(page, j)
            data[base:base + PAGE_SIZE] = page
            cleared.append(key_of(e).decode())
    return bytes(data), cleared


# --------------------------------------------------------------------------
# esptool
# --------------------------------------------------------------------------

def find_esptool():
    """Return (command prefix, major version) of a working esptool."""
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
    raise SystemExit("esptool not found - install it with: pip install esptool")


def run_esptool(cmd, args):
    r = subprocess.run(cmd + args)
    if r.returncode != 0:
        raise SystemExit("esptool failed (exit %d)\n\n%s" % (r.returncode, RECOVERY))


# --------------------------------------------------------------------------
# Serial port / bootloader entry
#
# The firmware's USB port (TinyUSB CDC) and the chip's ROM bootloader are two
# different USB devices, so they get different port names (e.g. COM3 and COM4
# on Windows). esptool cannot switch the running firmware into the bootloader:
# both report USB id 303A:1001, so esptool sends the reset sequence meant for
# the chip's built-in USB-Serial/JTAG, which the firmware does not act on.
# What the firmware does act on is the port being opened at 1200 baud (the
# same "touch" the Arduino IDE uses): it restarts into the bootloader. The
# two devices are told apart by their serial number: the firmware reports the
# MAC as 1CDBD48B9698, the bootloader as 1C:DB:D4:8B:96:98.
# --------------------------------------------------------------------------

def esp_ports():
    from serial.tools import list_ports
    return [p for p in list_ports.comports() if p.vid == ESPRESSIF_VID]


def describe(p):
    return "%s (serial %s)" % (p.device, p.serial_number or "none")


def is_bootloader(p):
    return ":" in (p.serial_number or "")


def mac_of(p):
    return (p.serial_number or "").replace(":", "").upper()


def same_name(a, b):
    return a.lower() == b.lower() if sys.platform == "win32" else a == b


def detect_port():
    try:
        ports = esp_ports()
    except ImportError:
        raise SystemExit("Cannot auto-detect the port: pyserial is not "
                         "installed (pip install pyserial).\nName the port, "
                         "e.g.: python dd_clear_wifi.py COM3")
    if len(ports) == 1:
        print("Found the Discovery Drive on", describe(ports[0]))
        return ports[0].device
    if not ports:
        raise SystemExit("No Espressif USB device (VID 303A) found. Check that "
                         "the Discovery Drive is connected\nwith a USB data "
                         "cable, or name the port, e.g.: python "
                         "dd_clear_wifi.py COM3")
    raise SystemExit("More than one Espressif USB device is connected:\n  "
                     + "\n  ".join(describe(p) for p in ports)
                     + "\nUnplug the others, or name the port.")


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
    try:
        before = esp_ports()
    except ImportError:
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
        print("The device is already in its bootloader on", describe(me))
        return me.device

    print("Restarting the device into its bootloader (the motors stop)...")
    known = set((p.device, p.serial_number) for p in before)
    err = touch_1200(me.device)

    deadline = time.time() + timeout
    cur = before
    while time.time() < deadline:
        time.sleep(0.25)
        cur = esp_ports()
        boot = [p for p in cur if is_bootloader(p)
                and (p.device, p.serial_number) not in known]
        match = [p for p in boot if mac_of(p) == mac_of(me)]
        if boot:
            found = (match or boot)[0]
            print("Bootloader found on", describe(found))
            time.sleep(1.5)  # let the OS finish setting the new port up
            return found.device

    if any((p.device, p.serial_number) == (me.device, me.serial_number) for p in cur):
        raise SystemExit("The device did not restart into its bootloader"
                         + (" (%s)" % err if err else "") + ".\n\n" + RECOVERY)
    raise SystemExit("The device restarted, but its bootloader did not come up "
                     "properly on USB"
                     + (" (seen: %s)" % ", ".join(describe(p) for p in cur) if cur else "")
                     + ".\nUnplug it from USB and power, plug it back in, and "
                     "try again.\n\n" + RECOVERY)


# --------------------------------------------------------------------------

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
    ap.add_argument("--file", help="patch an NVS dump file offline instead")
    a = ap.parse_args()

    if a.file:
        with open(a.file, "rb") as f:
            data = f.read()
        new, cleared = patch(data)
        out = a.file.rsplit(".", 1)[0] + "_nowifi.bin"
        with open(out, "wb") as f:
            f.write(new)
        print("Cleared:", ", ".join(cleared) or "(no WiFi entries found)")
        print("Wrote", out)
        return

    esptool, major = find_esptool()
    if major >= 5:
        read, write, read_mac = "read-flash", "write-flash", "read-mac"
        no_reset, hard_reset = "no-reset", "hard-reset"
    else:
        read, write, read_mac = "read_flash", "write_flash", "read_mac"
        no_reset, hard_reset = "no_reset", "hard_reset"

    port = enter_bootloader(a.port or detect_port())

    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    backup = "nvs_backup_%s.bin" % stamp
    common = ["--chip", "esp32s3", "-p", port]

    # --after no-reset: stay in the bootloader, so that its port is still
    # there for the next esptool run.
    print("Reading NVS partition...")
    run_esptool(esptool, common + ["--after", no_reset, read,
                                   hex(NVS_OFFSET), hex(NVS_SIZE), backup])
    with open(backup, "rb") as f:
        data = f.read()

    new, cleared = patch(data)
    if not cleared:
        print("No saved WiFi credentials found - the device should already "
              "start in hotspot mode.\nRestarting it...")
        run_esptool(esptool, common + ["--after", hard_reset, read_mac])
        return
    patched = "nvs_patched_%s.bin" % stamp
    with open(patched, "wb") as f:
        f.write(new)

    print("Clearing:", ", ".join(cleared))
    run_esptool(esptool, common + ["--after", hard_reset, write,
                                   hex(NVS_OFFSET), patched])
    print("\nDone. The Discovery Drive is rebooting and will start "
          "the 'discoverydrive_HOTSPOT' access point.\nOriginal NVS backed up "
          "to", backup)


if __name__ == "__main__":
    main()
