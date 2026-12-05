Discovery Drive USB Scripts
===========================

This folder has two scripts that work over the USB-C cable, on Windows and on Linux (including a Raspberry Pi):

  dd_clear_wifi.py        Clears the saved WiFi name and password, so the Discovery Drive starts its own hotspot again.
  dd_update_firmware.py   Installs a new firmware file (discovery_drive.ino.bin).

Both scripts keep all your other settings (calibration, offsets, web login, ports).

While a script runs, the Discovery Drive restarts and the motors stop. Make sure the dish can safely stop where it is.


Before You Start (both scripts)
-------------------------------

1) Plug a short data USB-C cable from a PC or Raspberry Pi into the USB-C port on the Discovery Drive. Plug it straight into the computer, not through a hub. A long cable or a charge-only cable will not work reliably.
2) Close any program that is using the Discovery Drive's serial port (Arduino IDE Serial Monitor, rotctld, Gpredict, a terminal program).

Windows:

1) Open PowerShell.
2) Install Python if you haven't already with "winget install Python.Python.3.14". Close PowerShell and open it again afterwards so that the "python" command is found.
3) Install esptool with "pip install esptool".
4) Go to this folder, for example "cd C:\discovery_drive\scripts".

Linux / Raspberry Pi:

1) Open a terminal.
2) Install Python if you haven't already with "sudo apt install python3 python3-venv".
3) Create a Python environment and install esptool into it:
       python3 -m venv ~/dd-venv
       ~/dd-venv/bin/pip install esptool
4) Allow your user to use serial ports with "sudo usermod -aG dialout $USER", then log out and back in. (This is only needed once.)
5) Go to this folder, for example "cd ~/discovery_drive/scripts".

In the commands below, Windows users type "python" and Linux users type "~/dd-venv/bin/python".


How to Reset the WiFi Credentials if You've Entered Them Incorrectly
--------------------------------------------------------------------

Windows:

1) Run "python dd_clear_wifi.py". The script finds the Discovery Drive by itself.
2) If it says more than one device was found, check Device Manager (under "Ports (COM & LPT)") to see what COM port number your Discovery Drive has connected to, and run "python dd_clear_wifi.py COM3" (replacing COM3 with the COM number you found).

Linux / Raspberry Pi:

1) Run "~/dd-venv/bin/python dd_clear_wifi.py". The script finds the Discovery Drive by itself.
2) If it says more than one device was found, run "ls /dev/ttyACM*" to see the port name, and run "~/dd-venv/bin/python dd_clear_wifi.py /dev/ttyACM0" (replacing /dev/ttyACM0 with the name you found).

What happens:

1) The script restarts the Discovery Drive into its bootloader. The bootloader appears as a different port (for example COM4 instead of COM3); the script finds it by itself.
2) It saves a backup of the settings as nvs_backup_<date>_<time>.bin in the current folder, clears the WiFi name and password, and writes the settings back.
3) It prints "Done." and the Discovery Drive reboots in hotspot mode.

Afterwards:

1) Connect your phone or PC to the WiFi network "discoverydrive_HOTSPOT" (password "discoverydrive").
2) Browse to http://192.168.4.1 and enter your WiFi name and password under WiFi Setup.
3) The nvs_backup and nvs_patched files contain your settings, including the old WiFi password. Delete them once the Discovery Drive is working again, and do not share them.


How to Update the Firmware via USB Serial
-----------------------------------------

Note that for most cases, we recommend updating using the Web OTA Firmware Updater


1) Get the new firmware file. It must be the file named discovery_drive.ino.bin (not the "merged", "bootloader" or "partitions" file).
2) Copy discovery_drive.ino.bin into this folder, next to dd_update_firmware.py.

Windows:

3) Run "python dd_update_firmware.py".

Linux / Raspberry Pi:

3) Run "~/dd-venv/bin/python dd_update_firmware.py".

Both:

4) The script asks where discovery_drive.ino.bin is. Press Enter to use the one in this folder, or type the path to the file.
5) The script restarts the Discovery Drive into its bootloader, writes the firmware (about 15 seconds) and checks it.
6) It prints "Done." and the Discovery Drive restarts with the new firmware. If it has not come back after a minute, unplug USB and power, and plug them back in.

Options:

  --app PATH      Use this firmware file (or the folder holding it) instead of asking. Example: python dd_update_firmware.py --app C:\Downloads\discovery_drive.ino.bin
  --dry-run       Check the firmware file and show what would be done, without touching the Discovery Drive.
  COM3            Put the port name at the end to choose the port yourself, as with dd_clear_wifi.py.

The firmware can also be updated over WiFi from the web interface, at http://<device address>/ota.


If Something Goes Wrong
-----------------------

"No Espressif USB device (VID 303A) found"
    The computer does not see the Discovery Drive. Try another USB-C cable (some cables only charge) and another USB port.

"python is not recognized" (Windows)
    Close PowerShell and open it again after installing Python.

"esptool not found"
    Install esptool as described under "Before You Start".

"Permission denied" on /dev/ttyACM0 (Linux)
    Add your user to the dialout group (step 4 under Linux above), then log out and back in.

"The device did not restart into its bootloader"
    Another program probably has the port open. Close it and run the script again.

"The device restarted, but its bootloader did not come up properly on USB"
    Unplug the Discovery Drive from USB and power, plug it back in, and run the script again with a shorter cable plugged straight into the computer.

If it still fails, put the Discovery Drive into its bootloader by hand:

1) Unplug the USB cable.
2) Hold down the BOOT button, plug the cable back in, then release BOOT.
3) Run the script again without a port name.
4) When the script has finished, unplug USB and power and plug them back in if the Discovery Drive does not start by itself.
