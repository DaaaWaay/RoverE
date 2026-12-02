# Rover V4.0 — Windows Controller User Guide

## 1. 

```bat
py -3.12 -m venv .venv
.venv\Scripts\python.exe -m pip install --upgrade pip
.venv\Scripts\python.exe -m pip install bleak
```

## 2. Start the controller

Turn on Bluetooth on your PC and power on the Pico W. Keep the motor power off until the connection is established and the Rover is ready for a safe test.
 run:

```bat
.venv\Scripts\python.exe BLE_ctrl_V4_win.py
```

The controller automatically scans for `ROVER_BLE`. Wait until ACK messages appear and the status is `OK`. Keep the terminal window focused while driving.

For future sessions, simply repeat the launch command. Installation is only required once. If the device is not found, check Bluetooth, Pico power and whether another controller is connected.

## 3. Keyboard controls

| Key | Action |
| --- | --- |
| W / Up arrow | Increase forward throttle by 10 percentage points |
| S / Down arrow | Increase reverse throttle by 10 percentage points |
| A / Left arrow | Increase left steering by 20 percentage points |
| D / Right arrow | Increase right steering by 20 percentage points |
| 1–9 | Set throttle magnitude to 10–90% in the current direction (forward from rest) |
| T | Full forward throttle (100%); resets steering |
| Space | Stop; reset throttle and steering to zero |
| Q / Ctrl+C | Exit the controller |
