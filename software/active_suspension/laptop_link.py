"""Laptop side of the active suspension WiFi link.

Run on the laptop (normal Python 3, no extra packages):
    python laptop_link.py                 # Pico in "ap" mode (IP 192.168.4.1)
    python laptop_link.py --ip 10.0.0.42  # Pico in "station" mode (IP printed by the Pico)

It saves everything the Pico sends to logs/suspension_<date>_<time>.csv
and lets you type commands to the Pico:

    get                    show all current settings
    set pitch_kp 1.5       change a value (see list below)
    set pitch_kp 1.5 pitch_ki 0.2   several at once
    lock / unlock          hold servos at centre / run active suspension
    reset                  clear the PID integrals
    zero                   re-centre the IMU: the current angle becomes "level"
    drive 0.3 0.3          left/right motor speed -1..1 (only runs for 0.5 s -
                           use laptop_gui.py to actually drive)
    show                   show the latest data row
    quit                   stop and close the log file

Settings for "set":  pitch_kp pitch_ki pitch_kd pitch_max
                     roll_kp  roll_ki  roll_kd  roll_max
                     heave_kp heave_ki heave_kd heave_max
                     target_pitch target_roll  pitch_zero roll_zero
                     flip_pitch flip_roll swap_axes upside_down   (0 or 1)
                     imu_fwd_m imu_left_m   (IMU position from tilt centre, m)
                     fl_center fl_travel  fr_center fr_travel   (servo origin
                     rl_center rl_travel  rr_center rr_travel    and +- range)

Changes are lost when the Pico restarts - copy good values into main.py.
"""

import argparse
import os
import socket
import threading
import time

# Must match DATA_COLUMNS in main.py on the Pico.
DATA_COLUMNS = ("time_ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,"
                "pitch_deg,roll_deg,vz_ms,pitch_drift_dps,roll_drift_dps,"
                "fl_deg,fr_deg,rl_deg,rr_deg,locked,drive_left,drive_right")


def main():
    parser = argparse.ArgumentParser(description="Active suspension WiFi link")
    parser.add_argument("--ip", default="192.168.4.1", help="Pico IP address")
    parser.add_argument("--port", type=int, default=4210, help="UDP port (UDP_PORT in main.py)")
    parser.add_argument("--dir", default="logs", help="folder for log files")
    args = parser.parse_args()

    pico = (args.ip, args.port)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("", 0))
    sock.settimeout(0.5)

    os.makedirs(args.dir, exist_ok=True)
    log_path = os.path.join(args.dir, time.strftime("suspension_%Y%m%d_%H%M%S.csv"))
    log = open(log_path, "w", buffering=1)  # line-buffered: each row is saved straight away
    log.write("pc_time_s," + DATA_COLUMNS + "\n")

    running = threading.Event()
    running.set()
    latest = {"row": None, "count": 0, "time": 0.0}

    def receive():
        """Background thread: saves data rows, prints replies from the Pico."""
        while running.is_set():
            try:
                data, _addr = sock.recvfrom(1024)
            except socket.timeout:
                continue
            except OSError:
                continue  # e.g. Windows "connection reset" while the Pico is off
            text = data.decode(errors="replace").strip()
            if text.startswith("D,"):
                log.write("%.3f,%s\n" % (time.time(), text[2:]))
                latest["row"] = text[2:]
                latest["count"] += 1
                latest["time"] = time.time()
            else:
                print("\n[pico] " + text.replace(" | ", "\n       ") + "\n> ", end="", flush=True)

    def keep_alive():
        """Background thread: tells the Pico where to send data, every second."""
        while running.is_set():
            try:
                sock.sendto(b"hello", pico)
            except OSError:
                pass  # WiFi not up yet - keep trying
            time.sleep(1.0)

    receiver = threading.Thread(target=receive, daemon=True)
    receiver.start()
    threading.Thread(target=keep_alive, daemon=True).start()

    print("Talking to Pico at %s:%d" % pico)
    print("Logging to", log_path)
    print("Commands: get, set <name> <value>, lock, unlock, reset, show, quit")

    try:
        while True:
            cmd = input("> ").strip()
            if not cmd:
                continue
            if cmd in ("quit", "exit"):
                break
            if cmd == "show":
                if latest["row"] is None:
                    print("No data yet - is the laptop on the Pico's WiFi?")
                else:
                    age = time.time() - latest["time"]
                    print("%d rows logged, last one %.1f s ago" % (latest["count"], age))
                    for name, value in zip(DATA_COLUMNS.split(","), latest["row"].split(",")):
                        print("  %-16s %s" % (name, value))
                continue
            sock.sendto(cmd.encode(), pico)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        running.clear()
        receiver.join(2.0)  # let the receive thread finish before closing the file
        log.close()
        sock.close()
        print("\nSaved %d rows to %s" % (latest["count"], log_path))


if __name__ == "__main__":
    main()
