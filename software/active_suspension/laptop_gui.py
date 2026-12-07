"""Simple laptop GUI for the active suspension (Pico WH over WiFi).

    python laptop_gui.py                  # Pico in "ap" mode (IP 192.168.4.1)
    python laptop_gui.py --ip 10.0.0.42   # Pico in "station" mode

* Boxes for every PID value + target angles, and each servo's origin (centre
  angle) and range (+- travel). The "Apply" buttons send them to the Pico.
  Tip: lock the servos, then adjust the origins - locked servos sit at their origin.
* IMU panel: flip / swap / upside-down for how the IMU is mounted, and its
  position from the centre the body tilts about. "Zero IMU here": park the
  robot level and press it - the current angle becomes 0.
* Lock / Unlock / Reset buttons.
* Live plot of the last 10 s of pitch, roll and heave (vertical speed).
* Drive the rover: W/A/S/D or arrow keys, Space = stop, speed slider.
  The rover stops if this window loses focus, is closed, or WiFi drops.
* Nothing is saved until you press "Save last 10 s": that writes the last
  10 s of everything the Pico sent to logs/suspension_<date>_<time>.csv

Needs matplotlib (pip install matplotlib). tkinter comes with Python.
Changes are lost when the Pico restarts - copy good values into main.py.
"""

import argparse
import collections
import os
import queue
import socket
import threading
import time
import tkinter as tk
from tkinter import ttk

from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

from laptop_link import DATA_COLUMNS

PLOT_SECONDS = 10
SAVE_SECONDS = 10  # how much the "Save last 10 s" button saves
PLOT_REFRESH_MS = 100   # redraw the plot 10 times a second
REPLY_TIMEOUT_S = 1.5   # warn if the Pico doesn't answer a command within this

# Column positions in a data row (see DATA_COLUMNS)
COL = {name: i for i, name in enumerate(DATA_COLUMNS.split(","))}

PID_AXES = ("pitch", "roll", "heave")
PID_GAINS = ("kp", "ki", "kd", "max")
CORNERS = ("fl", "fr", "rl", "rr")  # same order as CORNER_NAMES in main.py


class SuspensionGui:
    def __init__(self, root, pico_ip, port, log_dir):
        self.root = root
        self.pico = (pico_ip, port)
        root.title("Active suspension - Pico %s" % pico_ip)

        # ---- Network ----
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", 0))
        self.sock.settimeout(0.5)
        self.log_dir = log_dir

        # Shared between the receive thread and the GUI
        self.lock = threading.Lock()
        self.points = collections.deque(maxlen=60 * (PLOT_SECONDS + 2))  # (t_s, pitch, roll, vz)
        self.recent_rows = collections.deque()  # (pc time, row text) for the last SAVE_SECONDS
        self.rows = 0
        self.last_row_time = 0.0
        self.last_locked = None
        self.last_angles = None  # latest servo angles (text), FL FR RL RR
        self.last_drive = None   # latest actual motor speeds (left, right)
        self.replies = queue.Queue()  # text replies from the Pico, handled by the GUI

        self.waiting_since = None  # time a command was sent, until the reply comes
        self.got_settings = False
        self.rate_rows = 0
        self.rate_time = time.time()
        self.rate = 0.0

        self.build_widgets()

        self.running = threading.Event()
        self.running.set()
        self.receiver = threading.Thread(target=self.receive_loop, daemon=True)
        self.receiver.start()
        threading.Thread(target=self.keep_alive_loop, daemon=True).start()

        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(PLOT_REFRESH_MS, self.refresh)

    # ------------------------------------------------------------------ layout
    def build_widgets(self):
        left = ttk.Frame(self.root, padding=10)
        left.grid(row=0, column=0, sticky="n")

        # PID table
        pid_box = ttk.LabelFrame(left, text="PID settings", padding=8)
        pid_box.grid(row=0, column=0, sticky="ew")
        for c, gain in enumerate(PID_GAINS):
            ttk.Label(pid_box, text=gain.capitalize()).grid(row=0, column=c + 1)
        self.pid_entries = {}
        for r, axis in enumerate(PID_AXES):
            ttk.Label(pid_box, text=axis.capitalize()).grid(row=r + 1, column=0, sticky="w", padx=(0, 6))
            for c, gain in enumerate(PID_GAINS):
                var = tk.StringVar()
                ttk.Entry(pid_box, textvariable=var, width=7).grid(row=r + 1, column=c + 1, padx=2, pady=2)
                self.pid_entries["%s_%s" % (axis, gain)] = var

        # Targets (sent together with the PID values)
        tgt_box = ttk.LabelFrame(left, text="Target angle (deg)", padding=8)
        tgt_box.grid(row=1, column=0, sticky="ew", pady=(8, 0))
        for c, name in enumerate(("target_pitch", "target_roll")):
            ttk.Label(tgt_box, text=name.split("_")[1].capitalize()).grid(row=0, column=2 * c, padx=(0, 4))
            var = tk.StringVar()
            ttk.Entry(tgt_box, textvariable=var, width=7).grid(row=0, column=2 * c + 1, padx=(0, 12))
            self.pid_entries[name] = var
        ttk.Button(left, text="Apply PID + targets", command=lambda: self.apply(self.pid_entries)).grid(
            row=2, column=0, sticky="ew", padx=2, pady=(4, 0))

        # Servo origin (centre angle) and range (+- travel)
        servo_box = ttk.LabelFrame(left, text="Servos (deg)", padding=8)
        servo_box.grid(row=3, column=0, sticky="ew", pady=(8, 0))
        for c, title in enumerate(("Origin", "Range ±", "Now")):
            ttk.Label(servo_box, text=title).grid(row=0, column=c + 1)
        self.servo_entries = {}
        self.servo_now = []
        for r, corner in enumerate(CORNERS):
            ttk.Label(servo_box, text=corner.upper()).grid(row=r + 1, column=0, sticky="w", padx=(0, 6))
            for c, what in enumerate(("center", "travel")):
                var = tk.StringVar()
                ttk.Entry(servo_box, textvariable=var, width=7).grid(row=r + 1, column=c + 1, padx=2, pady=2)
                self.servo_entries["%s_%s" % (corner, what)] = var
            now = ttk.Label(servo_box, text="-", width=6, anchor="e", foreground="gray")
            now.grid(row=r + 1, column=3, padx=(6, 0))
            self.servo_now.append(now)
        ttk.Button(left, text="Apply servos", command=lambda: self.apply(self.servo_entries)).grid(
            row=4, column=0, sticky="ew", padx=2, pady=(4, 0))

        # IMU mounting, offset and zero (re-centre)
        imu_box = ttk.LabelFrame(left, text="IMU", padding=8)
        imu_box.grid(row=5, column=0, sticky="ew", pady=(8, 0))
        self.imu_entries = {}
        checks = (("flip_pitch", "Flip pitch"), ("flip_roll", "Flip roll"),
                  ("swap_axes", "Swap pitch/roll"), ("upside_down", "Upside down"))
        for i, (name, text) in enumerate(checks):
            var = tk.IntVar()
            ttk.Checkbutton(imu_box, text=text, variable=var).grid(row=i // 2, column=(i % 2) * 2,
                                                                   columnspan=2, sticky="w")
            self.imu_entries[name] = var
        for c, (name, text) in enumerate((("imu_fwd_m", "Fwd (m)"), ("imu_left_m", "Left (m)"))):
            ttk.Label(imu_box, text=text).grid(row=2, column=2 * c, sticky="w", pady=(4, 0))
            var = tk.StringVar()
            ttk.Entry(imu_box, textvariable=var, width=7).grid(row=2, column=2 * c + 1, sticky="w", pady=(4, 0))
            self.imu_entries[name] = var
        ttk.Label(imu_box, text="(IMU position from the centre the body tilts about)",
                  foreground="gray").grid(row=3, column=0, columnspan=4, sticky="w")
        ttk.Button(imu_box, text="Apply IMU", command=lambda: self.apply(self.imu_entries)).grid(
            row=4, column=0, columnspan=4, sticky="ew", pady=(4, 0))
        ttk.Button(imu_box, text="Zero IMU here", command=lambda: self.send("zero")).grid(
            row=5, column=0, columnspan=2, sticky="ew", padx=(0, 2), pady=(4, 0))
        ttk.Button(imu_box, text="Clear zero", command=lambda: self.send("set pitch_zero 0 roll_zero 0")).grid(
            row=5, column=2, columnspan=2, sticky="ew", padx=(2, 0), pady=(4, 0))
        self.zero_label = ttk.Label(imu_box, text="Zero: ?", foreground="gray")
        self.zero_label.grid(row=6, column=0, columnspan=4, sticky="w", pady=(4, 0))
        imu_box.columnconfigure((1, 3), weight=1)

        # All boxes, so a reply from the Pico can fill any of them
        self.entries = dict(self.pid_entries)
        self.entries.update(self.servo_entries)
        self.entries.update(self.imu_entries)

        # Buttons
        btns = ttk.Frame(left)
        btns.grid(row=6, column=0, sticky="ew", pady=(8, 0))
        ttk.Button(btns, text="Read from Pico", command=lambda: self.send("get")).grid(
            row=0, column=0, sticky="ew", padx=2, pady=2)
        ttk.Button(btns, text="Reset PID integrals", command=lambda: self.send("reset")).grid(
            row=0, column=1, sticky="ew", padx=2, pady=2)
        ttk.Button(btns, text="Lock servos", command=lambda: self.send("lock")).grid(
            row=1, column=0, sticky="ew", padx=2, pady=2)
        ttk.Button(btns, text="Unlock servos", command=lambda: self.send("unlock")).grid(
            row=1, column=1, sticky="ew", padx=2, pady=2)
        ttk.Button(btns, text="Save last %d s" % SAVE_SECONDS, command=self.save_recent).grid(
            row=2, column=0, columnspan=2, sticky="ew", padx=2, pady=2)
        btns.columnconfigure((0, 1), weight=1)

        # Status
        self.lock_label = tk.Label(left, text="Servos: ?", font=("Segoe UI", 12, "bold"))
        self.lock_label.grid(row=7, column=0, sticky="w", pady=(12, 0))
        self.data_label = ttk.Label(left, text="Waiting for data...")
        self.data_label.grid(row=8, column=0, sticky="w", pady=(4, 0))
        self.msg_label = tk.Label(left, text="", wraplength=300, justify="left")
        self.msg_label.grid(row=9, column=0, sticky="w", pady=(4, 0))
        self.save_label = ttk.Label(left, text="Nothing saved yet", foreground="gray")
        self.save_label.grid(row=10, column=0, sticky="w", pady=(12, 0))

        # Drive panel (under the plot)
        drive_box = ttk.LabelFrame(self.root, text="Drive", padding=8)
        drive_box.grid(row=1, column=1, sticky="ew", padx=10, pady=(0, 10))
        ttk.Label(drive_box, text="Speed %").grid(row=0, column=0, sticky="w")
        self.speed = tk.Scale(drive_box, from_=0, to=100, orient="horizontal", length=200)
        self.speed.set(40)
        self.speed.grid(row=0, column=1, sticky="w", padx=(4, 16))
        ttk.Label(drive_box, text="W/S or ↑/↓ = forward/back   A/D or ←/→ = turn   Space = stop\n"
                                  "(100% = the motors' rated voltage. Click the plot first if you were "
                                  "typing in a box.)", foreground="gray").grid(row=0, column=2, sticky="w")
        tk.Button(drive_box, text="STOP", bg="#d9534f", fg="white", font=("Segoe UI", 11, "bold"),
                  width=8, command=self.stop_driving).grid(row=0, column=3, rowspan=2, padx=(16, 0))
        self.drive_label = ttk.Label(drive_box, text="Motors: -")
        self.drive_label.grid(row=1, column=0, columnspan=3, sticky="w")
        drive_box.columnconfigure(2, weight=1)

        # Keyboard driving
        self.keys_down = set()
        self.root.bind("<KeyPress>", self.key_down)
        self.root.bind("<KeyRelease>", self.key_up)
        self.root.bind("<FocusOut>", lambda e: self.keys_down.clear())  # window left: stop

        # Plot
        fig = Figure(figsize=(8, 5), dpi=100)
        self.axes = fig.subplots(3, 1, sharex=True)
        labels = (("Pitch (deg)", "tab:blue"), ("Roll (deg)", "tab:orange"), ("Heave vz (m/s)", "tab:green"))
        self.lines = []
        for ax, (label, colour) in zip(self.axes, labels):
            (line,) = ax.plot([], [], color=colour, linewidth=1.5)
            ax.set_ylabel(label)
            ax.grid(True, alpha=0.3)
            ax.axhline(0, color="gray", linewidth=0.8)
            self.lines.append(line)
        self.axes[-1].set_xlim(-PLOT_SECONDS, 0)
        self.axes[-1].set_xlabel("Time (s)")
        fig.tight_layout()
        self.canvas = FigureCanvasTkAgg(fig, master=self.root)
        self.canvas.get_tk_widget().grid(row=0, column=1, sticky="nsew")
        # Clicking the plot takes the keyboard away from any settings box
        self.canvas.get_tk_widget().bind("<Button-1>", lambda e: self.root.focus_set())
        left.grid(rowspan=2)
        self.root.columnconfigure(1, weight=1)
        self.root.rowconfigure(0, weight=1)

    # ------------------------------------------------------------------ network (background threads)
    def receive_loop(self):
        while self.running.is_set():
            try:
                data, _addr = self.sock.recvfrom(1024)
            except socket.timeout:
                continue
            except OSError:
                continue  # e.g. Windows "connection reset" while the Pico is off
            text = data.decode(errors="replace").strip()
            if not text.startswith("D,"):
                self.replies.put(text)
                continue
            row = text[2:]
            now = time.time()
            with self.lock:
                self.recent_rows.append((now, row))
                while self.recent_rows[0][0] < now - SAVE_SECONDS:
                    self.recent_rows.popleft()  # older than 10 s - forget it
            v = row.split(",")
            try:
                point = (int(v[COL["time_ms"]]) / 1000.0, float(v[COL["pitch_deg"]]),
                         float(v[COL["roll_deg"]]), float(v[COL["vz_ms"]]))
                locked = v[COL["locked"]] == "1"
                angles = [v[COL["%s_deg" % c]] for c in CORNERS]
                drive = (float(v[COL["drive_left"]]), float(v[COL["drive_right"]]))
            except (ValueError, IndexError):
                continue  # damaged row: don't plot it
            with self.lock:
                if self.points and point[0] < self.points[-1][0]:
                    self.points.clear()  # Pico restarted (its clock went back to 0)
                self.points.append(point)
                self.rows += 1
                self.last_row_time = time.time()
                self.last_locked = locked
                self.last_angles = angles
                self.last_drive = drive

    def keep_alive_loop(self):
        """Tells the Pico where to send data, every second."""
        while self.running.is_set():
            try:
                self.sock.sendto(b"hello", self.pico)
            except OSError:
                pass
            time.sleep(1.0)

    def send(self, command):
        try:
            self.sock.sendto(command.encode(), self.pico)
        except OSError as e:
            self.show_message("Could not send: %s" % e, "red")
            return
        self.waiting_since = time.time()
        self.show_message("Sent '%s', waiting for reply..." % command.split()[0], "gray")

    # ------------------------------------------------------------------ driving
    def key_down(self, event):
        if isinstance(event.widget, tk.Entry):
            return  # typing in a settings box, not driving
        key = event.keysym.lower()
        if key == "space":
            self.stop_driving()
        else:
            self.keys_down.add(key)

    def key_up(self, event):
        self.keys_down.discard(event.keysym.lower())

    def stop_driving(self):
        self.keys_down.clear()
        self.send_drive(0.0, 0.0)

    def drive_command(self):
        """Keys held -> (left, right) motor speeds, each -1..1."""
        k = self.keys_down
        forward = ("w" in k or "up" in k) - ("s" in k or "down" in k)
        turn = ("d" in k or "right" in k) - ("a" in k or "left" in k)
        left, right = forward + turn, forward - turn  # skid steering
        biggest = max(1, abs(left), abs(right))
        scale = self.speed.get() / 100.0
        return left / biggest * scale, right / biggest * scale

    def send_drive(self, left, right):
        """Drive commands get no reply, so they skip the 'waiting for reply' message."""
        try:
            self.sock.sendto(("drive %.2f %.2f" % (left, right)).encode(), self.pico)
        except OSError:
            pass

    # ------------------------------------------------------------------ buttons
    def apply(self, entries):
        """Sends every box in `entries` to the Pico in one message."""
        parts = []
        for name, var in entries.items():
            text = str(var.get()).strip()  # checkboxes give 0/1
            try:
                float(text)
            except ValueError:
                self.show_message("'%s' is not a number: '%s'" % (name, text), "red")
                return
            parts += [name, text]
        self.send("set " + " ".join(parts))

    # ------------------------------------------------------------------ GUI updates
    def show_message(self, text, colour):
        self.msg_label.config(text=text, fg=colour)

    def handle_reply(self, text):
        self.waiting_since = None
        if text.startswith("OK"):
            # "OK locked=0 target_pitch=0.00 ... | pitch_kp=1 ..." -> fill the boxes
            values = {}
            for item in text[2:].replace("|", " ").split():
                name, _, value = item.partition("=")
                values[name] = value
                if name in self.entries:
                    self.entries[name].set(value)
            if "pitch_zero" in values:
                self.zero_label.config(text="Zero: pitch %s°, roll %s°  (copy into main.py to keep)" % (
                    values["pitch_zero"], values.get("roll_zero", "?")))
            self.got_settings = True
            self.show_message("Pico accepted - boxes show its current values", "green")
        else:
            self.show_message("Pico: " + text, "red")

    def refresh(self):
        now = time.time()

        # Drive: sent 10 times a second. If these stop (GUI closed, WiFi lost),
        # the Pico stops the motors by itself after 0.5 s.
        left, right = self.drive_command()
        self.send_drive(left, right)

        # Replies from the Pico
        while not self.replies.empty():
            self.handle_reply(self.replies.get())
        if self.waiting_since is not None and now - self.waiting_since > REPLY_TIMEOUT_S:
            self.waiting_since = None
            self.show_message("No reply from Pico - try again", "red")

        with self.lock:
            points = list(self.points)
            rows = self.rows
            age = now - self.last_row_time
            locked = self.last_locked
            angles = self.last_angles
            drive = self.last_drive

        if drive is None or age > 2.0:
            self.drive_label.config(text="Sending: L %+.2f  R %+.2f    Motors: no data" % (left, right))
        else:
            self.drive_label.config(text="Sending: L %+.2f  R %+.2f    Motors: L %+.2f  R %+.2f" % (
                left, right, drive[0], drive[1]))

        # Live servo angles next to the origin/range boxes
        for label, i in zip(self.servo_now, range(4)):
            label.config(text="-" if angles is None or age > 2.0 else angles[i])

        # Fill the boxes automatically once data starts arriving
        if not self.got_settings and rows > 0 and self.waiting_since is None:
            self.send("get")

        # Status
        if now - self.rate_time >= 1.0:
            self.rate = (rows - self.rate_rows) / (now - self.rate_time)
            self.rate_rows, self.rate_time = rows, now
        if rows == 0:
            self.data_label.config(text="No data yet - is the laptop on the Pico's WiFi?")
        elif age > 2.0:
            self.data_label.config(text="No data for %.0f s - connection lost?" % age)
        else:
            self.data_label.config(text="Receiving %.0f rows/s" % self.rate)
        if locked is None or age > 2.0:
            self.lock_label.config(text="Servos: ?", fg="gray")
        elif locked:
            self.lock_label.config(text="Servos: LOCKED", fg="red")
        else:
            self.lock_label.config(text="Servos: ACTIVE", fg="green")

        # Plot: x = seconds before the newest point
        if points:
            t_end = points[-1][0]
            recent = [p for p in points if p[0] >= t_end - PLOT_SECONDS]
            xs = [p[0] - t_end for p in recent]
            for i, (line, ax) in enumerate(zip(self.lines, self.axes)):
                ys = [p[i + 1] for p in recent]
                line.set_data(xs, ys)
                min_span = 0.2 if i == 2 else 2.0  # keep noise from filling the whole plot
                lo, hi = min(ys), max(ys)
                mid, span = (lo + hi) / 2, max(hi - lo, min_span) * 1.2
                ax.set_ylim(mid - span / 2, mid + span / 2)
            self.canvas.draw_idle()

        self.root.after(PLOT_REFRESH_MS, self.refresh)

    def save_recent(self):
        """Writes the last SAVE_SECONDS of data rows to a new CSV file."""
        with self.lock:
            rows = list(self.recent_rows)
        if not rows:
            self.show_message("Nothing to save - no data received", "red")
            return
        os.makedirs(self.log_dir, exist_ok=True)
        path = os.path.join(self.log_dir, time.strftime("suspension_%Y%m%d_%H%M%S.csv"))
        with open(path, "w") as f:
            f.write("pc_time_s," + DATA_COLUMNS + "\n")
            for t, row in rows:
                f.write("%.3f,%s\n" % (t, row))
        self.save_label.config(text="Saved %d rows (%.1f s) to %s" % (
            len(rows), rows[-1][0] - rows[0][0], os.path.basename(path)))
        print("Saved %d rows to %s" % (len(rows), path))

    def close(self):
        self.stop_driving()
        self.running.clear()
        self.receiver.join(2.0)
        self.sock.close()
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description="Active suspension GUI")
    parser.add_argument("--ip", default="192.168.4.1", help="Pico IP address")
    parser.add_argument("--port", type=int, default=4210, help="UDP port (UDP_PORT in main.py)")
    parser.add_argument("--dir", default="logs", help="folder for log files")
    args = parser.parse_args()

    root = tk.Tk()
    SuspensionGui(root, args.ip, args.port, args.dir)
    root.mainloop()


if __name__ == "__main__":
    main()
