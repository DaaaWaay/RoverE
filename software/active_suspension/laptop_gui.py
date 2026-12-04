"""Simple laptop GUI for the active suspension (Pico WH over WiFi).

    python laptop_gui.py                  # Pico in "ap" mode (IP 192.168.4.1)
    python laptop_gui.py --ip 10.0.0.42   # Pico in "station" mode

* Boxes for every PID value + target angles. "Apply" sends them to the Pico.
* Lock / Unlock / Reset buttons.
* Live plot of the last 10 s of pitch, roll and heave (vertical speed).
* Everything the Pico sends is saved to logs/suspension_<date>_<time>.csv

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
PLOT_REFRESH_MS = 100   # redraw the plot 10 times a second
REPLY_TIMEOUT_S = 1.5   # warn if the Pico doesn't answer a command within this

# Column positions in a data row (see DATA_COLUMNS)
COL = {name: i for i, name in enumerate(DATA_COLUMNS.split(","))}

PID_AXES = ("pitch", "roll", "heave")
PID_GAINS = ("kp", "ki", "kd", "max")


class SuspensionGui:
    def __init__(self, root, pico_ip, port, log_dir):
        self.root = root
        self.pico = (pico_ip, port)
        root.title("Active suspension - Pico %s" % pico_ip)

        # ---- Network + log file ----
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", 0))
        self.sock.settimeout(0.5)

        os.makedirs(log_dir, exist_ok=True)
        self.log_path = os.path.join(log_dir, time.strftime("suspension_%Y%m%d_%H%M%S.csv"))
        self.log = open(self.log_path, "w", buffering=1)
        self.log.write("pc_time_s," + DATA_COLUMNS + "\n")

        # Shared between the receive thread and the GUI
        self.lock = threading.Lock()
        self.points = collections.deque(maxlen=60 * (PLOT_SECONDS + 2))  # (t_s, pitch, roll, vz)
        self.rows = 0
        self.last_row_time = 0.0
        self.last_locked = None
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
        self.entries = {}
        for r, axis in enumerate(PID_AXES):
            ttk.Label(pid_box, text=axis.capitalize()).grid(row=r + 1, column=0, sticky="w", padx=(0, 6))
            for c, gain in enumerate(PID_GAINS):
                var = tk.StringVar()
                ttk.Entry(pid_box, textvariable=var, width=7).grid(row=r + 1, column=c + 1, padx=2, pady=2)
                self.entries["%s_%s" % (axis, gain)] = var

        # Targets
        tgt_box = ttk.LabelFrame(left, text="Target angle (deg)", padding=8)
        tgt_box.grid(row=1, column=0, sticky="ew", pady=(8, 0))
        for c, name in enumerate(("target_pitch", "target_roll")):
            ttk.Label(tgt_box, text=name.split("_")[1].capitalize()).grid(row=0, column=2 * c, padx=(0, 4))
            var = tk.StringVar()
            ttk.Entry(tgt_box, textvariable=var, width=7).grid(row=0, column=2 * c + 1, padx=(0, 12))
            self.entries[name] = var

        # Buttons
        btns = ttk.Frame(left)
        btns.grid(row=2, column=0, sticky="ew", pady=(8, 0))
        ttk.Button(btns, text="Apply", command=self.apply).grid(row=0, column=0, sticky="ew", padx=2, pady=2)
        ttk.Button(btns, text="Read from Pico", command=lambda: self.send("get")).grid(
            row=0, column=1, sticky="ew", padx=2, pady=2)
        ttk.Button(btns, text="Lock servos", command=lambda: self.send("lock")).grid(
            row=1, column=0, sticky="ew", padx=2, pady=2)
        ttk.Button(btns, text="Unlock servos", command=lambda: self.send("unlock")).grid(
            row=1, column=1, sticky="ew", padx=2, pady=2)
        ttk.Button(btns, text="Reset PID integrals", command=lambda: self.send("reset")).grid(
            row=2, column=0, columnspan=2, sticky="ew", padx=2, pady=2)
        btns.columnconfigure((0, 1), weight=1)

        # Status
        self.lock_label = tk.Label(left, text="Servos: ?", font=("Segoe UI", 12, "bold"))
        self.lock_label.grid(row=3, column=0, sticky="w", pady=(12, 0))
        self.data_label = ttk.Label(left, text="Waiting for data...")
        self.data_label.grid(row=4, column=0, sticky="w", pady=(4, 0))
        self.msg_label = tk.Label(left, text="", wraplength=300, justify="left")
        self.msg_label.grid(row=5, column=0, sticky="w", pady=(4, 0))
        ttk.Label(left, text="Log: " + os.path.basename(self.log_path), foreground="gray").grid(
            row=6, column=0, sticky="w", pady=(12, 0))

        # Plot
        fig = Figure(figsize=(8, 6), dpi=100)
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
            self.log.write("%.3f,%s\n" % (time.time(), row))
            v = row.split(",")
            try:
                point = (int(v[COL["time_ms"]]) / 1000.0, float(v[COL["pitch_deg"]]),
                         float(v[COL["roll_deg"]]), float(v[COL["vz_ms"]]))
                locked = v[COL["locked"]] == "1"
            except (ValueError, IndexError):
                continue  # damaged row: it's in the log, just don't plot it
            with self.lock:
                if self.points and point[0] < self.points[-1][0]:
                    self.points.clear()  # Pico restarted (its clock went back to 0)
                self.points.append(point)
                self.rows += 1
                self.last_row_time = time.time()
                self.last_locked = locked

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

    # ------------------------------------------------------------------ buttons
    def apply(self):
        parts = []
        for name, var in self.entries.items():
            text = var.get().strip()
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
            for item in text[2:].replace("|", " ").split():
                name, _, value = item.partition("=")
                if name in self.entries:
                    self.entries[name].set(value)
            self.got_settings = True
            self.show_message("Pico accepted - boxes show its current values", "green")
        else:
            self.show_message("Pico: " + text, "red")

    def refresh(self):
        now = time.time()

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
            self.data_label.config(text="Receiving %.0f rows/s  (%d logged)" % (self.rate, rows))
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

    def close(self):
        self.running.clear()
        self.receiver.join(2.0)
        self.log.close()
        self.sock.close()
        print("Saved %d rows to %s" % (self.rows, self.log_path))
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
