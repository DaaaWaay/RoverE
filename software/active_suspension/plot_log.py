"""Plots a whole log file saved by laptop_gui.py / laptop_link.py.

    py plot_log.py                    # newest file in the logs folder
    py plot_log.py logs/suspension_20261207_160523.csv
    py plot_log.py --list             # show all log files

Use the magnifier / arrows in the plot window to zoom and pan; all graphs
share the same time axis, so zooming one zooms them all.
"""

import argparse
import csv
import glob
import os

import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
# The GUI saves into "logs" next to wherever it was started from
LOG_DIRS = ["logs", os.path.join(HERE, "logs"), os.path.join(HERE, "..", "..", "logs")]
GAP_S = 0.5  # no data for longer than this = draw a gap

# (graph title, y label, columns to draw on it)
GRAPHS = [
    ("Pitch / roll", "deg", ["pitch_deg", "roll_deg"]),
    ("Heave (vertical speed)", "m/s", ["vz_ms"]),
    ("Servo angles", "deg", ["fl_deg", "fr_deg", "rl_deg", "rr_deg"]),
    ("Accelerometer", "g", ["ax_g", "ay_g", "az_g"]),
    ("Gyro", "deg/s", ["gx_dps", "gy_dps", "gz_dps"]),
    ("Learned gyro drift", "deg/s", ["pitch_drift_dps", "roll_drift_dps"]),
    ("Drive (and lock)", "-1..1", ["drive_left", "drive_right", "locked"]),
]


def all_logs():
    files = set()
    for d in LOG_DIRS:
        files.update(os.path.abspath(f) for f in glob.glob(os.path.join(d, "suspension_*.csv")))
    return sorted(files, key=os.path.getmtime)


def load(path):
    """Returns (time in s from start of file, {column: list of floats})."""
    with open(path, newline="") as f:
        reader = csv.reader(f)
        header = next(reader)
        data = {name: [] for name in header}
        for row in reader:
            if len(row) != len(header):
                continue  # half-written last line etc.
            try:
                values = [float(v) for v in row]
            except ValueError:
                continue
            for name, v in zip(header, values):
                data[name].append(v)
    # Laptop clock: keeps counting even if the Pico restarted during the log
    t0 = data["pc_time_s"][0] if data["pc_time_s"] else 0.0
    t = [x - t0 for x in data["pc_time_s"]]

    # Where no data arrived for a while (WiFi dropout, Pico restart), add a
    # blank point so the graph shows a gap instead of a straight line across it
    gaps = [i for i in range(1, len(t)) if t[i] - t[i - 1] > GAP_S]
    for i in reversed(gaps):
        t.insert(i, t[i - 1])
        for column in data.values():
            column.insert(i, float("nan"))
    if gaps:
        print("%d gaps longer than %.1f s (no data received)" % (len(gaps), GAP_S))
    return t, data


def main():
    parser = argparse.ArgumentParser(description="Plot an active suspension log")
    parser.add_argument("file", nargs="?", help="log file (default: newest)")
    parser.add_argument("--list", action="store_true", help="list log files and quit")
    args = parser.parse_args()

    if args.list:
        for f in all_logs():
            print("%8d kB  %s" % (os.path.getsize(f) // 1024, f))
        return

    path = args.file
    if path is None:
        logs = all_logs()
        if not logs:
            print("No log files found in", LOG_DIRS)
            return
        path = logs[-1]

    t, data = load(path)
    if len(t) < 2:
        print("%s has no data rows" % path)
        return
    print("%s: %d rows, %.1f s" % (path, len(t), t[-1]))

    fig, axes = plt.subplots(len(GRAPHS), 1, sharex=True, figsize=(12, 13))
    fig.suptitle(os.path.basename(path))
    for ax, (title, unit, columns) in zip(axes, GRAPHS):
        for name in columns:
            if name in data:
                ax.plot(t, data[name], label=name, linewidth=0.8)
        ax.set_title(title, fontsize=9, loc="left")
        ax.set_ylabel(unit)
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper right", fontsize=7, ncol=len(columns))
    axes[-1].set_xlabel("time (s)")
    fig.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
