"""Plot command vs actual position per axis from a session log.

Opens a file picker for a session_*.jsonl (written by session_log.py), pulls
every FEEDBACK record, and shows 6 figures - one per axis - with the commanded
position (u) and measured position (y_pos) over time.

Axis numbering matches the firmware: slave N owns axes (2N-2, 2N-1) = (L, R).
"""
from __future__ import annotations

import json
import sys
from pathlib import Path
from tkinter import Tk, filedialog

import matplotlib.pyplot as plt

LOG_DIR = Path(__file__).resolve().parent / "logs"

# Categorical slots 1 (blue) and 6 (orange) - CVD-safe pair, command also
# dashed so identity never rides on color alone.
COLOR_ACTUAL = "#2a78d6"
COLOR_COMMAND = "#eb6834"

AXIS_NAMES = {
    0: "Axis 0 (slave 1, L)",
    1: "Axis 1 (slave 1, R)",
    2: "Axis 2 (slave 2, L)",
    3: "Axis 3 (slave 2, R)",
    4: "Axis 4 (slave 3, L)",
    5: "Axis 5 (slave 3, R)",
}


def pick_log_file() -> Path | None:
    root = Tk()
    root.withdraw()

    path = filedialog.askopenfilename(
        title="Select session log",
        initialdir=LOG_DIR if LOG_DIR.is_dir() else None,
        filetypes=[("Session logs", "*.jsonl"), ("All files", "*.*")],
    )

    root.destroy()
    return Path(path) if path else None


def load_feedback(path: Path) -> dict[int, dict[str, list[float]]]:
    """axis index -> {"t": [s], "u": [deg], "y": [deg]}"""
    axes: dict[int, dict[str, list[float]]] = {
        i: {"t": [], "u": [], "y": []} for i in range(6)
    }

    t0: int | None = None
    bad_lines = 0

    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue

            try:
                event = json.loads(line)
            except json.JSONDecodeError:
                bad_lines += 1
                continue

            data = event.get("data", {})
            fb = data.get("feedback")

            if not isinstance(fb, dict):
                continue

            slave = fb.get("slave")
            if slave not in (1, 2, 3):
                continue

            ts = data.get("timestamp_ns", event.get("recorded_ns"))
            if ts is None:
                continue

            if t0 is None:
                t0 = ts
            t = (ts - t0) / 1e9

            axis_l = 2 * slave - 2
            axis_r = 2 * slave - 1

            axes[axis_l]["t"].append(t)
            axes[axis_l]["u"].append(fb["u_l"])
            axes[axis_l]["y"].append(fb["y_pos_l"])

            axes[axis_r]["t"].append(t)
            axes[axis_r]["u"].append(fb["u_r"])
            axes[axis_r]["y"].append(fb["y_pos_r"])

    if bad_lines:
        print(f"warning: skipped {bad_lines} unparseable line(s)")

    return axes


def plot_axes(axes: dict[int, dict[str, list[float]]], title: str) -> None:
    for idx in range(6):
        series = axes[idx]

        fig = plt.figure(figsize=(10, 5))
        fig.canvas.manager.set_window_title(AXIS_NAMES[idx])
        ax = fig.add_subplot(111)

        if series["t"]:
            ax.plot(series["t"], series["u"], color=COLOR_COMMAND, linewidth=1.5,
                    linestyle="--", label="command (u)")
            ax.plot(series["t"], series["y"], color=COLOR_ACTUAL, linewidth=1.5,
                    label="actual (y)")
            ax.legend(loc="best", frameon=False)
        else:
            ax.text(0.5, 0.5, "no feedback data for this axis",
                    ha="center", va="center", transform=ax.transAxes, color="#888888")

        ax.set_title(f"{AXIS_NAMES[idx]} — {title}")
        ax.set_xlabel("time (s)")
        ax.set_ylabel("position (deg)")
        ax.grid(True, linewidth=0.4, alpha=0.35)
        for spine in ("top", "right"):
            ax.spines[spine].set_visible(False)
        fig.tight_layout()

    plt.show()


def main() -> int:
    path = pick_log_file()

    if path is None:
        print("no file selected")
        return 1

    axes = load_feedback(path)
    total = sum(len(axes[i]["t"]) for i in range(6))

    if total == 0:
        print(f"no FEEDBACK records found in {path.name}")
        return 1

    print(f"{path.name}: {total} feedback samples")
    plot_axes(axes, path.name)
    return 0


if __name__ == "__main__":
    sys.exit(main())
