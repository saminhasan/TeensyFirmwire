"""Plot command vs actual position per axis from a session log.

Opens a file picker for a session_*.jsonl (written by session_log.py), pulls
every FEEDBACK record, and shows 7 figures: one per axis with the commanded
position (u) and measured position (y_pos) over time, plus a playback/link
health figure driven by the playhead row counter.

Axis numbering matches the firmware: slave N owns axes (2N-2, 2N-1) = (L, R).
"""
from __future__ import annotations

import json
import sys
from collections import Counter
from pathlib import Path
from tkinter import Tk, filedialog

import matplotlib.pyplot as plt
import numpy as np

LOG_DIR = Path(__file__).resolve().parent / "logs"

# Categorical slots 1 (blue) and 2 (orange) - CVD-safe pair, command also
# dashed so identity never rides on color alone.
COLOR_ACTUAL = "#2a78d6"
COLOR_COMMAND = "#eb6834"

# Slave identity on the playback figure - categorical slots 1/2/3, the three
# that clear the all-pairs CVD floors. Drops use the reserved critical status
# color and a distinct marker, never color alone.
SLAVE_COLORS = {1: "#2a78d6", 2: "#eb6834", 3: "#1baf7a"}

# Synced slaves sit on identical values, so the last one drawn would hide the
# rest entirely. Distinct dash patterns let the overlap show through - and keep
# identity off color alone.
SLAVE_STYLES = {1: "-", 2: (0, (6, 3)), 3: (0, (1.5, 2.5))}
COLOR_DROP = "#d03b3b"
COLOR_MUTED = "#898781"

# Feedback cadence, from hexlink.h: a slave emits FEEDBACK every
# FEEDBACK_INTERVAL_MS, and its playhead advances one trajectory row per 1 kHz
# control tick - so consecutive samples sit ROWS_PER_SAMPLE rows apart while
# playback runs, and anything wider is feedback the PC never received.
#
# This is only the fallback: FEEDBACK_INTERVAL_MS has changed before (logs from
# 2026-07-16 step 10 rows, today's step 5), and reading a cadence off the
# firmware source that a year-old log never ran would invent packet loss that
# never happened. nominal_step() measures it from the log instead.
FEEDBACK_INTERVAL_MS = 5
CONTROL_TICK_HZ = 1000
ROWS_PER_SAMPLE = FEEDBACK_INTERVAL_MS * CONTROL_TICK_HZ // 1000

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


def load_feedback(path: Path) -> tuple[dict[int, dict[str, list[float]]], dict[int, dict[str, list[float]]]]:
    """One pass over the log (these run to tens of MB), returning both views:

    axes:   axis index -> {"t": [s], "u": [deg], "y": [deg]}
    slaves: slave 1-3  -> {"t": [s], "playhead": [row]}

    Both share one t0, so the axis and playback figures line up in time.
    """
    axes: dict[int, dict[str, list[float]]] = {
        i: {"t": [], "u": [], "y": []} for i in range(6)
    }
    slaves: dict[int, dict[str, list[float]]] = {
        i: {"t": [], "playhead": []} for i in (1, 2, 3)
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

            playhead = fb.get("playhead")

            if playhead is not None:
                slaves[slave]["t"].append(t)
                slaves[slave]["playhead"].append(playhead)

    if bad_lines:
        print(f"warning: skipped {bad_lines} unparseable line(s)")

    return axes, slaves


def nominal_step(playhead: list[float]) -> int:
    """Rows the playhead advances between samples, measured from the log.

    The modal positive step. Zeros (playback not running) are excluded, and so
    is the tail of oscillation and drop-widened gaps - whatever the cadence
    was, the overwhelming majority of advancing samples land on it.
    """
    steps = Counter(b - a for a, b in zip(playhead, playhead[1:]) if b > a)

    if not steps:
        return ROWS_PER_SAMPLE

    return int(steps.most_common(1)[0][0])


def session_step(slaves: dict[int, dict[str, list[float]]]) -> int:
    """One cadence for the whole session - all slaves share a firmware build."""
    for series in slaves.values():
        if series["playhead"]:
            return nominal_step(series["playhead"])

    return ROWS_PER_SAMPLE


def wrap_threshold(playhead: list[float]) -> float:
    """Row jump big enough to be an end-of-trajectory wrap, not a resync.

    Two different things push the playhead backwards. A wrap is the playhead
    running off the end of the trajectory and restarting - a jump the size of
    the trajectory itself. A resync is the slave snapping to the master's
    PLAY_IDX broadcast, which moves it by a handful of rows. Half the observed
    range separates them with room to spare.
    """
    if not playhead:
        return 0.0

    return (max(playhead) - min(playhead)) / 2.0


def playback_steps(
    t: list[float], playhead: list[float]
) -> tuple[list[float], list[float], int, int]:
    """Rows advanced between consecutive feedback samples.

    Wraps are dropped from the series (they'd swamp the y-scale); backwards
    resyncs are kept, because seeing them is the point - they're how a slave
    fighting the PLAY_IDX broadcast shows up.

    Returns (step_t, steps, wraps, rewinds).
    """
    step_t: list[float] = []
    steps: list[float] = []
    limit = wrap_threshold(playhead)
    wraps = 0
    rewinds = 0

    for p0, t1, p1 in zip(playhead, t[1:], playhead[1:]):
        step = p1 - p0

        if step < 0 and abs(step) > limit:
            wraps += 1
            continue

        if step < 0:
            rewinds += 1

        step_t.append(t1)
        steps.append(step)

    return step_t, steps, wraps, rewinds


def estimate_drops(
    t: list[float], playhead: list[float], window_s: float = 1.0
) -> list[tuple[float, int]]:
    """Missing feedback samples, measured over windows rather than per sample.

    The playhead is the only firmware-side clock in the stream - PC timestamps
    are arrival times with USB batching jitter on top - so rows advanced, not
    elapsed wall time, is what says how many samples the firmware sent.

    But it can't be thresholded one sample at a time: a slave resyncing to
    PLAY_IDX oscillates around the nominal step (a real log shows +12 then -2,
    repeating) without losing a single packet, and every +12 would read as a
    drop. Over a window those cancel and only genuine loss survives.

    Windows where the playhead isn't advancing (paused, stopped, or never
    played) yield nothing - with no firmware clock ticking there's no way to
    tell a drop from an idle link.

    Returns (window midpoint, missing samples).
    """
    if len(t) < 2:
        return []

    rows = unwrap_playhead(playhead)
    step_rows = nominal_step(playhead)
    drops: list[tuple[float, int]] = []
    start = 0

    for i in range(1, len(t)):
        if t[i] - t[start] < window_s and i < len(t) - 1:
            continue

        expected = (rows[i] - rows[start]) / step_rows
        missing = int(round(expected - (i - start)))

        if missing > 0:
            drops.append(((t[start] + t[i]) / 2.0, missing))

        start = i

    return drops


def unwrap_playhead(playhead: list[float]) -> np.ndarray:
    """Monotonic cumulative row count, so wraps aren't huge steps backwards.

    A wrap's true advance isn't recoverable (see playback_steps), so it's
    assumed to be one nominal step - off by a few rows per wrap, against a
    drift signal that only matters at hundreds.
    """
    if not playhead:
        return np.zeros(0)

    rows = [0.0]
    limit = wrap_threshold(playhead)
    step_rows = nominal_step(playhead)

    for prev, cur in zip(playhead, playhead[1:]):
        step = cur - prev

        # Only a wrap gets substituted. A small backwards resync is real
        # movement of the playhead and has to stay in the running total, or
        # the +12/-2 oscillation would accumulate as phantom progress.
        rows.append(rows[-1] + (step_rows if step < 0 and abs(step) > limit else step))

    return np.asarray(rows, dtype=float)


def playhead_drift(
    slaves: dict[int, dict[str, list[float]]], ref: int = 1
) -> tuple[np.ndarray, dict[int, np.ndarray]]:
    """Each slave's playback progress minus the reference slave's, in rows.

    The master is the sole clock authority (it broadcasts PLAY_IDX and the
    slaves resync to it), so these should sit flat near zero. A trace walking
    away means that slave isn't tracking the broadcast.
    """
    if not slaves.get(ref, {}).get("t"):
        return np.zeros(0), {}

    ref_t = np.asarray(slaves[ref]["t"], dtype=float)
    ref_rows = unwrap_playhead(slaves[ref]["playhead"])
    drift: dict[int, np.ndarray] = {}

    for slave, series in slaves.items():
        if slave == ref or not series["t"]:
            continue

        t = np.asarray(series["t"], dtype=float)
        rows = unwrap_playhead(series["playhead"])
        drift[slave] = np.interp(ref_t, t, rows) - ref_rows

    return ref_t, drift


def bin_series(
    t: list[float] | np.ndarray,
    values: list[float] | np.ndarray,
    bins: int = 400,
    band: tuple[float, float] = (0.0, 100.0),
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Per-bin (center, low, median, high).

    A 200 Hz series that oscillates every sample renders as a solid filled
    rectangle if drawn raw - tens of thousands of points into a few hundred
    pixels. Binning to a band plus a median line keeps both the typical value
    and the spread legible.

    `band` is the percentile pair for the shaded edges. The default is full
    min/max, which is what you want when the excursions *are* the signal. Pass
    something inside that when the extremes are known artifacts.
    """
    times = np.asarray(t, dtype=float)
    series = np.asarray(values, dtype=float)

    if times.size == 0:
        empty = np.zeros(0)
        return empty, empty, empty, empty

    edges = np.linspace(times[0], times[-1], bins + 1)
    cuts = np.searchsorted(times, edges)
    centers, lo, mid, hi = [], [], [], []

    for start, end in zip(cuts[:-1], cuts[1:]):
        if end <= start:
            continue

        chunk = series[start:end]
        centers.append(float(times[start:end].mean()))
        lo.append(float(np.percentile(chunk, band[0])))
        mid.append(float(np.median(chunk)))
        hi.append(float(np.percentile(chunk, band[1])))

    return np.array(centers), np.array(lo), np.array(mid), np.array(hi)


def print_summary(slaves: dict[int, dict[str, list[float]]]) -> None:
    """Per-slave feedback accounting - also the table view for the figure."""
    print(f"\n{'slave':>5} {'samples':>9} {'span (s)':>9} {'playhead':>14} {'wraps':>6} {'rewinds':>8} {'dropped':>8} {'loss':>7}")

    for slave in (1, 2, 3):
        series = slaves[slave]

        if not series["t"]:
            print(f"{slave:>5} {'-':>9} {'-':>9} {'no feedback':>14} {'-':>6} {'-':>8} {'-':>8} {'-':>7}")
            continue

        span = series["t"][-1] - series["t"][0]
        _, _, wraps, rewinds = playback_steps(series["t"], series["playhead"])
        dropped = sum(missing for _, missing in estimate_drops(series["t"], series["playhead"]))
        received = len(series["t"])
        loss = 100.0 * dropped / (received + dropped) if received + dropped else 0.0
        span_rows = f"{int(min(series['playhead']))}..{int(max(series['playhead']))}"

        print(f"{slave:>5} {received:>9} {span:>9.1f} {span_rows:>14} {wraps:>6} {rewinds:>8} {dropped:>8} {loss:>6.2f}%")

    cadence = session_step(slaves)
    print(
        f"\ndropped: feedback the PC never received, from playhead gaps ({cadence} rows/sample"
        f" measured in this log = {CONTROL_TICK_HZ // cadence} Hz) - only detectable while playback is running."
    )
    print(
        "rewinds: playhead snapped backwards, i.e. the slave is fighting the master's"
        " PLAY_IDX broadcast rather than tracking it. Not packet loss."
    )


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


def plot_playback(slaves: dict[int, dict[str, list[float]]], title: str) -> None:
    """Playhead progress, per-sample row advance (drops), and inter-slave drift."""
    fig, (ax_rows, ax_step, ax_drift) = plt.subplots(
        3, 1, sharex=True, figsize=(11, 8.5), constrained_layout=True
    )
    fig.canvas.manager.set_window_title("Playback & link health")
    fig.suptitle(f"Playback & link health — {title}", fontweight="bold")

    drop_t: list[float] = []
    drop_y: list[float] = []
    total_dropped = 0

    for slave in (1, 2, 3):
        series = slaves[slave]

        if not series["t"]:
            continue

        color = SLAVE_COLORS[slave]
        style = SLAVE_STYLES[slave]
        label = f"slave {slave}"

        ax_rows.plot(series["t"], series["playhead"], color=color, linewidth=1.5,
                     linestyle=style, label=label)

        step_t, steps, _, _ = playback_steps(series["t"], series["playhead"])
        centers, lo, mid, hi = bin_series(step_t, steps)

        if centers.size:
            ax_step.fill_between(centers, lo, hi, color=color, alpha=0.22, linewidth=0)
            ax_step.plot(centers, mid, color=color, linewidth=1.4, linestyle=style, label=label)

        # Drops are a windowed measure, so they're marked against the playhead
        # trace (where a gap in the record actually reads) rather than against
        # an instantaneous step.
        for t, missing in estimate_drops(series["t"], series["playhead"]):
            drop_t.append(t)
            drop_y.append(float(np.interp(t, series["t"], series["playhead"])))
            total_dropped += missing

    cadence = session_step(slaves)
    ax_step.axhline(
        cadence, color=COLOR_MUTED, linewidth=0.9, linestyle=":",
        zorder=0, label=f"expected ({cadence} rows)",
    )
    ax_step.axhline(0.0, color=COLOR_MUTED, linewidth=0.8, alpha=0.6, zorder=0)

    if drop_t:
        ax_rows.plot(
            drop_t, drop_y, linestyle="none", marker="x", markersize=7,
            markeredgewidth=1.6, color=COLOR_DROP,
            label=f"dropped ({total_dropped} pkt)",
        )

    ref_t, drift = playhead_drift(slaves)

    for slave, values in drift.items():
        # Full min/max: the excursions are the signal. A slave that resyncs by
        # overshooting and getting pulled back sits near zero on the median and
        # swings out to the amplitude of its oscillation - the band is the only
        # thing that shows the swing.
        centers, lo, mid, hi = bin_series(ref_t, values)

        if not centers.size:
            continue

        ax_drift.fill_between(centers, lo, hi, color=SLAVE_COLORS[slave], alpha=0.22, linewidth=0)
        ax_drift.plot(centers, mid, color=SLAVE_COLORS[slave], linewidth=1.5,
                      linestyle=SLAVE_STYLES[slave], label=f"slave {slave}")

    if drift:
        ax_drift.axhline(0.0, color=COLOR_MUTED, linewidth=0.9, linestyle=":", zorder=0)
    else:
        ax_drift.text(
            0.5, 0.5, "need 2+ slaves reporting to compare drift",
            ha="center", va="center", transform=ax_drift.transAxes, color="#888888",
        )

    ax_rows.set_ylabel("playhead (row)")
    ax_rows.set_title("Trajectory row over time — flat means paused/stopped, sawtooth means looping", fontsize=10)

    ax_step.set_ylabel("rows / sample")
    ax_step.set_title("Rows advanced between feedback samples — dips below zero are PLAY_IDX rewinds", fontsize=10)

    ax_drift.set_ylabel("drift vs slave 1 (rows)")
    ax_drift.set_xlabel("time (s)")
    ax_drift.set_title(
        "Playback sync — median line, min/max band; both should sit flat at zero while PLAY_IDX is tracking",
        fontsize=10,
    )

    for ax in (ax_rows, ax_step, ax_drift):
        ax.grid(True, linewidth=0.4, alpha=0.35)
        for spine in ("top", "right"):
            ax.spines[spine].set_visible(False)
        if ax.get_legend_handles_labels()[0]:
            ax.legend(loc="best", frameon=False, fontsize=9)


def main() -> int:
    path = pick_log_file()

    if path is None:
        print("no file selected")
        return 1

    axes, slaves = load_feedback(path)
    total = sum(len(axes[i]["t"]) for i in range(6))

    if total == 0:
        print(f"no FEEDBACK records found in {path.name}")
        return 1

    print(f"{path.name}: {total} feedback samples")
    print_summary(slaves)

    plot_axes(axes, path.name)
    plot_playback(slaves, path.name)  # created last so it comes up focused
    plt.show()
    return 0


if __name__ == "__main__":
    sys.exit(main())
