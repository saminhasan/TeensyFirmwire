from __future__ import annotations

import csv
import argparse
from pathlib import Path
from typing import Any
from zlib import crc32

import hexlink as hxlk
import numpy as np


def _coerce_numeric_table(table: Any, label: str) -> np.ndarray:
    if hasattr(table, "to_numpy"):
        numeric = table.dropna(axis=0, how="all").dropna(axis=1, how="all")

        import pandas as pd

        numeric = numeric.apply(pd.to_numeric, errors="coerce")

        if len(numeric) and numeric.iloc[0].isna().all():
            numeric = numeric.iloc[1:]

        numeric = numeric.dropna(axis=0, how="all").dropna(axis=1, how="all")

        if numeric.isna().any().any():
            raise ValueError(f"{label} contains blank or non-numeric cells")

        data = numeric.to_numpy(dtype=float)
    else:
        data = np.asarray(table, dtype=float)

    if data.ndim == 1 and data.size == 6:
        data = data.reshape(1, 6)

    if data.ndim != 2:
        raise ValueError(f"{label} must be a 2D numeric table, got shape {data.shape}")

    if data.shape[0] < 1:
        raise ValueError(f"{label} has no trajectory rows")

    if data.shape[1] != 6:
        raise ValueError(f"{label} must have exactly 6 columns, got shape {data.shape}")

    data = data.astype(np.float32, copy=False)

    if not np.isfinite(data).all():
        raise ValueError(f"{label} contains NaN or infinite values")

    return data


def _load_csv_like(path: Path) -> np.ndarray:
    delimiters: tuple[str | None, ...]

    match path.suffix.lower():
        case ".tsv":
            delimiters = ("\t",)
        case ".txt":
            delimiters = (None, ",", "\t")
        case _:
            delimiters = (",", None, "\t")

    errors = []

    for delimiter in delimiters:
        try:
            rows = []
            skipped_header = False

            for line_no, raw_line in enumerate(path.read_text().splitlines(), start=1):
                line = raw_line.strip()
                if not line or line.startswith("#"):
                    continue

                fields = line.split() if delimiter is None else next(csv.reader([line], delimiter=delimiter))
                fields = [field.strip() for field in fields if field.strip()]

                if not fields:
                    continue

                try:
                    rows.append([float(field) for field in fields])
                except ValueError:
                    if not rows and not skipped_header:
                        skipped_header = True
                        continue
                    raise ValueError(f"non-numeric data at line {line_no}")

            return _coerce_numeric_table(rows, path.name)
        except Exception as exc:
            errors.append(str(exc))

    raise ValueError(f"could not read {path.name} as numeric text: {'; '.join(errors)}")


def _load_excel(path: Path) -> np.ndarray:
    try:
        import pandas as pd
    except ImportError as exc:
        raise ValueError("Excel upload needs pandas plus an Excel engine such as openpyxl") from exc

    sheets = pd.read_excel(path, header=None, sheet_name=None)
    errors = []

    for name, frame in sheets.items():
        try:
            return _coerce_numeric_table(frame, f"{path.name}:{name}")
        except ValueError as exc:
            errors.append(str(exc))

    raise ValueError(f"no sheet in {path.name} contains an N x 6 numeric table: {'; '.join(errors)}")


def _load_npz(path: Path) -> np.ndarray:
    with np.load(path, allow_pickle=False) as archive:
        preferred_names = ("trajectory", "theta", "data", "arr_0")
        names = sorted(archive.files, key=lambda name: preferred_names.index(name) if name in preferred_names else 99)
        errors = []

        for name in names:
            try:
                return _coerce_numeric_table(archive[name], f"{path.name}:{name}")
            except ValueError as exc:
                errors.append(str(exc))

    raise ValueError(f"no array in {path.name} has shape N x 6: {'; '.join(errors)}")


def _load_mat(path: Path) -> np.ndarray:
    try:
        from scipy.io import loadmat
    except ImportError as exc:
        raise ValueError("MAT upload needs scipy installed") from exc

    contents = loadmat(path)
    errors = []

    for name, value in contents.items():
        if name.startswith("__"):
            continue

        try:
            return _coerce_numeric_table(value, f"{path.name}:{name}")
        except (TypeError, ValueError) as exc:
            errors.append(str(exc))

    raise ValueError(f"no numeric N x 6 variable found in {path.name}: {'; '.join(errors)}")


def load_trajectory(path: str) -> np.ndarray:
    file_path = Path(path).expanduser()

    if not file_path.is_file():
        raise FileNotFoundError(f"trajectory file not found: {file_path}")

    suffix = file_path.suffix.lower()

    match suffix:
        case ".csv" | ".txt" | ".tsv":
            return _load_csv_like(file_path)
        case ".xlsx" | ".xls" | ".xlsm":
            return _load_excel(file_path)
        case ".npy":
            return _coerce_numeric_table(np.load(file_path, allow_pickle=False), file_path.name)
        case ".npz":
            return _load_npz(file_path)
        case ".mat":
            return _load_mat(file_path)
        case _:
            raise ValueError(f"unsupported trajectory file type: {suffix or '<none>'}")


def periodic_derivative_5pt(theta: np.ndarray, sample_period: float = 0.001) -> np.ndarray:
    if sample_period <= 0:
        raise ValueError("sample_period must be positive")

    return (
        np.roll(theta, 2, axis=0)
        - 8.0 * np.roll(theta, 1, axis=0)
        + 8.0 * np.roll(theta, -1, axis=0)
        - np.roll(theta, -2, axis=0)
    ).astype(np.float32) / np.float32(12.0 * sample_period)


def load_upload_arrays(path: str, sample_period: float = 0.001) -> tuple[np.ndarray, np.ndarray]:
    theta = load_trajectory(path)
    omega = periodic_derivative_5pt(theta, sample_period)
    return theta, omega


def build_upload_packets(path: str, start_seq: int = 0, sample_period: float = 0.001) -> list[bytes]:
    if not 0 <= start_seq <= 0xFF:
        raise ValueError("start_seq must fit in uint8")

    theta, omega = load_upload_arrays(path, sample_period)
    checksums = [0, 0, 0]
    packets: list[bytes] = []

    for row, theta_row in enumerate(theta):
        payload = hxlk.u32(row) + hxlk.f6(theta_row) + hxlk.f6(omega[row])

        for pair in range(3):
            axis = pair * 2
            pair_payload = (
                hxlk.u32(row)
                + hxlk.f32(theta_row[axis])
                + hxlk.f32(theta_row[axis + 1])
                + hxlk.f32(omega[row, axis])
                + hxlk.f32(omega[row, axis + 1])
            )
            checksums[pair] = crc32(pair_payload, checksums[pair])

        seq = (start_seq + len(packets)) & 0xFF
        packets.append(hxlk.packet(seq, hxlk.MsgId.STORE, payload))

    seq = (start_seq + len(packets)) & 0xFF
    packets.append(hxlk.validate(seq, len(theta), [checksum & 0xFFFFFFFF for checksum in checksums]))
    return packets


def _pick_file() -> str:
    import tkinter as tk
    from tkinter import filedialog

    root = tk.Tk()
    root.withdraw()
    root.update()

    path = filedialog.askopenfilename(
        title="Select trajectory file",
        filetypes=[
            ("Trajectory Files", "*.csv *.txt *.tsv *.npy *.npz *.xlsx *.xls *.xlsm *.mat"),
            ("Text Tables", "*.csv *.txt *.tsv"),
            ("NumPy", "*.npy *.npz"),
            ("Excel", "*.xlsx *.xls *.xlsm"),
            ("MATLAB", "*.mat"),
            ("All Files", "*.*"),
        ],
    )

    root.destroy()
    return path


def plot_upload_file(path: str, sample_period: float = 0.001) -> None:
    import matplotlib.pyplot as plt

    theta, omega = load_upload_arrays(path, sample_period)
    acc = periodic_derivative_5pt(omega, sample_period)
    samples = np.arange(theta.shape[0])

    series = (
        ("theta", theta, "#2563eb", "theta"),
        ("omega", omega, "#d97706", "omega 5pt"),
        ("acc", acc, "#dc2626", "acc 5pt"),
    )

    for axis in range(6):
        fig, axes = plt.subplots(
            3,
            1,
            num=f"Axis {axis + 1}",
            sharex=True,
            figsize=(10, 7),
            constrained_layout=True,
        )
        fig.suptitle(f"Axis {axis + 1}", fontweight="bold")

        for ax, (name, values, color, label) in zip(axes, series):
            ax.plot(samples, values[:, axis], color=color, linewidth=1.55, label=f"{label}{axis + 1}")
            ax.axhline(0.0, color="#9ca3af", linewidth=0.8, alpha=0.7)
            ax.grid(True, color="#d1d5db", linewidth=0.7, alpha=0.55)
            ax.set_ylabel(name)
            ax.legend(loc="upper right", frameon=False)

        axes[-1].set_xlabel("sample")
    plt.show()


def main() -> int:
    parser = argparse.ArgumentParser(description="Inspect a Hexlink N x 6 trajectory upload file.")
    parser.add_argument("path", nargs="?", help="Trajectory file. If omitted, a file picker opens.")
    parser.add_argument("--sample-period", type=float, default=0.001, help="Seconds per sample. Default: 0.001 for 1 kHz.")
    args = parser.parse_args()

    path = args.path or _pick_file()

    if not path:
        print("No file selected.")
        return 1

    theta, omega = load_upload_arrays(path, args.sample_period)
    print(f"Loaded {path}")
    print(f"Rows: {theta.shape[0]}  Axes: {theta.shape[1]}  sample_period={args.sample_period:g}s")
    print(f"Theta min/max: {float(np.min(theta)):.6g} / {float(np.max(theta)):.6g}")
    print(f"Omega min/max: {float(np.min(omega)):.6g} / {float(np.max(omega)):.6g}")

    plot_upload_file(path, args.sample_period)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
