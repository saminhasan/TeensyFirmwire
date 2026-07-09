"""Robot process.

Owns serial I/O.
Receives UI events through pipe.
Builds packets with monotonically increasing TX seq.
Frames RX bytes from Teensy and decodes valid packets into dicts.
"""

from __future__ import annotations

from multiprocessing.connection import Connection
from pathlib import Path
from time import time_ns
from typing import Callable, Any
from zlib import crc32

import hexlink as hxlk
import numpy as np
from backend import SerialBackend


PacketFn = Callable[..., bytes]

USB_COMMAND_PACKETS: dict[str, PacketFn] = {
    "enable": hxlk.enable,
    "disable": hxlk.disable,
    "calibrate": hxlk.calibrate,
    "park": hxlk.park,
    "stage": hxlk.stage,
    "play": hxlk.play,
    "pause": hxlk.pause,
    "stop": hxlk.stop,
    "estop": hxlk.estop,
    "reset": hxlk.reset,
    "jog_up": hxlk.jog_up,
    "jog_down": hxlk.jog_down,
}

PARAM_TARGETS = {
    "jog_step": "jog_step",
    "theta": "theta",
    "kp": "Kp",
    "kd": "Kd",
    "kv": "Kv",
    "fc": "Fc",
}

GET_TARGET_PACKETS: dict[str, PacketFn] = {
    "jog_step": hxlk.get_jog_step_size,
    "theta": hxlk.get_theta,
    "Kp": hxlk.get_kp,
    "Kd": hxlk.get_kd,
    "Kv": hxlk.get_kv,
    "Fc": hxlk.get_fc,
}

SET_TARGET_PACKETS: dict[str, PacketFn] = {
    "jog_step": hxlk.set_jog_step_size,
    "theta": hxlk.set_theta,
    "Kp": hxlk.set_kp,
    "Kd": hxlk.set_kd,
    "Kv": hxlk.set_kv,
    "Fc": hxlk.set_fc,
}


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
    import pandas as pd

    attempts = []
    suffix = path.suffix.lower()

    if suffix == ".tsv":
        attempts.append({"sep": "\t"})
    elif suffix == ".txt":
        attempts.extend([{"sep": r"\s+"}, {"sep": None, "engine": "python"}])
    else:
        attempts.extend([{"sep": None, "engine": "python"}, {"sep": ","}])

    errors = []

    for kwargs in attempts:
        try:
            frame = pd.read_csv(path, header=None, comment="#", **kwargs)
            return _coerce_numeric_table(frame, path.name)
        except Exception as exc:
            errors.append(str(exc))

    raise ValueError(f"could not read {path.name} as numeric text: {'; '.join(errors)}")


def _load_excel(path: Path) -> np.ndarray:
    import pandas as pd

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
    from scipy.io import loadmat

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


class Robot:
    def __init__(self, conn: Connection | None = None) -> None:
        self.conn = conn
        self.backend = SerialBackend()
        self._buf = bytearray()
        self.tx_seq = 0

        self.backend.on_rx = self._on_rx
        self.backend.on_ports = lambda ports: self._emit({"PORTS": ports})
        self.backend.on_lost = lambda: self._emit({"PORTS": []})

    # ---- events back to UI ----

    def _emit(self, event: dict) -> None:
        if self.conn is not None:
            self.conn.send(event)

    # ---- connection ----

    @property
    def portStr(self) -> str | None:
        return self.backend.portStr

    @property
    def is_connected(self) -> bool:
        return self.backend.is_connected

    def set_port(self, port: str | None) -> None:
        if port:
            self.backend.set_port(port.split(" (")[0])

    def connect(self, port: str | None = None) -> bool:
        self.set_port(port)
        ok = self.backend.connect()
        print(f"[robot] connect {self.portStr}: {ok}")
        return ok

    def disconnect(self) -> None:
        self.backend.disconnect()
        print("[robot] disconnected")

    # ---- tx ----

    def _tx(self, fn: PacketFn, *args: Any) -> bool:
        seq = self.tx_seq
        packet = fn(seq, *args)

        ok = self.backend.write(packet)

        if ok:
            self.tx_seq = (self.tx_seq + 1) & 0xFF

        msgid = packet[hxlk.MSGID_IDX]
        try:
            msg = hxlk.MsgId(msgid).name
        except ValueError:
            msg = f"UNKNOWN_0x{msgid:02X}"

        print(f"[tx] ok={ok} seq={seq} msgid=0x{msgid:02X} {msg}")
        return ok

    def send_command(self, command: str) -> bool:
        command = command.strip().lower()
        fn = USB_COMMAND_PACKETS.get(command)
        if fn is None:
            print(f"[robot] command has no USB packet: {command!r}")
            return False
        return self._tx(fn)

    def _target(self, target: Any) -> str | None:
        if target is None:
            return None
        return PARAM_TARGETS.get(str(target).strip().lower())

    def get_param(self, target: Any) -> bool:
        target_name = self._target(target)
        if target_name is None:
            print(f"[robot] unknown get target: {target!r}")
            return False

        return self._tx(GET_TARGET_PACKETS[target_name])

    def set_param(self, target: Any, value: Any) -> bool:
        target_name = self._target(target)

        if target_name is None:
            print(f"[robot] unknown set target: {target!r}")
            return False

        try:
            v = float(value)
        except (TypeError, ValueError):
            print(f"[robot] bad value for {target_name}: {value!r}")
            return False

        return self._tx(SET_TARGET_PACKETS[target_name], v)

    def upload(self, path: str) -> bool:
        try:
            theta = load_trajectory(path)
        except Exception as exc:
            print(f"[robot] upload rejected: {exc}")
            self._emit({"UPLOAD": {"ok": False, "path": path, "error": str(exc)}})
            return False

        omega = np.zeros(6, dtype=np.float32)
        checksum = 0

        print(f"[robot] upload {path}: {len(theta)} rows")

        for row, theta_row in enumerate(theta):
            checksum = crc32(hxlk.u32(row) + hxlk.f6(theta_row) + hxlk.f6(omega), checksum)

            if not self._tx(hxlk.store, row, theta_row, omega):
                error = f"store packet failed at row {row}"
                print(f"[robot] upload failed: {error}")
                self._emit({"UPLOAD": {"ok": False, "path": path, "rows": len(theta), "error": error}})
                return False

        checksum &= 0xFFFFFFFF
        ok = self._tx(hxlk.validate, len(theta), checksum)

        result = {
            "ok": ok,
            "path": path,
            "rows": len(theta),
            "crc32": checksum,
        }

        self._emit({"UPLOAD": result})
        print(f"[robot] upload validate ok={ok} rows={len(theta)} crc32=0x{checksum:08X}")
        return ok

    # ---- rx: frame + decode ----

    def _on_rx(self, data: bytes) -> None:
        self._buf.extend(data)

        while True:
            if len(self._buf) < hxlk.PACKET_LEN:
                break

            if self._buf[0] != hxlk.START_BYTE:
                idx = self._buf.find(bytes((hxlk.START_BYTE,)))
                if idx == -1:
                    self._buf.clear()
                    break
                del self._buf[:idx]
                continue

            frame = bytes(self._buf[:hxlk.PACKET_LEN])

            if hxlk.valid_packet(frame):
                del self._buf[:hxlk.PACKET_LEN]
                self.process_packet(frame)
                continue

            # Fixed-length packet failed CRC. Resync to the next candidate start.
            next_start = self._buf.find(bytes((hxlk.START_BYTE,)), 1)
            if next_start != -1:
                del self._buf[:next_start]
            elif len(self._buf) > 4096:
                self._buf.clear()
            else:
                del self._buf[:1]

    def decode_packet(self, packet: bytes) -> dict:
        msgid = packet[hxlk.MSGID_IDX]

        try:
            msg = hxlk.MsgId(msgid).name
        except ValueError:
            msg = f"UNKNOWN_0x{msgid:02X}"

        return {
            "timestamp_ns": time_ns(),
            "raw_packet": packet,

            "seq": packet[hxlk.SEQ_IDX],
            "msgid": msgid,
            "msg": msg,

            "start": packet[hxlk.START_IDX],
            "crc16": int.from_bytes(packet[hxlk.CRC_IDX:hxlk.CRC_IDX + 2], "big"),

            # Fixed-size payload field, bytes 3 .. 61. Unused tail bytes are zero.
            "payload": packet[hxlk.PAYLOAD_IDX:hxlk.CRC_IDX],
        }

    def process_packet(self, packet: bytes) -> None:
        decoded = self.decode_packet(packet)
        print("[rx]", decoded)
        self._emit({"PACKET": decoded})

    # ---- command dispatch ----

    def command_event(self, event: dict) -> bool:
        action = str(event.get("event", "")).strip().lower()
        value = event.get("value")
        print(f"[robot] event: {event}")

        match action:
            case "cmd":
                command = str(value).strip().lower()
                match command:
                    case "exit":
                        return False
                    case "connect":
                        self.connect()
                    case "disconnect":
                        self.disconnect()
                    case _:
                        self.send_command(command)

            case "get":
                self.get_param(value)

            case "set":
                if not isinstance(value, dict):
                    print(f"[robot] bad set payload: {value!r}")
                else:
                    name = value.get("name")
                    set_value = value.get("value")

                    if str(name).strip().lower() == "port":
                        self.set_port(set_value)
                    else:
                        self.set_param(name, set_value)

            case "upload":
                self.upload(str(value or ""))

            case _:
                print(f"[robot] unknown event action: {action!r}")

        return True

    def command(self, event: dict) -> bool:
        return self.command_event(event)


def run(conn: Connection) -> None:
    robot = Robot(conn)
    robot.backend.start_monitor()

    print("[robot] started")

    try:
        while True:
            event = conn.recv()
            if not robot.command(event):
                break

    except EOFError:
        print("[robot] pipe closed")

    except KeyboardInterrupt:
        pass

    finally:
        robot.disconnect()
        robot.backend.stop_monitor()
        print("[robot] stopped")
