"""Robot process.

Owns serial I/O.
Receives UI events through pipe.
Builds packets with monotonically increasing TX seq.
Frames RX bytes from Teensy and decodes valid packets into dicts.
"""

from __future__ import annotations

from multiprocessing.connection import Connection
from time import time_ns
from typing import Callable, Any

import hexlink as hxlk
from backend import SerialBackend


PacketFn = Callable[..., bytes]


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

    def enable(self) -> bool: return self._tx(hxlk.enable)
    def disable(self) -> bool: return self._tx(hxlk.disable)
    def calibrate(self) -> bool: return self._tx(hxlk.calibrate)
    def park(self) -> bool: return self._tx(hxlk.park)
    def stage(self) -> bool: return self._tx(hxlk.stage)
    def play(self) -> bool: return self._tx(hxlk.play)
    def pause(self) -> bool: return self._tx(hxlk.pause)
    def stop(self) -> bool: return self._tx(hxlk.stop)
    def estop(self) -> bool: return self._tx(hxlk.estop)
    def reset(self) -> bool: return self._tx(hxlk.reset)
    def jog_up(self) -> bool: return self._tx(hxlk.jog_up)
    def jog_down(self) -> bool: return self._tx(hxlk.jog_down)

    def set_jog_step_size(self, step: float) -> bool:
        return self._tx(hxlk.set_jog_step_size, float(step))

    def set_traj_cursor(self, index: float) -> bool:
        return self._tx(hxlk.traj_index, float(index))

    def get_gains(self) -> bool:
        return self._tx(hxlk.get_status_slaves)

    def get_status_master(self) -> bool:
        return self._tx(hxlk.get_status_master)

    def get_status_slaves(self) -> bool:
        return self._tx(hxlk.get_status_slaves)

    def set_gains(self, values: dict[str, float], axis_id: int = 0) -> bool:
        # UI names:
        # P  -> kp
        # D  -> kd
        # K  -> kv
        # Fc -> fc
        return self._tx(
            hxlk.axis_gains,
            axis_id,
            float(values["K"]),
            float(values["P"]),
            float(values["D"]),
            float(values["Fc"]),
        )

    def upload(self, path: str) -> bool:
        # Not enough protocol detail yet.
        # Upload probably needs: open file -> store(row, theta, omega) loop -> validate(length, crc32)
        print(f"[robot] upload not implemented yet: {path}")
        return True

    # ---- rx: frame + decode ----

    def _on_rx(self, data: bytes) -> None:
        self._buf.extend(data)

        while True:
            if len(self._buf) < 6:
                break

            if self._buf[0] != hxlk.START_BYTE:
                idx = self._buf.find(bytes((hxlk.START_BYTE,)))
                if idx == -1:
                    self._buf.clear()
                    break
                del self._buf[:idx]
                continue

            # Start byte at position 0. Search for end byte + CRC.
            found = False
            for i in range(3, len(self._buf) - 2):
                if self._buf[i] == hxlk.END_BYTE:
                    frame = bytes(self._buf[: i + 3])
                    if hxlk.valid_packet(frame):
                        del self._buf[: i + 3]
                        self.process_packet(frame)
                        found = True
                        break

            if not found:
                # No valid packet starting here. Resync to next start byte.
                next_start = self._buf.find(bytes((hxlk.START_BYTE,)), 1)
                if next_start != -1:
                    del self._buf[:next_start]
                elif len(self._buf) > 4096:
                    self._buf.clear()
                else:
                    break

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
            "end": packet[-3],
            "crc16": int.from_bytes(packet[-2:], "big"),

            # Variable-length payload, bytes 3 .. len-4.
            "payload": packet[hxlk.PAYLOAD_IDX:-3],
        }

    def process_packet(self, packet: bytes) -> None:
        decoded = self.decode_packet(packet)
        print("[rx]", decoded)
        self._emit({"PACKET": decoded})

    # ---- command dispatch ----

    def command(self, event: dict) -> bool:
        print(f"[robot] event: {event}")

        match event:
            case {"EXIT": _}:
                return False

            case {"PORT": port}:
                self.set_port(port)

            case {"CONNECT": port}:
                self.connect(port)

            case {"DISCONNECT": _}:
                self.disconnect()

            case {"ENABLE": _}:
                self.enable()

            case {"DISABLE": _}:
                self.disable()

            case {"CALIBRATE": _}:
                self.calibrate()

            case {"PARK": _}:
                self.park()

            case {"STAGE": _}:
                self.stage()

            case {"PLAY": _}:
                self.play()

            case {"PAUSE": _}:
                self.pause()

            case {"STOP": _}:
                self.stop()

            case {"ESTOP": _}:
                self.estop()

            case {"RESET": _}:
                self.reset()

            case {"JOG_UP": _}:
                self.jog_up()

            case {"JOG_DN": _}:
                self.jog_down()

            case {"SET_JOG_STEP_SIZE": step}:
                self.set_jog_step_size(step)

            case {"SET_GAINS": values}:
                self.set_gains(values)

            case {"GET_GAINS": _}:
                self.get_gains()

            case {"GET_STATUS_MASTER": _}:
                self.get_status_master()

            case {"GET_STATUS_SLAVES": _}:
                self.get_status_slaves()

            case {"SET_TRAJ_CURSOR": index}:
                self.set_traj_cursor(index)

            case {"UPLOAD": path}:
                self.upload(path)

            case _:
                print(f"[robot] unknown event: {event}")

        return True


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