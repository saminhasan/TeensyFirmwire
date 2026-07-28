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
import logging
import os
import threading

import hexlink as hxlk
from backend import SerialBackend
from session_log import SessionRecorder
from trajectory_upload import build_upload_packets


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
    "reboot": hxlk.reboot,
    "status_req": hxlk.status_req,
}

PARAM_TARGETS = dict(hxlk.PARAM_ALIASES)

LOG_LEVELS = {
    "CRITICAL": logging.CRITICAL,
    "ERROR": logging.ERROR,
    "WARNING": logging.WARNING,
    "INFO": logging.INFO,
    "DEBUG": logging.DEBUG,
    "NOTSET": logging.NOTSET,
}

log = logging.getLogger(__name__)
rx_log = logging.getLogger("hexlink.rx")


def _log_level(value: Any, default: int = logging.WARNING) -> int:
    if value is None:
        return default

    token = str(value).strip().upper()

    if not token:
        return default

    if token.isdigit():
        return int(token)

    return LOG_LEVELS.get(token, default)


class Robot:
    def __init__(self, conn: Connection | None = None) -> None:
        self.conn = conn
        self.backend = SerialBackend()
        self.session = SessionRecorder()
        self._buf = bytearray()
        self.tx_seq = 0
        self.rx_log_level = _log_level(os.environ.get("HEXLINK_RX_LOG_LEVEL", os.environ.get("HEXLINK_LOG_LEVEL")), logging.DEBUG)
        self.trajectory_capacity_rows: int | None = None

        # Upload flow control - acks arrive on the backend reader thread,
        # upload() waits on the command thread.
        self._store_acked_row = -1
        self._store_ack_event = threading.Event()

        # Two threads can transmit (command thread + status poll thread);
        # 64-byte packets must never interleave on the wire.
        self._tx_lock = threading.Lock()

        # PC-driven status poll: the firmware never sends telemetry
        # unprompted (except the FEEDBACK stream while enabled), so the PC
        # asks - once on connect, then every status_poll_s. <= 0 disables.
        self.status_poll_s = float(os.environ.get("HEXLINK_STATUS_POLL_S", "2.0"))
        self._poll_stop = threading.Event()
        self._poll_thread: threading.Thread | None = None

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
        if ok:
            log.debug("connect %s: ok", self.portStr)
            self.session.start()
            self._tx(hxlk.status_req)
            self._start_status_poll()
        else:
            log.error("connect %s: failed", self.portStr)
        return ok

    def disconnect(self) -> None:
        self._stop_status_poll()
        self.backend.disconnect()
        self.session.stop()
        log.debug("disconnected")

    def _start_status_poll(self) -> None:
        if self.status_poll_s <= 0 or self._poll_thread is not None:
            return

        self._poll_stop.clear()
        self._poll_thread = threading.Thread(target=self._status_poll_loop, daemon=True, name="status-poll")
        self._poll_thread.start()

    def _stop_status_poll(self) -> None:
        if self._poll_thread is None:
            return

        self._poll_stop.set()
        self._poll_thread.join(timeout=1.0)
        self._poll_thread = None

    def _status_poll_loop(self) -> None:
        while not self._poll_stop.wait(self.status_poll_s):
            if self.is_connected:
                self._tx(hxlk.status_req)

    # ---- tx ----

    def _tx(self, fn: PacketFn, *args: Any) -> bool:
        seq = self.tx_seq
        packet = fn(seq, *args)
        return self._write_packet(packet)

    def _write_packet(self, packet: bytes) -> bool:
        with self._tx_lock:
            ok = self.backend.write(packet)

        if ok:
            self.tx_seq = (packet[hxlk.SEQ_IDX] + 1) & 0xFF

        msgid = packet[hxlk.MSGID_IDX]
        try:
            msg = hxlk.MsgId(msgid).name
        except ValueError:
            msg = f"UNKNOWN_0x{msgid:02X}"

        if ok:
            log.debug("tx ok seq=%03d msgid=0x%02X %s", packet[hxlk.SEQ_IDX], msgid, msg)
        else:
            log.error("tx failed seq=%03d msgid=0x%02X %s", packet[hxlk.SEQ_IDX], msgid, msg)

        self.session.record("tx", {**self.decode_packet(packet), "ok": ok})
        return ok

    def send_command(self, command: str) -> bool:
        command = command.strip().lower()
        fn = USB_COMMAND_PACKETS.get(command)
        if fn is None:
            log.warning("command has no USB packet: %r", command)
            return False
        return self._tx(fn)

    def _target(self, target: Any) -> str | None:
        if target is None:
            return None
        return PARAM_TARGETS.get(str(target).strip().lower())

    def get_param(self, target: Any) -> bool:
        target_name = self._target(target)
        if target_name is None:
            log.warning("unknown get target: %r", target)
            return False

        return self._tx(hxlk.get_param, target_name)

    def set_param(self, target: Any, value: Any) -> bool:
        target_name = self._target(target)

        if target_name is None:
            log.warning("unknown set target: %r", target)
            return False

        if hxlk.param_readonly(target_name):
            log.warning("cannot set read-only target: %s", target_name)
            return False

        try:
            if hxlk.param_kind(target_name) == "u8":
                raw = float(value)
                if not raw.is_integer():
                    raise ValueError
                v = int(raw)
                limits = hxlk.param_range(target_name)
                if limits and not limits[0] <= v <= limits[1]:
                    raise ValueError
            elif hxlk.param_kind(target_name) == "f32":
                v = float(value)
            else:
                v = int(value)
        except (TypeError, ValueError):
            log.warning("bad value for %s: %r", target_name, value)
            return False

        return self._tx(hxlk.set_param, target_name, v)

    def upload(self, path: str) -> bool:
        try:
            packets = build_upload_packets(path, self.tx_seq)
        except Exception as exc:
            log.error("upload rejected: %s", exc)
            self._emit({"UPLOAD": {"ok": False, "path": path, "error": str(exc)}})
            return False

        row_count = len(packets) - 1
        validate_packet = packets[-1]
        crc32_values = [
            int.from_bytes(validate_packet[hxlk.PAYLOAD_IDX + 4 + 4 * index:hxlk.PAYLOAD_IDX + 8 + 4 * index], "little")
            for index in range(3)
        ]

        if self.trajectory_capacity_rows is not None and row_count > self.trajectory_capacity_rows:
            error = f"trajectory has {row_count} rows, capacity is {self.trajectory_capacity_rows}"
            log.error("upload rejected: %s", error)
            self._emit({"UPLOAD": {"ok": False, "path": path, "rows": row_count, "error": error}})
            return False

        log.info("upload %s: %d rows", path, row_count)

        # Playback's 1kHz PLAY_IDX broadcast competes with STORE relays for
        # the same master->slave links - stop it before pushing rows.
        self._tx(hxlk.stop)

        error = self._upload_windowed(packets[:-1], validate_packet)

        if error is not None:
            log.error("upload failed: %s", error)
            self._emit({"UPLOAD": {"ok": False, "path": path, "rows": row_count, "error": error}})
            return False

        result = {
            "ok": True,
            "path": path,
            "rows": row_count,
            "crc32_pairs": crc32_values,
        }

        self._emit({"UPLOAD": result})
        log.info(
            "upload complete rows=%d crc32_pairs=[0x%08X, 0x%08X, 0x%08X]",
            row_count,
            crc32_values[0],
            crc32_values[1],
            crc32_values[2],
        )
        return True

    def _reseq(self, packet: bytes) -> bytes:
        return hxlk.packet(self.tx_seq, packet[hxlk.MSGID_IDX], packet[hxlk.PAYLOAD_IDX:hxlk.CRC_IDX])

    # Windowed-ACK flow control: never more than STORE_WINDOW rows
    # unacknowledged in flight. The master acks the highest contiguous row it
    # relayed to all 3 slaves (every STORE_ACK_EVERY rows, plus on VALIDATE);
    # a stalled window times out here and resends from the last ack - rows
    # are idempotent, so resending is always safe. Returns None on success,
    # an error string on failure.
    def _upload_windowed(self, store_packets: list[bytes], validate_packet: bytes) -> str | None:
        total = len(store_packets)
        self._store_acked_row = -1
        self._store_ack_event.clear()

        next_to_send = 0
        validate_sent = False
        retries = 0

        while True:
            while next_to_send < total and next_to_send - self._store_acked_row <= hxlk.STORE_WINDOW:
                if not self._write_packet(self._reseq(store_packets[next_to_send])):
                    return f"serial write failed at row {next_to_send}"
                next_to_send += 1

            if next_to_send >= total and not validate_sent:
                # All rows are out - VALIDATE both triggers the slaves' CRC
                # check and flushes the master's final partial-window ack.
                if not self._write_packet(self._reseq(validate_packet)):
                    return "serial write failed at validate"
                validate_sent = True

            if self._store_ack_event.wait(timeout=1.0):
                self._store_ack_event.clear()

                if self._store_acked_row >= total - 1:
                    return None

                retries = 0
                continue

            retries += 1

            if retries > 5:
                return f"upload stalled at row {self._store_acked_row + 1} ({self._store_acked_row + 1}/{total} acked)"

            log.warning("upload ack timeout, resending from row %d", self._store_acked_row + 1)
            next_to_send = self._store_acked_row + 1
            validate_sent = False

    # ---- rx: frame + decode ----

    def _on_rx(self, data: bytes) -> None:
        self._buf.extend(data)

        while True:
            if not self._buf:
                break

            if self._buf[0] != hxlk.START_BYTE:
                idx = self._buf.find(bytes((hxlk.START_BYTE,)))
                if idx == -1:
                    self._buf.clear()
                    break
                del self._buf[:idx]
                continue

            if len(self._buf) < hxlk.MSGID_IDX + 1:
                break

            if len(self._buf) < hxlk.PACKET_LEN:
                break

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

        decoded = {
            "timestamp_ns": time_ns(),
            "raw_packet": packet,

            "seq": packet[hxlk.SEQ_IDX],
            "msgid": msgid,
            "msg": msg,

            "start": packet[hxlk.START_IDX],
        }

        if hxlk.is_log_msgid(msgid):
            payload = packet[hxlk.PAYLOAD_IDX:hxlk.CRC_IDX].rstrip(b"\x00")
            text = payload.decode("utf-8", errors="replace")
            level, levelno = hxlk.LOG_MSG_LEVELS[hxlk.MsgId(msgid)]

            decoded.update({
                "crc16": int.from_bytes(packet[hxlk.CRC_IDX:hxlk.CRC_IDX + 2], "big"),
                "payload": payload,
                "raw_text": text,
                "level": level,
                "levelno": levelno,
                "text": text,
            })
            return decoded

        payload = packet[hxlk.PAYLOAD_IDX:hxlk.CRC_IDX]

        decoded.update({
            "crc16": int.from_bytes(packet[hxlk.CRC_IDX:hxlk.CRC_IDX + 2], "big"),
            "payload": payload,
        })

        param_name = hxlk.msg_param_name(msgid)

        if param_name is not None:
            decoded["param"] = param_name
            decoded["value"] = hxlk.decode_param_payload(param_name, payload)
            return decoded

        if msgid == hxlk.MsgId.CAL_STATUS:
            decoded["cal_status"] = hxlk.decode_cal_status(payload)
            return decoded

        if msgid == hxlk.MsgId.STATUS:
            decoded["status"] = hxlk.decode_status(payload)
            return decoded

        if msgid == hxlk.MsgId.LINK_STATS:
            decoded["link_stats"] = hxlk.decode_link_stats(payload)
            return decoded

        if msgid == hxlk.MsgId.FEEDBACK:
            decoded["feedback"] = hxlk.decode_feedback(payload)
            return decoded

        if msgid == hxlk.MsgId.STORE_ACK:
            decoded["store_ack"] = hxlk.decode_store_ack(payload)
            return decoded

        return decoded

    def _log_rx(self, decoded: dict) -> None:
        if hxlk.is_log_msgid(decoded["msgid"]):
            levelno = decoded.get("levelno", logging.INFO)

            if levelno >= self.rx_log_level:
                rx_log.log(levelno, "seq=%03d %s", decoded["seq"], decoded.get("text", ""))

            return

        if self.rx_log_level <= logging.DEBUG:
            rx_log.debug("seq=%03d msg=%s crc=0x%04X", decoded["seq"], decoded["msg"], decoded["crc16"])

    def process_packet(self, packet: bytes) -> None:
        decoded = self.decode_packet(packet)
        self._log_rx(decoded)
        self.session.record("rx", decoded)

        ack = decoded.get("store_ack")
        if isinstance(ack, int):
            if ack > self._store_acked_row:
                self._store_acked_row = ack
            self._store_ack_event.set()

        if decoded.get("param") == "trajectory_capacity" and isinstance(decoded.get("value"), int):
            value = int(decoded["value"])

            if value > 0:
                if self.trajectory_capacity_rows is None:
                    self.trajectory_capacity_rows = value
                else:
                    self.trajectory_capacity_rows = min(self.trajectory_capacity_rows, value)

        # FEEDBACK streams at 200Hz per enabled slave (FEEDBACK_INTERVAL_MS=5)
        # - it goes to the session log (above) but not through the UI pipe; the
        # UI must never be a consumer that real-time data can back up behind.
        if "feedback" in decoded:
            return

        self._emit({"PACKET": decoded})

    # ---- command dispatch ----

    def command_event(self, event: dict) -> bool:
        action = str(event.get("event", "")).strip().lower()
        value = event.get("value")
        log.debug("event: %s", event)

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
                    log.warning("bad set payload: %r", value)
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
                log.warning("unknown event action: %r", action)

        return True

    def command(self, event: dict) -> bool:
        return self.command_event(event)


def run(conn: Connection) -> None:
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s: %(message)s", force=True)
    rx_log.setLevel(logging.DEBUG)

    robot = Robot(conn)
    robot.backend.start_monitor()

    log.debug("started")

    try:
        while True:
            event = conn.recv()
            if not robot.command(event):
                break

    except EOFError:
        log.info("pipe closed")

    except KeyboardInterrupt:
        pass

    finally:
        robot.disconnect()
        robot.backend.stop_monitor()
        log.debug("stopped")
