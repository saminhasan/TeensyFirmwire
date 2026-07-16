"""Serial transport. Owns the port, RX threads, USB discovery.

Protocol-agnostic: pumps raw byte chunks up via `on_rx`, knows nothing about
packet framing or robot semantics. One backend == one serial connection.
"""
import re
import queue
import threading
import logging
from typing import Callable

import serial
from serial.tools import list_ports
from usbx import usb, Device

TEENSY_VID = 0x16C0
TEENSY_PIDS = {0x0483}

log = logging.getLogger(__name__)


def _is_teensy(vid, pid) -> bool:
    return vid == TEENSY_VID and pid in TEENSY_PIDS


def teensy_ports() -> list[str]:
    out = []
    for p in list_ports.comports():
        if _is_teensy(getattr(p, "vid", None), getattr(p, "pid", None)):
            desc = re.sub(r"\s*\(COM\d+\)", "", p.description or "").strip()
            out.append(f"{p.device} ({desc})" if desc else p.device)
    return out


class SerialBackend:
    def __init__(self) -> None:
        self.port = serial.Serial(port=None, timeout=None)
        self.rx_q: queue.Queue[bytes | None] = queue.Queue()
        self.listen = threading.Event()
        self._threads: list[threading.Thread] = []

        # callbacks, set by the owner (Robot). Default no-ops.
        self.on_rx: Callable[[bytes], None] = lambda data: None
        self.on_ports: Callable[[list[str]], None] = lambda ports: None
        self.on_lost: Callable[[], None] = lambda: None

    # ---- state ----

    @property
    def portStr(self) -> str | None:
        return self.port.port

    @property
    def is_connected(self) -> bool:
        return self.port.is_open

    def set_port(self, port: str) -> None:
        self.port.port = port

    # ---- connection ----

    def connect(self) -> bool:
        if self.is_connected:
            return True
        if not self.portStr:
            log.warning("no port set")
            return False

        try:
            self.port.open()
            self.port.reset_input_buffer()
            self.port.reset_output_buffer()
        except serial.SerialException as e:
            log.error("cannot open %s: %s", self.portStr, e)
            return False
        except ValueError as e:
            log.error("bad port config: %s", e)
            return False

        log.info("connected to %s", self.portStr)

        self.rx_q = queue.Queue()
        self.listen.set()
        self._start_threads()

        return True

    def disconnect(self) -> None:
        self.listen.clear()

        had_threads = bool(self._threads)

        if self.port.is_open:
            try:
                self.port.cancel_read()
            except (serial.SerialException, TypeError):
                pass

        if had_threads:
            self.rx_q.put(None)

        for t in self._threads:
            t.join(timeout=1.0)

            if t.is_alive():
                log.warning("serial thread did not stop cleanly: %s", t.name)

        self._threads.clear()
        self._close_port()
        self.rx_q = queue.Queue()

    def _close_port(self) -> None:
        if self.port.is_open:
            try:
                self.port.close()
            except serial.SerialException as e:
                log.error("error closing %s: %s", self.portStr, e)

    # ---- threads ----

    def _start_threads(self) -> None:
        self._threads = [
            threading.Thread(target=self._reader,   daemon=True, name="rx-reader"),
            threading.Thread(target=self._consumer, daemon=True, name="rx-consumer"),
        ]
        for t in self._threads:
            t.start()

    def _reader(self) -> None:
        """Producer. Blocking read -> queue. Nothing else."""
        try:
            while self.listen.is_set():
                n = max(getattr(self.port, "in_waiting", 0), 1)
                data = self.port.read(n)
                if data:
                    self.rx_q.put(data)
        except serial.SerialException as e:
            log.error("serial lost: %s", e)
            self._handle_lost()
        except Exception as e:
            log.exception("reader crashed: %r", e)
            self._handle_lost()

    def _handle_lost(self) -> None:
        self.listen.clear()
        self._close_port()
        self.rx_q.put(None)
        self.on_lost()

    def _consumer(self) -> None:
        """Consumer. Blocks on queue, hands raw bytes to owner. None = stop."""
        while True:
            data = self.rx_q.get()
            if data is None:
                break
            self.on_rx(data)

    # ---- tx ----

    def write(self, data: bytes) -> bool:
        if not self.is_connected:
            log.error("write failed: not connected")
            return False
        try:
            n = self.port.write(data) or 0
            self.port.flush()
            return n == len(data)
        except serial.SerialTimeoutException:
            log.error("write timed out")
            return False
        except serial.PortNotOpenError:
            log.error("write failed: port not open")
            return False
        except serial.SerialException as e:
            log.error("write failed: serial error: %s", e)
            return False

    # ---- usb discovery ----

    def start_monitor(self) -> None:
        usb.on_connected(self._on_usb_change)
        usb.on_disconnected(self._on_usb_change)
        usb.start_monitor()  # type: ignore
        self.on_ports(teensy_ports())

    def stop_monitor(self) -> None:
        usb.on_connected(None)
        usb.on_disconnected(None)

    def _on_usb_change(self, dev: Device) -> None:
        if _is_teensy(dev.vid, dev.pid):
            self.on_ports(teensy_ports())
