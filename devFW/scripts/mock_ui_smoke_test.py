"""No-GUI smoke test for UI -> Robot -> Hexlink flow.

This script avoids customtkinter and hardware. It feeds the same event dicts
that ui.py emits into Robot, replaces SerialBackend with a fake backend, and
echoes Teensy-style LOG packets back into Robot's RX parser.
"""

from __future__ import annotations

import struct
import sys
import tempfile
import types
from contextlib import redirect_stdout
from dataclasses import dataclass, field
from io import StringIO
from pathlib import Path
from typing import Any


class MockConn:
    def __init__(self) -> None:
        self.events: list[dict[str, Any]] = []

    def send(self, event: dict[str, Any]) -> None:
        self.events.append(event)


def _install_mock_backend() -> type:
    backend = types.ModuleType("backend")

    class MockSerialBackend:
        def __init__(self) -> None:
            self.portStr: str | None = None
            self.is_connected = False
            self.writes: list[bytes] = []
            self.ack_seq = 0
            self.last_store_row = -1
            self.on_rx = lambda data: None
            self.on_ports = lambda ports: None
            self.on_lost = lambda: None

        def set_port(self, port: str) -> None:
            self.portStr = port

        def connect(self) -> bool:
            if not self.portStr:
                return False
            self.is_connected = True
            return True

        def disconnect(self) -> None:
            self.is_connected = False

        def write(self, data: bytes) -> bool:
            if not self.is_connected:
                return False

            import hexlink as hxlk

            if not hxlk.valid_packet(data):
                return False

            self.writes.append(data)
            for packet in _make_log_packets(data[hxlk.SEQ_IDX], _describe_packet(data), _packet_log_level(data)):
                self.on_rx(packet)

            # Emulate the master's upload flow control: STORE_ACK per relayed
            # row (real firmware acks every STORE_ACK_EVERY, but the PC-side
            # window accepts any cadence) and a final flush on VALIDATE.
            msgid = data[hxlk.MSGID_IDX]

            if msgid == hxlk.MsgId.STORE:
                self.last_store_row = int.from_bytes(data[hxlk.PAYLOAD_IDX:hxlk.PAYLOAD_IDX + 4], "little")
                self.on_rx(hxlk.store_ack(self.ack_seq, self.last_store_row))
                self.ack_seq = (self.ack_seq + 1) & 0xFF
            elif msgid == hxlk.MsgId.VALIDATE and self.last_store_row >= 0:
                self.on_rx(hxlk.store_ack(self.ack_seq, self.last_store_row))
                self.ack_seq = (self.ack_seq + 1) & 0xFF

            return True

        def start_monitor(self) -> None:
            self.on_ports(["COM9 (Mock Teensy)"])

        def stop_monitor(self) -> None:
            pass

    backend.SerialBackend = MockSerialBackend
    sys.modules["backend"] = backend
    return MockSerialBackend


def _make_log_packets(seq: int, text: str, level: str = "INFO") -> list[bytes]:
    import hexlink as hxlk

    msgid = hxlk.log_msgid_for_level(level)
    text_bytes = text.encode("utf-8")

    return [
        hxlk.packet(seq, msgid, text_bytes[offset:offset + hxlk.PAYLOAD_LEN])
        for offset in range(0, len(text_bytes), hxlk.PAYLOAD_LEN)
    ]


def _f32(payload: bytes, offset: int = 0) -> float:
    return struct.unpack("<f", payload[offset:offset + 4])[0]


def _u32(payload: bytes, offset: int = 0) -> int:
    return struct.unpack("<I", payload[offset:offset + 4])[0]


def _param_name(msg: Any) -> str:
    import hexlink as hxlk

    return {
        hxlk.MsgId.GET_JOG_STEP_SIZE: "jog_step",
        hxlk.MsgId.SET_JOG_STEP_SIZE: "jog_step",
        hxlk.MsgId.GET_THETA: "theta",
        hxlk.MsgId.SET_THETA: "theta",
        hxlk.MsgId.GET_KP: "Kp",
        hxlk.MsgId.SET_KP: "Kp",
        hxlk.MsgId.GET_KD: "Kd",
        hxlk.MsgId.SET_KD: "Kd",
        hxlk.MsgId.GET_KV: "Kv",
        hxlk.MsgId.SET_KV: "Kv",
        hxlk.MsgId.GET_FC: "Fc",
        hxlk.MsgId.SET_FC: "Fc",
        hxlk.MsgId.GET_CONTROLLER: "controller",
        hxlk.MsgId.SET_CONTROLLER: "controller",
        hxlk.MsgId.GET_CALIBRATION_LEVEL: "calibration_level",
        hxlk.MsgId.SET_CALIBRATION_LEVEL: "calibration_level",
        hxlk.MsgId.GET_PLAYHEAD: "playhead",
        hxlk.MsgId.SET_PLAYHEAD: "playhead",
        hxlk.MsgId.GET_TRAJECTORY_CAPACITY: "trajectory_capacity",
        hxlk.MsgId.SET_TRAJECTORY_CAPACITY: "trajectory_capacity",
    }[msg]


def _describe_packet(packet: bytes) -> str:
    import hexlink as hxlk

    msg = hxlk.MsgId(packet[hxlk.MSGID_IDX])
    payload = packet[hxlk.PAYLOAD_IDX:hxlk.CRC_IDX]

    command_msgs = {
        hxlk.MsgId.ENABLE,
        hxlk.MsgId.DISABLE,
        hxlk.MsgId.CALIBRATE,
        hxlk.MsgId.PARK,
        hxlk.MsgId.STAGE,
        hxlk.MsgId.PLAY,
        hxlk.MsgId.PAUSE,
        hxlk.MsgId.STOP,
        hxlk.MsgId.ESTOP,
        hxlk.MsgId.RESET,
        hxlk.MsgId.JOG_UP,
        hxlk.MsgId.JOG_DOWN,
        hxlk.MsgId.REBOOT,
        hxlk.MsgId.STATUS_REQ,
    }

    get_msgs = {
        hxlk.MsgId.GET_JOG_STEP_SIZE,
        hxlk.MsgId.GET_THETA,
        hxlk.MsgId.GET_KP,
        hxlk.MsgId.GET_KD,
        hxlk.MsgId.GET_KV,
        hxlk.MsgId.GET_FC,
        hxlk.MsgId.GET_CONTROLLER,
        hxlk.MsgId.GET_CALIBRATION_LEVEL,
        hxlk.MsgId.GET_PLAYHEAD,
        hxlk.MsgId.GET_TRAJECTORY_CAPACITY,
    }

    set_msgs = {
        hxlk.MsgId.SET_JOG_STEP_SIZE,
        hxlk.MsgId.SET_THETA,
        hxlk.MsgId.SET_KP,
        hxlk.MsgId.SET_KD,
        hxlk.MsgId.SET_KV,
        hxlk.MsgId.SET_FC,
        hxlk.MsgId.SET_PLAYHEAD,
    }

    if msg in command_msgs:
        return f"rx cmd {msg.name.lower()}"

    if msg in get_msgs:
        return f"rx get {_param_name(msg)}"

    if msg in set_msgs:
        return f"rx set {_param_name(msg)} value={_f32(payload):.6f}"

    if msg in (hxlk.MsgId.SET_CONTROLLER, hxlk.MsgId.SET_CALIBRATION_LEVEL):
        return f"rx set {_param_name(msg)} value={payload[0]}"

    if msg == hxlk.MsgId.STORE:
        row = _u32(payload)
        theta0 = _f32(payload, 4)
        theta5 = _f32(payload, 24)
        omega0 = _f32(payload, 28)
        return f"rx store row={row} theta0={theta0:.3f} theta5={theta5:.3f} omega0={omega0:.3f}"

    if msg == hxlk.MsgId.VALIDATE:
        length = _u32(payload)
        crc32_values = [_u32(payload, 4 + 4 * index) for index in range(3)]
        return (
            f"rx validate length={length} "
            f"crc32=[0x{crc32_values[0]:08X},0x{crc32_values[1]:08X},0x{crc32_values[2]:08X}]"
        )

    return f"rx unknown msgid=0x{int(msg):02X}"


def _packet_log_level(packet: bytes) -> str:
    import hexlink as hxlk

    msg = hxlk.MsgId(packet[hxlk.MSGID_IDX])

    if msg == hxlk.MsgId.STORE:
        return "DEBUG"

    return "INFO"


@dataclass
class SmokeHarness:
    robot: Any
    conn: MockConn
    show_robot_log: bool = False
    event_cursor: int = 0
    write_cursor: int = 0
    failures: list[str] = field(default_factory=list)

    @property
    def backend(self) -> Any:
        return self.robot.backend

    def run_event(self, label: str, event: dict[str, Any], expected_packets: int | None) -> bool:
        import hexlink as hxlk

        print(f"\n[ui] {label}: {event}")
        captured_robot_log = StringIO()
        with redirect_stdout(captured_robot_log):
            keep_running = self.robot.command(event)

        if self.show_robot_log:
            for line in captured_robot_log.getvalue().splitlines():
                print(f"  [robot] {line}")

        new_writes = self.backend.writes[self.write_cursor:]
        self.write_cursor = len(self.backend.writes)

        new_events = self.conn.events[self.event_cursor:]
        self.event_cursor = len(self.conn.events)

        if expected_packets is not None and len(new_writes) != expected_packets:
            self.failures.append(f"{label}: expected {expected_packets} packet(s), got {len(new_writes)}")

        for packet in new_writes:
            msg = hxlk.MsgId(packet[hxlk.MSGID_IDX]).name
            print(f"  [tx] seq={packet[hxlk.SEQ_IDX]:03d} msg={msg}")

        for response in new_events:
            if "PACKET" in response:
                packet = response["PACKET"]
                text = packet.get("text", "")
                level = packet.get("level", "INFO")
                print(f"  [rx] seq={packet['seq']:03d} msg={packet['msg']} level={level} text={text!r}")
            else:
                print(f"  [event] {response}")

        return keep_running

    def assert_state(self, label: str, condition: bool) -> None:
        status = "ok" if condition else "FAIL"
        print(f"  [{status}] {label}")
        if not condition:
            self.failures.append(label)


def _make_upload_file() -> str:
    path = Path(tempfile.gettempdir()) / "hexlink_mock_upload.csv"
    path.write_text(
        "\n".join(
            [
                "0,1,2,3,4,5",
                "10,11,12,13,14,15",
                "-1,-2,-3,-4,-5,-6",
            ]
        )
    )
    return str(path)


def main() -> int:
    import os
    import tempfile as _tempfile

    # No background status poll in the deterministic harness, and session
    # logs go to a scratch dir instead of scripts/logs.
    os.environ["HEXLINK_STATUS_POLL_S"] = "0"

    _install_mock_backend()

    from robot import Robot

    conn = MockConn()
    harness = SmokeHarness(Robot(conn), conn)
    harness.robot.session.log_dir = Path(_tempfile.mkdtemp(prefix="hexlink_mock_logs_"))

    harness.run_event(
        "Port dropdown select",
        {"event": "set", "value": {"name": "port", "value": "COM9 (Mock Teensy)"}},
        expected_packets=0,
    )
    harness.assert_state("port stripped to COM9", harness.robot.portStr == "COM9")

    # Connect now primes telemetry with one STATUS_REQ (firmware sends
    # nothing unprompted anymore).
    harness.run_event("Connect button", {"event": "cmd", "value": "connect"}, expected_packets=1)
    harness.assert_state("backend connected", harness.backend.is_connected)

    for command in (
        "enable",
        "disable",
        "calibrate",
        "park",
        "stage",
        "play",
        "pause",
        "stop",
        "estop",
        "reset",
        "jog_down",
        "jog_up",
        "reboot",
    ):
        harness.run_event(f"{command.upper()} button", {"event": "cmd", "value": command}, expected_packets=1)

    for target in ("jog_step", "theta", "Kp", "Kd", "Kv", "Fc", "controller", "calibration_level"):
        harness.run_event(f"GET {target}", {"event": "get", "value": target}, expected_packets=1)

    set_values = {
        "jog_step": 0.5,
        "theta": 12.5,
        "Kp": 10.0,
        "Kd": 1.25,
        "Kv": 2.5,
        "Fc": 50.0,
        "controller": 2,
        "calibration_level": 4,
    }

    for target, value in set_values.items():
        harness.run_event(
            f"SET {target}",
            {"event": "set", "value": {"name": target, "value": value}},
            expected_packets=1,
        )

    # Windowed upload: STOP first (playback must not compete with STORE
    # relays), then 3 STORE rows + VALIDATE, each row acked by the mock
    # master via STORE_ACK.
    upload_path = _make_upload_file()
    harness.run_event("Upload file", {"event": "upload", "value": upload_path}, expected_packets=5)

    upload_events = [event["UPLOAD"] for event in conn.events if "UPLOAD" in event]
    harness.assert_state("upload emitted ok result", bool(upload_events and upload_events[-1].get("ok")))
    harness.assert_state("upload row count is 3", bool(upload_events and upload_events[-1].get("rows") == 3))
    harness.assert_state("upload fully acked", harness.robot._store_acked_row == 2)

    # Master/slave orchestration telemetry (Stewart-platform integration):
    # these are never sent by the UI, they arrive unsolicited from the master
    # relaying a slave's CAL_STATUS/STATUS - simulate that directly on the RX
    # path rather than through harness.run_event (which models UI-triggered
    # commands).
    import hexlink as hxlk

    print("\n[master] Simulated CAL_STATUS/STATUS telemetry relayed from a slave")
    harness.backend.on_rx(hxlk.cal_status(70, 2, hxlk.CalPhase.SEEK_EXIT_FAR))
    harness.backend.on_rx(
        hxlk.status(71, 3, hxlk.STATUS_FLAG_AXIS_L_ENABLED | hxlk.STATUS_FLAG_AXIS_R_CALIBRATED, 5.0, -2.5, rx_packets=500, crc_errors=1, seq_gaps=0)
    )
    harness.backend.on_rx(
        hxlk.link_stats(72, [(1000, 0, 0), (500, 1, 0), (480, 0, 2), (490, 0, 0)])
    )
    harness.backend.on_rx(hxlk.feedback(73, 1, 10.0, 9.5, -1.0, -10.0, -9.5, 1.0, playhead=42))

    telemetry_events = [e["PACKET"] for e in conn.events[harness.event_cursor:] if "PACKET" in e]
    harness.event_cursor = len(conn.events)

    for packet in telemetry_events:
        print(f"  [rx] seq={packet['seq']:03d} msg={packet['msg']}")

    cal_status_packets = [p for p in telemetry_events if p.get("msg") == "CAL_STATUS"]
    status_packets = [p for p in telemetry_events if p.get("msg") == "STATUS"]
    link_stats_packets = [p for p in telemetry_events if p.get("msg") == "LINK_STATS"]

    harness.assert_state(
        "cal_status decoded slave+phase",
        bool(cal_status_packets) and cal_status_packets[0].get("cal_status") == {"slave": 2, "phase": hxlk.CalPhase.SEEK_EXIT_FAR},
    )

    status_decoded = status_packets[0].get("status") if status_packets else None
    harness.assert_state("status decoded slave", status_decoded is not None and status_decoded["slave"] == 3)
    harness.assert_state("status decoded flags", status_decoded is not None and status_decoded["axis_l_enabled"] and status_decoded["axis_r_calibrated"] and not status_decoded["axis_r_enabled"])
    harness.assert_state("status decoded theta", status_decoded is not None and status_decoded["theta_l_deg"] == 5.0 and status_decoded["theta_r_deg"] == -2.5)
    harness.assert_state(
        "status decoded link quality",
        status_decoded is not None and status_decoded.get("rx_packets") == 500 and status_decoded.get("crc_errors") == 1 and status_decoded.get("seq_gaps") == 0,
    )

    link_stats_decoded = link_stats_packets[0].get("link_stats") if link_stats_packets else None
    harness.assert_state(
        "link_stats decoded all 4 links",
        link_stats_decoded is not None
        and link_stats_decoded["pc"] == {"rx_packets": 1000, "crc_errors": 0, "seq_gaps": 0}
        and link_stats_decoded["slave1"] == {"rx_packets": 500, "crc_errors": 1, "seq_gaps": 0}
        and link_stats_decoded["slave2"] == {"rx_packets": 480, "crc_errors": 0, "seq_gaps": 2}
        and link_stats_decoded["slave3"] == {"rx_packets": 490, "crc_errors": 0, "seq_gaps": 0},
    )

    # FEEDBACK is recorded but deliberately never forwarded to the UI pipe -
    # a 100Hz stream must not be able to back up behind a slow UI.
    feedback_ui_events = [p for p in telemetry_events if p.get("msg") == "FEEDBACK"]
    harness.assert_state("feedback suppressed from UI pipe", not feedback_ui_events)

    feedback_decoded = harness.robot.decode_packet(
        hxlk.feedback(73, 1, 10.0, 9.5, -1.0, -10.0, -9.5, 1.0, playhead=42)
    ).get("feedback")
    harness.assert_state(
        "feedback decodes u/y/playhead",
        feedback_decoded is not None
        and feedback_decoded["slave"] == 1
        and feedback_decoded["u_l"] == 10.0
        and feedback_decoded["y_pos_l"] == 9.5
        and feedback_decoded["y_vel_l"] == -1.0
        and feedback_decoded["u_r"] == -10.0
        and feedback_decoded["playhead"] == 42,
    )

    harness.run_event("Disconnect button", {"event": "cmd", "value": "disconnect"}, expected_packets=0)
    harness.assert_state("backend disconnected", not harness.backend.is_connected)

    keep_running = harness.run_event("Window close", {"event": "cmd", "value": "exit"}, expected_packets=0)
    harness.assert_state("exit stops robot loop", keep_running is False)

    # 1 status_req on connect + 13 commands + 8 gets + 8 sets + upload (stop + 3 store + validate)
    expected_tx_count = 1 + 13 + 8 + 8 + 5
    harness.assert_state("total TX packet count", len(harness.backend.writes) == expected_tx_count)

    if harness.failures:
        print("\nFAILED")
        for failure in harness.failures:
            print(f"  - {failure}")
        return 1

    print(f"\nPASS: {expected_tx_count} packets sent and {len(conn.events)} robot response event(s) logged.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
