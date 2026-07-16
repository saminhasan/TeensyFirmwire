from __future__ import annotations

from enum import IntEnum
from struct import pack
from typing import Any, Protocol, Sequence, TypeAlias

from fastcrc.crc16 import xmodem as _crc16_xmodem

PACKET_LEN = 64

START_BYTE = 0xA5

START_IDX = 0
SEQ_IDX = 1
MSGID_IDX = 2
PAYLOAD_IDX = 3
CRC_IDX = 62

PAYLOAD_LEN = CRC_IDX - PAYLOAD_IDX  # 59 bytes
CRC_RESIDUE = 0x0000


class NumpyLike(Protocol):
    shape: Any

    def reshape(self, *shape: int) -> Any: ...
    def tolist(self) -> Any: ...


Float6: TypeAlias = Sequence[float] | NumpyLike

GET_PARAM_BASE = 0x20
SET_PARAM_BASE = 0x40


class ParamId(IntEnum):
    JOG_STEP = 0x00
    THETA = 0x01
    KP = 0x02
    KD = 0x03
    KV = 0x04
    FC = 0x05
    CONTROLLER = 0x06
    CALIBRATION_LEVEL = 0x07
    PLAYHEAD = 0x08
    TRAJECTORY_CAPACITY = 0x09


PARAM_SPECS = {
    "jog_step": (ParamId.JOG_STEP, "f32", None),
    "theta": (ParamId.THETA, "f32", None),
    "Kp": (ParamId.KP, "f32", None),
    "Kd": (ParamId.KD, "f32", None),
    "Kv": (ParamId.KV, "f32", None),
    "Fc": (ParamId.FC, "f32", None),
    "controller": (ParamId.CONTROLLER, "u8", (1, 3)),
    "calibration_level": (ParamId.CALIBRATION_LEVEL, "u8", (0, 6)),
    "playhead": (ParamId.PLAYHEAD, "f32", None),
    "trajectory_capacity": (ParamId.TRAJECTORY_CAPACITY, "u32", None),
}

PARAM_READONLY = {
    "trajectory_capacity",
}

PARAM_ALIASES = {
    "jog_step": "jog_step",
    "jog_step_size": "jog_step",
    "theta": "theta",
    "kp": "Kp",
    "kd": "Kd",
    "kv": "Kv",
    "fc": "Fc",
    "controller": "controller",
    "controller_type": "controller",
    "calibration_level": "calibration_level",
    "cal_level": "calibration_level",
    "playhead": "playhead",
    "trajectory_capacity": "trajectory_capacity",
    "traj_capacity": "trajectory_capacity",
    "capacity": "trajectory_capacity",
}


class MsgId(IntEnum):
    ENABLE = 0x01
    DISABLE = 0x02
    CALIBRATE = 0x03
    PARK = 0x04
    STAGE = 0x05
    PLAY = 0x06
    PAUSE = 0x07
    STOP = 0x08
    ESTOP = 0x09
    RESET = 0x0A
    JOG_UP = 0x0B
    JOG_DOWN = 0x0C
    REBOOT = 0x0D
    STATUS_REQ = 0x0E

    GET_JOG_STEP_SIZE = GET_PARAM_BASE + ParamId.JOG_STEP
    GET_THETA = GET_PARAM_BASE + ParamId.THETA
    GET_KP = GET_PARAM_BASE + ParamId.KP
    GET_KD = GET_PARAM_BASE + ParamId.KD
    GET_KV = GET_PARAM_BASE + ParamId.KV
    GET_FC = GET_PARAM_BASE + ParamId.FC
    GET_CONTROLLER = GET_PARAM_BASE + ParamId.CONTROLLER
    GET_CALIBRATION_LEVEL = GET_PARAM_BASE + ParamId.CALIBRATION_LEVEL
    GET_PLAYHEAD = GET_PARAM_BASE + ParamId.PLAYHEAD
    GET_TRAJECTORY_CAPACITY = GET_PARAM_BASE + ParamId.TRAJECTORY_CAPACITY

    SET_JOG_STEP_SIZE = SET_PARAM_BASE + ParamId.JOG_STEP
    SET_THETA = SET_PARAM_BASE + ParamId.THETA
    SET_KP = SET_PARAM_BASE + ParamId.KP
    SET_KD = SET_PARAM_BASE + ParamId.KD
    SET_KV = SET_PARAM_BASE + ParamId.KV
    SET_FC = SET_PARAM_BASE + ParamId.FC
    SET_CONTROLLER = SET_PARAM_BASE + ParamId.CONTROLLER
    SET_CALIBRATION_LEVEL = SET_PARAM_BASE + ParamId.CALIBRATION_LEVEL
    SET_PLAYHEAD = SET_PARAM_BASE + ParamId.PLAYHEAD
    SET_TRAJECTORY_CAPACITY = SET_PARAM_BASE + ParamId.TRAJECTORY_CAPACITY

    STORE = 0x60
    VALIDATE = 0x61

    # Master/slave orchestration (Stewart-platform integration). The PC never
    # sends or needs to send these - CAL_STATUS/STATUS arrive from a slave
    # (relayed through the master) as telemetry; CAL_GATE/PLAY_IDX are
    # master -> slave only and just pass through here for visibility/testing.
    CAL_STATUS = 0x62
    CAL_GATE = 0x63
    PLAY_IDX = 0x64
    STATUS = 0x65
    LINK_STATS = 0x66
    FEEDBACK = 0x67
    STORE_ACK = 0x68

    LOG_DEBUG = 0x80
    LOG_INFO = 0x81
    LOG_WARNING = 0x82
    LOG_ERROR = 0x83
    LOG_CRITICAL = 0x84


class CalPhase(IntEnum):
    """Mirrors CalPhase in the shared Hexlink Arduino library (hexlink.h)."""
    IDLE = 0
    SEEK_ENTER = 1
    SEEK_EXIT_FAR = 2
    SEEK_ENTER_BACK = 3
    SEEK_EXIT_NEAR = 4
    DONE = 5
    FAILED = 6


CAL_GATE_HOLD = 0
CAL_GATE_PROCEED = 1

# STATUS payload layout - mirrors STATUS_FLAG_* / the byte layout in hexlink.h.
STATUS_FLAG_AXIS_L_ENABLED = 1 << 0
STATUS_FLAG_AXIS_R_ENABLED = 1 << 1
STATUS_FLAG_AXIS_L_CALIBRATED = 1 << 2
STATUS_FLAG_AXIS_R_CALIBRATED = 1 << 3
STATUS_FLAG_AXIS_L_FAULT = 1 << 4
STATUS_FLAG_AXIS_R_FAULT = 1 << 5
STATUS_FLAG_ESTOP = 1 << 6


LOG_MSG_LEVELS = {
    MsgId.LOG_DEBUG: ("DEBUG", 10),
    MsgId.LOG_INFO: ("INFO", 20),
    MsgId.LOG_WARNING: ("WARNING", 30),
    MsgId.LOG_ERROR: ("ERROR", 40),
    MsgId.LOG_CRITICAL: ("CRITICAL", 50),
}


def is_log_msgid(msgid: MsgId | int) -> bool:
    try:
        msg = MsgId(msgid)
    except ValueError:
        return False

    return msg in LOG_MSG_LEVELS


def log_msgid_for_level(level: str | int) -> MsgId:
    if isinstance(level, int):
        if level >= 50:
            return MsgId.LOG_CRITICAL
        if level >= 40:
            return MsgId.LOG_ERROR
        if level >= 30:
            return MsgId.LOG_WARNING
        if level >= 20:
            return MsgId.LOG_INFO
        return MsgId.LOG_DEBUG

    token = str(level).strip().upper()
    return {
        "DEBUG": MsgId.LOG_DEBUG,
        "INFO": MsgId.LOG_INFO,
        "WARNING": MsgId.LOG_WARNING,
        "WARN": MsgId.LOG_WARNING,
        "ERROR": MsgId.LOG_ERROR,
        "CRITICAL": MsgId.LOG_CRITICAL,
    }.get(token, MsgId.LOG_INFO)


def crc16(data: bytes | bytearray | memoryview) -> int:
    return _crc16_xmodem(bytes(data)) & 0xFFFF


def packet(seq: int, msgid: MsgId | int, payload: bytes = b"") -> bytes:
    if not 0 <= seq <= 0xFF:
        raise ValueError("seq must fit in uint8")
    if not 0 <= int(msgid) <= 0xFF:
        raise ValueError("msgid must fit in uint8")
    if len(payload) > PAYLOAD_LEN:
        raise ValueError(f"payload too long: {len(payload)} > {PAYLOAD_LEN}")

    p = bytearray(PACKET_LEN)
    p[START_IDX] = START_BYTE
    p[SEQ_IDX] = seq
    p[MSGID_IDX] = int(msgid)
    p[PAYLOAD_IDX:PAYLOAD_IDX + len(payload)] = payload

    c = crc16(p[:CRC_IDX])
    p[CRC_IDX] = c >> 8
    p[CRC_IDX + 1] = c & 0xFF
    return bytes(p)


def valid_packet(p: bytes | bytearray | memoryview) -> bool:
    return (
        len(p) == PACKET_LEN
        and p[START_IDX] == START_BYTE
        and crc16(p) == CRC_RESIDUE
    )


def u32(x: int) -> bytes:
    if not 0 <= x <= 0xFFFFFFFF:
        raise ValueError("uint32 out of range")
    return pack("<I", x)


def f32(x: float) -> bytes:
    return pack("<f", x)


def u8(x: int) -> bytes:
    if not 0 <= x <= 0xFF:
        raise ValueError("uint8 out of range")
    return bytes((x,))


def f6(xs: Float6) -> bytes:
    if hasattr(xs, "shape") and hasattr(xs, "reshape"):
        shape = tuple(int(i) for i in xs.shape)  # type: ignore
        if shape not in ((6,), (6, 1), (1, 6)):
            raise ValueError(f"expected numpy shape (6,), (6,1), or (1,6), got {shape}")
        vals = xs.reshape(6).tolist()  # type: ignore
        return pack("<6f", *(float(x) for x in vals))

    vals = list(xs)  # type: ignore[arg-type]

    if len(vals) == 6 and all(isinstance(v, Sequence) and not isinstance(v, bytes | str) for v in vals):
        vals = [v[0] for v in vals]  # type: ignore[index]
    elif len(vals) == 1 and isinstance(vals[0], Sequence) and not isinstance(vals[0], bytes | str):
        vals = list(vals[0])  # type: ignore[arg-type]

    if len(vals) != 6:
        raise ValueError(f"expected 6 floats, got {len(vals)}")

    return pack("<6f", *(float(x) for x in vals))


def param_name(name: str) -> str:
    key = str(name).strip().lower()
    try:
        return PARAM_ALIASES[key]
    except KeyError as exc:
        raise ValueError(f"unknown parameter: {name!r}") from exc


def param_id(name: str) -> ParamId:
    return PARAM_SPECS[param_name(name)][0]


def param_kind(name: str) -> str:
    return PARAM_SPECS[param_name(name)][1]


def param_range(name: str) -> tuple[int, int] | None:
    return PARAM_SPECS[param_name(name)][2]


def param_readonly(name: str) -> bool:
    return param_name(name) in PARAM_READONLY


def get_param_msgid(name: str) -> MsgId:
    return MsgId(GET_PARAM_BASE + int(param_id(name)))


def set_param_msgid(name: str) -> MsgId:
    return MsgId(SET_PARAM_BASE + int(param_id(name)))


def _u8_param_payload(name: str, value: int | float) -> bytes:
    raw = float(value)

    if not raw.is_integer():
        raise ValueError(f"{param_name(name)} must be an integer")

    v = int(raw)
    limits = param_range(name)

    if limits and not limits[0] <= v <= limits[1]:
        raise ValueError(f"{param_name(name)} must be in range {limits[0]}..{limits[1]}")

    return u8(v)


def get_param(seq: int, name: str) -> bytes:
    return packet(seq, get_param_msgid(name))


def set_param(seq: int, name: str, value: int | float) -> bytes:
    canonical = param_name(name)

    if param_readonly(canonical):
        raise ValueError(f"{canonical} is read-only")

    kind = param_kind(canonical)

    if kind == "u8":
        payload = _u8_param_payload(canonical, value)
    elif kind == "f32":
        payload = f32(float(value))
    elif kind == "u32":
        payload = u32(int(value))
    else:
        raise ValueError(f"unsupported parameter kind {kind!r} for {canonical}")

    return packet(seq, set_param_msgid(canonical), payload)


# simple command packets

def enable(seq: int) -> bytes: return packet(seq, MsgId.ENABLE)
def disable(seq: int) -> bytes: return packet(seq, MsgId.DISABLE)
def calibrate(seq: int) -> bytes: return packet(seq, MsgId.CALIBRATE)
def park(seq: int) -> bytes: return packet(seq, MsgId.PARK)
def stage(seq: int) -> bytes: return packet(seq, MsgId.STAGE)
def play(seq: int) -> bytes: return packet(seq, MsgId.PLAY)
def pause(seq: int) -> bytes: return packet(seq, MsgId.PAUSE)
def stop(seq: int) -> bytes: return packet(seq, MsgId.STOP)
def estop(seq: int) -> bytes: return packet(seq, MsgId.ESTOP)
def reset(seq: int) -> bytes: return packet(seq, MsgId.RESET)
def jog_up(seq: int) -> bytes: return packet(seq, MsgId.JOG_UP)
def jog_down(seq: int) -> bytes: return packet(seq, MsgId.JOG_DOWN)
def reboot(seq: int) -> bytes: return packet(seq, MsgId.REBOOT)
def status_req(seq: int) -> bytes: return packet(seq, MsgId.STATUS_REQ)
def get_jog_step_size(seq: int) -> bytes: return get_param(seq, "jog_step")
def get_theta(seq: int) -> bytes: return get_param(seq, "theta")
def get_kp(seq: int) -> bytes: return get_param(seq, "Kp")
def get_kd(seq: int) -> bytes: return get_param(seq, "Kd")
def get_kv(seq: int) -> bytes: return get_param(seq, "Kv")
def get_fc(seq: int) -> bytes: return get_param(seq, "Fc")
def get_controller(seq: int) -> bytes: return get_param(seq, "controller")
def get_calibration_level(seq: int) -> bytes: return get_param(seq, "calibration_level")
def get_playhead(seq: int) -> bytes: return get_param(seq, "playhead")
def get_trajectory_capacity(seq: int) -> bytes: return get_param(seq, "trajectory_capacity")


def msg_param_name(msgid: MsgId | int) -> str | None:
    raw = int(msgid)

    if GET_PARAM_BASE <= raw < GET_PARAM_BASE + len(ParamId):
        param = ParamId(raw - GET_PARAM_BASE)
    elif SET_PARAM_BASE <= raw < SET_PARAM_BASE + len(ParamId):
        param = ParamId(raw - SET_PARAM_BASE)
    else:
        return None

    for name, spec in PARAM_SPECS.items():
        if spec[0] == param:
            return name

    return None


def decode_param_payload(name: str, payload: bytes | bytearray | memoryview) -> int | float | None:
    kind = param_kind(name)
    data = bytes(payload)

    if kind == "u8":
        return data[0] if data else 0

    if kind == "u32":
        if len(data) < 4:
            return None
        return int.from_bytes(data[:4], "little")

    if kind == "f32":
        if len(data) < 4:
            return None
        from struct import unpack
        return unpack("<f", data[:4])[0]

    return None


# typed payload packets

def set_jog_step_size(seq: int, step: float) -> bytes:
    return set_param(seq, "jog_step", step)

def set_theta(seq: int, theta: float) -> bytes:
    return set_param(seq, "theta", theta)

def set_kp(seq: int, kp: float) -> bytes:
    return set_param(seq, "Kp", kp)

def set_kd(seq: int, kd: float) -> bytes:
    return set_param(seq, "Kd", kd)

def set_kv(seq: int, kv: float) -> bytes:
    return set_param(seq, "Kv", kv)

def set_fc(seq: int, fc: float) -> bytes:
    return set_param(seq, "Fc", fc)

def set_controller(seq: int, controller_type: int) -> bytes:
    return set_param(seq, "controller", controller_type)

def set_calibration_level(seq: int, level: int) -> bytes:
    return set_param(seq, "calibration_level", level)

def set_playhead(seq: int, playhead: float) -> bytes:
    return set_param(seq, "playhead", playhead)

def store(seq: int, row: int, theta: Float6, omega: Float6) -> bytes:
    return packet(seq, MsgId.STORE, u32(row) + f6(theta) + f6(omega))

def validate(seq: int, length: int, crc32_values: Sequence[int]) -> bytes:
    values = list(crc32_values)

    if len(values) != 3:
        raise ValueError(f"validate needs 3 pair CRC32 values, got {len(values)}")

    return packet(seq, MsgId.VALIDATE, u32(length) + b"".join(u32(value & 0xFFFFFFFF) for value in values))


# master/slave orchestration packets - the PC only ever decodes these (for
# telemetry display / test harnesses), it never has a reason to send them.
#
# CAL_STATUS/STATUS as the PC actually receives them: the master prepends
# the source slave number (1-3) before relaying, since the raw packet a
# slave builds carries no notion of which of the 3 slaves sent it (see
# CAL_STATUS_PC_PAYLOAD_LEN/STATUS_PC_PAYLOAD_LEN in hexlink.h). The builders
# below model that master-forwarded shape, for test harnesses.

def cal_status(seq: int, slave: int, phase: CalPhase | int) -> bytes:
    return packet(seq, MsgId.CAL_STATUS, u8(slave) + u8(int(phase)))

def cal_gate(seq: int, hold: bool) -> bytes:
    return packet(seq, MsgId.CAL_GATE, u8(CAL_GATE_HOLD if hold else CAL_GATE_PROCEED))

def play_idx(seq: int, row: int) -> bytes:
    return packet(seq, MsgId.PLAY_IDX, u32(row))

def status(
    seq: int,
    slave: int,
    flags: int,
    theta_l_deg: float,
    theta_r_deg: float,
    rx_packets: int = 0,
    crc_errors: int = 0,
    seq_gaps: int = 0,
) -> bytes:
    return packet(
        seq,
        MsgId.STATUS,
        u8(slave) + u8(flags) + f32(theta_l_deg) + f32(theta_r_deg)
        + u32(rx_packets) + u32(crc_errors) + u32(seq_gaps),
    )

def link_stats(seq: int, links: Sequence[tuple[int, int, int]]) -> bytes:
    """links: 4 (rx_packets, crc_errors, seq_gaps) tuples, in order [PC, slave1, slave2, slave3]."""
    if len(links) != 4:
        raise ValueError(f"link_stats needs exactly 4 links, got {len(links)}")

    payload = b"".join(u32(rx) + u32(crc) + u32(gaps) for rx, crc, gaps in links)
    return packet(seq, MsgId.LINK_STATS, payload)


# FEEDBACK as the PC receives it (master-forwarded, source-slave prefixed):
# the one streamed message - controller input u and measured output y per
# axis, body-frame degrees, plus the playhead row. Only flows while an axis
# is enabled.

def feedback(
    seq: int,
    slave: int,
    u_l: float, y_pos_l: float, y_vel_l: float,
    u_r: float, y_pos_r: float, y_vel_r: float,
    playhead: int = 0,
) -> bytes:
    return packet(
        seq,
        MsgId.FEEDBACK,
        u8(slave)
        + f32(u_l) + f32(y_pos_l) + f32(y_vel_l)
        + f32(u_r) + f32(y_pos_r) + f32(y_vel_r)
        + u32(playhead),
    )


def decode_feedback(payload: bytes | bytearray | memoryview) -> dict[str, Any] | None:
    from struct import unpack

    data = bytes(payload)
    if len(data) < 29:
        return None

    u_l, y_pos_l, y_vel_l, u_r, y_pos_r, y_vel_r = unpack("<6f", data[1:25])
    playhead = int.from_bytes(data[25:29], "little")

    return {
        "slave": data[0],
        "u_l": u_l, "y_pos_l": y_pos_l, "y_vel_l": y_vel_l,
        "u_r": u_r, "y_pos_r": y_pos_r, "y_vel_r": y_vel_r,
        "playhead": playhead,
    }


# Upload flow control - master acks the highest trajectory row relayed to
# all 3 slaves; the PC keeps at most STORE_WINDOW rows unacknowledged and
# resends from the last ack on timeout.
STORE_ACK_EVERY = 16
STORE_WINDOW = 32


def store_ack(seq: int, row: int) -> bytes:
    return packet(seq, MsgId.STORE_ACK, u32(row))


def decode_store_ack(payload: bytes | bytearray | memoryview) -> int | None:
    data = bytes(payload)
    if len(data) < 4:
        return None
    return int.from_bytes(data[:4], "little")


def decode_cal_status(payload: bytes | bytearray | memoryview) -> dict[str, Any] | None:
    data = bytes(payload)
    if len(data) < 2:
        return None

    try:
        phase = CalPhase(data[1])
    except ValueError:
        return None

    return {"slave": data[0], "phase": phase}

def decode_status(payload: bytes | bytearray | memoryview) -> dict[str, Any] | None:
    from struct import unpack

    data = bytes(payload)
    if len(data) < 10:
        return None

    flags = data[1]
    theta_l, theta_r = unpack("<ff", data[2:10])

    decoded = {
        "slave": data[0],
        "axis_l_enabled": bool(flags & STATUS_FLAG_AXIS_L_ENABLED),
        "axis_r_enabled": bool(flags & STATUS_FLAG_AXIS_R_ENABLED),
        "axis_l_calibrated": bool(flags & STATUS_FLAG_AXIS_L_CALIBRATED),
        "axis_r_calibrated": bool(flags & STATUS_FLAG_AXIS_R_CALIBRATED),
        "axis_l_fault": bool(flags & STATUS_FLAG_AXIS_L_FAULT),
        "axis_r_fault": bool(flags & STATUS_FLAG_AXIS_R_FAULT),
        "estop": bool(flags & STATUS_FLAG_ESTOP),
        "theta_l_deg": theta_l,
        "theta_r_deg": theta_r,
    }

    if len(data) >= 22:
        rx_packets, crc_errors, seq_gaps = unpack("<III", data[10:22])
        decoded["rx_packets"] = rx_packets
        decoded["crc_errors"] = crc_errors
        decoded["seq_gaps"] = seq_gaps

    return decoded


def decode_link_stats(payload: bytes | bytearray | memoryview) -> dict[str, Any] | None:
    from struct import unpack

    data = bytes(payload)
    if len(data) < 48:
        return None

    names = ("pc", "slave1", "slave2", "slave3")
    links = {}

    for i, name in enumerate(names):
        rx_packets, crc_errors, seq_gaps = unpack("<III", data[i * 12:i * 12 + 12])
        links[name] = {"rx_packets": rx_packets, "crc_errors": crc_errors, "seq_gaps": seq_gaps}

    return links


if __name__ == "__main__":
    from math import isclose
    from struct import unpack

    def check(p: bytes, seq: int, msgid: MsgId, payload: bytes = b"") -> None:
        assert isinstance(p, bytes)
        assert len(p) == PACKET_LEN

        assert p[START_IDX] == START_BYTE
        assert p[SEQ_IDX] == seq
        assert p[MSGID_IDX] == msgid

        assert p[PAYLOAD_IDX:PAYLOAD_IDX + len(payload)] == payload
        assert p[PAYLOAD_IDX + len(payload):CRC_IDX] == bytes(CRC_IDX - PAYLOAD_IDX - len(payload))

        assert valid_packet(p)
        assert crc16(p) == CRC_RESIDUE

    # ----- simple commands -----

    simple = [
        (enable, MsgId.ENABLE),
        (disable, MsgId.DISABLE),
        (calibrate, MsgId.CALIBRATE),
        (park, MsgId.PARK),
        (stage, MsgId.STAGE),
        (play, MsgId.PLAY),
        (pause, MsgId.PAUSE),
        (stop, MsgId.STOP),
        (estop, MsgId.ESTOP),
        (reset, MsgId.RESET),
        (jog_up, MsgId.JOG_UP),
        (jog_down, MsgId.JOG_DOWN),
        (reboot, MsgId.REBOOT),
        (status_req, MsgId.STATUS_REQ),
        (get_jog_step_size, MsgId.GET_JOG_STEP_SIZE),
        (get_theta, MsgId.GET_THETA),
        (get_kp, MsgId.GET_KP),
        (get_kd, MsgId.GET_KD),
        (get_kv, MsgId.GET_KV),
        (get_fc, MsgId.GET_FC),
        (get_controller, MsgId.GET_CONTROLLER),
        (get_calibration_level, MsgId.GET_CALIBRATION_LEVEL),
        (get_playhead, MsgId.GET_PLAYHEAD),
    ]

    for seq, (fn, msgid) in enumerate(simple):
        check(fn(seq), seq, msgid)

    # ----- scalar payloads -----

    p = set_jog_step_size(20, 0.125)
    check(p, 20, MsgId.SET_JOG_STEP_SIZE, f32(0.125))
    assert isclose(unpack("<f", p[PAYLOAD_IDX:PAYLOAD_IDX + 4])[0], 0.125)

    p = set_theta(21, 12.5)
    check(p, 21, MsgId.SET_THETA, f32(12.5))
    assert isclose(unpack("<f", p[PAYLOAD_IDX:PAYLOAD_IDX + 4])[0], 12.5)

    scalar_sets = [
        (set_kp, MsgId.SET_KP, 2.2),
        (set_kd, MsgId.SET_KD, 3.3),
        (set_kv, MsgId.SET_KV, 1.1),
        (set_fc, MsgId.SET_FC, 50.0),
        (set_playhead, MsgId.SET_PLAYHEAD, 123.0),
    ]

    for i, (fn, msgid, value) in enumerate(scalar_sets, start=24):
        p = fn(i, value)
        check(p, i, msgid, f32(value))
        assert isclose(unpack("<f", p[PAYLOAD_IDX:PAYLOAD_IDX + 4])[0], value, rel_tol=1e-6)

    p = set_controller(28, 2)
    check(p, 28, MsgId.SET_CONTROLLER, u8(2))

    p = set_calibration_level(29, 4)
    check(p, 29, MsgId.SET_CALIBRATION_LEVEL, u8(4))

    p = get_param(30, "cal_level")
    check(p, 30, MsgId.GET_CALIBRATION_LEVEL)

    p = set_param(31, "controller_type", 3)
    check(p, 31, MsgId.SET_CONTROLLER, u8(3))

    # ----- 6-float payloads -----

    theta = [1, 2, 3, 4, 5, 6]
    omega = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]

    # ----- store -----

    p = store(40, 123, theta, omega)
    payload = u32(123) + f6(theta) + f6(omega)
    check(p, 40, MsgId.STORE, payload)

    row = unpack("<I", p[PAYLOAD_IDX:PAYLOAD_IDX + 4])[0]
    vals = unpack("<12f", p[PAYLOAD_IDX + 4:PAYLOAD_IDX + 52])

    assert row == 123
    for a, b in zip(vals[:6], theta):
        assert isclose(a, b, rel_tol=1e-6)
    for a, b in zip(vals[6:], omega):
        assert isclose(a, b, rel_tol=1e-6)

    # ----- validate -----

    p = validate(50, 1000, [0x12345678, 0x23456789, 0x3456789A])
    check(p, 50, MsgId.VALIDATE, u32(1000) + u32(0x12345678) + u32(0x23456789) + u32(0x3456789A))

    length, crc0, crc1, crc2 = unpack("<IIII", p[PAYLOAD_IDX:PAYLOAD_IDX + 16])
    assert length == 1000
    assert [crc0, crc1, crc2] == [0x12345678, 0x23456789, 0x3456789A]

    # ----- master/slave orchestration (Stewart-platform integration) -----

    p = cal_status(60, 2, CalPhase.SEEK_EXIT_FAR)
    check(p, 60, MsgId.CAL_STATUS, u8(2) + u8(int(CalPhase.SEEK_EXIT_FAR)))
    decoded = decode_cal_status(p[PAYLOAD_IDX:PAYLOAD_IDX + 2])
    assert decoded == {"slave": 2, "phase": CalPhase.SEEK_EXIT_FAR}

    p = cal_gate(61, True)
    check(p, 61, MsgId.CAL_GATE, u8(CAL_GATE_HOLD))

    p = cal_gate(62, False)
    check(p, 62, MsgId.CAL_GATE, u8(CAL_GATE_PROCEED))

    p = play_idx(63, 4242)
    check(p, 63, MsgId.PLAY_IDX, u32(4242))
    assert unpack("<I", p[PAYLOAD_IDX:PAYLOAD_IDX + 4])[0] == 4242

    flags = STATUS_FLAG_AXIS_L_ENABLED | STATUS_FLAG_AXIS_R_CALIBRATED | STATUS_FLAG_ESTOP
    p = status(64, 3, flags, 12.5, -7.25, rx_packets=1000, crc_errors=2, seq_gaps=1)
    check(
        p, 64, MsgId.STATUS,
        u8(3) + u8(flags) + f32(12.5) + f32(-7.25) + u32(1000) + u32(2) + u32(1),
    )
    decoded = decode_status(p[PAYLOAD_IDX:PAYLOAD_IDX + 22])
    assert decoded is not None
    assert decoded["slave"] == 3
    assert decoded["axis_l_enabled"] is True
    assert decoded["axis_r_enabled"] is False
    assert decoded["axis_r_calibrated"] is True
    assert decoded["axis_l_calibrated"] is False
    assert decoded["estop"] is True
    assert isclose(decoded["theta_l_deg"], 12.5, rel_tol=1e-6)
    assert isclose(decoded["theta_r_deg"], -7.25, rel_tol=1e-6)
    assert decoded["rx_packets"] == 1000
    assert decoded["crc_errors"] == 2
    assert decoded["seq_gaps"] == 1

    # decode_status still works on the old 10-byte payload (no link-quality fields)
    decoded_short = decode_status(p[PAYLOAD_IDX:PAYLOAD_IDX + 10])
    assert decoded_short is not None
    assert "rx_packets" not in decoded_short

    links = [(100, 0, 0), (200, 1, 0), (300, 0, 2), (400, 3, 1)]
    p = link_stats(65, links)
    expected_payload = b"".join(u32(rx) + u32(crc) + u32(gaps) for rx, crc, gaps in links)
    check(p, 65, MsgId.LINK_STATS, expected_payload)
    decoded = decode_link_stats(p[PAYLOAD_IDX:PAYLOAD_IDX + 48])
    assert decoded is not None
    assert decoded["pc"] == {"rx_packets": 100, "crc_errors": 0, "seq_gaps": 0}
    assert decoded["slave1"] == {"rx_packets": 200, "crc_errors": 1, "seq_gaps": 0}
    assert decoded["slave2"] == {"rx_packets": 300, "crc_errors": 0, "seq_gaps": 2}
    assert decoded["slave3"] == {"rx_packets": 400, "crc_errors": 3, "seq_gaps": 1}

    try:
        link_stats(0, [(1, 2, 3)])
        raise AssertionError("link_stats with != 4 links should fail")
    except ValueError:
        pass

    p = feedback(66, 2, 1.5, 1.25, -0.5, -2.0, -1.75, 0.25, playhead=777)
    check(
        p, 66, MsgId.FEEDBACK,
        u8(2) + f32(1.5) + f32(1.25) + f32(-0.5) + f32(-2.0) + f32(-1.75) + f32(0.25) + u32(777),
    )
    decoded = decode_feedback(p[PAYLOAD_IDX:PAYLOAD_IDX + 29])
    assert decoded is not None
    assert decoded["slave"] == 2
    assert isclose(decoded["u_l"], 1.5, rel_tol=1e-6)
    assert isclose(decoded["y_pos_l"], 1.25, rel_tol=1e-6)
    assert isclose(decoded["y_vel_l"], -0.5, rel_tol=1e-6)
    assert isclose(decoded["u_r"], -2.0, rel_tol=1e-6)
    assert isclose(decoded["y_pos_r"], -1.75, rel_tol=1e-6)
    assert isclose(decoded["y_vel_r"], 0.25, rel_tol=1e-6)
    assert decoded["playhead"] == 777

    p = store_ack(67, 8595)
    check(p, 67, MsgId.STORE_ACK, u32(8595))
    assert decode_store_ack(p[PAYLOAD_IDX:PAYLOAD_IDX + 4]) == 8595

    assert decode_cal_status(b"") is None
    assert decode_status(b"\x00") is None
    assert decode_link_stats(b"\x00") is None
    assert decode_feedback(b"\x00") is None
    assert decode_store_ack(b"") is None



    # ----- accepted Float6 shapes -----

    assert f6([[1], [2], [3], [4], [5], [6]]) == f6(theta) # type:ignore[arg-type]
    assert f6([[1, 2, 3, 4, 5, 6]]) == f6(theta)# type:ignore[arg-type]

    # ----- accepted NumPy shapes, if NumPy is installed -----

    try:
        import numpy as np

        a = np.array([1, 2, 3, 4, 5, 6], dtype=np.float32)
        b = np.array([[1], [2], [3], [4], [5], [6]], dtype=np.float32)
        c = np.array([[1, 2, 3, 4, 5, 6]], dtype=np.float32)

        assert f6(a) == f6(theta)
        assert f6(b) == f6(theta)
        assert f6(c) == f6(theta)

    except ImportError:
        pass

    # ----- error tests -----

    try:
        packet(-1, MsgId.ENABLE)
        raise AssertionError("negative seq should fail")
    except ValueError:
        pass

    try:
        packet(256, MsgId.ENABLE)
        raise AssertionError("seq > 255 should fail")
    except ValueError:
        pass

    try:
        packet(0, 256)
        raise AssertionError("msgid > 255 should fail")
    except ValueError:
        pass

    try:
        packet(0, MsgId.ENABLE, bytes(PAYLOAD_LEN + 1))
        raise AssertionError("oversized payload should fail")
    except ValueError:
        pass

    try:
        f6([1, 2, 3])
        raise AssertionError("bad float6 length should fail")
    except ValueError:
        pass

    try:
        u32(-1)
        raise AssertionError("negative uint32 should fail")
    except ValueError:
        pass

    try:
        u32(0x1_0000_0000)
        raise AssertionError("uint32 overflow should fail")
    except ValueError:
        pass

    try:
        set_controller(0, 4)
        raise AssertionError("bad controller type should fail")
    except ValueError:
        pass

    try:
        set_calibration_level(0, 7)
        raise AssertionError("bad calibration level should fail")
    except ValueError:
        pass

    # ----- corruption test -----

    p = bytearray(enable(99))
    p[PAYLOAD_IDX] ^= 0x01
    assert not valid_packet(bytes(p))

    print("all packet tests passed")
