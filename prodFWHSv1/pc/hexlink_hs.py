"""HexlinkHS v1 - PC side of the wire protocol.

Mirror of lib/HexlinkHS/src/hexlink_hs.h. Every constant, enum member and
payload offset here has a counterpart there, and tools/protocol_check.py
parses both files and asserts they agree - so the two halves cannot drift
apart the way devFW's did.

Frame:

    [0]      START  0xA5
    [1]      SEQ    per-link monotonic uint8
    [2]      MSGID
    [3..61]  PAYLOAD (59 bytes, zero padded)
    [62..63] CRC16/XMODEM of bytes [0..61], big endian
"""

from __future__ import annotations

from enum import IntEnum
from struct import pack, unpack
from typing import Any, Protocol, Sequence, TypeAlias

# ---------------------------------------------------------------------------
# Frame
# ---------------------------------------------------------------------------

PACKET_LEN = 64
START_BYTE = 0xA5

START_IDX = 0
SEQ_IDX = 1
MSGID_IDX = 2
PAYLOAD_IDX = 3
CRC_IDX = 62
PAYLOAD_LEN = CRC_IDX - PAYLOAD_IDX  # 59

CRC_RESIDUE = 0x0000

# ---------------------------------------------------------------------------
# Parameters
# ---------------------------------------------------------------------------

GET_PARAM_BASE = 0x20
SET_PARAM_BASE = 0x40


class ParamId(IntEnum):
    JOG_STEP = 0x00
    THETA = 0x01
    KP = 0x02
    KI = 0x03
    KD = 0x04
    KV = 0x05
    FC = 0x06
    VMAX = 0x07
    AMAX = 0x08
    CONTROLLER = 0x09
    CALIBRATION_LEVEL = 0x0A
    PLAYHEAD = 0x0B
    TRAJECTORY_CAPACITY = 0x0C
    COUNT = 0x0D


PARAM_COUNT = int(ParamId.COUNT)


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

    GET_JOG_STEP = GET_PARAM_BASE + ParamId.JOG_STEP
    GET_THETA = GET_PARAM_BASE + ParamId.THETA
    GET_KP = GET_PARAM_BASE + ParamId.KP
    GET_KI = GET_PARAM_BASE + ParamId.KI
    GET_KD = GET_PARAM_BASE + ParamId.KD
    GET_KV = GET_PARAM_BASE + ParamId.KV
    GET_FC = GET_PARAM_BASE + ParamId.FC
    GET_VMAX = GET_PARAM_BASE + ParamId.VMAX
    GET_AMAX = GET_PARAM_BASE + ParamId.AMAX
    GET_CONTROLLER = GET_PARAM_BASE + ParamId.CONTROLLER
    GET_CALIBRATION_LEVEL = GET_PARAM_BASE + ParamId.CALIBRATION_LEVEL
    GET_PLAYHEAD = GET_PARAM_BASE + ParamId.PLAYHEAD
    GET_TRAJECTORY_CAPACITY = GET_PARAM_BASE + ParamId.TRAJECTORY_CAPACITY

    SET_JOG_STEP = SET_PARAM_BASE + ParamId.JOG_STEP
    SET_THETA = SET_PARAM_BASE + ParamId.THETA
    SET_KP = SET_PARAM_BASE + ParamId.KP
    SET_KI = SET_PARAM_BASE + ParamId.KI
    SET_KD = SET_PARAM_BASE + ParamId.KD
    SET_KV = SET_PARAM_BASE + ParamId.KV
    SET_FC = SET_PARAM_BASE + ParamId.FC
    SET_VMAX = SET_PARAM_BASE + ParamId.VMAX
    SET_AMAX = SET_PARAM_BASE + ParamId.AMAX
    SET_CONTROLLER = SET_PARAM_BASE + ParamId.CONTROLLER
    SET_CALIBRATION_LEVEL = SET_PARAM_BASE + ParamId.CALIBRATION_LEVEL
    SET_PLAYHEAD = SET_PARAM_BASE + ParamId.PLAYHEAD
    SET_TRAJECTORY_CAPACITY = SET_PARAM_BASE + ParamId.TRAJECTORY_CAPACITY

    STORE = 0x60
    VALIDATE = 0x61

    CAL_STATUS = 0x62
    CAL_GATE = 0x63
    PLAY_IDX = 0x64
    STATUS = 0x65
    LINK_STATS = 0x66
    FEEDBACK = 0x67
    STORE_ACK = 0x68
    AXIS_ACK = 0x69

    LOG_DEBUG = 0x80
    LOG_INFO = 0x81
    LOG_WARNING = 0x82
    LOG_ERROR = 0x83
    LOG_CRITICAL = 0x84


class CalPhase(IntEnum):
    IDLE = 0
    SEEK_ENTER = 1
    SEEK_EXIT_FAR = 2
    SEEK_ENTER_BACK = 3
    SEEK_EXIT_NEAR = 4
    DONE = 5
    FAILED = 6


class AxisState(IntEnum):
    UNKNOWN = 0
    IDLE = 1
    ENABLING = 2
    ENABLED = 3
    CALIBRATING = 4
    FAULTED = 5
    REFUSED = 6


class AxisReason(IntEnum):
    NONE = 0
    NO_CONTROLLER = 1
    STALE_ANGLE = 2
    FAULT_ACTIVE = 3
    TIMEOUT_STOP = 4
    TIMEOUT_ANGLE = 5
    TIMEOUT_START = 6
    DRIVER_RES = 7
    ESTOP = 8
    NOT_STAGED = 9
    NOT_CALIBRATED = 10
    OVER_TEMP = 11


class DriverResult(IntEnum):
    """SteadyWin GIM result codes, spec rev2.2 Table 5."""

    OK = 0x00
    FAILURE = 0x01
    UNKNOWN_COMMAND = 0x02
    UNKNOWN_ID = 0x03
    READ_ONLY_REGISTER = 0x04
    UNKNOWN_REGISTER = 0x05
    STRING_FORMAT = 0x06
    DATA_FORMAT = 0x07
    WRITE_ONLY_REGISTER = 0x0B


# SteadyWin fault bits, spec rev2.2 Table 9.
FAULT_NONE = 0x00
FAULT_FOC_FREQ_HIGH = 0x01
FAULT_OVER_VOLTAGE = 0x02
FAULT_UNDER_VOLTAGE = 0x04
FAULT_OVER_TEMPERATURE = 0x08
FAULT_START_FAILURE = 0x10
FAULT_OVER_CURRENT = 0x40
FAULT_SOFTWARE_EXCEPTION = 0x80

FAULT_LATCHING_MASK = (
    FAULT_OVER_VOLTAGE | FAULT_UNDER_VOLTAGE | FAULT_OVER_TEMPERATURE | FAULT_SOFTWARE_EXCEPTION
)

FAULT_NAMES = {
    FAULT_FOC_FREQ_HIGH: "foc_freq_too_high",
    FAULT_OVER_VOLTAGE: "over_voltage",
    FAULT_UNDER_VOLTAGE: "under_voltage",
    FAULT_OVER_TEMPERATURE: "over_temperature",
    FAULT_START_FAILURE: "start_failure",
    FAULT_OVER_CURRENT: "over_current",
    FAULT_SOFTWARE_EXCEPTION: "software_exception",
}


def fault_names(fault: int) -> list[str]:
    """Decode a SteadyWin fault bitmask into readable names."""
    if not fault:
        return []
    return [name for bit, name in FAULT_NAMES.items() if fault & bit]


# ---------------------------------------------------------------------------
# Payload layouts
# ---------------------------------------------------------------------------

CAL_STATUS_LEN = 2
CAL_STATUS_OFF_DEV = 0
CAL_STATUS_OFF_PHASE = 1

CAL_GATE_LEN = 1
CAL_GATE_HOLD = 0
CAL_GATE_PROCEED = 1

PLAY_IDX_LEN = 4

STORE_LEN = 52
STORE_OFF_ROW = 0
STORE_OFF_THETA = 4
STORE_OFF_OMEGA = 28

VALIDATE_LEN = 16
VALIDATE_OFF_LENGTH = 0
VALIDATE_OFF_CRC = 4

STORE_ACK_LEN = 4

AXIS_ACK_LEN = 6
AXIS_ACK_OFF_DEV = 0
AXIS_ACK_OFF_AXIS = 1
AXIS_ACK_OFF_STATE = 2
AXIS_ACK_OFF_RESULT = 3
AXIS_ACK_OFF_FAULT = 4
AXIS_ACK_OFF_REASON = 5

STATUS_LEN = 36
STATUS_OFF_DEV = 0
STATUS_OFF_FLAGS = 1
STATUS_OFF_THETA_L = 2
STATUS_OFF_THETA_R = 6
STATUS_OFF_RX_PACKETS = 10
STATUS_OFF_CRC_ERRORS = 14
STATUS_OFF_SEQ_GAPS = 18
STATUS_OFF_STATE_L = 22
STATUS_OFF_STATE_R = 23
STATUS_OFF_FAULT_L = 24
STATUS_OFF_FAULT_R = 25
STATUS_OFF_TEMP_L = 26
STATUS_OFF_TEMP_R = 27
STATUS_OFF_LOG_DROPPED = 28
STATUS_OFF_DEADLINE_MISSES = 32

STATUS_FLAG_AXIS_L_ENABLED = 1 << 0
STATUS_FLAG_AXIS_R_ENABLED = 1 << 1
STATUS_FLAG_AXIS_L_CALIBRATED = 1 << 2
STATUS_FLAG_AXIS_R_CALIBRATED = 1 << 3
STATUS_FLAG_AXIS_L_FAULT = 1 << 4
STATUS_FLAG_AXIS_R_FAULT = 1 << 5
STATUS_FLAG_ESTOP = 1 << 6
STATUS_FLAG_PLAYBACK = 1 << 7

LINK_STATS_NUM_LINKS = 4
LINK_STATS_BYTES_PER_LINK = 12
LINK_STATS_LEN = LINK_STATS_NUM_LINKS * LINK_STATS_BYTES_PER_LINK

FEEDBACK_LEN = 44
FEEDBACK_OFF_DEV = 0
FEEDBACK_OFF_IDX = 1
FEEDBACK_OFF_U_L = 5
FEEDBACK_OFF_Y_POS_L = 9
FEEDBACK_OFF_Y_VEL_L = 13
FEEDBACK_OFF_Y_TRQ_L = 17
FEEDBACK_OFF_U_R = 21
FEEDBACK_OFF_Y_POS_R = 25
FEEDBACK_OFF_Y_VEL_R = 29
FEEDBACK_OFF_Y_TRQ_R = 33
FEEDBACK_OFF_FLAGS = 37
FEEDBACK_OFF_TEMP_L = 38
FEEDBACK_OFF_TEMP_R = 39
FEEDBACK_OFF_TICK = 40

FEEDBACK_FLAG_L_RESPONDED = 1 << 0
FEEDBACK_FLAG_R_RESPONDED = 1 << 1
FEEDBACK_FLAG_L_SPEED_MODE = 1 << 2
FEEDBACK_FLAG_R_SPEED_MODE = 1 << 3
FEEDBACK_FLAG_PLAYBACK = 1 << 4

# ---------------------------------------------------------------------------
# Timing and flow control
# ---------------------------------------------------------------------------

TICK_US = 1000
TASK_START_US = 150
TASK_END_US = TICK_US - TASK_START_US

ANGLE_MAX_AGE_TICKS = 1
DRIVER_RESPONSE_TIMEOUT_TICKS = 20

PLAY_IDX_INTERVAL_TICKS = 10
PLAY_IDX_DEADBAND_ROWS = 2

STORE_ACK_EVERY = 16
STORE_WINDOW = 32

HEALTH_POLL_INTERVAL_TICKS = 100

LOG_TOKENS_PER_SEC = 50
LOG_BURST = 30


class LogLevel(IntEnum):
    DEBUG = 10
    INFO = 20
    WARNING = 30
    ERROR = 40
    CRITICAL = 50


LOG_MSG_LEVELS = {
    MsgId.LOG_DEBUG: ("DEBUG", 10),
    MsgId.LOG_INFO: ("INFO", 20),
    MsgId.LOG_WARNING: ("WARNING", 30),
    MsgId.LOG_ERROR: ("ERROR", 40),
    MsgId.LOG_CRITICAL: ("CRITICAL", 50),
}

# ---------------------------------------------------------------------------
# CRC16/XMODEM
#
# Table built the same way the firmware builds it (poly 0x1021, MSB first, no
# reflection, no final xor), so the two implementations are provably the same
# algorithm rather than two independent guesses at one. Pure Python keeps this
# module dependency-free; tests cross-check it against fastcrc when installed.
# ---------------------------------------------------------------------------


def _build_crc16_table() -> tuple[int, ...]:
    table = []
    for i in range(256):
        crc = i << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
        table.append(crc)
    return tuple(table)


CRC16_TABLE = _build_crc16_table()


def crc16(data: bytes | bytearray | memoryview) -> int:
    crc = 0x0000
    for byte in bytes(data):
        crc = ((crc << 8) ^ CRC16_TABLE[((crc >> 8) ^ byte) & 0xFF]) & 0xFFFF
    return crc


# ---------------------------------------------------------------------------
# Scalar encoding
# ---------------------------------------------------------------------------


def u8(x: int) -> bytes:
    if not 0 <= x <= 0xFF:
        raise ValueError(f"uint8 out of range: {x}")
    return bytes((x,))


def u32(x: int) -> bytes:
    if not 0 <= x <= 0xFFFFFFFF:
        raise ValueError(f"uint32 out of range: {x}")
    return pack("<I", x)


def f32(x: float) -> bytes:
    return pack("<f", x)


class NumpyLike(Protocol):
    shape: Any

    def reshape(self, *shape: int) -> Any: ...
    def tolist(self) -> Any: ...


Float6: TypeAlias = "Sequence[float] | NumpyLike"


def f6(xs: Float6) -> bytes:
    """Pack six floats, accepting (6,), (6,1) and (1,6) numpy shapes or nested lists."""
    if hasattr(xs, "shape") and hasattr(xs, "reshape"):
        shape = tuple(int(i) for i in xs.shape)  # type: ignore[union-attr]
        if shape not in ((6,), (6, 1), (1, 6)):
            raise ValueError(f"expected numpy shape (6,), (6,1) or (1,6), got {shape}")
        values = xs.reshape(6).tolist()  # type: ignore[union-attr]
        return pack("<6f", *(float(v) for v in values))

    values = list(xs)  # type: ignore[arg-type]

    if len(values) == 6 and all(
        isinstance(v, Sequence) and not isinstance(v, (bytes, str)) for v in values
    ):
        values = [v[0] for v in values]  # type: ignore[index]
    elif len(values) == 1 and isinstance(values[0], Sequence) and not isinstance(values[0], (bytes, str)):
        values = list(values[0])  # type: ignore[arg-type]

    if len(values) != 6:
        raise ValueError(f"expected 6 floats, got {len(values)}")

    return pack("<6f", *(float(v) for v in values))


# ---------------------------------------------------------------------------
# Packet build / verify
# ---------------------------------------------------------------------------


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

    crc = crc16(p[:CRC_IDX])
    p[CRC_IDX] = crc >> 8
    p[CRC_IDX + 1] = crc & 0xFF
    return bytes(p)


def valid_packet(p: bytes | bytearray | memoryview) -> bool:
    return len(p) == PACKET_LEN and p[START_IDX] == START_BYTE and crc16(p) == CRC_RESIDUE


def payload_of(p: bytes | bytearray | memoryview) -> bytes:
    return bytes(p[PAYLOAD_IDX:CRC_IDX])


# ---------------------------------------------------------------------------
# Param helpers
# ---------------------------------------------------------------------------

PARAM_SPECS: dict[str, tuple[ParamId, str, tuple[int, int] | None]] = {
    "jog_step": (ParamId.JOG_STEP, "f32", None),
    "theta": (ParamId.THETA, "f32", None),
    "Kp": (ParamId.KP, "f32", None),
    "Ki": (ParamId.KI, "f32", None),
    "Kd": (ParamId.KD, "f32", None),
    "Kv": (ParamId.KV, "f32", None),
    "Fc": (ParamId.FC, "f32", None),
    "vmax": (ParamId.VMAX, "f32", None),
    "amax": (ParamId.AMAX, "f32", None),
    "controller": (ParamId.CONTROLLER, "u8", (1, 3)),
    "calibration_level": (ParamId.CALIBRATION_LEVEL, "u8", (0, 6)),
    "playhead": (ParamId.PLAYHEAD, "f32", None),
    "trajectory_capacity": (ParamId.TRAJECTORY_CAPACITY, "u32", None),
}

# Firmware refuses SET on these (paramIsReadOnly in hexlink_hs.h). devFW's
# Python side listed only trajectory_capacity and happily sent SET_PLAYHEAD
# that the slave then discarded; keeping both lists derived from one place is
# what protocol_check.py enforces.
PARAM_READONLY = {"playhead", "trajectory_capacity"}

PARAM_ALIASES = {
    "jog_step": "jog_step",
    "jog_step_size": "jog_step",
    "theta": "theta",
    "kp": "Kp",
    "ki": "Ki",
    "kd": "Kd",
    "kv": "Kv",
    "fc": "Fc",
    "vmax": "vmax",
    "v_max": "vmax",
    "amax": "amax",
    "a_max": "amax",
    "controller": "controller",
    "controller_type": "controller",
    "calibration_level": "calibration_level",
    "cal_level": "calibration_level",
    "playhead": "playhead",
    "trajectory_capacity": "trajectory_capacity",
    "traj_capacity": "trajectory_capacity",
    "capacity": "trajectory_capacity",
}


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


def msg_param_name(msgid: MsgId | int) -> str | None:
    raw = int(msgid)

    if GET_PARAM_BASE <= raw < GET_PARAM_BASE + PARAM_COUNT:
        param = ParamId(raw - GET_PARAM_BASE)
    elif SET_PARAM_BASE <= raw < SET_PARAM_BASE + PARAM_COUNT:
        param = ParamId(raw - SET_PARAM_BASE)
    else:
        return None

    for name, spec in PARAM_SPECS.items():
        if spec[0] == param:
            return name

    return None


def is_log_msgid(msgid: MsgId | int) -> bool:
    return int(MsgId.LOG_DEBUG) <= int(msgid) <= int(MsgId.LOG_CRITICAL)


def log_msgid_for_level(level: str | int) -> MsgId:
    if isinstance(level, int):
        for threshold, msg in (
            (50, MsgId.LOG_CRITICAL),
            (40, MsgId.LOG_ERROR),
            (30, MsgId.LOG_WARNING),
            (20, MsgId.LOG_INFO),
        ):
            if level >= threshold:
                return msg
        return MsgId.LOG_DEBUG

    return {
        "DEBUG": MsgId.LOG_DEBUG,
        "INFO": MsgId.LOG_INFO,
        "WARNING": MsgId.LOG_WARNING,
        "WARN": MsgId.LOG_WARNING,
        "ERROR": MsgId.LOG_ERROR,
        "CRITICAL": MsgId.LOG_CRITICAL,
    }.get(str(level).strip().upper(), MsgId.LOG_INFO)


def get_param(seq: int, name: str) -> bytes:
    return packet(seq, get_param_msgid(name))


def set_param(seq: int, name: str, value: int | float) -> bytes:
    canonical = param_name(name)

    if param_readonly(canonical):
        raise ValueError(f"{canonical} is read-only")

    kind = param_kind(canonical)

    if kind == "u8":
        raw = float(value)
        if not raw.is_integer():
            raise ValueError(f"{canonical} must be an integer")
        v = int(raw)
        limits = param_range(canonical)
        if limits and not limits[0] <= v <= limits[1]:
            raise ValueError(f"{canonical} must be in range {limits[0]}..{limits[1]}")
        payload = u8(v)
    elif kind == "u32":
        payload = u32(int(value))
    else:
        payload = f32(float(value))

    return packet(seq, set_param_msgid(canonical), payload)


def decode_param_payload(name: str, payload: bytes | bytearray | memoryview) -> int | float | None:
    kind = param_kind(name)
    data = bytes(payload)

    if kind == "u8":
        return data[0] if data else 0

    if len(data) < 4:
        return None

    if kind == "u32":
        return int.from_bytes(data[:4], "little")

    return unpack("<f", data[:4])[0]


# ---------------------------------------------------------------------------
# Command builders (PC -> master)
# ---------------------------------------------------------------------------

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


def store(seq: int, row: int, theta: Float6, omega: Float6) -> bytes:
    return packet(seq, MsgId.STORE, u32(row) + f6(theta) + f6(omega))


def validate(seq: int, length: int, crc32_values: Sequence[int]) -> bytes:
    values = list(crc32_values)

    if len(values) != 3:
        raise ValueError(f"validate needs 3 pair CRC32 values, got {len(values)}")

    payload = u32(length) + b"".join(u32(v & 0xFFFFFFFF) for v in values)
    return packet(seq, MsgId.VALIDATE, payload)


# ---------------------------------------------------------------------------
# Telemetry builders.
#
# The PC never sends these - they arrive from a slave via the master. The
# builders exist so test harnesses and sim_slave.py can produce byte-exact
# traffic without a Teensy.
# ---------------------------------------------------------------------------


def cal_status(seq: int, dev: int, phase: CalPhase | int) -> bytes:
    return packet(seq, MsgId.CAL_STATUS, u8(dev) + u8(int(phase)))


def cal_gate(seq: int, hold: bool) -> bytes:
    return packet(seq, MsgId.CAL_GATE, u8(CAL_GATE_HOLD if hold else CAL_GATE_PROCEED))


def play_idx(seq: int, row: int) -> bytes:
    return packet(seq, MsgId.PLAY_IDX, u32(row))


def store_ack(seq: int, row: int) -> bytes:
    return packet(seq, MsgId.STORE_ACK, u32(row))


def axis_ack(
    seq: int,
    dev: int,
    axis: int,
    state: AxisState | int,
    result: DriverResult | int = DriverResult.OK,
    fault: int = 0,
    reason: AxisReason | int = AxisReason.NONE,
) -> bytes:
    payload = bytes((dev, axis, int(state), int(result), fault, int(reason)))
    return packet(seq, MsgId.AXIS_ACK, payload)


def status(
    seq: int,
    dev: int,
    flags: int,
    theta_l_deg: float,
    theta_r_deg: float,
    rx_packets: int = 0,
    crc_errors: int = 0,
    seq_gaps: int = 0,
    state_l: AxisState | int = AxisState.UNKNOWN,
    state_r: AxisState | int = AxisState.UNKNOWN,
    fault_l: int = 0,
    fault_r: int = 0,
    temp_l: int = 0,
    temp_r: int = 0,
    log_dropped: int = 0,
    deadline_misses: int = 0,
) -> bytes:
    payload = bytearray(STATUS_LEN)
    payload[STATUS_OFF_DEV] = dev
    payload[STATUS_OFF_FLAGS] = flags
    payload[STATUS_OFF_THETA_L:STATUS_OFF_THETA_L + 4] = f32(theta_l_deg)
    payload[STATUS_OFF_THETA_R:STATUS_OFF_THETA_R + 4] = f32(theta_r_deg)
    payload[STATUS_OFF_RX_PACKETS:STATUS_OFF_RX_PACKETS + 4] = u32(rx_packets)
    payload[STATUS_OFF_CRC_ERRORS:STATUS_OFF_CRC_ERRORS + 4] = u32(crc_errors)
    payload[STATUS_OFF_SEQ_GAPS:STATUS_OFF_SEQ_GAPS + 4] = u32(seq_gaps)
    payload[STATUS_OFF_STATE_L] = int(state_l)
    payload[STATUS_OFF_STATE_R] = int(state_r)
    payload[STATUS_OFF_FAULT_L] = fault_l
    payload[STATUS_OFF_FAULT_R] = fault_r
    payload[STATUS_OFF_TEMP_L] = temp_l
    payload[STATUS_OFF_TEMP_R] = temp_r
    payload[STATUS_OFF_LOG_DROPPED:STATUS_OFF_LOG_DROPPED + 4] = u32(log_dropped)
    payload[STATUS_OFF_DEADLINE_MISSES:STATUS_OFF_DEADLINE_MISSES + 4] = u32(deadline_misses)
    return packet(seq, MsgId.STATUS, bytes(payload))


def link_stats(seq: int, links: Sequence[tuple[int, int, int]]) -> bytes:
    """links: 4 (rx_packets, crc_errors, seq_gaps) tuples, ordered [PC, s1, s2, s3]."""
    if len(links) != LINK_STATS_NUM_LINKS:
        raise ValueError(f"link_stats needs exactly {LINK_STATS_NUM_LINKS} links, got {len(links)}")

    payload = b"".join(u32(rx) + u32(crc) + u32(gaps) for rx, crc, gaps in links)
    return packet(seq, MsgId.LINK_STATS, payload)


def feedback(
    seq: int,
    dev: int,
    idx: int,
    u_l: float, y_pos_l: float, y_vel_l: float, y_trq_l: float,
    u_r: float, y_pos_r: float, y_vel_r: float, y_trq_r: float,
    flags: int = 0,
    temp_l: int = 0,
    temp_r: int = 0,
    tick: int = 0,
) -> bytes:
    payload = bytearray(FEEDBACK_LEN)
    payload[FEEDBACK_OFF_DEV] = dev
    payload[FEEDBACK_OFF_IDX:FEEDBACK_OFF_IDX + 4] = u32(idx)
    for offset, value in (
        (FEEDBACK_OFF_U_L, u_l), (FEEDBACK_OFF_Y_POS_L, y_pos_l),
        (FEEDBACK_OFF_Y_VEL_L, y_vel_l), (FEEDBACK_OFF_Y_TRQ_L, y_trq_l),
        (FEEDBACK_OFF_U_R, u_r), (FEEDBACK_OFF_Y_POS_R, y_pos_r),
        (FEEDBACK_OFF_Y_VEL_R, y_vel_r), (FEEDBACK_OFF_Y_TRQ_R, y_trq_r),
    ):
        payload[offset:offset + 4] = f32(value)
    payload[FEEDBACK_OFF_FLAGS] = flags
    payload[FEEDBACK_OFF_TEMP_L] = temp_l
    payload[FEEDBACK_OFF_TEMP_R] = temp_r
    payload[FEEDBACK_OFF_TICK:FEEDBACK_OFF_TICK + 4] = u32(tick)
    return packet(seq, MsgId.FEEDBACK, bytes(payload))


# ---------------------------------------------------------------------------
# Decoders. Each returns None on a short payload rather than raising, since
# these run against bytes that arrived off a wire.
# ---------------------------------------------------------------------------


def decode_cal_status(payload: bytes | bytearray | memoryview) -> dict[str, Any] | None:
    data = bytes(payload)
    if len(data) < CAL_STATUS_LEN:
        return None

    try:
        phase = CalPhase(data[CAL_STATUS_OFF_PHASE])
    except ValueError:
        return None

    return {"dev": data[CAL_STATUS_OFF_DEV], "phase": phase}


def decode_store_ack(payload: bytes | bytearray | memoryview) -> int | None:
    data = bytes(payload)
    if len(data) < STORE_ACK_LEN:
        return None
    return int.from_bytes(data[:STORE_ACK_LEN], "little")


def decode_play_idx(payload: bytes | bytearray | memoryview) -> int | None:
    data = bytes(payload)
    if len(data) < PLAY_IDX_LEN:
        return None
    return int.from_bytes(data[:PLAY_IDX_LEN], "little")


def _enum_or_raw(cls: type[IntEnum], value: int) -> Any:
    try:
        return cls(value)
    except ValueError:
        return value


def decode_axis_ack(payload: bytes | bytearray | memoryview) -> dict[str, Any] | None:
    data = bytes(payload)
    if len(data) < AXIS_ACK_LEN:
        return None

    return {
        "dev": data[AXIS_ACK_OFF_DEV],
        "axis": data[AXIS_ACK_OFF_AXIS],
        "state": _enum_or_raw(AxisState, data[AXIS_ACK_OFF_STATE]),
        "result": _enum_or_raw(DriverResult, data[AXIS_ACK_OFF_RESULT]),
        "fault": data[AXIS_ACK_OFF_FAULT],
        "fault_names": fault_names(data[AXIS_ACK_OFF_FAULT]),
        "reason": _enum_or_raw(AxisReason, data[AXIS_ACK_OFF_REASON]),
    }


def decode_status(payload: bytes | bytearray | memoryview) -> dict[str, Any] | None:
    data = bytes(payload)
    if len(data) < STATUS_LEN:
        return None

    flags = data[STATUS_OFF_FLAGS]
    theta_l = unpack("<f", data[STATUS_OFF_THETA_L:STATUS_OFF_THETA_L + 4])[0]
    theta_r = unpack("<f", data[STATUS_OFF_THETA_R:STATUS_OFF_THETA_R + 4])[0]

    def u32_at(offset: int) -> int:
        return int.from_bytes(data[offset:offset + 4], "little")

    return {
        "dev": data[STATUS_OFF_DEV],
        "axis_l_enabled": bool(flags & STATUS_FLAG_AXIS_L_ENABLED),
        "axis_r_enabled": bool(flags & STATUS_FLAG_AXIS_R_ENABLED),
        "axis_l_calibrated": bool(flags & STATUS_FLAG_AXIS_L_CALIBRATED),
        "axis_r_calibrated": bool(flags & STATUS_FLAG_AXIS_R_CALIBRATED),
        "axis_l_fault": bool(flags & STATUS_FLAG_AXIS_L_FAULT),
        "axis_r_fault": bool(flags & STATUS_FLAG_AXIS_R_FAULT),
        "estop": bool(flags & STATUS_FLAG_ESTOP),
        "playback": bool(flags & STATUS_FLAG_PLAYBACK),
        "theta_l_deg": theta_l,
        "theta_r_deg": theta_r,
        "rx_packets": u32_at(STATUS_OFF_RX_PACKETS),
        "crc_errors": u32_at(STATUS_OFF_CRC_ERRORS),
        "seq_gaps": u32_at(STATUS_OFF_SEQ_GAPS),
        "state_l": _enum_or_raw(AxisState, data[STATUS_OFF_STATE_L]),
        "state_r": _enum_or_raw(AxisState, data[STATUS_OFF_STATE_R]),
        "fault_l": data[STATUS_OFF_FAULT_L],
        "fault_r": data[STATUS_OFF_FAULT_R],
        "temp_l": data[STATUS_OFF_TEMP_L],
        "temp_r": data[STATUS_OFF_TEMP_R],
        "log_dropped": u32_at(STATUS_OFF_LOG_DROPPED),
        "deadline_misses": u32_at(STATUS_OFF_DEADLINE_MISSES),
    }


def decode_link_stats(payload: bytes | bytearray | memoryview) -> dict[str, Any] | None:
    data = bytes(payload)
    if len(data) < LINK_STATS_LEN:
        return None

    names = ("pc", "slave1", "slave2", "slave3")
    links = {}

    for i, name in enumerate(names):
        base = i * LINK_STATS_BYTES_PER_LINK
        rx, crc, gaps = unpack("<III", data[base:base + LINK_STATS_BYTES_PER_LINK])
        links[name] = {"rx_packets": rx, "crc_errors": crc, "seq_gaps": gaps}

    return links


def decode_feedback(payload: bytes | bytearray | memoryview) -> dict[str, Any] | None:
    data = bytes(payload)
    if len(data) < FEEDBACK_LEN:
        return None

    def f_at(offset: int) -> float:
        return unpack("<f", data[offset:offset + 4])[0]

    flags = data[FEEDBACK_OFF_FLAGS]

    return {
        "dev": data[FEEDBACK_OFF_DEV],
        "idx": int.from_bytes(data[FEEDBACK_OFF_IDX:FEEDBACK_OFF_IDX + 4], "little"),
        "u_l": f_at(FEEDBACK_OFF_U_L),
        "y_pos_l": f_at(FEEDBACK_OFF_Y_POS_L),
        "y_vel_l": f_at(FEEDBACK_OFF_Y_VEL_L),
        "y_trq_l": f_at(FEEDBACK_OFF_Y_TRQ_L),
        "u_r": f_at(FEEDBACK_OFF_U_R),
        "y_pos_r": f_at(FEEDBACK_OFF_Y_POS_R),
        "y_vel_r": f_at(FEEDBACK_OFF_Y_VEL_R),
        "y_trq_r": f_at(FEEDBACK_OFF_Y_TRQ_R),
        "l_responded": bool(flags & FEEDBACK_FLAG_L_RESPONDED),
        "r_responded": bool(flags & FEEDBACK_FLAG_R_RESPONDED),
        "l_speed_mode": bool(flags & FEEDBACK_FLAG_L_SPEED_MODE),
        "r_speed_mode": bool(flags & FEEDBACK_FLAG_R_SPEED_MODE),
        "playback": bool(flags & FEEDBACK_FLAG_PLAYBACK),
        "temp_l": data[FEEDBACK_OFF_TEMP_L],
        "temp_r": data[FEEDBACK_OFF_TEMP_R],
        "tick": int.from_bytes(data[FEEDBACK_OFF_TICK:FEEDBACK_OFF_TICK + 4], "little"),
    }


DECODERS = {
    MsgId.CAL_STATUS: ("cal_status", decode_cal_status),
    MsgId.STATUS: ("status", decode_status),
    MsgId.LINK_STATS: ("link_stats", decode_link_stats),
    MsgId.FEEDBACK: ("feedback", decode_feedback),
    MsgId.AXIS_ACK: ("axis_ack", decode_axis_ack),
    MsgId.STORE_ACK: ("store_ack", decode_store_ack),
    MsgId.PLAY_IDX: ("play_idx", decode_play_idx),
}
