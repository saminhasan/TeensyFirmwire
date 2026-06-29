from __future__ import annotations

from enum import IntEnum
from struct import pack
from typing import Any, Protocol, Sequence, TypeAlias

from fastcrc.crc16 import xmodem as _crc16_xmodem

PACKET_LEN = 64

START_BYTE = 0xA5
END_BYTE = 0x5A

START_IDX = 0
SEQ_IDX = 1
MSGID_IDX = 2
PAYLOAD_IDX = 3
END_IDX = 61
CRC_IDX = 62

PAYLOAD_LEN = END_IDX - PAYLOAD_IDX  # 58 bytes
CRC_RESIDUE = 0x0000


class NumpyLike(Protocol):
    shape: Any

    def reshape(self, *shape: int) -> Any: ...
    def tolist(self) -> Any: ...


Float6: TypeAlias = Sequence[float] | NumpyLike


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

    GET_STATUS_MASTER = 0x0D
    GET_STATUS_SLAVES = 0x0E

    SET_JOG_STEP_SIZE = 0x20
    STORE = 0x21
    VALIDATE = 0x22

    MOVE = 0x23
    MOVE6 = 0x24
    MOVEFF = 0x25

    AXIS_GAINS = 0x26
    SET_TRAJ_CURSOR = 0x27
    LOG = 0x80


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
    p[END_IDX] = END_BYTE

    c = crc16(p[:CRC_IDX])
    p[CRC_IDX] = c >> 8
    p[CRC_IDX + 1] = c & 0xFF
    return bytes(p)


def valid_packet(p: bytes | bytearray | memoryview) -> bool:
    return (
        len(p) >= 6
        and p[START_IDX] == START_BYTE
        and p[-3] == END_BYTE
        and crc16(p) == CRC_RESIDUE
    )


def u32(x: int) -> bytes:
    if not 0 <= x <= 0xFFFFFFFF:
        raise ValueError("uint32 out of range")
    return pack("<I", x)


def f32(x: float) -> bytes:
    return pack("<f", x)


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
def get_status_master(seq: int) -> bytes: return packet(seq, MsgId.GET_STATUS_MASTER)
def get_status_slaves(seq: int) -> bytes: return packet(seq, MsgId.GET_STATUS_SLAVES)


# typed payload packets

def set_jog_step_size(seq: int, step: float) -> bytes:
    return packet(seq, MsgId.SET_JOG_STEP_SIZE, f32(step))

def store(seq: int, row: int, theta: Float6, omega: Float6) -> bytes:
    return packet(seq, MsgId.STORE, u32(row) + f6(theta) + f6(omega))

def validate(seq: int, length: int, crc32_value: int) -> bytes:
    return packet(seq, MsgId.VALIDATE, u32(length) + u32(crc32_value))

def move(seq: int, theta: float) -> bytes:
    return packet(seq, MsgId.MOVE, f32(theta))

def move6(seq: int, theta: Float6) -> bytes:
    return packet(seq, MsgId.MOVE6, f6(theta))

def moveff(seq: int, theta: Float6, omega: Float6) -> bytes:
    return packet(seq, MsgId.MOVEFF, f6(theta) + f6(omega))

def axis_gains(seq: int, axis_id: int, kv: float, kp: float, kd: float, fc: float) -> bytes:
    return packet(seq, MsgId.AXIS_GAINS, u32(axis_id) + pack("<4f", kv, kp, kd, fc))

def traj_index(seq: int, index: float) -> bytes:
    return packet(seq, MsgId.SET_TRAJ_CURSOR, f32(index))



if __name__ == "__main__":
    from math import isclose
    from struct import unpack

    def check(p: bytes, seq: int, msgid: MsgId, payload: bytes = b"") -> None:
        assert isinstance(p, bytes)
        assert len(p) == PACKET_LEN

        assert p[START_IDX] == START_BYTE
        assert p[SEQ_IDX] == seq
        assert p[MSGID_IDX] == msgid
        assert p[END_IDX] == END_BYTE

        assert p[PAYLOAD_IDX:PAYLOAD_IDX + len(payload)] == payload
        assert p[PAYLOAD_IDX + len(payload):END_IDX] == bytes(END_IDX - PAYLOAD_IDX - len(payload))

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
        (get_status_master, MsgId.GET_STATUS_MASTER),
        (get_status_slaves, MsgId.GET_STATUS_SLAVES),
    ]

    for seq, (fn, msgid) in enumerate(simple):
        check(fn(seq), seq, msgid)

    # ----- scalar payloads -----

    p = set_jog_step_size(20, 0.125)
    check(p, 20, MsgId.SET_JOG_STEP_SIZE, f32(0.125))
    assert isclose(unpack("<f", p[PAYLOAD_IDX:PAYLOAD_IDX + 4])[0], 0.125)

    p = move(21, 12.5)
    check(p, 21, MsgId.MOVE, f32(12.5))
    assert isclose(unpack("<f", p[PAYLOAD_IDX:PAYLOAD_IDX + 4])[0], 12.5)

    p = traj_index(22, 42.25)
    check(p, 22, MsgId.SET_TRAJ_CURSOR, f32(42.25))
    assert isclose(unpack("<f", p[PAYLOAD_IDX:PAYLOAD_IDX + 4])[0], 42.25)

    # ----- 6-float payloads -----

    theta = [1, 2, 3, 4, 5, 6]
    omega = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]

    p = move6(30, theta)
    check(p, 30, MsgId.MOVE6, f6(theta))
    assert unpack("<6f", p[PAYLOAD_IDX:PAYLOAD_IDX + 24]) == unpack("<6f", f6(theta))

    p = moveff(31, theta, omega)
    check(p, 31, MsgId.MOVEFF, f6(theta) + f6(omega))

    vals = unpack("<12f", p[PAYLOAD_IDX:PAYLOAD_IDX + 48])
    for a, b in zip(vals[:6], theta):
        assert isclose(a, b, rel_tol=1e-6)
    for a, b in zip(vals[6:], omega):
        assert isclose(a, b, rel_tol=1e-6)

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

    p = validate(50, 1000, 0x12345678)
    check(p, 50, MsgId.VALIDATE, u32(1000) + u32(0x12345678))

    length, crc32_value = unpack("<II", p[PAYLOAD_IDX:PAYLOAD_IDX + 8])
    assert length == 1000
    assert crc32_value == 0x12345678

    # ----- axis gains -----

    p = axis_gains(60, axis_id=3, kv=1.1, kp=2.2, kd=3.3, fc=4.4)
    payload = u32(3) + pack("<4f", 1.1, 2.2, 3.3, 4.4)
    check(p, 60, MsgId.AXIS_GAINS, payload)

    axis_id = unpack("<I", p[PAYLOAD_IDX:PAYLOAD_IDX + 4])[0]
    gains = unpack("<4f", p[PAYLOAD_IDX + 4:PAYLOAD_IDX + 20])

    assert axis_id == 3
    for a, b in zip(gains, [1.1, 2.2, 3.3, 4.4]):
        assert isclose(a, b, rel_tol=1e-6)


    # ----- accepted Python shapes -----

    check(move6(80, [[1], [2], [3], [4], [5], [6]]), 80, MsgId.MOVE6, f6(theta)) # type:ignore[arg-type]
    check(move6(81, [[1, 2, 3, 4, 5, 6]]), 81, MsgId.MOVE6, f6(theta))# type:ignore[arg-type]

    # ----- accepted NumPy shapes, if NumPy is installed -----

    try:
        import numpy as np

        a = np.array([1, 2, 3, 4, 5, 6], dtype=np.float32)
        b = np.array([[1], [2], [3], [4], [5], [6]], dtype=np.float32)
        c = np.array([[1, 2, 3, 4, 5, 6]], dtype=np.float32)

        check(move6(90, a), 90, MsgId.MOVE6, f6(theta))
        check(move6(91, b), 91, MsgId.MOVE6, f6(theta))
        check(move6(92, c), 92, MsgId.MOVE6, f6(theta))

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
        packet(0, MsgId.LOG, bytes(PAYLOAD_LEN + 1))
        raise AssertionError("oversized payload should fail")
    except ValueError:
        pass

    try:
        move6(0, [1, 2, 3])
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

    # ----- corruption test -----

    p = bytearray(enable(99))
    p[PAYLOAD_IDX] ^= 0x01
    assert not valid_packet(bytes(p))

    print("all packet tests passed")