"""HexlinkHS protocol tests.

Covers the framing layer, every builder/decoder pair, the parameter tables,
and the header-vs-Python drift check. Everything here runs without hardware.
"""

from __future__ import annotations

from math import isclose
from struct import unpack

import pytest

import hexlink_hs as hx
from tools import protocol_check


# ---------------------------------------------------------------------------
# CRC16/XMODEM
# ---------------------------------------------------------------------------


def crc16_bitwise(data: bytes) -> int:
    """Independent reference: the shift-register form, no lookup table."""
    crc = 0x0000
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def test_crc16_known_answer():
    # The published CRC-16/XMODEM check value. If this passes, the firmware's
    # table (built by the same algorithm) is the same function.
    assert hx.crc16(b"123456789") == 0x31C3


@pytest.mark.parametrize(
    "data",
    [b"", b"\x00", b"\xff" * 64, bytes(range(256)), b"hexlink", bytes([0xA5, 0x01, 0x02])],
)
def test_crc16_matches_bitwise_reference(data):
    assert hx.crc16(data) == crc16_bitwise(data)


def test_crc16_matches_fastcrc_if_available():
    fastcrc = pytest.importorskip("fastcrc")
    for data in (b"123456789", b"", bytes(range(64))):
        assert hx.crc16(data) == fastcrc.crc16.xmodem(data)


def test_crc16_table_is_self_consistent():
    for i in range(256):
        assert hx.CRC16_TABLE[i] == crc16_bitwise(bytes([i]))


# ---------------------------------------------------------------------------
# Framing
# ---------------------------------------------------------------------------


def test_frame_geometry():
    assert hx.PACKET_LEN == 64
    assert hx.PAYLOAD_LEN == 59
    assert hx.CRC_IDX + 2 == hx.PACKET_LEN


def check_packet(p: bytes, seq: int, msgid: hx.MsgId, payload: bytes = b"") -> None:
    assert isinstance(p, bytes)
    assert len(p) == hx.PACKET_LEN
    assert p[hx.START_IDX] == hx.START_BYTE
    assert p[hx.SEQ_IDX] == seq
    assert p[hx.MSGID_IDX] == msgid
    assert p[hx.PAYLOAD_IDX:hx.PAYLOAD_IDX + len(payload)] == payload
    # Unused payload bytes must be zero padding, not stale memory.
    assert p[hx.PAYLOAD_IDX + len(payload):hx.CRC_IDX] == bytes(hx.PAYLOAD_LEN - len(payload))
    assert hx.valid_packet(p)
    assert hx.crc16(p) == hx.CRC_RESIDUE


def test_packet_residue_is_zero():
    # A CRC16 with no final xor leaves zero residue over message+checkbytes,
    # which is what lets the firmware verify with a single crc16() call.
    assert hx.crc16(hx.enable(7)) == 0x0000


def test_single_bit_corruption_is_detected():
    original = hx.set_param(9, "theta", 12.5)
    assert hx.valid_packet(original)

    for index in (hx.SEQ_IDX, hx.MSGID_IDX, hx.PAYLOAD_IDX, hx.CRC_IDX, hx.CRC_IDX + 1):
        corrupted = bytearray(original)
        corrupted[index] ^= 0x01
        assert not hx.valid_packet(bytes(corrupted)), f"corruption at byte {index} went undetected"


@pytest.mark.parametrize(
    "builder,msgid",
    [
        (hx.enable, hx.MsgId.ENABLE),
        (hx.disable, hx.MsgId.DISABLE),
        (hx.calibrate, hx.MsgId.CALIBRATE),
        (hx.park, hx.MsgId.PARK),
        (hx.stage, hx.MsgId.STAGE),
        (hx.play, hx.MsgId.PLAY),
        (hx.pause, hx.MsgId.PAUSE),
        (hx.stop, hx.MsgId.STOP),
        (hx.estop, hx.MsgId.ESTOP),
        (hx.reset, hx.MsgId.RESET),
        (hx.jog_up, hx.MsgId.JOG_UP),
        (hx.jog_down, hx.MsgId.JOG_DOWN),
        (hx.reboot, hx.MsgId.REBOOT),
        (hx.status_req, hx.MsgId.STATUS_REQ),
    ],
)
def test_simple_commands(builder, msgid):
    check_packet(builder(42), 42, msgid)


@pytest.mark.parametrize("bad_seq", [-1, 256])
def test_packet_rejects_out_of_range_seq(bad_seq):
    with pytest.raises(ValueError):
        hx.packet(bad_seq, hx.MsgId.ENABLE)


def test_packet_rejects_oversized_payload():
    with pytest.raises(ValueError):
        hx.packet(0, hx.MsgId.ENABLE, bytes(hx.PAYLOAD_LEN + 1))


def test_packet_accepts_exactly_full_payload():
    check_packet(hx.packet(0, hx.MsgId.STORE, bytes(hx.PAYLOAD_LEN)), 0, hx.MsgId.STORE, bytes(hx.PAYLOAD_LEN))


# ---------------------------------------------------------------------------
# Parameters
# ---------------------------------------------------------------------------


def test_every_param_has_a_spec():
    spec_ids = {int(spec[0]) for spec in hx.PARAM_SPECS.values()}
    enum_ids = {int(p) for p in hx.ParamId if p is not hx.ParamId.COUNT}
    assert spec_ids == enum_ids


def test_get_and_set_msgids_do_not_collide():
    ids = [int(m) for m in hx.MsgId]
    assert len(ids) == len(set(ids)), "duplicate MsgId values"


def test_param_msgid_round_trip():
    for name in hx.PARAM_SPECS:
        assert hx.msg_param_name(hx.get_param_msgid(name)) == name
        assert hx.msg_param_name(hx.set_param_msgid(name)) == name


def test_msg_param_name_ignores_non_param_messages():
    for msgid in (hx.MsgId.ENABLE, hx.MsgId.STORE, hx.MsgId.FEEDBACK, hx.MsgId.LOG_INFO):
        assert hx.msg_param_name(msgid) is None


@pytest.mark.parametrize("name", ["playhead", "trajectory_capacity"])
def test_read_only_params_refuse_set(name):
    # devFW allowed SET_PLAYHEAD from Python while the firmware discarded it.
    with pytest.raises(ValueError, match="read-only"):
        hx.set_param(0, name, 1)


def test_f32_params_round_trip():
    for name in ("jog_step", "theta", "Kp", "Ki", "Kd", "Kv", "Fc", "vmax", "amax"):
        p = hx.set_param(3, name, 2.5)
        check_packet(p, 3, hx.set_param_msgid(name), hx.f32(2.5))
        assert hx.decode_param_payload(name, hx.payload_of(p)) == 2.5


def test_u8_params_enforce_range():
    check_packet(hx.set_param(0, "controller", 2), 0, hx.MsgId.SET_CONTROLLER, hx.u8(2))
    check_packet(hx.set_param(0, "calibration_level", 6), 0, hx.MsgId.SET_CALIBRATION_LEVEL, hx.u8(6))

    for name, bad in (("controller", 0), ("controller", 4), ("calibration_level", 7)):
        with pytest.raises(ValueError):
            hx.set_param(0, name, bad)


def test_u8_params_reject_fractional_values():
    with pytest.raises(ValueError):
        hx.set_param(0, "controller", 1.5)


def test_param_aliases_resolve():
    assert hx.param_name("KP") == "Kp"
    assert hx.param_name("cal_level") == "calibration_level"
    assert hx.param_name("jog_step_size") == "jog_step"
    assert hx.param_name("v_max") == "vmax"

    with pytest.raises(ValueError):
        hx.param_name("nonsense")


# ---------------------------------------------------------------------------
# Upload
# ---------------------------------------------------------------------------


def test_store_round_trip():
    theta = [1, 2, 3, 4, 5, 6]
    omega = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]

    p = hx.store(40, 123, theta, omega)
    check_packet(p, 40, hx.MsgId.STORE, hx.u32(123) + hx.f6(theta) + hx.f6(omega))

    payload = hx.payload_of(p)
    assert unpack("<I", payload[:4])[0] == 123

    values = unpack("<12f", payload[hx.STORE_OFF_THETA:hx.STORE_OFF_THETA + 48])
    for actual, expected in zip(values[:6], theta):
        assert isclose(actual, expected, rel_tol=1e-6)
    for actual, expected in zip(values[6:], omega):
        assert isclose(actual, expected, rel_tol=1e-6)


def test_store_payload_fits_the_frame():
    assert hx.STORE_LEN <= hx.PAYLOAD_LEN
    assert hx.STORE_OFF_OMEGA + 24 == hx.STORE_LEN


def test_f6_accepts_alternate_shapes():
    flat = [1, 2, 3, 4, 5, 6]
    assert hx.f6([[1], [2], [3], [4], [5], [6]]) == hx.f6(flat)
    assert hx.f6([[1, 2, 3, 4, 5, 6]]) == hx.f6(flat)


def test_f6_accepts_numpy_shapes():
    np = pytest.importorskip("numpy")
    flat = [1, 2, 3, 4, 5, 6]
    for array in (
        np.array(flat, dtype=np.float32),
        np.array([[v] for v in flat], dtype=np.float32),
        np.array([flat], dtype=np.float32),
    ):
        assert hx.f6(array) == hx.f6(flat)


def test_f6_rejects_wrong_length():
    with pytest.raises(ValueError):
        hx.f6([1, 2, 3])


def test_validate_round_trip():
    crcs = [0x12345678, 0x23456789, 0x3456789A]
    p = hx.validate(50, 1000, crcs)
    check_packet(p, 50, hx.MsgId.VALIDATE, hx.u32(1000) + b"".join(hx.u32(c) for c in crcs))

    length, *decoded = unpack("<IIII", hx.payload_of(p)[:hx.VALIDATE_LEN])
    assert length == 1000
    assert decoded == crcs


def test_validate_requires_three_crcs():
    with pytest.raises(ValueError):
        hx.validate(0, 10, [1, 2])


def test_store_ack_round_trip():
    p = hx.store_ack(67, 8595)
    check_packet(p, 67, hx.MsgId.STORE_ACK, hx.u32(8595))
    assert hx.decode_store_ack(hx.payload_of(p)) == 8595


def test_ack_cadence_fits_inside_the_window():
    # The master acks every STORE_ACK_EVERY rows; if that exceeded the PC's
    # in-flight window the upload would deadlock instead of streaming.
    assert hx.STORE_ACK_EVERY < hx.STORE_WINDOW


# ---------------------------------------------------------------------------
# Orchestration and telemetry
# ---------------------------------------------------------------------------


def test_cal_status_round_trip():
    p = hx.cal_status(60, 2, hx.CalPhase.SEEK_EXIT_FAR)
    check_packet(p, 60, hx.MsgId.CAL_STATUS, hx.u8(2) + hx.u8(int(hx.CalPhase.SEEK_EXIT_FAR)))
    assert hx.decode_cal_status(hx.payload_of(p)) == {"dev": 2, "phase": hx.CalPhase.SEEK_EXIT_FAR}


def test_cal_status_rejects_unknown_phase():
    assert hx.decode_cal_status(bytes([1, 99])) is None


def test_cal_phase_ordering_supports_the_barrier():
    # Both barriers pick the numerically lowest phase as the slowest
    # participant, so the sweep order must be monotonic.
    order = [
        hx.CalPhase.IDLE,
        hx.CalPhase.SEEK_ENTER,
        hx.CalPhase.SEEK_EXIT_FAR,
        hx.CalPhase.SEEK_ENTER_BACK,
        hx.CalPhase.SEEK_EXIT_NEAR,
        hx.CalPhase.DONE,
    ]
    assert [int(p) for p in order] == sorted(int(p) for p in order)
    assert int(hx.CalPhase.FAILED) > int(hx.CalPhase.DONE)


def test_cal_gate_round_trip():
    check_packet(hx.cal_gate(61, True), 61, hx.MsgId.CAL_GATE, hx.u8(hx.CAL_GATE_HOLD))
    check_packet(hx.cal_gate(62, False), 62, hx.MsgId.CAL_GATE, hx.u8(hx.CAL_GATE_PROCEED))


def test_play_idx_round_trip():
    p = hx.play_idx(63, 4242)
    check_packet(p, 63, hx.MsgId.PLAY_IDX, hx.u32(4242))
    assert hx.decode_play_idx(hx.payload_of(p)) == 4242


def test_axis_ack_round_trip():
    p = hx.axis_ack(
        70, dev=2, axis=1,
        state=hx.AxisState.REFUSED,
        result=hx.DriverResult.FAILURE,
        fault=hx.FAULT_OVER_TEMPERATURE,
        reason=hx.AxisReason.STALE_ANGLE,
    )
    decoded = hx.decode_axis_ack(hx.payload_of(p))

    assert decoded == {
        "dev": 2,
        "axis": 1,
        "state": hx.AxisState.REFUSED,
        "result": hx.DriverResult.FAILURE,
        "fault": hx.FAULT_OVER_TEMPERATURE,
        "fault_names": ["over_temperature"],
        "reason": hx.AxisReason.STALE_ANGLE,
    }


def test_status_round_trip():
    flags = (
        hx.STATUS_FLAG_AXIS_L_ENABLED
        | hx.STATUS_FLAG_AXIS_R_CALIBRATED
        | hx.STATUS_FLAG_ESTOP
        | hx.STATUS_FLAG_PLAYBACK
    )
    p = hx.status(
        64, dev=3, flags=flags, theta_l_deg=12.5, theta_r_deg=-7.25,
        rx_packets=1000, crc_errors=2, seq_gaps=1,
        state_l=hx.AxisState.ENABLED, state_r=hx.AxisState.FAULTED,
        fault_l=0, fault_r=hx.FAULT_OVER_CURRENT,
        temp_l=41, temp_r=44, log_dropped=7, deadline_misses=0,
    )
    decoded = hx.decode_status(hx.payload_of(p))

    assert decoded is not None
    assert decoded["dev"] == 3
    assert decoded["axis_l_enabled"] and not decoded["axis_r_enabled"]
    assert decoded["axis_r_calibrated"] and not decoded["axis_l_calibrated"]
    assert decoded["estop"] and decoded["playback"]
    assert isclose(decoded["theta_l_deg"], 12.5, rel_tol=1e-6)
    assert isclose(decoded["theta_r_deg"], -7.25, rel_tol=1e-6)
    assert (decoded["rx_packets"], decoded["crc_errors"], decoded["seq_gaps"]) == (1000, 2, 1)
    assert decoded["state_l"] is hx.AxisState.ENABLED
    assert decoded["state_r"] is hx.AxisState.FAULTED
    assert decoded["fault_r"] == hx.FAULT_OVER_CURRENT
    assert (decoded["temp_l"], decoded["temp_r"]) == (41, 44)
    assert decoded["log_dropped"] == 7


def test_link_stats_round_trip():
    links = [(100, 0, 0), (200, 1, 0), (300, 0, 2), (400, 3, 1)]
    p = hx.link_stats(65, links)
    decoded = hx.decode_link_stats(hx.payload_of(p))

    assert decoded is not None
    assert decoded["pc"] == {"rx_packets": 100, "crc_errors": 0, "seq_gaps": 0}
    assert decoded["slave3"] == {"rx_packets": 400, "crc_errors": 3, "seq_gaps": 1}


def test_link_stats_requires_four_links():
    with pytest.raises(ValueError):
        hx.link_stats(0, [(1, 2, 3)])


def test_feedback_round_trip():
    flags = hx.FEEDBACK_FLAG_L_RESPONDED | hx.FEEDBACK_FLAG_PLAYBACK
    p = hx.feedback(
        66, dev=2, idx=777,
        u_l=1.5, y_pos_l=1.25, y_vel_l=-0.5, y_trq_l=0.75,
        u_r=-2.0, y_pos_r=-1.75, y_vel_r=0.25, y_trq_r=-0.125,
        flags=flags, temp_l=38, temp_r=39, tick=123456,
    )
    check_packet(p, 66, hx.MsgId.FEEDBACK, hx.payload_of(p)[:hx.FEEDBACK_LEN])
    decoded = hx.decode_feedback(hx.payload_of(p))

    assert decoded is not None
    assert decoded["dev"] == 2
    assert decoded["idx"] == 777
    assert decoded["tick"] == 123456
    assert decoded["l_responded"] and not decoded["r_responded"]
    assert decoded["playback"] and not decoded["l_speed_mode"]
    assert (decoded["temp_l"], decoded["temp_r"]) == (38, 39)

    for key, expected in (
        ("u_l", 1.5), ("y_pos_l", 1.25), ("y_vel_l", -0.5), ("y_trq_l", 0.75),
        ("u_r", -2.0), ("y_pos_r", -1.75), ("y_vel_r", 0.25), ("y_trq_r", -0.125),
    ):
        assert isclose(decoded[key], expected, rel_tol=1e-6), key


def test_feedback_tick_disambiguates_seq_wrap():
    # The whole reason `tick` is in the payload: at 1 kHz the uint8 seq wraps
    # every 256 ms, so seq alone cannot say how many samples were lost.
    early = hx.decode_feedback(hx.payload_of(hx.feedback(10, 1, 0, *([0.0] * 8), tick=1000)))
    late = hx.decode_feedback(hx.payload_of(hx.feedback(10, 1, 0, *([0.0] * 8), tick=1300)))
    assert early is not None and late is not None
    assert early["dev"] == late["dev"]
    assert late["tick"] - early["tick"] == 300


@pytest.mark.parametrize(
    "decoder",
    [
        hx.decode_cal_status,
        hx.decode_status,
        hx.decode_link_stats,
        hx.decode_feedback,
        hx.decode_store_ack,
        hx.decode_axis_ack,
        hx.decode_play_idx,
    ],
)
def test_decoders_return_none_on_short_payloads(decoder):
    assert decoder(b"") is None
    assert decoder(b"\x00") is None


def test_all_payload_layouts_fit_the_frame():
    for name in (
        "CAL_STATUS_LEN", "CAL_GATE_LEN", "PLAY_IDX_LEN", "STORE_LEN", "VALIDATE_LEN",
        "STORE_ACK_LEN", "AXIS_ACK_LEN", "STATUS_LEN", "LINK_STATS_LEN", "FEEDBACK_LEN",
    ):
        assert getattr(hx, name) <= hx.PAYLOAD_LEN, name


# ---------------------------------------------------------------------------
# Logging and faults
# ---------------------------------------------------------------------------


def test_log_msgid_helpers_agree():
    for level, (name, levelno) in hx.LOG_MSG_LEVELS.items():
        assert hx.is_log_msgid(level)
        assert hx.log_msgid_for_level(name) == level
        assert hx.log_msgid_for_level(levelno) == level


def test_non_log_msgids_are_not_logs():
    for msgid in (hx.MsgId.ENABLE, hx.MsgId.FEEDBACK, hx.MsgId.STATUS, hx.MsgId.SET_KP):
        assert not hx.is_log_msgid(msgid)


def test_fault_names_decode_bitmasks():
    assert hx.fault_names(0) == []
    assert hx.fault_names(hx.FAULT_OVER_VOLTAGE) == ["over_voltage"]
    combined = hx.fault_names(hx.FAULT_OVER_VOLTAGE | hx.FAULT_OVER_CURRENT)
    assert set(combined) == {"over_voltage", "over_current"}


def test_latching_faults_are_the_non_transient_ones():
    # These indicate a physical condition that will recur; auto-acking them in
    # a loop is how an unattended rig cooks a motor.
    for bit in (
        hx.FAULT_OVER_VOLTAGE,
        hx.FAULT_UNDER_VOLTAGE,
        hx.FAULT_OVER_TEMPERATURE,
        hx.FAULT_SOFTWARE_EXCEPTION,
    ):
        assert hx.FAULT_LATCHING_MASK & bit

    for bit in (hx.FAULT_FOC_FREQ_HIGH, hx.FAULT_START_FAILURE, hx.FAULT_OVER_CURRENT):
        assert not (hx.FAULT_LATCHING_MASK & bit)


def test_driver_result_codes_match_the_spec():
    # SteadyWin rev2.2 Table 5.
    assert int(hx.DriverResult.OK) == 0x00
    assert int(hx.DriverResult.WRITE_ONLY_REGISTER) == 0x0B


# ---------------------------------------------------------------------------
# Header / Python agreement
# ---------------------------------------------------------------------------


def test_header_and_python_agree():
    problems = protocol_check.check()
    assert not problems, "hexlink_hs.h and hexlink_hs.py disagree:\n  " + "\n  ".join(problems)


def test_protocol_check_actually_parses_something():
    symbols, enums = protocol_check.parse_header(protocol_check.HEADER)
    assert symbols["PACKET_LEN"] == 64
    assert symbols["PAYLOAD_LEN"] == 59
    assert enums["MsgId"]["FEEDBACK"] == 0x67
    assert enums["ParamId"]["VMAX"] == 0x07
    # Evaluated through GET_PARAM_BASE + (uint8_t)ParamId::KP, not a literal.
    assert enums["MsgId"]["GET_KP"] == 0x22
