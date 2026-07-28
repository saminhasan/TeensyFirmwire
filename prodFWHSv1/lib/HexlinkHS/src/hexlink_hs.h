// HexlinkHS v1 - shared wire protocol for the prodFWHSv1 Stewart platform.
//
// One 64-byte fixed frame on every link:
//
//   [0]      START  0xA5
//   [1]      SEQ    per-link monotonic uint8, wraps
//   [2]      MSGID
//   [3..61]  PAYLOAD (59 bytes, zero padded)
//   [62..63] CRC16/XMODEM of bytes [0..61], big endian
//
// Topology and sequence domains:
//
//   PC <--USB CDC--> MuC <--USB host x3--> SuC1/2/3 <--CAN x2--> 6 motor axes
//
// Every link is one continuous stream with its own sequence counter, so a
// gap in SEQ means a genuinely lost packet. The master therefore holds FOUR
// counters (pc, s1, s2, s3) and REBUILDS every packet it forwards rather
// than passing the originator's bytes through - see TxLink::forward().
// devFW drove all four destinations from a single counter, which made its
// seqGaps telemetry meaningless; that is the bug this design exists to
// prevent.
//
// This header is mirrored by pc/hexlink_hs.py. The two are kept in lockstep
// by pc/tools/protocol_check.py, which parses both and asserts equality -
// run it in CI, never edit one side alone.

#ifndef HEXLINK_HS_H
#define HEXLINK_HS_H

#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#ifdef ARDUINO
#include <Arduino.h>
#endif

// ---------------------------------------------------------------------------
// Frame
// ---------------------------------------------------------------------------

constexpr size_t PACKET_LEN = 64;
constexpr uint8_t START_BYTE = 0xA5;

constexpr size_t START_IDX = 0;
constexpr size_t SEQ_IDX = 1;
constexpr size_t MSGID_IDX = 2;
constexpr size_t PAYLOAD_IDX = 3;
constexpr size_t CRC_IDX = 62;
constexpr size_t PAYLOAD_LEN = CRC_IDX - PAYLOAD_IDX;  // 59

// ---------------------------------------------------------------------------
// Parameters
//
// GET is 0x20+id, SET is 0x40+id. Both bases leave room for 32 params before
// colliding with anything else, so adding a param never renumbers a message.
// ---------------------------------------------------------------------------

constexpr uint8_t GET_PARAM_BASE = 0x20;
constexpr uint8_t SET_PARAM_BASE = 0x40;

enum class ParamId : uint8_t
{
    JOG_STEP = 0x00,             // f32 deg, manual jog increment
    THETA = 0x01,                // f32 deg, commanded body-frame angle (via slew)
    KP = 0x02,                   // f32, position gain
    KI = 0x03,                   // f32, integral gain
    KD = 0x04,                   // f32, damping gain
    KV = 0x05,                   // f32, velocity feedforward gain (modes 2/3)
    FC = 0x06,                   // f32 Hz, velocity estimator cutoff (modes 2/3)
    VMAX = 0x07,                 // f32 deg/s,   slew speed limit
    AMAX = 0x08,                 // f32 deg/s^2, slew acceleration limit
    CONTROLLER = 0x09,           // u8 1..3, locked at enable
    CALIBRATION_LEVEL = 0x0A,    // u8 0..6
    PLAYHEAD = 0x0B,             // f32, read-only
    TRAJECTORY_CAPACITY = 0x0C,  // u32, read-only
    COUNT = 0x0D,
};

constexpr uint8_t PARAM_COUNT = (uint8_t)ParamId::COUNT;

// ---------------------------------------------------------------------------
// Messages
// ---------------------------------------------------------------------------

enum class MsgId : uint8_t
{
    // PC -> master -> slaves.
    ENABLE = 0x01,
    DISABLE = 0x02,
    CALIBRATE = 0x03,
    PARK = 0x04,
    STAGE = 0x05,
    PLAY = 0x06,
    PAUSE = 0x07,
    STOP = 0x08,
    ESTOP = 0x09,
    RESET = 0x0A,  // clears latched scheduler/axis faults; NOT a reboot
    JOG_UP = 0x0B,
    JOG_DOWN = 0x0C,
    REBOOT = 0x0D,      // full MCU restart, whole rig
    STATUS_REQ = 0x0E,  // slaves answer STATUS, master answers LINK_STATS

    GET_JOG_STEP = GET_PARAM_BASE + (uint8_t)ParamId::JOG_STEP,
    GET_THETA = GET_PARAM_BASE + (uint8_t)ParamId::THETA,
    GET_KP = GET_PARAM_BASE + (uint8_t)ParamId::KP,
    GET_KI = GET_PARAM_BASE + (uint8_t)ParamId::KI,
    GET_KD = GET_PARAM_BASE + (uint8_t)ParamId::KD,
    GET_KV = GET_PARAM_BASE + (uint8_t)ParamId::KV,
    GET_FC = GET_PARAM_BASE + (uint8_t)ParamId::FC,
    GET_VMAX = GET_PARAM_BASE + (uint8_t)ParamId::VMAX,
    GET_AMAX = GET_PARAM_BASE + (uint8_t)ParamId::AMAX,
    GET_CONTROLLER = GET_PARAM_BASE + (uint8_t)ParamId::CONTROLLER,
    GET_CALIBRATION_LEVEL = GET_PARAM_BASE + (uint8_t)ParamId::CALIBRATION_LEVEL,
    GET_PLAYHEAD = GET_PARAM_BASE + (uint8_t)ParamId::PLAYHEAD,
    GET_TRAJECTORY_CAPACITY = GET_PARAM_BASE + (uint8_t)ParamId::TRAJECTORY_CAPACITY,

    SET_JOG_STEP = SET_PARAM_BASE + (uint8_t)ParamId::JOG_STEP,
    SET_THETA = SET_PARAM_BASE + (uint8_t)ParamId::THETA,
    SET_KP = SET_PARAM_BASE + (uint8_t)ParamId::KP,
    SET_KI = SET_PARAM_BASE + (uint8_t)ParamId::KI,
    SET_KD = SET_PARAM_BASE + (uint8_t)ParamId::KD,
    SET_KV = SET_PARAM_BASE + (uint8_t)ParamId::KV,
    SET_FC = SET_PARAM_BASE + (uint8_t)ParamId::FC,
    SET_VMAX = SET_PARAM_BASE + (uint8_t)ParamId::VMAX,
    SET_AMAX = SET_PARAM_BASE + (uint8_t)ParamId::AMAX,
    SET_CONTROLLER = SET_PARAM_BASE + (uint8_t)ParamId::CONTROLLER,
    SET_CALIBRATION_LEVEL = SET_PARAM_BASE + (uint8_t)ParamId::CALIBRATION_LEVEL,
    SET_PLAYHEAD = SET_PARAM_BASE + (uint8_t)ParamId::PLAYHEAD,
    SET_TRAJECTORY_CAPACITY = SET_PARAM_BASE + (uint8_t)ParamId::TRAJECTORY_CAPACITY,

    // Trajectory upload. PC -> master -> slaves; STORE_ACK comes back.
    STORE = 0x60,
    VALIDATE = 0x61,

    // Orchestration. Slaves stamp their own DEV_ID into payload byte 0 of
    // every uplink message, so the master never has to invent a source byte.
    CAL_STATUS = 0x62,  // slave -> master -> PC
    CAL_GATE = 0x63,    // master -> slave only
    PLAY_IDX = 0x64,    // master -> slave only, every PLAY_IDX_INTERVAL_TICKS
    STATUS = 0x65,      // slave -> master -> PC, event driven
    LINK_STATS = 0x66,  // master -> PC only, answer to STATUS_REQ
    FEEDBACK = 0x67,    // slave -> master -> PC, 1 kHz while playing only
    STORE_ACK = 0x68,   // master -> PC, upload flow control
    AXIS_ACK = 0x69,    // slave -> master -> PC, per-axis enable/fault result

    LOG_DEBUG = 0x80,
    LOG_INFO = 0x81,
    LOG_WARNING = 0x82,
    LOG_ERROR = 0x83,
    LOG_CRITICAL = 0x84,
};

// ---------------------------------------------------------------------------
// Axis state
// ---------------------------------------------------------------------------

// Calibration homing sweep phase, carried by CAL_STATUS. Ordering matters:
// the barriers in both SuC (across its 2 axes) and MuC (across 3 slaves)
// compare these numerically to find the slowest participant.
enum class CalPhase : uint8_t
{
    IDLE = 0,
    SEEK_ENTER = 1,
    SEEK_EXIT_FAR = 2,
    SEEK_ENTER_BACK = 3,
    SEEK_EXIT_NEAR = 4,
    DONE = 5,
    FAILED = 6,
};

enum class AxisState : uint8_t
{
    UNKNOWN = 0,   // no shaft angle yet - cannot be enabled
    IDLE = 1,      // angle fresh, holding position target = measured angle
    ENABLING = 2,  // enable FSM in flight
    ENABLED = 3,
    CALIBRATING = 4,
    FAULTED = 5,   // driver fault latched, needs ack or RESET
    REFUSED = 6,   // last enable attempt was refused, see AxisReason
};

// Why an enable was refused or an axis dropped out. Rides in AXIS_ACK so the
// UI can say what actually went wrong instead of "enable failed".
enum class AxisReason : uint8_t
{
    NONE = 0,
    NO_CONTROLLER = 1,   // controller mode never selected
    STALE_ANGLE = 2,     // shaft angle older than ANGLE_MAX_AGE_TICKS
    FAULT_ACTIVE = 3,    // unacknowledged driver fault
    TIMEOUT_STOP = 4,    // no RES to Stop Motor
    TIMEOUT_ANGLE = 5,   // no Retrieve Indicator response
    TIMEOUT_START = 6,   // no RES to Start Motor
    DRIVER_RES = 7,      // driver answered with a nonzero result code
    ESTOP = 8,
    NOT_STAGED = 9,      // PLAY attempted without STAGE
    NOT_CALIBRATED = 10,
    OVER_TEMP = 11,
};

// SteadyWin GIM result codes, spec rev2.2 Table 5. Anything nonzero means the
// driver rejected the command.
enum class DriverResult : uint8_t
{
    OK = 0x00,
    FAILURE = 0x01,
    UNKNOWN_COMMAND = 0x02,
    UNKNOWN_ID = 0x03,
    READ_ONLY_REGISTER = 0x04,
    UNKNOWN_REGISTER = 0x05,
    STRING_FORMAT = 0x06,
    DATA_FORMAT = 0x07,
    WRITE_ONLY_REGISTER = 0x0B,
};

// SteadyWin fault bits, spec rev2.2 Table 9. These are a bitmask.
constexpr uint8_t FAULT_NONE = 0x00;
constexpr uint8_t FAULT_FOC_FREQ_HIGH = 0x01;
constexpr uint8_t FAULT_OVER_VOLTAGE = 0x02;
constexpr uint8_t FAULT_UNDER_VOLTAGE = 0x04;
constexpr uint8_t FAULT_OVER_TEMPERATURE = 0x08;
constexpr uint8_t FAULT_START_FAILURE = 0x10;
constexpr uint8_t FAULT_OVER_CURRENT = 0x40;
constexpr uint8_t FAULT_SOFTWARE_EXCEPTION = 0x80;

// Faults that must never be cleared automatically: they indicate a physical
// condition (supply, thermal, firmware) that will simply recur, and silently
// re-acking them in a loop is how you cook a motor unattended. Everything
// else is transient enough to auto-acknowledge once.
constexpr uint8_t FAULT_LATCHING_MASK =
    FAULT_OVER_VOLTAGE | FAULT_UNDER_VOLTAGE | FAULT_OVER_TEMPERATURE | FAULT_SOFTWARE_EXCEPTION;

// ---------------------------------------------------------------------------
// Payload layouts
//
// Offsets are named so pc/hexlink_hs.py can assert against them rather than
// hard-coding magic numbers on the Python side.
// ---------------------------------------------------------------------------

// CAL_STATUS: [dev][phase]
constexpr size_t CAL_STATUS_LEN = 2;
constexpr size_t CAL_STATUS_OFF_DEV = 0;
constexpr size_t CAL_STATUS_OFF_PHASE = 1;

// CAL_GATE: [mode]
constexpr size_t CAL_GATE_LEN = 1;
constexpr uint8_t CAL_GATE_HOLD = 0;
constexpr uint8_t CAL_GATE_PROCEED = 1;

// PLAY_IDX: [row u32]
constexpr size_t PLAY_IDX_LEN = 4;

// STORE: [row u32][theta 6 x f32][omega 6 x f32]
constexpr size_t STORE_LEN = 52;
constexpr size_t STORE_OFF_ROW = 0;
constexpr size_t STORE_OFF_THETA = 4;
constexpr size_t STORE_OFF_OMEGA = 28;

// VALIDATE: [length u32][crc32 x3 u32], one CRC per slave axis pair
constexpr size_t VALIDATE_LEN = 16;
constexpr size_t VALIDATE_OFF_LENGTH = 0;
constexpr size_t VALIDATE_OFF_CRC = 4;

// STORE_ACK: [row u32] - highest contiguous row relayed to all three slaves
constexpr size_t STORE_ACK_LEN = 4;

// AXIS_ACK: [dev][axis][state][result][fault][reason]
constexpr size_t AXIS_ACK_LEN = 6;
constexpr size_t AXIS_ACK_OFF_DEV = 0;
constexpr size_t AXIS_ACK_OFF_AXIS = 1;
constexpr size_t AXIS_ACK_OFF_STATE = 2;
constexpr size_t AXIS_ACK_OFF_RESULT = 3;
constexpr size_t AXIS_ACK_OFF_FAULT = 4;
constexpr size_t AXIS_ACK_OFF_REASON = 5;

// STATUS: one slave's complete health snapshot. Event driven only - at boot,
// on any flags-byte change, and on STATUS_REQ. Never periodic.
constexpr size_t STATUS_LEN = 36;
constexpr size_t STATUS_OFF_DEV = 0;
constexpr size_t STATUS_OFF_FLAGS = 1;
constexpr size_t STATUS_OFF_THETA_L = 2;
constexpr size_t STATUS_OFF_THETA_R = 6;
constexpr size_t STATUS_OFF_RX_PACKETS = 10;
constexpr size_t STATUS_OFF_CRC_ERRORS = 14;
constexpr size_t STATUS_OFF_SEQ_GAPS = 18;
constexpr size_t STATUS_OFF_STATE_L = 22;
constexpr size_t STATUS_OFF_STATE_R = 23;
constexpr size_t STATUS_OFF_FAULT_L = 24;
constexpr size_t STATUS_OFF_FAULT_R = 25;
constexpr size_t STATUS_OFF_TEMP_L = 26;
constexpr size_t STATUS_OFF_TEMP_R = 27;
constexpr size_t STATUS_OFF_LOG_DROPPED = 28;
constexpr size_t STATUS_OFF_DEADLINE_MISSES = 32;

constexpr uint8_t STATUS_FLAG_AXIS_L_ENABLED = 1 << 0;
constexpr uint8_t STATUS_FLAG_AXIS_R_ENABLED = 1 << 1;
constexpr uint8_t STATUS_FLAG_AXIS_L_CALIBRATED = 1 << 2;
constexpr uint8_t STATUS_FLAG_AXIS_R_CALIBRATED = 1 << 3;
constexpr uint8_t STATUS_FLAG_AXIS_L_FAULT = 1 << 4;
constexpr uint8_t STATUS_FLAG_AXIS_R_FAULT = 1 << 5;
constexpr uint8_t STATUS_FLAG_ESTOP = 1 << 6;
constexpr uint8_t STATUS_FLAG_PLAYBACK = 1 << 7;

// LINK_STATS: master's own view of all four links it terminates, in fixed
// order [PC, slave1, slave2, slave3]. A slave's clean transmit cannot see
// corruption that only appears on the master's receive side, which is why
// this is separate from STATUS rather than folded into it.
constexpr size_t LINK_STATS_NUM_LINKS = 4;
constexpr size_t LINK_STATS_BYTES_PER_LINK = 12;
constexpr size_t LINK_STATS_LEN = LINK_STATS_NUM_LINKS * LINK_STATS_BYTES_PER_LINK;  // 48

// FEEDBACK: the one streamed message. u is exactly what went out over CAN
// this tick, y_* is exactly what came back in the driver's control response
// (spec rev2.2 3.2.7). Sent at 1 kHz while playing and at no other time.
//
// `tick` is the slave's own control-tick counter and is what makes loss
// measurable: the 8-bit SEQ wraps every 256 packets, which at 1 kHz is every
// 256 ms, so SEQ alone cannot identify which samples are missing from a long
// run. Two consecutive FEEDBACK records whose tick differs by more than one
// bound the gap exactly.
constexpr size_t FEEDBACK_LEN = 44;
constexpr size_t FEEDBACK_OFF_DEV = 0;
constexpr size_t FEEDBACK_OFF_IDX = 1;
constexpr size_t FEEDBACK_OFF_U_L = 5;
constexpr size_t FEEDBACK_OFF_Y_POS_L = 9;
constexpr size_t FEEDBACK_OFF_Y_VEL_L = 13;
constexpr size_t FEEDBACK_OFF_Y_TRQ_L = 17;
constexpr size_t FEEDBACK_OFF_U_R = 21;
constexpr size_t FEEDBACK_OFF_Y_POS_R = 25;
constexpr size_t FEEDBACK_OFF_Y_VEL_R = 29;
constexpr size_t FEEDBACK_OFF_Y_TRQ_R = 33;
constexpr size_t FEEDBACK_OFF_FLAGS = 37;
constexpr size_t FEEDBACK_OFF_TEMP_L = 38;
constexpr size_t FEEDBACK_OFF_TEMP_R = 39;
constexpr size_t FEEDBACK_OFF_TICK = 40;

constexpr uint8_t FEEDBACK_FLAG_L_RESPONDED = 1 << 0;
constexpr uint8_t FEEDBACK_FLAG_R_RESPONDED = 1 << 1;
constexpr uint8_t FEEDBACK_FLAG_L_SPEED_MODE = 1 << 2;
constexpr uint8_t FEEDBACK_FLAG_R_SPEED_MODE = 1 << 3;
constexpr uint8_t FEEDBACK_FLAG_PLAYBACK = 1 << 4;

static_assert(STATUS_LEN <= PAYLOAD_LEN, "STATUS payload overflows frame");
static_assert(FEEDBACK_LEN <= PAYLOAD_LEN, "FEEDBACK payload overflows frame");
static_assert(LINK_STATS_LEN <= PAYLOAD_LEN, "LINK_STATS payload overflows frame");
static_assert(STORE_LEN <= PAYLOAD_LEN, "STORE payload overflows frame");

// ---------------------------------------------------------------------------
// Timing and flow control
// ---------------------------------------------------------------------------

constexpr uint32_t TICK_US = 1000;  // 1 kHz control loop
constexpr uint32_t TASK_START_US = 150;
constexpr uint32_t TASK_END_US = TICK_US - TASK_START_US;

// A shaft angle older than this cannot be trusted as an enable reference.
// While an axis is disabled it is re-read every single tick, so under normal
// operation the age is 0 or 1 and this never trips.
constexpr uint32_t ANGLE_MAX_AGE_TICKS = 1;

// Ticks to wait for a driver response before declaring a step of the enable
// sequence timed out. CAN at 500 kbit turns an 8-byte frame around in well
// under 1 ms; 20 ticks is generous without stalling the operator.
constexpr uint32_t DRIVER_RESPONSE_TIMEOUT_TICKS = 20;

// Master broadcasts PLAY_IDX every N ticks; slaves free-run their own 1 kHz
// playhead in between and ignore corrections within DEADBAND rows, since a
// correction that close is transport delay rather than real drift and
// snapping to it would drag the playhead backwards. Crystal drift over 10 ms
// is around 1 us, so this is resync, not clocking.
constexpr uint32_t PLAY_IDX_INTERVAL_TICKS = 10;
constexpr uint32_t PLAY_IDX_DEADBAND_ROWS = 2;

// Upload flow control. The master acks the highest row it relayed to all
// three slaves every STORE_ACK_EVERY rows (plus row 0 and on VALIDATE); the
// PC keeps at most STORE_WINDOW rows unacknowledged and resends from the last
// ack on timeout. Rows carry their own index, so resending is idempotent.
constexpr uint32_t STORE_ACK_EVERY = 16;
constexpr uint32_t STORE_WINDOW = 32;

// Health polling cadence while idle. Silent during playback so the CAN bus
// carries nothing but control frames.
constexpr uint32_t HEALTH_POLL_INTERVAL_TICKS = 100;

// Log rate limiting, per link. A fault storm answering a congested link with
// more packets is what produced the 2026-07 scheduler fault in devFW, so the
// budget is enforced in the transmit path itself rather than left to callers.
constexpr int32_t LOG_TOKENS_PER_SEC = 50;
constexpr int32_t LOG_BURST = 30;

enum class LogLevel : uint8_t
{
    DEBUG = 10,
    INFO = 20,
    WARNING = 30,
    ERROR = 40,
    CRITICAL = 50,
};

// ---------------------------------------------------------------------------
// CRC16/XMODEM - poly 0x1021, init 0x0000, no reflection, no final xor.
//
// Table generated at compile time rather than transcribed: a mistyped entry
// in a 256-word literal table is invisible in review and would corrupt every
// packet on the wire. Costs 512 bytes of flash and turns a 62-byte CRC from
// ~500 shift iterations into 62 table lookups, which is what makes the
// master's rebuild-on-forward affordable at 3000 packets/second.
// ---------------------------------------------------------------------------

struct Crc16Table
{
    uint16_t entry[256];

    constexpr Crc16Table() : entry()
    {
        for (int i = 0; i < 256; i++)
        {
            uint16_t crc = (uint16_t)(i << 8);

            for (int bit = 0; bit < 8; bit++)
            {
                crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
            }

            entry[i] = crc;
        }
    }
};

inline constexpr Crc16Table CRC16_TABLE{};

constexpr uint16_t crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0x0000;

    for (size_t i = 0; i < len; i++)
    {
        crc = (uint16_t)((crc << 8) ^ CRC16_TABLE.entry[((crc >> 8) ^ data[i]) & 0xFF]);
    }

    return crc;
}

// The published CRC-16/XMODEM check value, verified at compile time. A wrong
// table would otherwise only show up as every packet failing on the wire,
// with the firmware and the PC each blaming the other. pc/tests/test_protocol.py
// asserts the same vector on the Python side, so both implementations are
// pinned to the same reference rather than to each other.
constexpr uint8_t CRC16_CHECK_VECTOR[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
static_assert(crc16(CRC16_CHECK_VECTOR, sizeof(CRC16_CHECK_VECTOR)) == 0x31C3,
              "CRC16/XMODEM table does not match the reference check value");

// ---------------------------------------------------------------------------
// Scalar encode / decode - little endian on the wire, matching the CAN side
// and Python's struct '<' format.
// ---------------------------------------------------------------------------

inline uint8_t decodeU8(const uint8_t *p) { return p ? p[0] : 0; }

inline uint32_t decodeU32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

inline float decodeF32(const uint8_t *p)
{
    float value;
    memcpy(&value, p, sizeof(value));
    return value;
}

inline void encodeU32(uint8_t *p, uint32_t value)
{
    p[0] = (uint8_t)(value);
    p[1] = (uint8_t)(value >> 8);
    p[2] = (uint8_t)(value >> 16);
    p[3] = (uint8_t)(value >> 24);
}

inline void encodeF32(uint8_t *p, float value) { memcpy(p, &value, sizeof(value)); }

// ---------------------------------------------------------------------------
// Packet build / verify
// ---------------------------------------------------------------------------

inline bool buildPacket(uint8_t *packet, uint8_t seq, MsgId msg, const uint8_t *payload = nullptr,
                        size_t payloadLen = 0)
{
    if (!packet || payloadLen > PAYLOAD_LEN)
    {
        return false;
    }

    memset(packet, 0, PACKET_LEN);
    packet[START_IDX] = START_BYTE;
    packet[SEQ_IDX] = seq;
    packet[MSGID_IDX] = (uint8_t)msg;

    if (payload && payloadLen)
    {
        memcpy(packet + PAYLOAD_IDX, payload, payloadLen);
    }

    const uint16_t crc = crc16(packet, CRC_IDX);
    packet[CRC_IDX] = (uint8_t)(crc >> 8);
    packet[CRC_IDX + 1] = (uint8_t)(crc & 0xFF);
    return true;
}

// A CRC16 with no final xor leaves zero residue when run over the message
// plus its own big-endian check bytes, so verification is a single call.
inline bool validPacket(const uint8_t *packet)
{
    return packet && packet[START_IDX] == START_BYTE && crc16(packet, PACKET_LEN) == 0x0000;
}

// ---------------------------------------------------------------------------
// Param helpers
// ---------------------------------------------------------------------------

inline bool msgParamId(MsgId msg, ParamId *param)
{
    const uint8_t id = (uint8_t)msg;

    if (GET_PARAM_BASE <= id && id < GET_PARAM_BASE + PARAM_COUNT)
    {
        if (param) *param = (ParamId)(id - GET_PARAM_BASE);
        return true;
    }

    if (SET_PARAM_BASE <= id && id < SET_PARAM_BASE + PARAM_COUNT)
    {
        if (param) *param = (ParamId)(id - SET_PARAM_BASE);
        return true;
    }

    return false;
}

inline bool isGetParamMsg(MsgId msg)
{
    const uint8_t id = (uint8_t)msg;
    return GET_PARAM_BASE <= id && id < GET_PARAM_BASE + PARAM_COUNT;
}

inline bool isSetParamMsg(MsgId msg)
{
    const uint8_t id = (uint8_t)msg;
    return SET_PARAM_BASE <= id && id < SET_PARAM_BASE + PARAM_COUNT;
}

inline MsgId getParamMsg(ParamId param) { return (MsgId)(GET_PARAM_BASE + (uint8_t)param); }
inline MsgId setParamMsg(ParamId param) { return (MsgId)(SET_PARAM_BASE + (uint8_t)param); }

inline bool isLogMsg(MsgId msg)
{
    const uint8_t id = (uint8_t)msg;
    return id >= (uint8_t)MsgId::LOG_DEBUG && id <= (uint8_t)MsgId::LOG_CRITICAL;
}

inline bool paramIsU8(ParamId param)
{
    return param == ParamId::CONTROLLER || param == ParamId::CALIBRATION_LEVEL;
}

inline bool paramIsU32(ParamId param) { return param == ParamId::TRAJECTORY_CAPACITY; }

inline bool paramIsF32(ParamId param) { return !paramIsU8(param) && !paramIsU32(param); }

inline bool paramIsReadOnly(ParamId param)
{
    return param == ParamId::PLAYHEAD || param == ParamId::TRAJECTORY_CAPACITY;
}

inline const char *paramName(ParamId param)
{
    switch (param)
    {
    case ParamId::JOG_STEP: return "jog_step";
    case ParamId::THETA: return "theta";
    case ParamId::KP: return "Kp";
    case ParamId::KI: return "Ki";
    case ParamId::KD: return "Kd";
    case ParamId::KV: return "Kv";
    case ParamId::FC: return "Fc";
    case ParamId::VMAX: return "vmax";
    case ParamId::AMAX: return "amax";
    case ParamId::CONTROLLER: return "controller";
    case ParamId::CALIBRATION_LEVEL: return "calibration_level";
    case ParamId::PLAYHEAD: return "playhead";
    case ParamId::TRAJECTORY_CAPACITY: return "trajectory_capacity";
    default: return "unknown";
    }
}

inline const char *msgName(MsgId msg)
{
    ParamId param;

    if (isGetParamMsg(msg))
    {
        msgParamId(msg, &param);
        return paramName(param);
    }

    if (isSetParamMsg(msg))
    {
        msgParamId(msg, &param);
        return paramName(param);
    }

    switch (msg)
    {
    case MsgId::ENABLE: return "enable";
    case MsgId::DISABLE: return "disable";
    case MsgId::CALIBRATE: return "calibrate";
    case MsgId::PARK: return "park";
    case MsgId::STAGE: return "stage";
    case MsgId::PLAY: return "play";
    case MsgId::PAUSE: return "pause";
    case MsgId::STOP: return "stop";
    case MsgId::ESTOP: return "estop";
    case MsgId::RESET: return "reset";
    case MsgId::JOG_UP: return "jog_up";
    case MsgId::JOG_DOWN: return "jog_down";
    case MsgId::REBOOT: return "reboot";
    case MsgId::STATUS_REQ: return "status_req";
    case MsgId::STORE: return "store";
    case MsgId::VALIDATE: return "validate";
    case MsgId::CAL_STATUS: return "cal_status";
    case MsgId::CAL_GATE: return "cal_gate";
    case MsgId::PLAY_IDX: return "play_idx";
    case MsgId::STATUS: return "status";
    case MsgId::LINK_STATS: return "link_stats";
    case MsgId::FEEDBACK: return "feedback";
    case MsgId::STORE_ACK: return "store_ack";
    case MsgId::AXIS_ACK: return "axis_ack";
    case MsgId::LOG_DEBUG: return "log_debug";
    case MsgId::LOG_INFO: return "log_info";
    case MsgId::LOG_WARNING: return "log_warning";
    case MsgId::LOG_ERROR: return "log_error";
    case MsgId::LOG_CRITICAL: return "log_critical";
    default: return "unknown";
    }
}

inline const char *axisReasonName(AxisReason reason)
{
    switch (reason)
    {
    case AxisReason::NONE: return "none";
    case AxisReason::NO_CONTROLLER: return "no_controller";
    case AxisReason::STALE_ANGLE: return "stale_angle";
    case AxisReason::FAULT_ACTIVE: return "fault_active";
    case AxisReason::TIMEOUT_STOP: return "timeout_stop";
    case AxisReason::TIMEOUT_ANGLE: return "timeout_angle";
    case AxisReason::TIMEOUT_START: return "timeout_start";
    case AxisReason::DRIVER_RES: return "driver_res";
    case AxisReason::ESTOP: return "estop";
    case AxisReason::NOT_STAGED: return "not_staged";
    case AxisReason::NOT_CALIBRATED: return "not_calibrated";
    case AxisReason::OVER_TEMP: return "over_temp";
    default: return "unknown";
    }
}

inline MsgId logMsgId(LogLevel level)
{
    switch (level)
    {
    case LogLevel::DEBUG: return MsgId::LOG_DEBUG;
    case LogLevel::WARNING: return MsgId::LOG_WARNING;
    case LogLevel::ERROR: return MsgId::LOG_ERROR;
    case LogLevel::CRITICAL: return MsgId::LOG_CRITICAL;
    case LogLevel::INFO:
    default: return MsgId::LOG_INFO;
    }
}

// ---------------------------------------------------------------------------
// TxLink - one outbound stream, one sequence counter.
//
// Everything transmitted anywhere in this firmware goes through a TxLink, so
// the invariant "one destination, one contiguous SEQ stream" is structural
// rather than a convention that has to be remembered at every call site.
// The master owns four of these; a slave owns one.
// ---------------------------------------------------------------------------

#ifdef ARDUINO

class TxLink
{
public:
    TxLink() = default;

    void attach(Stream *stream) { out_ = stream; }
    bool attached() const { return out_ != nullptr; }

    uint8_t seq() const { return seq_; }
    uint32_t sent() const { return sent_; }
    uint32_t dropped() const { return dropped_; }
    uint32_t logDropped() const { return logDropped_; }

    // Sequence advances only on a successful write, so the receiver never
    // sees a gap for a packet that was never actually put on the wire.
    bool send(MsgId msg, const uint8_t *payload = nullptr, size_t payloadLen = 0)
    {
        if (!out_ || !ready())
        {
            dropped_++;
            return false;
        }

        uint8_t packet[PACKET_LEN];

        if (!buildPacket(packet, seq_, msg, payload, payloadLen))
        {
            dropped_++;
            return false;
        }

        if (out_->write(packet, PACKET_LEN) != (size_t)PACKET_LEN)
        {
            dropped_++;
            return false;
        }

        seq_++;
        sent_++;
        return true;
    }

    // Re-emit a received packet on this link under OUR sequence number. This
    // is the master's forwarding path in both directions; passing the
    // originator's raw bytes through instead would interleave two counters on
    // one stream and destroy the receiver's gap detection.
    bool forward(const uint8_t *packet)
    {
        return send((MsgId)packet[MSGID_IDX], packet + PAYLOAD_IDX, PAYLOAD_LEN);
    }

    void log(LogLevel level, const char *fmt, ...) __attribute__((format(printf, 3, 4)))
    {
        if (!takeToken(level))
        {
            logDropped_++;
            return;
        }

        // Fixed buffer, never a VLA: this runs from fault handlers where the
        // stack budget must be knowable. Messages longer than a payload are
        // truncated rather than split, so one log line is always one packet
        // and therefore always exactly one sequence number.
        char text[PAYLOAD_LEN];
        va_list args;

        va_start(args, fmt);
        const int written = vsnprintf(text, sizeof(text), fmt, args);
        va_end(args);

        if (written <= 0)
        {
            return;
        }

        const size_t len = (size_t)written < sizeof(text) ? (size_t)written : sizeof(text) - 1;
        send(logMsgId(level), (const uint8_t *)text, len);
    }

private:
    // Room for a whole packet, otherwise the write would block a control tick
    // waiting on USB. Callers treat a false return as backpressure.
    bool ready() const { return out_->availableForWrite() >= (int)PACKET_LEN; }

    // Token bucket. CRITICAL bypasses it: those are structurally rare (a
    // scheduler fault, a reboot) and losing one costs more than the bandwidth
    // it takes. Everything else is budgeted.
    bool takeToken(LogLevel level)
    {
        if (level == LogLevel::CRITICAL)
        {
            return true;
        }

        refill();

        if (tokens_ <= 0)
        {
            return false;
        }

        tokens_--;
        return true;
    }

    void refill()
    {
        const uint32_t now = millis();
        const uint32_t elapsed = now - lastRefillMs_;
        const int32_t gained = (int32_t)((elapsed * (uint32_t)LOG_TOKENS_PER_SEC) / 1000u);

        if (gained <= 0)
        {
            return;
        }

        // Advance the clock only by the whole tokens actually granted, so the
        // sub-token remainder is carried instead of being rounded away on
        // every call - otherwise frequent calls would starve the bucket.
        lastRefillMs_ += (uint32_t)gained * 1000u / (uint32_t)LOG_TOKENS_PER_SEC;
        tokens_ += gained;

        if (tokens_ > LOG_BURST)
        {
            tokens_ = LOG_BURST;
        }
    }

    Stream *out_ = nullptr;
    uint8_t seq_ = 0;
    uint32_t sent_ = 0;
    uint32_t dropped_ = 0;
    uint32_t logDropped_ = 0;
    int32_t tokens_ = LOG_BURST;
    uint32_t lastRefillMs_ = 0;
};

#endif  // ARDUINO

#endif  // HEXLINK_HS_H
