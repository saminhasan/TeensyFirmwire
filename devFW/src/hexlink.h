#ifndef HEXLINK_H
#define HEXLINK_H

#include <Arduino.h>   // for Serial
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdarg.h>   // for va_list
#include <stdio.h>    // for vsnprintf
#include <stdlib.h>   // for malloc, free

// --- Packet layout (64-byte fixed) ---
constexpr size_t PACKET_SIZE = 64;
constexpr uint8_t START_BYTE = 0xA5;
constexpr uint8_t END_BYTE   = 0x5A;

constexpr size_t START_IDX   = 0;
constexpr size_t SEQ_IDX     = 1;
constexpr size_t MSGID_IDX   = 2;
constexpr size_t PAYLOAD_IDX = 3;
constexpr size_t END_IDX     = 61;   // for 64-byte packets
constexpr size_t CRC_IDX     = 62;   // for 64-byte packets
constexpr size_t PAYLOAD_LEN = END_IDX - PAYLOAD_IDX; // 58

// Legacy typedef for existing code that uses Packet
using Packet = uint8_t[PACKET_SIZE];

// --- Message IDs ---
enum class MsgId : uint8_t {
    ENABLE            = 0x01,
    DISABLE           = 0x02,
    CALIBRATE         = 0x03,
    PARK              = 0x04,
    STAGE             = 0x05,
    PLAY              = 0x06,
    PAUSE             = 0x07,
    STOP              = 0x08,
    ESTOP             = 0x09,
    RESET             = 0x0A,
    JOG_UP            = 0x0B,
    JOG_DOWN          = 0x0C,
    GET_STATUS_MASTER = 0x0D,
    GET_STATUS_SLAVES = 0x0E,

    SET_JOG_STEP_SIZE = 0x20,
    STORE             = 0x21,
    VALIDATE          = 0x22,
    MOVE              = 0x23,
    MOVE6             = 0x24,
    MOVEFF            = 0x25,
    AXIS_GAINS        = 0x26,
    SET_TRAJ_CURSOR   = 0x27,
    LOG               = 0x80
};

// --- CRC-16/XMODEM (fastcrc Python compatible) ---
// Poly: 0x1021, Init: 0x0000, RefIn: false, RefOut: false, XorOut: 0x0000
inline uint16_t crc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0x0000;
    for (size_t i = 0; i < len; i++) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int j = 0; j < 8; j++) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

// --- Packet builders ---

// Build a fixed 64-byte packet. 'out' must be at least 64 bytes.
// Returns true on success, false if payload too long.
inline bool buildPacket64(uint8_t *out, uint8_t seq, MsgId msgid,
                          const uint8_t *payload = nullptr, size_t payloadLen = 0) {
    if (payloadLen > PAYLOAD_LEN) return false;
    memset(out, 0, PACKET_SIZE);
    out[START_IDX] = START_BYTE;
    out[SEQ_IDX]   = seq;
    out[MSGID_IDX] = static_cast<uint8_t>(msgid);
    if (payload && payloadLen > 0) {
        memcpy(out + PAYLOAD_IDX, payload, payloadLen);
    }
    out[END_IDX] = END_BYTE;
    uint16_t c = crc16(out, CRC_IDX);
    out[CRC_IDX]     = c >> 8;
    out[CRC_IDX + 1] = c & 0xFF;
    return true;
}

// Build a variable-length packet. 'outLen' must be >= payloadLen + 6.
// 'written' receives the actual packet size. Returns true on success.
inline bool buildPacket(uint8_t *out, size_t outLen, size_t &written, uint8_t seq, MsgId msgid,
                        const uint8_t *payload = nullptr, size_t payloadLen = 0) {
    size_t total = payloadLen + 6; // start + seq + msgid + payload + end + crc(2)
    if (outLen < total) return false;
    out[START_IDX] = START_BYTE;
    out[SEQ_IDX]   = seq;
    out[MSGID_IDX] = static_cast<uint8_t>(msgid);
    if (payload && payloadLen > 0) {
        memcpy(out + PAYLOAD_IDX, payload, payloadLen);
    }
    out[total - 3] = END_BYTE;
    uint16_t c = crc16(out, total - 2);
    out[total - 2] = c >> 8;
    out[total - 1] = c & 0xFF;
    written = total;
    return true;
}

// Validate any packet (fixed or variable length).
// Returns true if packet is valid.
inline bool validPacket(const uint8_t *data, size_t len) {
    if (len < 6) return false;
    if (data[START_IDX] != START_BYTE) return false;
    if (data[len - 3] != END_BYTE) return false;
    return crc16(data, len) == 0x0000;
}

// --- Payload encoding helpers (little-endian, matching Python struct.pack) ---

inline void encodeU32(uint8_t *dst, uint32_t val) {
    dst[0] = val & 0xFF;
    dst[1] = (val >> 8)  & 0xFF;
    dst[2] = (val >> 16) & 0xFF;
    dst[3] = (val >> 24) & 0xFF;
}

inline void encodeF32(uint8_t *dst, float val) {
    uint32_t u;
    memcpy(&u, &val, sizeof(u));
    encodeU32(dst, u);
}

inline void encodeF6(uint8_t *dst, const float *vals) {
    for (int i = 0; i < 6; i++) {
        encodeF32(dst + i * 4, vals[i]);
    }
}

// --- Convenience command builders (all return true on success) ---

static inline bool buildEnable(uint8_t *out, uint8_t seq) {
    return buildPacket64(out, seq, MsgId::ENABLE);
}
static inline bool buildDisable(uint8_t *out, uint8_t seq) {
    return buildPacket64(out, seq, MsgId::DISABLE);
}
static inline bool buildCalibrate(uint8_t *out, uint8_t seq) {
    return buildPacket64(out, seq, MsgId::CALIBRATE);
}
static inline bool buildPark(uint8_t *out, uint8_t seq) {
    return buildPacket64(out, seq, MsgId::PARK);
}
static inline bool buildStage(uint8_t *out, uint8_t seq) {
    return buildPacket64(out, seq, MsgId::STAGE);
}
static inline bool buildPlay(uint8_t *out, uint8_t seq) {
    return buildPacket64(out, seq, MsgId::PLAY);
}
static inline bool buildPause(uint8_t *out, uint8_t seq) {
    return buildPacket64(out, seq, MsgId::PAUSE);
}
static inline bool buildStop(uint8_t *out, uint8_t seq) {
    return buildPacket64(out, seq, MsgId::STOP);
}
static inline bool buildEstop(uint8_t *out, uint8_t seq) {
    return buildPacket64(out, seq, MsgId::ESTOP);
}
static inline bool buildReset(uint8_t *out, uint8_t seq) {
    return buildPacket64(out, seq, MsgId::RESET);
}
static inline bool buildJogUp(uint8_t *out, uint8_t seq) {
    return buildPacket64(out, seq, MsgId::JOG_UP);
}
static inline bool buildJogDown(uint8_t *out, uint8_t seq) {
    return buildPacket64(out, seq, MsgId::JOG_DOWN);
}
static inline bool buildGetStatusMaster(uint8_t *out, uint8_t seq) {
    return buildPacket64(out, seq, MsgId::GET_STATUS_MASTER);
}
static inline bool buildGetStatusSlaves(uint8_t *out, uint8_t seq) {
    return buildPacket64(out, seq, MsgId::GET_STATUS_SLAVES);
}

// --- Typed payload builders ---

static inline bool buildSetJogStepSize(uint8_t *out, uint8_t seq, float step) {
    uint8_t payload[4];
    encodeF32(payload, step);
    return buildPacket64(out, seq, MsgId::SET_JOG_STEP_SIZE, payload, 4);
}

static inline bool buildStore(uint8_t *out, uint8_t seq, uint32_t row,
                               const float *theta, const float *omega) {
    uint8_t payload[52];
    encodeU32(payload, row);
    encodeF6(payload + 4, theta);
    encodeF6(payload + 28, omega);
    return buildPacket64(out, seq, MsgId::STORE, payload, 52);
}

static inline bool buildValidate(uint8_t *out, uint8_t seq, uint32_t length, uint32_t crc32) {
    uint8_t payload[8];
    encodeU32(payload, length);
    encodeU32(payload + 4, crc32);
    return buildPacket64(out, seq, MsgId::VALIDATE, payload, 8);
}

static inline bool buildMove(uint8_t *out, uint8_t seq, float theta) {
    uint8_t payload[4];
    encodeF32(payload, theta);
    return buildPacket64(out, seq, MsgId::MOVE, payload, 4);
}

static inline bool buildMove6(uint8_t *out, uint8_t seq, const float *theta) {
    uint8_t payload[24];
    encodeF6(payload, theta);
    return buildPacket64(out, seq, MsgId::MOVE6, payload, 24);
}

static inline bool buildMoveFF(uint8_t *out, uint8_t seq, const float *theta, const float *omega) {
    uint8_t payload[48];
    encodeF6(payload, theta);
    encodeF6(payload + 24, omega);
    return buildPacket64(out, seq, MsgId::MOVEFF, payload, 48);
}

static inline bool buildAxisGains(uint8_t *out, uint8_t seq, uint32_t axisId,
                                   float kv, float kp, float kd, float fc) {
    uint8_t payload[20];
    encodeU32(payload, axisId);
    encodeF32(payload + 4, kv);
    encodeF32(payload + 8, kp);
    encodeF32(payload + 12, kd);
    encodeF32(payload + 16, fc);
    return buildPacket64(out, seq, MsgId::AXIS_GAINS, payload, 20);
}

static inline bool buildTrajIndex(uint8_t *out, uint8_t seq, float index) {
    uint8_t payload[4];
    encodeF32(payload, index);
    return buildPacket64(out, seq, MsgId::SET_TRAJ_CURSOR, payload, 4);
}

// --- Log packet builder (variable-length, built directly, sends over Serial) ---
// Format: START_BYTE | seq | MsgId::LOG | formatted-text | END_BYTE | CRC16
// Dynamically allocates the exact size needed, builds the packet, sends it via
// Serial.write(), and frees the buffer. Works like printf with an extra seq arg.
// inline void buildLog(uint8_t seq, const char* fmt, ...) {
//     va_list args;

//     // Pass 1: determine required text length.
//     va_start(args, fmt);
//     int len = vsnprintf(nullptr, 0, fmt, args);
//     va_end(args);

//     if (len < 0) return;               // formatting error

//     size_t textLen = static_cast<size_t>(len);
//     size_t total = textLen + 6;         // start + seq + msgid + text + end + crc(2)

//     uint8_t* buf = static_cast<uint8_t*>(malloc(total));
//     if (!buf) return;                    // allocation failed

//     buf[0] = START_BYTE;
//     buf[1] = seq;
//     buf[2] = static_cast<uint8_t>(MsgId::LOG);

//     // Pass 2: write formatted text into the packet.
//     va_start(args, fmt);
//     vsnprintf(reinterpret_cast<char*>(buf + 3), textLen + 1, fmt, args);
//     va_end(args);

//     buf[total - 3] = END_BYTE;
//     uint16_t c = crc16(buf, total - 2);
//     buf[total - 2] = c >> 8;
//     buf[total - 1] = c & 0xFF;

//     Serial.write(buf, total);
//     free(buf);
// }
inline void buildLog(uint8_t seq, const char* fmt, ...) {
    va_list args;

    va_start(args, fmt);
    int len = vsnprintf(nullptr, 0, fmt, args);
    va_end(args);

    if (len < 0) return;

    size_t textLen = len;
    size_t total = textLen + 6;

    uint8_t buf[total];   // stack allocation, GCC/Teensy supports VLA

    buf[0] = START_BYTE;
    buf[1] = seq;
    buf[2] = (uint8_t)MsgId::LOG;

    va_start(args, fmt);
    vsnprintf((char*)(buf + 3), textLen + 1, fmt, args);
    va_end(args);

    buf[total - 3] = END_BYTE;

    uint16_t c = crc16(buf, total - 2);
    buf[total - 2] = c >> 8;
    buf[total - 1] = c & 0xFF;

    Serial.write(buf, total);
}
#endif // HEXLINK_H
