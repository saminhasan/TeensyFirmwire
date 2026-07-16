#ifndef UC_HEXLINK_H
#define UC_HEXLINK_H

#include <Arduino.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

constexpr size_t PACKET_LEN = 64;
constexpr size_t PACKET_SIZE = PACKET_LEN;

constexpr uint8_t START_BYTE = 0xA5;

constexpr size_t START_IDX = 0;
constexpr size_t SEQ_IDX = 1;
constexpr size_t MSGID_IDX = 2;
constexpr size_t PAYLOAD_IDX = 3;
constexpr size_t CRC_IDX = 62;
constexpr size_t PAYLOAD_LEN = CRC_IDX - PAYLOAD_IDX;

constexpr uint8_t GET_PARAM_BASE = 0x20;
constexpr uint8_t SET_PARAM_BASE = 0x40;

enum class ParamId : uint8_t
{
    JOG_STEP = 0,
    THETA = 1,
    KP = 2,
    KD = 3,
    KV = 4,
    FC = 5,
    CONTROLLER = 6,
    CALIBRATION_LEVEL = 7,
    PLAYHEAD = 8,
    TRAJECTORY_CAPACITY = 9,
    COUNT = 10,
};

constexpr uint8_t PARAM_COUNT = (uint8_t)ParamId::COUNT;

enum class MsgId : uint8_t
{
    ENABLE = 0x01,
    DISABLE = 0x02,
    CALIBRATE = 0x03,
    PARK = 0x04,
    STAGE = 0x05,
    PLAY = 0x06,
    PAUSE = 0x07,
    STOP = 0x08,
    ESTOP = 0x09,
    RESET = 0x0A,
    JOG_UP = 0x0B,
    JOG_DOWN = 0x0C,

    GET_JOG_STEP_SIZE = GET_PARAM_BASE + (uint8_t)ParamId::JOG_STEP,
    GET_THETA = GET_PARAM_BASE + (uint8_t)ParamId::THETA,
    GET_KP = GET_PARAM_BASE + (uint8_t)ParamId::KP,
    GET_KD = GET_PARAM_BASE + (uint8_t)ParamId::KD,
    GET_KV = GET_PARAM_BASE + (uint8_t)ParamId::KV,
    GET_FC = GET_PARAM_BASE + (uint8_t)ParamId::FC,
    GET_CONTROLLER = GET_PARAM_BASE + (uint8_t)ParamId::CONTROLLER,
    GET_CALIBRATION_LEVEL = GET_PARAM_BASE + (uint8_t)ParamId::CALIBRATION_LEVEL,
    GET_PLAYHEAD = GET_PARAM_BASE + (uint8_t)ParamId::PLAYHEAD,
    GET_TRAJECTORY_CAPACITY = GET_PARAM_BASE + (uint8_t)ParamId::TRAJECTORY_CAPACITY,

    SET_JOG_STEP_SIZE = SET_PARAM_BASE + (uint8_t)ParamId::JOG_STEP,
    SET_THETA = SET_PARAM_BASE + (uint8_t)ParamId::THETA,
    SET_KP = SET_PARAM_BASE + (uint8_t)ParamId::KP,
    SET_KD = SET_PARAM_BASE + (uint8_t)ParamId::KD,
    SET_KV = SET_PARAM_BASE + (uint8_t)ParamId::KV,
    SET_FC = SET_PARAM_BASE + (uint8_t)ParamId::FC,
    SET_CONTROLLER = SET_PARAM_BASE + (uint8_t)ParamId::CONTROLLER,
    SET_CALIBRATION_LEVEL = SET_PARAM_BASE + (uint8_t)ParamId::CALIBRATION_LEVEL,
    SET_PLAYHEAD = SET_PARAM_BASE + (uint8_t)ParamId::PLAYHEAD,
    SET_TRAJECTORY_CAPACITY = SET_PARAM_BASE + (uint8_t)ParamId::TRAJECTORY_CAPACITY,

    STORE = 0x60,
    VALIDATE = 0x61,

    LOG_DEBUG = 0x80,
    LOG_INFO = 0x81,
    LOG_WARNING = 0x82,
    LOG_ERROR = 0x83,
    LOG_CRITICAL = 0x84,
};

enum class LogLevel : uint8_t
{
    NOTSET = 0,
    DEBUG = 10,
    INFO = 20,
    WARNING = 30,
    ERROR = 40,
    CRITICAL = 50,
};

inline uint16_t crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0x0000;

    for (size_t i = 0; i < len; i++)
    {
        crc ^= (uint16_t)data[i] << 8;

        for (uint8_t bit = 0; bit < 8; bit++)
        {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
    }

    return crc;
}

inline bool validPacket64(const uint8_t *packet)
{
    return packet && packet[START_IDX] == START_BYTE && crc16(packet, PACKET_LEN) == 0x0000;
}

inline bool buildPacket64(uint8_t *packet, uint8_t seq, MsgId msg, const uint8_t *payload = nullptr, size_t payloadLen = 0)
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

    const uint16_t c = crc16(packet, CRC_IDX);
    packet[CRC_IDX] = c >> 8;
    packet[CRC_IDX + 1] = c & 0xFF;
    return true;
}

inline uint32_t decodeU32(const uint8_t *data)
{
    return ((uint32_t)data[0]) |
           ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) |
           ((uint32_t)data[3] << 24);
}

inline float decodeF32(const uint8_t *data)
{
    float value;
    memcpy(&value, data, sizeof(value));
    return value;
}

inline uint8_t decodeU8(const uint8_t *data)
{
    return data ? data[0] : 0;
}

inline void encodeU32(uint8_t *data, uint32_t value)
{
    data[0] = value & 0xFF;
    data[1] = (value >> 8) & 0xFF;
    data[2] = (value >> 16) & 0xFF;
    data[3] = (value >> 24) & 0xFF;
}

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

inline bool isLogMsg(MsgId msg)
{
    switch (msg)
    {
    case MsgId::LOG_DEBUG:
    case MsgId::LOG_INFO:
    case MsgId::LOG_WARNING:
    case MsgId::LOG_ERROR:
    case MsgId::LOG_CRITICAL:
        return true;

    default:
        return false;
    }
}

inline bool paramIsU8(ParamId param)
{
    return param == ParamId::CONTROLLER || param == ParamId::CALIBRATION_LEVEL;
}

inline bool paramIsU32(ParamId param)
{
    return param == ParamId::TRAJECTORY_CAPACITY;
}

inline bool paramIsReadOnly(ParamId param)
{
    return param == ParamId::TRAJECTORY_CAPACITY || param == ParamId::PLAYHEAD;
}

inline const char *paramName(ParamId param)
{
    switch (param)
    {
    case ParamId::JOG_STEP: return "jog_step";
    case ParamId::THETA: return "theta";
    case ParamId::KP: return "Kp";
    case ParamId::KD: return "Kd";
    case ParamId::KV: return "Kv";
    case ParamId::FC: return "Fc";
    case ParamId::CONTROLLER: return "controller";
    case ParamId::CALIBRATION_LEVEL: return "calibration_level";
    case ParamId::PLAYHEAD: return "playhead";
    case ParamId::TRAJECTORY_CAPACITY: return "trajectory_capacity";
    default: return "unknown";
    }
}

inline const char *msgName(MsgId msg)
{
    if (isGetParamMsg(msg)) return "get_param";
    if (isSetParamMsg(msg)) return "set_param";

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
    case MsgId::STORE: return "store";
    case MsgId::VALIDATE: return "validate";
    case MsgId::LOG_DEBUG: return "log_debug";
    case MsgId::LOG_INFO: return "log_info";
    case MsgId::LOG_WARNING: return "log_warning";
    case MsgId::LOG_ERROR: return "log_error";
    case MsgId::LOG_CRITICAL: return "log_critical";
    default: return "unknown";
    }
}

inline const char *paramName(MsgId msg)
{
    ParamId param;
    return msgParamId(msg, &param) ? paramName(param) : "unknown";
}

inline MsgId logMsgId(LogLevel level)
{
    switch (level)
    {
    case LogLevel::DEBUG: return MsgId::LOG_DEBUG;
    case LogLevel::INFO: return MsgId::LOG_INFO;
    case LogLevel::WARNING: return MsgId::LOG_WARNING;
    case LogLevel::ERROR: return MsgId::LOG_ERROR;
    case LogLevel::CRITICAL: return MsgId::LOG_CRITICAL;
    case LogLevel::NOTSET:
    default: return MsgId::LOG_INFO;
    }
}

inline void asciiLog(uint8_t seq, LogLevel level, const char* fmt, ...) {
    va_list args;

    va_start(args, fmt);
    int len = vsnprintf(nullptr, 0, fmt, args);
    va_end(args);

    if (len < 0) return;

    size_t textLen = len;
    char text[textLen + 1];

    va_start(args, fmt);
    vsnprintf(text, textLen + 1, fmt, args);
    va_end(args);

    size_t offset = 0;

    do
    {
        const size_t remaining = textLen - offset;
        const size_t chunkLen = remaining > PAYLOAD_LEN ? PAYLOAD_LEN : remaining;

        uint8_t buf[PACKET_LEN];
        buildPacket64(buf, seq, logMsgId(level), (const uint8_t *)(text + offset), chunkLen);
        Serial.write(buf, PACKET_LEN);

        offset += chunkLen;
    }
    while (offset < textLen);
}

inline void logV(uint8_t seq, LogLevel level, const char *fmt, va_list args)
{
    va_list countArgs;
    va_copy(countArgs, args);
    int len = vsnprintf(nullptr, 0, fmt, countArgs);
    va_end(countArgs);

    if (len < 0) return;

    size_t textLen = len;
    char text[textLen + 1];

    va_list writeArgs;
    va_copy(writeArgs, args);
    vsnprintf(text, textLen + 1, fmt, writeArgs);
    va_end(writeArgs);

    size_t offset = 0;

    do
    {
        const size_t remaining = textLen - offset;
        const size_t chunkLen = remaining > PAYLOAD_LEN ? PAYLOAD_LEN : remaining;

        asciiLog(seq, level, "%.*s", (int)chunkLen, text + offset);
        offset += chunkLen;
    }
    while (offset < textLen);
}

inline void logMessage(uint8_t seq, LogLevel level, const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    logV(seq, level, fmt, args);
    va_end(args);
}

inline void logDebug(uint8_t seq, const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    logV(seq, LogLevel::DEBUG, fmt, args);
    va_end(args);
}

inline void logInfo(uint8_t seq, const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    logV(seq, LogLevel::INFO, fmt, args);
    va_end(args);
}

inline void logWarning(uint8_t seq, const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    logV(seq, LogLevel::WARNING, fmt, args);
    va_end(args);
}

inline void logError(uint8_t seq, const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    logV(seq, LogLevel::ERROR, fmt, args);
    va_end(args);
}

inline void logCritical(uint8_t seq, const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    logV(seq, LogLevel::CRITICAL, fmt, args);
    va_end(args);
}

#endif
