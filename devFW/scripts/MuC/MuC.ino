#include <Arduino.h>
#include <USBHost_t36.h>

#include "HexlinkPacketParser.h"
#include "HexlinkSerialRx.h"
#include "SerialBuffer.h"
#include "hexlink.h"

static constexpr uint8_t NUM_SLAVES = 3;
static constexpr uint8_t SOURCE_SLAVE1 = 1;
static constexpr uint8_t SOURCE_SLAVE2 = 2;
static constexpr uint8_t SOURCE_SLAVE3 = 3;
static constexpr uint8_t SOURCE_HOST = 255;
static constexpr uint32_t SLAVE_SERIAL_BAUD = 1000000;

static constexpr uint32_t TICK_US = 1000;
static constexpr uint32_t TASK_START = 250;
static constexpr uint32_t TASK_END = TICK_US - TASK_START;

constexpr size_t RX_BUFFER_SIZE = 1024; //static_assert((RX_BUFFER_SIZE & (RX_BUFFER_SIZE - 1)) == 0, "SerialBuffer size must be power-of-two");
constexpr uint8_t RX_FRAMES_PER_LOOP = 1;

static IntervalTimer timer1Khz;
static elapsedMicros sinceTick;

enum Phase : uint8_t {
    PRE,
    AWAIT,
    RUN,
    POST,
    FAULT
};

struct Runtime {
    Phase phase;
    uint32_t tick;
};

static volatile Runtime rt{PRE, 0};

USBHost myusb;
USBHub hub1(myusb);
USBSerial_BigBuffer slaveSerial1(myusb, 1);
USBSerial_BigBuffer slaveSerial2(myusb, 1);
USBSerial_BigBuffer slaveSerial3(myusb, 1);

USBSerial_BigBuffer *slaveSerial[NUM_SLAVES] = {
    &slaveSerial1,
    &slaveSerial2,
    &slaveSerial3,
};

uint8_t rxStorage[RX_BUFFER_SIZE];
uint8_t slave1RxStorage[RX_BUFFER_SIZE];
uint8_t slave2RxStorage[RX_BUFFER_SIZE];
uint8_t slave3RxStorage[RX_BUFFER_SIZE];

void onTick();
bool inWindow();
static inline bool move(Phase from, Phase to);
void criticalTasks();
void updateIdleTasks();
void updateUsbHostTasks();
void pre();
void tickTask();
void post();
void handleFault();
USBSerial_BigBuffer *slaveSerialForSource(uint8_t source);
void dispatchPacket(uint8_t source, const uint8_t *packet);
void handlePcPacket(const uint8_t *packet);
void handleSlavePacket(uint8_t source, const uint8_t *packet);
bool sendPacketToSlave(uint8_t source, const uint8_t *packet);
void broadcastPacketToSlaves(const uint8_t *packet);
void updateSlavePresence();
void processRx();
void processSlaveRx();

HexlinkSerialRx hostRx(SOURCE_HOST, rxStorage, RX_BUFFER_SIZE, dispatchPacket);
HexlinkSerialRx slave1Rx(SOURCE_SLAVE1, slave1RxStorage, RX_BUFFER_SIZE, dispatchPacket);
HexlinkSerialRx slave2Rx(SOURCE_SLAVE2, slave2RxStorage, RX_BUFFER_SIZE, dispatchPacket);
HexlinkSerialRx slave3Rx(SOURCE_SLAVE3, slave3RxStorage, RX_BUFFER_SIZE, dispatchPacket);

HexlinkSerialRx *slaveRx[NUM_SLAVES] = {
    &slave1Rx,
    &slave2Rx,
    &slave3Rx,
};

void setup()
{
    Serial.setTimeout(0);
    while (!Serial)
        yield();

    myusb.begin();
    slaveSerial1.begin(SLAVE_SERIAL_BAUD);
    slaveSerial2.begin(SLAVE_SERIAL_BAUD);
    slaveSerial3.begin(SLAVE_SERIAL_BAUD);

    pre();
    rt.phase = AWAIT;

    timer1Khz.begin(onTick, TICK_US);
}

void loop()
{
    criticalTasks();

    if (rt.phase == PRE && inWindow())
        updateIdleTasks();
}

void onTick()
{
    sinceTick = 0;
    rt.tick++;
    rt.phase = rt.phase == AWAIT ? RUN : FAULT;
}

bool inWindow()
{
    return TASK_START < sinceTick && sinceTick < TASK_END;
}

static inline bool move(Phase from, Phase to)
{
    noInterrupts();

    bool ok = rt.phase == from;
    if (ok) rt.phase = to;

    interrupts();
    return ok;
}

void criticalTasks()
{
    const Phase phase = rt.phase;

    switch (phase)
    {
    case PRE:
        if (sinceTick < TASK_END) return;

        pre();
        move(PRE, AWAIT);
        return;

    case RUN:
        if (move(RUN, POST))
            tickTask();
        return;

    case POST:
        if (move(POST, PRE))
            post();
        return;

    case FAULT:
        handleFault();
        return;

    case AWAIT:
        return;
    }
}

void updateIdleTasks()
{
    updateUsbHostTasks();
    processRx();
    processSlaveRx();
}

void updateUsbHostTasks()
{
    myusb.Task();
    updateSlavePresence();
}

void pre()
{
}

void tickTask()
{
}

void post()
{
}

void handleFault()
{
    static bool logged = false;

    if (logged)
        return;

    logged = true;
    logCritical(
        0,
        "scheduler fault phase=%u tick=%lu since_us=%lu",
        (unsigned)rt.phase,
        (unsigned long)rt.tick,
        (unsigned long)sinceTick
    );
}

USBSerial_BigBuffer *slaveSerialForSource(uint8_t source)
{
    switch (source)
    {
    case SOURCE_SLAVE1: return &slaveSerial1;
    case SOURCE_SLAVE2: return &slaveSerial2;
    case SOURCE_SLAVE3: return &slaveSerial3;
    default: return nullptr;
    }
}

void dispatchPacket(uint8_t source, const uint8_t *packet)
{
    if (source == SOURCE_HOST)
    {
        handlePcPacket(packet);
        return;
    }

    handleSlavePacket(source, packet);
}

void processRx()
{
    hostRx.process(Serial, RX_FRAMES_PER_LOOP);
}

void processSlaveRx()
{
    for (uint8_t i = 0; i < NUM_SLAVES; i++)
    {
        if (!*slaveSerial[i])
        {
            continue;
        }

        slaveRx[i]->process(*slaveSerial[i], RX_FRAMES_PER_LOOP);
    }
}

void updateSlavePresence()
{
    static bool slaveWasActive[NUM_SLAVES] = { false, false, false };

    for (uint8_t i = 0; i < NUM_SLAVES; i++)
    {
        const bool active = (bool)(*slaveSerial[i]);

        if (active == slaveWasActive[i])
        {
            continue;
        }

        slaveWasActive[i] = active;
        logInfo(0, "slave=%u %s", (unsigned)(i + 1), active ? "connected" : "disconnected");
    }
}

bool sendPacketToSlave(uint8_t source, const uint8_t *packet)
{
    USBSerial_BigBuffer *serial = slaveSerialForSource(source);

    if (serial == nullptr)
    {
        return false;
    }

    if (!*serial)
    {
        logWarning(0, "slave=%u send failed: not connected", (unsigned)source);
        return false;
    }

    if (serial->availableForWrite() < (int)PACKET_LEN)
    {
        logWarning(packet[SEQ_IDX], "slave=%u send failed: serial busy", (unsigned)source);
        return false;
    }

    const size_t written = serial->write(packet, PACKET_LEN);

    if (written != PACKET_LEN)
    {
        logWarning(packet[SEQ_IDX], "slave=%u send failed: wrote=%u", (unsigned)source, (unsigned)written);
        return false;
    }

    return true;
}

void broadcastPacketToSlaves(const uint8_t *packet)
{
    for (uint8_t source = SOURCE_SLAVE1; source <= SOURCE_SLAVE3; source++)
    {
        USBSerial_BigBuffer *serial = slaveSerialForSource(source);

        if (serial == nullptr || !*serial)
        {
            continue;
        }

        sendPacketToSlave(source, packet);
    }
}

void handlePcPacket(const uint8_t *packet)
{
    const uint8_t seq = packet[SEQ_IDX];
    const MsgId msg = (MsgId)packet[MSGID_IDX];
    const uint8_t *payload = packet + PAYLOAD_IDX;
    ParamId param;

    if (isGetParamMsg(msg))
    {
        logInfo(seq, "rx get %s", paramName(msg));
        broadcastPacketToSlaves(packet);
        return;
    }

    if (isSetParamMsg(msg))
    {
        msgParamId(msg, &param);

        if (paramIsU8(param))
        {
            logInfo(seq, "rx set %s value=%u", paramName(param), (unsigned)decodeU8(payload));
        }
        else
        {
            logInfo(seq, "rx set %s value=%.6f", paramName(param), (double)decodeF32(payload));
        }

        broadcastPacketToSlaves(packet);
        return;
    }

    switch (msg)
    {
    case MsgId::ENABLE:
    case MsgId::DISABLE:
    case MsgId::CALIBRATE:
    case MsgId::PARK:
    case MsgId::STAGE:
    case MsgId::PLAY:
    case MsgId::PAUSE:
    case MsgId::STOP:
    case MsgId::ESTOP:
    case MsgId::RESET:
    case MsgId::JOG_UP:
    case MsgId::JOG_DOWN:
        logInfo(seq, "rx cmd %s", msgName(msg));
        break;

    case MsgId::STORE:
    {
        const uint32_t row = decodeU32(payload);
        const float theta0 = decodeF32(payload + 4);
        const float theta5 = decodeF32(payload + 24);
        const float omega0 = decodeF32(payload + 28);

        logDebug(
            seq,
            "rx store row=%lu theta0=%.3f theta5=%.3f omega0=%.3f",
            (unsigned long)row,
            (double)theta0,
            (double)theta5,
            (double)omega0
        );
        break;
    }

    case MsgId::VALIDATE:
    {
        const uint32_t length = decodeU32(payload);
        const uint32_t crc0 = decodeU32(payload + 4);
        const uint32_t crc1 = decodeU32(payload + 8);
        const uint32_t crc2 = decodeU32(payload + 12);

        logInfo(
            seq,
            "rx validate length=%lu crc32=[0x%08lX,0x%08lX,0x%08lX]",
            (unsigned long)length,
            (unsigned long)crc0,
            (unsigned long)crc1,
            (unsigned long)crc2
        );
        break;
    }

    default:
        logWarning(seq, "rx unknown msgid=0x%02X", packet[MSGID_IDX]);
        break;
    }

    broadcastPacketToSlaves(packet);
}

void handleSlavePacket(uint8_t source, const uint8_t *packet)
{
    const uint8_t seq = packet[SEQ_IDX];
    const MsgId msg = (MsgId)packet[MSGID_IDX];
    const uint8_t *payload = packet + PAYLOAD_IDX;
    ParamId param;

    if (isGetParamMsg(msg))
    {
        logDebug(seq, "rx source=%u get %s", (unsigned)source, paramName(msg));
        Serial.write(packet, PACKET_LEN);
        return;
    }

    if (isSetParamMsg(msg))
    {
        msgParamId(msg, &param);

        if (paramIsU8(param))
        {
            logDebug(seq, "rx source=%u set %s value=%u", (unsigned)source, paramName(param), (unsigned)decodeU8(payload));
        }
        else
        {
            logDebug(seq, "rx source=%u set %s value=%.6f", (unsigned)source, paramName(param), (double)decodeF32(payload));
        }

        Serial.write(packet, PACKET_LEN);
        return;
    }

    if (isLogMsg(msg))
    {
        Serial.write(packet, PACKET_LEN);
        return;
    }

    switch (msg)
    {
    case MsgId::ENABLE:
    case MsgId::DISABLE:
    case MsgId::CALIBRATE:
    case MsgId::PARK:
    case MsgId::STAGE:
    case MsgId::PLAY:
    case MsgId::PAUSE:
    case MsgId::STOP:
    case MsgId::ESTOP:
    case MsgId::RESET:
    case MsgId::JOG_UP:
    case MsgId::JOG_DOWN:
        logDebug(seq, "rx source=%u cmd %s", (unsigned)source, msgName(msg));
        break;

    case MsgId::STORE:
        logDebug(seq, "rx source=%u store row=%lu", (unsigned)source, (unsigned long)decodeU32(payload));
        break;

    case MsgId::VALIDATE:
        logInfo(
            seq,
            "rx source=%u validate length=%lu crc32=[0x%08lX,0x%08lX,0x%08lX]",
            (unsigned)source,
            (unsigned long)decodeU32(payload),
            (unsigned long)decodeU32(payload + 4),
            (unsigned long)decodeU32(payload + 8),
            (unsigned long)decodeU32(payload + 12)
        );
        break;

    default:
        logWarning(seq, "rx source=%u unknown msgid=0x%02X", (unsigned)source, packet[MSGID_IDX]);
        break;
    }

    Serial.write(packet, PACKET_LEN);
}
