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

// Calibration sync: same "hold whoever's ahead" barrier SuC.ino runs across
// its own 2 axes, run here across the 3 slaves instead. slaveCalPhase[]/
// slaveCalPhaseKnown[] are what each slave last reported via CAL_STATUS;
// slaveCalGateHeld[] is what we last told it via CAL_GATE (only resent on
// change, not spammed).
static bool calSyncActive = false;
static CalPhase slaveCalPhase[NUM_SLAVES];
static bool slaveCalPhaseKnown[NUM_SLAVES] = { false, false, false };
static bool slaveCalGateHeld[NUM_SLAVES] = { false, false, false };

// Playback sync: master is the sole clock authority for row index, broadcast
// every control tick via PLAY_IDX. trajectoryRows is observed in passing
// from STORE/VALIDATE traffic already being relayed - master never stores
// the trajectory itself, just needs the row count for wraparound.
static bool playbackActive = false;
static uint32_t masterPlayIdx = 0;
static uint32_t trajectoryRows = 0;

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
void sendCalGate(uint8_t source, bool hold);
void updateCalibrationBarrier();
void broadcastPlayIdx();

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
    if (!playbackActive || trajectoryRows == 0)
        return;

    broadcastPlayIdx();

    masterPlayIdx++;
    if (masterPlayIdx >= trajectoryRows)
        masterPlayIdx = 0;
}

void broadcastPlayIdx()
{
    uint8_t payload[4];
    encodeU32(payload, masterPlayIdx);

    uint8_t packet[PACKET_LEN];
    buildPacket64(packet, 0, MsgId::PLAY_IDX, payload, sizeof(payload));
    broadcastPacketToSlaves(packet);
}

void sendCalGate(uint8_t source, bool hold)
{
    const uint8_t slaveIdx = source - SOURCE_SLAVE1;
    if (slaveIdx >= NUM_SLAVES)
        return;

    slaveCalGateHeld[slaveIdx] = hold;

    uint8_t payload[1] = { hold ? CAL_GATE_HOLD : CAL_GATE_PROCEED };
    uint8_t packet[PACKET_LEN];
    buildPacket64(packet, 0, MsgId::CAL_GATE, payload, sizeof(payload));
    sendPacketToSlave(source, packet);
}

// Recomputes the barrier every time any slave's CAL_STATUS changes: find the
// slowest known slave, hold anyone ahead of it, release anyone at/behind it.
// Same algorithm SuC.ino runs over its own 2 axes, just over 3 slaves.
void updateCalibrationBarrier()
{
    bool anyKnown = false;
    CalPhase minPhase = CalPhase::DONE;

    for (uint8_t i = 0; i < NUM_SLAVES; i++)
    {
        if (!slaveCalPhaseKnown[i])
            continue;

        if (!anyKnown || (uint8_t)slaveCalPhase[i] < (uint8_t)minPhase)
        {
            minPhase = slaveCalPhase[i];
        }

        anyKnown = true;
    }

    if (!anyKnown)
        return;

    if (minPhase == CalPhase::FAILED)
    {
        for (uint8_t i = 0; i < NUM_SLAVES; i++)
        {
            sendCalGate(SOURCE_SLAVE1 + i, true);
        }

        calSyncActive = false;
        logError(0, "calibration failed on at least one slave - holding all");
        return;
    }

    for (uint8_t i = 0; i < NUM_SLAVES; i++)
    {
        if (!slaveCalPhaseKnown[i])
            continue;

        const bool shouldHold = (uint8_t)slaveCalPhase[i] > (uint8_t)minPhase;

        if (shouldHold != slaveCalGateHeld[i])
        {
            sendCalGate(SOURCE_SLAVE1 + i, shouldHold);
        }
    }

    if (calSyncActive && minPhase == CalPhase::DONE)
    {
        bool allDone = true;

        for (uint8_t i = 0; i < NUM_SLAVES; i++)
        {
            if (!slaveCalPhaseKnown[i] || slaveCalPhase[i] != CalPhase::DONE)
            {
                allDone = false;
                break;
            }
        }

        if (allDone)
        {
            calSyncActive = false;
            logInfo(0, "calibration complete on all %u slaves", (unsigned)NUM_SLAVES);
        }
    }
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
    case MsgId::PARK:
    case MsgId::ESTOP:
    case MsgId::RESET:
    case MsgId::JOG_UP:
    case MsgId::JOG_DOWN:
        logInfo(seq, "rx cmd %s", msgName(msg));
        break;

    case MsgId::CALIBRATE:
        calSyncActive = true;

        for (uint8_t i = 0; i < NUM_SLAVES; i++)
        {
            slaveCalPhaseKnown[i] = false;
            slaveCalGateHeld[i] = false;
        }

        logInfo(seq, "rx cmd %s starting sync across %u slaves", msgName(msg), (unsigned)NUM_SLAVES);
        break;

    case MsgId::STAGE:
        masterPlayIdx = 0;
        logInfo(seq, "rx cmd %s idx reset", msgName(msg));
        break;

    case MsgId::PLAY:
        if (trajectoryRows == 0)
        {
            playbackActive = false;
            logError(seq, "rx cmd %s refused - no trajectory observed", msgName(msg));
        }
        else
        {
            playbackActive = true;
            logInfo(seq, "rx cmd %s idx=%lu trajectoryRows=%lu", msgName(msg), (unsigned long)masterPlayIdx, (unsigned long)trajectoryRows);
        }
        break;

    case MsgId::PAUSE:
        playbackActive = false;
        logInfo(seq, "rx cmd %s idx=%lu", msgName(msg), (unsigned long)masterPlayIdx);
        break;

    case MsgId::STOP:
        playbackActive = false;
        masterPlayIdx = 0;
        logInfo(seq, "rx cmd %s idx reset", msgName(msg));
        break;

    case MsgId::STORE:
    {
        const uint32_t row = decodeU32(payload);
        const float theta0 = decodeF32(payload + 4);
        const float theta5 = decodeF32(payload + 24);
        const float omega0 = decodeF32(payload + 28);

        if (row == 0)
        {
            trajectoryRows = 0;
            playbackActive = false; // fresh upload invalidates in-flight playback, same as SuC.ino
        }

        if (row + 1 > trajectoryRows)
        {
            trajectoryRows = row + 1;
        }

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

    case MsgId::CAL_STATUS:
    {
        const uint8_t slaveIdx = source - SOURCE_SLAVE1;

        if (slaveIdx < NUM_SLAVES)
        {
            slaveCalPhase[slaveIdx] = (CalPhase)decodeU8(payload);
            slaveCalPhaseKnown[slaveIdx] = true;
            logDebug(seq, "rx source=%u cal_status phase=%u", (unsigned)source, (unsigned)slaveCalPhase[slaveIdx]);
            updateCalibrationBarrier();
        }

        // The raw packet doesn't say which slave sent it - rebuild with the
        // source prefixed before forwarding to the PC (see CAL_STATUS_PC_PAYLOAD_LEN).
        uint8_t outPayload[CAL_STATUS_PC_PAYLOAD_LEN] = { source, decodeU8(payload) };
        uint8_t outPacket[PACKET_LEN];
        buildPacket64(outPacket, seq, MsgId::CAL_STATUS, outPayload, sizeof(outPayload));
        Serial.write(outPacket, PACKET_LEN);
        return;
    }

    case MsgId::STATUS:
    {
        // Same reason as CAL_STATUS above - prefix with source slave.
        uint8_t outPayload[STATUS_PC_PAYLOAD_LEN];
        outPayload[0] = source;
        memcpy(outPayload + 1, payload, STATUS_PAYLOAD_LEN);

        uint8_t outPacket[PACKET_LEN];
        buildPacket64(outPacket, seq, MsgId::STATUS, outPayload, sizeof(outPayload));
        Serial.write(outPacket, PACKET_LEN);
        return;
    }

    default:
        logWarning(seq, "rx source=%u unknown msgid=0x%02X", (unsigned)source, packet[MSGID_IDX]);
        break;
    }

    Serial.write(packet, PACKET_LEN);
}
