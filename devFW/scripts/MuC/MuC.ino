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
static constexpr uint32_t TASK_START = 150;
static constexpr uint32_t TASK_END = TICK_US - TASK_START;

// Upload flow control: next contiguous trajectory row expected from the PC.
// Acks only advance through rows relayed to ALL 3 slaves in order, so an ack
// never claims a row any slave might have missed - the PC resends unacked
// rows on timeout (rows are idempotent, index travels in the payload).
static uint32_t storeNextRow = 0;

// Master scheduler-fault latch mirror of SuC's - lets RESET clear a master
// fault instead of the master staying dead until power cycle.
static bool faultLogged = false;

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

// Every packet master originates uses this - including PC commands it's
// relaying to the slaves. Relayed packets get rebuilt (same msgid/payload,
// new seq+CRC) rather than forwarded as raw PC bytes, otherwise PC's own
// counter and master's own PLAY_IDX/CAL_GATE traffic would interleave on
// each slave's incoming stream the exact same way STATUS did on the way up -
// see the txSeq comment in SuC.ino for the full reasoning.
static uint8_t txSeq = 0;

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
bool broadcastPacketToSlaves(const uint8_t *packet);
bool relayToSlaves(MsgId msg, const uint8_t *payload);
void sendStoreAck(uint32_t row);
void trackStoreRelay(uint32_t row, bool relayed);
void updateSlavePresence();
void processRx();
void processSlaveRx();
void sendCalGate(uint8_t source, bool hold);
void updateCalibrationBarrier();
void broadcastPlayIdx();
void sendLinkStats();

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
    else if (rt.phase == FAULT)
    {
        // A faulted master must stay reachable - keep servicing the PC and
        // slave links so RESET (fault clear) and REBOOT can still arrive.
        // Without this the master is dead until power cycle, and the PC's
        // blocking write eventually times out mid-command.
        updateIdleTasks();
    }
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

// Master's own view of all 4 links it terminates - a slave's clean transmit
// can't see corruption that only shows up on the master's receive side, so
// this rides alongside (not folded into) the per-slave STATUS telemetry.
// Reply to STATUS_REQ only, never periodic - the PC decides when it wants
// link diagnostics.
void sendLinkStats()
{
    uint8_t payload[LINK_STATS_PAYLOAD_LEN];
    HexlinkSerialRx *links[LINK_STATS_NUM_LINKS] = { &hostRx, &slave1Rx, &slave2Rx, &slave3Rx };

    for (uint8_t i = 0; i < LINK_STATS_NUM_LINKS; i++)
    {
        uint8_t *out = payload + i * LINK_STATS_BYTES_PER_LINK;
        encodeU32(out + 0, links[i]->rxPackets());
        encodeU32(out + 4, links[i]->crcErrors());
        encodeU32(out + 8, links[i]->seqGaps());
    }

    uint8_t packet[PACKET_LEN];
    buildPacket64(packet, txSeq++, MsgId::LINK_STATS, payload, LINK_STATS_PAYLOAD_LEN);
    Serial.write(packet, PACKET_LEN);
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
    buildPacket64(packet, txSeq++, MsgId::PLAY_IDX, payload, sizeof(payload));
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
    buildPacket64(packet, txSeq++, MsgId::CAL_GATE, payload, sizeof(payload));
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
        logError(txSeq++, "calibration failed on at least one slave - holding all");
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
            logInfo(txSeq++, "calibration complete on all %u slaves", (unsigned)NUM_SLAVES);
        }
    }
}

void post()
{
}

void handleFault()
{
    if (faultLogged)
        return;

    faultLogged = true;
    logCritical(
        txSeq++,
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
        logInfo(txSeq++, "slave=%u %s", (unsigned)(i + 1), active ? "connected" : "disconnected");
    }
}

// No logging on failure - a congested link must never be answered with more
// packets (that feedback loop is what caused the 2026-07 scheduler fault).
// Callers get the bool; disconnects are already evented by
// updateSlavePresence(), and upload flow control turns a failed STORE relay
// into a withheld ack instead of a warning.
bool sendPacketToSlave(uint8_t source, const uint8_t *packet)
{
    USBSerial_BigBuffer *serial = slaveSerialForSource(source);

    if (serial == nullptr || !*serial)
    {
        return false;
    }

    if (serial->availableForWrite() < (int)PACKET_LEN)
    {
        return false;
    }

    return serial->write(packet, PACKET_LEN) == PACKET_LEN;
}

// True only if the packet reached all 3 slaves - a partial rig never counts
// as delivered.
bool broadcastPacketToSlaves(const uint8_t *packet)
{
    bool allOk = true;

    for (uint8_t source = SOURCE_SLAVE1; source <= SOURCE_SLAVE3; source++)
    {
        if (!sendPacketToSlave(source, packet))
        {
            allOk = false;
        }
    }

    return allOk;
}

// Rebuilds a PC command with master's own txSeq before broadcasting - never
// forwards the PC's raw packet bytes. See the txSeq comment above for why.
bool relayToSlaves(MsgId msg, const uint8_t *payload)
{
    uint8_t outPacket[PACKET_LEN];
    buildPacket64(outPacket, txSeq++, msg, payload, PAYLOAD_LEN);
    return broadcastPacketToSlaves(outPacket);
}

void sendStoreAck(uint32_t row)
{
    uint8_t payload[4];
    encodeU32(payload, row);

    uint8_t packet[PACKET_LEN];
    buildPacket64(packet, txSeq++, MsgId::STORE_ACK, payload, sizeof(payload));
    Serial.write(packet, PACKET_LEN);
}

// Advances the contiguous-row watermark and acks the PC every
// STORE_ACK_EVERY rows. A failed or out-of-order relay simply doesn't
// advance - the PC's window stalls, times out, and resends from the last
// acked row. No warning traffic either way.
void trackStoreRelay(uint32_t row, bool relayed)
{
    if (row == 0)
    {
        storeNextRow = 0;
    }

    if (!relayed || row != storeNextRow)
    {
        return;
    }

    storeNextRow = row + 1;

    if (row == 0 || storeNextRow % STORE_ACK_EVERY == 0)
    {
        sendStoreAck(row);
    }
}

void handlePcPacket(const uint8_t *packet)
{
    const MsgId msg = (MsgId)packet[MSGID_IDX];
    const uint8_t *payload = packet + PAYLOAD_IDX;
    ParamId param;

    if (isGetParamMsg(msg))
    {
        logInfo(txSeq++, "rx get %s", paramName(msg));
        relayToSlaves(msg, payload);
        return;
    }

    if (isSetParamMsg(msg))
    {
        msgParamId(msg, &param);

        if (paramIsU8(param))
        {
            logInfo(txSeq++, "rx set %s value=%u", paramName(param), (unsigned)decodeU8(payload));
        }
        else
        {
            logInfo(txSeq++, "rx set %s value=%.6f", paramName(param), (double)decodeF32(payload));
        }

        relayToSlaves(msg, payload);
        return;
    }

    switch (msg)
    {
    case MsgId::ENABLE:
    case MsgId::DISABLE:
    case MsgId::PARK:
    case MsgId::ESTOP:
    case MsgId::JOG_UP:
    case MsgId::JOG_DOWN:
        logInfo(txSeq++, "rx cmd %s", msgName(msg));
        break;

    case MsgId::RESET:
        // Clears the master's own scheduler fault too (same as each slave
        // does for itself) - otherwise a faulted master stays faulted forever
        // while dutifully relaying RESET to everyone else.
        if (rt.phase == FAULT)
        {
            faultLogged = false;
            move(FAULT, AWAIT);
            logInfo(txSeq++, "rx cmd %s master scheduler fault cleared", msgName(msg));
        }
        else
        {
            logInfo(txSeq++, "rx cmd %s", msgName(msg));
        }
        break;

    case MsgId::STATUS_REQ:
        // Master answers with its link view; the relay below makes each
        // slave answer with its STATUS. Deliberately unlogged - this is the
        // PC's periodic poll and must not generate log traffic.
        sendLinkStats();
        break;

    case MsgId::REBOOT:
        // Platform-wide reboot: broadcast to all 3 slaves first (they disable
        // axes and reset themselves), then reboot the master too. No per-
        // device addressing exists in this protocol, so REBOOT always applies
        // to the whole rig, same as every other command.
        logCritical(txSeq++, "rx cmd %s - broadcasting then rebooting master", msgName(msg));
        relayToSlaves(msg, payload);
        Serial.flush();
        delay(20);
        SCB_AIRCR = 0x05FA0004;
        return;

    case MsgId::CALIBRATE:
        calSyncActive = true;

        for (uint8_t i = 0; i < NUM_SLAVES; i++)
        {
            slaveCalPhaseKnown[i] = false;
            slaveCalGateHeld[i] = false;
        }

        logInfo(txSeq++, "rx cmd %s starting sync across %u slaves", msgName(msg), (unsigned)NUM_SLAVES);
        break;

    case MsgId::STAGE:
        masterPlayIdx = 0;
        logInfo(txSeq++, "rx cmd %s idx reset", msgName(msg));
        break;

    case MsgId::PLAY:
        if (trajectoryRows == 0)
        {
            playbackActive = false;
            logError(txSeq++, "rx cmd %s refused - no trajectory observed", msgName(msg));
        }
        else
        {
            playbackActive = true;
            logInfo(txSeq++, "rx cmd %s idx=%lu trajectoryRows=%lu", msgName(msg), (unsigned long)masterPlayIdx, (unsigned long)trajectoryRows);
        }
        break;

    case MsgId::PAUSE:
        playbackActive = false;
        logInfo(txSeq++, "rx cmd %s idx=%lu", msgName(msg), (unsigned long)masterPlayIdx);
        break;

    case MsgId::STOP:
        playbackActive = false;
        masterPlayIdx = 0;
        logInfo(txSeq++, "rx cmd %s idx reset", msgName(msg));
        break;

    case MsgId::STORE:
    {
        // No per-row logging - see trackStoreRelay() for how upload progress
        // is communicated (acks, not logs).
        const uint32_t row = decodeU32(payload);

        if (row == 0)
        {
            trajectoryRows = 0;
            playbackActive = false; // fresh upload invalidates in-flight playback, same as SuC.ino
            logInfo(txSeq++, "upload starting");
        }

        if (row + 1 > trajectoryRows)
        {
            trajectoryRows = row + 1;
        }

        break;
    }

    case MsgId::VALIDATE:
    {
        const uint32_t length = decodeU32(payload);
        const uint32_t crc0 = decodeU32(payload + 4);
        const uint32_t crc1 = decodeU32(payload + 8);
        const uint32_t crc2 = decodeU32(payload + 12);

        logInfo(
            txSeq++,
            "rx validate length=%lu crc32=[0x%08lX,0x%08lX,0x%08lX]",
            (unsigned long)length,
            (unsigned long)crc0,
            (unsigned long)crc1,
            (unsigned long)crc2
        );
        break;
    }

    default:
        logWarning(txSeq++, "rx unknown msgid=0x%02X", packet[MSGID_IDX]);
        break;
    }

    const bool relayed = relayToSlaves(msg, payload);

    if (msg == MsgId::STORE)
    {
        trackStoreRelay(decodeU32(payload), relayed);
    }
    else if (msg == MsgId::VALIDATE && storeNextRow > 0)
    {
        // Flush the final partial window so the PC isn't left waiting for an
        // ack that the STORE_ACK_EVERY cadence would never send.
        sendStoreAck(storeNextRow - 1);
    }
}

void handleSlavePacket(uint8_t source, const uint8_t *packet)
{
    const MsgId msg = (MsgId)packet[MSGID_IDX];
    const uint8_t *payload = packet + PAYLOAD_IDX;
    ParamId param;

    if (isGetParamMsg(msg))
    {
        logDebug(txSeq++, "rx source=%u get %s", (unsigned)source, paramName(msg));
        Serial.write(packet, PACKET_LEN);
        return;
    }

    if (isSetParamMsg(msg))
    {
        msgParamId(msg, &param);

        if (paramIsU8(param))
        {
            logDebug(txSeq++, "rx source=%u set %s value=%u", (unsigned)source, paramName(param), (unsigned)decodeU8(payload));
        }
        else
        {
            logDebug(txSeq++, "rx source=%u set %s value=%.6f", (unsigned)source, paramName(param), (double)decodeF32(payload));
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
        logDebug(txSeq++, "rx source=%u cmd %s", (unsigned)source, msgName(msg));
        break;

    case MsgId::STORE:
        logDebug(txSeq++, "rx source=%u store row=%lu", (unsigned)source, (unsigned long)decodeU32(payload));
        break;

    case MsgId::VALIDATE:
        logInfo(
            txSeq++,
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
            logDebug(txSeq++, "rx source=%u cal_status phase=%u", (unsigned)source, (unsigned)slaveCalPhase[slaveIdx]);
            updateCalibrationBarrier();
        }

        // The raw packet doesn't say which slave sent it - rebuild with the
        // source prefixed before forwarding to the PC (see CAL_STATUS_PC_PAYLOAD_LEN).
        uint8_t outPayload[CAL_STATUS_PC_PAYLOAD_LEN] = { source, decodeU8(payload) };
        uint8_t outPacket[PACKET_LEN];
        buildPacket64(outPacket, txSeq++, MsgId::CAL_STATUS, outPayload, sizeof(outPayload));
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
        buildPacket64(outPacket, txSeq++, MsgId::STATUS, outPayload, sizeof(outPayload));
        Serial.write(outPacket, PACKET_LEN);
        return;
    }

    case MsgId::FEEDBACK:
    {
        // The u/y stream - source-prefixed like STATUS, forwarded silently
        // (100Hz per enabled slave; logging it would triple its footprint).
        uint8_t outPayload[FEEDBACK_PC_PAYLOAD_LEN];
        outPayload[0] = source;
        memcpy(outPayload + 1, payload, FEEDBACK_PAYLOAD_LEN);

        uint8_t outPacket[PACKET_LEN];
        buildPacket64(outPacket, txSeq++, MsgId::FEEDBACK, outPayload, sizeof(outPayload));
        Serial.write(outPacket, PACKET_LEN);
        return;
    }

    default:
        logWarning(txSeq++, "rx source=%u unknown msgid=0x%02X", (unsigned)source, packet[MSGID_IDX]);
        break;
    }

    Serial.write(packet, PACKET_LEN);
}
