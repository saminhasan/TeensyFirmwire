// SuC - slave. Phase 0 skeleton.
//
// One link up to the master, one 1 kHz scheduler, two CAN motor axes. The
// axis state machine, slew generator, calibration and playback land here in
// phases 1-2; this exists so the protocol layer is compiled and linked
// against the real Teensy 4.1 Arduino core.

#include <Arduino.h>

#include "hexlink_hs.h"
#include "hexlink_rx.h"

#ifndef DEV_ID
#define DEV_ID 1
#endif

static_assert(DEV_ID >= 1 && DEV_ID <= 3, "DEV_ID must be 1, 2 or 3");

static constexpr uint8_t DEVICE_ID = DEV_ID;

// Slave N drives body axes (2N-2, 2N-1). The trajectory upload carries all
// six columns to every slave; each keeps only the pair it drives.
static constexpr uint8_t AXIS_L_IDX = DEVICE_ID * 2 - 2;
static constexpr uint8_t AXIS_R_IDX = DEVICE_ID * 2 - 1;

static constexpr uint8_t SOURCE_HOST = 255;
static constexpr uint8_t RX_FRAMES_PER_LOOP = 1;
static constexpr size_t RX_BUFFER_SIZE = 2048;

enum Phase : uint8_t
{
    PRE,
    AWAIT,
    RUN,
    POST,
    FAULT
};

struct Runtime
{
    Phase phase;
    uint32_t tick;
};

static volatile Runtime rt{PRE, 0};
static uint32_t deadlineMisses = 0;
static bool faultLatched = false;
static bool faultLogPending = false;

static IntervalTimer timer1Khz;
static elapsedMicros sinceTick;

static TxLink masterLink;

static void dispatchPacket(uint8_t source, const uint8_t *packet);

static HexlinkRx<RX_BUFFER_SIZE> hostRx(SOURCE_HOST, dispatchPacket);

static void onTick()
{
    sinceTick = 0;
    rt.tick++;
    rt.phase = rt.phase == AWAIT ? RUN : FAULT;
}

static inline bool move(Phase from, Phase to)
{
    noInterrupts();
    const bool ok = rt.phase == from;
    if (ok) rt.phase = to;
    interrupts();
    return ok;
}

static bool inWindow() { return TASK_START_US < sinceTick && sinceTick < TASK_END_US; }

static uint8_t statusFlags() { return 0; }

static void sendStatus()
{
    uint8_t payload[STATUS_LEN] = {};

    payload[STATUS_OFF_DEV] = DEVICE_ID;
    payload[STATUS_OFF_FLAGS] = statusFlags();
    encodeF32(payload + STATUS_OFF_THETA_L, 0.0f);
    encodeF32(payload + STATUS_OFF_THETA_R, 0.0f);
    encodeU32(payload + STATUS_OFF_RX_PACKETS, hostRx.rxPackets());
    encodeU32(payload + STATUS_OFF_CRC_ERRORS, hostRx.crcErrors());
    encodeU32(payload + STATUS_OFF_SEQ_GAPS, hostRx.seqGaps());
    payload[STATUS_OFF_STATE_L] = (uint8_t)AxisState::UNKNOWN;
    payload[STATUS_OFF_STATE_R] = (uint8_t)AxisState::UNKNOWN;
    encodeU32(payload + STATUS_OFF_LOG_DROPPED, masterLink.logDropped());
    encodeU32(payload + STATUS_OFF_DEADLINE_MISSES, deadlineMisses);

    masterLink.send(MsgId::STATUS, payload, sizeof(payload));
}

static void handlePacket(const uint8_t *packet)
{
    const MsgId msg = (MsgId)packet[MSGID_IDX];

    switch (msg)
    {
    case MsgId::STATUS_REQ:
        sendStatus();
        break;

    case MsgId::REBOOT:
        masterLink.log(LogLevel::CRITICAL, "dev=%u reboot", (unsigned)DEVICE_ID);
        Serial.flush();
        delay(20);
        SCB_AIRCR = 0x05FA0004;
        break;

    case MsgId::RESET:
        if (rt.phase == FAULT)
        {
            faultLatched = false;
            move(FAULT, AWAIT);
            masterLink.log(LogLevel::INFO, "dev=%u scheduler fault cleared", (unsigned)DEVICE_ID);
        }
        break;

    default:
        break;
    }
}

static void dispatchPacket(uint8_t source, const uint8_t *packet)
{
    (void)source;
    handlePacket(packet);
}

static void handleFault()
{
    if (faultLatched)
    {
        return;
    }

    faultLatched = true;
    faultLogPending = true;
    deadlineMisses++;

    // Heavy payload at high gain: never keep driving the last commanded
    // setpoint once the scheduler has missed a deadline. Axis disable lands
    // here in phase 1.
}

static void criticalTasks()
{
    switch (rt.phase)
    {
    case PRE:
        if (sinceTick < TASK_END_US) return;
        move(PRE, AWAIT);
        return;

    case RUN:
        move(RUN, POST);
        return;

    case POST:
        move(POST, PRE);
        return;

    case FAULT:
        handleFault();
        return;

    case AWAIT:
        return;
    }
}

void setup()
{
    Serial.setTimeout(0);
    while (!Serial)
    {
        yield();
    }

    masterLink.attach(&Serial);

    rt.phase = AWAIT;
    timer1Khz.begin(onTick, TICK_US);

    // One-shot boot snapshot. After this, STATUS only goes out on a flags
    // change or a STATUS_REQ - nothing on this link is periodic except
    // FEEDBACK, and that only while playing.
    sendStatus();
    masterLink.log(LogLevel::INFO, "dev=%u up, axes %u/%u", (unsigned)DEVICE_ID,
                   (unsigned)AXIS_L_IDX, (unsigned)AXIS_R_IDX);
}

void loop()
{
    criticalTasks();

    if (faultLogPending)
    {
        faultLogPending = false;
        masterLink.log(LogLevel::CRITICAL, "dev=%u scheduler fault tick=%lu since_us=%lu",
                       (unsigned)DEVICE_ID, (unsigned long)rt.tick, (unsigned long)sinceTick);
    }

    if ((rt.phase == PRE && inWindow()) || rt.phase == FAULT)
    {
        hostRx.process(Serial, RX_FRAMES_PER_LOOP);
    }
}
