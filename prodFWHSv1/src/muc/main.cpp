// MuC - master. Phase 0 skeleton.
//
// Owns the four links it terminates (PC over USB CDC, three slaves over USB
// host) and the 1 kHz scheduler shell. Barriers, gates, playback clock and
// upload flow control land here in phase 3; for now this exists so the
// protocol layer is compiled and linked against the real Teensy 4.1 Arduino
// core rather than trusted to review.

#include <Arduino.h>
#include <USBHost_t36.h>

#include "hexlink_hs.h"
#include "hexlink_rx.h"

static constexpr uint8_t NUM_SLAVES = 3;
static constexpr uint8_t SOURCE_SLAVE1 = 1;
static constexpr uint8_t SOURCE_HOST = 255;
static constexpr uint32_t SLAVE_SERIAL_BAUD = 1000000;
static constexpr uint8_t RX_FRAMES_PER_LOOP = 1;
static constexpr size_t RX_BUFFER_SIZE = 1024;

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
static bool faultLogged = false;

static IntervalTimer timer1Khz;
static elapsedMicros sinceTick;

USBHost usbHost;
USBHub hub1(usbHost);
USBSerial_BigBuffer slaveSerial1(usbHost, 1);
USBSerial_BigBuffer slaveSerial2(usbHost, 1);
USBSerial_BigBuffer slaveSerial3(usbHost, 1);

static USBSerial_BigBuffer *slaveSerial[NUM_SLAVES] = {&slaveSerial1, &slaveSerial2, &slaveSerial3};

// One TxLink per destination. This is the invariant the whole protocol rests
// on: four independent sequence counters, so a gap on any link means a real
// lost packet rather than traffic bound elsewhere.
static TxLink pcLink;
static TxLink slaveLink[NUM_SLAVES];

static void dispatchPacket(uint8_t source, const uint8_t *packet);

static HexlinkRx<RX_BUFFER_SIZE> hostRx(SOURCE_HOST, dispatchPacket);
static HexlinkRx<RX_BUFFER_SIZE> slaveRx1(SOURCE_SLAVE1 + 0, dispatchPacket);
static HexlinkRx<RX_BUFFER_SIZE> slaveRx2(SOURCE_SLAVE1 + 1, dispatchPacket);
static HexlinkRx<RX_BUFFER_SIZE> slaveRx3(SOURCE_SLAVE1 + 2, dispatchPacket);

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

// Master's own view of every link it terminates. A slave's clean transmit
// cannot observe corruption that only appears on the master's receive side,
// which is why this is a separate message from each slave's STATUS.
static void sendLinkStats()
{
    uint8_t payload[LINK_STATS_LEN];
    const uint32_t stats[LINK_STATS_NUM_LINKS][3] = {
        {hostRx.rxPackets(), hostRx.crcErrors(), hostRx.seqGaps()},
        {slaveRx1.rxPackets(), slaveRx1.crcErrors(), slaveRx1.seqGaps()},
        {slaveRx2.rxPackets(), slaveRx2.crcErrors(), slaveRx2.seqGaps()},
        {slaveRx3.rxPackets(), slaveRx3.crcErrors(), slaveRx3.seqGaps()},
    };

    for (size_t i = 0; i < LINK_STATS_NUM_LINKS; i++)
    {
        uint8_t *out = payload + i * LINK_STATS_BYTES_PER_LINK;
        encodeU32(out + 0, stats[i][0]);
        encodeU32(out + 4, stats[i][1]);
        encodeU32(out + 8, stats[i][2]);
    }

    pcLink.send(MsgId::LINK_STATS, payload, sizeof(payload));
}

// Rebuild rather than pass through: forwarding the originator's bytes would
// put a second sequence counter on this link and destroy gap detection.
static void relayToSlaves(const uint8_t *packet)
{
    for (uint8_t i = 0; i < NUM_SLAVES; i++)
    {
        if (*slaveSerial[i])
        {
            slaveLink[i].forward(packet);
        }
    }
}

static void handlePcPacket(const uint8_t *packet)
{
    const MsgId msg = (MsgId)packet[MSGID_IDX];

    if (msg == MsgId::STATUS_REQ)
    {
        // Deliberately unlogged: this is the PC's periodic poll and must not
        // generate log traffic of its own.
        sendLinkStats();
    }

    relayToSlaves(packet);
}

static void handleSlavePacket(uint8_t source, const uint8_t *packet)
{
    (void)source;
    pcLink.forward(packet);
}

static void dispatchPacket(uint8_t source, const uint8_t *packet)
{
    if (source == SOURCE_HOST)
    {
        handlePcPacket(packet);
        return;
    }

    handleSlavePacket(source, packet);
}

static void serviceLinks()
{
    usbHost.Task();

    hostRx.process(Serial, RX_FRAMES_PER_LOOP);

    if (slaveSerial1) slaveRx1.process(slaveSerial1, RX_FRAMES_PER_LOOP);
    if (slaveSerial2) slaveRx2.process(slaveSerial2, RX_FRAMES_PER_LOOP);
    if (slaveSerial3) slaveRx3.process(slaveSerial3, RX_FRAMES_PER_LOOP);
}

static void handleFault()
{
    if (faultLogged)
    {
        return;
    }

    faultLogged = true;
    deadlineMisses++;
    pcLink.log(LogLevel::CRITICAL, "muc scheduler fault tick=%lu since_us=%lu",
               (unsigned long)rt.tick, (unsigned long)sinceTick);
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

    pcLink.attach(&Serial);

    usbHost.begin();
    slaveSerial1.begin(SLAVE_SERIAL_BAUD);
    slaveSerial2.begin(SLAVE_SERIAL_BAUD);
    slaveSerial3.begin(SLAVE_SERIAL_BAUD);

    slaveLink[0].attach(&slaveSerial1);
    slaveLink[1].attach(&slaveSerial2);
    slaveLink[2].attach(&slaveSerial3);

    rt.phase = AWAIT;
    timer1Khz.begin(onTick, TICK_US);

    pcLink.log(LogLevel::INFO, "muc up, %u slave links", (unsigned)NUM_SLAVES);
}

void loop()
{
    criticalTasks();

    // A faulted master must stay reachable so RESET and REBOOT can still
    // arrive; going deaf until power cycle is not an acceptable failure mode.
    if ((rt.phase == PRE && inWindow()) || rt.phase == FAULT)
    {
        serviceLinks();
    }
}
