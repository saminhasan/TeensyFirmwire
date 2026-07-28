#include <Arduino.h>

#include "hexlink.h"
#include "HexlinkPacketParser.h"
#include "HexlinkSerialRx.h"
#include "motorAxis.h"

// Per-board identity - MUST differ on each of the 3 slaves. It selects which
// pair of the 6 trajectory columns this board stores and drives (AXIS_L_IDX/
// AXIS_R_IDX) and which pair CRC it validates against.
//
// The master does NOT use this to label a slave: its "slave 1/2/3" comes from
// which USB port the board enumerated on. So two boards sharing a DEV_ID does
// not show up as a duplicate anywhere - it shows up as a board quietly driving
// another leg's trajectory. Hence the warning rather than a silent default.
#define DEV_ID 1
#ifndef DEV_ID
#warning "DEV_ID not set by the build - defaulting to 3. Each slave must be flashed with its own DEV_ID (1, 2 or 3)."
#define DEV_ID 3
#endif

static_assert(DEV_ID >= 1 && DEV_ID <= 3, "DEV_ID must be 1, 2, or 3");

static constexpr uint8_t DEVICE_ID = DEV_ID;
static constexpr uint8_t AXIS_L_IDX = DEVICE_ID * 2 - 2;
static constexpr uint8_t AXIS_R_IDX = DEVICE_ID * 2 - 1;

static constexpr uint32_t TICK_US = 1000;
static constexpr uint32_t TASK_START = 150;
static constexpr uint32_t TASK_END = TICK_US - TASK_START;

static constexpr uint8_t RX_FRAMES_PER_LOOP = 1;
static constexpr uint8_t SOURCE_HOST = 255;
static constexpr size_t SERIAL_RX_BUFFER_SIZE = 2048;
static constexpr size_t PAIR_CRC_PAYLOAD_LEN = 4 + 4 * sizeof(float);
static constexpr float DEG_TO_RAD_F = 0.017453292519943295f;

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

struct Params {
    float jogStep = 0.0f;
    float theta = 0.0f;
    float kp = 100.0f;
    float kd = 1.0f;
    float kv = 1.0f;
    float fc = 100.0f;
    float playhead = 0.0f;
    uint8_t controller = 1;
    uint8_t calibrationLevel = 0;
    uint32_t setMask = 0;
};

struct TrajectorySample {
    float theta[2];
    float omega[2];
};

static constexpr size_t TRAJECTORY_RAM2_BYTES = 372ul * 1024ul;
static constexpr size_t TRAJECTORY_CAPACITY_ROWS = TRAJECTORY_RAM2_BYTES / sizeof(TrajectorySample);
static_assert(TRAJECTORY_CAPACITY_ROWS > 0, "trajectory capacity must be nonzero");

static volatile Runtime rt{PRE, 0};
static Params params;
DMAMEM static TrajectorySample trajectory[TRAJECTORY_CAPACITY_ROWS];
static uint32_t trajectoryRows = 0;
static uint32_t trajectoryDropped = 0;
static uint32_t trajectoryStoreCount = 0;
static uint32_t trajectoryPairCrc32 = 0;
static bool trajectoryOverflow = false;

static bool faultLatched = false;
static bool faultLogPending = false;
static uint32_t faultTick = 0;
static uint32_t faultSinceUs = 0;

static bool calibrationActive = false;

// Set by the master via CAL_GATE, so it can hold this slave's calibration at
// its current phase until the other 2 slaves catch up - same "hold the
// leader" idea as the intra-slave L/R barrier below, one level up.
static bool calGateHeld = false;

static bool playbackActive = false;
static uint32_t playheadIndex = 0;

// Placeholder - not yet consulted anywhere, still deciding what it should
// gate. ESTOP itself just disables both axes regardless.
static bool estopActive = false;

static constexpr float PARK_THETA_DEG = -60.0f;

// Telemetry is event-driven, never periodic: STATUS goes out once at boot,
// whenever its flags byte changes, and on STATUS_REQ. The only stream is
// FEEDBACK (u/y per axis) at FEEDBACK_INTERVAL_MS, and only while an axis
// is enabled - an idle system produces zero packets.
static uint32_t lastFeedbackMs = 0;
static uint8_t lastSentStatusFlags = 0xFF; // impossible flags value = "never sent"

// Every outgoing packet uses this - not an echo of whatever request
// triggered it. Real per-device monotonic counter, so the master's
// HexlinkPacketParser gap-tracking (built for one continuous stream per
// source) is actually correct instead of tripping every time a log/response
// packet interleaves with the STATUS heartbeat. Trade-off: a log line no
// longer shares its wire seq with the PC command that caused it - the
// session recorder's timestamps are the correlation mechanism now instead.
static uint8_t txSeq = 0;

// Locked the first time this boot successfully ENABLEs - controller mode
// must stay coherent for the whole session, no switching control interface
// mid-operation. Only a reboot clears this.
static bool controllerLocked = false;

uint8_t serialRxStorage[SERIAL_RX_BUFFER_SIZE];

void onTick();
bool inWindow();
static inline bool move(Phase from, Phase to);
void criticalTasks();
void updateIdleTasks();
void updateSerialTasks();
void pre();
void tickTask();
void calibrationTick();
void playbackTick();
void applyTrajectoryRow(uint32_t row);
void applyBodyTheta(float thetaDeg);
void reportCalStatus(MotorAxis::CalPhase phase);
uint8_t statusFlags();
void sendStatus();
void maybeSendStatusOnChange();
void sendFeedback();
void maybeSendFeedback();
void updateTelemetry();
void post();
void handleFault();
void dispatchPacket(uint8_t source, const uint8_t *packet);
void handlePacket(const uint8_t *packet);
uint32_t paramMask(ParamId param);
void cacheParam(ParamId param, const uint8_t *payload);
void logParam(ParamId param);
void sendU32Param(MsgId msg, uint32_t value);
bool storeTrajectoryRow(const uint8_t *payload);
void resetTrajectoryUpload();
uint32_t crc32Update(uint32_t crc, const uint8_t *data, size_t len);
void validateTrajectory(const uint8_t *payload);

HexlinkSerialRx hostRx(SOURCE_HOST, serialRxStorage, SERIAL_RX_BUFFER_SIZE, dispatchPacket);


// // CAN0 / CAN1 setup
FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> CanL;
FlexCAN_T4<CAN2, RX_SIZE_256, TX_SIZE_16> CanR;


void sendCanL(const CAN_message_t &msg)
{
    CanL.write(msg);
}

void sendCanR(const CAN_message_t &msg)
{
    CanR.write(msg);
}
MotorAxis axisL(1, -1, 38, sendCanL);
MotorAxis axisR(2, 1, 2, sendCanR);


void receiveCanL(const CAN_message_t &msg)
{
    axisL.parse(msg);
}


void receiveCanR(const CAN_message_t &msg)
{
    axisR.parse(msg);
}

void setup()
{
    Serial.setTimeout(0);
    while(!Serial)
        yield();
    CanL.begin();
    CanL.setBaudRate(500000);
    CanL.setMaxMB(16);
    CanL.enableFIFO();
    CanL.enableFIFOInterrupt();

    CanR.begin();
    CanR.setBaudRate(500000);
    CanR.setMaxMB(16);
    CanR.enableFIFO();
    CanR.enableFIFOInterrupt();

    const bool axisLReady = axisL.init();
    const bool axisRReady = axisR.init();


    if (!axisLReady)
        logError(txSeq++, "dev=%u axisL shaft angle unknown at boot, enable refused until confirmed", (unsigned)DEVICE_ID);

    if (!axisRReady)
        logError(txSeq++, "dev=%u axisR shaft angle unknown at boot, enable refused until confirmed", (unsigned)DEVICE_ID);

    pre();
    rt.phase = AWAIT;
    timer1Khz.begin(onTick, TICK_US);

    // One-shot boot snapshot - after this, STATUS only goes out on flag
    // change or STATUS_REQ.
    sendStatus();
}

void loop()
{
    criticalTasks();

    if (faultLogPending)
    {
        faultLogPending = false;
        logCritical(
            txSeq++,
            "dev=%u scheduler fault tick=%lu since_us=%lu",
            (unsigned)DEVICE_ID,
            (unsigned long)faultTick,
            (unsigned long)faultSinceUs
        );
    }

    if (rt.phase == PRE && inWindow())
        updateIdleTasks();
    else if (rt.phase == FAULT)
    {
        updateSerialTasks();
        updateTelemetry();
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
    updateSerialTasks();
    axisL.updateProxSensor();
    axisR.updateProxSensor();

    // Shaft-angle polling used to live here on a 200ms retry that stopped as
    // soon as the first reading arrived. MotorAxis::tick() now polls every
    // tick for as long as an axis is disabled, which both recovers a missing
    // boot reading faster and keeps the reading current instead of letting it
    // go stale the moment it exists.
    updateTelemetry();
}

void updateSerialTasks()
{
    hostRx.process(Serial, RX_FRAMES_PER_LOOP);
}

void pre()
{
}

void tickTask()
{
    if (calibrationActive)
    {
        calibrationTick();
        return;
    }

    if (playbackActive)
    {
        playbackTick();
    }

    axisL.tick(params.controller, params.kp, params.kd, params.kv, params.fc);
    axisR.tick(params.controller, params.kp, params.kd, params.kv, params.fc);
}

// Advances the playhead exactly one row per control tick and loads that row.
//
// The slave has to run this clock itself. PLAY_IDX crosses a bulk USB link,
// which delivers in bursts rather than on a metronome: several packets land in
// one idle window and then none for a couple of ticks. Driving the targets
// straight off packet arrivals therefore makes the commanded position stand
// still and then jump - and a stepped setpoint is exactly what a position loop
// turns into audible hammering. Controller 1 suffers worst, because every jump
// is a fresh CMD_POSITION the driver chases at full authority; controller 2's
// PD loop smears it into something merely rough.
//
// So the local 1kHz advance is what produces smooth motion, and PLAY_IDX is a
// correction on top of it (see the deadband in the PLAY_IDX handler). Crystal
// drift between corrections is ~1us/10ms, which is nothing - this is
// interpolation between the master's corrections, not a second opinion about
// where the trajectory is.
void playbackTick()
{
    if (trajectoryRows == 0)
    {
        return;
    }

    applyTrajectoryRow(playheadIndex);

    playheadIndex++;
    if (playheadIndex >= trajectoryRows)
        playheadIndex = 0;

    params.playhead = (float)playheadIndex;
    params.setMask |= paramMask(ParamId::PLAYHEAD);
}

// Loads one trajectory row's position and velocity targets, no interpolation -
// matches how the trajectory was recorded. Does not move the playhead; that is
// playbackTick()'s job.
//
// setPositionTarget() only updates the held target; axisL.tick()/axisR.tick()
// in tickTask() is what actually sends it over CAN.
void applyTrajectoryRow(uint32_t row)
{
    if (trajectoryRows == 0)
        return;

    const TrajectorySample &sample = trajectory[row % trajectoryRows];

    axisL.setPositionTarget(axisL.bodyToMotorFrame(sample.theta[0]), axisL.bodyToMotorRate(sample.omega[0]));
    axisR.setPositionTarget(axisR.bodyToMotorFrame(sample.theta[1]), axisR.bodyToMotorRate(sample.omega[1]));
}

// Commands both axes to a single logical (body-frame) theta, mirrored per
// axis via bodyToMotorFrame() - same conversion SET_THETA/PARK/post-calibration
// all share, so it lives in one place.
void applyBodyTheta(float thetaDeg)
{
    params.theta = thetaDeg;
    const float thetaRad = thetaDeg * DEG_TO_RAD_F;
    axisL.setPositionTarget(axisL.bodyToMotorFrame(thetaRad), 0.0f);
    axisR.setPositionTarget(axisR.bodyToMotorFrame(thetaRad), 0.0f);
    params.setMask |= paramMask(ParamId::THETA);
}

// Tells the master this slave's combined calibration progress (the slower
// of its own L/R axes, same value used for the intra-slave barrier below).
// Sent only on change, not every tick - master uses this across all 3
// slaves the same way this file uses minPhase across its own 2 axes.
void reportCalStatus(MotorAxis::CalPhase phase)
{
    static MotorAxis::CalPhase lastReported = (MotorAxis::CalPhase)0xFF;

    if (phase == lastReported)
        return;

    lastReported = phase;

    uint8_t payload[1] = { (uint8_t)phase };
    uint8_t packet[PACKET_LEN];
    buildPacket64(packet, txSeq++, MsgId::CAL_STATUS, payload, sizeof(payload));
    Serial.write(packet, PACKET_LEN);
}

uint8_t statusFlags()
{
    uint8_t flags = 0;
    if (axisL.enabled) flags |= STATUS_FLAG_AXIS_L_ENABLED;
    if (axisR.enabled) flags |= STATUS_FLAG_AXIS_R_ENABLED;
    if (axisL.calibrated) flags |= STATUS_FLAG_AXIS_L_CALIBRATED;
    if (axisR.calibrated) flags |= STATUS_FLAG_AXIS_R_CALIBRATED;
    if (axisL.faultKnown && axisL.fault != 0) flags |= STATUS_FLAG_AXIS_L_FAULT;
    if (axisR.faultKnown && axisR.fault != 0) flags |= STATUS_FLAG_AXIS_R_FAULT;
    if (estopActive) flags |= STATUS_FLAG_ESTOP;
    return flags;
}

// Health/state snapshot for the master (and, via its forwarding, the PC).
// Event-driven: boot, flags-byte change, or STATUS_REQ - never periodic.
// Carries actual measured position (not just the commanded target), so it
// reflects reality even mid-fault.
void sendStatus()
{
    const uint8_t flags = statusFlags();
    lastSentStatusFlags = flags;

    const float thetaLDeg = axisL.motorToBodyFrame(axisL.positionRad) / DEG_TO_RAD_F;
    const float thetaRDeg = axisR.motorToBodyFrame(axisR.positionRad) / DEG_TO_RAD_F;

    uint8_t payload[STATUS_PAYLOAD_LEN];
    payload[0] = flags;
    memcpy(payload + 1, &thetaLDeg, sizeof(float));
    memcpy(payload + 5, &thetaRDeg, sizeof(float));
    encodeU32(payload + 9, hostRx.rxPackets());
    encodeU32(payload + 13, hostRx.crcErrors());
    encodeU32(payload + 17, hostRx.seqGaps());

    uint8_t packet[PACKET_LEN];
    buildPacket64(packet, txSeq++, MsgId::STATUS, payload, STATUS_PAYLOAD_LEN);
    Serial.write(packet, PACKET_LEN);
}

void maybeSendStatusOnChange()
{
    if (statusFlags() != lastSentStatusFlags)
        sendStatus();
}

// The one stream on the link: controller input u (commanded position target)
// and measured output y (position + estimated velocity), per axis, body-frame
// degrees, plus the current playhead row. Only sent while an axis is enabled -
// a disabled motor returns no CAN feedback, so there is nothing to report.
void sendFeedback()
{
    const float uL = axisL.motorToBodyFrame(axisL.positionTargetInMotorFrame) / DEG_TO_RAD_F;
    const float yPosL = axisL.motorToBodyFrame(axisL.positionRad) / DEG_TO_RAD_F;
    const float yVelL = (axisL.velocityEstRadS / axisL.dir) / DEG_TO_RAD_F;
    const float uR = axisR.motorToBodyFrame(axisR.positionTargetInMotorFrame) / DEG_TO_RAD_F;
    const float yPosR = axisR.motorToBodyFrame(axisR.positionRad) / DEG_TO_RAD_F;
    const float yVelR = (axisR.velocityEstRadS / axisR.dir) / DEG_TO_RAD_F;

    uint8_t payload[FEEDBACK_PAYLOAD_LEN];
    memcpy(payload + 0, &uL, sizeof(float));
    memcpy(payload + 4, &yPosL, sizeof(float));
    memcpy(payload + 8, &yVelL, sizeof(float));
    memcpy(payload + 12, &uR, sizeof(float));
    memcpy(payload + 16, &yPosR, sizeof(float));
    memcpy(payload + 20, &yVelR, sizeof(float));
    encodeU32(payload + 24, playheadIndex);

    uint8_t packet[PACKET_LEN];
    buildPacket64(packet, txSeq++, MsgId::FEEDBACK, payload, FEEDBACK_PAYLOAD_LEN);
    Serial.write(packet, PACKET_LEN);
}

void maybeSendFeedback()
{
    if (!axisL.enabled && !axisR.enabled)
        return;

    const uint32_t now = millis();

    if (now - lastFeedbackMs < FEEDBACK_INTERVAL_MS)
        return;

    lastFeedbackMs = now;
    sendFeedback();
}

void updateTelemetry()
{
    maybeSendStatusOnChange();
    maybeSendFeedback();
}

// Barrier-syncs axisL/axisR through MotorAxis::CalPhase: whichever axis
// reaches a phase boundary first holds its current position instead of
// advancing, until its partner catches up to the same phase. Neither axis
// knows the other exists, so this has to live here, not inside MotorAxis.
void calibrationTick()
{
    using CalPhase = MotorAxis::CalPhase;

    const CalPhase lPhase = axisL.calPhase;
    const CalPhase rPhase = axisR.calPhase;

    // Either axis exceeding its travel limit without finding the sensor
    // stops both immediately - these are coupled axes on shared hardware,
    // one shouldn't keep sweeping while its partner has already given up.
    if (lPhase == CalPhase::FAILED || rPhase == CalPhase::FAILED)
    {
        axisL.disable();
        axisR.disable();
        calibrationActive = false;
        logError(
            txSeq++,
            "dev=%u calibration failed - sensor not found within travel limit axisL_phase=%u axisR_phase=%u",
            (unsigned)DEVICE_ID,
            (unsigned)lPhase,
            (unsigned)rPhase
        );
        return;
    }

    const CalPhase minPhase = (uint8_t)lPhase < (uint8_t)rPhase ? lPhase : rPhase;
    reportCalStatus(minPhase);

    // Master says wait - hold both regardless of internal L/R phase, don't
    // even let the lagging axis step, until CAL_GATE says otherwise.
    if (calGateHeld)
    {
        axisL.hold();
        axisR.hold();
        return;
    }

    if (lPhase == minPhase)
        axisL.calibrateStep();
    else
        axisL.hold();

    if (rPhase == minPhase)
        axisR.calibrateStep();
    else
        axisR.hold();

    if (axisL.calPhase == CalPhase::DONE && axisR.calPhase == CalPhase::DONE)
    {
        calibrationActive = false;

        // tickTask() has been returning early for the whole homing sweep, so
        // the velocity filter last saw a position from before calibration
        // started. Re-baseline it before tick() resumes, or its first estimate
        // differentiates across the entire sweep in one step and the Kd term
        // slams the axis - the controller-2-only snap to zero.
        axisL.resyncVelocityEstimate();
        axisR.resyncVelocityEstimate();

        // applyBodyTheta(0.0f);
        logInfo(
            txSeq++,
            "dev=%u calibration done offsetL=%.6f offsetR=%.6f",
            (unsigned)DEVICE_ID,
            (double)axisL.calOffsetRad,
            (double)axisR.calOffsetRad
        );
    }
}

void post()
{
}

void handleFault()
{
    if (faultLatched)
        return;

    faultLatched = true;
    faultLogPending = true;
    faultTick = rt.tick;
    faultSinceUs = sinceTick;

    // Heavy payload + high gain: never keep driving the last commanded
    // setpoint once the scheduler has missed a deadline.
    axisL.disable();
    axisR.disable();
}

void dispatchPacket(uint8_t source, const uint8_t *packet)
{
    (void)source;
    handlePacket(packet);
}

void handlePacket(const uint8_t *packet)
{
    const MsgId msg = (MsgId)packet[MSGID_IDX];
    const uint8_t *payload = packet + PAYLOAD_IDX;
    ParamId param;


    if (isGetParamMsg(msg))
    {
        msgParamId(msg, &param);
        logParam(param);
        return;
    }

    if (isSetParamMsg(msg))
    {
        msgParamId(msg, &param);

        if (paramIsReadOnly(param))
        {
            logWarning(txSeq++, "dev=%u rx set read-only %s ignored", (unsigned)DEVICE_ID, paramName(param));
            return;
        }

        if (param == ParamId::CONTROLLER && controllerLocked)
        {
            logWarning(txSeq++, "dev=%u rx set %s refused - locked for this session", (unsigned)DEVICE_ID, paramName(param));
            return;
        }

        cacheParam(param, payload);

        if (paramIsU8(param))
        {
            logInfo(txSeq++, "dev=%u rx set %s value=%u", (unsigned)DEVICE_ID, paramName(param), (unsigned)decodeU8(payload));
        }
        else
        {
            logInfo(txSeq++, "dev=%u rx set %s value=%.6f", (unsigned)DEVICE_ID, paramName(param), (double)decodeF32(payload));
        }

        return;
    }

    if (isLogMsg(msg))
    {
        logDebug(txSeq++, "dev=%u rx log packet from host", (unsigned)DEVICE_ID);
        return;
    }

    switch (msg)
    {
    case MsgId::ENABLE:
    {
        const bool lOk = axisL.enable();
        const bool rOk = axisR.enable();

        if (lOk && rOk)
        {
            controllerLocked = true;
            logInfo(txSeq++, "dev=%u rx cmd %s controller=%u locked", (unsigned)DEVICE_ID, msgName(msg), (unsigned)params.controller);
        }
        else
        {
            // "fresh" not "known": tick() polls the shaft angle every tick
            // while disabled, so a stale reading means the CAN link to that
            // driver has gone quiet, not that it was never asked.
            logError(
                txSeq++,
                "dev=%u rx cmd %s refused axisL_shaft_fresh=%u axisR_shaft_fresh=%u",
                (unsigned)DEVICE_ID,
                msgName(msg),
                (unsigned)axisL.shaftAngleFresh(),
                (unsigned)axisR.shaftAngleFresh()
            );
        }
        break;
    }

    case MsgId::DISABLE:
        axisL.disable();
        axisR.disable();
        logInfo(txSeq++, "dev=%u rx cmd %s", (unsigned)DEVICE_ID, msgName(msg));
        break;

    case MsgId::CALIBRATE:
        if (!axisL.enabled || !axisR.enabled)
        {
            logError(txSeq++, "dev=%u rx cmd %s refused - axes not enabled", (unsigned)DEVICE_ID, msgName(msg));
            break;
        }

        if (playbackActive)
        {
            logError(txSeq++, "dev=%u rx cmd %s refused - playback active", (unsigned)DEVICE_ID, msgName(msg));
            break;
        }

        axisL.startCalibration();
        axisR.startCalibration();
        calibrationActive = true;
        calGateHeld = false;
        logInfo(txSeq++, "dev=%u rx cmd %s starting", (unsigned)DEVICE_ID, msgName(msg));
        break;

    case MsgId::CAL_GATE:
    {
        const bool held = decodeU8(payload) == CAL_GATE_HOLD;

        if (held != calGateHeld)
        {
            calGateHeld = held;
            logInfo(txSeq++, "dev=%u rx cmd %s %s", (unsigned)DEVICE_ID, msgName(msg), held ? "hold" : "proceed");
        }
        break;
    }

    case MsgId::PLAY_IDX:
    {
        // Every control tick during playback - deliberately not logged.
        //
        // A correction, not the clock. playbackTick() already advances one row
        // per tick; this only steps in when the local playhead has genuinely
        // drifted away from the master, never for ordinary transport jitter.
        if (!playbackActive || trajectoryRows == 0)
            break;

        const uint32_t masterIdx = decodeU32(payload) % trajectoryRows;

        // Modular distance both ways round the loop - row 1 and row N-1 are 2
        // apart, not N-2. Written as an explicit branch because unsigned
        // wraparound only agrees with "% trajectoryRows" when trajectoryRows
        // happens to divide 2^32, which it does not.
        const uint32_t ahead = playheadIndex >= masterIdx
            ? playheadIndex - masterIdx
            : trajectoryRows - (masterIdx - playheadIndex);
        const uint32_t behind = trajectoryRows - ahead;
        const uint32_t distance = ahead < behind ? ahead : behind;

        // Inside the deadband, a difference is USB burstiness rather than
        // drift, and snapping to it would drag the playhead backwards on
        // nearly every packet - the forward-12/back-2 oscillation the
        // 2026-07-28 logs caught, 1243 times in one 50s run. Outside it, the
        // slave has genuinely lost the plot (missed the start, resumed from a
        // stale index) and should be pulled into line.
        if (distance > PLAY_IDX_DEADBAND_ROWS)
        {
            playheadIndex = masterIdx;
        }

        break;
    }

    case MsgId::PLAY:
        if (trajectoryRows == 0)
        {
            logError(txSeq++, "dev=%u rx cmd %s refused - no trajectory stored", (unsigned)DEVICE_ID, msgName(msg));
            break;
        }

        if (calibrationActive)
        {
            logError(txSeq++, "dev=%u rx cmd %s refused - calibration active", (unsigned)DEVICE_ID, msgName(msg));
            break;
        }

        playbackActive = true;
        logInfo(txSeq++, "dev=%u rx cmd %s idx=%lu", (unsigned)DEVICE_ID, msgName(msg), (unsigned long)playheadIndex);
        break;

    case MsgId::PAUSE:
        playbackActive = false;
        logInfo(txSeq++, "dev=%u rx cmd %s idx=%lu", (unsigned)DEVICE_ID, msgName(msg), (unsigned long)playheadIndex);
        break;

    case MsgId::STOP:
        playbackActive = false;
        playheadIndex = 0;
        params.playhead = 0.0f;
        params.setMask |= paramMask(ParamId::PLAYHEAD);
        logInfo(txSeq++, "dev=%u rx cmd %s idx reset", (unsigned)DEVICE_ID, msgName(msg));
        break;

    case MsgId::PARK:
        if (!axisL.enabled || !axisR.enabled)
        {
            logError(txSeq++, "dev=%u rx cmd %s refused - axes not enabled", (unsigned)DEVICE_ID, msgName(msg));
            break;
        }

        if (calibrationActive || playbackActive)
        {
            logError(txSeq++, "dev=%u rx cmd %s refused - calibration/playback active", (unsigned)DEVICE_ID, msgName(msg));
            break;
        }

        applyBodyTheta(PARK_THETA_DEG);
        logInfo(txSeq++, "dev=%u rx cmd %s theta=%.1f", (unsigned)DEVICE_ID, msgName(msg), (double)PARK_THETA_DEG);
        break;

    case MsgId::STAGE:
        if (!axisL.enabled || !axisR.enabled)
        {
            logError(txSeq++, "dev=%u rx cmd %s refused - axes not enabled", (unsigned)DEVICE_ID, msgName(msg));
            break;
        }

        if (trajectoryRows == 0)
        {
            logError(txSeq++, "dev=%u rx cmd %s refused - no trajectory stored", (unsigned)DEVICE_ID, msgName(msg));
            break;
        }

        if (calibrationActive || playbackActive)
        {
            logError(txSeq++, "dev=%u rx cmd %s refused - calibration/playback active", (unsigned)DEVICE_ID, msgName(msg));
            break;
        }

        playheadIndex = 0;
        axisL.setPositionTarget(axisL.bodyToMotorFrame(trajectory[0].theta[0]), 0.0f);
        axisR.setPositionTarget(axisR.bodyToMotorFrame(trajectory[0].theta[1]), 0.0f);
        params.playhead = 0.0f;
        params.setMask |= paramMask(ParamId::PLAYHEAD);
        logInfo(txSeq++, "dev=%u rx cmd %s", (unsigned)DEVICE_ID, msgName(msg));
        break;

    case MsgId::ESTOP:
        axisL.disable();
        axisR.disable();
        calibrationActive = false;
        playbackActive = false;
        estopActive = true;
        logInfo(txSeq++, "dev=%u rx cmd %s", (unsigned)DEVICE_ID, msgName(msg));
        break;

    case MsgId::JOG_UP:
    case MsgId::JOG_DOWN:
        logInfo(txSeq++, "dev=%u rx cmd %s", (unsigned)DEVICE_ID, msgName(msg));
        break;

    case MsgId::RESET:
        if (rt.phase == FAULT)
        {
            faultLatched = false;
            move(FAULT, AWAIT);
            logInfo(txSeq++, "dev=%u rx cmd %s scheduler fault cleared", (unsigned)DEVICE_ID, msgName(msg));
        }
        else
        {
            logInfo(txSeq++, "dev=%u rx cmd %s", (unsigned)DEVICE_ID, msgName(msg));
        }
        break;

    case MsgId::REBOOT:
        axisL.disable();
        axisR.disable();
        logCritical(txSeq++, "dev=%u rx cmd %s - rebooting now", (unsigned)DEVICE_ID, msgName(msg));
        Serial.flush();
        delay(20);
        SCB_AIRCR = 0x05FA0004;
        break;

    case MsgId::STATUS_REQ:
        sendStatus();
        break;

    // No per-row logging - an 8k-row upload arriving near line rate must not
    // generate 8k log packets back up the same link. Row 0 marks the start;
    // errors and the VALIDATE result cover the rest.
    case MsgId::STORE:
        if (decodeU32(payload) == 0)
        {
            logInfo(txSeq++, "dev=%u upload starting", (unsigned)DEVICE_ID);
        }

        storeTrajectoryRow(payload);
        break;

    case MsgId::VALIDATE:
        validateTrajectory(payload);
        break;

    default:
        logWarning(
            txSeq++,
            "dev=%u rx unknown msgid=0x%02X",
            (unsigned)DEVICE_ID,
            packet[MSGID_IDX]
        );
        break;
    }
}

void sendU32Param(MsgId msg, uint32_t value)
{
    uint8_t payload[4];
    uint8_t packet[PACKET_LEN];

    encodeU32(payload, value);
    buildPacket64(packet, txSeq++, msg, payload, sizeof(payload));
    Serial.write(packet, PACKET_LEN);
}

bool storeTrajectoryRow(const uint8_t *payload)
{
    const uint32_t row = decodeU32(payload);

    if (row == 0)
    {
        resetTrajectoryUpload();
    }

    if (row >= TRAJECTORY_CAPACITY_ROWS)
    {
        trajectoryDropped++;
        trajectoryOverflow = true;
        logError(
            txSeq++,
            "dev=%u trajectory row overflow row=%lu capacity=%lu dropped=%lu",
            (unsigned)DEVICE_ID,
            (unsigned long)row,
            (unsigned long)TRAJECTORY_CAPACITY_ROWS,
            (unsigned long)trajectoryDropped
        );
        return false;
    }

    uint8_t pairPayload[PAIR_CRC_PAYLOAD_LEN];
    memcpy(pairPayload, payload, 4);
    memcpy(pairPayload + 4, payload + 4 + 4 * AXIS_L_IDX, sizeof(float));
    memcpy(pairPayload + 8, payload + 4 + 4 * AXIS_R_IDX, sizeof(float));
    memcpy(pairPayload + 12, payload + 28 + 4 * AXIS_L_IDX, sizeof(float));
    memcpy(pairPayload + 16, payload + 28 + 4 * AXIS_R_IDX, sizeof(float));

    trajectoryPairCrc32 = crc32Update(trajectoryPairCrc32, pairPayload, sizeof(pairPayload));
    trajectoryStoreCount++;

    trajectory[row].theta[0] = decodeF32(payload + 4 + 4 * AXIS_L_IDX);
    trajectory[row].theta[1] = decodeF32(payload + 4 + 4 * AXIS_R_IDX);
    trajectory[row].omega[0] = decodeF32(payload + 28 + 4 * AXIS_L_IDX);
    trajectory[row].omega[1] = decodeF32(payload + 28 + 4 * AXIS_R_IDX);

    if (row + 1 > trajectoryRows)
    {
        trajectoryRows = row + 1;
    }

    return true;
}

void resetTrajectoryUpload()
{
    trajectoryRows = 0;
    trajectoryDropped = 0;
    trajectoryStoreCount = 0;
    trajectoryPairCrc32 = 0;
    trajectoryOverflow = false;

    // A fresh upload invalidates whatever's currently in trajectory[] -
    // don't let playback keep reading rows out from under it.
    playbackActive = false;
    playheadIndex = 0;
}

uint32_t crc32Update(uint32_t crc, const uint8_t *data, size_t len)
{
    crc = ~crc;

    for (size_t i = 0; i < len; i++)
    {
        crc ^= data[i];

        for (uint8_t bit = 0; bit < 8; bit++)
        {
            crc = (crc & 1) ? (crc >> 1) ^ 0xEDB88320ul : crc >> 1;
        }
    }

    return ~crc;
}

void validateTrajectory(const uint8_t *payload)
{
    const uint32_t expectedLength = decodeU32(payload);
    const uint32_t expectedCrc32 = decodeU32(payload + 4 + 4 * (DEVICE_ID - 1));
    const bool lengthOk = expectedLength == trajectoryStoreCount && expectedLength == trajectoryRows;
    const bool crcOk = expectedCrc32 == trajectoryPairCrc32;
    const bool capacityOk = expectedLength <= TRAJECTORY_CAPACITY_ROWS && !trajectoryOverflow;

    if (lengthOk && crcOk && capacityOk)
    {
        logInfo(
            txSeq++,
            "dev=%u validate ok length=%lu pair=%u crc32=0x%08lX capacity=%lu",
            (unsigned)DEVICE_ID,
            (unsigned long)expectedLength,
            (unsigned)(DEVICE_ID - 1),
            (unsigned long)expectedCrc32,
            (unsigned long)TRAJECTORY_CAPACITY_ROWS
        );
        return;
    }

    logError(
        txSeq++,
        "dev=%u validate fail length=%lu stored=%lu seen=%lu crc32=0x%08lX calc=0x%08lX dropped=%lu overflow=%u",
        (unsigned)DEVICE_ID,
        (unsigned long)expectedLength,
        (unsigned long)trajectoryRows,
        (unsigned long)trajectoryStoreCount,
        (unsigned long)expectedCrc32,
        (unsigned long)trajectoryPairCrc32,
        (unsigned long)trajectoryDropped,
        (unsigned)trajectoryOverflow
    );
}

uint32_t paramMask(ParamId param)
{
    return 1ul << (uint8_t)param;
}

void cacheParam(ParamId param, const uint8_t *payload)
{
    switch (param)
    {
    case ParamId::JOG_STEP:
        params.jogStep = decodeF32(payload);
        break;

    case ParamId::THETA:
        applyBodyTheta(decodeF32(payload));
        break;

    case ParamId::KP:
        params.kp = decodeF32(payload);
        break;

    case ParamId::KD:
        params.kd = decodeF32(payload);
        break;

    case ParamId::KV:
        params.kv = decodeF32(payload);
        break;

    case ParamId::FC:
        params.fc = decodeF32(payload);
        break;

    case ParamId::CONTROLLER:
        params.controller = decodeU8(payload);
        break;

    case ParamId::CALIBRATION_LEVEL:
        params.calibrationLevel = decodeU8(payload);
        break;

    case ParamId::TRAJECTORY_CAPACITY:
    case ParamId::PLAYHEAD:
        return;

    default:
        return;
    }

    params.setMask |= paramMask(param);
}

void logParam(ParamId param)
{
    switch (param)
    {
    case ParamId::JOG_STEP:
        logInfo(txSeq++, "dev=%u get jog_step value=%.6f set=%u", (unsigned)DEVICE_ID, (double)params.jogStep, (unsigned)((params.setMask & paramMask(param)) != 0));
        break;

    case ParamId::THETA:
        logInfo(txSeq++, "dev=%u get theta value=%.6f set=%u", (unsigned)DEVICE_ID, (double)params.theta, (unsigned)((params.setMask & paramMask(param)) != 0));
        break;

    case ParamId::KP:
        logInfo(txSeq++, "dev=%u get Kp value=%.6f set=%u", (unsigned)DEVICE_ID, (double)params.kp, (unsigned)((params.setMask & paramMask(param)) != 0));
        break;

    case ParamId::KD:
        logInfo(txSeq++, "dev=%u get Kd value=%.6f set=%u", (unsigned)DEVICE_ID, (double)params.kd, (unsigned)((params.setMask & paramMask(param)) != 0));
        break;

    case ParamId::KV:
        logInfo(txSeq++, "dev=%u get Kv value=%.6f set=%u", (unsigned)DEVICE_ID, (double)params.kv, (unsigned)((params.setMask & paramMask(param)) != 0));
        break;

    case ParamId::FC:
        logInfo(txSeq++, "dev=%u get Fc value=%.6f set=%u", (unsigned)DEVICE_ID, (double)params.fc, (unsigned)((params.setMask & paramMask(param)) != 0));
        break;

    case ParamId::CONTROLLER:
        logInfo(txSeq++, "dev=%u get controller value=%u set=%u", (unsigned)DEVICE_ID, (unsigned)params.controller, (unsigned)((params.setMask & paramMask(param)) != 0));
        break;

    case ParamId::CALIBRATION_LEVEL:
        logInfo(txSeq++, "dev=%u get calibration_level value=%u set=%u", (unsigned)DEVICE_ID, (unsigned)params.calibrationLevel, (unsigned)((params.setMask & paramMask(param)) != 0));
        break;

    case ParamId::PLAYHEAD:
        logInfo(txSeq++, "dev=%u get playhead value=%.6f set=%u", (unsigned)DEVICE_ID, (double)params.playhead, (unsigned)((params.setMask & paramMask(param)) != 0));
        break;

    case ParamId::TRAJECTORY_CAPACITY:
        sendU32Param(MsgId::GET_TRAJECTORY_CAPACITY, (uint32_t)TRAJECTORY_CAPACITY_ROWS);
        logDebug(txSeq++, "dev=%u get trajectory_capacity value=%lu rows=%lu dropped=%lu", (unsigned)DEVICE_ID, (unsigned long)TRAJECTORY_CAPACITY_ROWS, (unsigned long)trajectoryRows, (unsigned long)trajectoryDropped);
        break;

    default:
        logWarning(txSeq++, "dev=%u get unknown param=%u", (unsigned)DEVICE_ID, (unsigned)param);
        break;
    }
}
void ext_output1(const CAN_message_t &msg)
{
    if (msg.bus == 1)
        receiveCanL(msg);
    else if (msg.bus == 2)
        receiveCanR(msg);
    else
        logError(txSeq++, "error : canbus %u", msg.bus);

}
