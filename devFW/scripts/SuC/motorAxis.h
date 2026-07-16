#pragma once

#include <Arduino.h>
#include <FlexCAN_T4.h>
#include <Bounce2.h>
#include <math.h>
#include <string.h>


// Fixed driver protocol
constexpr uint32_t MOTOR_CAN_ID  = 0x01;
constexpr uint32_t MASTER_CAN_ID = 0x00;
constexpr uint8_t CAN_FRAME_LEN  = 8;

constexpr float PI_F        = 3.14159265358979323846f;
constexpr float RADS_TO_RPM = 30.0f / PI_F;


// Commands
constexpr uint8_t CMD_ENABLE        = 0x91;
constexpr uint8_t CMD_DISABLE       = 0x92;
constexpr uint8_t CMD_TORQUE        = 0x93;
constexpr uint8_t CMD_SPEED         = 0x94;
constexpr uint8_t CMD_POSITION      = 0x95;
constexpr uint8_t CMD_STOP_CONTROL  = 0x97;

constexpr uint8_t CMD_GET_FAULT     = 0xB2;
constexpr uint8_t CMD_CLEAR_FAULT   = 0xB3;
constexpr uint8_t CMD_GET_INDICATOR = 0xB4;

constexpr uint8_t IND_SHAFT_ANGLE   = 0x13;


// Each axis receives its own CAN sending function.
using CanSend = void (*)(const CAN_message_t &);


class MotorAxis
{
public:

    const uint8_t axisID;
    const int8_t dir;
    const uint8_t pin;


    // Enable state
    volatile bool enabled = false;
    volatile bool enabledKnown = false;

    volatile bool controlActive = false;
    volatile bool estopLatched = false;


    // Driver fault
    volatile uint8_t fault = 0;
    volatile bool faultKnown = false;


    // Control-frame feedback
    volatile uint8_t temperatureC = 0;

    volatile float positionRad = 0;
    volatile float speedRadS = 0;
    volatile float speedRPM = 0;
    volatile float currentA = 0;

    volatile bool feedbackKnown = false;


    // Shaft angle retrieved using indicator 0x13
    volatile float shaftAngleRad = 0;
    volatile bool shaftAngleKnown = false;

    // Commanded position, already dir-corrected (motor frame, not joint frame).
    // Latched to the measured shaft angle the moment it's first known, so an
    // axis always starts by holding exactly where it physically is - bumpless.
    // setPositionTarget() (from a user theta update) merely overwrites it from
    // then on; tick() is what actually pushes it out over CAN each cycle.
    volatile float positionTargetInMotorFrame = 0;
    volatile bool positionTargetKnown = false;


    // Last received response
    volatile uint8_t lastCommand = 0;
    volatile uint8_t lastResult = 0;


    MotorAxis(
        uint8_t id,
        int8_t direction,
        uint8_t associatedPin,
        CanSend sendFunction
    )
        : axisID(id),
          dir(direction < 0 ? -1 : 1),
          pin(associatedPin),
          canSend(sendFunction)
    {
        static_assert(sizeof(float) == 4, "Protocol requires 32-bit float");
    }


    // ------------------------------------------------------------------------
    // Associated hardware pin
    // ------------------------------------------------------------------------

    void initPin()
    {
        proxBounce.attach(pin, INPUT_PULLDOWN);
        proxBounce.interval(PROX_DEBOUNCE_MS);
    }

    bool init(uint32_t timeoutMs = 100)
    {
        initPin();
        getShaftAngle();

        const uint32_t start = millis();
        while (!shaftAngleKnown && (millis() - start) < timeoutMs)
            yield();

        return shaftAngleKnown;
    }

    // Bounce2 only learns about pin changes on update() - call this
    // regularly (every idle tick and every calibration tick) before readPin().
    void updateProxSensor()
    {
        proxBounce.update();
    }

    int readPin()
    {
        return proxBounce.read();
    }

    // ------------------------------------------------------------------------
    // Enable / disable
    // ------------------------------------------------------------------------

    // Refuses (returns false, sends nothing) if the shaft angle hasn't been
    // confirmed yet, so a heavy/high-gain axis can never be armed against an
    // unknown start position.
    bool enable()
    {
        if (estopLatched)
            return false;

        if (!shaftAngleKnown)
            return false;

        enabled = false;
        enabledKnown = false;

        sendCommand(CMD_ENABLE);
        return true;
    }


    void disable()
    {
        // Stop local control immediately.
        enabled = false;
        enabledKnown = false;
        controlActive = false;

        sendCommand(CMD_DISABLE);
    }


    // ------------------------------------------------------------------------
    // Stop / E-stop
    // ------------------------------------------------------------------------

    void stopControl()
    {
        controlActive = false;
        sendCommand(CMD_STOP_CONTROL);
    }


    void estop()
    {
        estopLatched = true;
        enabled = false;
        enabledKnown = false;
        controlActive = false;

        sendCommand(CMD_STOP_CONTROL);
        sendCommand(CMD_DISABLE);
    }


    void resetEstop()
    {
        estopLatched = false;
    }


    // ------------------------------------------------------------------------
    // Control commands
    //
    // Position control only. Once an axis is armed it should never receive
    // CMD_TORQUE or CMD_SPEED - torque/velocity control is off limits, so
    // those wrappers don't exist here at all (rather than exist unused and
    // tempt something into calling them later).
    // ------------------------------------------------------------------------

    void setPosition(float rad, uint32_t durationMs = 0)
    {
        if (!canControl())
            return;

        sendControl(
            CMD_POSITION,
            rad,
            durationMs
        );
    }


    // Overwrites the held target (motor frame). Call every time a new user
    // theta comes in - does not send anything by itself, tick() does.
    void setPositionTarget(float rad)
    {
        positionTargetInMotorFrame = rad;
        positionTargetKnown = true;
    }


    // Call once per control cycle from tickTask(). No-op until a target
    // exists (either bumpless-latched from shaft angle or user-set).
    void tick()
    {
        if (!positionTargetKnown)
            return;

        setPosition(positionTargetInMotorFrame);
    }


    // ------------------------------------------------------------------------
    // Fault commands
    // ------------------------------------------------------------------------

    void getFault()
    {
        faultKnown = false;
        sendCommand(CMD_GET_FAULT);
    }


    void clearFault()
    {
        faultKnown = false;
        sendCommand(CMD_CLEAR_FAULT);
    }


    // ------------------------------------------------------------------------
    // Retrieve output-shaft angle
    // ------------------------------------------------------------------------

    void getShaftAngle()
    {
        shaftAngleKnown = false;
        CAN_message_t msg{};
        msg.id = MOTOR_CAN_ID;
        msg.len = CAN_FRAME_LEN;
        msg.buf[0] = CMD_GET_INDICATOR;
        msg.buf[1] = IND_SHAFT_ANGLE;
        canSend(msg);
    }


    // ------------------------------------------------------------------------
    // Calibration: home against this axis's proximity sensor.
    //
    // The arm sweeps across the sensor's field once forward then once back,
    // capturing all four pin edges (rising+falling going out, rising+falling
    // coming back). calOffsetRad is the average of those four motor-frame
    // angles - the angular center of the sensor's trigger window, used from
    // then on as this axis's zero reference (see motorToBodyFrame/
    // bodyToMotorFrame below).
    //
    // This axis only knows about itself - it has no idea the other axis
    // exists. Keeping two coupled axes' homing sweeps in step (so one side
    // isn't still driving while the other has stopped at an edge) is the
    // caller's job: see calibrationTick() in SuC.ino, which holds whichever
    // axis got there first until calPhase matches on both.
    // ------------------------------------------------------------------------

    enum class CalPhase : uint8_t
    {
        IDLE,
        SEEK_ENTER,
        SEEK_EXIT_FAR,
        SEEK_ENTER_BACK,
        SEEK_EXIT_NEAR,
        DONE,
        FAILED,
    };

    volatile CalPhase calPhase = CalPhase::IDLE;
    volatile bool calibrated = false;
    volatile float calOffsetRad = 0;

    volatile float calStartPositionRad = 0;

    // Placeholders - tune for the real hardware before this ever drives a
    // loaded arm. Homing speed intentionally slow.
    static constexpr float CAL_VELOCITY_RADS = 0.01f;
    static constexpr uint32_t PROX_DEBOUNCE_MS = 1;

    // Homing motion is done entirely through setPosition() - see rampPosition()
    // below - never setVelocity/setSpeed/setTorque. Once armed, position
    // control is the only controller this axis ever uses. CAL_STEP_RAD is
    // the per-tick position increment that approximates CAL_VELOCITY_RADS,
    // assuming calibrateStep() is called once per SuC.ino control tick (1kHz).
    static constexpr float CAL_TICK_DT_S = 0.01f;
    static constexpr float CAL_STEP_RAD = CAL_VELOCITY_RADS * CAL_TICK_DT_S;

    // `dir` is the ONLY sweep direction ever used here - it's this axis's
    // known, fixed, safe direction toward its sensor. The opposite direction
    // is a hard endstop on this hardware - calibration must never try it,
    // not even as a fallback. If the sensor hasn't triggered by this much
    // travel (sensor is known to sit ~60 deg out), something's wrong with
    // detecting it, not with the direction - stop and disable rather than
    // guess further.
    static constexpr float CAL_SEARCH_LIMIT_RAD = 75.0f * PI_F / 180.0f;

    void startCalibration()
    {
        calPhase = CalPhase::SEEK_ENTER;
        calEdgeCount = 0;
        calibrated = false;

        // Resync the ramp to where we actually are right now, not whatever
        // stale target was last held - avoids a jump at the first step.
        positionTargetInMotorFrame = positionRad;
        positionTargetKnown = true;
        calStartPositionRad = positionRad;
    }

    // Advances this axis's own homing sweep by one step. Call every tick
    // while calibrating; safe to call repeatedly once phase is DONE/FAILED
    // (just holds still).
    void calibrateStep()
    {
        updateProxSensor();
        const bool triggered = (bool)readPin();
        const float travelRad = positionTargetInMotorFrame - calStartPositionRad;

        // Every seeking phase is bounded by the same known ~60 deg neighborhood
        // around the start - past that with no trigger, stop rather than
        // keep driving. Never reverses direction.
        if (calPhase != CalPhase::DONE && calPhase != CalPhase::FAILED && calPhase != CalPhase::IDLE
            && fabsf(travelRad) >= CAL_SEARCH_LIMIT_RAD)
        {
            calPhase = CalPhase::FAILED;
            return;
        }

        switch (calPhase)
        {
        case CalPhase::SEEK_ENTER:
            if (!triggered)
                rampPosition(dir);
            else
            {
                captureEdge();
                calPhase = CalPhase::SEEK_EXIT_FAR;
            }
            break;

        case CalPhase::SEEK_EXIT_FAR:
            if (triggered)
                rampPosition(dir);
            else
            {
                captureEdge();
                calPhase = CalPhase::SEEK_ENTER_BACK;
            }
            break;

        case CalPhase::SEEK_ENTER_BACK:
            if (!triggered)
                rampPosition((int8_t)-dir);
            else
            {
                captureEdge();
                calPhase = CalPhase::SEEK_EXIT_NEAR;
            }
            break;

        case CalPhase::SEEK_EXIT_NEAR:
            if (triggered)
                rampPosition((int8_t)-dir);
            else
            {
                captureEdge();
                calOffsetRad = (calEdgeAngle[0] + calEdgeAngle[1] + calEdgeAngle[2] + calEdgeAngle[3]) * 0.25f;
                calibrated = true;
                calPhase = CalPhase::DONE;
            }
            break;

        case CalPhase::DONE:
        case CalPhase::FAILED:
        case CalPhase::IDLE:
        default:
            hold();
            break;
        }
    }

    // Holds at the current target, no side effects otherwise - used to park
    // an axis that has reached a phase boundary ahead of its partner.
    // Position control only, same as everything else here.
    void hold()
    {
        setPosition(positionTargetInMotorFrame);
    }

    // Body frame (joint-facing, what the host commands) <-> motor frame
    // (dir-corrected, calibration-offset-corrected, what goes out over CAN).
    float motorToBodyFrame(float motorRad) const
    {
        return (motorRad - calOffsetRad) / dir;
    }

    float bodyToMotorFrame(float bodyRad) const
    {
        return bodyRad * dir + calOffsetRad;
    }


    // ------------------------------------------------------------------------
    // Parse received CAN frame
    // ------------------------------------------------------------------------

    void parse(const CAN_message_t &msg)
    {
        if (msg.id != MASTER_CAN_ID ||
            msg.len != CAN_FRAME_LEN)
        {
            return;
        }

        lastCommand = msg.buf[0];

        switch (lastCommand)
        {
            case CMD_ENABLE:
            {
                lastResult = msg.buf[1];

                if (lastResult == 0)
                {
                    enabled = true;
                    enabledKnown = true;
                }
                else
                {
                    enabled = false;
                    enabledKnown = false;
                    queueResultError();
                }

                break;
            }


            case CMD_DISABLE:
            {
                lastResult = msg.buf[1];

                enabled = false;
                controlActive = false;

                if (lastResult == 0)
                    enabledKnown = true;
                else
                {
                    enabledKnown = false;
                    queueResultError();
                }

                break;
            }


            case CMD_STOP_CONTROL:
            {
                lastResult = msg.buf[1];
                controlActive = false;

                if (lastResult != 0)
                    queueResultError();

                break;
            }


            case CMD_TORQUE:
            case CMD_SPEED:
            case CMD_POSITION:
            {
                lastResult = msg.buf[1];

                if (lastResult == 0)
                {
                    parseControlFeedback(msg);
                    controlActive = true;
                }
                else
                {
                    feedbackKnown = false;
                    controlActive = false;
                    queueResultError();
                }

                break;
            }


            case CMD_GET_FAULT:
            {
                lastResult = msg.buf[1];

                if (lastResult == 0)
                {
                    fault = msg.buf[2];
                    faultKnown = true;

                    queuedFault = fault;
                    faultPrintPending = true;

                    if (fault != 0)
                    {
                        enabled = false;
                        enabledKnown = true;
                        controlActive = false;
                    }
                }
                else
                {
                    faultKnown = false;
                    queueResultError();
                }

                break;
            }


            case CMD_CLEAR_FAULT:
            {
                lastResult = msg.buf[1];

                if (lastResult == 0)
                {
                    fault = 0;
                    faultKnown = true;
                }
                else
                {
                    faultKnown = false;
                    queueResultError();
                }

                break;
            }


            case CMD_GET_INDICATOR:
            {
                uint8_t indicatorID = msg.buf[1];

                lastResult = msg.buf[2];

                if (lastResult != 0)
                {
                    queueResultError();
                    break;
                }

                if (indicatorID == IND_SHAFT_ANGLE)
                {
                    shaftAngleRad = readFloat(msg.buf + 4);
                    shaftAngleKnown = true;

                    if (!positionTargetKnown)
                    {
                        positionTargetInMotorFrame = shaftAngleRad;
                        positionTargetKnown = true;
                    }
                }

                break;
            }
        }
    }


    // ------------------------------------------------------------------------
    // Call from loop(), not from a CAN interrupt
    // ------------------------------------------------------------------------

    void printErrors()
    {
        if (resultPrintPending)
        {
            resultPrintPending = false;

            Serial.print("Axis ");
            Serial.print(axisID);

            Serial.print(" CMD 0x");
            Serial.print(queuedCommand, HEX);

            Serial.print(" RES 0x");
            Serial.print(queuedResult, HEX);

            Serial.print(": ");

            switch (queuedResult)
            {
                case 0x01:
                    Serial.println("failure");
                    break;

                case 0x02:
                    Serial.println("unknown command");
                    break;

                case 0x03:
                    Serial.println("unknown CAN ID");
                    break;

                case 0x04:
                    Serial.println("read-only register");
                    break;

                case 0x05:
                    Serial.println("unknown register");
                    break;

                case 0x06:
                    Serial.println("string format error");
                    break;

                case 0x07:
                    Serial.println("data format error");
                    break;

                case 0x0B:
                    Serial.println("write-only register");
                    break;

                default:
                    Serial.println("unknown result");
                    break;
            }
        }


        if (faultPrintPending)
        {
            faultPrintPending = false;

            Serial.print("Axis ");
            Serial.print(axisID);
            Serial.print(" fault 0x");
            Serial.println(queuedFault, HEX);

            if (queuedFault == 0)
            {
                Serial.println("No fault");
                return;
            }

            if (queuedFault & 0x01)
                Serial.println("FOC frequency too high");

            if (queuedFault & 0x02)
                Serial.println("Over voltage");

            if (queuedFault & 0x04)
                Serial.println("Under voltage");

            if (queuedFault & 0x08)
                Serial.println("Over temperature");

            if (queuedFault & 0x10)
                Serial.println("Start failure");

            if (queuedFault & 0x40)
                Serial.println("Over current");

            if (queuedFault & 0x80)
                Serial.println("Software exception");
        }
    }


private:

    CanSend canSend;


    volatile uint8_t queuedCommand = 0;
    volatile uint8_t queuedResult = 0;
    volatile uint8_t queuedFault = 0;

    volatile bool resultPrintPending = false;
    volatile bool faultPrintPending = false;

    Bounce proxBounce;

    float calEdgeAngle[4] = {0, 0, 0, 0};
    uint8_t calEdgeCount = 0;

    void captureEdge()
    {
        if (calEdgeCount < 4)
            calEdgeAngle[calEdgeCount++] = positionRad;
    }

    // Ramps the held position target by one step and pushes it out - the
    // only control primitive calibration is allowed to use. No setVelocity/
    // setSpeed/setTorque once armed; position control only.
    void rampPosition(int8_t sign)
    {
        positionTargetInMotorFrame += CAL_STEP_RAD * sign;
        setPosition(positionTargetInMotorFrame);
    }


    bool canControl() const
    {
        return enabled &&
               enabledKnown &&
               !estopLatched &&
               (!faultKnown || fault == 0);
    }


    void sendCommand(uint8_t command)
    {
        CAN_message_t msg{};

        msg.id = MOTOR_CAN_ID;
        msg.len = CAN_FRAME_LEN;
        msg.buf[0] = command;

        canSend(msg);
    }


    void sendControl(
        uint8_t command,
        float value,
        uint32_t durationMs
    )
    {
        CAN_message_t msg{};

        msg.id = MOTOR_CAN_ID;
        msg.len = CAN_FRAME_LEN;

        msg.buf[0] = command;

        writeFloat(msg.buf + 1, value);
        writeU24(msg.buf + 5, durationMs);

        canSend(msg);
    }


    void parseControlFeedback(const CAN_message_t &msg)
    {
        uint16_t positionRaw =
            uint16_t(msg.buf[3]) |
            uint16_t(msg.buf[4]) << 8;

        uint16_t speedRaw =
            uint16_t(msg.buf[5]) << 4 |
            uint16_t(msg.buf[6]) >> 4;

        uint16_t currentRaw =
            uint16_t(msg.buf[6] & 0x0F) << 8 |
            uint16_t(msg.buf[7]);

        temperatureC = msg.buf[2];

        positionRad = (float(positionRaw) * 25.0f / 65535.0f - 12.5f);
 
        speedRadS = (float(speedRaw) * 130.0f / 4095.0f - 65.0f);

        speedRPM = speedRadS * RADS_TO_RPM;

        currentA = (float(currentRaw) * 450.0f / 4095.0f - 225.0f);

        feedbackKnown = true;
    }


    void queueResultError()
    {
        queuedCommand = lastCommand;
        queuedResult = lastResult;
        resultPrintPending = true;
    }


    static void writeU24(uint8_t *p, uint32_t value)
    {
        p[0] = uint8_t(value);
        p[1] = uint8_t(value >> 8);
        p[2] = uint8_t(value >> 16);
    }


    static void writeU32(uint8_t *p, uint32_t value)
    {
        p[0] = uint8_t(value);
        p[1] = uint8_t(value >> 8);
        p[2] = uint8_t(value >> 16);
        p[3] = uint8_t(value >> 24);
    }


    static uint32_t readU32(const uint8_t *p)
    {
        return uint32_t(p[0])
             | uint32_t(p[1]) << 8
             | uint32_t(p[2]) << 16
             | uint32_t(p[3]) << 24;
    }


    static void writeFloat(uint8_t *p, float value)
    {
        uint32_t raw;
        memcpy(&raw, &value, 4);
        writeU32(p, raw);
    }


    static float readFloat(const uint8_t *p)
    {
        uint32_t raw = readU32(p);
        float value;
        memcpy(&value, &raw, 4);
        return value;
    }
};




/*
CAN0 / CAN1 setup
FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> Can0;
FlexCAN_T4<CAN2, RX_SIZE_256, TX_SIZE_16> Can1;


void sendCan0(const CAN_message_t &msg)
{
    Can0.write(msg);
}


void sendCan1(const CAN_message_t &msg)
{
    Can1.write(msg);
}


MotorAxis axis0(0, 1, 2, sendCan0);
MotorAxis axis1(1, -1, 3, sendCan1);


void receiveCan0(const CAN_message_t &msg)
{
    axis0.parse(msg);
}


void receiveCan1(const CAN_message_t &msg)
{
    axis1.parse(msg);
}
Typical use
void loop()
{
    axis0.printErrors();
    axis1.printErrors();

    // Periodically query these:
    // axis0.getFault();
    // axis0.getShaftAngle();
}

Control:

axis0.enable();

axis0.setPosition(1.0f);

axis0.stopControl();
axis0.disable();

axis0.estop();
axis0.resetEstop();

Read feedback:

if (axis0.feedbackKnown)
{
    float position = axis0.positionRad;
    float velocity = axis0.speedRadS;
    float current = axis0.currentA;
}

if (axis0.shaftAngleKnown)
{
    float shaftAngle = axis0.shaftAngleRad;
}

printErrors() is separated from parse() so Serial is not called from a CAN receive interrupt.

*/
