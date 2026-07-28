#pragma once

#include <Arduino.h>
#include <FlexCAN_T4.h>
#include <Bounce2.h>
#include <math.h>
#include <string.h>

#include "hexlink.h"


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


    // Shaft angle retrieved using indicator 0x13.
    //
    // shaftAngleKnown latches on the first reply and stays set - it answers
    // "has this axis ever reported an angle", not "is a request outstanding".
    // It used to be cleared on every getShaftAngle(), which was fine when the
    // only caller was a 200ms retry, but tick() now polls it every tick while
    // disabled: a flag that spends most of its life false between request and
    // reply would make enable() fail at random. Staleness is lastShaftAngleMs'
    // job instead.
    volatile float shaftAngleRad = 0;
    volatile bool shaftAngleKnown = false;
    volatile uint32_t lastShaftAngleMs = 0;

    // How old a shaft-angle reading may be and still be armed against. Polling
    // runs at 1kHz, so this only ever trips when the CAN link to the driver has
    // actually stopped answering - which is exactly when arming against the
    // last known angle would be dangerous.
    static constexpr uint32_t SHAFT_ANGLE_MAX_AGE_MS = 50;

    bool shaftAngleFresh() const
    {
        return shaftAngleKnown && (millis() - lastShaftAngleMs) <= SHAFT_ANGLE_MAX_AGE_MS;
    }

    // Commanded position, already dir-corrected (motor frame, not joint frame).
    // Latched to the measured shaft angle the moment it's first known, so an
    // axis always starts by holding exactly where it physically is - bumpless.
    // setPositionTarget() (from a user theta update or a trajectory row) merely
    // overwrites it from then on; tick() is what actually pushes it out over
    // CAN each cycle.
    volatile float positionTargetInMotorFrame = 0;
    volatile bool positionTargetKnown = false;

    // Feedforward velocity target (motor frame) for controller mode 3.
    // Zero for anything that isn't trajectory playback (static holds have
    // no reference motion).
    volatile float velocityTargetInMotorFrame = 0;

    // Filtered velocity estimate (from positionRad) used by controller
    // modes 2/3 - see updateVelocityEstimate().
    volatile float velocityEstRadS = 0;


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

        // Fresh, not merely ever-seen. tick() polls the angle every tick while
        // disabled, so this only fails when the driver has actually stopped
        // answering - and arming against an angle from a dead link is the one
        // case worth refusing outright.
        if (!shaftAngleFresh())
            return false;

        // Arm holding exactly where the axis physically is, not where it was
        // last told to go. Those differ by however far it drifted or was moved
        // by hand while disabled, and that difference would otherwise be handed
        // to the driver as instantaneous error the moment power came back.
        positionTargetInMotorFrame = shaftAngleRad;
        positionTargetKnown = true;

        // No leftover feedforward from whatever trajectory row was last loaded.
        velocityTargetInMotorFrame = 0.0f;

        enabled = false;
        enabledKnown = false;

        // Force the velocity filter to re-sync to whatever positionRad
        // actually is the next time parseControlFeedback() lands, instead of
        // computing a derivative against however long ago it was last fed.
        velocityFilterSeeded = false;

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
    // Controller modes, chosen by SuC.ino's params.controller (locked for the
    // session once armed - see SuC.ino):
    //   1     = position : CMD_POSITION passthrough, driver's own loop closes it.
    //   2, 3  = PD(+FF)  : vcmd = Kv*velRef + Kp*(posRef - posAct) + Kd*(velRef - velAct),
    //                      sent as CMD_SPEED. velRef is 0 for every manual
    //                      command (SET_THETA/PARK/STAGE/post-calibration) -
    //                      only trajectory playback ever sets it nonzero. So
    //                      with velRef=0 this is already plain PD; modes 2
    //                      and 3 were never actually different formulas, just
    //                      whether velRef happened to be fed in - Kv=0 (or an
    //                      idle velRef) gives you mode 2's behavior for free.
    //                      One shared branch, no separate mode-2-only formula
    //                      to drift out of sync with mode 3's.
    // velAct comes from updateVelocityEstimate() (a filtered derivative of
    // positionRad). Mode 1 never touches CMD_SPEED, modes 2/3 never touch
    // CMD_POSITION - never mixed within a mode.
    //
    // Calibration (calibrateStep()/hold()) always calls setPosition() directly,
    // completely bypassing tick()/controller mode - it stays position-only
    // regardless of which mode is selected. Not negotiable, see the endstop
    // incident this was born from.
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


    void setSpeed(float rpm, uint32_t durationMs = 0)
    {
        if (!canControl())
            return;

        sendControl(
            CMD_SPEED,
            rpm,
            durationMs
        );
    }


    // Hard safety clamp - independent of any gain tuning upstream (Kp/Kd/Kv
    // can be set arbitrarily by the host), this is the last line of defense
    // against commanding a runaway velocity.
    static constexpr float MAX_VELOCITY_RADS = 12.0f;

    // One control tick. Everything here assumes tick() runs at 1kHz, same as
    // the rest of the firmware.
    static constexpr float CONTROL_DT_S = 0.001f;

    void setVelocity(float radPerSec, uint32_t durationMs = 0)
    {
        radPerSec = constrain(radPerSec, -MAX_VELOCITY_RADS, MAX_VELOCITY_RADS);
        setSpeed(radPerSec * RADS_TO_RPM, durationMs);
    }


    // Overwrites the held position (and, for PD+FF's feedforward, velocity)
    // target - motor frame, already dir/offset-corrected. Call every time a
    // new user theta (or trajectory row) comes in; does not send anything by
    // itself, tick() does. velRadS defaults to 0 - every manual command site
    // passes it explicitly anyway (see cacheParam/applyBodyTheta/STAGE in
    // SuC.ino) so it's never accidentally left holding a stale nonzero value
    // from a previous trajectory row.
    void setPositionTarget(float rad, float velRadS = 0.0f)
    {
        positionTargetInMotorFrame = rad;
        velocityTargetInMotorFrame = velRadS;
        positionTargetKnown = true;
    }


    // Filtered derivative of positionRad, used as velAct by modes 2/3.
    // Discrete low-pass filtered difference, cutoff in Hz; assumes it's
    // called once per 1kHz control tick same as everything else here.
    // Baseline is seeded from positionRad's first real sample in
    // parseControlFeedback(), not here - see the comment there for why.
    // Safe to call before that's happened: positionRad and
    // filterPrevPositionRad share the same unfed default (0), so the delta
    // is 0 either way, never a spike.
    void updateVelocityEstimate(float cutoffHz)
    {
        const float yk = positionRad;
        const float wf = 2.0f * PI_F * cutoffHz;
        const float dt = CONTROL_DT_S;

        velocityEstRadS = ((yk - filterPrevPositionRad) * wf + filterPrevVelocityEstRadS) / (1.0f + wf * dt);
        filterPrevPositionRad = yk;
        filterPrevVelocityEstRadS = velocityEstRadS;
    }


    // Re-baselines the velocity filter to the current position with zero rate.
    //
    // Call this whenever the control loop has NOT been running for a while but
    // the axis has been moving anyway - calibration is the case that exists:
    // tickTask() returns early while homing, so updateVelocityEstimate() stops
    // being called while positionRad sweeps the whole search range. Without a
    // re-baseline, the first tick afterwards differentiates across that entire
    // gap in one step. At Fc=100 a 1 rad sweep comes out as
    //   (1.0 * 2*pi*100) / (1 + 2*pi*100*0.001) = ~386 rad/s
    // of phantom velocity, and the Kd term turns that straight into a
    // full-authority velocity command - i.e. the snap-to-zero that shows up in
    // controller 2 after calibration and never in controller 1, which does not
    // use this filter at all.
    void resyncVelocityEstimate()
    {
        filterPrevPositionRad = positionRad;
        filterPrevVelocityEstRadS = 0.0f;
        velocityEstRadS = 0.0f;
        velocityFilterSeeded = true;
    }


    // Call once per control cycle from tickTask(). No-op until a target
    // exists (either bumpless-latched from shaft angle or user-set).
    // controllerMode: 1/2/3, see block comment above - 2 and 3 share one
    // formula. Unrecognized values fall back to position mode (the safe
    // default).
    void tick(uint8_t controllerMode, float kp, float kd, float kv, float cutoffHz)
    {
        // Not controlling? Then spend the tick asking where the shaft is.
        //
        // A disabled driver returns no control feedback, so without this the
        // axis' idea of its own position freezes the instant it shuts down -
        // and anything that moves it meanwhile (drift, someone repositioning it
        // by hand) is invisible until it is armed again, at which point it
        // snaps to the stale target. Polling continuously means enable() always
        // has a current angle to latch onto.
        //
        // Costs nothing: the controlling path below also sends exactly one CAN
        // frame per tick, so the bus sees identical load either way. This
        // replaces the old 200ms SHAFT_ANGLE_RETRY_MS poll in SuC.ino, which
        // only ran until the first reading arrived and then stopped.
        if (!canControl())
        {
            getShaftAngle();
            return;
        }

        if (!positionTargetKnown)
            return;

        switch (controllerMode)
        {
        case 2:
        case 3:
        {
            updateVelocityEstimate(cutoffHz);
            const float velRef = velocityTargetInMotorFrame;
            const float vcmd = kv * velRef + kp * (positionTargetInMotorFrame - positionRad)
                            - kd * velocityEstRadS;//   + kd * (velRef - velocityEstRadS);
            setVelocity(vcmd);
            break;
        }

        case 1:
        default:
            setPosition(positionTargetInMotorFrame);
            break;
        }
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

    // Fire-and-forget request; the reply lands in parse(). Does NOT clear
    // shaftAngleKnown - see the declaration for why.
    void getShaftAngle()
    {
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

    // Defined in hexlink.h (shared with the master, which reports/gates on
    // this via CAL_STATUS/CAL_GATE) - alias so every existing CalPhase::X
    // reference in this file and in SuC.ino keeps working unchanged.
    using CalPhase = ::CalPhase;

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

    // Same mirroring for a rate (trajectory omega) - no offset term, a bias
    // in position doesn't affect its derivative.
    float bodyToMotorRate(float bodyRadPerSec) const
    {
        return bodyRadPerSec * dir;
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
                    lastShaftAngleMs = millis();

                    // Indicator 0x13 is "Mechanical Angle of Output Shaft",
                    // the same quantity the control frames report - so while
                    // disabled (the only time tick() polls it) this is the one
                    // live source of position there is, and STATUS tells the
                    // truth about a parked axis instead of repeating whatever
                    // it last read before shutting down. No contention: tick()
                    // polls only while NOT controlling, so this and
                    // parseControlFeedback() never both run.
                    positionRad = shaftAngleRad;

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

    // updateVelocityEstimate() filter state.
    bool velocityFilterSeeded = false;
    float filterPrevPositionRad = 0;
    float filterPrevVelocityEstRadS = 0;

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

        // First real sample since the last enable() becomes the velocity
        // filter's baseline - see updateVelocityEstimate(). Seeding here
        // (where real data actually lands) rather than inside tick()/
        // updateVelocityEstimate() (which runs every control cycle whether
        // or not real feedback exists yet) is what makes this reliable:
        // tick() would otherwise "use up" the one-time seed on a stale
        // positionRad before this axis is even armed.
        if (!velocityFilterSeeded)
        {
            filterPrevPositionRad = positionRad;
            filterPrevVelocityEstRadS = 0.0f;
            velocityFilterSeeded = true;
        }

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
