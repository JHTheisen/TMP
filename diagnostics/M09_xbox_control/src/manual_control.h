// Included inside main.cpp's private namespace. These profiles apply only to JOG.
struct ManualMotionProfile {
    uint32_t maxSpeedHz;      // STEP pulses/s at full stick
    int32_t acceleration;    // STEP pulses/s^2 when speeding up
    int32_t deceleration;    // STEP pulses/s^2 when slowing, stopping or reversing
    uint32_t easingSteps;     // FAS acceleration ramp near standstill (0 for constant acceleration)
};
constexpr ManualMotionProfile MANUAL_YAW{3200, 10500, 14000, 8};
constexpr ManualMotionProfile MANUAL_PITCH{3600, 11000, 15000, 8};
constexpr ManualMotionProfile MANUAL_HEIGHT{2800, 8000, 11000, 6};
constexpr uint32_t MANUAL_REVERSAL_SETTLE_MS = 20;
constexpr uint32_t MANUAL_SLOW_PAUSE_US = 50000;

void rejectManual(const char *reason) {
    queueText("MANUAL REJECTED: "); queueText(reason); queueText("\n");
}
bool manualMotorsStopped() {
    return yawMotor && pitchMotor && carriageMotor && !yawMotor->isRunning() &&
        !pitchMotor->isRunning() && !carriageMotor->isRunning();
}
bool manualReady() {
    if (!controlReady || !commandIdle() || !commandWatchdog.configured() || !manualMotorsStopped()) return false;
    // Drain any prior orientation-watchdog callback before this independent
    // manual session. A missing encoder watchdog never prevents manual readiness.
    if (motionWatchdog.configured()) {
        motionWatchdog.disarm();
        if (!motionWatchdog.clearTripWhenStopped()) return false;
    }
    return !commandWatchdog.tripped() || commandWatchdog.clearTripWhenStopped();
}
void completeManualSession(const char *reason) {
    pitchDirectionDiagnostics.checkPending = false;
    commandWatchdog.disarm();
    commandWatchdog.clearTripWhenStopped();
    // Restore the finite-motion/automatic ramp shape before handing off.
    for (auto *motor : {yawMotor, pitchMotor, carriageMotor}) motor->setLinearAcceleration(0);
    manualYaw = {}; manualPitch = {}; manualCarriage = {};
    manualActive = manualEnding = poseActive = carriagePending = false;
    finalPrinted = true; phase = Phase::COMPLETE;
    queueText("MANUAL STOPPED: "); queueText(reason); queueText("; rearm centered\n");
    if (startPendingOrientation()) return;
    queueText(manualReady() ? "M09 READY\n" : "M09 BUSY\n");
}
void stopManualSession(const char *reason) {
    // The independent command timer already stops lost commands. Reassert in
    // the foreground and drain the existing motor queue before allowing rearm.
    // The independent callback may already have forced every motor idle, so
    // isRunning() alone cannot tell us that coordinate confidence was lost.
    invalidateKeyframes(reason);
    stopMotors();
    completeManualSession(reason);
}
void beginManual() {
    if (!manualReady()) {
        rejectManual("motor control, stopped motors and command watchdog required"); return;
    }
    manualYaw = {}; manualPitch = {}; manualCarriage = {};
    pitchDirectionDiagnostics.checkPending = false;
    motionWatchdog.disarm();
    manualActive = true; manualEnding = false; finalPrinted = false;
    operation = Operation::MANUAL; phase = Phase::MANUAL;
    yawRequired = false;
    // A centered session has no continuous motion to abandon. Its command
    // lease starts before the first nonzero request can reach a motor.
    queueText("MANUAL READY: stream JOG yaw pitch carriage [-1000,1000]. STOP exits. X aborts.\n");
}
bool executeManualCommand(char **tokens, unsigned count) {
    if (strcmp(tokens[0], "STATUS") == 0 && count == 1) {
        queueText(phase == Phase::ABORTED ? "M09 ABORTED\n" :
            (manualActive ? "M09 MANUAL\n" : (manualReady() ? "M09 READY\n" : "M09 BUSY\n")));
        return true;
    }
    if (strcmp(tokens[0], "STOP") == 0 && count == 1) {
        cancelPendingOrientation();
        if (manualActive) {
            safety(); if (finalPrinted) return true;
            manualEnding = true;
            manualYaw.request = manualPitch.request = manualCarriage.request = 0;
            // Keep the lease until serviceManual actually issues braking to
            // every moving axis. Receiving zero alone has not stopped pulses.
        } else if (keyframeActive) stopKeyframe("operator STOP");
        else beginPoseStop();
        return true;
    }
    if (strcmp(tokens[0], "JOG") != 0) return false;
    double yaw = 0, pitch = 0, carriage = 0;
    // Older two-axis hosts explicitly request zero carriage velocity.
    if ((count != 3 && count != 4) || !parseAngle(tokens[1], yaw) || !parseAngle(tokens[2], pitch) ||
        (count == 4 && !parseAngle(tokens[3], carriage)) ||
        fabs(yaw) > 1000 || fabs(pitch) > 1000 || fabs(carriage) > 1000 ||
        trunc(yaw) != yaw || trunc(pitch) != pitch || trunc(carriage) != carriage) {
        rejectManual("use JOG integer_yaw integer_pitch [integer_carriage], each in [-1000,1000]"); return true;
    }
    if (!manualActive) {
        if (yaw != 0 || pitch != 0 || carriage != 0) rejectManual("first send JOG 0 0 0 from READY to arm");
        else beginManual();
        return true;
    }
    if (manualEnding) { rejectManual("stopping; wait for READY and rearm centered"); return true; }
    const uint32_t now = millis();
    // Check the old lease before publishing new requests or accepting a late
    // packet; timeout recovery always returns to a centered arming handshake.
    commandWatchdog.check(now); safety(); if (finalPrinted) return true;
    if (commandWatchdog.armed()) {
        commandWatchdog.recordFresh(now); safety(); if (finalPrinted) return true;
    } else if ((yaw != 0 || pitch != 0 || carriage != 0) && !commandWatchdog.arm(now)) {
        rejectManual("command watchdog unavailable; retry from stopped state"); return true;
    }
    manualYaw.request = static_cast<int>(yaw);
    manualPitch.request = static_cast<int>(pitch);
    manualCarriage.request = static_cast<int>(carriage);
    return true;
}
void failManualAxis(FastAccelStepper *motor, ManualAxis &manual, const char *name, const char *reason) {
    invalidateKeyframes(reason);
    if (motor->isRunning()) motor->forceStop();
    if (motor == pitchMotor) {
        pitchDirectionDiagnostics.checkPending = false;
        tracePitchDirection("FORCE_STOP");
    }
    manual.request = 0; manual.braking = true; manual.observing = false; manual.brakeAt = millis();
    manual.brakeFailed = true;
    queueText("MANUAL AXIS ERROR: "); queueText(name); queueText(" "); queueText(reason); queueText("\n");
    // This is not a fault latch. A later valid JOG may retry after the motor
    // has actually stopped and the existing reversal observation has elapsed.
}
bool serviceManualBraking(FastAccelStepper *motor, ManualAxis &manual, int requestedDirection, uint32_t rate,
                          const ManualMotionProfile &profile, const char *name, uint32_t now) {
    if (manual.braking) {
        if (motor->isRunning()) {
            if (now - manual.brakeAt >= BRAKING_TIMEOUT_MS)
                failManualAxis(motor, manual, name, "braking timeout; axis stopped");
            return true;
        }
        manual.braking = false; manual.direction = 0; manual.rate = 0; manual.runningObserved = false;
        manual.observing = true; manual.stoppedAt = now;
        if (motor == pitchMotor) tracePitchDirection("STOPPED");
        return true;
    }
    if (manual.observing) {
        const uint32_t settleMs = manualEnding || manual.brakeFailed ? PRECISION_OBSERVE_MS : MANUAL_REVERSAL_SETTLE_MS;
        if (now - manual.stoppedAt < settleMs) return true;
        manual.observing = false;
        manual.brakeFailed = false;
    }
    const bool stopRequested = manual.direction && requestedDirection != manual.direction;
    constexpr uint32_t crawlHz = 1000000 / MANUAL_SLOW_PAUSE_US;
    const bool leavingCrawl = manual.direction && manual.rate < crawlHz && rate >= crawlHz;
    if (stopRequested || leavingCrawl) {
        const bool rampActive = motor->isRampGeneratorActive();
        const uint32_t periodUs = rampActive ? motor->getPeriodInUsAfterCommandsCompleted() : 0;
        const bool cancelPause = periodUs >= MANUAL_SLOW_PAUSE_US && periodUs <= 1000000 && motor->stepsToStop() <= 1;
        if (cancelPause) {
            // At crawl speed FAS can spend another whole step period in a pause.
            // Drain queued commands and cancel the unqueued pause without resetting position.
            motor->forceStop();
        } else if (stopRequested) {
            if (motor->setAcceleration(profile.deceleration) != 0) {
                failManualAxis(motor, manual, name, "FastAccelStepper braking configuration rejected"); return true;
            }
            // stopMove() alone keeps the last applied acceleration in FAS 1.2.7.
            motor->applySpeedAcceleration();
            motor->stopMove();
        }
        if (stopRequested || cancelPause) {
            manual.braking = true; manual.brakeAt = now;
            if (motor == pitchMotor) {
                pitchDirectionDiagnostics.checkPending = false;
                tracePitchDirection(!stopRequested ? "RETIME_CRAWL" : (requestedDirection ? "BRAKE_REVERSE" : "BRAKE_ZERO"));
            }
            return true;
        }
    }
    const bool running = motor->isRunning();
    if (running) manual.runningObserved = true;
    if (manual.direction && !running) {
        if (!manual.runningObserved) return true;
        if (now - manual.startedAt < PRECISION_OBSERVE_MS) return true;
        failManualAxis(motor, manual, name, "continuous motor stopped unexpectedly"); return true;
    }
    return false;
}
void serviceManualAxis(FastAccelStepper *motor, ManualAxis &manual, const ManualMotionProfile &profile,
                       const char *name, uint32_t now) {
    const int requestedDirection = manual.request == 0 ? 0 : (manual.request > 0 ? 1 : -1);
    const uint32_t rate = requestedDirection
        ? std::max<uint32_t>(1, (std::abs(manual.request) * profile.maxSpeedHz + 500) / 1000) : 0;
    if (serviceManualBraking(motor, manual, requestedDirection, rate, profile, name, now) || !rate) return;
    if (manual.direction && rate == manual.rate) return;
    safety(); if (finalPrinted) return;

    // New settings affect the ramp at the end of FAS's queued pulses. Compare
    // there so a stick change mid-ramp uses the correct acceleration limit.
    const bool starting = !manual.direction;
    const int32_t plannedMilliHz = starting ? 0 : motor->getCurrentSpeedInMilliHz(false);
    const int32_t acceleration = static_cast<uint32_t>(std::abs(plannedMilliHz)) > rate * 1000
        ? profile.deceleration : profile.acceleration;
    if (motor->setAcceleration(acceleration) != 0 || motor->setSpeedInHz(rate) != 0) {
        failManualAxis(motor, manual, name, "FastAccelStepper configuration rejected"); return;
    }
    if (starting) {
        const bool pitch = motor == pitchMotor;
        const int direction = motor == carriageMotor ? requestedDirection : manualStepDirection(manual.request, pitch);
        motor->setLinearAcceleration(profile.easingSteps);
        const auto result = direction > 0 ? motor->runForward() : motor->runBackward();
        if (pitch) tracePitchDirection("RUN", direction > 0 ? "runForward" : "runBackward", static_cast<int>(result));
        if (result != MOVE_OK) {
            failManualAxis(motor, manual, name, "FastAccelStepper motion rejected"); return;
        }
        manual.direction = requestedDirection;
        manual.startedAt = now;
        manual.runningObserved = false;
        if (pitch) {
            pitchDirectionDiagnostics.checkAt = millis();
            pitchDirectionDiagnostics.checkPending = true;
        }
    } else {
        motor->applySpeedAcceleration();
    }
    manual.rate = rate;
}
void serviceManual() {
    safety(); if (finalPrinted) return;
    const uint32_t now = millis();
    serviceManualAxis(yawMotor, manualYaw, MANUAL_YAW, "YAW", now); safety(); if (finalPrinted) return;
    serviceManualAxis(pitchMotor, manualPitch, MANUAL_PITCH, "PITCH", now); safety(); if (finalPrinted) return;
    serviceManualAxis(carriageMotor, manualCarriage, MANUAL_HEIGHT, "CARRIAGE", now); safety(); if (finalPrinted) return;
    servicePitchDirectionCheck();
    const bool centered = !manualYaw.request && !manualPitch.request && !manualCarriage.request;
    if (centered && (!yawMotor->isRunning() || manualYaw.braking) &&
        (!pitchMotor->isRunning() || manualPitch.braking) && (!carriageMotor->isRunning() || manualCarriage.braking)) {
        // All moving axes have now received stopMove/forceStop. Their motor
        // queues brake independently; no more host commands are needed to stop.
        commandWatchdog.disarm();
    }
    if (manualEnding && centered && manualMotorsStopped() &&
        !manualYaw.braking && !manualPitch.braking && !manualCarriage.braking &&
        !manualYaw.observing && !manualPitch.observing && !manualCarriage.observing) {
        completeManualSession("motors stopped"); return;
    }
    if (now - lastDisplay >= 250) {
        lastDisplay = now;
        char line[260];
        snprintf(line, sizeof(line), "MANUAL_STATE yaw_cmd=%d pitch_cmd=%d carriage_cmd=%d heading=%.3f physical_pitch=%.3f yaw_hz=%.1f pitch_hz=%.1f carriage_hz=%.1f carriage_steps=%ld\n",
            manualYaw.request, manualPitch.request, manualCarriage.request, orientation.heading, physicalPitch(),
            yawMotor->getCurrentSpeedInMilliHz() / 1000.0, pitchMotor->getCurrentSpeedInMilliHz() / 1000.0,
            carriageMotor->getCurrentSpeedInMilliHz() / 1000.0,
            static_cast<long>(carriageMotor->getCurrentPosition()));
        queueText(line);
    }
}
