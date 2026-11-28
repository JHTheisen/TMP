// Host-computed encoder-frame targets. GOTO uses the existing POSE controller;
// TRACK uses configured continuous rates through the same pulse service.
// No astronomy, sensor I/O or motor sign changes.
constexpr uint32_t CELESTIAL_LEASE_MS = 3000;
constexpr uint32_t CELESTIAL_MIN_UPDATE_MS = 100;
constexpr double CELESTIAL_MAX_TARGET_RATE_DPS = 1.0;
uint32_t celestialSequence = 0, celestialUpdatedAt = 0, celestialDeadlineMs = LEG_TIMEOUT_MS;
double celestialInitialErrors[2] = {}, celestialTimingAngles[2] = {};
double celestialPulsesPerDegree[2] = {};
int32_t celestialTimingSteps[2] = {};
bool celestialTimingKnown = false;
char celestialStopReason[240] = {};

// TRACK alone uses trajectory velocity plus a slow residual servo. Mechanical
// Provisional powered calibration; see CELESTIAL_TRACKING.md for evidence.
// These are STEP pulses/cradle degree, never positional gains or encoder scales.
constexpr double YAW_TRACK_PULSES_PER_DEG = 52.0;
constexpr double PITCH_TRACK_PULSES_PER_DEG = 67.2;
constexpr double CELESTIAL_RATE_FILTER_S = 2.0;
constexpr double CELESTIAL_RESIDUAL_FILTER_S = 10.0;
constexpr double CELESTIAL_RESIDUAL_GAIN = 0.02; // 1/s, outside the existing 0.1 deg noise band
constexpr double CELESTIAL_RESIDUAL_MAX_DPS = 0.01;
constexpr double CELESTIAL_RESIDUAL_RAMP_DPS2 = 0.002;
constexpr uint32_t CELESTIAL_RATE_SERVICE_MS = 100;
constexpr uint32_t CELESTIAL_TRACK_PROGRESS_MS = 60000;
constexpr uint32_t CELESTIAL_MIN_RATE_MILLIHZ = 5; // ESP32 FAS 16 MHz / uint32 tick interval
constexpr uint32_t CELESTIAL_RESTART_DWELL_MS = 250;
constexpr uint32_t CELESTIAL_STABLE_DWELL_MS = 10000;
constexpr double CELESTIAL_STABLE_ERROR_DEG = APPROACH_DEADBAND_DEG;
// A stationary axis may contribute at most this much untracked travel in one minute.
constexpr double CELESTIAL_STILL_RATE_DPS = 0.004 / 60.0;
constexpr uint32_t CELESTIAL_SLOW_PERIOD_US = 1000000;
struct CelestialTrackAxis {
    double conversion = 0, filteredError = 0, correction = 0;
    double progressPosition = 0, commandedTravel = 0;
    uint32_t servicedAt = 0, progressAt = 0, rateMilliHz = 0;
    uint32_t launchAt = 0, demandAt = 0, slowPauseAt = 0;
    int demandDirection = 0, observedDirection = 0;
    uint8_t observedMoves = 0;
    double residual = 0, observedPosition = 0, expectedTravel = 0;
    bool started = false;
    bool runConfirmed = false, startRetried = false;
    bool zeroStopping = false, restartPending = false;
    bool motionMissing = false, slowPause = false;
};
CelestialTrackAxis celestialTrackAxes[2];
double celestialTargetRate[2] = {};
bool celestialRateKnown = false;
uint32_t celestialRateLoggedAt = 0;
enum class TrackQuality { ACQUIRING, SETTLING, STABLE, BRAKING, RATE_LIMITED, NO_PROGRESS, FEEDBACK_LOST };
TrackQuality celestialQuality = TrackQuality::ACQUIRING;
uint32_t celestialStableSince = 0;
bool celestialStableWindow = false;
uint32_t celestialPointingId = 0, celestialPointingAt = 0;
void celestialRateTelemetry();

// All acquisition and tracking feedback uses the same calibrated encoder frame.
bool celestialControlFeedbackReady() { return fresh(millis()); }
void brakeCelestialTrackAxis(Axis &axis, uint32_t now, bool zeroRate = false,
                             const char *reason = "REVERSAL") {
    auto &track = celestialTrackAxes[axis.pitch ? 1 : 0];
    // FAS 1.2.7 emits the remaining long pause before ordinary deceleration.
    // At <=1 STEP/s stop scheduling pulses and drain the already queued work.
    // At higher applied speeds use normal ramp-down, with a wall-time limit.
    const uint32_t appliedUs = track.runConfirmed ? axis.motor->getPeriodInUsAfterCommandsCompleted() : 0;
    const uint32_t stopSteps = axis.motor->stepsToStop();
    const bool cancelPause = appliedUs >= CELESTIAL_SLOW_PERIOD_US;
    if (cancelPause) {
        // Queue-only draining needs no new ramp stop flag (which could poison
        // a later start). Issue at most one request for this zero transition.
        if (axis.motor->isRampGeneratorActive()) axis.motor->forceStop();
    } else axis.motor->stopMove();
    track.zeroStopping = zeroRate;
    track.restartPending = true;
    track.observedMoves = 0;
    track.motionMissing = false;
    track.slowPause = false;
    track.observedDirection = 0;
    axis.commandAt = now;
    setMotion(axis, zeroRate ? Motion::TRACK_ZERO : Motion::BRAKING);
    char line[300];
    snprintf(line, sizeof(line),
        "CELESTIAL_AXIS_STOP id=%lu axis=%s reason=%s method=%s last_mHz=%lu applied_period_us=%lu stop_steps=%lu start_ms=%lu timeout_ms=%lu running=%s\n",
        static_cast<unsigned long>(celestialId), axis.pitch ? "PITCH" : "YAW",
        zeroRate ? "ZERO_RATE" : reason, cancelPause ? "CANCEL_PAUSE" : "DECELERATE",
        static_cast<unsigned long>(track.rateMilliHz), static_cast<unsigned long>(appliedUs),
        static_cast<unsigned long>(stopSteps), static_cast<unsigned long>(now),
        static_cast<unsigned long>(BRAKING_TIMEOUT_MS), axis.motor->isRunning() ? "YES" : "NO");
    queueText(line);
}
void rejectCelestial(uint32_t id, const char *reason) {
    char line[320];
    snprintf(line, sizeof(line), "CELESTIAL_REJECTED id=%lu reason=%s\n",
        static_cast<unsigned long>(id), reason);
    queueText(line);
}
void stopCelestial(const char *reason, bool failed) {
    if (!celestialActive() || poseStopping) return;
    celestialFailed = failed;
    snprintf(celestialStopReason, sizeof(celestialStopReason), "%s", reason);
    beginPoseStop(celestialStopReason);
}
void celestialResult(const char *reason, bool latched) {
    char line[360];
    snprintf(line, sizeof(line), "CELESTIAL_RESULT id=%lu status=%s reason=%s\n",
        static_cast<unsigned long>(celestialId),
        celestialFailed || latched ? "FAILED" : "STOPPED", reason);
    queueText(line);
    celestialTracking = celestialFailed = false;
    celestialId = 0;
}

// Same displacement/profile/precision-tail model used by LEVEL/NORTH, applied
// independently to both original POSE profiles. No assumed gearbox conversion.
double celestialAxisSeconds(bool pitch, double error, double pulsesPerDegree) {
    const double speed = slewSpeed(pitch), acceleration = slewAcceleration(pitch);
    double seconds = milestone8::finiteSeconds(error * pulsesPerDegree, speed, acceleration);
    double remaining = fmin(error, brakingThreshold(pitch, speed / pulsesPerDegree) + SLEW_ENTRY_HYSTERESIS_DEG);
    for (unsigned n = 0; remaining > TOLERANCE_DEG; ++n) {
        if (n == milestone8::MAX_PREDICTED_CORRECTIONS) return NAN;
        const double pulses = fabs(static_cast<double>(correctionSteps(remaining, true, pitch)));
        seconds += milestone8::finiteSeconds(pulses, correctionSpeed(remaining, true), ACCELERATION) +
            PRECISION_OBSERVE_MS / 1000.0;
        const double next = fabs(remaining - pulses / pulsesPerDegree);
        if (!isfinite(next) || next >= remaining) return NAN;
        remaining = next;
    }
    return seconds + SETTLE_MS / 1000.0;
}
void celestialDeadline() {
    if (celestialTracking) return;
    double seconds = 0;
    for (unsigned n = 0; n < 2; ++n) {
        if (celestialInitialErrors[n] <= TOLERANCE_DEG) continue;
        if (celestialPulsesPerDegree[n] <= 0) return;
        const double axisSeconds = celestialAxisSeconds(n == 1,
            celestialInitialErrors[n], celestialPulsesPerDegree[n]);
        if (!isfinite(axisSeconds)) return;
        seconds = fmax(seconds, axisSeconds);
    }
    const double duration = ceil(2000 * seconds + 10000);
    if (!isfinite(duration) || duration >= 0x7fffffffUL) {
        stopCelestial("celestial timing estimate out of range"); return;
    }
    const uint32_t estimate = static_cast<uint32_t>(duration);
    if (!celestialTimingKnown || estimate > celestialDeadlineMs) {
        celestialTimingKnown = true;
        celestialDeadlineMs = std::max<uint32_t>(estimate, millis() - controlStartedAt + SETTLE_MS + 1000);
        char line[120];
        snprintf(line, sizeof(line), "CELESTIAL_DEADLINE id=%lu deadline_ms=%lu\n",
            static_cast<unsigned long>(celestialId), static_cast<unsigned long>(celestialDeadlineMs));
        queueText(line);
    }
}
void updateCelestialTiming(Axis &axis) {
    const unsigned index = axis.pitch ? 1 : 0;
    const double angle = axis.current - celestialTimingAngles[index];
    const double pulses = static_cast<double>(axis.motor->getCurrentPosition()) - celestialTimingSteps[index];
    if (fabs(angle) < DIRECTION_RESPONSE_DEG || fabs(pulses) < 8 ||
        pulses * angle * axisFeedbackStepSign(axis) <= 0) return;
    const double estimate = fabs(pulses / angle);
    if (celestialPulsesPerDegree[index] <= 0 || estimate > celestialPulsesPerDegree[index] * 1.1) {
        celestialPulsesPerDegree[index] = estimate;
        celestialDeadline();
    }
}
uint32_t celestialProgressTimeout(const Axis &axis) {
    const uint32_t existing = axis.motion == Motion::SLEW ? SLEW_PROGRESS_TIMEOUT_MS : PROGRESS_TIMEOUT_MS;
    const double conversion = celestialPulsesPerDegree[axis.pitch ? 1 : 0];
    if (conversion <= 0) return existing;
    const double pulses = 0.15 * conversion;
    double seconds;
    if (axis.motion == Motion::SLEW) {
        seconds = milestone8::finiteSeconds(pulses, slewSpeed(axis.pitch), slewAcceleration(axis.pitch));
    } else {
        const double burst = fmax(2.0, fabs(static_cast<double>(correctionSteps(axis.error, true, axis.pitch))));
        seconds = ceil(pulses / burst) * (milestone8::finiteSeconds(burst,
            correctionSpeed(axis.error, true), ACCELERATION) + PRECISION_OBSERVE_MS / 1000.0);
    }
    return isfinite(seconds) && seconds < 700000 ?
        std::max(existing, static_cast<uint32_t>(ceil(3000 * seconds + 1000))) : existing;
}
void celestialSafety() {
    if (!celestialActive() || poseStopping) return;
    const uint32_t now = millis();
    if (now - celestialUpdatedAt >= CELESTIAL_LEASE_MS) {
        stopCelestial("target update lease expired after 3000 ms"); return;
    }
    if (!fresh(now) || motionWatchdog.tripped()) {
        celestialQuality = TrackQuality::FEEDBACK_LOST;
        stopCelestial("encoder feedback/reference lost; recalibrate before retrying"); return;
    }
    const bool feedbackAvailable = celestialControlFeedbackReady();
    if (!celestialTracking && feedbackAvailable && now - controlStartedAt >= celestialDeadlineMs) {
        stopCelestial("celestial GOTO displacement/response deadline expired"); return;
    }
    const double currentPitch = physicalPitch();
    if (fabs(currentPitch) >= MAX_USABLE_PITCH_DEG || fabs(pitchAxis.target) >= MAX_USABLE_PITCH_DEG) {
        stopCelestial("pitch reached +/-75 degree guard"); return;
    }
}
void enterCelestialTracking() {
    if (!celestialActive() || poseStopping || celestialTracking) return;
    learnTimingResponse();
    // Acquisition timing estimates remain separate and cannot alter TRACK scale.
    celestialTrackAxes[0].conversion = YAW_TRACK_PULSES_PER_DEG;
    celestialTrackAxes[1].conversion = PITCH_TRACK_PULSES_PER_DEG;
    celestialTracking = true;
    celestialQuality = TrackQuality::SETTLING;
    celestialStableWindow = false;
    // Acquisition settled at a finite target; continuous TRACK never completes.
    yawAxis.settled = pitchAxis.settled = false;
    yawAxis.slewFinished = pitchAxis.slewFinished = true;
    phase = Phase::MOVING;
    char line[140];
    snprintf(line, sizeof(line), "CELESTIAL_TRACK id=%lu tolerance_deg=%.3f\n",
        static_cast<unsigned long>(celestialId), TOLERANCE_DEG);
    queueText(line);
    celestialRateLoggedAt = millis();
    celestialRateTelemetry();
}
void beginCelestial(uint32_t id, double yaw, double pitch) {
    if (!commandIdle() || !controlReady || !poseMotorsStopped()) {
        rejectCelestial(id, "stopped READY required; busy or abort latched"); return;
    }
    const char *reason = northUnavailableReason(millis());
    if (strcmp(reason, "usable") != 0) { rejectCelestial(id, reason); return; }
    if (!fresh(millis()) || !isfinite(physicalPitch()) || !isfinite(yaw) || !isfinite(pitch)) {
        rejectCelestial(id, "fresh finite encoder orientation and targets required"); return;
    }
    if (fabs(pitch) >= MAX_USABLE_PITCH_DEG || fabs(physicalPitch()) >= MAX_USABLE_PITCH_DEG) {
        rejectCelestial(id, "current and target pitch must be inside +/-75 degrees"); return;
    }
    // Preserve the shortest heading move without a fixed yaw travel envelope.
    const double targetYaw = heading.continuous + shortestDifference(yaw, orientation.heading);
    if (!feedbackWatchdogReady || !motionWatchdog.clearTripWhenStopped()) {
        rejectCelestial(id, "orientation watchdog unavailable"); return;
    }
    operation = Operation::CELESTIAL;
    poseActive = poseNeedsFeedback = true; poseStopping = false;
    finalPrinted = false; phase = Phase::MOVING;
    posePrecisionOnly = false; poseStoppedObserved = false;
    resetPoseAxis(yawAxis, targetYaw, 0); resetPoseAxis(pitchAxis, pitch, 0);
    yawRequired = true;
    carriageTarget = carriageMotor->getCurrentPosition(); carriagePending = false;
    yawRateCap = YAW_SLEW_SPEED_HZ; pitchRateCap = PITCH_SLEW_SPEED_HZ;
    plannedDurationSeconds = 0; timingLimited = false;
    settleSamples = 0; sawYawMotion = sawPitchMotion = concurrentMotion = concurrentThreeMotion = false;
    controlStartedAt = celestialUpdatedAt = millis(); lastControlSample = feedbackGeneration;
    celestialId = id; celestialSequence = 0; celestialTracking = celestialFailed = false;
    celestialQuality = TrackQuality::ACQUIRING; celestialStableWindow = false;
    celestialTrackAxes[0] = {}; celestialTrackAxes[1] = {};
    celestialTargetRate[0] = celestialTargetRate[1] = 0; celestialRateKnown = false;
    celestialTimingKnown = false; celestialDeadlineMs = LEG_TIMEOUT_MS;
    celestialInitialErrors[0] = fabs(yawAxis.error); celestialInitialErrors[1] = fabs(pitchAxis.error);
    celestialTimingAngles[0] = heading.continuous; celestialTimingAngles[1] = physicalPitch();
    celestialTimingSteps[0] = yawMotor->getCurrentPosition(); celestialTimingSteps[1] = pitchMotor->getCurrentPosition();
    celestialPulsesPerDegree[0] = yawPulsesPerDegree; celestialPulsesPerDegree[1] = pitchPulsesPerDegree;
    recordTimingStarts();
    if (!motionWatchdog.arm(lastFeedbackAt)) {
        stopCelestial("encoder feedback watchdog arm failed"); return;
    }
    char line[220];
    snprintf(line, sizeof(line), "CELESTIAL_ACCEPTED id=%lu deadline_ms=%lu yaw_target=%.5f pitch_target=%.5f lease_ms=%lu\n",
        static_cast<unsigned long>(id), static_cast<unsigned long>(celestialDeadlineMs), wrap360(yaw), pitch,
        static_cast<unsigned long>(CELESTIAL_LEASE_MS));
    queueText(line);
    celestialDeadline();
    celestialSafety();
}
void shiftCelestialTarget(Axis &axis, double target) {
    // Compensate the error history only for the externally commanded change.
    // Retain measured progress, direction checks, braking and correction state.
    const double oldError = axis.target - axis.current;
    const double newError = target - axis.current;
    const double magnitudeChange = fabs(newError) - fabs(oldError);
    axis.bestError = fmax(0.0, axis.bestError + magnitudeChange);
    axis.progressError = fmax(0.0, axis.progressError + magnitudeChange);
    axis.previousErrorMagnitude = fmax(0.0, axis.previousErrorMagnitude + magnitudeChange);
    axis.target = target; axis.error = newError;
}
void updateCelestial(uint32_t id, uint32_t sequence, double yaw, double pitch) {
    if (!celestialActive() || poseStopping || id != celestialId) {
        rejectCelestial(id, "no matching active celestial session"); return;
    }
    celestialSafety();
    if (poseStopping) return;
    if (!sequence || sequence <= celestialSequence) {
        rejectCelestial(id, "update sequence must increase"); return;
    }
    const uint32_t elapsed = millis() - celestialUpdatedAt;
    if (elapsed < CELESTIAL_MIN_UPDATE_MS) {
        rejectCelestial(id, "update interval below 100 ms"); return;
    }
    const double yawDelta = shortestDifference(yaw, wrap360(heading.first + yawAxis.target));
    const double pitchDelta = pitch - pitchAxis.target;
    const double allowed = elapsed * (CELESTIAL_MAX_TARGET_RATE_DPS / 1000.0) + 0.002;
    if (!isfinite(yaw) || !isfinite(pitch) || fabs(yawDelta) > allowed || fabs(pitchDelta) > allowed) {
        stopCelestial("target update exceeds 1 degree/s angular rate bound"); return;
    }
    const double targetYaw = yawAxis.target + yawDelta;
    if (fabs(pitch) >= MAX_USABLE_PITCH_DEG) {
        stopCelestial("updated target exceeds pitch travel guard"); return;
    }
    shiftCelestialTarget(yawAxis, targetYaw); shiftCelestialTarget(pitchAxis, pitch);
    const double seconds = elapsed / 1000.0;
    const double alpha = seconds / (CELESTIAL_RATE_FILTER_S + seconds);
    const double deltas[2] = {yawDelta, pitchDelta};
    for (unsigned index = 0; index < 2; ++index) {
        const double rate = deltas[index] / seconds;
        celestialTargetRate[index] = celestialRateKnown ?
            celestialTargetRate[index] + alpha * (rate - celestialTargetRate[index]) : rate;
    }
    celestialRateKnown = true;
    celestialSequence = sequence; celestialUpdatedAt = millis();
}

void serviceCelestialTrackAxis(Axis &axis, uint32_t now, uint32_t sampleAt) {
    const unsigned index = axis.pitch ? 1 : 0;
    auto &track = celestialTrackAxes[index];
    if (!celestialRateKnown) return;
    const bool serviceRate = !track.started || now - track.servicedAt >= CELESTIAL_RATE_SERVICE_MS;
    const double age = static_cast<int32_t>(sampleAt - celestialUpdatedAt) / 1000.0;
    track.residual = axis.error + celestialTargetRate[index] * age;
    double seconds = 0;
    if (serviceRate) {
        // Keep estimating the position correction while the motor queue is
        // braking, holding at zero, or waiting for launch acknowledgment.
        seconds = track.started ? fmin(0.25, (now - track.servicedAt) / 1000.0) : 0.1;
        track.started = true;
        track.servicedAt = now;
        track.filteredError += seconds / (CELESTIAL_RESIDUAL_FILTER_S + seconds) *
            (track.residual - track.filteredError);
        const double outsideNoise = fmax(0.0, fabs(track.filteredError) - APPROACH_DEADBAND_DEG);
        const double desired = copysign(fmin(CELESTIAL_RESIDUAL_MAX_DPS,
            outsideNoise * CELESTIAL_RESIDUAL_GAIN), track.filteredError);
        const double ramp = CELESTIAL_RESIDUAL_RAMP_DPS2 * seconds;
        track.correction += fmax(-ramp, fmin(ramp, desired - track.correction));
    }
    const double rate = fmax(-CELESTIAL_MAX_TARGET_RATE_DPS,
        fmin(CELESTIAL_MAX_TARGET_RATE_DPS, celestialTargetRate[index] + track.correction));
    const int direction = axisSlewStepDirection(rate, axis.pitch);
    const double requested = fmin(limitedSpeed(axis, slewSpeed(axis.pitch)) * 1000.0,
        fabs(rate) * track.conversion * 1000.0);
    // Preserve the hardware rate floor, including roundoff at exactly 5 mHz.
    const uint32_t milliHz = requested + 1e-9 >= CELESTIAL_MIN_RATE_MILLIHZ ?
        static_cast<uint32_t>(lround(requested)) : 0;
    const int demandDirection = milliHz ? direction : 0;
    if (demandDirection != track.demandDirection) {
        track.demandDirection = demandDirection;
        track.demandAt = now;
    }
    const bool demandSettled = now - track.demandAt >= CELESTIAL_RESTART_DWELL_MS;
    // The old queue must be empty and both encoders sampled after stopping
    // before a new schedule can start in either direction.
    if (axis.motion == Motion::BRAKING || track.zeroStopping || axis.finiteActive || axis.observing) {
        if (axis.motor->isRunning()) {
            if (now - axis.commandAt >= BRAKING_TIMEOUT_MS)
                stopCelestial(track.zeroStopping ? "TRACK zero-rate stop timed out" : "TRACK braking timed out");
            return;
        }
        if (!axis.observing) {
            axis.finiteActive = false; axis.observing = true; axis.stoppedAt = now;
            return;
        }
        if (!sampleAtOrAfter(sampleAt, axis.stoppedAt + PRECISION_OBSERVE_MS)) return;
        axis.observing = false;
        track.zeroStopping = track.runConfirmed = false;
        // No motion response is expected during an intentional long brake.
        track.progressAt = now; track.progressPosition = axis.current; track.commandedTravel = 0;
        setMotion(axis, Motion::TRACK_ZERO);
    }
    if (axis.motion == Motion::TRACK && !track.runConfirmed) {
        // runForward/Backward activates the ramp synchronously, not the queue.
        // A pending forceStop flag can consume that first run in FAS 1.2.7.
        // Queue execution (including zero-step pauses) confirms launch; a STEP
        // pulse is NOT required. Retry once only before that acknowledgment,
        // only when fully idle, and within the original bounded start window.
        if (axis.motor->isQueueRunning()) track.runConfirmed = true;
        else {
            if (now - axis.commandAt >= BRAKING_TIMEOUT_MS) {
                stopCelestial("TRACK motor failed to start"); return;
            }
            if (!axis.motor->isRunning() && now - track.launchAt >= PRECISION_OBSERVE_MS) {
                if (track.startRetried) { stopCelestial("TRACK motor failed to start"); return; }
                track.startRetried = true;
                track.launchAt = now;
                const int result = static_cast<int>(axis.slewDirection > 0 ?
                    axis.motor->runForward() : axis.motor->runBackward());
                if (result != static_cast<int>(MOVE_OK)) stopCelestial("TRACK continuous rate command rejected");
            }
            return;
        }
    }
    if (!serviceRate) return;
    const double nominal = celestialTargetRate[index];
    const int nominalDirection = axisSlewStepDirection(nominal, axis.pitch);
    const int observedDirection = fabs(nominal) > CELESTIAL_STILL_RATE_DPS &&
        axis.motion == Motion::TRACK && track.runConfirmed && axis.slewDirection == nominalDirection &&
        demandDirection == nominalDirection ? nominalDirection : 0;
    const double count = fabs(encoderReferences[index].degreesPerRevolution) / 4096.0;
    if (!observedDirection || observedDirection != track.observedDirection) {
        track.observedDirection = observedDirection;
        track.observedPosition = axis.current;
        track.expectedTravel = 0;
        track.observedMoves = 0;
        track.motionMissing = false;
    } else {
        const double progress = (axis.current - track.observedPosition) * observedDirection * axisFeedbackStepSign(axis);
        if (progress >= count * 0.99) {
            // A single noisy count at a boundary cannot prove following.
            if (track.observedMoves < 2) ++track.observedMoves;
            track.observedPosition = axis.current;
            track.expectedTravel = 0;
        } else {
            track.expectedTravel += fabs(nominal) * seconds;
        }
        // An encoder cannot prove a missing pulse before enough travel is due
        // to span a count, plus the spacing of a physical step.
        track.motionMissing = track.expectedTravel > count + 1.0 / track.conversion || progress <= -2 * count;
        if (track.motionMissing) track.observedMoves = 0;
    }
    // A moving target need not have shrinking residual error. Detect absent
    // measured motion instead, after enough commanded travel to distinguish it
    // from sensor resolution and legitimate sub-hertz step pauses. Keep the
    // residual filter/correction and telemetry independent of this stall check.
    if (!milliHz || axis.motion != Motion::TRACK || !track.runConfirmed ||
            (axis.current - track.progressPosition) * axisFeedbackStepSign(axis) * axis.slewDirection >= 0.1) {
        track.progressAt = now; track.progressPosition = axis.current; track.commandedTravel = 0;
    } else {
        track.commandedTravel += (track.rateMilliHz / 1000.0 / track.conversion) * seconds;
        if (track.commandedTravel >= 0.2 && now - track.progressAt >= CELESTIAL_TRACK_PROGRESS_MS) {
            stopCelestial("TRACK commanded motion has no measured response for 60000 ms"); return;
        }
    }
    if (!milliHz) {
        if (axis.motion == Motion::TRACK) brakeCelestialTrackAxis(axis, now, true);
        else if (axis.motion != Motion::TRACK_ZERO) setMotion(axis, Motion::TRACK_ZERO);
        return;
    }
    if (axis.motion == Motion::TRACK && !axis.motor->isRunning()) {
        if (now - axis.commandAt < PRECISION_OBSERVE_MS) return;
        stopCelestial("TRACK motor stopped unexpectedly"); return;
    }
    if (axis.motion == Motion::TRACK && direction != axis.slewDirection) {
        if (demandSettled) brakeCelestialTrackAxis(axis, now);
        return;
    }
    if (track.restartPending && !demandSettled) return;
    if (axis.motion == Motion::TRACK && track.runConfirmed) {
        const uint32_t appliedUs = axis.motor->getPeriodInUsAfterCommandsCompleted();
        const uint32_t desiredUs = 1000000000UL / milliHz;
        // Applying a rate cannot shorten an existing FAS pause. Only replace
        // it when a persistent, material speed change would save >=1 second.
        if (appliedUs > 2 * desiredUs && appliedUs - desiredUs >= CELESTIAL_SLOW_PERIOD_US) {
            if (!track.slowPause) { track.slowPauseAt = now; track.slowPause = true; }
            else if (now - track.slowPauseAt >= CELESTIAL_RESTART_DWELL_MS) {
                brakeCelestialTrackAxis(axis, now, false, "RATE_INCREASE"); return;
            }
        } else track.slowPause = false;
    }
    if (axis.motion == Motion::TRACK && track.rateMilliHz == milliHz) return;
    int result = axis.motor->setAcceleration(ACCELERATION);
    if (!result) result = axis.motor->setSpeedInMilliHz(milliHz);
    if (!result) {
        if (axis.motion == Motion::TRACK) axis.motor->applySpeedAcceleration();
        else result = static_cast<int>(direction > 0 ? axis.motor->runForward() : axis.motor->runBackward());
    }
    if (result != static_cast<int>(MOVE_OK)) { stopCelestial("TRACK continuous rate command rejected"); return; }
    track.rateMilliHz = milliHz;
    if (axis.motion != Motion::TRACK) {
        track.runConfirmed = track.startRetried = false;
        track.launchAt = now;
        axis.slewDirection = direction; axis.commandAt = now;
        setMotion(axis, Motion::TRACK);
        if (track.restartPending) {
            char line[150];
            snprintf(line, sizeof(line), "CELESTIAL_AXIS_RESTART id=%lu axis=%s direction=%d requested_mHz=%lu\n",
                static_cast<unsigned long>(celestialId), axis.pitch ? "PITCH" : "YAW", direction,
                static_cast<unsigned long>(milliHz));
            queueText(line);
            track.restartPending = false;
        }
    }
}

const char *celestialQualityName(TrackQuality quality) {
    switch (quality) {
    case TrackQuality::ACQUIRING: return "ACQUIRING";
    case TrackQuality::SETTLING: return "SETTLING";
    case TrackQuality::STABLE: return "STABLE";
    case TrackQuality::BRAKING: return "BRAKING";
    case TrackQuality::RATE_LIMITED: return "RATE_LIMITED";
    case TrackQuality::NO_PROGRESS: return "NO_PROGRESS";
    case TrackQuality::FEEDBACK_LOST: return "FEEDBACK_LOST";
    }
    return "UNKNOWN";
}

void updateCelestialQuality(uint32_t now) {
    bool ready = celestialRateKnown, braking = false, limited = false, missing = false;
    const Axis *axes[] = {&yawAxis, &pitchAxis};
    for (unsigned index = 0; index < 2; ++index) {
        const Axis &axis = *axes[index];
        const auto &track = celestialTrackAxes[index];
        const bool moving = fabs(celestialTargetRate[index]) > CELESTIAL_STILL_RATE_DPS;
        braking |= axis.motion == Motion::BRAKING || track.zeroStopping || axis.observing;
        limited |= moving && axis.motion == Motion::TRACK_ZERO;
        missing |= moving && track.motionMissing;
        ready &= fabs(track.residual) <= CELESTIAL_STABLE_ERROR_DEG && (moving ?
            axis.motion == Motion::TRACK && track.runConfirmed && !track.slowPause && track.observedDirection != 0 &&
            track.demandDirection == track.observedDirection && track.observedMoves >= 2 :
            !axis.motor->isRunning());
    }
    if (braking || limited || missing || !ready) celestialStableWindow = false;
    else if (!celestialStableWindow) { celestialStableWindow = true; celestialStableSince = now; }
    celestialQuality = braking ? TrackQuality::BRAKING : missing ? TrackQuality::NO_PROGRESS :
        limited ? TrackQuality::RATE_LIMITED :
        celestialStableWindow && now - celestialStableSince >= CELESTIAL_STABLE_DWELL_MS ?
            TrackQuality::STABLE : TrackQuality::SETTLING;
}

void serviceCelestialTracking(uint32_t now, uint32_t sampleAt) {
    celestialSafety();
    if (poseStopping || !celestialControlFeedbackReady()) return;
    const double seconds = (now - celestialUpdatedAt) / 1000.0;
    if (fabs(pitchAxis.target + celestialTargetRate[1] * seconds) >= MAX_USABLE_PITCH_DEG) {
        stopCelestial("extrapolated TRACK target exceeds pitch travel guard"); return;
    }
    serviceCelestialTrackAxis(yawAxis, now, sampleAt);
    if (!poseStopping) serviceCelestialTrackAxis(pitchAxis, now, sampleAt);
    if (!poseStopping) updateCelestialQuality(now);
}

void serviceCelestialPointing(uint32_t now) {
    if (!celestialPointingId) return;
    if (!commandIdle() || manualActive || !poseMotorsStopped() || now - celestialPointingAt >= 750) {
        rejectCelestial(celestialPointingId, "fresh stopped encoder pointing unavailable");
        celestialPointingId = 0;
        return;
    }
    const uint32_t after = celestialPointingAt + PRECISION_OBSERVE_MS;
    if (!fresh(now) || !sampleAtOrAfter(lastFeedbackAt, after)) return;
    char line[180];
    snprintf(line, sizeof(line), "CELESTIAL_POINTING id=%lu heading=%.5f pitch=%.5f age_ms=%lu\n",
        static_cast<unsigned long>(celestialPointingId), orientation.heading, physicalPitch(),
        static_cast<unsigned long>(now - lastFeedbackAt));
    celestialPointingId = 0;
    queueText(line);
}

bool executeCelestialCommand(char **tokens, unsigned count) {
    const bool start = strcmp(tokens[0], "CELESTIAL_GOTO") == 0;
    const bool sample = strcmp(tokens[0], "CELESTIAL_SAMPLE") == 0;
    if (!start && !sample && strcmp(tokens[0], "CELESTIAL_UPDATE") != 0) return false;
    int64_t parsedId = 0, parsedSequence = 0;
    if (count < 2 || !parseKeyframeInteger(tokens[1], 1, UINT32_MAX, parsedId)) {
        rejectCelestial(0, "positive uint32 session id required"); return true;
    }
    const uint32_t id = static_cast<uint32_t>(parsedId);
    if (sample) {
        if (count != 2 || !commandIdle() || manualActive || !poseMotorsStopped()) {
            rejectCelestial(id, "CELESTIAL_SAMPLE requires stopped READY");
        } else {
            celestialPointingId = id;
            celestialPointingAt = millis();
        }
        return true;
    }
    double yaw = 0, pitch = 0;
    if (count != (start ? 4U : 5U) ||
        (!start && !parseKeyframeInteger(tokens[2], 1, UINT32_MAX, parsedSequence)) ||
        !parseAngle(tokens[start ? 2 : 3], yaw) || !parseAngle(tokens[start ? 3 : 4], pitch)) {
        rejectCelestial(id, "use CELESTIAL_GOTO id yaw pitch or CELESTIAL_UPDATE id sequence yaw pitch"); return true;
    }
    if (start) beginCelestial(id, yaw, pitch);
    else updateCelestial(id, static_cast<uint32_t>(parsedSequence), yaw, pitch);
    return true;
}
void celestialRateTelemetry() {
    Axis *axes[2] = {&yawAxis, &pitchAxis};
    for (unsigned n = 0; n < 2; ++n) {
        const auto &track = celestialTrackAxes[n];
        const Axis &axis = *axes[n];
        // Signed STEP Hz; correction_dps uses the feedback angle convention.
        const double nominal = celestialTargetRate[n] * track.conversion * axisFeedbackStepSign(axis);
        const double correction = track.correction * track.conversion * axisFeedbackStepSign(axis);
        const double commanded = axis.motion == Motion::TRACK && !poseStopping ?
            static_cast<double>(axis.slewDirection) * track.rateMilliHz / 1000.0 : 0;
        char line[470];
        snprintf(line, sizeof(line),
            "CELESTIAL_RATE id=%lu axis=%s source=CONFIGURED pulses_per_degree=%.3f rate_known=%s feedback=%s target_dps=%.6f nominal_hz=%.6f correction_dps=%.6f correction_hz=%.6f commanded_hz=%.6f error_deg=%.5f residual_deg=%.5f applied_mHz=%ld\n",
            static_cast<unsigned long>(celestialId), n ? "PITCH" : "YAW", track.conversion,
            celestialRateKnown ? "YES" : "NO", "AS5600",
            celestialTargetRate[n], nominal, track.correction, correction, commanded, axis.error,
            track.residual, static_cast<long>(axis.motor->getCurrentSpeedInMilliHz()));
        queueText(line);
    }
}
void celestialTelemetry() {
    if (!celestialActive()) return;
    if (celestialTracking && millis() - celestialRateLoggedAt >= 2000) {
        celestialRateLoggedAt = millis();
        celestialRateTelemetry();
    }
    char line[650];
    const char *quality = poseStopping && celestialQuality != TrackQuality::FEEDBACK_LOST ? "STOPPING" :
        celestialQualityName(celestialQuality);
    snprintf(line, sizeof(line),
        "CELESTIAL_STATE id=%lu mode=%s yaw_target=%.5f pitch_target=%.5f yaw_error=%.5f pitch_error=%.5f lease_age_ms=%lu feedback=%s encoder=%s yaw_target_dps=%.6f pitch_target_dps=%.6f yaw_rate_ready=%s pitch_rate_ready=%s yaw_positive_step=%d pitch_positive_step=%d yaw_motor_mHz=%ld pitch_motor_mHz=%ld quality=%s yaw_actual=%.5f pitch_actual=%.5f\n",
        static_cast<unsigned long>(celestialId), poseStopping ? "STOPPING" : (celestialTracking ? "TRACK" : "GOTO"),
        wrap360(heading.first + yawAxis.target), pitchAxis.target, yawAxis.error, pitchAxis.error,
        static_cast<unsigned long>(millis() - celestialUpdatedAt), "AS5600",
        fresh(millis()) ? "AVAILABLE" : "UNAVAILABLE",
        celestialTargetRate[0], celestialTargetRate[1],
        celestialTrackAxes[0].conversion > 0 ? "YES" : "NO",
        celestialTrackAxes[1].conversion > 0 ? "YES" : "NO",
        axisFeedbackStepSign(yawAxis), axisFeedbackStepSign(pitchAxis),
        static_cast<long>(yawMotor->getCurrentSpeedInMilliHz()),
        static_cast<long>(pitchMotor->getCurrentSpeedInMilliHz()), quality, orientation.heading, physicalPitch());
    queueText(line);
}
