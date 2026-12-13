/*
 * Firmware for the discovery-drive satellite dish rotator.
 * Motor Controller - Manage the movement and safety of the motors.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "motor_controller.h"
#include "weather_poller.h"  // Include for wind safety integration

static float angleDiffDeg(float aDeg, float bDeg);  // signed, wrap-aware a - b in (-180, 180]; defined below

// =============================================================================
// CONSTRUCTOR AND INITIALIZATION
// =============================================================================

MotorSensorController::MotorSensorController(Preferences& prefs, INA219Manager& ina219Manager, Logger& logger) 
    : _preferences(prefs), ina219Manager(ina219Manager), _logger(logger) {
    
    // Create mutexes for thread-safe access
    _setPointMutex = xSemaphoreCreateMutex();
    _getAngleMutex = xSemaphoreCreateMutex();
    _correctedAngleMutex = xSemaphoreCreateMutex();
    _errorMutex = xSemaphoreCreateMutex();
    _el_startAngleMutex = xSemaphoreCreateMutex();
    _windStowMutex = xSemaphoreCreateMutex();
    _offsetMutex = xSemaphoreCreateMutex();
    _calMutex = xSemaphoreCreateMutex();
    
    // Initialize wind tracking
    _lastManualSetpointTime = millis();
}

void MotorSensorController::begin() {
    // Initialize per-axis configs and wire AxisState pointers FIRST: readFilteredAngle()
    // (called below to settle the angle filter) dereferences these pointers.
    _azCfg = { _pwm_pin_az, _ccw_pin_az, _az_hall_i2c_addr,
               &P_az, &I_az, &D_az, &MIN_AZ_SPEED, &_MIN_AZ_TOLERANCE,
               EMERGENCY_STOW_P_AZ, /*isAzimuth=*/true, /*invertDir=*/false };
    _elCfg = { _pwm_pin_el, _ccw_pin_el, _el_hall_i2c_addr,
               &P_el, &I_el, &D_el, &MIN_EL_SPEED, &_MIN_EL_TOLERANCE,
               EMERGENCY_STOW_P_EL, /*isAzimuth=*/false, /*invertDir=*/false };

    // Wire AxisState pointers to existing class-level members
    _az.setPointState   = &setPointState_az;
    _az.isMotorLatched  = &_isAzMotorLatched;
    _az.i2cErrorFlag    = &i2cErrorFlag_az;
    _az.i2cErrorCount   = &i2cErrorCount_az;
    _az.sensorReady     = &azSensorReady;
    _az.driveDir        = &_driveDirAz;
    _az.setpoint        = &_setpoint_az;
    _az.error           = &_error_az;
    _az.correctedAngle  = &_correctedAngle_az;

    _el.setPointState   = &setPointState_el;
    _el.isMotorLatched  = &_isElMotorLatched;
    _el.i2cErrorFlag    = &i2cErrorFlag_el;
    _el.i2cErrorCount   = &i2cErrorCount_el;
    _el.sensorReady     = &elSensorReady;
    _el.driveDir        = &_driveDirEl;
    _el.setpoint        = &_setpoint_el;
    _el.error           = &_error_el;
    _el.correctedAngle  = &_correctedAngle_el;

    // Load configuration parameters from preferences
    P_el = _preferences.getInt("P_el", 100);
    P_az = _preferences.getInt("P_az", 50);
    MIN_EL_SPEED = _preferences.getInt("MIN_EL_SPEED", 50);
    MIN_AZ_SPEED = _preferences.getInt("MIN_AZ_SPEED", 100);
    _MIN_AZ_TOLERANCE = _preferences.getFloat("MIN_AZ_TOL", 0.1);
    _MIN_EL_TOLERANCE = _preferences.getFloat("MIN_EL_TOL", 0.1);
    _maxPowerFaultAz = _preferences.getInt("MAX_PWR_AZ", 8);
    _maxPowerFaultEl = _preferences.getInt("MAX_PWR_EL", 7);
    _maxPowerFaultTotal = _preferences.getInt("MAX_PWR_TOT", 10);
    _minVoltageThreshold = _preferences.getInt("MIN_VOLTAGE", 6);
    I_el = _preferences.getFloat("I_el", 0.0f);
    I_az = _preferences.getFloat("I_az", 2.0f);
    D_el = _preferences.getFloat("D_el", 0.0f);
    D_az = _preferences.getFloat("D_az", 35.0f);
    _az_offset = _preferences.getFloat("az_offset", 0.0);
    _el_offset = _preferences.getFloat("el_offset", 0.0);
    _directionLockEnabled = _preferences.getBool("dirLock", true);
    _extendedElEnabled = _preferences.getBool("extendedEl", false);
    // Flip mode requires extended elevation; force off if extended is off, regardless
    // of stored value (defends against stale prefs from a previous session).
    _flipModeEnabled = _extendedElEnabled.load() && _preferences.getBool("flipMode", false);
    _autoHomeEnabled = _preferences.getBool("autoHome", false);
    _autoHomeTimeoutMs = _preferences.getInt("autoHomeMins", 3) * 60000UL;
    _smoothTrackingEnabled = _preferences.getBool("smoothTrack", false);
    _kalmanQ = _preferences.getFloat("smKalQ", 1.0f);
    _kalmanR = _preferences.getFloat("smKalR", 1.0f);
    MIN_SMOOTH_AZ_SPEED = _preferences.getInt("smMinAzSpd", 220);
    MIN_SMOOTH_EL_SPEED = _preferences.getInt("smMinElSpd", 220);
    _logger.info("Angle offsets loaded - AZ: " + String(_az_offset, 3) + "°, EL: " + String(_el_offset, 3) + "°");

    // Configure motor control pins
    pinMode(_pwm_pin_az, OUTPUT);
    digitalWrite(_pwm_pin_az, 1);
    pinMode(_pwm_pin_el, OUTPUT);
    digitalWrite(_pwm_pin_el, 1);
    pinMode(_ccw_pin_az, OUTPUT);
    digitalWrite(_ccw_pin_az, 0);
    pinMode(_ccw_pin_el, OUTPUT);
    digitalWrite(_ccw_pin_el, 0);

    // Set PWM Frequency
    analogWriteFrequency(_pwm_pin_az, FREQ);
    analogWriteFrequency(_pwm_pin_el, FREQ);

    // Load motor speed settings
    max_dual_motor_az_speed = _preferences.getInt("maxDMAzSpeed", MAX_AZ_SPEED);
    max_dual_motor_el_speed = _preferences.getInt("maxDMElSpeed", MAX_EL_SPEED);
    max_single_motor_az_speed = _preferences.getInt("maxSMAzSpeed", 0);
    max_single_motor_el_speed = _preferences.getInt("maxSMElSpeed", 0);
    // Each limit is a PWM value within [0, the axis' MIN speed]: correct and re-save
    // a saved value outside that range. Its percent is the saved one when that is
    // within 0..100 and gives exactly this PWM. Otherwise (no percent saved yet, or
    // older firmware changed the PWM since) the PWM wins and the percent is derived
    // from it. The percent is not written here, so an upgrade changes no stored PWM.
    for (int i = 0; i < 4; i++) {
        bool dualMotor = (i < 2);
        bool azimuth = (i % 2 == 0);
        std::atomic<int>& limit = maxSpeedLimit(dualMotor, azimuth);
        int saved = limit.load();
        int ceiling = maxSpeedCeiling(azimuth);
        int fixed = constrain(saved, 0, ceiling);
        if (fixed != saved) {
            limit = fixed;
            _preferences.putInt(maxSpeedKey(dualMotor, azimuth), fixed);
            _logger.warn(String(maxSpeedName(dualMotor, azimuth)) + " max speed: saved PWM " + String(saved) +
                         " outside [0, " + String(ceiling) + "] - corrected to " + String(fixed));
        }
        const char* pctKey = maxSpeedPctKey(dualMotor, azimuth);
        float savedPct = _preferences.isKey(pctKey) ? _preferences.getFloat(pctKey, NAN) : NAN;
        bool pctMatches = isfinite(savedPct) && savedPct >= 0.0f && savedPct <= 100.0f &&
                          maxSpeedPercentToPwm(savedPct, ceiling) == fixed;
        maxSpeedPercentRef(dualMotor, azimuth) = pctMatches ? savedPct : maxSpeedPwmToPercent(fixed, ceiling);
    }
    singleMotorMode = _preferences.getBool("singleMotorMode", false);

    // Check magnet presence for both sensors
    int az_magnetStatus = checkMagnetPresence(_az_hall_i2c_addr);
    delay(500);
    int el_magnetStatus = checkMagnetPresence(_el_hall_i2c_addr);

    // Log magnet status and latch magnetFault if no magnet. An unreadable sensor
    // (I2C failure) is NOT a fault: the axis stays not-ready (stopped) and its
    // start-up completes in serviceDeferredSensorInit() once the sensor answers.
    if (!applyMagnetStatus(_az, az_magnetStatus)) {
        _logger.warn("AZ SENSOR NOT RESPONDING ON I2C (0x" + String(_az_hall_i2c_addr, HEX) +
                     ") - AZ held until it responds");
    }
    if (!applyMagnetStatus(_el, el_magnetStatus)) {
        _logger.warn("EL SENSOR NOT RESPONDING ON I2C (0x" + String(_el_hall_i2c_addr, HEX) +
                     ") - EL held until it responds");
    }

    // Initialize azimuth positioning — run EMA filter multiple times to settle
    float degAngleAz = 0;
    for (int i = 0; i < _numAvg; i++) {
        degAngleAz = readFilteredAngle(_az_hall_i2c_addr, _az);
        delayMicroseconds(100);
    }
    _az_startAngle = 10; // Avoid 0 to prevent backlash switching between 0 and 359
    setCorrectedAngleAz(correctAngle(getAdjustedAzStartAngle(), degAngleAz));

    // Cable wrap: count and side of 180°, saved together under "az_wrap". The
    // first tracking call compares the dish with the restored side (see
    // calcIfNeedsUnwind()). Without a valid "az_wrap" the count comes from the
    // old "needs_unwind" key and the side from the first AZ reading.
    bool hadAzWrap = _preferences.isKey("az_wrap");
    int savedAzWrap = hadAzWrap ? _preferences.getInt("az_wrap", AZ_WRAP_UNKNOWN) : AZ_WRAP_UNKNOWN;
    int wrapCount = 0;
    int wrapSide = 0;
    if (decodeAzWrap(savedAzWrap, wrapCount, wrapSide)) {
        _azSide = wrapSide;
        _azWrapSaved = savedAzWrap;
        _azWrapLive = savedAzWrap;
        _logger.info("Cable wrap: restored count " + String(wrapCount) + ", side " +
                     String(wrapSide ? "high (> 180°)" : "low (<= 180°)"));
    } else {
        if (hadAzWrap) _logger.warn("Cable wrap: saved value " + String(savedAzWrap) + " is not valid - ignored");
        wrapCount = _preferences.getInt("needs_unwind", 0);
        _logger.info("Cable wrap: count " + String(wrapCount) +
                     ", side of 180° not saved - taken from the first AZ reading");
    }
    needs_unwind = wrapCount;
    _azWrapSavedCount = wrapCount;

    // Initialize elevation positioning — run EMA filter multiple times to settle
    float degAngleEl = 0;
    for (int i = 0; i < _numAvg; i++) {
        degAngleEl = readFilteredAngle(_el_hall_i2c_addr, _el);
        delayMicroseconds(100);
    }
    // Ready = STATUS confirmed, no sensor hold, and the angle filter seeded (seeding
    // needs 3 agreeing reads, so hold clear alone does not imply a valid angle).
    // angleFilterInitialized is read outside _getAngleMutex: before an axis is ready
    // only begin()/the control task call readFilteredAngle() for it (EL tare refuses
    // while not ready), and the flag never goes back to false.
    bool azReadyAtBoot = _az.magnetChecked && !i2cErrorFlag_az.load() && _az.angleFilterInitialized;
    bool elReadyAtBoot = _el.magnetChecked && !i2cErrorFlag_el.load() && _el.angleFilterInitialized;

    if (elReadyAtBoot || _preferences.isKey("el_cal")) {
        setElStartAngle(_preferences.getFloat("el_cal", degAngleEl));
        _logger.info("EL START ANGLE: " + String(getElStartAngle()));
    } else {
        // No stored tare and no valid EL reading: don't persist a bogus start angle;
        // use the first valid reading once EL becomes ready (same as a normal boot)
        _elStartAnglePending = true;
        _logger.warn("EL START ANGLE: pending - will be set from the first valid EL reading");
    }
    setCorrectedAngleEl(correctAngle(getAdjustedElStartAngle(), degAngleEl));

    unsigned long bootMs = millis();
    _az.lastNotReadyWarnMs = bootMs;
    _el.lastNotReadyWarnMs = bootMs;
    azSensorReady = azReadyAtBoot;
    elSensorReady = elReadyAtBoot;

    // Set home position (flip-mode aware so the dish doesn't slew to the wrong axis
    // pose at boot when flip mode was persisted on)
    setSetPointAzInternal(0);
    setSetPointElInternal(getHomeElInternal());

    // Initialize manual setpoint time
    _lastManualSetpointTime = millis();
}

// =============================================================================
// WEATHER INTEGRATION
// =============================================================================

void MotorSensorController::setWeatherPoller(WeatherPoller* weatherPoller) {
    _weatherPoller = weatherPoller;
    _logger.info("Weather poller integration enabled");
}

void MotorSensorController::setI2CMutex(SemaphoreHandle_t mutex) {
    _i2cMutex = mutex;
}

// =============================================================================
// MAIN CONTROL LOOPS
// =============================================================================

void MotorSensorController::runControlLoop() {
    // Measure real elapsed time for PID calculations
    unsigned long now = millis();
    float dt = PID_DT_DEFAULT;
    if (_lastControlLoopTime > 0) {
        dt = (now - _lastControlLoopTime) / 1000.0f;
        if (dt <= 0.0f) dt = PID_DT_DEFAULT;
        if (dt > PID_DT_MAX) dt = PID_DT_MAX;
    }
    _lastControlLoopTime = now;

    // Update wind stow status first
    updateWindStowStatus();

    // Update wind tracking status
    updateWindTrackingStatus();

    // Check auto-home after idle timeout
    checkAutoHome();

    // Read and process azimuth angle (single read + EMA filter)
    float degAngleAz = readFilteredAngle(_az_hall_i2c_addr, _az);
    setCorrectedAngleAz(correctAngle(getAdjustedAzStartAngle(), degAngleAz));

    // Skip unwind tracking until AZ has a real reading: a placeholder angle could
    // register a false 180° crossing and corrupt the saved cable-wrap count
    if (!calMode && azSensorReady.load()) {
        calcIfNeedsUnwind(getCorrectedAngleAz());
    }

    // Read and process elevation angle (single read + EMA filter)
    float degAngleEl = readFilteredAngle(_el_hall_i2c_addr, _el);
    setCorrectedAngleEl(correctAngle(getAdjustedElStartAngle(), degAngleEl));

    // Reset the I2C bus if a sensor has been unreadable for a sustained period
    serviceI2CBusRecovery();

    // Complete start-up of any axis whose sensor did not answer at boot
    serviceDeferredSensorInit(degAngleAz, degAngleEl);

    // Motion-state reset request from haltMotion()/setHardStop() (any task) or the
    // over-power backoff (safety task, core 0): drop the axis' Kalman velocity,
    // PID/ramp state and direction lock here, in the task that owns them. The
    // requester writes the new setpoint before the request bit, so taking the
    // bits BEFORE reading the setpoints guarantees the reset uses the new
    // setpoint. It is consumed before the hard-stop and force-stop returns
    // below, so it is never lost or delayed by them.
    uint8_t haltReq = _haltRequest.exchange(0);

    // Get current setpoints and update flags
    float current_setpoint_az = getSetPointAz();
    float current_setpoint_el = getSetPointEl();

    if (haltReq & HALT_AZ) resetAxisMotionState(_az, _kalmanAz, current_setpoint_az);
    if (haltReq & HALT_EL) resetAxisMotionState(_el, _kalmanEl, current_setpoint_el);

    // HARD STOP: motors off and their motion state held reset; setpoint update
    // flags are kept for after the release. Everything above (wind stow/tracking
    // status, sensor reads, unwind tracking, bus recovery, deferred sensor init)
    // and the cable-wrap saving in handleOscillationDetection() keep
    // running; the errors stay current for the status display and safety task.
    if (hardStop.load()) {
        setPWM(_pwm_pin_az, 255);
        setPWM(_pwm_pin_el, 255);
        _driveDirAz = 0;
        _driveDirEl = 0;
        _calJogAxis = CAL_JOG_NONE;   // setHardStop() has cancelled any jog (cancelCalJog())
        resetAxisMotionState(_az, _kalmanAz, current_setpoint_az);
        resetAxisMotionState(_el, _kalmanEl, current_setpoint_el);
        angle_shortest_error_az(current_setpoint_az, getCorrectedAngleAz());
        angle_error_el(current_setpoint_el, getCorrectedAngleEl());
        handleOscillationDetection();
        return;
    }

    // During force stop, keep motors halted and preserve update flags for when it expires
    // (the cable-wrap state is still saved: the dish can coast)
    unsigned long stopUntil = _forceStopUntil.load();
    if (stopUntil > 0 && millis() < stopUntil) {
        analogWrite(_pwm_pin_az, 255);
        analogWrite(_pwm_pin_el, 255);
        _driveDirAz = 0;
        _driveDirEl = 0;
        handleOscillationDetection();
        return;
    }

    bool setPointAzUpdated = _setPointAzUpdated;
    bool setPointElUpdated = _setPointElUpdated;

    // Reset update flags
    if (_setPointAzUpdated) _setPointAzUpdated = false;
    if (_setPointElUpdated) _setPointElUpdated = false;

    // Update direction lock tracking
    updateDirectionLock(current_setpoint_az, current_setpoint_el,
                        setPointAzUpdated, setPointElUpdated);

    // Calculate control errors
    angle_shortest_error_az(current_setpoint_az, getCorrectedAngleAz());
    angle_error_el(current_setpoint_el, getCorrectedAngleEl());

    // Execute control logic
    if (stopUntil > 0) _forceStopUntil = 0;
    if (calMode) {
        // Cal jogs bypass the controller: no known drive direction (no backoff)
        _driveDirAz = 0;
        _driveDirEl = 0;
        handleCalibrationMode();
    } else if (_smoothTrackingEnabled.load() && !_windStowActive) {
        // Smooth tracking: Kalman filter interpolates setpoint, P-controller drives motor
        // Seed Kalman from current setpoints if not yet initialized
        if (!_kalmanAz.initialized) kalmanUpdate(_kalmanAz, current_setpoint_az, true);
        if (!_kalmanEl.initialized) kalmanUpdate(_kalmanEl, current_setpoint_el, false);
        // Kalman predict every tick
        kalmanPredict(_kalmanAz, dt, true);
        kalmanPredict(_kalmanEl, dt, false);
        // Kalman update when setpoint changes
        if (setPointAzUpdated) kalmanUpdate(_kalmanAz, current_setpoint_az, true);
        if (setPointElUpdated) kalmanUpdate(_kalmanEl, current_setpoint_el, false);
        // Synthetic measurements: gently converge position back toward raw setpoint
        // when no real updates are arriving (prevents overshoot drift)
        float syntheticR = _kalmanR * KALMAN_SYNTHETIC_R_MULT;
        unsigned long now = millis();
        if (!setPointAzUpdated && _kalmanAz.lastUpdateMs > 0 &&
            (now - _kalmanAz.lastUpdateMs) > KALMAN_VEL_DECAY_MS) {
            kalmanUpdate(_kalmanAz, current_setpoint_az, true, syntheticR);
        }
        if (!setPointElUpdated && _kalmanEl.lastUpdateMs > 0 &&
            (now - _kalmanEl.lastUpdateMs) > KALMAN_VEL_DECAY_MS) {
            kalmanUpdate(_kalmanEl, current_setpoint_el, false, syntheticR);
        }
        // Recompute errors using Kalman-predicted position as the effective setpoint
        angle_shortest_error_az(_kalmanAz.pos, getCorrectedAngleAz());
        angle_error_el(_kalmanEl.pos, getCorrectedAngleEl());
        // Tolerance check — stop motor when within tolerance of Kalman target
        setPointState_az = (fabs(getErrorAz()) > _MIN_AZ_TOLERANCE);
        setPointState_el = (fabs(getErrorEl()) > _MIN_EL_TOLERANCE);
        // Direction lock override: keep motor active while tracking a moving target
        if (_directionLockEnabled.load()) {
            if (_az.dirLockDirection != 0) setPointState_az = true;
            if (_el.dirLockDirection != 0) setPointState_el = true;
        }
        // Unlatch when Kalman prediction moves error back above tolerance
        if (_isAzMotorLatched.load() && fabs(getErrorAz()) > _MIN_AZ_TOLERANCE) {
            _isAzMotorLatched = false;
            _az.prevError = 0;
        }
        if (_isElMotorLatched.load() && fabs(getErrorEl()) > _MIN_EL_TOLERANCE) {
            _isElMotorLatched = false;
            _el.prevError = 0;
        }
        // Latching (sign-flip overshoot detection)
        updateLatch(_azCfg, _az, setPointAzUpdated);
        updateLatch(_elCfg, _el, setPointElUpdated);
        // Single motor mode priority and speed limits
        updateMotorPriority(setPointAzUpdated, setPointElUpdated);
        actuateMotor(_azCfg, _az, MIN_SMOOTH_AZ_SPEED, dt);
        actuateMotor(_elCfg, _el, MIN_SMOOTH_EL_SPEED, dt);
    } else {
        updateMotorControl(current_setpoint_az, current_setpoint_el, setPointAzUpdated, setPointElUpdated);
        updateMotorPriority(setPointAzUpdated, setPointElUpdated);
        actuateMotor(_azCfg, _az, MIN_AZ_SPEED, dt);
        actuateMotor(_elCfg, _el, MIN_EL_SPEED, dt);
    }

    handleOscillationDetection();
}

void MotorSensorController::runSafetyLoop() {
    String errorText;
    errorText.reserve(256);
    bool hasNewErrors = false;

    // Check fault conditions
    if (badAngleFlag) {
        global_fault = true;
        errorText += "Bad angle.\n";
        hasNewErrors = true;
    }

    if (magnetFault) {
        global_fault = true;
        errorText += "MAGNET NOT DETECTED.\n";
        hasNewErrors = true;
    }

    // I2C sensor errors are intentionally NOT faults: the affected axis is held
    // (motor stopped) in actuateMotor() and resumes automatically when reads recover.

    // Check elevation bounds (if not in calibration mode)
    if (!calMode) {
        float currentEl = getCorrectedAngleEl();
        // Only check once EL has a real reading (the placeholder angle can sit in the forbidden range)
        if (elSensorReady.load() &&
            ((currentEl > 100 && currentEl < (_extendedElEnabled ? 250 : 350)) || isnan(currentEl))) {
            outOfBoundsFault = true;
        }

        if (outOfBoundsFault) {
            global_fault = true;
            errorText += "EL went out of bounds. Value: " + String(currentEl) + "\n";
            hasNewErrors = true;
        }
    }

    // Check azimuth over-spin
    if (!calMode) {
        // Load once atomically and use that value consistently
        int current_unwind = needs_unwind.load(std::memory_order_relaxed);

        if (abs(current_unwind) > 1) overSpinFault = true;

        if (overSpinFault) {
            global_fault = true;
            errorText += "Needs_unwind went beyond 1, AZ has over spun. Needs_unwind value: " + String(current_unwind) + "\n";
            hasNewErrors = true;
        }
    }

    // Motors are held (non-latching) while the INA219 is unavailable, except in wind stow.
    // The block itself is applied in isAxisMotionBlocked(); only log transitions here.
    bool ina219MotionBlock = !ina219Manager.isSensorAvailable() && !_windStowActive;
    if (ina219MotionBlock != _ina219MotionBlockLogged) {
        _ina219MotionBlockLogged = ina219MotionBlock;
        if (ina219MotionBlock) {
            _logger.warn("INA219 power monitor unavailable - motors held until it responds");
        } else {
            _logger.info("INA219 motor hold cleared - motor motion enabled");
        }
    }

    // Calibration jog power supervision: runs in cal mode whether or not a wind
    // stow is flagged (a jog drives its motor either way) and whatever is latched
    serviceCalJogPower();

    // Skip power and voltage checks during emergency wind stow
    if (!_windStowActive) {
        // Check power consumption (only when NOT in emergency wind stow)
        // Must exceed threshold continuously for OVER_POWER_FAULT_MS before faulting
        float powerValue = ina219Manager.getPower();
        bool azActive = isAxisDriven(true);
        bool elActive = isAxisDriven(false);
        int activePowerThreshold = powerThresholdFor(azActive, elActive);

        // Don't evaluate new power/voltage faults on untrusted data (see
        // arePowerChecksSuspended())
        bool dataStale = false;
        bool powerChecksSuspended = arePowerChecksSuspended(dataStale);

        if (dataStale) {
            unsigned long nowMs = millis();
            if (!_powerStaleLogged || nowMs - _lastPowerStaleLogMs >= POWER_STALE_LOG_INTERVAL_MS) {
                _powerStaleLogged = true;
                _lastPowerStaleLogMs = nowMs;
                if (!ina219Manager.isSensorAvailable()) {
                    _logger.warn("Power/voltage monitoring paused: INA219 not responding");
                } else {
                    _logger.warn("Power/voltage monitoring paused: INA219 has returned no valid sample for " +
                                 String(ina219Manager.getMsSinceValidSample()) + " ms");
                }
            }
        }

        if (calMode) {
            // Calibration mode: no normal over-power detection (the controller's
            // state does not describe a jog - jogs are supervised by
            // serviceCalJogPower()), and its timer must not carry over when cal
            // mode ends. A backoff still running ends with the fault it was heading for.
            if (_overPowerBackoff) {
                endOverPowerBackoff("OVER POWER: Backoff interrupted by calibration mode - fault latched");
            }
            _overPowerStartTime = 0;
            _overPowerPeakW = 0.0f;
        } else if (_overPowerBackoff) {
            // Axes are backing off before we throw the fault (supervised)
            serviceOverPowerBackoff(powerValue, powerChecksSuspended);
        } else if (overPowerFault) {
            // Already latched — don't re-run detection (would restart the backoff every pass)
            _overPowerStartTime = 0;
            _overPowerPeakW = 0.0f;
        } else if (powerChecksSuspended) {
            _overPowerStartTime = 0;
            _overPowerPeakW = 0.0f;
        } else {
            if (powerValue > activePowerThreshold) {
                if (_overPowerStartTime == 0) {
                    _overPowerStartTime = millis();
                    _overPowerPeakW = powerValue;
                } else {
                    if (powerValue > _overPowerPeakW) _overPowerPeakW = powerValue;
                    if (millis() - _overPowerStartTime >= OVER_POWER_FAULT_MS) {
                        // Sustained over-power detected — capture which threshold was
                        // exceeded and the highest power measured while above it
                        _overPowerFaultValue = activePowerThreshold;
                        _overPowerTripPowerW = _overPowerPeakW;
                        if (azActive && elActive) _overPowerFaultLabel = "TOTAL";
                        else if (azActive) _overPowerFaultLabel = "AZ";
                        else if (elActive) _overPowerFaultLabel = "EL";
                        else _overPowerFaultLabel = "TOTAL";

                        _logger.warn("OVER POWER: " + String(_overPowerFaultLabel) + " limit " +
                                     String(_overPowerFaultValue) + "W exceeded - measured " +
                                     String(_overPowerTripPowerW, 1) + "W. Backing off before faulting.");
                        startOverPowerBackoff(azActive, elActive);
                    }
                }
            } else {
                _overPowerStartTime = 0;
                _overPowerPeakW = 0.0f;
            }
        }

        if (overPowerFault) {
            global_fault = true;
            errorText += "Power exceeded the " + String(_overPowerFaultLabel) + " limit of " +
                         String(_overPowerFaultValue) + "W for over 1s: " + String(_overPowerTripPowerW, 1) +
                         "W when it tripped, " + String(powerValue, 1) + "W now. Rotator may be stuck or jammed. Make sure the stow bolt has been removed!\n";
            hasNewErrors = true;
        }

        // Check voltage level (only when NOT in emergency wind stow). Low voltage
        // is a temporary motor hold (applied in isAxisMotionBlocked()); repeated
        // holds escalate to the latched lowVoltageFault.
        float loadVoltageValue = ina219Manager.getLoadVoltage();
        float minVoltage = getMinVoltageThreshold();
        if (!lowVoltageFault) {
            unsigned long nowMs = millis();
            if (powerChecksSuspended) {
                // Untrusted data: make no decision either way - restart both
                // timers, keep the current hold state
                _lowVoltageBelowSince = 0;
                _lowVoltageOkSince = 0;
            } else if (!lowVoltageHold.load()) {
                if (loadVoltageValue < minVoltage) {
                    if (_lowVoltageBelowSince == 0) {
                        _lowVoltageBelowSince = nowMs;
                    } else if (nowMs - _lowVoltageBelowSince >= LOW_VOLTAGE_ENTRY_MS) {
                        // Enter the hold
                        _lowVoltageBelowSince = 0;
                        _lowVoltageOkSince = 0;
                        uint32_t holdCount = lowVoltageHoldCount.fetch_add(1) + 1;
                        if (_lowVoltageTrips == 0 || nowMs - _lowVoltageWindowStartMs > LOW_VOLTAGE_TRIP_WINDOW_MS) {
                            _lowVoltageWindowStartMs = nowMs;
                            _lowVoltageTrips = 1;
                        } else {
                            _lowVoltageTrips++;
                        }
                        if (_lowVoltageTrips >= LOW_VOLTAGE_MAX_TRIPS) {
                            // Supply cannot carry the motors: latch the fault, as before
                            lowVoltageFault = true;
                            lowVoltageHold = false;
                        } else {
                            lowVoltageHold = true;
                            _lowVoltageHoldStartMs = nowMs;
                            _lowVoltageLastLogMs = nowMs;
                            _logger.warn("LOW VOLTAGE: " + String(loadVoltageValue, 2) + "V is below the " +
                                         String(minVoltage, 2) + "V limit - motors held until the supply recovers (hold #" +
                                         String(holdCount) + ")");
                        }
                    }
                } else {
                    _lowVoltageBelowSince = 0;
                }
            } else {
                if (loadVoltageValue >= minVoltage + LOW_VOLTAGE_RECOVER_MARGIN_V) {
                    if (_lowVoltageOkSince == 0) {
                        _lowVoltageOkSince = nowMs;
                    } else if (nowMs - _lowVoltageOkSince >= LOW_VOLTAGE_RECOVER_MS) {
                        // Clear the hold (the trip window is kept)
                        lowVoltageHold = false;
                        _lowVoltageBelowSince = 0;
                        _lowVoltageOkSince = 0;
                        _logger.info("Supply voltage recovered (" + String(loadVoltageValue, 2) +
                                     "V) - low-voltage motor hold cleared after " +
                                     String((nowMs - _lowVoltageHoldStartMs) / 1000) + " s");
                    }
                } else {
                    _lowVoltageOkSince = 0;
                }
                if (lowVoltageHold.load() && nowMs - _lowVoltageLastLogMs >= LOW_VOLTAGE_LOG_INTERVAL_MS) {
                    _lowVoltageLastLogMs = nowMs;
                    _logger.warn("LOW VOLTAGE: still " + String(loadVoltageValue, 2) + "V (limit " +
                                 String(minVoltage, 2) + "V) - motors held for " +
                                 String((nowMs - _lowVoltageHoldStartMs) / 1000) + " s");
                }
            }
        }

        if (lowVoltageFault) {
            global_fault = true;
            errorText += "Voltage too low " + String(LOW_VOLTAGE_MAX_TRIPS) + " times within " +
                         String(LOW_VOLTAGE_TRIP_WINDOW_MS / 1000) +
                         " s - supply cannot carry the motors. Voltage: " + String(loadVoltageValue) + "V\n";
            hasNewErrors = true;
        }
    } else {
        // During emergency wind stow the normal power/voltage faults are not
        // evaluated; a power ceiling and a progress watchdog bound the attempt
        // instead (serviceWindStowWatchdog). Latched power faults stay latched
        // and are ignored for the stow by isFaultBlockingMotion().
        float powerValue = ina219Manager.getPower();
        float loadVoltageValue = ina219Manager.getLoadVoltage();
        
        // Power line: every STOW_POWER_LOG_DRIVEN_MS while a motor is driven, else
        // every STOW_POWER_LOG_IDLE_MS (a stowed dish can sit for hours), and at once
        // for a new stow or when the stow status changes (MOVING / STOWED / FAILED ... /
        // BLOCKED ...). _driveDirAz/El are set by the control task whenever it drives
        // an axis and 0 whenever it stops one.
        const char* stowStatus = getWindStowStatus();
        uint32_t stowGeneration = _windStowGeneration.load();
        bool stowDriven = _driveDirAz.load() != 0 || _driveDirEl.load() != 0;
        unsigned long stowLogInterval = stowDriven ? STOW_POWER_LOG_DRIVEN_MS : STOW_POWER_LOG_IDLE_MS;
        unsigned long stowLogNow = millis();
        if (stowGeneration != _stowPowerLogGeneration || strcmp(stowStatus, _stowPowerLogStatus) != 0 ||
            stowLogNow - _stowPowerLogMs >= stowLogInterval) {
            // lroundf: String(float, 0) pads to 2 characters (" 2")
            _logger.info("EMERGENCY STOW (" + String(stowStatus) + ") - Power: " + String(powerValue, 1) +
                         "W, Voltage: " + String(loadVoltageValue, 1) + "V (stow power ceiling " +
                         String(lroundf(STOW_POWER_LIMIT_FACTOR)) + "x normal limit)");
            _stowPowerLogMs = stowLogNow;
            _stowPowerLogGeneration = stowGeneration;
            safeCopy(_stowPowerLogStatus, stowStatus, sizeof(_stowPowerLogStatus));
        }

        // An over-power backoff interrupted by the stow ends here, with the
        // fault it was heading for
        if (_overPowerBackoff) {
            _overPowerBackoff = false;
            _overPowerBackoffAz = false;
            _overPowerBackoffEl = false;
            overPowerFault = true;
            _logger.warn("OVER POWER: Backoff interrupted by wind stow - fault latched");
        }
        _overPowerStartTime = 0;
        _overPowerPeakW = 0.0f;
        if (overPowerFault || lowVoltageFault) {
            global_fault = true;  // stays latched after the stow
        }

        // Low-voltage hold is not applied during the stow; evaluation starts
        // fresh after it (trip window and hold counter are kept)
        lowVoltageHold = false;
        _lowVoltageBelowSince = 0;
        _lowVoltageOkSince = 0;
    }

    serviceWindStowWatchdog();

    // Emergency stop on fault (except in calibration mode and wind tracking mode;
    // during a wind stow only for faults the stow may not override)
    if (global_fault && !calMode && (!_windStowActive || hasHardFault()) && !_windTrackingActive) {
        setPWM(_pwm_pin_el, 255);
        setPWM(_pwm_pin_az, 255);
        errorText += "EMERGENCY ALL STOP. RESTART ESP32 TO CLEAR FAULTS.\n";
        hasNewErrors = true;
        slowPrint(errorText, 0);
    }
}

// =============================================================================
// OVER-POWER BACKOFF (safety task)
// =============================================================================

// Sustained over-power detected. Each axis that was driven backs off
// OVER_POWER_BACKOFF_DEG against the direction the controller was driving it,
// if the pre-check passes; every other axis is stopped. If no axis can back
// off, the fault latches now.
void MotorSensorController::startOverPowerBackoff(bool azActive, bool elActive) {
    // Set first: blocks external setpoint changes while the targets go in
    _overPowerBackoff = true;
    _overPowerBackoffStart = millis();
    _overPowerBackoffAz = false;
    _overPowerBackoffEl = false;
    _backoffOverPowerStart = 0;
    uint8_t resetBits = 0;

    for (int i = 0; i < 2; i++) {
        bool az = (i == 0);
        const char* name = az ? "AZ" : "EL";
        if (!(az ? azActive : elActive)) {
            stopAxisForOverPower(az);
            continue;
        }

        int8_t dir = 0;
        float current = 0.0f;
        float target = 0.0f;
        String why;
        if (!prepareAxisBackoff(az, dir, current, target, why)) {
            _logger.warn("OVER POWER: " + String(name) + " backoff skipped - " + why);
            stopAxisForOverPower(az);
            continue;
        }

        _backoffPushDir[i] = dir;
        _backoffStartAngle[i] = current;
        _backoffProgress[i].valid = false;
        if (az) {
            setSetPointAzInternal(target);
            _overPowerBackoffAz = true;
            resetBits |= HALT_AZ;
        } else {
            setSetPointElInternal(target);
            _overPowerBackoffEl = true;
            resetBits |= HALT_EL;
        }
        _logger.warn("OVER POWER: Backing off " + String(name) + " " + String(current, 1) + "° -> " +
                     String(target, 1) + "° (was driving toward " + String(dir > 0 ? "increasing" : "decreasing") +
                     " angle)");
    }

    // The control task drops the backing-off axes' Kalman velocity, PID/ramp
    // state and direction lock (after the setpoints, see runControlLoop()), so
    // the momentum of the push cannot delay the reversal
    if (resetBits) _haltRequest.fetch_or(resetBits);

    if (!_overPowerBackoffAz && !_overPowerBackoffEl) {
        _logger.warn("OVER POWER: no axis can back off - faulting now");
        _overPowerBackoff = false;
        overPowerFault = true;
    }
}

// Pre-check for one axis. It needs a known drive direction, and the controller
// (same error maths as the control loop) must see the reverse target the short
// way: an error opposite to the push direction and at most
// OVER_POWER_BACKOFF_MAX_ERROR_DEG. Otherwise, e.g. when the AZ unwind logic
// would route the target the long way round (into the jam), it is skipped.
bool MotorSensorController::prepareAxisBackoff(bool az, int8_t& dir, float& current, float& target, String& why) {
    dir = (az ? _driveDirAz : _driveDirEl).load();
    if (dir == 0) {
        why = "drive direction unknown (motor not driven by the controller)";
        return false;
    }
    current = az ? getCorrectedAngleAz() : getCorrectedAngleEl();
    if (!isfinite(current)) {
        why = "angle unknown";
        return false;
    }

    float error;
    if (az) {
        target = fmod(current - dir * OVER_POWER_BACKOFF_DEG, 360.0f);
        if (target < 0) target += 360.0f;
        error = computeAzError(target, current);
    } else {
        float el = (current > 180.0f) ? current - 360.0f : current;
        float minEl = _extendedElEnabled ? -90.0f : 0.0f;
        target = constrain(el - dir * OVER_POWER_BACKOFF_DEG, minEl, 90.0f);
        if (fabsf(target - el) < OVER_POWER_BACKOFF_MIN_EL_TRAVEL_DEG) {
            why = "less than " + String(lroundf(OVER_POWER_BACKOFF_MIN_EL_TRAVEL_DEG)) + "° of travel left before the EL limit";
            return false;
        }
        error = computeElError(target, current);
    }

    if (!(error * dir < 0.0f) || fabsf(error) > OVER_POWER_BACKOFF_MAX_ERROR_DEG) {
        why = "reverse target not reachable the short way (controller error " + String(error, 1) + "°)";
        return false;
    }
    return true;
}

// Supervises a running backoff, every safety pass. Any abort ends the whole
// backoff at once (both axes stopped, fault latched); normal completion and the
// timeout end it as before.
void MotorSensorController::serviceOverPowerBackoff(float powerValue, bool powerChecksSuspended) {
    unsigned long now = millis();

    // d. Hard stop: the control task has already stopped the motors
    if (hardStop.load()) {
        endOverPowerBackoff("OVER POWER: Backoff cancelled by HARD STOP - fault latched");
        return;
    }

    bool azDriven = isAxisDriven(true);
    bool elDriven = isAxisDriven(false);

    // a. Power above the normal threshold for the axes driven now (as in the
    // normal detection), sustained, once the reversal and the INA219 average
    // have settled (not on untrusted data: b and c still apply then)
    if (now - _overPowerBackoffStart >= OVER_POWER_BACKOFF_SETTLE_MS && !powerChecksSuspended) {
        int threshold = powerThresholdFor(azDriven, elDriven);
        if (powerValue > threshold) {
            if (_backoffOverPowerStart == 0) {
                _backoffOverPowerStart = now;
                _backoffOverPowerPeakW = powerValue;
            } else {
                if (powerValue > _backoffOverPowerPeakW) _backoffOverPowerPeakW = powerValue;
                if (now - _backoffOverPowerStart >= OVER_POWER_FAULT_MS) {
                    // The latched fault text shows the highest power that led to the fault
                    if (_backoffOverPowerPeakW > _overPowerTripPowerW) _overPowerTripPowerW = _backoffOverPowerPeakW;
                    endOverPowerBackoff("OVER POWER: Backoff aborted - power " + String(powerValue, 1) + "W above " +
                                        String(threshold) + "W while backing off");
                    return;
                }
            }
        } else {
            _backoffOverPowerStart = 0;
        }
    } else {
        _backoffOverPowerStart = 0;
    }

    for (int i = 0; i < 2; i++) {
        bool az = (i == 0);
        if (!(az ? _overPowerBackoffAz : _overPowerBackoffEl)) continue;
        String name = az ? "AZ" : "EL";
        float angle = az ? getCorrectedAngleAz() : getCorrectedAngleEl();

        // b. No progress (same rule as the wind stow)
        if (axisProgressStalled(_backoffProgress[i], az ? azDriven : elDriven, angle, az ? getErrorAz() : getErrorEl())) {
            endOverPowerBackoff("OVER POWER: Backoff aborted - " + name + " moved less than " +
                                String(lroundf(STOW_PROGRESS_MIN_DEG)) + "° in " + String(STOW_PROGRESS_TIMEOUT_MS / 1000) + " s");
            return;
        }

        // c. Wrong way: moved further in the direction it was pushing
        float moved = angleDiffDeg(angle, _backoffStartAngle[i]);
        if (moved * _backoffPushDir[i] >= OVER_POWER_BACKOFF_WRONG_WAY_DEG) {
            endOverPowerBackoff("OVER POWER: Backoff aborted - " + name + " moved " + String(fabsf(moved), 1) +
                                "° further in the direction it was pushing");
            return;
        }
    }

    if (now - _overPowerBackoffStart >= OVER_POWER_BACKOFF_MS) {
        endOverPowerBackoff("OVER POWER: Backoff timed out - faulting anyway");
        return;
    }

    bool azDone = !_overPowerBackoffAz || _isAzMotorLatched.load() || !setPointState_az.load();
    bool elDone = !_overPowerBackoffEl || _isElMotorLatched.load() || !setPointState_el.load();
    if (azDone && elDone) {
        _logger.warn("OVER POWER: Backoff complete - now faulting");
        _overPowerBackoff = false;
        _overPowerBackoffAz = false;
        _overPowerBackoffEl = false;
        overPowerFault = true;
    }
}

// Abort or timeout: both axes stop and hold their present position (no stale
// backoff target is left to act on later), and the fault latches.
void MotorSensorController::endOverPowerBackoff(const String& message) {
    _logger.warn(message);
    stopAxisForOverPower(true);
    stopAxisForOverPower(false);
    _overPowerBackoff = false;
    _overPowerBackoffAz = false;
    _overPowerBackoffEl = false;
    _backoffOverPowerStart = 0;
    _backoffProgress[0].valid = false;
    _backoffProgress[1].valid = false;
    overPowerFault = true;
}

// Stop one axis for the over-power fault: latched, PWM off, and its present
// position as the setpoint with a reset of its motion state in the control
// task. Latching alone is not enough in smooth tracking, which unlatches as
// soon as the Kalman target (still moving into the jam) is out of tolerance.
void MotorSensorController::stopAxisForOverPower(bool az) {
    if (az) {
        _isAzMotorLatched = true;
        setPWM(_pwm_pin_az, 255);
    } else {
        _isElMotorLatched = true;
        setPWM(_pwm_pin_el, 255);
    }
    setSetpointsToPresentPosition(az, !az);
    _haltRequest.fetch_or(az ? HALT_AZ : HALT_EL);
}


// =============================================================================
// WIND SAFETY METHODS
// =============================================================================

void MotorSensorController::updateWindStowStatus() {
    if (_weatherPoller == nullptr) {
        return;
    }
    
    unsigned long currentTime = millis();
    if (currentTime - _lastWindStowUpdate < WIND_STOW_UPDATE_INTERVAL) {
        return;
    }
    _lastWindStowUpdate = currentTime;
    
    // Get all data atomically once
    WindSafetyData windSafetyData = _weatherPoller->getWindSafetyData();
    
    if (windSafetyData.emergencyStowActive) {
        bool activated = setWindStowActive(true, windSafetyData.stowReason, windSafetyData.currentStowDirection,
                                           windSafetyData.stowDirectionValid);
        // Wind direction unknown: hold AZ at its present position (once, at
        // activation; performWindStow() then leaves the AZ setpoint alone) rather
        // than let it finish an earlier move. If the AZ sensor is in hold or not
        // ready, its angle is not trustworthy: the setpoint is left as it is (the
        // axis is stopped by the hold anyway, and resumes toward that setpoint
        // when the hold clears).
        if (activated && !windSafetyData.stowDirectionValid &&
            !i2cErrorFlag_az.load() && azSensorReady.load()) {
            setSetPointAzInternal(getCorrectedAngleAz());
        }
        performWindStow();
    } else {
        setWindStowActive(false, "", 0.0);
    }
}


bool MotorSensorController::setWindStowActive(bool active, const char* reason, float direction, bool directionValid) {
    bool activated = false;
    if (_windStowMutex != NULL && xSemaphoreTake(_windStowMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        bool wasActive = _windStowActive;
        activated = active && !wasActive;

        if (active && !wasActive) {
            // New stow: one fresh attempt (failure flags cleared before the stow
            // becomes visible to the other tasks)
            _windStowFailedAz = false;
            _windStowFailedEl = false;
            _windStowGeneration.fetch_add(1);
            // The first refused position command of this stow is logged at once
            _windStowRefuseLogMs.store(0);
        }

        _windStowActive = active;
        safeCopy(_windStowReason, reason, sizeof(_windStowReason));
        _windStowDirection = direction;
        _windStowDirectionValid = directionValid;

        if (active && !wasActive) {
            if (directionValid) {
                _logger.warn("EMERGENCY WIND STOW ACTIVATED: " + String(reason) +
                           " - Moving to safe direction: " + String(direction, 1) + "°");
            } else {
                _logger.warn("EMERGENCY WIND STOW ACTIVATED: " + String(reason) +
                           " - wind direction unknown, AZ holds its current position, EL stowing");
            }
            _logger.warn("POWER SAFETY OVERRIDES ENABLED - power limits raised to a stow ceiling of " +
                         String(lroundf(STOW_POWER_LIMIT_FACTOR)) + "x normal, with stall detection (axis stopped if it moves less than " +
                         String(lroundf(STOW_PROGRESS_MIN_DEG)) + "° in " + String(STOW_PROGRESS_TIMEOUT_MS / 1000) + " s)");
            _logger.warn("Using emergency motor gains - AZ P=" + String(EMERGENCY_STOW_P_AZ) + 
                       ", EL P=" + String(EMERGENCY_STOW_P_EL));

            // Latched power/voltage faults are kept (ignored for the stow by
            // isFaultBlockingMotion()). The low-voltage hold is cleared (also
            // ignored by isAxisMotionBlocked() during the stow); its timers are
            // safety-task-only and are reset by runSafetyLoop().
            lowVoltageHold = false;
            
        } else if (!active && wasActive) {
            _windStowFailedAz = false;
            _windStowFailedEl = false;
            _logger.info("Emergency wind stow deactivated - normal operation and safety limits resumed");
        }
        
        xSemaphoreGive(_windStowMutex);
    }
    return activated;
}

void MotorSensorController::performWindStow() {
    if (!_windStowActive) {
        return;
    }

    // Copy values out under mutex, then release BEFORE taking _setPointMutex
    // (prevents nested mutex deadlock: _windStowMutex → _setPointMutex)
    float stowAz = 0.0f;
    float stowEl = 0.0f;
    bool azValid = false;
    bool gotValues = false;

    if (_windStowMutex != NULL && xSemaphoreTake(_windStowMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        stowAz = _windStowDirection;
        azValid = _windStowDirectionValid;
        stowEl = 0.0f;
        gotValues = true;
        xSemaphoreGive(_windStowMutex);
    }

    if (gotValues) {
        // Wind direction unknown: leave the AZ setpoint alone (EL still stows;
        // AZ was set to hold its position at activation, see updateWindStowStatus)
        if (azValid) setSetPointAzInternal(stowAz);
        setSetPointElInternal(stowEl);
    }
}

bool MotorSensorController::isWindStowActive() {
    return _windStowActive.load();
}

// NEW: Returns all wind stow data atomically under single mutex lock
WindStowState MotorSensorController::getWindStowState() {
    WindStowState state;

    if (_windStowMutex != NULL && xSemaphoreTake(_windStowMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        state.active = _windStowActive.load();
        safeCopy(state.reason, _windStowReason, sizeof(state.reason));
        state.direction = _windStowDirection;
        state.directionValid = _windStowDirectionValid;
        xSemaphoreGive(_windStowMutex);
    }

    return state;
}

bool MotorSensorController::hasHardFault() const {
    return badAngleFlag.load() || magnetFault.load() || outOfBoundsFault.load() || overSpinFault.load();
}

bool MotorSensorController::isFaultBlockingMotion() const {
    if (!global_fault.load()) return false;
    // A wind stow may move with only power faults latched (bounded by the stow
    // power ceiling and progress watchdog), never with a hard fault
    if (_windStowActive.load() && !calMode.load() && !hasHardFault()) return false;
    return true;
}

const char* MotorSensorController::getWindStowStatus() const {
    if (!_windStowActive.load()) return "";
    if (hardStop.load()) return "BLOCKED BY HARD STOP";
    if (hasHardFault()) return "BLOCKED BY FAULT";
    bool failedAz = _windStowFailedAz.load();
    bool failedEl = _windStowFailedEl.load();
    if (failedAz && failedEl) return "FAILED AZ+EL";
    if (failedAz) return "FAILED AZ";
    if (failedEl) return "FAILED EL";
    // MOVING while either axis still has to reach its stow position (also while
    // it is briefly stopped, e.g. by a sensor hold); STOWED once both are there
    bool azPending = setPointState_az.load() && !_isAzMotorLatched.load();
    bool elPending = setPointState_el.load() && !_isElMotorLatched.load();
    return (azPending || elPending) ? "MOVING" : "STOWED";
}

// INA219 data is not trusted for power/voltage decisions while every driven axis
// is stopped by a sensor hold (and for a settle time after it clears, so the
// INA219 averages refresh), or when the INA219 has produced no valid sample
// recently. If one axis is held but the other is driven, keep jam protection for
// the driven axis. An axis stopped only by the low-voltage hold still counts as
// driven here, otherwise a sensor hold on the other axis would freeze the voltage
// evaluation and the low-voltage hold could never clear. Safety task.
bool MotorSensorController::arePowerChecksSuspended(bool& dataStale, bool calJogDriven) {
    bool anyHold = i2cErrorFlag_az.load() || i2cErrorFlag_el.load();
    unsigned long lastHoldMs = _lastSensorHoldMs.load();
    bool holdRecent = _sensorHoldSeen.load() && (millis() - lastHoldMs < POWER_CHECK_SETTLE_MS);
    // A calibration jog drives its motor whatever the controller state says
    bool azWanted = calJogDriven || isAxisDriven(true, true);
    bool elWanted = calJogDriven || isAxisDriven(false, true);
    bool busSuspect = holdRecent && (!anyHold || (!azWanted && !elWanted));
    dataStale = !ina219Manager.isDataFresh(POWER_DATA_MAX_AGE_MS);
    return busSuspect || dataStale;
}

// Wind stow limits (safety task): progress watchdog per axis and a power
// ceiling. A failed axis is stopped for the rest of this stow
// (isAxisMotionBlocked); the next stow activation gets a fresh attempt.
void MotorSensorController::serviceWindStowWatchdog() {
    uint32_t generation = _windStowGeneration.load();
    bool newStow = (generation != _stowSeenGeneration);
    bool active = _windStowActive.load() && !calMode.load();
    if (newStow || !active) {
        _stowProgress[0].valid = false;
        _stowProgress[1].valid = false;
        _stowOverPowerStart = 0;
        if (newStow) {
            _stowSeenGeneration = generation;
            _stowBlockedLogged = false;
            _stowHardStopLogged = false;
        }
        if (!active) {
            _stowHardStopLogged = false;
            return;
        }
    }

    // The hard stop blocks the stow too. Nothing is evaluated while it is on, so
    // it can never mark an axis FAILED (the axes are not driven anyway, see
    // isAxisMotionBlocked()). Warn now and every STOW_HARD_STOP_LOG_MS. The
    // references are dropped, so after the release each axis still in the stow
    // gets a fresh progress window from where it stands.
    if (hardStop.load()) {
        unsigned long now = millis();
        if (!_stowHardStopLogged || now - _stowHardStopLogMs >= STOW_HARD_STOP_LOG_MS) {
            _stowHardStopLogged = true;
            _stowHardStopLogMs = now;
            _logger.warn("Wind stow required but HARD STOP is active - dish is not protected");
        }
        _stowProgress[0].valid = false;
        _stowProgress[1].valid = false;
        _stowOverPowerStart = 0;
        return;
    }
    _stowHardStopLogged = false;

    if (hasHardFault()) {
        if (!_stowBlockedLogged) {
            _stowBlockedLogged = true;
            _logger.error("WIND STOW BLOCKED by fault - rotator cannot move");
        }
        _stowProgress[0].valid = false;
        _stowProgress[1].valid = false;
        _stowOverPowerStart = 0;
        return;
    }

    checkStowAxisProgress(0, isAxisDriven(true), getCorrectedAngleAz(), getErrorAz(), "AZ", _windStowFailedAz);
    checkStowAxisProgress(1, isAxisDriven(false), getCorrectedAngleEl(), getErrorEl(), "EL", _windStowFailedEl);

    // Power ceiling: STOW_POWER_LIMIT_FACTOR x the normal threshold for the
    // axes being driven, sustained for OVER_POWER_FAULT_MS. No backoff move.
    bool dataStale = false;
    bool azDriven = isAxisDriven(true);
    bool elDriven = isAxisDriven(false);
    if (arePowerChecksSuspended(dataStale) || (!azDriven && !elDriven)) {
        _stowOverPowerStart = 0;
        return;
    }
    float ceiling = STOW_POWER_LIMIT_FACTOR * powerThresholdFor(azDriven, elDriven);
    float power = ina219Manager.getPower();
    if (power > ceiling) {
        unsigned long now = millis();
        if (_stowOverPowerStart == 0) {
            _stowOverPowerStart = now;
        } else if (now - _stowOverPowerStart >= OVER_POWER_FAULT_MS) {
            _stowOverPowerStart = 0;
            if (azDriven) _windStowFailedAz = true;
            if (elDriven) _windStowFailedEl = true;
            _logger.error("WIND STOW FAILED: power " + String(power, 1) + "W above the stow ceiling " +
                          String(ceiling, 1) + "W - motors stopped");
        }
    } else {
        _stowOverPowerStart = 0;
    }
}

// Progress watchdog for one axis (safety task). Runs while the axis is driven
// for the stow and still >= STOW_PROGRESS_MIN_ERROR_DEG from its target, so the
// slow final approach cannot trip it. The reference restarts whenever the axis
// is not driven (reached target, latched, sensor hold, ...).
void MotorSensorController::checkStowAxisProgress(int idx, bool driven, float angle, double error,
                                                  const char* name, std::atomic<bool>& failed) {
    if (failed.load()) {
        _stowProgress[idx].valid = false;
        return;
    }
    if (axisProgressStalled(_stowProgress[idx], driven, angle, error)) {
        failed = true;
        _logger.error("WIND STOW FAILED: " + String(name) + " moved less than " + String(lroundf(STOW_PROGRESS_MIN_DEG)) +
                      "° in " + String(STOW_PROGRESS_TIMEOUT_MS / 1000) + " s - axis stopped (possible jam)");
    }
}

// Progress rule shared by the stow and the over-power backoff (safety task).
// Returns true once a driven axis with >= STOW_PROGRESS_MIN_ERROR_DEG left has
// moved less than STOW_PROGRESS_MIN_DEG within STOW_PROGRESS_TIMEOUT_MS of its
// reference (the reference is then dropped). The reference restarts whenever
// the axis is not driven or close to its target.
bool MotorSensorController::axisProgressStalled(ProgressRef& ref, bool driven, float angle, double error) {
    if (!driven || isnan(angle) || isnan(error) || fabs(error) < STOW_PROGRESS_MIN_ERROR_DEG) {
        ref.valid = false;
        return false;
    }

    unsigned long now = millis();
    if (!ref.valid) {
        ref.valid = true;
        ref.angle = angle;
        ref.ms = now;
        return false;
    }

    // Wrap-aware: AZ crosses 0/360, and EL reads e.g. 359.9 for -0.1
    float moved = fabsf(angle - ref.angle);
    if (moved > 180.0f) moved = 360.0f - moved;

    if (moved >= STOW_PROGRESS_MIN_DEG) {
        ref.angle = angle;
        ref.ms = now;
    } else if (now - ref.ms >= STOW_PROGRESS_TIMEOUT_MS) {
        ref.valid = false;
        return true;
    }
    return false;
}


// =============================================================================
// WIND TRACKING METHODS
// =============================================================================

void MotorSensorController::updateWindTrackingStatus() {
    if (_weatherPoller == nullptr) {
        return;
    }
    
    unsigned long currentTime = millis();
    
    // Update wind tracking at regular intervals (every 10 seconds)
    if (currentTime - _lastWindTrackingUpdate < WIND_TRACKING_UPDATE_INTERVAL) {
        return;
    }
    _lastWindTrackingUpdate = currentTime;
    
    // Check if wind tracking should be active
    bool shouldActivate = shouldActivateWindTracking();
    
    if (shouldActivate && !_windTrackingActive) {
        _logger.info(">>> ACTIVATING wind tracking - 60 second timeout reached <<<");
        setWindTrackingActive(true);
        // Immediately perform wind tracking to move to current position
        _logger.debug("Calling performWindTracking() immediately after activation");
        performWindTracking();
    } else if (!shouldActivate && _windTrackingActive) {
        _logger.info(">>> DEACTIVATING wind tracking - conditions no longer met <<<");
        setWindTrackingActive(false);
    } else if (_windTrackingActive) {
        // Continue normal wind tracking
        _logger.debug("Continuing wind tracking (already active)");
        performWindTracking();
    }
}

bool MotorSensorController::shouldActivateWindTracking() {
    WeatherPoller* wp = _weatherPoller;  // Local copy
    if (wp == nullptr) {
        return false;
    }
    
    if (!wp->isWindBasedHomeEnabled()) {
        return false;
    }
    
    if (_windStowActive) {
        _logger.debug("Wind tracking blocked: Emergency wind stow active");
        return false;
    }
    
    if (calMode) {
        _logger.debug("Wind tracking blocked: Calibration mode active");
        return false;
    }

    if (hardStop.load()) {
        _logger.debug("Wind tracking blocked: HARD STOP active");
        return false;
    }

    unsigned long currentTime = millis();
    unsigned long timeSinceManual = currentTime - _lastManualSetpointTime;
    
    if (timeSinceManual < MANUAL_SETPOINT_TIMEOUT) {
        unsigned long remainingTime = MANUAL_SETPOINT_TIMEOUT - timeSinceManual;
        _logger.debug("Wind tracking blocked: Manual timeout not reached (" + 
                     String(timeSinceManual/1000) + "s elapsed, " + 
                     String(remainingTime/1000) + "s remaining)");
        return false;
    }
    
    if (!wp->isDataValid()) {
        _logger.debug("Wind tracking blocked: Weather data not valid");
        char error[sizeof(WeatherData::errorMessage)];
        wp->getLastError(error, sizeof(error));
        if (error[0] != '\0') {
            _logger.debug("  Weather error: " + String(error));
        }
        return false;
    }
    
    _logger.debug("Wind tracking CAN activate - all conditions met");
    return true;
}

void MotorSensorController::setWindTrackingActive(bool active) {
    bool wasActive = _windTrackingActive.load();
    _windTrackingActive = active;
    
    if (active && !wasActive) {
        // Reset the last direction to force movement on first activation
        _lastWindTrackingDirection = -999.0;  // Invalid direction to force first update
        _logger.info("Wind tracking ACTIVATED - will move to current wind home position");
        _logger.debug("Reset last wind direction to force initial movement");
    } else if (!active && wasActive) {
        _logger.info("Wind tracking DEACTIVATED");
    }
}

void MotorSensorController::performWindTracking() {
    if (!_windTrackingActive || _weatherPoller == nullptr) {
        return;
    }
    
    // Get current weather data
    WeatherData weatherData = _weatherPoller->getWeatherData();
    if (!weatherData.dataValid) {
        _logger.debug("Wind tracking skipped: Weather data not valid");
        return;
    }
    
    // Calculate optimal direction based on current wind
    float optimalDirection = _weatherPoller->calculateOptimalStowDirection(weatherData.currentWindDirection);
    
    _logger.debug("Wind tracking check - Current wind: " + String(weatherData.currentWindDirection, 1) + 
                 "°, Optimal: " + String(optimalDirection, 1) + 
                 "°, Last: " + String(_lastWindTrackingDirection, 1) + "°");
    
    // Always move to the current optimal wind position (no threshold check)
    if (fabs(optimalDirection - _lastWindTrackingDirection) > 0.01f) {
        float directionChange = abs(optimalDirection - _lastWindTrackingDirection);
        
        String reason = (_lastWindTrackingDirection == -999.0) ? 
            "INITIAL wind home positioning" : 
            "Wind direction change (" + String(directionChange, 1) + "°)";
        
        _logger.info("WIND TRACKING UPDATE - " + reason);
        _logger.info("  Current wind direction: " + String(weatherData.currentWindDirection, 1) + "°");
        _logger.info("  Optimal dish direction: " + String(optimalDirection, 1) + "°");
        _logger.info("  Previous dish direction: " + String(_lastWindTrackingDirection, 1) + "°");
        
        // Update setpoints using internal methods to avoid triggering manual command tracking
        float trackingEl = getHomeElInternal();  // forward horizon — flip-mode aware
        setSetPointAzInternal(optimalDirection);
        setSetPointElInternal(trackingEl);

        _lastWindTrackingDirection = optimalDirection;
        _logger.info("  New setpoints: Az=" + String(optimalDirection, 1) + "°, El=" + String(trackingEl, 1) + "°");
        
    } else {
        _logger.debug("Wind tracking: No movement needed (direction unchanged)");
    }
}

bool MotorSensorController::isWindTrackingActive() {
    return _windTrackingActive.load();
}

void MotorSensorController::setDirectionLockEnabled(bool enabled) {
    _directionLockEnabled = enabled;
    _preferences.putBool("dirLock", enabled);
    if (!enabled) {
        _az.dirLockDirection = 0;
        _el.dirLockDirection = 0;
        _az.dirLockHasTracked = false;
        _el.dirLockHasTracked = false;
        _az.dirLockChangeCount = 0;
        _el.dirLockChangeCount = 0;
        _dirLock_initialized = false;
    }
    _logger.info("Direction lock " + String(enabled ? "enabled" : "disabled"));
}

void MotorSensorController::setSafeMode(bool enabled) {
    safeMode = enabled;
    _logger.info("Safe mode " + String(enabled ? "ON" : "OFF"));
}

// Turning on is always applied. Turning off is refused while it could latch the
// EL bounds fault (forbidden range then starts at -10° instead of -110°): EL
// position unknown, an over-power backoff running (a downward backoff could carry
// the dish past -10°, and raising its setpoint would push back toward the jam),
// or the dish more than EXTENDED_EL_OFF_MARGIN_DEG below 0. Returns "" when
// applied, otherwise the reason (also logged as a WARN). Texts use ASCII "deg":
// the web reply is text/plain without a charset.
String MotorSensorController::setExtendedElEnabled(bool enabled) {
    if (enabled) {
        _extendedElEnabled = true;
        _preferences.putBool("extendedEl", true);
        _logger.info("Extended elevation enabled (-90 to 90)");
        return String();
    }

    static const char* BACKOFF_REASON =
        "Negative Elevation not turned off: over-power backoff in progress - try again in a few seconds.";
    String reason;
    float e = NAN;
    if (elSensorReady.load()) e = getCorrectedAngleEl();
    if (!isfinite(e)) {
        reason = "Negative Elevation not turned off: the elevation is not known yet (sensor not ready).";
    } else if (_overPowerBackoff.load()) {
        reason = BACKOFF_REASON;
    } else {
        if (e > 180.0f) e -= 360.0f;
        if (e < -EXTENDED_EL_OFF_MARGIN_DEG) {
            if (_flipModeEnabled.load()) {
                reason = "Negative Elevation not turned off: the dish is at " + String(internalToFlip(e), 1) +
                         " deg (flip scale). Move it to 90 deg or below first.";
            } else {
                reason = "Negative Elevation not turned off: the dish is at " + String(e, 1) +
                         " deg. Move it to 0 deg or above first.";
            }
        }
    }
    if (reason.length() == 0 &&
        (_setPointMutex == NULL || xSemaphoreTake(_setPointMutex, pdMS_TO_TICKS(100)) != pdTRUE)) {
        reason = "Negative Elevation not turned off: setpoint state busy - try again.";
    }
    if (reason.length() > 0) {
        _logger.warn(reason);
        return reason;
    }

    // Under the setpoint mutex: no setpoint writer can interleave between the
    // range change and raising a negative setpoint. No flash write or logging here.
    // The backoff flag is checked again after the store: a backoff that started
    // since the check above reads the range after setting its flag, so either it
    // sees the new range or this sees its flag (both seq_cst).
    bool raised = false;
    bool backoffStarted = false;
    _extendedElEnabled = false;
    if (_overPowerBackoff.load()) {
        _extendedElEnabled = true;
        backoffStarted = true;
    } else if (_setpoint_el < 0.0f) {
        _setpoint_el = 0.0f;
        _setPointElUpdated = true;
        raised = true;
    }
    xSemaphoreGive(_setPointMutex);

    if (backoffStarted) {
        reason = BACKOFF_REASON;
        _logger.warn(reason);
        return reason;
    }

    _preferences.putBool("extendedEl", false);
    _logger.info("Extended elevation disabled (0 to 90)");
    if (raised) _logger.info("EL setpoint raised to 0 deg (Negative Elevation off)");

    // Flip mode is meaningless without the [-90, +90] range, so cascade-disable.
    if (_flipModeEnabled.load()) {
        setFlipModeEnabled(false);
    }
    return String();
}

void MotorSensorController::setFlipModeEnabled(bool enabled) {
    if (enabled && !_extendedElEnabled.load()) {
        _logger.warn("Flip mode requires Negative Elevation to be enabled - ignoring");
        return;
    }
    _flipModeEnabled = enabled;
    _preferences.putBool("flipMode", enabled);
    _logger.info("Flip mode " + String(enabled ? "enabled (0 to 180)" : "disabled"));

    // On enable, slew to flip 0° (= internal +90°, zenith) so the user starts a pass
    // from a known position. setSetPointEl runs all the usual external-input guards
    // (wind stow, over-power backoff) and clears auto-home/wind-tracking.
    if (enabled) {
        setSetPointEl(flipToInternal(0.0f));
    }
}

// =============================================================================
// AUTO-HOME METHODS
// =============================================================================

void MotorSensorController::setAutoHomeEnabled(bool enabled) {
    _autoHomeEnabled = enabled;
    _preferences.putBool("autoHome", enabled);
    if (!enabled) {
        _autoHomeActive = false;
    }
    _logger.info("Auto-home " + String(enabled ? "enabled" : "disabled"));
}

void MotorSensorController::setAutoHomeTimeout(int minutes) {
    if (minutes >= 1 && minutes <= 60) {
        _autoHomeTimeoutMs = minutes * 60000UL;
        _preferences.putInt("autoHomeMins", minutes);
        _logger.info("Auto-home timeout set to: " + String(minutes) + " minutes");
    }
}

int MotorSensorController::getAutoHomeTimeout() const {
    return _autoHomeTimeoutMs / 60000;
}

void MotorSensorController::checkAutoHome() {
    if (!_autoHomeEnabled) return;
    // Hard stop: no auto-home (releasing it counts as a manual command, which
    // restarts the idle timeout)
    if (_windStowActive || calMode || hardStop.load()) return;

    unsigned long timeSinceManual = millis() - _lastManualSetpointTime;

    if (timeSinceManual < _autoHomeTimeoutMs) {
        _autoHomeActive = false;
        return;
    }

    if (_autoHomeActive) return;

    // Determine home position (same logic as /submitHome)
    float homeAz = 0.0f;
    float homeEl = getHomeElInternal();
    if (_weatherPoller != nullptr && _weatherPoller->isWindBasedHomeEnabled()) {
        homeAz = _weatherPoller->getWindBasedHomePosition();
    }

    int timeoutMins = _autoHomeTimeoutMs / 60000;
    _logger.info("Auto-home triggered after " + String(timeoutMins) + " minutes idle - homing to (" +
                 String(homeAz, 1) + ", " + String(homeEl, 1) + ")");

    setSetPointAzInternal(homeAz);
    setSetPointElInternal(homeEl);
    _autoHomeActive = true;
}

void MotorSensorController::updateDirectionLockAxis(AxisState& axis, float setpoint,
                                                      bool setPointUpdated, bool hasWraparound) {
    unsigned long now = millis();

    // Stale timeout: clear direction if no updates for too long (stationary target)
    if (axis.dirLockLastUpdate > 0 && (now - axis.dirLockLastUpdate > DIR_LOCK_STALE_MS)) {
        if (axis.dirLockDirection != 0) axis.dirLockHasTracked = false;
        axis.dirLockDirection = 0;
        axis.dirLockChangeCount = 0;
    }

    if (setPointUpdated) {
        float delta = setpoint - axis.dirLockPrevSetpoint;
        // Wraparound handling for AZ axis
        if (hasWraparound) {
            if (delta > 180.0f) delta -= 360.0f;
            else if (delta < -180.0f) delta += 360.0f;
        }

        if (fabs(delta) > DIR_LOCK_JUMP_THRESHOLD) {
            // Large jump — new target, clear direction for normal P-control slew
            axis.dirLockDirection = 0;
            axis.dirLockHasTracked = false;
            axis.dirLockChangeCount = 0;
        } else if (fabs(delta) >= DIR_LOCK_MIN_DELTA) {
            int newDir = (delta > 0) ? 1 : -1;
            if (axis.dirLockDirection == 0) {
                // No direction set yet — lock immediately
                axis.dirLockDirection = newDir;
                axis.dirLockChangeCount = 0;
            } else if (newDir != axis.dirLockDirection) {
                // Opposing direction — large deltas (>= tolerance) flip immediately,
                // small deltas require consecutive confirmations to filter ADS-B jitter
                if (fabs(delta) >= DIR_LOCK_CONFIDENT_DELTA) {
                    axis.dirLockHasTracked = false;
                    axis.dirLockDirection = newDir;
                    axis.dirLockChangeCount = 0;
                } else {
                    axis.dirLockChangeCount++;
                    if (axis.dirLockChangeCount >= DIR_LOCK_CHANGE_CONFIRMS) {
                        axis.dirLockHasTracked = false;
                        axis.dirLockDirection = newDir;
                        axis.dirLockChangeCount = 0;
                    }
                }
            } else {
                // Same direction — reset change counter
                axis.dirLockChangeCount = 0;
            }
        }
        // If delta < MIN_DELTA, keep previous direction (micro-jitter filter)

        axis.dirLockPrevSetpoint = setpoint;
        axis.dirLockLastUpdate = now;
    }
}

void MotorSensorController::updateDirectionLock(float setpoint_az, float setpoint_el,
                                                 bool setPointAzUpdated, bool setPointElUpdated) {
    // Clear state when feature disabled or in special modes
    if (!_directionLockEnabled.load() || calMode || _windStowActive) {
        _az.dirLockDirection = 0;
        _el.dirLockDirection = 0;
        _az.dirLockHasTracked = false;
        _el.dirLockHasTracked = false;
        _az.dirLockChangeCount = 0;
        _el.dirLockChangeCount = 0;
        _dirLock_initialized = false;
        return;
    }


    // First call: seed previous setpoints without setting direction
    if (!_dirLock_initialized) {
        _az.dirLockPrevSetpoint = setpoint_az;
        _el.dirLockPrevSetpoint = setpoint_el;
        _az.dirLockLastUpdate = millis();
        _el.dirLockLastUpdate = millis();
        _dirLock_initialized = true;
        return;
    }

    updateDirectionLockAxis(_az, setpoint_az, setPointAzUpdated, /*hasWraparound=*/true);
    updateDirectionLockAxis(_el, setpoint_el, setPointElUpdated, /*hasWraparound=*/false);
}

// =============================================================================
// MODIFIED SETPOINT METHODS TO HANDLE WIND STOW AND TRACKING
// =============================================================================

// Returns true when the setpoint was accepted (stored), false on each refusal
// (hard stop, over-power backoff, wind stow outside cal mode, not finite, setpoint
// state busy). Callers that answer a client (rotctl P/K) use it.
bool MotorSensorController::setSetPointAz(float value) {
    // Refuse external setpoint changes while the hard stop is latched
    if (hardStop.load()) {
        noteHardStopRefusal("Azimuth setpoint change");
        return false;
    }

    // Block external setpoint changes during over-power backoff. A tracker sends
    // a command about once a second and each one calls both setters: one shared
    // line for both axes, at most every HARD_STOP_REFUSE_LOG_MS
    if (_overPowerBackoff) {
        if (shouldLogRefusal(_backoffRefuseLogMs, HARD_STOP_REFUSE_LOG_MS)) {
            _logger.warn("Position command refused - over-power backoff in progress");
        }
        return false;
    }

    // Block external setpoint changes during wind stow (except during calibration).
    // A stow can last hours: one shared line for both axes, at most every
    // WIND_STOW_REFUSE_LOG_MS (the first refusal of each stow at once)
    if (_windStowActive && !calMode) {
        if (shouldLogRefusal(_windStowRefuseLogMs, WIND_STOW_REFUSE_LOG_MS)) {
            _logger.warn("Position command refused - wind stow active (further refusals are logged at most every " +
                         String(WIND_STOW_REFUSE_LOG_MS / 1000) + " s)");
        }
        return false;
    }

    // Reject inf/NaN (e.g. "1e39" passes isnan() checks; fmod(inf) would give NaN)
    if (!isfinite(value)) {
        _logger.warn("Azimuth setpoint rejected - not a finite number");
        return false;
    }

    // Record manual setpoint command time and deactivate wind tracking
    _lastManualSetpointTime = millis();
    
    _logger.debug("AZ setpoint: " + String(value, 2) + "°");
    if (_weatherPoller != nullptr && _weatherPoller->isWindBasedHomeEnabled()) {
        _logger.debug("  Wind home will activate in " + String(MANUAL_SETPOINT_TIMEOUT/1000) + " seconds");
    }
    
    if (_windTrackingActive) {
        _logger.info("  Deactivating wind tracking due to manual command");
        setWindTrackingActive(false);
    }

    _autoHomeActive = false;

    if (!setSetPointAzInternal(value)) {
        _logger.warn("Azimuth setpoint not stored - setpoint state busy");
        return false;
    }
    return true;
}

// Same return value as setSetPointAz()
bool MotorSensorController::setSetPointEl(float value) {
    // Refuse external setpoint changes while the hard stop is latched
    if (hardStop.load()) {
        noteHardStopRefusal("Elevation setpoint change");
        return false;
    }

    // Block external setpoint changes during over-power backoff. A tracker sends
    // a command about once a second and each one calls both setters: one shared
    // line for both axes, at most every HARD_STOP_REFUSE_LOG_MS
    if (_overPowerBackoff) {
        if (shouldLogRefusal(_backoffRefuseLogMs, HARD_STOP_REFUSE_LOG_MS)) {
            _logger.warn("Position command refused - over-power backoff in progress");
        }
        return false;
    }

    // Block external setpoint changes during wind stow (except during calibration).
    // A stow can last hours: one shared line for both axes, at most every
    // WIND_STOW_REFUSE_LOG_MS (the first refusal of each stow at once)
    if (_windStowActive && !calMode) {
        if (shouldLogRefusal(_windStowRefuseLogMs, WIND_STOW_REFUSE_LOG_MS)) {
            _logger.warn("Position command refused - wind stow active (further refusals are logged at most every " +
                         String(WIND_STOW_REFUSE_LOG_MS / 1000) + " s)");
        }
        return false;
    }

    // Reject inf/NaN (e.g. "1e39" passes isnan() checks)
    if (!isfinite(value)) {
        _logger.warn("Elevation setpoint rejected - not a finite number");
        return false;
    }

    // Internal EL is always within -90..90 (flip mode included: internal = 90 - flip),
    // so a value above 180 is a 0..360 angle just below 0 (e.g. a STOP that passes
    // getCorrectedAngleEl() = 359.95 for -0.05). Without this, the smooth-tracking
    // Kalman bounds clamp would send EL to +90.
    if (value > 180.0f) value -= 360.0f;

    // Record manual setpoint command time and deactivate wind tracking
    _lastManualSetpointTime = millis();
    
    _logger.debug("EL setpoint: " + String(value, 2) + "°");
    if (_weatherPoller != nullptr && _weatherPoller->isWindBasedHomeEnabled()) {
        _logger.debug("  Wind home will activate in " + String(MANUAL_SETPOINT_TIMEOUT/1000) + " seconds");
    }
    
    if (_windTrackingActive) {
        _logger.info("  Deactivating wind tracking due to manual command");
        setWindTrackingActive(false);
    }

    _autoHomeActive = false;

    if (!setSetPointElInternal(value)) {
        _logger.warn("Elevation setpoint not stored - setpoint state busy");
        return false;
    }
    return true;
}


// The internal setters return false only when the setpoint mutex could not be taken
// (nothing stored); internal callers ignore it, as before
bool MotorSensorController::setSetPointAzInternal(float value) {
    if (_setPointMutex != NULL && xSemaphoreTake(_setPointMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        if (value != _setpoint_az) {
            _setpoint_az = value;
            _setPointAzUpdated = true;
        }
        xSemaphoreGive(_setPointMutex);
        return true;
    }
    return false;
}

// With Negative Elevation off, a negative EL setpoint is raised to 0 here, under the
// setpoint mutex. Every EL setpoint writer goes through this function, and
// setExtendedElEnabled(false) changes the range under the same mutex: a write after
// the switch is clamped here, a write before it is raised by the switch. So a caller
// that read isExtendedElEnabled() just before the switch cannot leave a negative
// setpoint behind.
bool MotorSensorController::setSetPointElInternal(float value) {
    float requested = value;
    bool raised = false;
    bool stored = false;
    if (_setPointMutex != NULL && xSemaphoreTake(_setPointMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        stored = true;
        if (value < 0.0f && !_extendedElEnabled.load()) {
            value = 0.0f;
            raised = true;
        }
        if (value != _setpoint_el) {
            _setpoint_el = value;
            _setPointElUpdated = true;
        }
        xSemaphoreGive(_setPointMutex);
    }
    // Logged after the mutex is given back
    if (raised) {
        _logger.warn("EL setpoint " + String(requested, 1) + " deg raised to 0 deg (Negative Elevation is off)");
    }
    return stored;
}

// =============================================================================
// UNIFIED MOTOR CONTROL PIPELINE
// =============================================================================

void MotorSensorController::actuateMotor(const AxisConfig& cfg, AxisState& axis, int minSpeed, float dt) {
    // Motion blocked (sensor hold, sensor not ready, or no power monitor): stop this
    // axis and reset the PID/ramp state so it re-ramps softly once unblocked. Latch,
    // setpoint, direction lock and Kalman state are left untouched.
    if (isAxisMotionBlocked(axis)) {
        setPWM(cfg.pwmPin, 255);
        axis.driveDir->store(0);
        axis.currentSpeed = minSpeed;
        axis.prevPidOutput = 0.0;
        axis.errorIntegral = 0.0;
        axis.filteredDTerm = 0.0;
        axis.prevRawError = getAxisError(axis);
        return;
    }

    // During emergency wind stow, lock EL motor once it has homed
    if (_windStowActive && !cfg.isAzimuth) {
        if (axis.isMotorLatched->load() || !axis.setPointState->load()) {
            // EL has reached home (latched or within tolerance) — keep it stopped
            setPWM(cfg.pwmPin, 255);
            axis.driveDir->store(0);
            axis.currentSpeed = minSpeed;
            *axis.isMotorLatched = true;
            return;
        }
    }

    double rawError = getAxisError(axis);
    int effectiveP = _windStowActive ? cfg.emergencyP : *cfg.P;
    float effectiveI = _windStowActive ? 0.0f : *cfg.I;  // no integral during stow
    float effectiveD = _windStowActive ? 0.0f : *cfg.D;

    // PID computation using measured dt
    double pTerm = rawError * effectiveP;
    double rawD = (rawError - axis.prevRawError) / dt;
    axis.filteredDTerm = PID_D_FILTER_ALPHA * rawD + (1.0 - PID_D_FILTER_ALPHA) * axis.filteredDTerm;
    double dTerm = axis.filteredDTerm * effectiveD;
    axis.prevRawError = rawError;
    axis.errorIntegral += rawError * dt;
    axis.errorIntegral = constrain(axis.errorIntegral, -PID_INTEGRAL_LIMIT, PID_INTEGRAL_LIMIT);
    double iTerm = axis.errorIntegral * effectiveI;

    // Only apply D term when error is diverging (dTerm same sign as error).
    // This accelerates the motor to catch fast-moving targets without
    // causing braking oscillation near the target.
    bool errorDiverging = (rawError >= 0 && dTerm > 0) || (rawError < 0 && dTerm < 0);
    double pidOutput = pTerm + iTerm + (errorDiverging ? dTerm : 0.0);

    // Exponential ramp on acceleration and direction changes to protect gears/motors.
    // Deceleration (output magnitude decreasing, same sign) is unrestricted for fast response.
    bool signChanged = (pidOutput >= 0) != (axis.prevPidOutput >= 0) &&
                       fabs(axis.prevPidOutput) > 0.001;
    bool accelerating = fabs(pidOutput) > fabs(axis.prevPidOutput);
    if (accelerating || signChanged) {
        float tau = _windStowActive ? PID_RAMP_TAU_STOW : PID_RAMP_TAU;
        float alpha = 1.0f - expf(-dt / tau);
        double ramped = axis.prevPidOutput + (pidOutput - axis.prevPidOutput) * alpha;
        pidOutput = ramped;
    }
    axis.prevPidOutput = pidOutput;

    DirectionResult dir = resolveDirection(cfg, axis, pidOutput);
    if (dir.shouldStop) return;

    SpeedResult spd = calculateTargetSpeed(cfg, axis, pidOutput, minSpeed);
    if (spd.earlyReturn) return;

    applyMotorOutput(cfg, axis, spd.targetSpeed, pidOutput, minSpeed);
}

MotorSensorController::DirectionResult MotorSensorController::resolveDirection(
        const AxisConfig& cfg, AxisState& axis, double error) {
    bool dirLock = _directionLockEnabled.load() && (axis.dirLockDirection != 0);

    // fwd is the direction-pin sense; fwd ^ invertDir is the controller's
    // direction: true = toward increasing angle (what a positive error asks for).
    // That is recorded in pendingDriveDir as +1/-1 and published by
    // applyMotorOutput() if the motor is actually driven this tick.
    if (dirLock) {
        // Direction locked to setpoint movement direction
        double axisError = getAxisError(axis);
        if ((float)axis.dirLockDirection * axisError < 0) {
            if (axis.dirLockHasTracked && fabs(axisError) < 5.0) {
                // Dish previously reached the correct side and error is small —
                // this is a real overshoot, latch and stop.
                // Large errors (e.g. from unwind) are not overshoot.
                *axis.isMotorLatched = true;
                axis.errorIntegral = 0.0;
                bool fwd = (axis.dirLockDirection * (*cfg.P) > 0) ^ cfg.invertDir;
                digitalWrite(cfg.dirPin, fwd ? LOW : HIGH);
                setPWM(cfg.pwmPin, 255);
                axis.driveDir->store(0);
                return { true };
            }
            // Dish never reached correct side, or error is large (unwind) —
            // use normal P-control to drive toward target
            bool fwd2 = (error >= 0) ^ cfg.invertDir;
            digitalWrite(cfg.dirPin, fwd2 ? LOW : HIGH);
            axis.pendingDriveDir = (fwd2 ^ cfg.invertDir) ? 1 : -1;
        } else {
            // Error agrees with locked direction — mark that dish has been on correct side
            axis.dirLockHasTracked = true;
            bool fwd = (axis.dirLockDirection * (*cfg.P) > 0) ^ cfg.invertDir;
            digitalWrite(cfg.dirPin, fwd ? LOW : HIGH);
            axis.pendingDriveDir = (fwd ^ cfg.invertDir) ? 1 : -1;
        }
    } else {
        // Normal: set direction based on error sign
        bool fwd = (error >= 0) ^ cfg.invertDir;
        digitalWrite(cfg.dirPin, fwd ? LOW : HIGH);
        axis.pendingDriveDir = (fwd ^ cfg.invertDir) ? 1 : -1;
    }

    return { false };
}

MotorSensorController::SpeedResult MotorSensorController::calculateTargetSpeed(
        const AxisConfig& cfg, AxisState& axis, double error, int minSpeed) {
    // Safety net only (the limits are checked where set and at boot): PWM is 0..255
    int maxAdjustedSpeed = constrain(axis.maxAdjustedSpeed, 0, 255);

    // P-controller: map error magnitude to PWM speed
    int targetSpeed = minSpeed - constrain(abs(error), maxAdjustedSpeed, minSpeed);
    targetSpeed = max(targetSpeed, maxAdjustedSpeed);
    targetSpeed = constrain(targetSpeed, 0, 255);

    return { targetSpeed, false };
}

void MotorSensorController::applyMotorOutput(const AxisConfig& cfg, AxisState& axis,
                                              int targetSpeed, double error, int minSpeed) {
    // Normal motor control
    if (axis.setPointState->load() && !isFaultBlockingMotion() && !axis.isMotorLatched->load() &&
        !isAxisMotionBlocked(axis)) {
        axis.currentSpeed = targetSpeed;
        setPWM(cfg.pwmPin, targetSpeed);
        axis.driveDir->store(axis.pendingDriveDir);   // the direction just applied (over-power backoff)
    } else {
        // Stop motor
        setPWM(cfg.pwmPin, 255);
        axis.currentSpeed = minSpeed;
        axis.driveDir->store(0);
    }
}

void MotorSensorController::updateMotorControl(float currentSetPointAz, float currentSetPointEl, bool setPointAzUpdated, bool setPointElUpdated) {
    setPointState_az = (fabs(getErrorAz()) > _MIN_AZ_TOLERANCE);
    setPointState_el = (fabs(getErrorEl()) > _MIN_EL_TOLERANCE);

    // Direction lock override: keep motor active while tracking a moving target,
    // even when error is within tolerance. Without this, small tracking deltas
    // (~0.1°) fall within tolerance, causing the motor to wait until error
    // accumulates, then jerk forward and overshoot repeatedly.
    if (_directionLockEnabled.load()) {
        if (_az.dirLockDirection != 0) setPointState_az = true;
        if (_el.dirLockDirection != 0) setPointState_el = true;
    }

    // Apply latching logic for each axis
    updateLatch(_azCfg, _az, setPointAzUpdated);
    updateLatch(_elCfg, _el, setPointElUpdated);
}

void MotorSensorController::updateLatch(const AxisConfig& cfg, AxisState& axis,
                                         bool setPointUpdated) {
    // Reset latch parameters on setpoint changes
    if (setPointUpdated) {
        *axis.isMotorLatched = false;
        axis.prevError = 0;
        axis.errorIntegral = 0.0;
        axis.prevRawError = 0.0;
        axis.filteredDTerm = 0.0;
        return;
    }

    // Detect overshoot (error sign flip) — motor passed through the target.
    // Only count sign flips when error is small — a flip at large error is likely
    // a 360° wraparound glitch, not a real overshoot.
    double currentError = getAxisError(axis);
    bool signFlipped = (axis.prevError * currentError < 0) &&
                       (fabs(axis.prevError) > 0.0001) &&
                       (fabs(currentError) > 0.0001) &&
                       (fabs(currentError) < 5.0);

    // Latch motor on target reached or overshoot
    if (!axis.setPointState->load() || signFlipped) {
        *axis.isMotorLatched = true;
        axis.errorIntegral = 0.0;
    }

    axis.prevError = currentError;
}

void MotorSensorController::updateMotorPriority(bool setPointAzUpdated, bool setPointElUpdated) {
    // Handle single motor mode priority
    if (singleMotorMode) {
        // Determine priority based on normalized error when setpoint changes
        if (setPointAzUpdated || setPointElUpdated) {
            float errorAz = fabs(getErrorAz());
            float errorEl = fabs(getErrorEl());
            // Guard against NaN from bad sensor data
            if (isnan(errorAz) || isnan(errorEl)) {
                _az_priority = !isnan(errorAz);  // Prioritize whichever axis has valid data
            } else {
                // Normalize by motor speeds (1.5RPM for az, 0.25RPM for el)
                _az_priority = (errorAz / 1.5 > errorEl / 0.25);
            }
        }

        // An axis that cannot be driven must not hold the turn (sensor hold, sensor
        // not ready, failed wind-stow axis, latched outside tolerance), or the
        // other axis would wait for it forever (e.g. EL never stows when AZ's stow
        // attempt fails). The turn passes on the same tick, before the suppression
        // below, so the new holder already stops the old one (speed limits below).
        // It only passes to an axis that wants it: while neither does (e.g. both
        // blocked: no INA219, low-voltage hold) the holder keeps it, so the axis
        // chosen by the normalised error still goes first afterwards.
        bool azActive = setPointState_az && !_isAzMotorLatched.load();
        bool elActive = setPointState_el && !_isElMotorLatched.load();
        bool azWants = azActive && !isAxisMotionBlocked(_az);
        bool elWants = elActive && !isAxisMotionBlocked(_el);
        if (_az_priority) {
            if (!azWants && elWants) _az_priority = false;
        } else {
            if (!elWants && azWants) _az_priority = true;
        }

        // Execute priority control: the holder stops the other axis unless it is
        // done or latched. A holder that is only blocked still does: a block both
        // axes share (e.g. the low-voltage hold, cleared by the safety task) can end
        // between here and actuateMotor(), and the two motors must never run together.
        if (_az_priority) {
            if (azActive) setPointState_el = false;
        } else {
            if (elActive) setPointState_az = false;
        }
    }

    // Adjust maximum speeds based on motor activity
    _az.maxAdjustedSpeed = setPointState_el ? max_dual_motor_az_speed : max_single_motor_az_speed;
    _el.maxAdjustedSpeed = setPointState_az ? max_dual_motor_el_speed : max_single_motor_el_speed;
}

void MotorSensorController::setPWM(int pin, int PWM) {
    analogWrite(pin, PWM);
}

// =============================================================================
// REMAINING METHODS (unchanged from original - angle calculation, sensor reading, etc.)
// =============================================================================

// =============================================================================
// ANGLE CALCULATION AND ERROR HANDLING (unchanged from original)
// =============================================================================

void MotorSensorController::angle_shortest_error_az(float target_angle, float current_angle) {
    setErrorAz(computeAzError(target_angle, current_angle));
}

// The AZ error the controller acts on (shortest path, overridden by the unwind
// state near 0/360). Pure apart from reading needs_unwind; shared by the
// control loop and the over-power backoff pre-check.
float MotorSensorController::computeAzError(float target_angle, float current_angle) const {
    // Normalize angles to 0-360 range
    target_angle = fmod(target_angle, 360);
    if (target_angle < 0) target_angle += 360;

    current_angle = fmod(current_angle, 360);
    if (current_angle < 0) current_angle += 360;

    // Handle edge cases at 0/360 boundary based on unwinding state
    if (needs_unwind >= 1 && current_angle < 90) {
        current_angle += 360;
    } else if (needs_unwind <= -1 && current_angle > 270) {
        current_angle -= 360;
    }

    // Calculate shortest path error
    float error = target_angle - current_angle;
    if (error > 180) {
        error -= 360;
    } else if (error < -180) {
        error += 360;
    }

    // Handle unwinding requirements
    // Use tolerance for the zero check — Kalman prediction can wrap 0° to ~359.99°
    bool targetNearOrigin = (target_angle < 0.5f || target_angle > 359.5f);
    if (targetNearOrigin || ((current_angle + error) > 360 || (current_angle + error) < 0)) {
        if (needs_unwind <= -1) {
            error = (error > 180) ? error : error + 360;
        } else if (needs_unwind >= 1) {
            error = (error > -180) ? error - 360 : error;
        }
    }

    return error;
}

void MotorSensorController::angle_error_el(float target_angle, float current_angle) {
    setErrorEl(computeElError(target_angle, current_angle));
}

float MotorSensorController::computeElError(float target_angle, float current_angle) const {
    // Map both angles to signed [-180, 180] centered at 0° (horizon), then take a
    // linear difference — NO shortest-path wrap. Elevation has a forbidden zone in
    // (90, 270): the dish cannot physically traverse 180°. A wrapped error would
    // pick that path whenever it was nominally shorter (e.g. dish at sensor 269.9,
    // target sensor 90 → wrapped error -179.9 → motor drives backward through the
    // forbidden zone). Linear error always routes motion through 0°.
    target_angle = fmod(target_angle, 360);
    if (target_angle < 0) target_angle += 360;
    if (target_angle > 180) target_angle -= 360;

    current_angle = fmod(current_angle, 360);
    if (current_angle < 0) current_angle += 360;
    if (current_angle > 180) current_angle -= 360;

    return target_angle - current_angle;
}

float MotorSensorController::correctAngle(float startAngle, float inputAngle) {
    float correctedAngle = inputAngle - startAngle;
    if (correctedAngle < 0) {
        correctedAngle += 360;
    } else if (correctedAngle >= 360) {
        correctedAngle -= 360;
    }
    return correctedAngle;
}

// Cable-wrap count: changes when the dish crosses 180° (low -> high +1, high ->
// low -1), not at 0/360. Tracked as the side of 180° (low = <= 180, high = > 180).
// On a side change the nearer boundary to the new angle decides which one was
// crossed: (90, 270] = 180, otherwise 0/360. While running (5 ms ticks) that is
// always the boundary actually crossed; after a restart it resolves a dish found
// on the other side of its saved side, if it moved less than ~90° meanwhile.
void MotorSensorController::calcIfNeedsUnwind(float correctedAngle_az) {
    if (!isfinite(correctedAngle_az)) return;
    int8_t side = (correctedAngle_az <= 180.0f) ? 0 : 1;
    bool firstAfterBoot = _azWrapFirstTrack;
    _azWrapFirstTrack = false;
    if (side == _azSide) return;

    int count = needs_unwind.load(std::memory_order_relaxed);
    if (_azSide < 0) {
        // Side not saved: adopt the first reading without counting
        _logger.info("Cable wrap: side " + String(side ? "high (> 180°)" : "low (<= 180°)") +
                     " taken from the first AZ reading, count " + String(count));
    } else if (!calMode && correctedAngle_az > 90.0f && correctedAngle_az <= 270.0f) {
        // Crossed 180°. Use fetch_sub/fetch_add for explicit atomic read-modify-write
        if (side == 1) {
            count = needs_unwind.fetch_add(1, std::memory_order_relaxed) + 1;
        } else {
            count = needs_unwind.fetch_sub(1, std::memory_order_relaxed) - 1;
        }
        if (firstAfterBoot) {
            _logger.warn("Cable wrap: dish found across 180° from its saved side - count now " + String(count));
        }
    }
    _azSide = side;
    // After needs_unwind: readers that need a consistent count + side use this
    _azWrapLive = encodeAzWrap(count, side);
}

// =============================================================================
// SENSOR READING AND I2C COMMUNICATION (unchanged from original)
// =============================================================================

// Signed shortest angular difference a - b in degrees, in (-180, 180]. Wrap-safe
// (same atan2 form as the jump filter): no arithmetic on raw degrees across 0/360.
static float angleDiffDeg(float aDeg, float bDeg) {
    float d = (aDeg - bDeg) * PI / 180.0f;
    return atan2f(sinf(d), cosf(d)) * 180.0f / PI;
}

static float median3(float a, float b, float c) {
    return fmaxf(fminf(a, b), fminf(fmaxf(a, b), c));
}

void MotorSensorController::pushRawHistory(AxisState& axis, float deg) {
    axis.rawHist[axis.rawHistNext] = deg;
    axis.rawHistNext = (axis.rawHistNext + 1) % 3;
    if (axis.rawHistCount < 3) axis.rawHistCount++;
}

float MotorSensorController::readFilteredAngle(int i2c_addr, AxisState& axis) {
    // Quieter bus while failing: while the axis is held and its last attempt was not
    // a successful read, attempt a read at most every SENSOR_HOLD_PROBE_MS. Skipped
    // calls are neutral (no bus traffic, no error count, no hold change, no log) and
    // return the previous angle. Decided under _getAngleMutex (calibrate_elevation()
    // can call this from another task); the attempt time is reserved before the read.
    if (_getAngleMutex == NULL || xSemaphoreTake(_getAngleMutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        _logger.error("Failed to take mutex in readFilteredAngle");
        badAngleFlag = true;
        return 0;
    }
    unsigned long attemptMs = millis();
    if (axis.i2cErrorFlag->load() && !axis.lastAttemptOk &&
        (attemptMs - axis.lastAttemptMs) < SENSOR_HOLD_PROBE_MS) {
        float prev = 0.0f;
        if (axis.angleFilterInitialized) {
            prev = atan2f(axis.filteredAngleY, axis.filteredAngleX) * 180.0f / PI;
            if (prev < 0) prev += 360.0f;
        }
        xSemaphoreGive(_getAngleMutex);
        return prev;
    }
    axis.lastAttemptMs = attemptMs;
    xSemaphoreGive(_getAngleMutex);

    // Do I2C read OUTSIDE the filter mutex — I2C bus has its own _i2cMutex protection.
    // This prevents the control loop from holding _getAngleMutex for the entire I2C
    // transaction (~50ms worst case), which was causing web handler timeouts on tare.
    float rawAngle = ReadRawAngle(i2c_addr);

    if (_getAngleMutex == NULL || xSemaphoreTake(_getAngleMutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        _logger.error("Failed to take mutex in readFilteredAngle");
        badAngleFlag = true;
        return 0;
    }

    unsigned long now = millis();
    float result = 0.0f;          // returned angle (previous filtered angle on a bad read)
    bool readOk = false;          // read accepted into the filter
    bool neutral = false;         // seeding: fewer than 3 readings yet — no effect on hold state
    bool jumpRejected = false;    // read succeeded on I2C but was rejected by the jump filter

    if (rawAngle == -999) {
        // I2C read failed — return previous filtered angle (history is kept)
        if (axis.angleFilterInitialized) {
            result = atan2f(axis.filteredAngleY, axis.filteredAngleX) * 180.0f / PI;
            if (result < 0) result += 360.0f;
        }
    } else if (!axis.angleFilterInitialized) {
        // Seeding: require 3 consecutive readings that agree, so a single ACKed
        // garbage read can't seed the filter (which would then reject every real
        // reading as a jump and hold the axis forever)
        pushRawHistory(axis, rawAngle);
        if (axis.rawHistCount < 3) {
            neutral = true;  // return the 0 placeholder
        } else {
            float h0 = axis.rawHist[0], h1 = axis.rawHist[1], h2 = axis.rawHist[2];
            float d10 = angleDiffDeg(h1, h0);   // all wrap-safe, relative to h0
            float d20 = angleDiffDeg(h2, h0);
            float spread = fmaxf(fmaxf(fabsf(d10), fabsf(d20)), fabsf(angleDiffDeg(h2, h1)));
            if (spread <= ANGLE_SEED_AGREE_DEG) {
                float seedRad = (h0 + median3(0.0f, d10, d20)) * PI / 180.0f;
                axis.filteredAngleX = cosf(seedRad);
                axis.filteredAngleY = sinf(seedRad);
                axis.angleFilterInitialized = true;
                result = atan2f(axis.filteredAngleY, axis.filteredAngleX) * 180.0f / PI;
                if (result < 0) result += 360.0f;
                readOk = true;
            }
            // else: readings disagree — bad read (window keeps sliding)
        }
    } else {
        float rawRad = rawAngle * PI / 180.0f;

        // Wraparound-safe jump rejection: compute shortest angular distance
        float filteredRad = atan2f(axis.filteredAngleY, axis.filteredAngleX);
        float diff = atan2f(sinf(rawRad - filteredRad), cosf(rawRad - filteredRad));
        float diffDeg = diff * 180.0f / PI;

        if (fabsf(diffDeg) > ANGLE_JUMP_THRESHOLD) {
            // Reject wild reading — return previous filtered angle
            jumpRejected = true;
            result = filteredRad * 180.0f / PI;
            if (result < 0) result += 360.0f;
        } else {
            // Median-of-3 in front of the EMA: an in-window garbage reading can't move
            // the filtered angle. Diffs are taken against the current filtered angle.
            pushRawHistory(axis, rawAngle);
            float filteredDeg = filteredRad * 180.0f / PI;
            float medianDiff = median3(angleDiffDeg(axis.rawHist[0], filteredDeg),
                                       angleDiffDeg(axis.rawHist[1], filteredDeg),
                                       angleDiffDeg(axis.rawHist[2], filteredDeg));
            if (fabsf(diffDeg - medianDiff) > ANGLE_OUTLIER_DEG) {
                axis.i2cErrorCount->fetch_add(1);  // diagnostic only; still a good read
            }

            // Apply EMA filter toward filtered + medianDiff
            float targetRad = filteredRad + medianDiff * PI / 180.0f;
            axis.filteredAngleX = ANGLE_EMA_ALPHA * cosf(targetRad) + (1.0f - ANGLE_EMA_ALPHA) * axis.filteredAngleX;
            axis.filteredAngleY = ANGLE_EMA_ALPHA * sinf(targetRad) + (1.0f - ANGLE_EMA_ALPHA) * axis.filteredAngleY;

            result = atan2f(axis.filteredAngleY, axis.filteredAngleX) * 180.0f / PI;
            if (result < 0) result += 360.0f;
            readOk = true;
        }
    }

    // Sensor health / hold state machine. Decide what to log here, but log only
    // after releasing _getAngleMutex.
    enum { HOLD_LOG_NONE, HOLD_LOG_ENTER, HOLD_LOG_STILL, HOLD_LOG_RECOVERED } holdLog = HOLD_LOG_NONE;
    unsigned long holdElapsed = 0;
    uint32_t holdFailed = 0;

    // A successful read (good, or a seeding read) ends the hold-probe throttle
    axis.lastAttemptOk = readOk || neutral;

    if (neutral) {
        // Seeding in progress: no change to hold state, no error count, no log
    } else if (readOk) {
        axis.lastGoodReadMs = now;
        if (axis.i2cErrorFlag->load()) {
            if (axis.goodStreak < 255) axis.goodStreak++;
            if (axis.goodStreak >= SENSOR_RECOVERY_READS) {
                axis.i2cErrorFlag->store(false);
                holdLog = HOLD_LOG_RECOVERED;
                holdElapsed = now - axis.holdStartMs;
                holdFailed = axis.holdFailedReads;
            }
        }
    } else {
        axis.goodStreak = 0;
        axis.i2cErrorCount->fetch_add(1);
        if (!axis.i2cErrorFlag->load()) {
            // A single isolated failure does not hold: only hold once there has been
            // no valid reading for SENSOR_STALE_HOLD_MS (or never a valid reading).
            if (!axis.angleFilterInitialized || (now - axis.lastGoodReadMs) >= SENSOR_STALE_HOLD_MS) {
                axis.i2cErrorFlag->store(true);
                axis.holdStartMs = now;
                axis.holdFailedReads = 1;
                axis.lastHoldLogMs = now;
                holdLog = HOLD_LOG_ENTER;
            }
        } else {
            axis.holdFailedReads++;
            if (now - axis.lastHoldLogMs >= SENSOR_HOLD_LOG_INTERVAL_MS) {
                axis.lastHoldLogMs = now;
                holdLog = HOLD_LOG_STILL;
                holdElapsed = now - axis.holdStartMs;
                holdFailed = axis.holdFailedReads;
            }
        }
    }

    xSemaphoreGive(_getAngleMutex);

    if (holdLog != HOLD_LOG_NONE) {
        const char* name = (&axis == &_az) ? "AZ" : "EL";
        String mismatch;
        if (jumpRejected) {
            mismatch = "; sensor reads " + String(rawAngle, 2) + "° vs last valid " + String(result, 2) + "°";
        }
        if (holdLog == HOLD_LOG_ENTER) {
            _logger.warn(String(name) + " position sensor unreadable (I2C) - holding " + name +
                         " motor, will resume automatically" + mismatch);
        } else if (holdLog == HOLD_LOG_STILL) {
            _logger.warn(String(name) + " position sensor still unreadable after " + String(holdElapsed) +
                         " ms (" + String(holdFailed) + " failed reads) - " + name + " motor held" + mismatch);
        } else {
            _logger.info(String(name) + " position sensor restored after " + String(holdElapsed) +
                         " ms (" + String(holdFailed) + " failed reads) - resuming");
        }
    }

    return result;
}

float MotorSensorController::ReadRawAngle(int i2c_addr) {
    uint8_t buffer[2];

    // Take shared I2C bus mutex to prevent contention with INA219
    if (_i2cMutex != NULL && xSemaphoreTake(_i2cMutex, pdMS_TO_TICKS(50)) != pdTRUE) {
        return -999;  // I2C bus busy, skip this reading
    }

    // Failures are not logged here (this runs every control tick); they are
    // tracked and reported by the sensor hold logic in readFilteredAngle().
    float result = -999;

    // Request angle data
    Wire.beginTransmission(i2c_addr);
    Wire.write(0x0C);
    byte error = Wire.endTransmission(false);

    if (error == 0) {
        delayMicroseconds(25);
        byte bytesReceived = Wire.requestFrom(i2c_addr, 2);

        // Wire.setTimeOut() already handles timeout - just check if data is available
        if (bytesReceived == 2 && Wire.available() >= 2) {
            Wire.readBytes(buffer, 2);
            // RAW ANGLE is 12-bit: set bits in the top nibble mean bus corruption
            if ((buffer[0] & 0xF0) == 0) {
                word rawAngleValue = ((uint16_t)buffer[0] << 8) | buffer[1];
                result = rawAngleValue * 0.087890625;
            }
        }
    }

    if (_i2cMutex != NULL) xSemaphoreGive(_i2cMutex);
    return result;
}

int MotorSensorController::readMagnetStatusOnce(int i2c_addr, uint32_t mutexWaitMs) {
    // Single-shot STATUS register read. Returns the byte, or -999 on I2C failure or
    // if the bus mutex is busy. Silent: callers log. Does not touch the hold state.
    int magnetStatus = -999;

    // Take shared I2C bus mutex
    if (_i2cMutex != NULL && xSemaphoreTake(_i2cMutex, pdMS_TO_TICKS(mutexWaitMs)) != pdTRUE) {
        return -999;
    }

    Wire.beginTransmission(i2c_addr);
    Wire.write(0x0B); // Status register
    if (Wire.endTransmission() == 0 &&
        Wire.requestFrom(i2c_addr, 1) == 1 && Wire.available() > 0) {
        magnetStatus = Wire.read();
    }

    if (_i2cMutex != NULL) xSemaphoreGive(_i2cMutex);
    return magnetStatus;
}

int MotorSensorController::checkMagnetPresence(int i2c_addr) {
    // Boot: return the STATUS byte only once STATUS_CONFIRM_READS consecutive
    // successful reads returned the identical value (an ACKed garbage byte has a
    // ~50% chance of a clear MD bit). -999 if not confirmed within the budget;
    // the deferred start-up then takes over. Delays only after a failed read.
    int last = -999;
    uint8_t streak = 0;

    for (int attempt = 0; attempt < MAGNET_CHECK_BOOT_ATTEMPTS; attempt++) {
        int status = readMagnetStatusOnce(i2c_addr, MAGNET_CHECK_BOOT_MUTEX_MS);
        if (status == -999) {
            last = -999;
            streak = 0;
            delay(10);
            continue;
        }
        if (status == last) {
            streak++;
        } else {
            last = status;
            streak = 1;
        }
        if (streak >= STATUS_CONFIRM_READS) return status;
    }
    return -999;
}

bool MotorSensorController::applyMagnetStatus(AxisState& axis, int magnetStatus) {
    // Returns false (and changes nothing) if the STATUS read failed. Otherwise logs
    // the magnet status, latches magnetFault if no magnet, and marks the axis checked.
    if (magnetStatus == -999) return false;

    const char* name = (&axis == &_az) ? "AZ" : "EL";
    _logger.info(String(name) + " Magnet Detected (MD): " + String((magnetStatus & 32) > 0));
    _logger.info(String(name) + " Magnet Too Weak (ML): " + String((magnetStatus & 16) > 0));
    _logger.info(String(name) + " Magnet Too Strong (MH): " + String((magnetStatus & 8) > 0));

    if ((magnetStatus & 32) == 0) {
        _logger.error("NO " + String(name) + " MAGNET DETECTED!");
        magnetFault = true;
    }
    axis.magnetChecked = true;
    return true;
}

void MotorSensorController::serviceDeferredSensorInit(float degAngleAz, float degAngleEl) {
    // Control task only. Nothing to do on a normal boot (both axes ready).
    if (azSensorReady.load() && elSensorReady.load()) return;

    unsigned long now = millis();
    serviceDeferredAxis(_az, degAngleAz, now);
    serviceDeferredAxis(_el, degAngleEl, now);
}

void MotorSensorController::serviceDeferredAxis(AxisState& axis, float degAngle, unsigned long now) {
    if (axis.sensorReady->load()) return;
    // While held, the angle is not valid; the hold warnings already report this
    if (axis.i2cErrorFlag->load()) return;

    bool isAz = (&axis == &_az);
    const char* name = isAz ? "AZ" : "EL";

    if (!axis.magnetChecked) {
        if (now - axis.lastStatusTryMs < SENSOR_STATUS_RETRY_MS) return;
        axis.lastStatusTryMs = now;
        // One read per attempt; the value is trusted only after STATUS_CONFIRM_READS
        // consecutive identical successful reads (a failure restarts the streak)
        int status = readMagnetStatusOnce(isAz ? _az_hall_i2c_addr : _el_hall_i2c_addr,
                                          MAGNET_CHECK_RUNTIME_MUTEX_MS);
        if (status == -999) {
            axis.statusLast = -999;
            axis.statusStreak = 0;
        } else if (status == axis.statusLast) {
            if (axis.statusStreak < 255) axis.statusStreak++;
        } else {
            axis.statusLast = status;
            axis.statusStreak = 1;
        }
        if (axis.statusStreak < STATUS_CONFIRM_READS || !applyMagnetStatus(axis, status)) {
            if (now - axis.lastNotReadyWarnMs >= SENSOR_NOT_READY_LOG_INTERVAL_MS) {
                axis.lastNotReadyWarnMs = now;
                _logger.warn(String(name) + " position sensor STATUS register still unreadable or "
                             "unconfirmed (I2C) - " + name + " held until it responds");
            }
            return;
        }
    }

    // The filter must be seeded (3 agreeing reads) before the angle is trusted. Read
    // outside _getAngleMutex: before ready only this task reads this axis' filter
    // (EL tare refuses while not ready), and the flag never goes back to false.
    if (!axis.angleFilterInitialized) return;

    // Finalise. degAngle is this tick's filtered reading: with the filter seeded,
    // readFilteredAngle() always returns the filtered (never placeholder) angle.
    if (!isAz && _elStartAnglePending) {
        setElStartAngle(degAngle);
        setCorrectedAngleEl(correctAngle(getAdjustedElStartAngle(), degAngle));
        _elStartAnglePending = false;
        _logger.info("EL START ANGLE: " + String(getElStartAngle()));
    }

    // Reset latch/PID state computed from the placeholder angle via the normal path
    if (isAz) _setPointAzUpdated = true;
    else _setPointElUpdated = true;

    // Ready LAST: the safety task (core 0) reads it
    axis.sensorReady->store(true);
    _logger.info(String(name) + " position sensor came up late - " + name + " axis now active");
}

void MotorSensorController::serviceI2CBusRecovery() {
    // Control task only. Keeps its own view of how long each axis has been held,
    // derived from the atomic hold flags (the hold start time itself lives under
    // _getAngleMutex).
    unsigned long now = millis();
    bool azHold = i2cErrorFlag_az.load();
    bool elHold = i2cErrorFlag_el.load();

    // Publish "a sensor hold was active recently" for the safety task's power checks
    if (azHold || elHold) {
        _lastSensorHoldMs = now;
        _sensorHoldSeen = true;
    }

    if (!azHold) _azHoldSeenMs = 0;
    else if (_azHoldSeenMs == 0) _azHoldSeenMs = now;
    if (!elHold) _elHoldSeenMs = 0;
    else if (_elHoldSeenMs == 0) _elHoldSeenMs = now;

    bool azDue = azHold && (now - _azHoldSeenMs >= I2C_BUS_RECOVERY_FIRST_MS);
    bool elDue = elHold && (now - _elHoldSeenMs >= I2C_BUS_RECOVERY_FIRST_MS);

    // Abort a strayed-address scan once its precondition is gone: never scan or
    // write while EL is held (the bus may be noisy). A pending verify may finish
    // even if AZ already recovered (it only probes).
    if (_azScanState != AZSCAN_IDLE && (elHold || (!azHold && _azScanState != AZSCAN_VERIFY))) {
        _azScanState = AZSCAN_IDLE;
    }

    // AZ-only outage (EL reads fine on the same bus): the bus itself works, so skip
    // the bus re-init (EL may be driving) and look for an AS5600L whose address
    // registers were altered instead.
    if ((azDue && !elHold) || _azScanState != AZSCAN_IDLE) {
        serviceAzAddressScan(now);
        return;
    }

    if (!azDue && !elDue) return;
    if (_busRecoveryAttempted && (now - _lastBusRecoveryMs < I2C_BUS_RECOVERY_INTERVAL_MS)) return;

    // Take the shared bus mutex so no other task (INA219) is using Wire
    if (_i2cMutex != NULL && xSemaphoreTake(_i2cMutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return;  // bus busy, try again next tick
    }

    _busRecoveryAttempted = true;
    _lastBusRecoveryMs = now;

    Wire.end();

    // Standard stuck-slave release: clock SCL 9 times with SDA released, then a STOP
    pinMode(I2C_SDA_PIN, INPUT_PULLUP);
    pinMode(I2C_SCL_PIN, OUTPUT_OPEN_DRAIN | PULLUP);
    digitalWrite(I2C_SCL_PIN, HIGH);
    delayMicroseconds(5);
    for (int i = 0; i < 9; i++) {
        digitalWrite(I2C_SCL_PIN, LOW);
        delayMicroseconds(5);
        digitalWrite(I2C_SCL_PIN, HIGH);
        delayMicroseconds(5);
    }
    // STOP condition: SCL low -> SDA low -> SCL high -> SDA high
    digitalWrite(I2C_SCL_PIN, LOW);
    delayMicroseconds(5);
    pinMode(I2C_SDA_PIN, OUTPUT_OPEN_DRAIN | PULLUP);
    digitalWrite(I2C_SDA_PIN, LOW);
    delayMicroseconds(5);
    digitalWrite(I2C_SCL_PIN, HIGH);
    delayMicroseconds(5);
    digitalWrite(I2C_SDA_PIN, HIGH);
    delayMicroseconds(5);
    // Release both pins
    pinMode(I2C_SDA_PIN, INPUT_PULLUP);
    pinMode(I2C_SCL_PIN, INPUT_PULLUP);

    bool started = Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_CLOCK_HZ);
    Wire.setTimeOut(I2C_TIMEOUT_MS);

    if (_i2cMutex != NULL) xSemaphoreGive(_i2cMutex);

    uint32_t count = i2cBusRecoveries.fetch_add(1) + 1;
    _logger.info("I2C bus recovery #" + String(count) + " performed (sensor hold: AZ=" +
                 String(azHold ? "YES" : "NO") + ", EL=" + String(elHold ? "YES" : "NO") + ")");
    if (!started) {
        _logger.error("I2C bus recovery: Wire.begin() failed");
    }
}

// -----------------------------------------------------------------------------
// Strayed AS5600L (AZ) address scan / repair. RF-corrupted bus traffic can write
// the AS5600L's I2CADDR/I2CUPDT registers (0x20/0x21), after which the chip answers
// at another address until the next power-up. Control task only; spread over ticks
// (a few probes per tick, each chunk under _i2cMutex) so the 5 ms loop never stalls.
// -----------------------------------------------------------------------------

bool MotorSensorController::i2cProbe(uint8_t addr) {
    Wire.beginTransmission(addr);
    return Wire.endTransmission() == 0;  // zero-length write = address probe
}

// Register read for the scan only: never reads from the EL sensor (0x36) or the INA219.
bool MotorSensorController::scanReadRegs(uint8_t addr, uint8_t reg, uint8_t* out, uint8_t n) {
    if (addr == _el_hall_i2c_addr || addr == INA219Manager::I2C_ADDRESS) return false;
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(addr, n) != n || Wire.available() < n) return false;
    for (uint8_t i = 0; i < n; i++) out[i] = Wire.read();
    return true;
}

bool MotorSensorController::readAs5600lAddrRegs(uint8_t addr, uint8_t out[2]) {
    return scanReadRegs(addr, AS5600L_REG_I2CADDR, out, 2);
}

bool MotorSensorController::writeAs5600lAddrReg(uint8_t addr, uint8_t reg, uint8_t value) {
    // !!! NEVER write register 0xFF (BURN): 0x80 burns the angle range, 0x40 PERMANENTLY
    // burns MANG/CONFIG/I2CADDR into OTP. This helper only allows the two volatile
    // address registers (I2CADDR 0x20, I2CUPDT 0x21), and never writes to the EL
    // sensor (0x36) or the INA219.
    // addr 0x00 is accepted (an AS5600L whose I2CADDR became 0). A write to 0x00 is an
    // I2C general call, seen by every device that listens to it: its second byte (0x20
    // here) has no defined general-call meaning (only 0x06 reset and 0x04 are defined;
    // 0x21 has LSB=1, the "hardware general call" form, which only devices that
    // implement it act on). The plain AS5600 has no registers 0x20/0x21 (its datasheet
    // says writes to invalid addresses are not acknowledged), and the INA219 has no
    // register 0x20.
    if (reg != AS5600L_REG_I2CADDR && reg != AS5600L_REG_I2CUPDT) return false;
    if (addr == _el_hall_i2c_addr || addr == INA219Manager::I2C_ADDRESS) return false;
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

// Checks one item read twice from 0x00 (both reads must have succeeded).
bool MotorSensorController::azZeroItemValid(uint8_t item) const {
    if (item >= AZZ_ITEMS || !_azScanZeroReadOk[item][0] || !_azScanZeroReadOk[item][1]) return false;
    const uint8_t* a = _azScanZeroBytes[item][0];
    const uint8_t* b = _azScanZeroBytes[item][1];
    switch (item) {
    case AZZ_ADDR:     // identical, and one register holds address 0
        return a[0] == b[0] && a[1] == b[1] && ((a[0] >> 1) == 0 || (a[1] >> 1) == 0);
    case AZZ_STATUS:   // identical and MD (0x20) set; the other bits are undefined in the
                       // datasheet and non-zero on real parts (observed 0xA7), so not checked
        return a[0] == b[0] && (a[0] & 0x20);
    case AZZ_RAW: {    // high nibble clear in both, 12-bit values within 1 degree
        if ((a[0] & 0xF0) || (b[0] & 0xF0)) return false;
        int v1 = ((a[0] & 0x0F) << 8) | a[1];
        int v2 = ((b[0] & 0x0F) << 8) | b[1];
        int d = abs(v1 - v2);
        if (d > 2048) d = 4096 - d;  // wrap at 0/360
        return d * 360.0f / 4096.0f <= 1.0f;
    }
    case AZZ_AGC:      // non-zero
        return a[0] != 0 && b[0] != 0;
    default:
        return false;
    }
}

void MotorSensorController::serviceAzAddressScan(unsigned long now) {
    const uint8_t home = (uint8_t)_az_hall_i2c_addr;  // 0x40

    if (_azScanState == AZSCAN_IDLE) {
        // At most one scan per I2C_BUS_RECOVERY_INTERVAL_MS
        if (_azScanEverStarted && (now - _azScanLastStartMs < I2C_BUS_RECOVERY_INTERVAL_MS)) return;
        _azScanEverStarted = true;
        _azScanLastStartMs = now;
        _azScanState = AZSCAN_HOME;
        _azScanHomeProbes = 0;
        _azScanCtrlProbes = 0;
        _azScanCtrlOk = false;
        _azScanNextAddr = 0x00;
        _azScanResponderCount = 0;
        _azScanResponderTotal = 0;
        _azScanIdentifyIdx = 0;
        _azScanZeroAck = false;
        _azScanZeroStage = 0;
        memset(_azScanZeroBytes, 0, sizeof(_azScanZeroBytes));
        memset(_azScanZeroReadOk, 0, sizeof(_azScanZeroReadOk));
    }

    // One chunk of bus work per tick, under the shared bus mutex (skip if busy)
    if (_i2cMutex != NULL && xSemaphoreTake(_i2cMutex, pdMS_TO_TICKS(AZ_SCAN_MUTEX_WAIT_MS)) != pdTRUE) {
        return;
    }
    Wire.setTimeOut(AZ_SCAN_XFER_TIMEOUT_MS);
    unsigned long chunkStartUs = micros();

    enum { LOG_NONE, LOG_HOME_ACKS, LOG_CONTROL_FAILED, LOG_NOT_FOUND, LOG_REPAIRED, LOG_VERIFY_FAILED } logEvent = LOG_NONE;
    uint8_t logAddr = 0;

    switch (_azScanState) {
    case AZSCAN_HOME:
        // 1a. Positive control: the EL sensor (reading fine on this bus) must ACK the
        //     same zero-length probe with the same timeout, or a "no ACK" anywhere
        //     proves nothing. Probe only; no register access to the EL sensor here.
        // 1b. Does the AZ sensor still ACK at 0x40? Then this is not an address problem.
        while ((micros() - chunkStartUs) < AZ_SCAN_TICK_BUDGET_US) {
            if (!_azScanCtrlOk) {
                if (_azScanCtrlProbes >= AZ_SCAN_CONTROL_PROBES) break;
                _azScanCtrlProbes++;
                if (i2cProbe((uint8_t)_el_hall_i2c_addr)) _azScanCtrlOk = true;
                continue;
            }
            if (_azScanHomeProbes >= AZ_SCAN_HOME_PROBES) break;
            _azScanHomeProbes++;
            if (i2cProbe(home)) {
                _azScanState = AZSCAN_IDLE;
                logEvent = LOG_HOME_ACKS;
                break;
            }
        }
        if (_azScanState == AZSCAN_HOME) {
            if (!_azScanCtrlOk && _azScanCtrlProbes >= AZ_SCAN_CONTROL_PROBES) {
                _azScanState = AZSCAN_IDLE;  // control failed: no conclusion possible
                logEvent = LOG_CONTROL_FAILED;
            } else if (_azScanCtrlOk && _azScanHomeProbes >= AZ_SCAN_HOME_PROBES) {
                _azScanState = AZSCAN_SWEEP;
            }
        }
        break;

    case AZSCAN_SWEEP: {
        // 2. Probe 0x00..0x7F except EL (0x36), the INA219 and 0x40 (already probed).
        //    0x00 is tracked separately (general-call address, extra identification).
        uint8_t probes = 0;
        while (_azScanNextAddr <= 0x7F && probes < AZ_SCAN_PROBES_PER_TICK &&
               (micros() - chunkStartUs) < AZ_SCAN_TICK_BUDGET_US) {
            uint8_t a = _azScanNextAddr++;
            if (a == _el_hall_i2c_addr || a == INA219Manager::I2C_ADDRESS || a == home) continue;
            probes++;
            if (i2cProbe(a)) {
                if (a == 0x00) {
                    _azScanZeroAck = true;
                } else {
                    if (_azScanResponderCount < AZ_SCAN_MAX_RESPONDERS) {
                        _azScanResponders[_azScanResponderCount] = a;
                        _azScanRespRegsOk[_azScanResponderCount] = false;
                        _azScanResponderCount++;
                    }
                    if (_azScanResponderTotal < 255) _azScanResponderTotal++;
                }
            }
        }
        if (_azScanNextAddr > 0x7F) {
            if (_azScanResponderCount > 0) {
                _azScanState = AZSCAN_IDENTIFY;
                _azScanIdentifyIdx = 0;
            } else if (_azScanZeroAck) {
                _azScanState = AZSCAN_IDENTIFY_ZERO;
                _azScanZeroStage = 0;
            } else {
                _azScanState = AZSCAN_IDLE;
                logEvent = LOG_NOT_FOUND;
            }
        }
        break;
    }

    case AZSCAN_IDENTIFY: {
        // 3. One responder per tick: read I2CADDR/I2CUPDT twice; both reads must
        //    succeed and match, and one register must hold this device's address.
        uint8_t i = _azScanIdentifyIdx;
        uint8_t a = _azScanResponders[i];
        uint8_t r1[2] = {0, 0}, r2[2] = {0, 0};
        bool ok = readAs5600lAddrRegs(a, r1) && readAs5600lAddrRegs(a, r2) &&
                  r1[0] == r2[0] && r1[1] == r2[1];
        _azScanRespRegs[i][0] = r1[0];
        _azScanRespRegs[i][1] = r1[1];
        _azScanRespRegsOk[i] = ok;
        bool identified = ok && ((r1[0] >> 1) == a || (r1[1] >> 1) == a);

        if (identified && i2cErrorFlag_el.load()) {
            _azScanState = AZSCAN_IDLE;  // EL just went into hold: bus suspect, don't write
        } else if (identified) {
            // 4. Repair (temporary, volatile): same two writes as the reference
            //    library's setAddress(). Never touches register 0xFF.
            //    Both writes are always attempted and their results ignored: the
            //    datasheet doesn't say at which write the address switches (if it
            //    switches after I2CADDR, the I2CUPDT write NACKs at the old address
            //    even though the repair worked). Only the verify step decides.
            writeAs5600lAddrReg(a, AS5600L_REG_I2CADDR, (uint8_t)(home << 1));
            writeAs5600lAddrReg(a, AS5600L_REG_I2CUPDT, (uint8_t)(home << 1));
            _azScanRepairAddr = a;
            _azScanState = AZSCAN_VERIFY;  // verify next tick
        } else if (++_azScanIdentifyIdx >= _azScanResponderCount) {
            if (_azScanZeroAck) {
                _azScanState = AZSCAN_IDENTIFY_ZERO;
                _azScanZeroStage = 0;
            } else {
                _azScanState = AZSCAN_IDLE;
                logEvent = LOG_NOT_FOUND;
            }
        }
        break;
    }

    case AZSCAN_IDENTIFY_ZERO: {
        // 3b. 0x00 is the general-call address: any device that listens to general
        //     calls may ACK the probe, so the register check alone is not enough.
        //     One item per tick, each read twice (both reads must succeed):
        //     STATUS, RAW ANGLE, AGC, then I2CADDR/I2CUPDT last so the final
        //     identification read and the repair writes share one mutex hold.
        static const uint8_t order[AZZ_ITEMS] = {AZZ_STATUS, AZZ_RAW, AZZ_AGC, AZZ_ADDR};
        static const uint8_t regOf[AZZ_ITEMS] = {AS5600L_REG_I2CADDR, AS5600_REG_STATUS,
                                                 AS5600_REG_RAW_ANGLE, AS5600_REG_AGC};
        static const uint8_t lenOf[AZZ_ITEMS] = {2, 1, 2, 1};
        if (_azScanZeroStage >= AZZ_ITEMS) {  // defensive
            _azScanState = AZSCAN_IDLE;
            break;
        }
        uint8_t item = order[_azScanZeroStage++];
        for (uint8_t r = 0; r < 2; r++) {
            _azScanZeroReadOk[item][r] = scanReadRegs(0x00, regOf[item], _azScanZeroBytes[item][r], lenOf[item]);
        }
        if (_azScanZeroStage < AZZ_ITEMS) break;  // more items next tick

        bool identified = azZeroItemValid(AZZ_ADDR) && azZeroItemValid(AZZ_STATUS) &&
                          azZeroItemValid(AZZ_RAW) && azZeroItemValid(AZZ_AGC);
        if (identified && i2cErrorFlag_el.load()) {
            _azScanState = AZSCAN_IDLE;  // EL just went into hold: bus suspect, don't write
        } else if (identified) {
            // 4b. Same repair as above, still inside the mutex hold of the final
            //     identification read (see writeAs5600lAddrReg for why a write to
            //     0x00 is safe for the other devices on the bus).
            writeAs5600lAddrReg(0x00, AS5600L_REG_I2CADDR, (uint8_t)(home << 1));
            writeAs5600lAddrReg(0x00, AS5600L_REG_I2CUPDT, (uint8_t)(home << 1));
            _azScanRepairAddr = 0x00;
            _azScanState = AZSCAN_VERIFY;  // verify next tick
        } else {
            _azScanState = AZSCAN_IDLE;
            logEvent = LOG_NOT_FOUND;
        }
        break;
    }

    case AZSCAN_VERIFY: {
        bool homeAcks = i2cProbe(home);
        bool oldAcks;
        if (_azScanRepairAddr == 0x00) {
            // A probe of 0x00 can be ACKed by any general-call listener; only an
            // addressed device answers the read phase, so use a register read.
            uint8_t tmp[2];
            oldAcks = readAs5600lAddrRegs(0x00, tmp);
        } else {
            oldAcks = i2cProbe(_azScanRepairAddr);
        }
        _azScanState = AZSCAN_IDLE;
        logAddr = _azScanRepairAddr;
        logEvent = (homeAcks && !oldAcks) ? LOG_REPAIRED : LOG_VERIFY_FAILED;
        break;
    }

    default:
        _azScanState = AZSCAN_IDLE;
        break;
    }

    Wire.setTimeOut(I2C_TIMEOUT_MS);
    if (_i2cMutex != NULL) xSemaphoreGive(_i2cMutex);

    // Logging after releasing the bus
    switch (logEvent) {
    case LOG_HOME_ACKS:
        if (!_azScanAckLogged || now - _azScanAckLogMs >= AZ_SCAN_LOG_INTERVAL_MS) {
            _azScanAckLogged = true;
            _azScanAckLogMs = now;
            _logger.warn("AZ sensor ACKs at 0x40 but its angle reads are failing (not an address problem)");
        }
        break;
    case LOG_CONTROL_FAILED:
        if (!_azScanCtrlFailLogged || now - _azScanCtrlFailLogMs >= AZ_SCAN_LOG_INTERVAL_MS) {
            _azScanCtrlFailLogged = true;
            _azScanCtrlFailLogMs = now;
            _logger.warn("AZ address scan aborted: its control probe of the EL sensor at 0x" +
                         String(_el_hall_i2c_addr, HEX) + " got no ACK in " + String(AZ_SCAN_CONTROL_PROBES) +
                         " attempts, so no conclusion can be drawn");
        }
        break;
    case LOG_NOT_FOUND:
        if (!_azScanNotFoundLogged || now - _azScanNotFoundLogMs >= AZ_SCAN_LOG_INTERVAL_MS) {
            _azScanNotFoundLogged = true;
            _azScanNotFoundLogMs = now;
            String msg = "AZ sensor not found at 0x40. Other responders: ";
            if (_azScanResponderTotal == 0) {
                msg += "none";
            } else {
                for (uint8_t i = 0; i < _azScanResponderCount; i++) {
                    if (i > 0) msg += ", ";
                    msg += "0x" + String(_azScanResponders[i], HEX);
                    if (_azScanRespRegsOk[i]) {
                        msg += " (reg 0x20=0x" + String(_azScanRespRegs[i][0], HEX) +
                               " 0x21=0x" + String(_azScanRespRegs[i][1], HEX) + ")";
                    } else {
                        msg += " (reg read failed/inconsistent)";
                    }
                }
                if (_azScanResponderTotal > _azScanResponderCount) {
                    msg += " (+" + String(_azScanResponderTotal - _azScanResponderCount) + " more)";
                }
            }
            if (!_azScanZeroAck) {
                msg += ". 0x00: no ACK";
            } else {
                // 0x00 ACKed but was not identified: every byte read from it
                static const char* const names[AZZ_ITEMS] = {"0x20/0x21", "STATUS", "RAW ANGLE", "AGC"};
                static const uint8_t lens[AZZ_ITEMS] = {2, 1, 2, 1};
                msg += ". 0x00: ACK, not identified (";
                for (uint8_t item = 0; item < AZZ_ITEMS; item++) {
                    if (item > 0) msg += "; ";
                    msg += names[item];
                    msg += ":";
                    for (uint8_t r = 0; r < 2; r++) {
                        msg += (r == 0) ? " " : " / ";
                        if (!_azScanZeroReadOk[item][r]) {
                            msg += "read failed";
                            continue;
                        }
                        for (uint8_t b = 0; b < lens[item]; b++) {
                            char hx[8];
                            snprintf(hx, sizeof(hx), "%s0x%02X", b > 0 ? " " : "", _azScanZeroBytes[item][r][b]);
                            msg += hx;
                        }
                    }
                }
                msg += ")";
            }
            msg += " (control: EL 0x" + String(_el_hall_i2c_addr, HEX) + " ACK ok)";
            _logger.warn(msg);
        }
        break;
    case LOG_REPAIRED: {
        uint32_t n = azAddressRepairs.fetch_add(1) + 1;
        _logger.warn("AZ sensor was answering at 0x" + String(logAddr, HEX) +
                     " instead of 0x40 (address registers altered, most likely by RF) and has been restored"
                     " (repair #" + String(n) + ")");
        break;
    }
    case LOG_VERIFY_FAILED:
        _logger.error("AZ sensor address repair at 0x" + String(logAddr, HEX) +
                      " failed to verify - will retry on the next scan");
        break;
    default:
        break;
    }
}

// =============================================================================
// SETPOINT AND ANGLE ACCESS METHODS (updated with wind stow checks)
// =============================================================================

float MotorSensorController::getSetPointAz() {
    float result = 0;
    if (_setPointMutex != NULL && xSemaphoreTake(_setPointMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        result = _setpoint_az;
        xSemaphoreGive(_setPointMutex);
    }
    return result;
}

float MotorSensorController::getSetPointEl() {
    float result = 0;
    if (_setPointMutex != NULL && xSemaphoreTake(_setPointMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        result = _setpoint_el;
        xSemaphoreGive(_setPointMutex);
    }
    return result;
}

void MotorSensorController::setCorrectedAngleAz(float value) {
    if (_correctedAngleMutex != NULL && xSemaphoreTake(_correctedAngleMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        _correctedAngle_az = value;
        xSemaphoreGive(_correctedAngleMutex);
    }
}

void MotorSensorController::setCorrectedAngleEl(float value) {
    if (_correctedAngleMutex != NULL && xSemaphoreTake(_correctedAngleMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        _correctedAngle_el = value;
        xSemaphoreGive(_correctedAngleMutex);
    }
}

float MotorSensorController::getCorrectedAngleAz() {
    float result = 0;
    if (_correctedAngleMutex != NULL && xSemaphoreTake(_correctedAngleMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        result = _correctedAngle_az;
        xSemaphoreGive(_correctedAngleMutex);
    }
    return result;
}

float MotorSensorController::getCorrectedAngleEl() {
    float result = 0;
    if (_correctedAngleMutex != NULL && xSemaphoreTake(_correctedAngleMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        result = _correctedAngle_el;
        xSemaphoreGive(_correctedAngleMutex);
    }
    return result;
}

double MotorSensorController::getAxisError(const AxisState& axis) {
    double result = 0;
    if (_errorMutex != NULL && xSemaphoreTake(_errorMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        result = *axis.error;
        xSemaphoreGive(_errorMutex);
    }
    return result;
}

double MotorSensorController::getErrorAz() {
    return getAxisError(_az);
}

void MotorSensorController::setErrorAz(float value) {
    if (_errorMutex != NULL && xSemaphoreTake(_errorMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        _error_az = value;
        xSemaphoreGive(_errorMutex);
    }
}

double MotorSensorController::getErrorEl() {
    return getAxisError(_el);
}

void MotorSensorController::setErrorEl(float value) {
    if (_errorMutex != NULL && xSemaphoreTake(_errorMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        _error_el = value;
        xSemaphoreGive(_errorMutex);
    }
}

float MotorSensorController::getElStartAngle() {
    float result = 0;
    if (_el_startAngleMutex != NULL && xSemaphoreTake(_el_startAngleMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        result = _el_startAngle;
        xSemaphoreGive(_el_startAngleMutex);
    }
    return result;
}

void MotorSensorController::setElStartAngle(float value) {
    if (_el_startAngleMutex != NULL && xSemaphoreTake(_el_startAngleMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        _el_startAngle = value;
        xSemaphoreGive(_el_startAngleMutex);
    }

    // NVS write outside mutex — can block during wear-leveling
    _preferences.putFloat("el_cal", value);
}

int MotorSensorController::getMinVoltageThreshold() {
    return _minVoltageThreshold;
}

void MotorSensorController::setMinVoltageThreshold(int value) {
    if (value > 0 && value < 20) {
        _minVoltageThreshold = value;
        _preferences.putInt("MIN_VOLTAGE", value);
        _logger.info("MIN_VOLTAGE_THRESHOLD set to: " + String(value) + "V");
    }
}

int MotorSensorController::getMaxPowerFaultAz() {
    return _maxPowerFaultAz;
}

void MotorSensorController::setMaxPowerFaultAz(int value) {
    if (value >= 1 && value <= 25) {
        _maxPowerFaultAz = value;
        _preferences.putInt("MAX_PWR_AZ", value);
        _logger.info("MAX_FAULT_POWER_AZ set to: " + String(value) + "W");
    }
}

int MotorSensorController::getMaxPowerFaultEl() {
    return _maxPowerFaultEl;
}

void MotorSensorController::setMaxPowerFaultEl(int value) {
    if (value >= 1 && value <= 25) {
        _maxPowerFaultEl = value;
        _preferences.putInt("MAX_PWR_EL", value);
        _logger.info("MAX_FAULT_POWER_EL set to: " + String(value) + "W");
    }
}

int MotorSensorController::getMaxPowerFaultTotal() {
    return _maxPowerFaultTotal;
}

void MotorSensorController::setMaxPowerFaultTotal(int value) {
    if (value >= 1 && value <= 25) {
        _maxPowerFaultTotal = value;
        _preferences.putInt("MAX_PWR_TOT", value);
        _logger.info("MAX_FAULT_POWER_TOTAL set to: " + String(value) + "W");
    }
}

bool MotorSensorController::isAxisMotionBlocked(const AxisState& axis, bool ignoreLowVoltageHold) const {
    // The latched hard stop blocks both axes, wind stow included, so the axes
    // never count as driven (isAxisDriven(): power checks, stow watchdog).
    // Non-latching motion block: sensor hold, sensor not ready yet, no power
    // monitoring (INA219 unavailable) or low-voltage hold. The last two are not
    // applied during emergency wind stow, where power/voltage limits are bypassed
    // by design. During a stow, an axis whose stow attempt failed (no progress or
    // over the stow power ceiling) is stopped for the rest of that stow.
    // Calibration-mode jogging is not affected (the hard stop blocks it
    // separately, see runControlLoop() and calMoveMotor()).
    if (hardStop.load()) return true;
    if (axis.i2cErrorFlag->load() || !axis.sensorReady->load()) return true;
    if (!ina219Manager.isSensorAvailable() && !_windStowActive.load()) return true;
    if (!ignoreLowVoltageHold && lowVoltageHold.load() && !_windStowActive.load()) return true;
    if (_windStowActive.load() &&
        (&axis == &_az ? _windStowFailedAz.load() : _windStowFailedEl.load())) return true;
    return false;
}

bool MotorSensorController::isAxisDriven(bool azimuth, bool ignoreLowVoltageHold) {
    // An axis whose motion is blocked has its motor stopped, so it does not count as active
    if (azimuth) {
        return setPointState_az.load() && !_isAzMotorLatched.load() && !isFaultBlockingMotion() &&
               !isAxisMotionBlocked(_az, ignoreLowVoltageHold);
    }
    return setPointState_el.load() && !_isElMotorLatched.load() && !isFaultBlockingMotion() &&
           !isAxisMotionBlocked(_el, ignoreLowVoltageHold);
}

int MotorSensorController::getActivePowerThreshold() {
    return powerThresholdFor(isAxisDriven(true), isAxisDriven(false));
}

int MotorSensorController::powerThresholdFor(bool azActive, bool elActive) {
    if (azActive && elActive) return _maxPowerFaultTotal.load();
    if (azActive) return _maxPowerFaultAz.load();
    if (elActive) return _maxPowerFaultEl.load();
    return _maxPowerFaultTotal.load();
}

// =============================================================================
// CONFIGURATION PARAMETER SETTERS (unchanged from original)
// =============================================================================

int MotorSensorController::getMotorSpeedPctAz() const {
    // PWM 0 = full speed, 255 = stopped. currentSpeed is the actual PWM value.
    // When motor is stopped, currentSpeed = MIN_AZ_SPEED but PWM pin is set to 255.
    // Report based on active state: if not active, 0%.
    if (!setPointState_az.load() || _isAzMotorLatched.load() || isFaultBlockingMotion() ||
        isAxisMotionBlocked(_az)) return 0;
    int pct = (int)(100.0f * (1.0f - (float)_az.currentSpeed / 255.0f));
    return constrain(pct, 0, 100);
}

int MotorSensorController::getMotorSpeedPctEl() const {
    if (!setPointState_el.load() || _isElMotorLatched.load() || isFaultBlockingMotion() ||
        isAxisMotionBlocked(_el)) return 0;
    int pct = (int)(100.0f * (1.0f - (float)_el.currentSpeed / 255.0f));
    return constrain(pct, 0, 100);
}

void MotorSensorController::setPEl(int value) {
    if (value >= 0 && value <= 1000) {
        P_el = value;
        _preferences.putInt("P_el", value);
        _logger.info("P_el set to: " + String(value));
    }
}

void MotorSensorController::setPAz(int value) {
    if (value >= 0 && value <= 1000) {
        P_az = value;
        _preferences.putInt("P_az", value);
        _logger.info("P_az set to: " + String(value));
    }
}

void MotorSensorController::setIEl(float value) {
    if (value >= 0.0f && value <= 1000.0f) {
        I_el = value;
        _preferences.putFloat("I_el", value);
        _logger.info("I_el set to: " + String(value));
    }
}

void MotorSensorController::setIAz(float value) {
    if (value >= 0.0f && value <= 1000.0f) {
        I_az = value;
        _preferences.putFloat("I_az", value);
        _logger.info("I_az set to: " + String(value));
    }
}

void MotorSensorController::setDEl(float value) {
    if (value >= 0.0f && value <= 1000.0f) {
        D_el = value;
        _preferences.putFloat("D_el", value);
        _logger.info("D_el set to: " + String(value));
    }
}

void MotorSensorController::setDAz(float value) {
    if (value >= 0.0f && value <= 1000.0f) {
        D_az = value;
        _preferences.putFloat("D_az", value);
        _logger.info("D_az set to: " + String(value));
    }
}

void MotorSensorController::setMinElSpeed(int value) {
    if (value >= 0 && value <= 255) {
        MIN_EL_SPEED = value;
        _preferences.putInt("MIN_EL_SPEED", value);
        reapplyMaxSpeedPercents(false);
        _logger.info("MIN_EL_SPEED set to: " + String(value));
    }
}

void MotorSensorController::setMinAzSpeed(int value) {
    if (value >= 0 && value <= 255) {
        MIN_AZ_SPEED = value;
        _preferences.putInt("MIN_AZ_SPEED", value);
        reapplyMaxSpeedPercents(true);
        _logger.info("MIN_AZ_SPEED set to: " + String(value));
    }
}

void MotorSensorController::setMinAzTolerance(float value) {
    if (value > 0 && value <= 10.0) {
        _MIN_AZ_TOLERANCE = value;
        _preferences.putFloat("MIN_AZ_TOL", value);
        _logger.info("MIN_AZ_TOLERANCE set to: " + String(value));
    }
}

void MotorSensorController::setMinElTolerance(float value) {
    if (value > 0 && value <= 10.0) {
        _MIN_EL_TOLERANCE = value;
        _preferences.putFloat("MIN_EL_TOL", value);
        _logger.info("MIN_EL_TOLERANCE set to: " + String(value));
    }
}

float MotorSensorController::getAzOffset() {
    float result = 0.0;
    if (_offsetMutex != NULL && xSemaphoreTake(_offsetMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        result = _az_offset;
        xSemaphoreGive(_offsetMutex);
    }
    return result;
}

void MotorSensorController::setAzOffset(float offset) {
    // Validate offset range (±180 degrees should be sufficient)
    if (isnan(offset) || offset < -180.0 || offset > 180.0) {
        _logger.warn("AZ offset out of range: " + String(offset, 3) + "° (range: ±180°)");
        return;
    }

    if (_offsetMutex != NULL && xSemaphoreTake(_offsetMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        _az_offset = offset;
        _setPointAzUpdated = true;
        xSemaphoreGive(_offsetMutex);
    }

    // Reset direction lock — offset shifts the coordinate frame,
    // invalidating the tracked movement direction
    _az.dirLockDirection = 0;
    _az.dirLockHasTracked = false;
    _az.dirLockChangeCount = 0;

    // Explicitly unlatch — previous latch position is no longer valid
    _isAzMotorLatched = false;

    // NVS write outside mutex — can block during wear-leveling
    _preferences.putFloat("az_offset", offset);
    _logger.info("AZ angle offset set to: " + String(offset, 3) + "°");
}

float MotorSensorController::getElOffset() {
    float result = 0.0;
    if (_offsetMutex != NULL && xSemaphoreTake(_offsetMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        result = _el_offset;
        xSemaphoreGive(_offsetMutex);
    }
    return result;
}

void MotorSensorController::setElOffset(float offset) {
    // Validate offset range (±5 degrees should be sufficient for elevation)
    if (offset < -5.0 || offset > 5.0) {
        _logger.warn("EL offset out of range: " + String(offset, 3) + "° (range: ±5°)");
        return;
    }

    if (_offsetMutex != NULL && xSemaphoreTake(_offsetMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        _el_offset = offset;
        _setPointElUpdated = true;
        xSemaphoreGive(_offsetMutex);
    }

    // Reset direction lock — offset shifts the coordinate frame,
    // invalidating the tracked movement direction
    _el.dirLockDirection = 0;
    _el.dirLockHasTracked = false;
    _el.dirLockChangeCount = 0;

    // Explicitly unlatch — previous latch position is no longer valid
    _isElMotorLatched = false;

    // NVS write outside mutex — can block during wear-leveling
    _preferences.putFloat("el_offset", offset);
    _logger.info("EL angle offset set to: " + String(offset, 3) + "°");
}

// Helper methods to get offset-adjusted start angles
float MotorSensorController::getAdjustedAzStartAngle() {
    // Subtract offset from start angle (this adds offset to final corrected angle)
    return _az_startAngle - getAzOffset();
}

float MotorSensorController::getAdjustedElStartAngle() {
    // Subtract offset from start angle (this adds offset to final corrected angle) 
    return getElStartAngle() - getElOffset();
}

// =============================================================================
// CALIBRATION METHODS (unchanged from original)
// =============================================================================

void MotorSensorController::activateCalMode(bool on) {
    if (_calMutex != NULL && xSemaphoreTake(_calMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        if (on) {
            calMode = true;
            global_fault = false;
            setPWM(_pwm_pin_az, 255);
            setPWM(_pwm_pin_el, 255);
            _logger.info("calMode set to true");
        } else {
            calMode = false;
            // No jog survives leaving cal mode: pending or running jog cleared,
            // both motors off (the controller takes over on the next tick)
            _calRunTime = 0;
            _calAxis[0] = '\0';
            _calState = 0;
            _calJogAxis = CAL_JOG_NONE;
            setPWM(_pwm_pin_az, 255);
            setPWM(_pwm_pin_el, 255);

            // Reset motor latches and PID state so motors resume moving to setpoint
            _isAzMotorLatched = false;
            _isElMotorLatched = false;
            _az.prevError = 0;
            _az.errorIntegral = 0.0;
            _az.prevRawError = 0.0;
            _az.filteredDTerm = 0.0;
            _el.prevError = 0;
            _el.errorIntegral = 0.0;
            _el.prevRawError = 0.0;
            _el.filteredDTerm = 0.0;

            _logger.info("calMode set to false");
        }
        xSemaphoreGive(_calMutex);
    } else {
        _logger.warn(String("Calibration mode ") + (on ? "ON" : "OFF") +
                     " not applied: calibration state busy - try again");
    }
}

// Jog request (web /moveAz /moveEl, serial MV_AZ MV_EL). runTimeStr is the jog
// time in ms, its sign the direction; whitespace around the number is allowed
// (serial passes " 600" for "MV_AZ 600"). 0 ends a running jog and is always
// accepted. Anything that is not a whole number, or a time beyond
// CAL_JOG_MAX_MS, is refused (not clamped), as is a jog while a power hold
// applies (calJogHold()). A new request restarts the jog timer.
MotorSensorController::CalJogResult MotorSensorController::calMoveMotor(const char* runTimeStr, const char* axis) {
    // No jogging while the hard stop is latched (cal mode itself may be entered/left)
    if (hardStop.load()) {
        noteHardStopRefusal("calibration jog");
        return { 409, "HARD STOP is on - release it to move the dish" };
    }

    const char* s = (runTimeStr != nullptr) ? runTimeStr : "";
    char* end = nullptr;
    long runTime = strtol(s, &end, 10);   // skips leading whitespace; out of range -> LONG_MIN/MAX
    bool isNumber = (end != s);
    while (isNumber && isspace((unsigned char)*end)) end++;
    if (isNumber && *end != '\0') isNumber = false;

    CalJogResult result = { 200, nullptr };
    if (_calMutex == NULL || xSemaphoreTake(_calMutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        result = { 409, "Calibration state busy - try again" };
    } else {
        if (!calMode) {
            result = { 200, "Calibration mode OFF; ignoring calMove request." };
        } else if (!isNumber) {
            result = { 400, "Jog refused: the jog time must be a whole number of milliseconds" };
        } else if (runTime > CAL_JOG_MAX_MS || runTime < -CAL_JOG_MAX_MS) {
            // Keep the text in step with CAL_JOG_MAX_MS
            result = { 400, "Jog refused: the jog time is limited to 5000 ms in either direction" };
        } else {
            const char* hold = (runTime != 0) ? calJogHold(true) : nullptr;
            if (hold != nullptr) {
                result = { 409, hold };
            } else {
                _calRunTime = (int)runTime;
                safeCopy(_calAxis, axis, sizeof(_calAxis));
                _calState = 0;   // (re)start: the control task takes a new start time
            }
        }
        xSemaphoreGive(_calMutex);
    }

    if (result.reason != nullptr && result.status != 200) {
        _logger.warn("Calibration jog " + String(axis != nullptr ? axis : "?") + " (" + String(s) + "): " + result.reason);
    }
    return result;
}

// Power hold that blocks calibration jogs (refused at request time, cancelled if
// running), or nullptr. Deliberately not applied: the sensor (angle) hold - jogs
// are open-loop and cal mode exists for untrusted angles - and a latched
// over-power fault, since jogging back out is how a jam is freed.
const char* MotorSensorController::calJogHold(bool request) const {
    if (!ina219Manager.isSensorAvailable()) {
        return request ? "Jog refused: power monitor (INA219) not responding" : "power monitor (INA219) not responding";
    }
    if (lowVoltageFault.load()) {
        return request ? "Jog refused: low-voltage fault latched" : "low-voltage fault latched";
    }
    if (lowVoltageHold.load()) {
        return request ? "Jog refused: low-voltage hold" : "low-voltage hold";
    }
    return nullptr;
}

// Ends any calibration jog (pending or running): both motors off, jog state
// cleared. Returns false, with nothing changed, if _calMutex was busy.
bool MotorSensorController::endCalJog(bool& wasJogging) {
    wasJogging = false;
    if (_calMutex == NULL || xSemaphoreTake(_calMutex, pdMS_TO_TICKS(100)) != pdTRUE) return false;
    wasJogging = (_calRunTime != 0 || _calState != 0);
    setPWM(_pwm_pin_az, 255);
    setPWM(_pwm_pin_el, 255);
    _calRunTime = 0;
    _calAxis[0] = '\0';
    _calState = 0;
    _calJogAxis = CAL_JOG_NONE;
    xSemaphoreGive(_calMutex);
    return true;
}

// Calibration jog power supervision (safety task, every pass). The normal
// over-power detection is off in cal mode; a running jog is held to its own
// axis limit instead. Power above it continuously for OVER_POWER_FAULT_MS
// cancels the jog with one WARN. No fault latches and no backoff runs, so the
// user can jog back out (a new jog is allowed at once). The timer restarts when
// no jog runs, the jog axis changes, cal mode is off or power data is untrusted.
void MotorSensorController::serviceCalJogPower() {
    uint8_t jog = calMode.load() ? _calJogAxis.load() : CAL_JOG_NONE;
    bool dataStale = false;
    if (jog == CAL_JOG_NONE || jog != _calJogPowerAxis || arePowerChecksSuspended(dataStale, true)) {
        _calJogPowerAxis = jog;
        _calJogOverPowerStart = 0;
        _calJogPeakW = 0.0f;
        return;
    }

    float power = ina219Manager.getPower();
    int limit = (jog == CAL_JOG_AZ) ? _maxPowerFaultAz.load() : _maxPowerFaultEl.load();
    if (power <= limit) {
        _calJogOverPowerStart = 0;
        _calJogPeakW = 0.0f;
        return;
    }

    unsigned long now = millis();
    if (_calJogOverPowerStart == 0) {
        _calJogOverPowerStart = now;
        _calJogPeakW = power;
        return;
    }
    if (power > _calJogPeakW) _calJogPeakW = power;
    if (now - _calJogOverPowerStart < OVER_POWER_FAULT_MS) return;

    bool wasJogging = false;
    if (!endCalJog(wasJogging)) {
        // Calibration state busy: motors off now, cancel retried next pass
        setPWM(_pwm_pin_az, 255);
        setPWM(_pwm_pin_el, 255);
        _logger.warn("Calibration jog over power: calibration state busy - retrying the cancel");
        return;
    }
    _logger.warn("Calibration jog stopped: " + String(jog == CAL_JOG_AZ ? "AZ" : "EL") + " power " +
                 String(_calJogPeakW, 1) + "W above the " + String(limit) +
                 "W limit for over 1s. Rotator may be stuck or jammed. Make sure the stow bolt has been removed!");
    _calJogOverPowerStart = 0;
    _calJogPeakW = 0.0f;
}

bool MotorSensorController::calibrate_elevation() {
    if (!calMode) return false;

    if (!elSensorReady.load()) {
        _logger.error("EL tare refused: EL position sensor has not come up yet (not ready)");
        Serial.println("EL CAL FAILED - EL SENSOR UNREADABLE");
        return false;
    }

    float tareAngle = readFilteredAngle(_el_hall_i2c_addr, _el);
    if (i2cErrorFlag_el.load()) {
        // Feedback is not valid — refuse to tare against a stale angle
        _logger.error("EL tare refused: EL position sensor is unreadable (sensor hold active)");
        Serial.println("EL CAL FAILED - EL SENSOR UNREADABLE");
        return false;
    }
    setElStartAngle(tareAngle);
    Serial.println("EL CAL DONE");
    return true;
}

void MotorSensorController::handleCalibrationMode() {
    // The jog state is read, checked and acted on under one _calMutex take, so a
    // jog ended by another task (cancelCalJog(), activateCalMode(false), the
    // safety task's power check) is never followed by a stale full-power write.
    if (_calMutex == NULL || xSemaphoreTake(_calMutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        // State unavailable this tick: both motors off (a running jog goes on next tick)
        analogWrite(_pwm_pin_az, 255);
        analogWrite(_pwm_pin_el, 255);
        return;
    }

    const char* holdReason = nullptr;   // logged after the mutex is released
    bool badAxis = false;
    char badAxisName[4] = "";

    // A pending request starts a jog (state 0 -> 1) with a new start time
    if (_calState == 0 && _calRunTime != 0 && _calAxis[0] != '\0') {
        _calMoveStartTime = millis();
        _calState = 1;
    }

    if (_calState == 0) {
        // No jog: both motors stopped
        _calJogAxis = CAL_JOG_NONE;
        analogWrite(_pwm_pin_az, 255);
        analogWrite(_pwm_pin_el, 255);
        digitalWrite(_pwm_pin_az, 1);
        digitalWrite(_pwm_pin_el, 1);
    } else {
        int runTime = _calRunTime;
        int directionPin = -1, pwmPin = -1, otherPwmPin = -1;
        bool invert = false;
        uint8_t jogAxis = CAL_JOG_NONE;

        if (strcasecmp(_calAxis, "AZ") == 0) {
            directionPin = _ccw_pin_az;
            pwmPin = _pwm_pin_az;
            otherPwmPin = _pwm_pin_el;
            invert = _azCfg.invertDir;
            jogAxis = CAL_JOG_AZ;
        } else if (strcasecmp(_calAxis, "EL") == 0) {
            directionPin = _ccw_pin_el;
            pwmPin = _pwm_pin_el;
            otherPwmPin = _pwm_pin_az;
            invert = _elCfg.invertDir;
            jogAxis = CAL_JOG_EL;
        }

        // End checks come before anything is driven, so an expired, stopped or
        // blocked jog never gets another full-power tick
        bool endJog = false;
        if (jogAxis == CAL_JOG_NONE) {
            badAxis = true;
            safeCopy(badAxisName, _calAxis, sizeof(badAxisName));
            endJog = true;
        } else if (hardStop.load()) {
            // Hard stop engaged by another task while this tick was under way
            // (runControlLoop() returns before cal mode while it is on)
            endJog = true;
        } else if ((holdReason = calJogHold(false)) != nullptr) {
            endJog = true;
        } else if (runTime == 0 || millis() - _calMoveStartTime > (unsigned long)(runTime < 0 ? -runTime : runTime)) {
            endJog = true;
        }

        if (endJog) {
            analogWrite(_pwm_pin_az, 255);
            analogWrite(_pwm_pin_el, 255);
            _calRunTime = 0;
            _calAxis[0] = '\0';
            _calState = 0;
            _calJogAxis = CAL_JOG_NONE;
        } else {
            _calJogAxis = jogAxis;
            analogWrite(otherPwmPin, 255);   // one motor at a time (the axis can change between requests)
            digitalWrite(directionPin, (runTime > 0) ^ invert);
            analogWrite(pwmPin, 0);
        }
    }
    xSemaphoreGive(_calMutex);

    if (badAxis) _logger.error("Invalid calibration axis: " + String(badAxisName));
    if (holdReason != nullptr) _logger.warn("Calibration jog stopped: " + String(holdReason));
}

// =============================================================================
// UTILITY METHODS (unchanged from original)
// =============================================================================

void MotorSensorController::handleOscillationDetection() {
    // Save the cable-wrap state (count + side, "az_wrap") when it changed, outside
    // calibration mode. Once something is saved, only while the dish is at least
    // AZ_WRAP_SAVE_MARGIN_DEG past both boundaries: jitter at 180° (or 0/360) must
    // not write flash on every toggle, and a save left one boundary behind is
    // resolved at boot (the dish is then found on the other side of the saved side
    // and calcIfNeedsUnwind() counts the nearer boundary).
    bool countSaved = false;
    int live = _azWrapLive.load();
    int saved = _azWrapSaved.load();
    unsigned long nowMs = millis();
    if (live != AZ_WRAP_UNKNOWN && live != saved && !calMode &&
        !(_azWrapSaveFailed && nowMs - _azWrapSaveFailMs < AZ_WRAP_SAVE_RETRY_MS)) {
        float a = getCorrectedAngleAz();
        bool pastBoundary = isfinite(a) &&
            ((a >= AZ_WRAP_SAVE_MARGIN_DEG && a <= 180.0f - AZ_WRAP_SAVE_MARGIN_DEG) ||
             (a >= 180.0f + AZ_WRAP_SAVE_MARGIN_DEG && a <= 360.0f - AZ_WRAP_SAVE_MARGIN_DEG));
        int count = 0;
        int side = 0;
        decodeAzWrap(live, count, side);
        if (saved == AZ_WRAP_UNKNOWN || pastBoundary) {
            if (_preferences.putInt("az_wrap", live) == 0) {
                _azWrapSaveFailed = true;
                _azWrapSaveFailMs = nowMs;
                _logger.error("Cable wrap: saving count " + String(count) + ", side " + String(side ? "high" : "low") +
                              " failed - retrying in " + String(AZ_WRAP_SAVE_RETRY_MS / 1000) + " s");
            } else {
                _azWrapSaveFailed = false;
                _azWrapSaved = live;
                // Every save (count change, or side only: passed 0/360 or side taken from the first reading)
                _logger.info("Cable wrap: saved count " + String(count) + ", side " + String(side ? "high" : "low"));
                if (count != _azWrapSavedCount) {
                    _azWrapSavedCount = count;
                    countSaved = true;
                }
            }
        }
    }

    // Oscillation detection: on every saved count change
    if (countSaved) {
        // Start or continue oscillation detection
        if (!_oscillationTimerActive) {
            _oscillationTimerStart = millis();
            _oscillationTimerActive = true;
            _oscillationCount = 1;
            _logger.info("Oscillation detection timer started");
        } else {
            _oscillationCount++;
            _logger.info("Oscillation count: " + String(_oscillationCount));
            
            // Check for excessive oscillation
            if (_oscillationCount >= 10) {
                float currentAngle = getCorrectedAngleAz();
                float newSetpoint = (currentAngle <= 180.0) ? currentAngle - 1 : currentAngle + 1;
                
                _logger.warn("Excessive oscillation detected! Moving " + String((currentAngle <= 180.0) ? "-1°" : "+1°"));
                setSetPointAzInternal(newSetpoint);
                
                _oscillationTimerActive = false;
                _oscillationCount = 0;
            }
        }
    }

    // Reset timer after 60 seconds
    if (_oscillationTimerActive && (millis() - _oscillationTimerStart >= 60000)) {
        _logger.info("Oscillation detection timer expired, count was: " + String(_oscillationCount));
        _oscillationTimerActive = false;
        _oscillationCount = 0;
    }
}

void MotorSensorController::slowPrint(const String& message, int messageID) {
    static unsigned long lastPrintTimes[10] = {0};
    const unsigned long printDelay = 1000;
    
    unsigned long currentTime = millis();
    if (currentTime - lastPrintTimes[messageID] >= printDelay) {
        _logger.error(message);
        lastPrintTimes[messageID] = currentTime;
    }
}

void MotorSensorController::forceStopMs(unsigned long ms) {
    _forceStopUntil = millis() + ms;
    analogWrite(_pwm_pin_az, 255);
    analogWrite(_pwm_pin_el, 255);
}

// =============================================================================
// STOP / HARD STOP
// =============================================================================

void MotorSensorController::haltMotion(const char* source, bool az, bool el) {
    if (!az && !el) return;

    // Both motors off at once and for the next 100 ms (also for a single-axis stop)
    forceStopMs(100);
    cancelCalJog();

    // During a wind stow (outside calibration mode) or an over-power backoff the
    // setpoints belong to the stow/backoff, not to us: there a STOP is only the
    // momentary pause above, after which the stow/backoff carries on.
    const char* axes = (az && el) ? "" : (az ? " AZ" : " EL");
    if (_overPowerBackoff.load()) {
        _logger.info("STOP" + String(axes) + " (" + String(source) + ") - momentary pause only: over-power backoff in progress");
        return;
    }
    if (_windStowActive.load() && !calMode.load()) {
        _logger.info("STOP" + String(axes) + " (" + String(source) + ") - momentary pause only: wind stow in progress");
        return;
    }

    holdPresentPosition(az, el);
    // After the setpoints, so the control task resets against the new ones (the
    // force stop above keeps the motors off until it has)
    _haltRequest.fetch_or((az ? HALT_AZ : 0) | (el ? HALT_EL : 0));
    _logger.info("STOP" + String(axes) + " (" + String(source) + ")");
}

void MotorSensorController::setHardStop(bool on, const char* source) {
    if (on) {
        // Latch before the halt, so no control tick between the two can drive a motor
        bool wasOn = hardStop.exchange(true);
        haltMotion(source);
        if (!wasOn) {
            _logger.warn("HARD STOP engaged (" + String(source) + ") - all motion blocked until released");
        }
        return;
    }

    if (!hardStop.load()) return;

    // Outside a stow: hold the present position (and reset the tracking state),
    // so nothing lurches on release; the next command moves the dish. During a
    // stow the stow setpoints are left alone and the stow carries on (the stow
    // watchdog starts fresh progress windows, see serviceWindStowWatchdog()).
    // Setpoints and the reset request go in before the latch is dropped.
    if (!(_windStowActive.load() && !calMode.load())) {
        holdPresentPosition(true, true);
        _haltRequest.fetch_or(HALT_AZ | HALT_EL);
    }
    hardStop = false;
    _logger.info("HARD STOP released (" + String(source) + ")");
}

// Rate limit for a repeated "command refused" log line: true when this caller logs.
// lastMs is the time of the last logged line (0 = none yet, so the next one is logged
// at once). Any task: of two callers that pass the interval check at the same time,
// only the one whose compare_exchange succeeds logs.
bool MotorSensorController::shouldLogRefusal(std::atomic<unsigned long>& lastMs, unsigned long intervalMs) {
    unsigned long now = millis();
    unsigned long last = lastMs.load();
    if (last != 0 && now - last < intervalMs) return false;
    return lastMs.compare_exchange_strong(last, now == 0 ? 1 : now);
}

void MotorSensorController::noteHardStopRefusal(const char* what) {
    // Trackers send several commands per second: log at most once per interval
    if (!shouldLogRefusal(_hardStopRefuseLogMs, HARD_STOP_REFUSE_LOG_MS)) return;
    _logger.info("HARD STOP - " + String(what) + " refused (further refusals are logged at most every " +
                 String(HARD_STOP_REFUSE_LOG_MS / 1000) + " s)");
}

void MotorSensorController::holdPresentPosition(bool az, bool el) {
    setSetpointsToPresentPosition(az, el);

    // Same side effects as a manual setpoint command (setSetPointAz/El)
    _lastManualSetpointTime = millis();
    if (_windTrackingActive) {
        _logger.info("  Deactivating wind tracking due to manual command");
        setWindTrackingActive(false);
    }
    _autoHomeActive = false;
}

void MotorSensorController::setSetpointsToPresentPosition(bool az, bool el) {
    // Present position, normalised like any external setpoint. An axis whose
    // sensor has never been ready has no trustworthy angle: its setpoint is left
    // alone (it cannot move anyway). An axis in sensor hold is stopped, so its
    // last valid angle is used.
    if (az && azSensorReady.load()) {
        float a = getCorrectedAngleAz();
        if (isfinite(a)) {
            a = fmod(a, 360.0f);
            if (a < 0) a += 360.0f;
            setSetPointAzInternal(a);
        }
    }
    if (el && elSensorReady.load()) {
        float e = getCorrectedAngleEl();
        if (isfinite(e)) {
            if (e > 180.0f) e -= 360.0f;
            float minEl = isExtendedElEnabled() ? -90.0f : 0.0f;
            e = constrain(e, minEl, 90.0f);
            setSetPointElInternal(e);
        }
    }
}

// Control task only: forget the axis' motion history so it neither carries on
// (Kalman velocity) nor lurches (PID/ramp, direction lock) when it next moves.
void MotorSensorController::resetAxisMotionState(AxisState& axis, KalmanState& kf, float setpoint) {
    kf = KalmanState();   // re-seeded from the setpoint when smooth tracking next runs
    axis.errorIntegral = 0.0;
    axis.prevRawError = 0.0;
    axis.filteredDTerm = 0.0;
    axis.prevPidOutput = 0.0;
    axis.prevError = 0;
    axis.dirLockDirection = 0;
    axis.dirLockHasTracked = false;
    axis.dirLockChangeCount = 0;
    axis.dirLockPrevSetpoint = setpoint;
    axis.dirLockLastUpdate = millis();
}

void MotorSensorController::cancelCalJog() {
    // What handleCalibrationMode() does when a jog ends normally
    bool jogging = false;
    if (endCalJog(jogging)) {
        if (jogging) _logger.info("Calibration jog cancelled");
    } else {
        _logger.warn("STOP: calibration state busy - a running jog was not cancelled");
    }
}

bool MotorSensorController::setMaxSpeedPercent(bool dualMotor, bool azimuth, float percent) {
    if (!isfinite(percent) || percent < 0.0f || percent > 100.0f) return false;
    int speed = maxSpeedPercentToPwm(percent, maxSpeedCeiling(azimuth));
    maxSpeedLimit(dualMotor, azimuth) = speed;
    maxSpeedPercentRef(dualMotor, azimuth) = percent;
    _preferences.putInt(maxSpeedKey(dualMotor, azimuth), speed);
    _preferences.putFloat(maxSpeedPctKey(dualMotor, azimuth), percent);
    _logger.info(String(maxSpeedName(dualMotor, azimuth)) + " max speed set to " + String(percent, 1) +
                 "% (PWM " + String(speed) + ")");
    return true;
}

float MotorSensorController::getMaxSpeedPercent(bool dualMotor, bool azimuth) const {
    if (dualMotor) return azimuth ? _maxDualAzPct.load() : _maxDualElPct.load();
    return azimuth ? _maxSingleAzPct.load() : _maxSingleElPct.load();
}

// The MIN speed of the axis changed: both of its limits keep their percent and get
// the PWM for it; both keys are written, so the next boot finds them consistent
void MotorSensorController::reapplyMaxSpeedPercents(bool azimuth) {
    int ceiling = maxSpeedCeiling(azimuth);
    for (int i = 0; i < 2; i++) {
        bool dualMotor = (i == 0);
        float percent = maxSpeedPercentRef(dualMotor, azimuth).load();
        int speed = maxSpeedPercentToPwm(percent, ceiling);
        maxSpeedLimit(dualMotor, azimuth) = speed;
        _preferences.putInt(maxSpeedKey(dualMotor, azimuth), speed);
        _preferences.putFloat(maxSpeedPctKey(dualMotor, azimuth), percent);
    }
}

std::atomic<int>& MotorSensorController::maxSpeedLimit(bool dualMotor, bool azimuth) {
    if (dualMotor) return azimuth ? max_dual_motor_az_speed : max_dual_motor_el_speed;
    return azimuth ? max_single_motor_az_speed : max_single_motor_el_speed;
}

const char* MotorSensorController::maxSpeedKey(bool dualMotor, bool azimuth) {
    if (dualMotor) return azimuth ? "maxDMAzSpeed" : "maxDMElSpeed";
    return azimuth ? "maxSMAzSpeed" : "maxSMElSpeed";
}

std::atomic<float>& MotorSensorController::maxSpeedPercentRef(bool dualMotor, bool azimuth) {
    if (dualMotor) return azimuth ? _maxDualAzPct : _maxDualElPct;
    return azimuth ? _maxSingleAzPct : _maxSingleElPct;
}

const char* MotorSensorController::maxSpeedPctKey(bool dualMotor, bool azimuth) {
    if (dualMotor) return azimuth ? "maxDMAzPct" : "maxDMElPct";
    return azimuth ? "maxSMAzPct" : "maxSMElPct";
}

const char* MotorSensorController::maxSpeedName(bool dualMotor, bool azimuth) {
    if (dualMotor) return azimuth ? "Dual motor AZ" : "Dual motor EL";
    return azimuth ? "Single motor AZ" : "Single motor EL";
}

int MotorSensorController::maxSpeedCeiling(bool azimuth) const {
    int minSpeed = azimuth ? MIN_AZ_SPEED.load() : MIN_EL_SPEED.load();
    return constrain(minSpeed, 0, 255);
}

// PWM is inverted (0 = full speed), the ceiling (the axis' MIN speed) is the slowest:
// percent 100 -> PWM 0, percent 0 -> PWM ceiling. Rounded both ways, so a percent
// reads back as set wherever one PWM step covers it.
int MotorSensorController::maxSpeedPercentToPwm(float percent, int ceiling) {
    long pwm = lroundf((1.0f - percent / 100.0f) * (float)ceiling);
    return constrain((int)pwm, 0, ceiling);
}

float MotorSensorController::maxSpeedPwmToPercent(int pwm, int ceiling) {
    if (ceiling <= 0) return 100.0f;  // PWM 0 = full speed
    return (float)lroundf(100.0f * (1.0f - (float)pwm / (float)ceiling));
}

void MotorSensorController::playOdeToJoy() {
    // The tune drives the AZ motor: not while the hard stop is latched
    if (hardStop.load()) {
        noteHardStopRefusal("PLAY_ODE");
        return;
    }

    // Stop motors and enter calibration mode temporarily
    setPWM(_pwm_pin_az, 255);
    setPWM(_pwm_pin_el, 255);

    bool previousCalMode = calMode;
    activateCalMode(true);
    
    // Musical note frequencies
    const int NOTE_D3 = 147, NOTE_CS4 = 277, NOTE_D4 = 294, NOTE_E4 = 330;
    const int NOTE_FS4 = 370, NOTE_G4 = 392, NOTE_A4 = 440, NOTE_B4 = 494;
    
    // Ode to Joy melody
    const int melody[] = {
        NOTE_E4, NOTE_E4, NOTE_FS4, NOTE_G4, NOTE_G4, NOTE_FS4, NOTE_E4, NOTE_D4,
        NOTE_CS4, NOTE_CS4, NOTE_D4, NOTE_E4, NOTE_E4, NOTE_D4, NOTE_D4,
        NOTE_E4, NOTE_E4, NOTE_FS4, NOTE_G4, NOTE_G4, NOTE_FS4, NOTE_E4, NOTE_D4,
        NOTE_CS4, NOTE_CS4, NOTE_D4, NOTE_E4, NOTE_D4, NOTE_CS4, NOTE_CS4,
        NOTE_D4, NOTE_D4, NOTE_E4, NOTE_CS4, NOTE_D4, NOTE_E4, NOTE_FS4, NOTE_E4,
        NOTE_CS4, NOTE_D4, NOTE_E4, NOTE_FS4, NOTE_E4, NOTE_D4, NOTE_CS4, NOTE_D4, NOTE_D3
    };

    const int noteDurations[] = {
        250, 250, 250, 250, 250, 250, 250, 250, 250, 250, 250, 250, 375, 125, 500,
        250, 250, 250, 250, 250, 250, 250, 250, 250, 250, 250, 250, 375, 125, 500,
        250, 250, 250, 250, 250, 125, 125, 250, 250, 250, 125, 125, 250, 250, 250, 250, 250
    };
    
    int musicPin = _pwm_pin_az;
    const int soundPWM = 128;
    
    // Play melody
    digitalWrite(_ccw_pin_az, 1);
    Serial.println("Playing Ode to Joy on motors...");
    
    for (int noteIndex = 0; noteIndex < sizeof(melody)/sizeof(melody[0]); noteIndex++) {
        // Hard stop engaged from another task: end the tune
        if (hardStop.load()) {
            _logger.info("Ode to Joy stopped: HARD STOP engaged");
            break;
        }
        analogWriteFrequency(musicPin, melody[noteIndex]);
        analogWrite(musicPin, soundPWM);
        delay(noteDurations[noteIndex]);
        analogWrite(musicPin, 255);
        delay(30);
    }
    
    // Reset and restore state
    analogWriteFrequency(musicPin, FREQ);
    setPWM(musicPin, 255);
    activateCalMode(previousCalMode);
    
    _logger.info("Ode to Joy finished");
}

// =============================================================================
// SMOOTH TRACKING METHODS (Kalman filter)
// =============================================================================

void MotorSensorController::setSmoothTrackingEnabled(bool enabled) {
    bool wasEnabled = _smoothTrackingEnabled.load();
    _smoothTrackingEnabled = enabled;
    _preferences.putBool("smoothTrack", enabled);

    if (wasEnabled != enabled) {
        resetSmoothTracking();
        _az.errorIntegral = 0.0;
        _az.prevRawError = 0.0;
        _az.filteredDTerm = 0.0;
        _az.prevPidOutput = 0.0;
        _el.errorIntegral = 0.0;
        _el.prevRawError = 0.0;
        _el.filteredDTerm = 0.0;
        _el.prevPidOutput = 0.0;
        _isAzMotorLatched = false;
        _isElMotorLatched = false;
    }
    _logger.info("Smooth tracking " + String(enabled ? "enabled" : "disabled"));
}

void MotorSensorController::resetSmoothTracking() {
    _kalmanAz = KalmanState();
    _kalmanEl = KalmanState();
}

void MotorSensorController::kalmanPredict(KalmanState& kf, float dt, bool isAzimuth) {
    if (!kf.initialized) return;

    // Decay velocity if no measurement updates received recently
    // Prevents drift when target stops (setpoint unchanged = no updates)
    unsigned long now = millis();
    if (kf.lastUpdateMs > 0) {
        unsigned long elapsed = now - kf.lastUpdateMs;
        if (elapsed > KALMAN_VEL_DECAY_MS) {
            float decayAlpha = 1.0f - expf(-dt / KALMAN_VEL_DECAY_TAU);
            kf.vel *= (1.0 - decayAlpha);
        }
    }

    // State prediction: constant velocity model
    kf.pos += kf.vel * dt;

    kalmanClampBounds(kf, isAzimuth);

    // Covariance prediction: P = F*P*F' + Q
    // F = [[1, dt], [0, 1]], Q_discrete = q * [[dt³/3, dt²/2], [dt²/2, dt]]
    double q = _kalmanQ;
    double dt2 = dt * dt;
    double dt3 = dt2 * dt;
    double new_p00 = kf.p00 + dt * (kf.p10 + kf.p01 + dt * kf.p11) + q * dt3 / 3.0;
    double new_p01 = kf.p01 + dt * kf.p11 + q * dt2 / 2.0;
    double new_p10 = kf.p10 + dt * kf.p11 + q * dt2 / 2.0;
    double new_p11 = kf.p11 + q * dt;

    kf.p00 = new_p00;
    kf.p01 = new_p01;
    kf.p10 = new_p10;
    kf.p11 = new_p11;
}

void MotorSensorController::kalmanUpdate(KalmanState& kf, float measurement, bool isAzimuth, float rOverride) {
    if (!kf.initialized) {
        kf.pos = measurement;
        kf.vel = 0.0;
        kf.p00 = 1.0;
        kf.p01 = 0.0;
        kf.p10 = 0.0;
        kf.p11 = 1.0;
        kf.lastUpdateMs = millis();
        kf.initialized = true;
        return;
    }

    // Innovation with wraparound handling for azimuth
    double innovation = (double)measurement - kf.pos;
    if (isAzimuth) {
        while (innovation > 180.0) innovation -= 360.0;
        while (innovation < -180.0) innovation += 360.0;
    }

    // Large jump detection — reinitialize filter (new target selected)
    if (fabs(innovation) > KALMAN_JUMP_THRESHOLD) {
        kf.pos = measurement;
        kf.vel = 0.0;
        kf.p00 = 1.0;
        kf.p01 = 0.0;
        kf.p10 = 0.0;
        kf.p11 = 1.0;
        kf.lastUpdateMs = millis();
        return;
    }

    // Innovation covariance: S = H*P*H' + R = p00 + R
    double r = (rOverride > 0.0f) ? (double)rOverride : (double)_kalmanR;
    double s = kf.p00 + r;

    // Kalman gain: K = P*H'/S
    double k0 = kf.p00 / s;  // position gain
    double k1 = kf.p10 / s;  // velocity gain

    // State update
    kf.pos += k0 * innovation;
    kf.vel += k1 * innovation;

    kalmanClampBounds(kf, isAzimuth);

    // Covariance update: P = (I - K*H) * P
    double new_p00 = kf.p00 - k0 * kf.p00;
    double new_p01 = kf.p01 - k0 * kf.p01;
    double new_p10 = kf.p10 - k1 * kf.p00;
    double new_p11 = kf.p11 - k1 * kf.p01;

    kf.p00 = new_p00;
    kf.p01 = new_p01;
    kf.p10 = new_p10;
    kf.p11 = new_p11;

    // Only update timestamp for real measurements (not synthetic convergence)
    if (rOverride < 0.0f) {
        kf.lastUpdateMs = millis();
    }
}

void MotorSensorController::kalmanClampBounds(KalmanState& kf, bool isAzimuth) {
    if (isAzimuth) {
        // AZ: wrap to [0, 360), but clamp to [-360, 720] to respect needs_unwind range
        // The error calculation in angle_shortest_error_az handles the actual ±360 logic
        while (kf.pos >= 360.0) kf.pos -= 360.0;
        while (kf.pos < 0.0) kf.pos += 360.0;
    } else {
        // EL: hard clamp to valid elevation range, zero velocity at bounds
        float minEl = _extendedElEnabled.load() ? -90.0f : 0.0f;
        float maxEl = 90.0f;
        if (kf.pos > maxEl) {
            kf.pos = maxEl;
            if (kf.vel > 0.0) kf.vel = 0.0;
        } else if (kf.pos < minEl) {
            kf.pos = minEl;
            if (kf.vel < 0.0) kf.vel = 0.0;
        }
    }
}

// Smooth tracking parameter setters
void MotorSensorController::setKalmanQ(float v) {
    if (v >= 0.01f && v <= 100.0f) { _kalmanQ = v; _preferences.putFloat("smKalQ", v); _logger.info("Kalman Q set to: " + String(v)); }
}
void MotorSensorController::setKalmanR(float v) {
    if (v >= 0.01f && v <= 100.0f) { _kalmanR = v; _preferences.putFloat("smKalR", v); _logger.info("Kalman R set to: " + String(v)); }
}
void MotorSensorController::setMinSmoothAzSpeed(int v) {
    if (v >= 0 && v <= 255) { MIN_SMOOTH_AZ_SPEED = v; _preferences.putInt("smMinAzSpd", v); _logger.info("smMinAzSpd set to: " + String(v)); }
}
void MotorSensorController::setMinSmoothElSpeed(int v) {
    if (v >= 0 && v <= 255) { MIN_SMOOTH_EL_SPEED = v; _preferences.putInt("smMinElSpd", v); _logger.info("smMinElSpd set to: " + String(v)); }
}

