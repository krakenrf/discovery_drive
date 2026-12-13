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

#ifndef MOTOR_CONTROLLER_H
#define MOTOR_CONTROLLER_H

// System includes
#include <Arduino.h>
#include <atomic>
#include <Wire.h>
#include <Preferences.h>

// Custom includes
#include "INA219_manager.h"
#include "logger.h"

// Forward declaration to avoid circular dependency
class WeatherPoller;

struct WindStowState {
    bool active = false;
    char reason[64] = "None";
    float direction = 0.0f;
    bool directionValid = true;   // false: wind direction unknown, AZ holds the position it had at activation
};

class MotorSensorController {
public:
    // I2C bus configuration (single source of truth, also used by setup() and bus recovery)
    static constexpr int I2C_SDA_PIN = 7;
    static constexpr int I2C_SCL_PIN = 6;
    static constexpr uint32_t I2C_CLOCK_HZ = 100000;   // 100 kHz
    static constexpr uint16_t I2C_TIMEOUT_MS = 50;     // per-transaction timeout (Arduino-ESP32 default)

    // Constructor
    MotorSensorController(Preferences& prefs, INA219Manager& ina219Manager, Logger& logger);

    // Core control methods
    void begin();
    void runControlLoop();
    void runSafetyLoop();

    // Weather integration
    void setWeatherPoller(WeatherPoller* weatherPoller);

    // I2C bus mutex (shared with INA219Manager to prevent bus contention)
    void setI2CMutex(SemaphoreHandle_t mutex);

    // Setpoint and angle access methods
    float getSetPointAz();
    float getSetPointEl();
    // External setpoint commands: true when accepted, false when refused (see the .cpp)
    bool setSetPointAz(float setpoint_az);
    bool setSetPointEl(float setpoint_el);
    void setErrorAz(float value);
    void setErrorEl(float value);

    double getErrorAz();
    double getErrorEl();
    float getCorrectedAngleAz();
    float getCorrectedAngleEl();
    void setCorrectedAngleAz(float value);
    void setCorrectedAngleEl(float value);

    float getElStartAngle();
    void setElStartAngle(float value);
    int getMaxPowerFaultAz();
    void setMaxPowerFaultAz(int value);
    int getMaxPowerFaultEl();
    void setMaxPowerFaultEl(int value);
    int getMaxPowerFaultTotal();
    void setMaxPowerFaultTotal(int value);
    int getActivePowerThreshold();
    int getMinVoltageThreshold();
    void setMinVoltageThreshold(int value);

    // Angle offset methods (NEW)
    float getAzOffset();
    void setAzOffset(float offset);
    float getElOffset();
    void setElOffset(float offset);

    // Motor speed percentage getters (0% = stopped, 100% = max speed)
    int getMotorSpeedPctAz() const;
    int getMotorSpeedPctEl() const;

    // Configuration parameter getters
    int getPEl() const { return P_el; }
    int getPAz() const { return P_az; }
    float getIEl() const { return I_el; }
    float getIAz() const { return I_az; }
    float getDEl() const { return D_el; }
    float getDAz() const { return D_az; }
    int getMinElSpeed() const { return MIN_EL_SPEED; }
    int getMinAzSpeed() const { return MIN_AZ_SPEED; }
    float getMinAzTolerance() const { return _MIN_AZ_TOLERANCE; }
    float getMinElTolerance() const { return _MIN_EL_TOLERANCE; }

    // Configuration parameter setters
    void setPEl(int value);
    void setPAz(int value);
    void setIEl(float value);
    void setIAz(float value);
    void setDEl(float value);
    void setDAz(float value);
    void setMinElSpeed(int value);
    void setMinAzSpeed(int value);
    void setMinAzTolerance(float value);
    void setMinElTolerance(float value);

    // Direction lock methods
    bool isDirectionLockEnabled() const { return _directionLockEnabled.load(); }
    void setDirectionLockEnabled(bool enabled);

    // Calibration and special functions
    void activateCalMode(bool on);
    // calMoveMotor() outcome: reason == nullptr -> jog accepted. Otherwise reason
    // is a static text and status the HTTP status for the web reply: 400 bad
    // value, 409 refused (hard stop, hold, busy), 200 cal mode off (as before).
    struct CalJogResult {
        int status;
        const char* reason;
    };
    CalJogResult calMoveMotor(const char* runTimeStr, const char* axis);
    bool isCalJogActive() const { return _calJogAxis.load() != CAL_JOG_NONE; }
    bool calibrate_elevation();  // false if not in cal mode or the EL sensor is in hold
    void playOdeToJoy();

    // Wind safety methods
    WindStowState getWindStowState();
    bool isWindStowActive();
    bool isOverPowerBackoffActive() const { return _overPowerBackoff.load(); }
    void performWindStow();
    // "" when no stow, else "BLOCKED BY HARD STOP" (takes precedence), "MOVING",
    // "STOWED", "FAILED AZ", "FAILED EL", "FAILED AZ+EL" or "BLOCKED BY FAULT"
    const char* getWindStowStatus() const;
    // Latched faults that make the rotator unsafe to move at all (everything that
    // sets global_fault except the power faults overPowerFault/lowVoltageFault)
    bool hasHardFault() const;
    // global_fault stops the motors, except during a wind stow (not in cal mode)
    // when only power faults are latched: the stow may still move
    bool isFaultBlockingMotion() const;
    bool isMovementBlocked();

    // Wind tracking methods
    bool isWindTrackingActive();

    // Motor stop
    void forceStopMs(unsigned long ms);
    // STOP (any task, never refused): stops both motors at once, sets the setpoints
    // of the selected axes to their present position (with the side effects of a
    // manual command) and has the control task drop their smooth-tracking
    // velocity, PID/ramp state and direction lock. Cancels a calibration jog.
    // During a wind stow or an over-power backoff it is only a momentary pause.
    // Does not latch: the next command moves the dish again.
    void haltMotion(const char* source, bool az = true, bool el = true);

    // HARD STOP: latched block of all motor motion - trackers, manual moves,
    // park/home, auto-home, wind tracking, wind stow, cal jogs, PLAY_ODE.
    // External position commands are refused while it is on. Not persisted.
    std::atomic<bool> hardStop{false};
    bool isHardStop() const { return hardStop.load(); }
    void setHardStop(bool on, const char* source);
    // Log a command refused by the hard stop (at most once per HARD_STOP_REFUSE_LOG_MS)
    void noteHardStopRefusal(const char* what);

    // Utility methods
    void handleCalibrationMode();
    void handleOscillationDetection();

    // Motor control state
    std::atomic<bool> setPointState_az = false;
    std::atomic<bool> setPointState_el = false;
    std::atomic<bool> _isAzMotorLatched = false;
    std::atomic<bool> _isElMotorLatched = false;

    // Operating modes
    std::atomic<bool> calMode = false;
    std::atomic<bool> singleMotorMode = false;
    std::atomic<int> needs_unwind = 0;

    // Cable wrap: the count (needs_unwind) and the side of 180° the dish is on
    // (0 = low, corrected AZ <= 180; 1 = high), packed into one int. Saved
    // together under "az_wrap"; see calcIfNeedsUnwind() and handleOscillationDetection().
    static constexpr int AZ_WRAP_UNKNOWN = -1;              // side not known yet
    static constexpr int AZ_WRAP_COUNT_LIMIT = 16;          // encodable count range (+/-); over-spin faults at |count| > 1
    static constexpr float AZ_WRAP_SAVE_MARGIN_DEG = 3.0f;  // saved only this far past a boundary
    static constexpr unsigned long AZ_WRAP_SAVE_RETRY_MS = 10000;  // after a failed save
    static int encodeAzWrap(int count, int side) {
        if (count < -AZ_WRAP_COUNT_LIMIT) count = -AZ_WRAP_COUNT_LIMIT;
        if (count > AZ_WRAP_COUNT_LIMIT) count = AZ_WRAP_COUNT_LIMIT;
        return ((count + AZ_WRAP_COUNT_LIMIT) << 1) | (side ? 1 : 0);
    }
    // False (count/side untouched) for anything that is not a valid packed value
    static bool decodeAzWrap(int packed, int& count, int& side) {
        if (packed < 0 || packed > (((2 * AZ_WRAP_COUNT_LIMIT) << 1) | 1)) return false;
        count = (packed >> 1) - AZ_WRAP_COUNT_LIMIT;
        side = packed & 1;
        return true;
    }
    // Live packed value (any task; AZ_WRAP_UNKNOWN while the side is not known)
    int getAzWrapPacked() const { return _azWrapLive.load(); }
    // Packed value last saved under "az_wrap" (any task; AZ_WRAP_UNKNOWN while nothing is saved)
    int getAzWrapSavedPacked() const { return _azWrapSaved.load(); }
    // Display text for a packed value ("1 high", "0 low"), shared by the status
    // JSON and serial STATUS: "not saved" for an unknown/invalid value
    static String azWrapText(int packed) {
        int count = 0;
        int side = 0;
        if (!decodeAzWrap(packed, count, side)) return String("not saved");
        return String(count) + (side ? " high" : " low");
    }

    // Safe mode — blocks external sources (rotctl, serial, stellarium) but not web UI
    std::atomic<bool> safeMode{false};
    bool isSafeMode() const { return safeMode.load(); }
    void setSafeMode(bool enabled);

    // Wind stow state
    std::atomic<bool> _windStowActive = false;

    // Wind tracking state
    std::atomic<bool> _windTrackingActive = false;

    // Direction lock state
    std::atomic<bool> _directionLockEnabled = true;

    // Extended elevation state
    std::atomic<bool> _extendedElEnabled = false;
    bool isExtendedElEnabled() const { return _extendedElEnabled.load(); }
    // Returns "" when applied, otherwise the reason it was refused (turning off only)
    String setExtendedElEnabled(bool enabled);
    // Turning it off is refused while the dish is more than this below 0. A dish
    // resting at 0 can read slightly negative; the EL bounds fault only trips below -10°.
    static constexpr float EXTENDED_EL_OFF_MARGIN_DEG = 2.0f;

    // Flip mode: re-expresses the extended-elevation [-90, +90] range as user-facing
    // [0, 180] where 0=zenith (internal +90), 90=horizon (internal 0), 180=flipped over
    // (internal -90). Lets a satellite pass over zenith be tracked without an AZ flip
    // by sweeping the elevation axis through 180° instead. Requires extended elevation.
    std::atomic<bool> _flipModeEnabled = false;
    bool isFlipModeEnabled() const { return _flipModeEnabled.load(); }
    void setFlipModeEnabled(bool enabled);
    static float flipToInternal(float flipDeg) { return 90.0f - flipDeg; }
    static float internalToFlip(float internalDeg) { return 90.0f - internalDeg; }
    // Rest/home elevation in internal coords. Flip mode mounts the antenna boom such
    // that the user-facing 0° (forward horizon) lives at internal +90°, so home/park
    // /auto-home/wind-tracking all need to track the mode rather than hardcoding 0.
    float getHomeElInternal() const { return _flipModeEnabled.load() ? 90.0f : 0.0f; }

    // Auto-home state
    std::atomic<bool> _autoHomeEnabled{false};
    bool isAutoHomeEnabled() const { return _autoHomeEnabled.load(); }
    void setAutoHomeEnabled(bool enabled);
    void setAutoHomeTimeout(int minutes);
    int getAutoHomeTimeout() const;

    // Smooth tracking
    bool isSmoothTrackingEnabled() const { return _smoothTrackingEnabled.load(); }
    void setSmoothTrackingEnabled(bool enabled);
    float getKalmanQ() const { return _kalmanQ; }
    float getKalmanR() const { return _kalmanR; }
    float getKalmanAzPos() const { return _kalmanAz.initialized ? (float)_kalmanAz.pos : -1.0f; }
    float getKalmanElPos() const { return _kalmanEl.initialized ? (float)_kalmanEl.pos : -1.0f; }
    float getKalmanAzVel() const { return _kalmanAz.initialized ? (float)_kalmanAz.vel : 0.0f; }
    float getKalmanElVel() const { return _kalmanEl.initialized ? (float)_kalmanEl.vel : 0.0f; }
    int getMinSmoothAzSpeed() const { return MIN_SMOOTH_AZ_SPEED.load(); }
    int getMinSmoothElSpeed() const { return MIN_SMOOTH_EL_SPEED.load(); }
    void setKalmanQ(float v);
    void setKalmanR(float v);
    void setMinSmoothAzSpeed(int v);
    void setMinSmoothElSpeed(int v);

    // Fault and error flags
    std::atomic<bool> global_fault = false;
    std::atomic<bool> outOfBoundsFault = false;
    std::atomic<bool> overSpinFault = false;
    std::atomic<bool> magnetFault = false;
    std::atomic<bool> badAngleFlag = false;
    std::atomic<bool> overPowerFault = false;
    std::atomic<bool> lowVoltageFault = false;
    // Live (non-latching) "sensor hold" state per axis: true while the angle sensor
    // cannot be read reliably over I2C. The axis motor is stopped while held and
    // resumes automatically once SENSOR_RECOVERY_READS consecutive good reads arrive.
    std::atomic<bool> i2cErrorFlag_az = false;
    std::atomic<bool> i2cErrorFlag_el = false;
    // Live (non-latching) low-voltage hold: true while the supply is below the
    // MIN_VOLTAGE limit. Both motors are stopped while held and resume
    // automatically once the voltage has recovered (see LOW_VOLTAGE_* constants).
    // Repeated holds escalate to the latched lowVoltageFault.
    std::atomic<bool> lowVoltageHold{false};
    std::atomic<uint32_t> lowVoltageHoldCount{0};  // hold entries since boot
    // Diagnostics: total failed/rejected angle reads per axis (incl. in-window outliers
    // discarded by the median-of-3) and I2C bus recoveries since boot
    std::atomic<uint32_t> i2cErrorCount_az{0};
    std::atomic<uint32_t> i2cErrorCount_el{0};
    std::atomic<uint32_t> i2cBusRecoveries{0};
    std::atomic<uint32_t> azAddressRepairs{0};   // AS5600L found at a strayed address and restored to 0x40
    uint32_t getIna219ErrorCount() const { return ina219Manager.getReadErrorCount(); }
    bool isIna219Available() const { return ina219Manager.isSensorAvailable(); }
    // Per-axis "sensor ready": STATUS register read successfully (magnet checked) and
    // no sensor hold. Until ready, the axis is stopped and its placeholder angle is
    // not used for unwind tracking, EL bounds checks or EL tare. Set last, after the
    // axis' start-up (incl. a deferred EL start angle) is complete.
    std::atomic<bool> azSensorReady{false};
    std::atomic<bool> elSensorReady{false};


    // Motor speed configuration
    std::atomic<int> MIN_EL_SPEED = 50;
    std::atomic<int> MIN_AZ_SPEED = 100;
    std::atomic<int> max_dual_motor_az_speed = MAX_AZ_SPEED;
    std::atomic<int> max_dual_motor_el_speed = MAX_EL_SPEED;
    std::atomic<int> max_single_motor_az_speed = 0;
    std::atomic<int> max_single_motor_el_speed = 0;
    // Max speed limits are PWM values within [0, the axis' MIN speed] (0 = full
    // speed). Set in percent (0..100) through here only: false, and nothing
    // changed, for a value that is not finite or out of range. Saves the PWM value
    // and the percent to NVS.
    bool setMaxSpeedPercent(bool dualMotor, bool azimuth, float percent);
    // The percent a limit was set to (0..100). With the axis' MIN speed at 0 its PWM
    // is 0 (full speed) whatever the percent.
    float getMaxSpeedPercent(bool dualMotor, bool azimuth) const;

private:
    // Dependencies
    Preferences& _preferences;
    INA219Manager& ina219Manager;
    Logger& _logger;
    WeatherPoller* _weatherPoller = nullptr;

    // Hardware configuration constants
    static constexpr int _el_hall_i2c_addr = 0x36;  // AS5600
    static constexpr int _az_hall_i2c_addr = 0x40;  // AS5600L

    static constexpr int _pwm_pin_az = 35;          // PWM speed control (BLUE)
    static constexpr int _ccw_pin_az = 36;          // Direction control (WHITE)
    static constexpr int _pwm_pin_el = 40;
    static constexpr int _ccw_pin_el = 41;

    static constexpr int FREQ = 20000;              // 20 kHz PWM frequency
    static constexpr int MAX_AZ_SPEED = 0;
    static constexpr int MAX_EL_SPEED = 0;

    static constexpr int _numAvg = 10;              // Sensor averaging samples

    // Sensor hold / I2C recovery constants
    static constexpr unsigned long SENSOR_STALE_HOLD_MS = 60;            // no valid read for this long -> hold axis
    static constexpr uint8_t SENSOR_RECOVERY_READS = 10;                 // consecutive good reads to leave hold
    static constexpr unsigned long SENSOR_HOLD_LOG_INTERVAL_MS = 5000;   // repeat warning while held
    static constexpr unsigned long I2C_BUS_RECOVERY_FIRST_MS = 2000;     // hold duration before first bus recovery
    static constexpr unsigned long I2C_BUS_RECOVERY_INTERVAL_MS = 10000; // min time between bus recoveries
    static constexpr unsigned long SENSOR_HOLD_PROBE_MS = 200;           // read interval while held and failing

    // Strayed AS5600L (AZ) address scan / repair
    static constexpr uint8_t AS5600L_REG_I2CADDR = 0x20;     // I2CADDR, 7-bit address in bits 7:1
    static constexpr uint8_t AS5600L_REG_I2CUPDT = 0x21;     // I2CUPDT, I2CSTRB in bits 7:1
    static constexpr uint8_t AZ_SCAN_HOME_PROBES = 3;
    static constexpr uint8_t AZ_SCAN_PROBES_PER_TICK = 4;
    static constexpr unsigned long AZ_SCAN_TICK_BUDGET_US = 1500;  // stop a chunk once this is used
    static constexpr uint16_t AZ_SCAN_XFER_TIMEOUT_MS = 3;         // Wire timeout during scan chunks
    static constexpr uint32_t AZ_SCAN_MUTEX_WAIT_MS = 2;           // skip the chunk if the bus is busy
    static constexpr unsigned long AZ_SCAN_LOG_INTERVAL_MS = 60000;
    static constexpr uint8_t AZ_SCAN_MAX_RESPONDERS = 8;
    static constexpr uint8_t AZ_SCAN_CONTROL_PROBES = 3;     // EL sensor positive-control probes
    // Extra identification of a responder at 0x00 (read-only AS5600 registers)
    static constexpr uint8_t AS5600_REG_STATUS = 0x0B;
    static constexpr uint8_t AS5600_REG_RAW_ANGLE = 0x0C;    // 0x0C/0x0D, 12-bit
    static constexpr uint8_t AS5600_REG_AGC = 0x1A;
    enum AzZeroItem : uint8_t { AZZ_ADDR, AZZ_STATUS, AZZ_RAW, AZZ_AGC, AZZ_ITEMS };

    // Deferred sensor start-up constants
    static constexpr int MAGNET_CHECK_BOOT_ATTEMPTS = 10;              // 3 confirming reads + retries
    static constexpr uint8_t STATUS_CONFIRM_READS = 3;                 // identical STATUS reads required
    static constexpr uint32_t MAGNET_CHECK_BOOT_MUTEX_MS = 1000;
    static constexpr uint32_t MAGNET_CHECK_RUNTIME_MUTEX_MS = 50;      // control task: don't block long
    static constexpr unsigned long SENSOR_STATUS_RETRY_MS = 100;       // per-axis deferred STATUS read rate
    static constexpr unsigned long SENSOR_NOT_READY_LOG_INTERVAL_MS = 5000;


    // Wind tracking constants
    static constexpr unsigned long MANUAL_SETPOINT_TIMEOUT = 60000;      // 1 minute timeout for manual commands
    static constexpr unsigned long WIND_TRACKING_UPDATE_INTERVAL = 10000; // 10 seconds between wind tracking updates

    // Emergency stow motor control constants
    static constexpr int EMERGENCY_STOW_P_AZ = 500;    // High P gain for max torque
    static constexpr int EMERGENCY_STOW_P_EL = 1000;   // High P gain for max torque

    // PID control constants
    static constexpr float PID_DT_DEFAULT = 0.010f;      // Expected 10ms control loop period
    static constexpr float PID_DT_MAX = 0.1f;            // Clamp dt to 100ms max (safety)
    static constexpr float PID_INTEGRAL_LIMIT = 1000.0f;  // Anti-windup clamp
    static constexpr float PID_D_FILTER_ALPHA = 0.05f;   // EMA smoothing for D term (0-1, lower = more smoothing)

    // PID output ramp — exponential acceleration limit to protect gears/motors
    static constexpr float PID_RAMP_TAU = 0.1f;           // Time constant (seconds) — 63% in 100ms
    static constexpr float PID_RAMP_TAU_STOW = 0.04f;     // Faster ramp during emergency stow

    // Kalman filter constants
    static constexpr float KALMAN_JUMP_THRESHOLD = 5.0f;       // ° — large innovation resets filter
    static constexpr unsigned long KALMAN_VEL_DECAY_MS = 2000;  // ms — decay velocity if no updates
    static constexpr float KALMAN_VEL_DECAY_TAU = 0.5f;        // seconds — velocity decay time constant
    static constexpr float KALMAN_SYNTHETIC_R_MULT = 50.0f;    // synthetic measurement R = R * this

    // EMA angle filter constants
    static constexpr float ANGLE_EMA_ALPHA = 0.3f;            // EMA weight for new sample
    static constexpr float ANGLE_JUMP_THRESHOLD = 5.0f;       // degrees — reject readings beyond this
    static constexpr float ANGLE_OUTLIER_DEG = 1.0f;          // newest vs median-of-3 beyond this counts as an outlier (diagnostic)
    static constexpr float ANGLE_SEED_AGREE_DEG = 1.0f;       // 3 readings must agree within this to seed the filter

    // Direction lock constants
    static constexpr float DIR_LOCK_JUMP_THRESHOLD = 10.0f;   // deg — clear direction on jumps
    static constexpr unsigned long DIR_LOCK_STALE_MS = 5000;   // clear after 5s no updates
    static constexpr float DIR_LOCK_MIN_DELTA = 0.001f;        // min delta to register direction
    static constexpr int DIR_LOCK_CHANGE_CONFIRMS = 3;        // consecutive opposing updates to flip direction
    static constexpr float DIR_LOCK_CONFIDENT_DELTA = 0.5f;   // deg — immediate direction flip threshold

    // Wind stow constants
    static constexpr unsigned long WIND_STOW_UPDATE_INTERVAL = 5000; // 5 seconds

    // =========================================================================
    // Per-axis structs
    // =========================================================================

    // Immutable hardware + tuning references for one axis
    struct AxisConfig {
        int pwmPin;
        int dirPin;
        int hallI2cAddr;
        int* P;                      // &P_az or &P_el
        float* I;                    // &I_az or &I_el
        float* D;                    // &D_az or &D_el
        std::atomic<int>* minSpeed;  // &MIN_AZ_SPEED or &MIN_EL_SPEED
        float* tolerance;            // &_MIN_AZ_TOLERANCE or &_MIN_EL_TOLERANCE
        int emergencyP;
        bool isAzimuth;              // controls wraparound + acceleration prediction
        bool invertDir;              // true = reverse motor direction (for reversed gearboxes)
    };

    // All mutable per-axis state
    struct AxisState {
        // Motor output
        int currentSpeed = 0;
        double prevError = 0;
        int maxAdjustedSpeed = 0;

        // PID state
        double errorIntegral = 0.0;
        double prevRawError = 0.0;
        double filteredDTerm = 0.0;
        double prevPidOutput = 0.0;

        // Shared with other tasks (pointers to existing class-level atomics)
        std::atomic<bool>* setPointState = nullptr;
        std::atomic<bool>* isMotorLatched = nullptr;
        std::atomic<bool>* i2cErrorFlag = nullptr;      // sensor hold active
        std::atomic<uint32_t>* i2cErrorCount = nullptr; // total failed/rejected reads
        std::atomic<bool>* sensorReady = nullptr;       // azSensorReady / elSensorReady
        std::atomic<int8_t>* driveDir = nullptr;        // _driveDirAz / _driveDirEl
        volatile float* setpoint = nullptr;
        volatile double* error = nullptr;
        volatile float* correctedAngle = nullptr;

        // Drive direction resolveDirection() chose this tick (control task only);
        // published to *driveDir by applyMotorOutput() if the motor is driven
        int8_t pendingDriveDir = 0;

        // Direction lock
        int dirLockDirection = 0;
        bool dirLockHasTracked = false;
        float dirLockPrevSetpoint = 0.0f;
        unsigned long dirLockLastUpdate = 0;
        int dirLockChangeCount = 0;

        // Sensor health / hold (mutated only under _getAngleMutex in readFilteredAngle)
        unsigned long lastGoodReadMs = 0;
        uint8_t goodStreak = 0;          // consecutive good reads while held (saturating)
        unsigned long holdStartMs = 0;
        uint32_t holdFailedReads = 0;
        unsigned long lastHoldLogMs = 0;
        unsigned long lastAttemptMs = 0;     // last bus read attempt (hold probe throttle)
        bool lastAttemptOk = true;           // last attempt was a successful read (good or seeding)

        // Last 3 raw readings that passed I2C + top-nibble (+ jump window once the
        // filter is initialized). Ring buffer; mutated only under _getAngleMutex.
        float rawHist[3] = {0.0f, 0.0f, 0.0f};
        uint8_t rawHistCount = 0;
        uint8_t rawHistNext = 0;             // index of the slot the next reading goes to

        // Deferred sensor start-up (begin() / control task only)
        bool magnetChecked = false;          // STATUS register read successfully (confirmed)
        unsigned long lastStatusTryMs = 0;   // last deferred STATUS read attempt
        unsigned long lastNotReadyWarnMs = 0;
        int statusLast = -999;               // last STATUS byte read (deferred confirmation)
        uint8_t statusStreak = 0;            // consecutive identical successful STATUS reads

        // EMA angle filter state
        float filteredAngleX = 0.0f;  // cos component of EMA
        float filteredAngleY = 0.0f;  // sin component of EMA
        bool angleFilterInitialized = false;

    };

    // Kalman filter state for smooth tracking (constant-velocity model)
    struct KalmanState {
        double pos = 0.0;           // Estimated position (degrees)
        double vel = 0.0;           // Estimated velocity (degrees/sec)
        double p00 = 1.0;           // Covariance: position variance
        double p01 = 0.0;           // Covariance: position-velocity
        double p10 = 0.0;           // Covariance: velocity-position
        double p11 = 1.0;           // Covariance: velocity variance
        unsigned long lastUpdateMs = 0;
        bool initialized = false;
    };

    // Pipeline stage results
    struct DirectionResult { bool shouldStop; };
    struct SpeedResult { int targetSpeed; bool earlyReturn; };

    // Per-axis config and state
    AxisConfig _azCfg, _elCfg;
    AxisState  _az, _el;
    bool _dirLock_initialized = false;           // shared (first-call flag)

    // Smooth tracking state
    std::atomic<bool> _smoothTrackingEnabled{false};
    KalmanState _kalmanAz, _kalmanEl;
    float _kalmanQ = 1.0f;          // Process noise (higher = tracks faster changes)
    float _kalmanR = 1.0f;          // Measurement noise (higher = smoother but more lag)
    std::atomic<int> MIN_SMOOTH_AZ_SPEED{220};
    std::atomic<int> MIN_SMOOTH_EL_SPEED{220};

    // Control parameters (configurable)
    int P_el = 100;
    int P_az = 10;
    float I_el = 0.0f;
    float I_az = 0.0f;
    float D_el = 0.0f;
    float D_az = 25.0f;
    float _MIN_AZ_TOLERANCE = 0.1;
    float _MIN_EL_TOLERANCE = 0.1;
    std::atomic<int> _maxPowerFaultAz = 8;
    std::atomic<int> _maxPowerFaultEl = 7;
    std::atomic<int> _maxPowerFaultTotal = 10;
    std::atomic<int> _minVoltageThreshold = 6;

    // Angle offset parameters
    float _az_offset = 0.0;
    float _el_offset = 0.0;

    // Setpoints and errors (thread-safe)
    volatile float _setpoint_az = 0;
    volatile float _setpoint_el = 0;
    volatile double _error_az = 0;
    volatile double _error_el = 0;
    volatile float _correctedAngle_az = 0;
    volatile float _correctedAngle_el = 0;

    // Update flags
    std::atomic<bool> _setPointAzUpdated = false;
    std::atomic<bool> _setPointElUpdated = false;
    std::atomic<bool> _az_priority = true;

    // Angle and positioning state
    float _az_startAngle = 0;
    float _el_startAngle = 0;

    // Cable-wrap tracking and saving: control task only (begin() before the tasks start),
    // except _azWrapLive and _azWrapSaved, which other tasks read through
    // getAzWrapPacked() / getAzWrapSavedPacked()
    std::atomic<int> _azWrapLive{AZ_WRAP_UNKNOWN};  // packed count + side, updated with needs_unwind
    int8_t _azSide = -1;                  // 0 = low, 1 = high, -1 = not known yet
    bool _azWrapFirstTrack = true;        // the next calcIfNeedsUnwind() call is the first after boot
    std::atomic<int> _azWrapSaved{AZ_WRAP_UNKNOWN};  // packed value last saved under "az_wrap" (none yet: AZ_WRAP_UNKNOWN)
    int _azWrapSavedCount = 0;            // its count (at boot: the restored count)
    bool _azWrapSaveFailed = false;
    unsigned long _azWrapSaveFailMs = 0;

    // Wind stow state
    char _windStowReason[64] = "";
    float _windStowDirection = 0.0;
    bool _windStowDirectionValid = true;   // under _windStowMutex
    unsigned long _lastWindStowUpdate = 0;

    // Wind stow limits: one bounded attempt per stow activation. A stow runs at
    // emergency gains with the normal power limits replaced by a ceiling of
    // STOW_POWER_LIMIT_FACTOR x the normal threshold, and an axis that does not
    // make progress is stopped for the rest of the stow.
    static constexpr float STOW_PROGRESS_MIN_DEG = 2.0f;               // must move this far ...
    static constexpr unsigned long STOW_PROGRESS_TIMEOUT_MS = 5000;    // ... within this long while driven
    static constexpr float STOW_PROGRESS_MIN_ERROR_DEG = 3.0f;         // watchdog off on the final approach
    static constexpr float STOW_POWER_LIMIT_FACTOR = 2.0f;
    // "EMERGENCY STOW (status) - Power ..." line: interval while a motor is driven,
    // and otherwise (also at once on a new stow or a status change)
    static constexpr unsigned long STOW_POWER_LOG_DRIVEN_MS = 2000;
    static constexpr unsigned long STOW_POWER_LOG_IDLE_MS = 60000;
    unsigned long _stowPowerLogMs = 0;               // safety task only
    uint32_t _stowPowerLogGeneration = 0;            // safety task only: stow of the last line
    char _stowPowerLogStatus[24] = "";               // safety task only: status in the last line
    std::atomic<bool> _windStowFailedAz{false};      // set by safety task, cleared by control task on stow (de)activation
    std::atomic<bool> _windStowFailedEl{false};
    std::atomic<uint32_t> _windStowGeneration{0};    // bumped by control task on each stow activation
    uint32_t _stowSeenGeneration = 0;                // safety task only
    // Progress reference for one axis (safety task only): the axis must move
    // STOW_PROGRESS_MIN_DEG within STOW_PROGRESS_TIMEOUT_MS from it while driven
    // with >= STOW_PROGRESS_MIN_ERROR_DEG left. Used by the stow and the over-power backoff.
    struct ProgressRef {
        bool valid = false;
        float angle = 0.0f;
        unsigned long ms = 0;
    };
    ProgressRef _stowProgress[2];                    // safety task only: [0] = AZ, [1] = EL
    unsigned long _stowOverPowerStart = 0;           // safety task only (0 = not above the ceiling)
    bool _stowBlockedLogged = false;                 // safety task only
    void serviceWindStowWatchdog();                  // safety task only
    void checkStowAxisProgress(int idx, bool driven, float angle, double error, const char* name,
                               std::atomic<bool>& failed);
    bool axisProgressStalled(ProgressRef& ref, bool driven, float angle, double error);  // safety task only

    // Auto-home state
    std::atomic<unsigned long> _autoHomeTimeoutMs{180000};  // 3 minutes default
    std::atomic<bool> _autoHomeActive{false};

    // Wind tracking state
    std::atomic<unsigned long> _lastManualSetpointTime{0};
    std::atomic<unsigned long> _lastWindTrackingUpdate{0};
    std::atomic<float> _lastWindTrackingDirection{0.0f};

    // PID loop timing
    unsigned long _lastControlLoopTime = 0;

    // Over-power fault timing
    static constexpr unsigned long OVER_POWER_FAULT_MS = 1000;  // must exceed threshold for 1s
    unsigned long _overPowerStartTime = 0;
    bool isAxisDriven(bool azimuth, bool ignoreLowVoltageHold = false);  // motor commanded to run (not latched/faulted/held)
    int powerThresholdFor(bool azActive, bool elActive);
    bool arePowerChecksSuspended(bool& dataStale, bool calJogDriven = false);   // INA219 data untrusted (safety task)

    // Power/voltage check gating: skip new power/voltage fault detection while the
    // I2C bus is suspect (recent sensor hold) or the INA219 data is stale
    static constexpr unsigned long POWER_CHECK_SETTLE_MS = 2000;        // after last sensor hold
    static constexpr unsigned long POWER_DATA_MAX_AGE_MS = 1000;        // max age of last valid INA219 sample
    static constexpr unsigned long POWER_STALE_LOG_INTERVAL_MS = 10000;

    // Low-voltage motor hold (non-latching; escalates to lowVoltageFault)
    static constexpr unsigned long LOW_VOLTAGE_ENTRY_MS = 500;          // continuously below the limit before holding (ignores motor start-up dips)
    static constexpr float LOW_VOLTAGE_RECOVER_MARGIN_V = 1.0f;         // hysteresis: must reach limit + this to recover
    static constexpr unsigned long LOW_VOLTAGE_RECOVER_MS = 3000;       // continuously at/above limit + margin before resuming
    static constexpr unsigned long LOW_VOLTAGE_TRIP_WINDOW_MS = 60000;
    static constexpr int LOW_VOLTAGE_MAX_TRIPS = 3;                     // this many holds within the window = supply cannot carry the motors -> latch the fault
    static constexpr unsigned long LOW_VOLTAGE_LOG_INTERVAL_MS = 30000; // reminder while held
    unsigned long _lowVoltageBelowSince = 0;          // safety task only (0 = not below)
    unsigned long _lowVoltageOkSince = 0;             // safety task only (0 = not recovered)
    unsigned long _lowVoltageHoldStartMs = 0;         // safety task only
    unsigned long _lowVoltageLastLogMs = 0;           // safety task only
    unsigned long _lowVoltageWindowStartMs = 0;       // safety task only
    int _lowVoltageTrips = 0;                         // safety task only: holds in the current window (0 = no window)
    std::atomic<unsigned long> _lastSensorHoldMs{0};  // set by control task while any axis is held
    std::atomic<bool> _sensorHoldSeen{false};
    unsigned long _lastPowerStaleLogMs = 0;           // safety task only
    bool _powerStaleLogged = false;                   // safety task only
    bool _ina219MotionBlockLogged = false;            // safety task only

    // EL start angle deferred until the EL sensor answers (no stored el_cal at boot)
    bool _elStartAnglePending = false;                // begin() / control task only
    int _overPowerFaultValue = 0;            // threshold value at time of detection
    const char* _overPowerFaultLabel = "";    // "AZ"/"EL"/"TOTAL" at time of detection
    float _overPowerPeakW = 0.0f;            // safety task only: highest power in the current over-limit window
    float _overPowerTripPowerW = 0.0f;       // safety task only: power that tripped the fault (peak at detection, raised by a backoff power abort)

    // Over-power backoff: before the fault latches, each axis that was driven
    // backs off OVER_POWER_BACKOFF_DEG against the direction it was driving
    // (_driveDirAz/El), if the controller would take the short way there. The
    // move is supervised every safety pass (power, progress, wrong way, hard
    // stop); any abort or the timeout ends it at once. The fault always latches.
    static constexpr float OVER_POWER_BACKOFF_DEG = 10.0f;
    static constexpr unsigned long OVER_POWER_BACKOFF_MS = 10000;          // overall timeout
    static constexpr unsigned long OVER_POWER_BACKOFF_SETTLE_MS = 1500;    // no power check before this (reversal + power average)
    static constexpr float OVER_POWER_BACKOFF_MAX_ERROR_DEG = OVER_POWER_BACKOFF_DEG + 5.0f;  // pre-check: controller error to the target at most this (distance + margin)
    static constexpr float OVER_POWER_BACKOFF_MIN_EL_TRAVEL_DEG = 1.0f;    // pre-check: EL travel left after the limits
    static constexpr float OVER_POWER_BACKOFF_WRONG_WAY_DEG = 2.0f;        // abort if moved this far in the push direction
    std::atomic<bool> _overPowerBackoff = false;     // set/cleared by safety task; read by setters, haltMotion() and SafetyMonitor (any task)
    unsigned long _overPowerBackoffStart = 0;        // safety task only
    bool _overPowerBackoffAz = false;                // safety task only: AZ is part of this backoff
    bool _overPowerBackoffEl = false;                // safety task only: EL is part of this backoff
    int8_t _backoffPushDir[2] = {0, 0};              // safety task only: [0] = AZ, [1] = EL, drive direction into the jam
    float _backoffStartAngle[2] = {0.0f, 0.0f};      // safety task only: angle when the backoff started
    ProgressRef _backoffProgress[2];                 // safety task only
    unsigned long _backoffOverPowerStart = 0;        // safety task only (0 = not above the threshold)
    float _backoffOverPowerPeakW = 0.0f;             // safety task only: highest power in that window
    // Last drive direction applied by the control task: +1 = toward increasing
    // corrected angle (the direction a positive error drives), -1 = decreasing,
    // 0 = motor not driven this tick. Written by the control task, read by the safety task.
    std::atomic<int8_t> _driveDirAz{0};
    std::atomic<int8_t> _driveDirEl{0};
    void startOverPowerBackoff(bool azActive, bool elActive);                // safety task only
    bool prepareAxisBackoff(bool az, int8_t& dir, float& current, float& target, String& why);  // safety task only
    void serviceOverPowerBackoff(float powerValue, bool powerChecksSuspended);  // safety task only
    void endOverPowerBackoff(const String& message);                         // safety task only: abort/timeout
    void stopAxisForOverPower(bool az);                                      // safety task only

    // Oscillation detection
    unsigned long _oscillationTimerStart = 0;
    int _oscillationCount = 0;
    bool _oscillationTimerActive = false;

    // I2C bus recovery bookkeeping (control task only)
    unsigned long _azHoldSeenMs = 0;           // when control task first saw the current AZ hold (0 = not held)
    unsigned long _elHoldSeenMs = 0;           // same for EL
    unsigned long _lastBusRecoveryMs = 0;
    bool _busRecoveryAttempted = false;        // at least one recovery since boot

    // Strayed AZ address scan state machine (control task only)
    enum AzScanState : uint8_t { AZSCAN_IDLE, AZSCAN_HOME, AZSCAN_SWEEP, AZSCAN_IDENTIFY, AZSCAN_IDENTIFY_ZERO, AZSCAN_VERIFY };
    AzScanState _azScanState = AZSCAN_IDLE;
    uint8_t _azScanHomeProbes = 0;
    uint8_t _azScanCtrlProbes = 0;         // EL positive-control probes this scan
    bool _azScanCtrlOk = false;            // EL sensor ACKed the control probe this scan
    unsigned long _azScanCtrlFailLogMs = 0;
    bool _azScanCtrlFailLogged = false;
    bool _azScanZeroAck = false;           // 0x00 ACKed the sweep probe this scan
    uint8_t _azScanZeroStage = 0;          // next AzZeroItem to read (one per tick)
    uint8_t _azScanZeroBytes[AZZ_ITEMS][2][2] = {};  // [item][read][byte]
    bool _azScanZeroReadOk[AZZ_ITEMS][2] = {};
    uint8_t _azScanNextAddr = 0;
    uint8_t _azScanResponders[AZ_SCAN_MAX_RESPONDERS] = {0};
    uint8_t _azScanRespRegs[AZ_SCAN_MAX_RESPONDERS][2] = {{0}};
    bool _azScanRespRegsOk[AZ_SCAN_MAX_RESPONDERS] = {false};
    uint8_t _azScanResponderCount = 0;     // stored responders (<= AZ_SCAN_MAX_RESPONDERS)
    uint8_t _azScanResponderTotal = 0;     // all responders seen
    uint8_t _azScanIdentifyIdx = 0;
    uint8_t _azScanRepairAddr = 0;
    unsigned long _azScanLastStartMs = 0;
    bool _azScanEverStarted = false;
    unsigned long _azScanAckLogMs = 0;
    bool _azScanAckLogged = false;
    unsigned long _azScanNotFoundLogMs = 0;
    bool _azScanNotFoundLogged = false;

    // Force-stop (brief motor halt before setpoint change)
    std::atomic<unsigned long> _forceStopUntil{0};

    // STOP / HARD STOP
    static constexpr uint8_t HALT_AZ = 0x01;                          // _haltRequest bits
    static constexpr uint8_t HALT_EL = 0x02;
    static constexpr unsigned long HARD_STOP_REFUSE_LOG_MS = 10000;   // refused-command log interval (hard stop, over-power backoff)
    static constexpr unsigned long WIND_STOW_REFUSE_LOG_MS = 60000;   // refused-command log interval during a wind stow
    static constexpr unsigned long STOW_HARD_STOP_LOG_MS = 60000;     // "stow blocked by hard stop" reminder
    std::atomic<uint8_t> _haltRequest{0};               // set by haltMotion()/setHardStop() (any task) and the over-power backoff (safety task), consumed by the control task
    std::atomic<unsigned long> _hardStopRefuseLogMs{0}; // 0 = nothing logged yet
    std::atomic<unsigned long> _backoffRefuseLogMs{0};  // same, position commands refused during an over-power backoff
    std::atomic<unsigned long> _windStowRefuseLogMs{0}; // same, during a wind stow; reset to 0 when a stow starts
    // Rate limit for a repeated refusal log line: true = this caller logs (any task)
    static bool shouldLogRefusal(std::atomic<unsigned long>& lastMs, unsigned long intervalMs);
    unsigned long _stowHardStopLogMs = 0;               // safety task only
    bool _stowHardStopLogged = false;                   // safety task only
    void holdPresentPosition(bool az, bool el);         // any task: setpoints -> present position + manual-command side effects
    void setSetpointsToPresentPosition(bool az, bool el);  // any task: setpoints -> present position only (internal setters)
    void resetAxisMotionState(AxisState& axis, KalmanState& kf, float setpoint);  // control task only
    void cancelCalJog();                                // any task

    // Calibration state (_calRunTime/_calAxis/_calState/_calMoveStartTime under _calMutex)
    std::atomic<int> _calRunTime{0};
    char _calAxis[4] = "";
    int _calState = 0;
    unsigned long _calMoveStartTime = 0;

    // Calibration jog limits. A jog is open-loop at full power: its time is
    // capped (a longer request is refused, not clamped), it is refused/cancelled
    // while a power hold applies (calJogHold()), and the safety task cancels it
    // on sustained over-power for its axis (no fault latch, no backoff).
    static constexpr long CAL_JOG_MAX_MS = 5000;
    static constexpr uint8_t CAL_JOG_NONE = 0;
    static constexpr uint8_t CAL_JOG_AZ = 1;
    static constexpr uint8_t CAL_JOG_EL = 2;
    std::atomic<uint8_t> _calJogAxis{CAL_JOG_NONE};  // axis a jog is driving: set by the control task, cleared wherever a jog ends (any task)
    uint8_t _calJogPowerAxis = CAL_JOG_NONE;         // safety task only: axis the jog power timer belongs to
    unsigned long _calJogOverPowerStart = 0;         // safety task only (0 = not above the limit)
    float _calJogPeakW = 0.0f;                       // safety task only: highest power in that window
    const char* calJogHold(bool request) const;      // any task: power hold that blocks jogs, or nullptr
    bool endCalJog(bool& wasJogging);                // any task: motors off, jog state cleared; false if _calMutex was busy
    void serviceCalJogPower();                       // safety task only

    // Thread synchronization
    SemaphoreHandle_t _setPointMutex = NULL;
    SemaphoreHandle_t _getAngleMutex = NULL;
    SemaphoreHandle_t _i2cMutex = NULL;  // Shared I2C bus mutex (set via setI2CMutex)
    SemaphoreHandle_t _correctedAngleMutex = NULL;
    SemaphoreHandle_t _errorMutex = NULL;
    SemaphoreHandle_t _el_startAngleMutex = NULL;
    SemaphoreHandle_t _windStowMutex = NULL;
    SemaphoreHandle_t _offsetMutex = NULL;
    SemaphoreHandle_t _calMutex = NULL;

    // =========================================================================
    // Unified motor control pipeline
    // =========================================================================
    void actuateMotor(const AxisConfig& cfg, AxisState& axis, int minSpeed, float dt);
    DirectionResult resolveDirection(const AxisConfig& cfg, AxisState& axis, double error);
    SpeedResult calculateTargetSpeed(const AxisConfig& cfg, AxisState& axis, double error, int minSpeed);
    void applyMotorOutput(const AxisConfig& cfg, AxisState& axis, int targetSpeed,
                          double error, int minSpeed);

    // Unified latching logic
    void updateLatch(const AxisConfig& cfg, AxisState& axis,
                     bool setPointUpdated);

    // Per-axis helpers
    double getAxisError(const AxisState& axis);
    void updateDirectionLockAxis(AxisState& axis, float setpoint,
                                  bool setPointUpdated, bool hasWraparound);

    // Motor control methods
    void setPWM(int pin, int pwm_value);
    void updateMotorControl(float current_setpoint_az, float current_setpoint_el,
                           bool setPointAzUpdated, bool setPointElUpdated);
    void updateMotorPriority(bool setPointAzUpdated, bool setPointElUpdated);

    // Wind safety methods
    void updateWindStowStatus();
    bool setWindStowActive(bool active, const char* reason, float direction, bool directionValid = true);  // true = stow just activated
    bool shouldBlockMovement();

    // Auto-home methods
    void checkAutoHome();

    // Wind tracking methods
    void updateWindTrackingStatus();
    void performWindTracking();
    bool shouldActivateWindTracking();
    void setWindTrackingActive(bool active);

    // Internal setpoint methods (bypass manual command tracking)
    bool setSetPointAzInternal(float setpoint_az);
    bool setSetPointElInternal(float setpoint_el);

    // Direction lock internal method
    void updateDirectionLock(float setpoint_az, float setpoint_el,
                             bool setPointAzUpdated, bool setPointElUpdated);

    // Angle calculation methods. angle_shortest_error_az()/angle_error_el() store
    // the controller's error; computeAzError()/computeElError() return the same
    // value without storing it (any task; AZ reads needs_unwind)
    void angle_shortest_error_az(float target_angle, float current_angle);
    void angle_error_el(float target_angle, float current_angle);
    float computeAzError(float target_angle, float current_angle) const;
    float computeElError(float target_angle, float current_angle) const;
    float correctAngle(float startAngle, float inputAngle);
    void calcIfNeedsUnwind(float correctedAngle_az);

    // Max speed limit selection: the atomic, its NVS key and a log name
    std::atomic<int>& maxSpeedLimit(bool dualMotor, bool azimuth);
    static const char* maxSpeedKey(bool dualMotor, bool azimuth);
    static const char* maxSpeedName(bool dualMotor, bool azimuth);
    // Upper bound for an axis' max speed limits: its MIN speed PWM, within 0..255
    int maxSpeedCeiling(bool azimuth) const;
    // The percent each limit was set to, kept next to its PWM value (NVS keys
    // "maxDMAzPct" etc.): it reads back as set and survives a MIN speed change
    std::atomic<float> _maxDualAzPct{100.0f};
    std::atomic<float> _maxDualElPct{100.0f};
    std::atomic<float> _maxSingleAzPct{100.0f};
    std::atomic<float> _maxSingleElPct{100.0f};
    std::atomic<float>& maxSpeedPercentRef(bool dualMotor, bool azimuth);
    static const char* maxSpeedPctKey(bool dualMotor, bool azimuth);
    // percent -> PWM within [0, ceiling], and PWM -> whole percent (100 for ceiling 0)
    static int maxSpeedPercentToPwm(float percent, int ceiling);
    static float maxSpeedPwmToPercent(int pwm, int ceiling);
    // After a MIN speed change: both limits of the axis get the PWM for their percent
    void reapplyMaxSpeedPercents(bool azimuth);

    // Sensor interface methods
    float readFilteredAngle(int i2c_addr, AxisState& axis);
    static void pushRawHistory(AxisState& axis, float deg);  // caller holds _getAngleMutex
    float ReadRawAngle(int i2c_addr);
    int readMagnetStatusOnce(int i2c_addr, uint32_t mutexWaitMs);
    int checkMagnetPresence(int i2c_addr);
    bool applyMagnetStatus(AxisState& axis, int magnetStatus);
    void serviceI2CBusRecovery();
    void serviceAzAddressScan(unsigned long now);
    bool i2cProbe(uint8_t addr);                                     // caller holds _i2cMutex
    bool readAs5600lAddrRegs(uint8_t addr, uint8_t out[2]);          // caller holds _i2cMutex
    bool scanReadRegs(uint8_t addr, uint8_t reg, uint8_t* out, uint8_t n);  // caller holds _i2cMutex
    bool azZeroItemValid(uint8_t item) const;
    bool writeAs5600lAddrReg(uint8_t addr, uint8_t reg, uint8_t value);  // caller holds _i2cMutex
    void serviceDeferredSensorInit(float degAngleAz, float degAngleEl);
    void serviceDeferredAxis(AxisState& axis, float degAngle, unsigned long now);
    bool isAxisMotionBlocked(const AxisState& axis, bool ignoreLowVoltageHold = false) const;


    // Utility methods
    void slowPrint(const String& message, int messageID);

    // Smooth tracking methods (Kalman filter)
    void kalmanPredict(KalmanState& kf, float dt, bool isAzimuth);
    void kalmanUpdate(KalmanState& kf, float measurement, bool isAzimuth, float rOverride = -1.0f);
    void kalmanClampBounds(KalmanState& kf, bool isAzimuth);
    void resetSmoothTracking();

    // Helper methods for offset-adjusted start angles
    float getAdjustedAzStartAngle();
    float getAdjustedElStartAngle();

};

#endif
