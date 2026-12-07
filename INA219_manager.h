/*
 * Firmware for the discovery-drive satellite dish rotator.
 * INA219 Manager - Manage the INA219 current & voltage sensor.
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
 
#ifndef INA219_MANAGER_H
#define INA219_MANAGER_H

// System includes
#include <Adafruit_INA219.h>

// Custom includes
#include "logger.h"

class INA219Manager {
public:
    static constexpr uint8_t I2C_ADDRESS = 0x45;  // INA219 7-bit I2C address

    // Constructor
    INA219Manager(Logger& logger);

    // Core functionality
    void begin();
    void ReadData();

    // I2C bus mutex (shared with MotorSensorController to prevent bus contention)
    void setI2CMutex(SemaphoreHandle_t mutex);

    // Data access methods
    float getCurrent();
    float getLoadVoltage();
    float getPower();

    // Data validity
    bool isSensorAvailable() const { return _sensorAvailable.load(); }
    bool isDataFresh(unsigned long maxAgeMs) const;  // true if available and a valid sample arrived within maxAgeMs
    uint32_t getReadErrorCount() const { return _readErrorCount.load(); }
    unsigned long getMsSinceValidSample() const;     // ms since last valid sample (since boot if none)

private:
    // Dependencies
    Logger& _logger;

    // Hardware configuration
    static constexpr int _INA219_I2C_ADDRESS = I2C_ADDRESS;
    static constexpr int _AVERAGING_ARRAY_SIZE = 10;
    static constexpr float SHUNT_RESISTANCE_OHMS = 0.01f;
    static constexpr int BOOT_INIT_ATTEMPTS = 3;
    static constexpr unsigned long BOOT_INIT_RETRY_MS = 300;
    static constexpr unsigned long RUNTIME_INIT_RETRY_MS = 5000;  // re-try begin() while unavailable
    static constexpr int FAIL_STREAK_THROTTLE = 5;                // consecutive bad samples before throttling
    static constexpr unsigned long THROTTLED_SAMPLE_MS = 500;     // sample interval while throttled

    // Sample validation (each sample is read twice; both reads must agree and be plausible)
    static constexpr float MAX_BUS_V_DIFF = 0.2f;       // V  — max bus voltage difference between the two reads
    static constexpr float MAX_SHUNT_MV_DIFF = 3.0f;    // mV — max shunt voltage difference (300 mA) between the two reads
    static constexpr float MAX_PLAUSIBLE_BUS_V = 30.0f; // V  — above this is corruption (0xFFFF reads as 32.76 V)
    static constexpr float MAX_PLAUSIBLE_SHUNT_MV = 100.0f; // mV — |shunt| above this (10 A) is corruption

    // Thread synchronization
    SemaphoreHandle_t powerMutex = NULL;
    SemaphoreHandle_t _i2cMutex = NULL;  // Shared I2C bus mutex (set via setI2CMutex)

    std::atomic<bool> _sensorAvailable{false};
    std::atomic<uint32_t> _readErrorCount{0};         // failed or rejected samples since boot
    std::atomic<unsigned long> _lastValidSampleMs{0}; // millis() of last accepted sample
    std::atomic<bool> _hasValidSample{false};
    unsigned long _lastInitAttemptMs = 0;             // begin() / ReadPowerSensor task only
    int _failStreak = 0;                              // consecutive failed/rejected samples (task only)
    unsigned long _lastSampleAttemptMs = 0;           // task only
    bool _reapplyConfigPending = false;               // task only: re-apply config after a throttled streak

    // Sensor data (thread-safe)
    float _current_mA = 0;
    float _loadvoltage = 0;
    float _power = 0;

    // Voltage averaging
    float _voltageReadings[_AVERAGING_ARRAY_SIZE];
    int _voltageIndex = 0;
    int _voltageCount = 0;
    float _averagedVoltage = 0;

    // Current averaging
    float _currentReadings[_AVERAGING_ARRAY_SIZE];
    int _currentIndex = 0;
    int _currentCount = 0;
    float _averagedCurrent = 0;

    // Hardware interface
    Adafruit_INA219 _ina219;

    // Private helper methods
    void updateVoltageAverage(float newVoltage);
    float calculateVoltageAverage();
    void updateCurrentAverage(float newCurrent);
    float calculateCurrentAverage();
};

#endif // INA219_MANAGER_H