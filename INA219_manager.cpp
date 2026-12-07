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
 
#include "INA219_manager.h"

// =============================================================================
// CONSTRUCTOR AND INITIALIZATION
// =============================================================================

INA219Manager::INA219Manager(Logger& logger)
    : _logger(logger), _ina219(_INA219_I2C_ADDRESS) {
    
    // Initialize voltage averaging array
    for (int i = 0; i < _AVERAGING_ARRAY_SIZE; i++) {
        _voltageReadings[i] = 0.0;
    }
    _voltageIndex = 0;
    _voltageCount = 0;
    _averagedVoltage = 0.0;

    // Initialize current averaging array
    for (int i = 0; i < _AVERAGING_ARRAY_SIZE; i++) {
        _currentReadings[i] = 0.0;
    }
    _currentIndex = 0;
    _currentCount = 0;
    _averagedCurrent = 0.0;
}

void INA219Manager::begin() {
    // Create mutex for thread-safe data access
    powerMutex = xSemaphoreCreateMutex();
    if (powerMutex == NULL) {
        _logger.error("Failed to create power mutex");
        return;
    }

    // Initialize INA219 sensor with a short retry limit; ReadData() keeps retrying
    // at runtime (every RUNTIME_INIT_RETRY_MS) while the sensor is unavailable.
    int retryCount = 0;

    while (!_ina219.begin()) {
        retryCount++;
        _logger.error("Failed to find INA219 chip (attempt " + String(retryCount) + "/" + String(BOOT_INIT_ATTEMPTS) + ")");

        if (retryCount >= BOOT_INIT_ATTEMPTS) {
            _logger.error("INA219 sensor initialization failed after " + String(BOOT_INIT_ATTEMPTS) +
                          " attempts - motors held, retrying every " + String(RUNTIME_INIT_RETRY_MS / 1000) + " s");
            _sensorAvailable = false;
            _lastInitAttemptMs = millis();
            return;  // Allow system to continue; ReadData() retries
        }

        delay(BOOT_INIT_RETRY_MS);
    }

    _sensorAvailable = true;
    _logger.info("INA219 sensor initialized successfully");
    
    // Perform initial data reading
    ReadData();
}

// =============================================================================
// CORE FUNCTIONALITY
// =============================================================================

void INA219Manager::setI2CMutex(SemaphoreHandle_t mutex) {
    _i2cMutex = mutex;
}

void INA219Manager::ReadData() {
    if (powerMutex == NULL) {
        return;  // Not initialized
    }

    if (!_sensorAvailable) {
        // Sensor did not answer at boot (or never did): retry begin() periodically
        unsigned long now = millis();
        if (now - _lastInitAttemptMs < RUNTIME_INIT_RETRY_MS) {
            return;
        }
        if (_i2cMutex != NULL && xSemaphoreTake(_i2cMutex, pdMS_TO_TICKS(50)) != pdTRUE) {
            return;  // I2C bus busy, try again next pass
        }
        _lastInitAttemptMs = now;
        bool ok = _ina219.begin();  // safe to repeat: the I2C device object is only allocated once
        if (_i2cMutex != NULL) {
            xSemaphoreGive(_i2cMutex);
        }
        if (ok) {
            _sensorAvailable = true;
            _logger.info("INA219 sensor initialized (late) - power monitoring active");
        }
        return;
    }

    // After a streak of failed/rejected samples, sample less often until one
    // validates: every bus transaction during RF is a chance for a corrupted write
    unsigned long now = millis();
    if (_failStreak >= FAIL_STREAK_THROTTLE && now - _lastSampleAttemptMs < THROTTLED_SAMPLE_MS) {
        return;
    }

    // Take I2C bus mutex first (shared with motor controller)
    if (_i2cMutex != NULL && xSemaphoreTake(_i2cMutex, pdMS_TO_TICKS(50)) != pdTRUE) {
        return;  // I2C bus busy, skip this reading
    }
    _lastSampleAttemptMs = now;

    // Read the (shunt, bus) pair twice while holding the I2C mutex. The library
    // returns garbage (not NaN) on a failed read, so check success() after every
    // register read and stop at the first failure. RF can also corrupt a read that
    // the slave still ACKs, so the two pairs must agree and be plausible.
    float shunt[2] = {0.0f, 0.0f};
    float bus[2] = {0.0f, 0.0f};
    bool readOk = true;
    for (int i = 0; i < 2 && readOk; i++) {
        shunt[i] = _ina219.getShuntVoltage_mV();
        readOk = _ina219.success();
        if (readOk) {
            bus[i] = _ina219.getBusVoltage_V();
            readOk = _ina219.success();
        }
    }

    // Release I2C mutex immediately after bus operations
    if (_i2cMutex != NULL) {
        xSemaphoreGive(_i2cMutex);
    }

    if (readOk) {
        for (int i = 0; i < 2; i++) {
            if (isnan(shunt[i]) || isnan(bus[i]) ||
                bus[i] < 0.0f || bus[i] > MAX_PLAUSIBLE_BUS_V ||
                fabsf(shunt[i]) > MAX_PLAUSIBLE_SHUNT_MV) {
                readOk = false;
            }
        }
        if (fabsf(bus[0] - bus[1]) > MAX_BUS_V_DIFF ||
            fabsf(shunt[0] - shunt[1]) > MAX_SHUNT_MV_DIFF) {
            readOk = false;
        }
    }

    // Discard the whole sample on any failure so it never enters the averages
    if (!readOk) {
        _readErrorCount.fetch_add(1);
        if (_failStreak < 1000000) _failStreak++;
        if (_failStreak >= FAIL_STREAK_THROTTLE) _reapplyConfigPending = true;
        return;
    }

    // First valid sample after a throttled streak: the INA219's volatile config
    // could have been corrupted the same way, so re-apply it (same call the
    // library's begin()/init() uses). Retried next pass if the bus is busy.
    _failStreak = 0;
    if (_reapplyConfigPending &&
        (_i2cMutex == NULL || xSemaphoreTake(_i2cMutex, pdMS_TO_TICKS(50)) == pdTRUE)) {
        _ina219.setCalibration_32V_2A();
        if (_i2cMutex != NULL) {
            xSemaphoreGive(_i2cMutex);
        }
        _reapplyConfigPending = false;
        _logger.info("INA219 configuration re-applied after a streak of failed samples");
    }

    float shuntvoltage = (shunt[0] + shunt[1]) * 0.5f;
    float busvoltage = (bus[0] + bus[1]) * 0.5f;

    if (xSemaphoreTake(powerMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        // Calculate raw values
        float rawLoadVoltage = busvoltage + (shuntvoltage / 1000);
        float rawCurrent = shuntvoltage / SHUNT_RESISTANCE_OHMS; // Convert to mA

        // Update averaging for both voltage and current
        updateVoltageAverage(rawLoadVoltage);
        updateCurrentAverage(rawCurrent);

        // Store averaged values
        _current_mA = _averagedCurrent;
        _loadvoltage = _averagedVoltage;
        _power = _loadvoltage * (_current_mA / 1000);

        xSemaphoreGive(powerMutex);

        _lastValidSampleMs = millis();
        _hasValidSample = true;
    }
}

bool INA219Manager::isDataFresh(unsigned long maxAgeMs) const {
    if (!_sensorAvailable || !_hasValidSample) {
        return false;
    }
    return getMsSinceValidSample() <= maxAgeMs;
}

unsigned long INA219Manager::getMsSinceValidSample() const {
    if (!_hasValidSample) {
        return millis();
    }
    unsigned long last = _lastValidSampleMs.load();
    return millis() - last;  // read millis() after 'last' to avoid underflow
}

// =============================================================================
// VOLTAGE AVERAGING METHODS
// =============================================================================

void INA219Manager::updateVoltageAverage(float newVoltage) {
    // Store the new voltage reading in the circular buffer
    _voltageReadings[_voltageIndex] = newVoltage;
    
    // Move to next position in circular buffer
    _voltageIndex = (_voltageIndex + 1) % _AVERAGING_ARRAY_SIZE;
    
    // Track how many readings we have (up to array size)
    if (_voltageCount < _AVERAGING_ARRAY_SIZE) {
        _voltageCount++;
    }
    
    // Calculate the new average
    _averagedVoltage = calculateVoltageAverage();
}

float INA219Manager::calculateVoltageAverage() {
    if (_voltageCount == 0) {
        return 0.0;
    }
    
    float sum = 0.0;
    
    // Sum only the number of readings we actually have
    for (int i = 0; i < _voltageCount; i++) {
        sum += _voltageReadings[i];
    }
    
    return sum / _voltageCount;
}

// =============================================================================
// CURRENT AVERAGING METHODS
// =============================================================================

void INA219Manager::updateCurrentAverage(float newCurrent) {
    // Store the new current reading in the circular buffer
    _currentReadings[_currentIndex] = newCurrent;
    
    // Move to next position in circular buffer
    _currentIndex = (_currentIndex + 1) % _AVERAGING_ARRAY_SIZE;
    
    // Track how many readings we have (up to array size)
    if (_currentCount < _AVERAGING_ARRAY_SIZE) {
        _currentCount++;
    }
    
    // Calculate the new average
    _averagedCurrent = calculateCurrentAverage();
}

float INA219Manager::calculateCurrentAverage() {
    if (_currentCount == 0) {
        return 0.0;
    }
    
    float sum = 0.0;
    
    // Sum only the number of readings we actually have
    for (int i = 0; i < _currentCount; i++) {
        sum += _currentReadings[i];
    }
    
    return sum / _currentCount;
}

// =============================================================================
// DATA ACCESS METHODS
// =============================================================================

float INA219Manager::getCurrent() {
    float result = 0;
    if (powerMutex != NULL && xSemaphoreTake(powerMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        result = _current_mA;
        xSemaphoreGive(powerMutex);
    }
    return result;
}

float INA219Manager::getLoadVoltage() {
    float result = 0;
    if (powerMutex != NULL && xSemaphoreTake(powerMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        result = _loadvoltage;
        xSemaphoreGive(powerMutex);
    }
    return result;
}

float INA219Manager::getPower() {
    float result = 0;
    if (powerMutex != NULL && xSemaphoreTake(powerMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        result = _power;
        xSemaphoreGive(powerMutex);
    }
    return result;
}