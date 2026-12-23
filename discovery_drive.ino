/*
 * Firmware for the discovery-drive satellite dish rotator.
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

#include <Preferences.h>
#include <LittleFS.h> // Remember to use the LittleFS upload tool! https://randomnerdtutorials.com/arduino-ide-2-install-esp32-littlefs/#upload-files
#include "wifi_manager.h"
#include "motor_controller.h"
#include "web_server.h"
#include "INA219_manager.h"
#include "stellarium_poller.h"
#include "weather_poller.h"
#include "serial_manager.h"
#include "rotctl_wifi.h"
#include "logger.h"
#include "emc_test.h"
#include "net_ports.h"
#include "storage_status.h"

#if CONFIG_FREERTOS_UNICORE
#define ARDUINO_RUNNING_CORE 0
#else
#define ARDUINO_RUNNING_CORE 1
#endif

// Firmware version
const char* FIRMWARE_VERSION = "2.4.2";
 
// I2C pins/clock/timeout are defined in MotorSensorController (motor_controller.h)
const int _SERIAL_BAUD = 19200;

// EEPROM Memory
Preferences preferences;

Logger logger(preferences);
WiFiManager wifiManager(preferences, logger);  // Pass preferences to constructor
INA219Manager ina219Manager(logger);
MotorSensorController motorSensorCtrl(preferences, ina219Manager, logger);
SerialManager serialManager(preferences, motorSensorCtrl, logger);
StellariumPoller stellariumPoller(preferences, motorSensorCtrl, logger);
WeatherPoller weatherPoller(preferences, logger);
RotctlWifi rotctlWifi(preferences, motorSensorCtrl, logger);
WebServerManager webServerManager(preferences, motorSensorCtrl, ina219Manager, stellariumPoller, weatherPoller, serialManager, wifiManager, rotctlWifi, logger);
EmcTestMode emcTestMode(preferences, wifiManager, logger);

void SafetyMonitor ( void *pvParameters );
void ReadPowerSensor( void *pvParameters );
void HandleWebRequests( void *pvParameters );
void ReadWiFi( void *pvParameters );
void PollStellarium( void *pvParameters );
void PollWeather( void *pvParameters );
void ProcessSerial( void *pvParameters );
void ControlMotors( void *pvParameters );

// Once per boot, after logger.begin(): the readers fall back to valid ports
// (net_ports.h) without logging, so say here when the stored ones were not used
static void warnIfPortsCorrected() {
  NetPorts ports = getNetPorts(preferences);
  if (!ports.corrected) return;
  logger.warn("Stored ports invalid (HTTP " + String(ports.storedHttp) + ", rotctl " + String(ports.storedRotctl) +
              ") - using HTTP " + String(ports.http) + ", rotctl " + String(ports.rotctl));
}

// Once per boot, after logger.begin(): the settings store and the filesystem are
// opened before Serial and the logger are up, so their failures are logged here
static void logStorageFailures() {
  if (!StorageStatus::nvsOk()) {
    logger.error("Settings storage (NVS) could not be opened - running on defaults, changes will not be saved");
  }
  if (!StorageStatus::fsMounted()) {
    logger.error("Filesystem (LittleFS) could not be mounted or formatted - web page files unavailable, everything else runs normally");
  }
}

// The setup function runs once when you press reset or power on the board.
void setup() {

  // Setup Preferences. Not fatal: on failure the firmware runs on defaults
  // (logged by logStorageFailures() once the logger is up)
  StorageStatus::setNvsOk(preferences.begin("dd", false));

  // Initialize LittleFS for the web page files (begin(true) formats it if the
  // mount fails). Not fatal: without it only the web page files are missing and
  // "/" answers with a built-in fallback page; every task still starts
  StorageStatus::setFsMounted(LittleFS.begin(true));

  // Initialize serial
  Serial.begin(_SERIAL_BAUD);

  // EMC test mode boot: minimal firmware for RF compliance testing.
  // Motors stay parked; either serves the EMC test page or transmits a
  // continuous CW carrier. Never returns.
  if (emcTestMode.isEnabled()) {
    logger.begin();
    warnIfPortsCorrected();
    logStorageFailures();
    emcTestMode.run();
  }

  // Initialize i2c
  Wire.begin(MotorSensorController::I2C_SDA_PIN, MotorSensorController::I2C_SCL_PIN,
             MotorSensorController::I2C_CLOCK_HZ);  // 100 kHz
  Wire.setTimeOut(MotorSensorController::I2C_TIMEOUT_MS);  // 50 ms per-transaction timeout

  // Init logger
  logger.begin();
  warnIfPortsCorrected();
  logStorageFailures();
  // Initialize the serial connection
  serialManager.begin();
  serialManager.setWiFiManager(&wifiManager);
  serialManager.setWebServerManager(&webServerManager);  // RESET_WEB_PW clears the live web login
  webServerManager.firmwareVersion = FIRMWARE_VERSION;
  // Begin and connect to WiFi
  wifiManager.begin();
  // Initialize network servers only if WiFi is enabled
  if (!wifiManager.wifiDisabled.load()) {
    rotctlWifi.begin();
    webServerManager.begin();
  }
  // Create shared I2C bus mutex — prevents bus contention between
  // ControlMotors (AS5600 sensors) and ReadPowerSensor (INA219)
  SemaphoreHandle_t i2cMutex = xSemaphoreCreateMutex();
  motorSensorCtrl.setI2CMutex(i2cMutex);
  ina219Manager.setI2CMutex(i2cMutex);

  // Initialize motor controller and home
  motorSensorCtrl.begin();
  // Initialize INA219 current sensor
  ina219Manager.begin();
  // Initialize weather poller
  weatherPoller.begin();

  // IMPORTANT: Set up the cross-reference between weather poller and motor controller
  // This enables wind safety features
  motorSensorCtrl.setWeatherPoller(&weatherPoller);
  serialManager.setWeatherPoller(&weatherPoller);
  logger.info("Wind safety integration enabled");

  // Task stack sizes (bytes) are the peak use measured with serial STACKS (dashboard
  // open, a weather poll, STOP through the lane, a page-file upload, an active
  // Stellarium poll, a rotctl client) plus a margin.
  // The heap rounds each stack up to a size step (128 bytes for blocks of 2048..4095,
  // 256 for 4096..8191, 512 for 8192..16383) after adding 12 bytes of its own, so each
  // size is a multiple of the step minus 12 (4084, 5108, 6132, 8180) and wastes
  // nothing. STACKS shows the result (lowest free / size).
  xTaskCreatePinnedToCore(
    HandleWebRequests
    ,  "Web Server Task"
    ,  8180  // peak 4360 (page loads, page-file upload); was 10240, 16 KB before that
    ,  NULL
    ,  1  // Priority (lower than LWIP tasks)
    ,  NULL
    ,  1   // Core to run on
  );

  xTaskCreatePinnedToCore(
    ReadPowerSensor
    ,  "Read Power Sensor"
    ,  4084  // peak 1696; 2048 was tight for I2C mutex + Adafruit lib + averaging
    ,  NULL
    ,  1  // Priority
    ,  NULL
    ,  1); // Run on core 1 (not timing critical)

  xTaskCreatePinnedToCore(
    ReadWiFi
    ,  "Read WiFi Input" // A name just for humans
    ,  4084        // peak 2088, measured with a rotctl client connected
    ,  NULL // Task parameter which can modify the task behavior. This must be passed as pointer to void.
    ,  1  // Priority
    ,  NULL // Task handle is not used here - simply pass NULL
    ,  1);

  xTaskCreatePinnedToCore(
    PollStellarium
    ,  "Read Stellarium API" // A name just for humans
    ,  5108        // peak 2608 with an active Stellarium poll
    ,  NULL // Task parameter which can modify the task behavior. This must be passed as pointer to void.
    ,  1  // Priority
    ,  NULL // Task handle is not used here - simply pass NULL
    ,  1); // Run on core 1

  xTaskCreatePinnedToCore(
    PollWeather
    ,  "Poll Weather API" // A name just for humans
    ,  8180        // peak 4744 (a weather poll: HTTP fetch and JSON stream parse)
    ,  NULL // Task parameter which can modify the task behavior. This must be passed as pointer to void.
    ,  1  // Priority
    ,  NULL // Task handle is not used here - simply pass NULL
    ,  1); // Run on core 1

  xTaskCreatePinnedToCore(
    ProcessSerial
    ,  "Process Serial Input" // A name just for humans
    ,  4084        // peak 2160
    ,  NULL // Task parameter which can modify the task behavior. This must be passed as pointer to void.
    ,  1  // Priority
    ,  NULL // Task handle is not used here - simply pass NULL
    ,  1); // Watch out - putting this task on core 0 causes random serial garbling issues

  xTaskCreatePinnedToCore(
    SafetyMonitor
    ,  "Safety Monitor"
    ,  4084  // peak 1256, fault paths not measured; 2048 was too tight for String ops + mutex + logger calls
    ,  NULL
    ,  2  // Max priority to safety monitor thread
    ,  NULL
    ,  0); // Run on core 0

  xTaskCreatePinnedToCore(
    ControlMotors
    ,  "Read ADC and Control motors" // A name just for humans
    ,  6132        // peak 1656; I2C bus recovery and flash-save paths not measured (hence the margin)
    ,  NULL // Task parameter which can modify the task behavior. This must be passed as pointer to void.
    ,  2  // Priority
    ,  NULL // Task handle is not used here - simply pass NULL
    ,  1);

  // setup() runs in the Arduino loop task, and loop() has nothing to do:
  // everything runs in the tasks created above. Delete the loop task so its
  // 8 KB stack goes back to the heap.
  vTaskDelete(NULL);
}

/*--------------------------------------------------*/
/*---------------------- Tasks ---------------------*/
/*--------------------------------------------------*/

// Read data from the INA219 current sensor
void ReadPowerSensor(void *pvParameters) {
  // Initialize the last wake time to the current tick count
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = 100 / portTICK_PERIOD_MS;

  for(;;) {
    ina219Manager.ReadData();
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

void SafetyMonitor(void *pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  TickType_t xFrequency;

  for(;;) {
    motorSensorCtrl.runSafetyLoop();
    // Fast rate while faulted and while an over-power backoff, a wind stow or a
    // calibration jog is being supervised (their power/progress checks need it)
    xFrequency = (motorSensorCtrl.global_fault || motorSensorCtrl.isOverPowerBackoffActive() ||
                  motorSensorCtrl.isWindStowActive() || motorSensorCtrl.isCalJogActive()) ?
                pdMS_TO_TICKS(100) : pdMS_TO_TICKS(500);
    // Delay for the appropriate time
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

void HandleWebRequests(void *pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = 20 / portTICK_PERIOD_MS;
  for(;;) {
    if (wifiManager.wifiDisabled.load()) {
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }
    // Lazy-init: start web server after WiFi re-enabled from persistent disable
    if (webServerManager.server == nullptr) {
      webServerManager.begin();
    }
    webServerManager.server->handleClient();
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

void ControlMotors(void *pvParameters){
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = 5 / portTICK_PERIOD_MS;
  for(;;)
  {
    motorSensorCtrl.runControlLoop();
    if (xTaskDelayUntil(&xLastWakeTime, xFrequency) == pdFALSE) {
      // Overran (e.g. slow I2C during a sensor outage): don't run back-to-back to
      // catch up. Resync and yield a tick so lower-priority tasks (incl. the INA219
      // reader, which shares the I2C mutex) always get to run.
      xLastWakeTime = xTaskGetTickCount();
      vTaskDelay(1);
    }
  }
}

void ProcessSerial(void *pvParameters){

  TickType_t xLastWakeTime = xTaskGetTickCount();
  TickType_t xFrequency;

  for(;;)
  {
    serialManager.runSerialLoop();
    xFrequency = serialManager.serialActive ? 
            pdMS_TO_TICKS(100) : pdMS_TO_TICKS(1000);
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

// Using Stellarium remote control API
void PollStellarium(void *pvParameters){
  TickType_t xLastWakeTime = xTaskGetTickCount();
  TickType_t xFrequency;

  for(;;)
  {
    stellariumPoller.runStellariumLoop(serialManager.serialActive, rotctlWifi.hasClient(), wifiManager.wifiConnected);
    xFrequency = stellariumPoller.getStellariumOn() ? 
            pdMS_TO_TICKS(250) : pdMS_TO_TICKS(1000);
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
    // ------------------------------------------------------------------------
  }
}

// Poll weather data for wind information and wind safety
void PollWeather(void *pvParameters){
  TickType_t xLastWakeTime = xTaskGetTickCount();
  TickType_t xFrequency;

  for(;;)
  {
    if (wifiManager.wifiDisabled.load()) {
      weatherPoller.evaluateWindSafety();  // the wind data keeps ageing while WiFi is off
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }
    weatherPoller.runWeatherLoop(wifiManager.wifiConnected);

    // Adjust frequency based on wind safety status
    if (weatherPoller.isWindSafetyEnabled() && weatherPoller.shouldActivateEmergencyStow()) {
      // Poll more frequently during active wind stow conditions
      xFrequency = pdMS_TO_TICKS(2000); // 2 seconds during emergency
    } else if (weatherPoller.isPollingEnabled()) {
      xFrequency = pdMS_TO_TICKS(5000);  // 5 seconds normal operation
    } else {
      xFrequency = pdMS_TO_TICKS(60000); // 60 seconds when disabled
    }
    
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
    // ------------------------------------------------------------------------
  }
}

// ROTCTL Protcol: https://manpages.ubuntu.com/manpages/xenial/man8/rotctld.8.html
void ReadWiFi(void *pvParameters){

  TickType_t xLastWakeTime = xTaskGetTickCount();
  TickType_t xFrequency;

  for(;;)
  {
  if (wifiManager.wifiDisabled.load()) {
    vTaskDelay(pdMS_TO_TICKS(1000));
    continue;
  }
  // Lazy-init: start rotctl server after WiFi re-enabled from persistent disable
  if (!rotctlWifi.isInitialized()) {
    rotctlWifi.begin();
  }
  rotctlWifi.rotctlWifiLoop(serialManager.serialActive, stellariumPoller.getStellariumOn());
  xFrequency = rotctlWifi.hasClient() ?
          pdMS_TO_TICKS(10) : pdMS_TO_TICKS(1000);
  vTaskDelayUntil(&xLastWakeTime, xFrequency);
  // ------------------------------------------------------------------------
  }
}

// Does nothing and is never reached: setup() always ends by deleting the loop
// task (the EMC test branch never returns). Required by the Arduino core.
void loop() {
  delay(10000);
}