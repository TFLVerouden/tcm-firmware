/*
 * Twente Cough Machine Control Firmware (main.cpp)
 *
 * Controls valves for atomisation experiments with precise timing;
 * reads pressure, temperature, and humidity sensors; manages flow curve
 * datasets; and logs execution data to flash.

 * Responsibilities:
 * - Hardware setup (valves, laser/PDA, pressure + T/H sensors, QSPI flash)
 * - Runtime mode/state machine
 *   (Idle, DropletDetect, DelayBeforeRun, ExecutingRun, LaserTest)
 * - Serial command parsing and execution (see README for command protocol)
 *
 * File layout:
 * 1) Constants/config + global state
 * 2) Hardware and persistence helpers
 * 3) loop() mode processing + command dispatch
 */

// TODO: Fix first run log of run still containing old data
#include "Adafruit_SPIFlash.h"
#include "DvG_StreamCommand.h"
#include "MIKROE_4_20mA_RT_Click.h"
#include "SdFat.h"
#include <Adafruit_DotStar.h>
#include <Adafruit_SHT4x.h>
#include <Arduino.h>
#include <stdlib.h>

// ============================================================================
// HOST <-> MCU PROTOCOL VERSIONING
// ============================================================================
// Versioned serial contract used by host software to enforce compatibility.
// Keep this as a single integer and bump only on breaking serial changes.
const uint8_t TCM_PROTOCOL_VERSION = 9;

// ============================================================================
// FORWARD DECLARATIONS
// ============================================================================
void printError(const char *message);
template <typename T> void printError(const char *message, T value);
void resetDataArrays();

// ============================================================================
// DEBUG CONFIGURATION
// ============================================================================
// Debug output is disabled by default and can be enabled via the B command.
bool debug_enabled = false;

// Convenience macros to keep debug logging cheap when disabled
#define DEBUG_PRINT(x)                                                         \
  do {                                                                         \
    if (debug_enabled) {                                                       \
      Serial.print(x);                                                         \
    }                                                                          \
  } while (0)
#define DEBUG_PRINTLN(x)                                                       \
  do {                                                                         \
    if (debug_enabled) {                                                       \
      Serial.println(x);                                                       \
    }                                                                          \
  } while (0)

// ============================================================================
// PIN DEFINITIONS
// ============================================================================
// TODO: Clean up definition names, go critically through code
// Hardware pin mapping for the ItsyBitsy M4
const int PIN_VALVE = 7;           // MOSFET gate pin for solenoid valve control
const int PIN_PROP_VALVE = 11;     // Chip select for proportional valve
const int PIN_TANK_CS_TCLICK = 10; // Chip select for tank pressure regulator
const int PIN_TANK_CS_RCLICK = 2;  // Chip select for tank pressure sensor (SPI)
const int PIN_NEB_CS_TCLICK = 4; // Chip select for nebuliser pressure regulator
const int PIN_NEB_CS_RCLICK =
    5;                  // Chip select for nebuliser pressure sensor (SPI)
const int PIN_TRIG = 9; // Trigger output for peripheral devices synchronization
const int PIN_LASER = 12; // Laser MOSFET gate pin for droplet detection
const int PIN_LIGHT = 13; // Light output pin (PWM brightness)
const int PIN_FAN = A4;   // Fan speed control pin (PWM)
const int PIN_NEB = A5;   // Nebuliser control pin (digital)
const int PIN_NOZZLE = A3; // MOSFET gate for the cleaning nozzle valve ("Henry")
const int PIN_PDA = A2;   // Analog input from photodetector
// Note: PIN_DOTSTAR_DATA and PIN_DOTSTAR_CLK are already defined in variant.h

// ============================================================================
// FLOW-CURVE DATASET BUFFERS
// ============================================================================
// Buffers used for receiving and storing the uploaded dataset
const int MAX_DATA_LENGTH = 2000; // Max serial dataset size
const uint16_t CMD_BUF_LEN =
    32000;                       // RAM size allocation for Serial buffer size
int incomingCount = 0;           // Declare incoming dataset length globally
char cmd_buf[CMD_BUF_LEN]{'\0'}; // Instantiate empty Serial buffer
uint32_t time_array[MAX_DATA_LENGTH];       // Time dataset
float flow_lps_array[MAX_DATA_LENGTH];      // L/s dataset
uint8_t sol_enable_array[MAX_DATA_LENGTH];  // 0/1: solenoid enable
uint8_t trig_enable_array[MAX_DATA_LENGTH]; // 0/1: trigger pulse event
// Create DvG_StreamCommand object on Serial stream
DvG_StreamCommand sc(Serial, cmd_buf, CMD_BUF_LEN);

// Fitting values for flow to current conversion
const float FRPTC_Ic = 12.48784241f; // minimum current/offset in Hill fit (mA)
const float FRPTC_K = 1.97464874f;   // Hill fit inflection current (mA)
const float FRPTC_n = 2.19487228f;   // Hill fit coefficient (1)
const float FRPTC_A =
    5.15168523f; // Max flow rate vs pressure fit amplitude (L/s/bar^n)
const float FRPTC_B = 0.75748279f; // Max flow rate vs pressure fit offset (L/s)
const float FRPTC_C = 0.71524210f; // Max flow rate vs pressure fit exponent (1)
const float FRPTC_a = -0.00341232f; // Flat profile correction ratio slope (s/L)
const float FRPTC_b = 0.94534592f;  // Flat profile correction ratio offset (1)

// ============================================================================
// FLOW-CURVE EXECUTION RUNTIME STATE
// ============================================================================
// Indices and counters used during flow curve playback
int sequenceIndex = 0;     // Index of dataset to execute on time
int dataIndex = 0;         // Number of datapoints of dataset stored
int datasetDuration = 0.0; // Duration of the uploaded flow profile

// ============================================================================
// QSPI FLASH FILESYSTEM INTERFACE
// ============================================================================
// QSPI flash storage for logged flow curve datasets
// Setup for the ItsyBitsy M4 internal QSPI flash
Adafruit_FlashTransport_QSPI flashTransport;
Adafruit_SPIFlash flash(&flashTransport);
// The filesystem object
FatFileSystem fatfs;

// ============================================================================
// FLOW-CURVE EXECUTION LOGGING (RAM)
// ============================================================================
// Log format stored in RAM before it is saved to flash
struct __attribute__((__packed__)) LogEntry {
  uint32_t timestamp; // 4 bytes (micros)
  int8_t valve1;      // 1 byte (1, 0, -1)
  float req_flow;     // 4 bytes
  float valve2;       // 4 bytes
  float pressure;     // 4 bytes
};

// INITIALIZE LOGGING ARRAY IN RAM
#define MAX_RECORDS 2048
LogEntry logs[MAX_RECORDS];
int currentCount = 0;
bool runLogActive = false; // True only while a dataset run is active
bool saveRunLogToFlash = true;
uint32_t runLogTriggerUs = 0;   // First trigger timestamp for current run [us]
bool runLogTriggerSeen = false; // True once the run-local trigger has fired
uint32_t runCounter = 0;        // Per-session run index (starts at 0 each boot)
char lastSavedFilename[32] = ""; // Latest file saved during this session
float lastPressure_bar = 0.0f;   // Persisted pressure regulator setting [bar]
bool pressureInitializedFromFlash = false; // Valid persisted pressure loaded
bool waitInitializedFromFlash = false;     // Valid persisted wait loaded

// ============================================================================
// TIMING PARAMETERS
// ============================================================================
// Timing constants for trigger, droplet detection, and run scheduling
const uint32_t TRIGGER_WIDTH = 10000; // Trigger pulse width [µs] (10ms)
uint32_t tick = 0;                    // Timestamp for timing events [µs]

uint32_t pre_trigger_delay_us =
    0; // Delay between droplet detection/RUN command and opening valve [µs] ->
       // example value 59500 (outdated)
uint32_t pda_delay =
    10000; // Delay before photodiode starts detecting again [µs]

int32_t dropletRunsRemaining = 0; // -1 = continuous, 0 = idle, >0 = remaining

// This is just another ticker
uint32_t runCallTime = 0; // Time elapsed since "RUN" command [µs]

// ============================================================================
// PRESSURE CONVERSION CALIBRATION
// ============================================================================
// Setpoint conversion (requested pressure [bar] -> regulator current [mA])
struct PressureCalibration {
  float set_bar_per_mA;
  float set_bar_offset;
  float read_bar_per_mA;
  float read_bar_offset;
};

const PressureCalibration TANK_PRESS_CALIBRATION{
    0.625f, -2.5f, 0.623412010370172f, -2.5107257081374943f};
const PressureCalibration NEB_PRESS_CALIBRATION{
    0.625f, -2.5f, 0.620261308248462f, -2.4945591853511235f};

// ============================================================================
// PERSISTENCE FILE KEYS + SESSION TRACKING
// ============================================================================
uint32_t lastSessionCount = 0;
const char *STATE_FILE = "run_state.txt";       // Stores persistent settings
const char *DATASET_FILE = "dataset_state.bin"; // Stores last loaded flow curve

// ============================================================================
// SENSOR CONFIGURATION
// ============================================================================
// Pressure sensor (4-20mA R-Click) with exponential moving average filtering
const uint32_t EMA_INTERVAL = 10; // Sampling interval for EMA [µs]
const float EMA_LP_FREQ = 500.;   // Low-pass filter cutoff frequency [Hz]

// Initialize with calibration values: p1_mA, p2_mA, p1_bitval, p2_bitval
R_Click tank_RClick(PIN_TANK_CS_RCLICK,
                    RT_Click_Calibration{4.20, 13.65, 825, 2707}, EMA_INTERVAL,
                    EMA_LP_FREQ);

// TODO: Replace with calibration values for the nebuliser R-Click.
R_Click neb_RClick(PIN_NEB_CS_RCLICK,
                   RT_Click_Calibration{4.20, 13.64, 848, 2735}, EMA_INTERVAL,
                   EMA_LP_FREQ);

// Temperature & humidity sensor (SHT4x I2C)
Adafruit_SHT4x sht4;

// Photodetector configuration for droplet detection
const float PDA_R1 = 6710.0;     // Voltage divider resistor [Ohm]
const float PDA_R2 = 3260.0;     // Voltage divider resistor [Ohm]
const float PDA_THR = 4.5;       // Droplet detection threshold [V]
const float PDA_MIN_VALID = 0.1; // Minimum valid signal [V] (detect PSU off)

// ============================================================================
// T CLICK CONFIGURATION (proportional valve and pressure regulator)
// ============================================================================
// Proportional valve and pressure regulator interfaces
T_Click valve(PIN_PROP_VALVE, RT_Click_Calibration{12.01, 20.02, 2402, 4002});
T_Click pressure(PIN_TANK_CS_TCLICK,
                 RT_Click_Calibration{4.16, 13.64, 834, 2729});
T_Click neb_pressure(PIN_NEB_CS_TCLICK,
                     RT_Click_Calibration{4.17, 13.65, 834, 2729});

// Define default T Click values
const float max_mA = 20.0;
const float min_mA_valve = 12.0;
const float min_mA_pres_reg = 3.9;
const float default_valve = 12.0;   // mA
const float default_pressure = 4.0; // mA

// ============================================================================
// LED CONFIGURATION
// ============================================================================
// DotStar RGB LED (using board's built-in DotStar on pins 8 and 6)
Adafruit_DotStar led(1, PIN_DOTSTAR_DATA, PIN_DOTSTAR_CLK, DOTSTAR_BGR);

// LED color definitions (avoiding pure red for laser goggle compatibility)
// Colors use BGR format: Blue, Green, Red
const uint32_t COLOR_IDLE = 0x001000;       // Dim green - system ready
const uint32_t COLOR_VALVE_OPEN = 0x00FF00; // Bright green - valve active
const uint32_t COLOR_ERROR = 0xFF4000;      // Orange - error state
const uint32_t COLOR_READING = 0xFF0040;    // Cyan - taking measurement
const uint32_t COLOR_LASER = 0x100000;      // Dim blue - started detection
const uint32_t COLOR_DROPLET = 0xFF0000;    // Bright blue - droplet detected
const uint32_t COLOR_WAITING = 0x400040;   // Purple - waiting for valve opening
const uint32_t COLOR_RECEIVING = 0x100000; // Dim red - receiving flow curve
const uint32_t COLOR_EXECUTING =
    0xFF0000;                        // Bright red - executing loaded flow curve
const uint32_t COLOR_OFF = 0x000000; // Off

// ============================================================================
// LED HELPER FUNCTION
// ============================================================================
void setLedColor(uint32_t color) {
  // Set the DotStar LED to a specific color
  led.setPixelColor(0, color);
  led.show();
}

void beginRunLog() {
  // Start a fresh per-run log and ignore any earlier housekeeping events.
  currentCount = 0;
  runLogActive = true;
  runLogTriggerUs = micros();
  runLogTriggerSeen = false;
}

void markRunTrigger() {
  // Keep the first trigger timestamp as the time origin for this run log.
  if (!runLogActive || runLogTriggerSeen) {
    return;
  }

  runLogTriggerUs = micros();
  runLogTriggerSeen = true;
}

void endRunLog() { runLogActive = false; }
// ============================================================================
// FUNCTION TO STORE EXECUTION EVENTS IN RAM
// ============================================================================
void recordEvent(int8_t v1, float f, float v2, float press) {
  // Only record events that belong to an actively executing flow-curve run.
  if (!runLogActive) {
    return;
  }

  // Append a log entry if there is space
  if (currentCount < MAX_RECORDS) {
    logs[currentCount] = {micros(), v1, f, v2, press};
    currentCount++;
  }
}

float pressureBarToCurrent(float bar, const PressureCalibration &calibration) {
  return (bar - calibration.set_bar_offset) / calibration.set_bar_per_mA;
}

float pressureCurrentToBar(float current_mA,
                           const PressureCalibration &calibration) {
  return calibration.read_bar_per_mA * current_mA + calibration.read_bar_offset;
}

float calculateCurrent(float flow_rate_lps, float tank_pressure_bar) {
  // Function to convert a desired flow rate at a given tank pressure to the
  // corresponding current for the proportional valve

  // First convert flow rate to flat flow rate (because the fit was done under
  // the assumption that the velocity profile is constant in the vertical
  // direction)
  flow_rate_lps =
      (-FRPTC_b + sqrtf(FRPTC_b * FRPTC_b + 4 * FRPTC_a * flow_rate_lps)) /
      (2 * FRPTC_a);

  // Clamp negative or zero flow to minimum current
  if (flow_rate_lps < 0.1) {
    return min_mA_valve;
  }

  // Calculate maximum flow rate at the given tank pressure
  const float max_flow_rate_lps =
      FRPTC_A * powf(tank_pressure_bar, FRPTC_B) + FRPTC_C;

  // Clamp excessive flow to maximum current
  if (flow_rate_lps > max_flow_rate_lps) {
    return max_mA;
  }

  // Calculate current using the Hill function model
  float current_mA =
      FRPTC_Ic +
      FRPTC_K * powf(flow_rate_lps / (max_flow_rate_lps - flow_rate_lps),
                     1.0f / FRPTC_n);

  // Clamp current to minimum and maximum values
  if (current_mA > max_mA)
    return max_mA;
  if (current_mA < min_mA_valve)
    return min_mA_valve;
  return current_mA;
}

// ============================================================================
// FUNCTION TO STORE DATA TO FLASH INSTEAD OF RAM
// ============================================================================
void savePersistentState() {
  // Store selected settings so they survive power cycles
  if (fatfs.exists(STATE_FILE)) {
    fatfs.remove(STATE_FILE);
  }

  File file = fatfs.open(STATE_FILE, FILE_WRITE);
  if (!file) {
    DEBUG_PRINTLN("Error opening state file for writing!");
    return;
  }

  // Only persist pressure when it is known to be valid
  if (pressureInitializedFromFlash) {
    file.printf("lastPressure_bar=%.3f\n", lastPressure_bar);
  }
  if (waitInitializedFromFlash) {
    file.printf("preTriggerDelay_us=%lu\n",
                static_cast<unsigned long>(pre_trigger_delay_us));
  }
  file.close();
}

void loadPersistentState() {
  // Restore settings if the state file exists
  pressureInitializedFromFlash = false;
  waitInitializedFromFlash = false;
  lastPressure_bar = 0.0f;
  if (!fatfs.exists(STATE_FILE)) {
    return;
  }

  File file = fatfs.open(STATE_FILE, FILE_READ);
  if (!file) {
    DEBUG_PRINTLN("Error opening state file for reading!");
    return;
  }

  char line[64];
  while (file.available()) {
    size_t len = file.readBytesUntil('\n', line, sizeof(line) - 1);
    line[len] = '\0';

    // Parse known keys line-by-line (avoid sscanf float parsing)
    const char *pressureKey = "lastPressure_bar=";
    if (strncmp(line, pressureKey, strlen(pressureKey)) == 0) {
      const char *value = line + strlen(pressureKey);
      lastPressure_bar = atof(value);
      float current =
          pressureBarToCurrent(lastPressure_bar, TANK_PRESS_CALIBRATION);
      // Validate range before applying
      if (current >= min_mA_pres_reg && current <= max_mA) {
        pressureInitializedFromFlash = true;
      }
      continue;
    }

    const char *waitKey = "preTriggerDelay_us=";
    if (strncmp(line, waitKey, strlen(waitKey)) == 0) {
      const char *value = line + strlen(waitKey);
      unsigned long delayValue = strtoul(value, nullptr, 10);
      pre_trigger_delay_us = static_cast<uint32_t>(delayValue);
      waitInitializedFromFlash = true;
    }
  }
  file.close();
}

// ============================================================================
// FLOW CURVE DATASET PERSISTENCE (FLASH)
// ============================================================================
struct __attribute__((__packed__)) DatasetHeader {
  uint32_t magic;
  uint32_t count;
  uint32_t duration_ms;
  uint8_t format_version;
};

struct __attribute__((__packed__)) DatasetRow {
  uint32_t time_ms;
  float req_flow_lps;
  uint8_t enable;
  uint8_t trigger;
};

const uint32_t DATASET_MAGIC = 0x54434D46; // "TCMF"
// Bump when DatasetHeader/DatasetRow layout changes.
// Version 2 adds the trigger column to each row, v3 switches to use flow rate
// instead of current
const uint8_t DATASET_FORMAT_VERSION = 3;

bool saveDatasetToFlash() {
  if (dataIndex <= 0) {
    return false;
  }

  if (fatfs.exists(DATASET_FILE)) {
    fatfs.remove(DATASET_FILE);
  }

  File file = fatfs.open(DATASET_FILE, FILE_WRITE);
  if (!file) {
    printError("Error opening dataset file for writing!");
    return false;
  }

  DatasetHeader header{DATASET_MAGIC, static_cast<uint32_t>(dataIndex),
                       static_cast<uint32_t>(datasetDuration),
                       DATASET_FORMAT_VERSION};
  if (file.write(reinterpret_cast<const uint8_t *>(&header), sizeof(header)) !=
      sizeof(header)) {
    printError("Error writing dataset header!");
    file.close();
    return false;
  }

  for (int i = 0; i < dataIndex; i++) {
    DatasetRow row{time_array[i], flow_lps_array[i], sol_enable_array[i],
                   trig_enable_array[i]};
    if (file.write(reinterpret_cast<const uint8_t *>(&row), sizeof(row)) !=
        sizeof(row)) {
      printError("Error writing dataset row!");
      file.close();
      return false;
    }
  }

  file.close();
  return true;
}

bool loadDatasetFromFlash() {
  if (!fatfs.exists(DATASET_FILE)) {
    return false;
  }

  File file = fatfs.open(DATASET_FILE, FILE_READ);
  if (!file) {
    printError("Error opening dataset file for reading!");
    return false;
  }

  DatasetHeader header{};
  if (file.read(reinterpret_cast<uint8_t *>(&header), sizeof(header)) !=
      sizeof(header)) {
    printError("Error reading dataset header!");
    file.close();
    return false;
  }

  if (header.count == 0 || header.count > MAX_DATA_LENGTH) {
    printError("Dataset header invalid!");
    file.close();
    return false;
  }

  // Reject datasets that are not ours (magic mismatch) or that were written
  // with a different row/header schema (version mismatch).
  // This prevents mis-parsing stale/corrupt files after protocol changes.
  if (header.magic != DATASET_MAGIC ||
      header.format_version != DATASET_FORMAT_VERSION) {
    printError("Dataset format mismatch! Re-upload flow curve.");
    file.close();
    return false;
  }

  for (uint32_t i = 0; i < header.count; i++) {
    DatasetRow row{};
    if (file.read(reinterpret_cast<uint8_t *>(&row), sizeof(row)) !=
        sizeof(row)) {
      printError("Error reading dataset row!");
      file.close();
      return false;
    }
    time_array[i] = row.time_ms;
    flow_lps_array[i] = row.req_flow_lps;
    sol_enable_array[i] = row.enable;
    trig_enable_array[i] = row.trigger;
  }

  incomingCount = static_cast<int>(header.count);
  dataIndex = static_cast<int>(header.count);
  datasetDuration = static_cast<int>(header.duration_ms);
  file.close();
  return true;
}

bool restorePressureFromFlash() {
  loadPersistentState();
  if (pressureInitializedFromFlash) {
    float current =
        pressureBarToCurrent(lastPressure_bar, TANK_PRESS_CALIBRATION);
    pressure.set_mA(current);
    return true;
  }
  return false;
}

void startRunSession() {
  // Clean up old session files so new runs can overwrite them
  for (uint32_t i = 1; i <= lastSessionCount; i++) {
    char filename[32];
    snprintf(filename, sizeof(filename), "experiment_log_%04lu.csv",
             static_cast<unsigned long>(i));
    if (fatfs.exists(filename)) {
      fatfs.remove(filename);
    }
  }
  // Reset per-session counters and filename tracking
  runCounter = 0;
  lastSavedFilename[0] = '\0';
  lastSessionCount = 0;
  saveRunLogToFlash = true;
  savePersistentState();
}

void saveToFlash() {
  // Advance run index and build the filename for this run
  runCounter++;
  snprintf(lastSavedFilename, sizeof(lastSavedFilename),
           "experiment_log_%04lu.csv", static_cast<unsigned long>(runCounter));
  // Track how many files exist in the current session
  if (runCounter > lastSessionCount) {
    lastSessionCount = runCounter;
  }
  savePersistentState();

  File file = fatfs.open(lastSavedFilename, FILE_WRITE);

  if (file) {
    // Add run metadata and logged data rows
    file.printf("run_nr,%lu\n", static_cast<unsigned long>(runCounter));
    file.printf("protocol_version,%u\n", TCM_PROTOCOL_VERSION);
    file.printf("trigger_t0_us,%lu\n",
                static_cast<unsigned long>(runLogTriggerUs));
    // file.println("us,v1 action,v2 set mA,bar"); // Header
    file.println("time_us,sol_valve_action,req_flow_lps,prop_valve_ma,press_"
                 "bar"); // Header
    for (int i = 0; i < currentCount; i++) {
      file.printf("%lu,%d,%.1f,%.2f,%.2f\n", logs[i].timestamp, logs[i].valve1,
                  logs[i].req_flow, logs[i].valve2, logs[i].pressure);
    }
    file.close();
    Serial.println("SAVED_TO_FLASH");
  } else {
    printError("Unable to open file for writing!");
  }
  endRunLog();
  currentCount = 0; // Reset RAM log count after saving
}

void dumpToSerial() {
  // Stream the latest run file over serial
  if (strlen(lastSavedFilename) == 0) {
    printError("No flow curve dataset saved yet!");
    return;
  }

  if (!fatfs.exists(lastSavedFilename)) {
    printError("Last flow curve dataset file not found in flash!");
    return;
  }

  File file = fatfs.open(lastSavedFilename, FILE_READ);
  if (file) {
    // Announce the file for host parsing
    Serial.print("START_OF_FILE ");
    Serial.println(lastSavedFilename);

    // Print file contents line by line
    while (file.available()) {
      Serial.write(file.read());
    }

    // Announce end of file for host parsing
    Serial.println("END_OF_FILE");
    file.close();
  } else {
    printError("Unable to open file for reading!");
  }
}

// ============================================================================
// INITIALIZATION
// ============================================================================

void setup() {
  // Close the cleaning nozzle valve ("Henry") first of all: a 100 kOhm
  // pull-down keeps it closed during reset/boot, after that we drive it LOW
  pinMode(PIN_NOZZLE, OUTPUT);
  digitalWrite(PIN_NOZZLE, LOW);

  // Basic pin modes and safe default states
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_VALVE, OUTPUT);
  pinMode(PIN_TANK_CS_RCLICK, INPUT);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_LASER, OUTPUT);
  pinMode(PIN_LIGHT, OUTPUT);
  pinMode(PIN_FAN, OUTPUT);
  pinMode(PIN_NEB, OUTPUT);
  pinMode(PIN_PDA, INPUT);

  // Set all outputs to safe initial state (off)
  digitalWrite(PIN_LED, LOW);
  digitalWrite(PIN_VALVE, LOW);
  digitalWrite(PIN_TRIG, LOW);
  digitalWrite(PIN_LASER, LOW);
  digitalWrite(PIN_LIGHT, HIGH);
  analogWrite(PIN_FAN, 127); // TODO: Fan speed initialises in python
  digitalWrite(PIN_NEB, LOW);

  // Initialize T Clicks (proportional valve and pressure regulator)
  valve.begin();
  valve.set_mA(default_valve);

  pressure.begin();
  neb_pressure.begin();
  neb_pressure.set_mA(default_pressure);

  // Initialize DotStar LED
  led.begin();
  led.setBrightness(255); // Set brightness to full
  led.show();             // Initialize all pixels to 'off'

  // Initialize serial communication at 115200 baud
  Serial.begin(115200);
  Serial.setTimeout(10); // Set timeout to 10ms instead of default 1000ms

  // Set ADC resolution for photodetector
  analogReadResolution(12); // 12-bit ADC (0-4095)

  // Initialize pressure sensor
  tank_RClick.begin();
  neb_RClick.begin();

  // Initialize the SHT4x temperature & humidity sensor
  if (!sht4.begin()) {
    printError("Failed to find SHT4x sensor!");
  }

  // Configure SHT4x for high precision, no heater
  sht4.setPrecision(SHT4X_HIGH_PRECISION);
  sht4.setHeater(SHT4X_NO_HEATER);

  // Show idle color to indicate system is ready
  setLedColor(COLOR_IDLE);

  // Initialize flash and filesystem
  if (!flash.begin()) {
    printError("Flash initialization failed!");
  }
  DEBUG_PRINTLN("Flash initialized.");

  // Mount the filesystem
  if (!fatfs.begin(&flash)) {
    DEBUG_PRINTLN("Flash chip could also not be mounted, trying to format...");

    if (!flash.eraseChip()) {
      printError("Failed to erase chip!");
    }

    // Try mounting again
    if (!fatfs.begin(&flash)) {
      printError("Still cannot mount filesystem!");
    }
  }
  DEBUG_PRINTLN("Flash filesystem mounted successfully.");

  // Reset run counters on boot; pressure persists
  runCounter = 0;
  lastSessionCount = 0;
  lastSavedFilename[0] = '\0';
  if (!restorePressureFromFlash()) {
    // Fall back to default only when no persisted value was loaded
    pressure.set_mA(default_pressure);
  }
  // Restore last loaded dataset if available
  if (!loadDatasetFromFlash()) {
    resetDataArrays();
  }
}

// ============================================================================
// VALVE AND SENSOR FUNCTIONS
// ============================================================================

void openSolValve() {
  // Open solenoid valve using direct PORT register access for speed
  // Equivalent to digitalWrite(PIN_VALVE, HIGH);
  PORT->Group[g_APinDescription[PIN_VALVE].ulPort].OUTSET.reg =
      (1 << g_APinDescription[PIN_VALVE].ulPin);

  recordEvent(
      1, -1, -1,
      pressureCurrentToBar(tank_RClick.get_EMA_mA(), TANK_PRESS_CALIBRATION));
  // Log valve open event
}

void trigOut() {
  // Send trigger pulse using direct PORT register access for speed
  // Equivalent to digitalWrite(PIN_TRIG, HIGH);
  PORT->Group[g_APinDescription[PIN_TRIG].ulPort].OUTSET.reg =
      (1 << g_APinDescription[PIN_TRIG].ulPin);
}

void closeSolValve() {
  // Close valve using direct PORT register access for speed
  // Equivalent to digitalWrite(PIN_VALVE, LOW);
  PORT->Group[g_APinDescription[PIN_VALVE].ulPort].OUTCLR.reg =
      (1 << g_APinDescription[PIN_VALVE].ulPin);

  recordEvent(
      0, -1, -1,
      pressureCurrentToBar(tank_RClick.get_EMA_mA(), TANK_PRESS_CALIBRATION));
  // Log valve close event

  DEBUG_PRINTLN("SOLENOID_VALVE_CLOSED"); // Valve closed confirmation (debug
                                          // only for speed)
}

void startLaser() {
  // Turn on laser using direct PORT register access for speed
  // Equivalent to digitalWrite(PIN_LASER, HIGH);
  PORT->Group[g_APinDescription[PIN_LASER].ulPort].OUTSET.reg =
      (1 << g_APinDescription[PIN_LASER].ulPin);

  DEBUG_PRINTLN("LASER_ON");
}

void stopLaser() {
  // Turn off laser using direct PORT register access for speed
  // Equivalent to digitalWrite(PIN_LASER, LOW);
  PORT->Group[g_APinDescription[PIN_LASER].ulPort].OUTCLR.reg =
      (1 << g_APinDescription[PIN_LASER].ulPin);

  DEBUG_PRINTLN("LASER_OFF");
}

void stopTrigger() {
  // Turn off trigger using direct PORT register access for speed
  // Equivalent to digitalWrite(PIN_TRIG, LOW);
  PORT->Group[g_APinDescription[PIN_TRIG].ulPort].OUTCLR.reg =
      (1 << g_APinDescription[PIN_TRIG].ulPin);
}

void flashErrorLed() {
  // Flash orange briefly to indicate error
  for (int i = 0; i < 5; i++) {
    setLedColor(COLOR_ERROR);
    delay(300);
    setLedColor(COLOR_OFF);
    delay(300);
  }
  setLedColor(COLOR_IDLE);
}

void printError(const char *message) {
  // Print error message to serial for debugging
  Serial.print("ERROR: ");
  Serial.println(message);
  flashErrorLed();
}

template <typename T> void printError(const char *message, T value) {
  // Print error message with a variable suffix
  Serial.print("ERROR: ");
  Serial.print(message);
  Serial.print(' ');
  Serial.println(value);
  flashErrorLed();
}

void readPressure() {
  // Read current pressure from R-Click sensor and send over serial
  // Conversion formula: Pressure = 0.6249 * I[mA] - 2.4882
  // where I is the 4-20mA current output
  Serial.print("P");
  Serial.println(
      pressureCurrentToBar(tank_RClick.get_EMA_mA(), TANK_PRESS_CALIBRATION));

  DEBUG_PRINT("R Click bitvalue: ");
  DEBUG_PRINTLN(tank_RClick.get_EMA_bitval());
  DEBUG_PRINT("R Click mA: ");
  DEBUG_PRINTLN(tank_RClick.get_EMA_mA());
}

void readTemperatureHumidity(bool valveOpen) {
  // Read temperature and relative humidity from SHT4x sensor
  setLedColor(COLOR_READING); // Show color during reading
  sensors_event_t humidity, temp;
  sht4.getEvent(&humidity, &temp);

  // Send temperature reading
  Serial.print("T");
  Serial.print(temp.temperature);

  // Send humidity reading
  Serial.print(" H");
  Serial.println(humidity.relative_humidity);

  // Restore LED color based on valve state
  setLedColor(valveOpen ? COLOR_VALVE_OPEN : COLOR_IDLE);
}

float readPhotodetector() {
  // Read photodetector voltage with resistor divider compensation
  int adcValue = analogRead(PIN_PDA);        // 0-4095 (12-bit)
  float voltage = (adcValue / 4095.0) * 3.3; // Convert to voltage
  float signalVoltage = voltage * ((PDA_R1 + PDA_R2) / PDA_R2);

  // DEBUG_PRINTLN(signalVoltage);

  return signalVoltage;
}

void resetDataArrays() {
  // Clear all flow curve dataset buffers and indices
  memset(time_array, 0, sizeof(time_array));
  memset(flow_lps_array, 0, sizeof(flow_lps_array));
  memset(sol_enable_array, 0, sizeof(sol_enable_array));
  memset(trig_enable_array, 0, sizeof(trig_enable_array));
  incomingCount = 0;
  // Keep metadata and execution index in sync with cleared buffers.
  // Prevents stale dataset status after parse failures/clear operations.
  dataIndex = 0;
  sequenceIndex = 0;
  datasetDuration = 0;
}

void clearRunCsvFiles() {
  // Remove experiment CSV files from flash
  const char *logPrefix = "experiment_log_";
  File root = fatfs.open("/");
  if (root) {
    File entry = root.openNextFile();
    while (entry) {
      if (!entry.isDirectory()) {
        char name[64];
        if (entry.getName(name, sizeof(name))) {
          size_t nameLen = strlen(name);
          bool isCsv =
              (nameLen >= 4 && strncmp(name + nameLen - 4, ".csv", 4) == 0);
          bool matchesCurrentPrefix =
              (strncmp(name, logPrefix, strlen(logPrefix)) == 0);
          if (isCsv && matchesCurrentPrefix) {
            entry.close();
            fatfs.remove(name);
          } else {
            entry.close();
          }
        } else {
          entry.close();
        }
      } else {
        entry.close();
      }
      entry = root.openNextFile();
    }
    root.close();
  }
}

void printStoredFilesDebug() {
  DEBUG_PRINTLN("Stored files:");

  File root = fatfs.open("/");
  if (!root) {
    DEBUG_PRINTLN("  <unable to open root>");
    return;
  }

  bool foundFile = false;
  File entry = root.openNextFile();
  while (entry) {
    if (!entry.isDirectory()) {
      char name[64];
      if (entry.getName(name, sizeof(name))) {
        foundFile = true;
        DEBUG_PRINT("  ");
        DEBUG_PRINT(name);
        DEBUG_PRINT(" (");
        DEBUG_PRINT((unsigned long)entry.size());
        DEBUG_PRINTLN(" B)");
      }
    }
    entry.close();
    entry = root.openNextFile();
  }

  if (!foundFile) {
    DEBUG_PRINTLN("  <none>");
  }

  root.close();
}

void clearSessionTracking() {
  // Reset session counters and latest filename tracking
  runCounter = 0;
  lastSessionCount = 0;
  lastSavedFilename[0] = '\0';
  currentCount = 0;
  runLogActive = false;
  runLogTriggerUs = 0;
  runLogTriggerSeen = false;
}

void clearPersistentStateAndDataset() {
  // Remove persisted state and dataset files from flash
  if (fatfs.exists(STATE_FILE)) {
    fatfs.remove(STATE_FILE);
  }
  if (fatfs.exists(DATASET_FILE)) {
    fatfs.remove(DATASET_FILE);
  }

  // Reset in-memory persistence tracking (do not alter live outputs)
  pressureInitializedFromFlash = false;
  waitInitializedFromFlash = false;
  lastPressure_bar = 0.0f;
  resetDataArrays();
}

// ============================================================================
// MAIN LOOP
// ============================================================================

void loop() {
  /*
   * LOOP ROADMAP
   * -------------------------------------------------------------------------
   * 1) Persistent state and local helpers (lambdas)
   * 2) Fast periodic service (trigger timeout, sensor EMA)
   * 3) Mode processors (laser test, droplet detection, delayed run start)
   * 4) Active flow curve execution
   * 5) Serial command dispatch
   */

  // Persistent loop state (retained across iterations)
  enum class LoopMode : uint8_t {
    Idle,
    DropletDetect,
    DelayBeforeRun,
    ExecutingRun,
    LaserTest
  };

  // LoopMode transition guide:
  // - Idle -> DropletDetect: D / D! commands via startDropletDetection(...)
  // - Idle -> DelayBeforeRun: R when pre_trigger_delay_us > 0
  // - Idle -> ExecutingRun: R when pre_trigger_delay_us == 0
  // - Idle -> LaserTest: A 1
  // - DropletDetect -> DelayBeforeRun: droplet detected in D! mode
  // - DropletDetect -> Idle: droplet detected in D mode, PDA fault, or stop
  // - DelayBeforeRun -> ExecutingRun: processDelayedRunStart() after delay
  // - ExecutingRun -> Idle: processDatasetExecution() on run completion
  // - LaserTest -> Idle: A 0 or stopActiveModes(...)
  // - Any mode -> Idle: stopActiveModes(...)

  static LoopMode mode = LoopMode::Idle;
  static bool solValveOpen = false;      // Tracks if valve is currently open
  static bool performingTrigger = false; // Tracks if trigger pulse is active
  static bool suppressRunTriggers = false;
  static bool belowThreshold = false;    // Tracks if signal is below threshold
  static bool detectionBaselineReady =
      false; // True after first valid post-delay sample is captured
  static uint32_t delayedRunStartTime = 0; // When delay waiting started [µs]
  static uint32_t detectionStartTime =
      0; // When laser/detection was started [µs]
  static bool runAfterDropletDetection =
      false; // True: detect then run flow curve
  static bool setPressure =
      pressureInitializedFromFlash; // Tracks if pressure regulator has been set
  static uint32_t laserTestLastPrint = 0; // Last photodiode print time [ms]

  // Cleaning nozzle valve ("Henry") state; a timed burst (H <ms>) closes by
  // itself after nozzleDuration_ms, an untimed opening (H!) waits for H 0 / Q
  static bool nozzleOpen = false;
  static bool nozzleTimed = false;
  static uint32_t nozzleOpenedAt_ms = 0;
  static uint32_t nozzleDuration_ms = 0;

  /* ----------------------------------------------------------------------- */
  /* [HELPER] Arm droplet detection mode                                     */
  /* ----------------------------------------------------------------------- */
  auto startDropletDetection = [&](bool runAfterDetection) -> bool {
    // Responsibility:
    // - Validate prerequisites (dataset + pressure only when runAfterDetection)
    // - Reset run-time actuator state relevant to droplet arming
    // - Set LoopMode::DropletDetect and baseline-tracking flags

    // Validate prerequisites before arming detection
    if (runAfterDetection && dataIndex == 0) {
      printError("Flow curve dataset is empty! Upload first using L command.");
      return false;
    }
    if (runAfterDetection && !setPressure) {
      printError("Pressure regulator not set! Set it first using P command.");
      return false;
    }

    // Ensure clean state before arming detection
    if (solValveOpen) {
      closeSolValve();
      solValveOpen = false;
    }
    valve.set_mA(default_valve);
    sequenceIndex = 0;
    runAfterDropletDetection = runAfterDetection;

    // Turn on laser and start timing for detection
    startLaser();
    setLedColor(COLOR_LASER);
    mode = LoopMode::DropletDetect;
    belowThreshold = false;
    detectionBaselineReady = false;
    detectionStartTime = micros();
    DEBUG_PRINTLN("Detecting droplets (primed to cough)");
    return true;
  };

  /* ----------------------------------------------------------------------- */
  /* [HELPER] Stop/clear all active operation modes                          */
  /* ----------------------------------------------------------------------- */
  auto stopActiveModes = [&](bool setIdleLed = true) {
    // Responsibility:
    // - Bring outputs to safe defaults (trigger low, valve default)
    // - Turn off laser when relevant
    // - Reset mode/counters/edge flags that coordinate loop state machines
    // - Optionally restore idle LED indication

    // Centralized teardown for all active operation modes.
    // Used before mode switches and by emergency/stop commands.

    // Ensure trigger pulse is not left active.
    if (performingTrigger) {
      stopTrigger();
      performingTrigger = false;
    }

    // Turn off LED light
    digitalWrite(PIN_LIGHT, HIGH);

    // Ensure solenoid and proportional valve return to safe defaults.
    if (solValveOpen) {
      closeSolValve();
      solValveOpen = false;
    }
    valve.set_mA(default_valve);

    // Stop any active run/detection/test modes.
    if (mode == LoopMode::DropletDetect || mode == LoopMode::LaserTest) {
      stopLaser();
    }
    mode = LoopMode::Idle;

    // Reset mode-specific control flags/counters.
    sequenceIndex = 0;
    dropletRunsRemaining = 0;
    runAfterDropletDetection = false;
    suppressRunTriggers = false;
    belowThreshold = false;
    detectionBaselineReady = false;

    if (setIdleLed) {
      setLedColor(COLOR_IDLE);
    }

    // The fan and nebuliser are left alone here, because this helper also runs
    // at the start of every cough. Only the Q command resets them.
  };

  /* ----------------------------------------------------------------------- */
  /* [HELPER] Process droplet detection state machine                         */
  /* ----------------------------------------------------------------------- */
  auto processDropletDetection = [&]() -> bool {
    // Responsibility:
    // - Enforce pda_delay dead-time
    // - Detect falling-edge droplet events with baseline initialization
    // - Transition to DelayBeforeRun or re-arm/idle depending on mode/count

    // Returns true when the current loop iteration should exit early
    // (used after hard PDA fault handling).
    if (mode != LoopMode::DropletDetect) {
      return false;
    }

    // Step 1: enforce dead-time after arming/re-arming before reading PDA.
    uint32_t elapsedSinceStart = micros() - detectionStartTime;
    if (elapsedSinceStart < pda_delay) {
      return false;
    }

    // Step 2: acquire the current photodetector voltage.
    float signalVoltage = readPhotodetector();

    // Step 3: fail-safe check. Near-zero voltage means detection is unreliable.
    if (signalVoltage <= PDA_MIN_VALID) {
      printError("PDA signal too low! Check photodetector or laser power.");
      stopLaser();
      mode = LoopMode::Idle;
      belowThreshold = false;
      detectionBaselineReady = false;
      dropletRunsRemaining = 0;
      setLedColor(COLOR_IDLE);
      return true;
    }

    bool signalBelowThreshold = (signalVoltage < PDA_THR);

    // Step 4: initialize edge-tracking baseline once after each arm/re-arm.
    // This prevents immediate retrigger if a droplet is still blocking light.
    if (!detectionBaselineReady) {
      belowThreshold = signalBelowThreshold;
      detectionBaselineReady = true;
      return false;
    }

    // Step 5: detect only a true falling edge (high -> low).
    bool fallingEdgeDetected = (!belowThreshold && signalBelowThreshold);
    if (!fallingEdgeDetected) {
      // Keep edge state synchronized while waiting for next droplet.
      belowThreshold = signalBelowThreshold;
      return false;
    }

    // Step 6: droplet event accepted. Stop laser and publish event.
    belowThreshold = true;
    if (dropletRunsRemaining > 0) {
      dropletRunsRemaining--;
    }

    stopLaser();
    mode = LoopMode::Idle;

    setLedColor(COLOR_DROPLET);
    Serial.println("DROPLET_DETECTED");

    // Step 7: choose post-detection action based on selected mode.
    if (runAfterDropletDetection) {
      // Detect-and-run mode: start pre-run wait timer.
      mode = LoopMode::DelayBeforeRun;
      delayedRunStartTime = micros();
    } else if (dropletRunsRemaining != 0) {
      // Detect-only multi mode: immediately re-arm; pda_delay still applies
      // because processDropletDetection() always waits before sampling.
      if (!startDropletDetection(false)) {
        dropletRunsRemaining = 0;
        setLedColor(COLOR_IDLE);
      }
    } else {
      // Detect-only single/final event: return to idle indication.
      setLedColor(COLOR_IDLE);
    }

    return false;
  };

  /* ----------------------------------------------------------------------- */
  /* [HELPER] Process laser test mode                                        */
  /* ----------------------------------------------------------------------- */
  auto processLaserTest = [&]() {
    if (mode != LoopMode::LaserTest) {
      return;
    }

    uint32_t now_ms = millis();
    if (now_ms - laserTestLastPrint >= 50) {
      float signalVoltage = readPhotodetector();
      Serial.print("A");
      Serial.println(signalVoltage, 3);

      if (signalVoltage <= PDA_THR) {
        Serial.println("LASER_TEST_BELOW_THRESHOLD");
      }

      laserTestLastPrint = now_ms;
    }
  };

  /* ----------------------------------------------------------------------- */
  /* [HELPER] Process delayed flow-curve run start                           */
  /* ----------------------------------------------------------------------- */
  auto processDelayedRunStart = [&]() {
    // Responsibility:
    // - Hold execution in DelayBeforeRun until pre-trigger delay has elapsed
    // - Transition mode to ExecutingRun when delay is complete
    // - Initialize run timing/indices and output state for execution start

    // Wait for configured pre-trigger delay before starting flow curve
    if (mode != LoopMode::DelayBeforeRun) {
      return;
    }

    uint32_t elapsed = micros() - delayedRunStartTime;

    if (elapsed < pre_trigger_delay_us) {
      setLedColor(COLOR_WAITING);
      return;
    }

    mode = LoopMode::ExecutingRun;
    beginRunLog();
    runCallTime = micros();

    // Initialise dataset execution variables
    sequenceIndex = 0;
    solValveOpen = false;
    valve.set_mA(default_valve);
    if (performingTrigger) {
      stopTrigger();
      performingTrigger = false;
    }

    setLedColor(COLOR_EXECUTING);
    Serial.println("EXECUTING_DATASET");
  };

  /* ----------------------------------------------------------------------- */
  /* [HELPER] Process active flow-curve execution                            */
  /* ----------------------------------------------------------------------- */
  auto processDatasetExecution = [&]() -> bool {
    // Responsibility:
    // - Apply due flow-curve points based on elapsed run time
    // - Drive proportional + solenoid valve outputs and trigger pulse state
    // - Finalize run (save + stream logs) and transition back to Idle

    // Returns true when run completion should end this loop iteration.
    if (mode != LoopMode::ExecutingRun) {
      return false;
    }

    // Calculate time since start execution
    uint32_t now = (micros() - runCallTime); // Time since RUN is called [µs]
    uint32_t now_ms = now / 1000;

    // Apply all dataset points that are due
    while (sequenceIndex < dataIndex && now_ms >= time_array[sequenceIndex]) {
      uint8_t enable = sol_enable_array[sequenceIndex];
      uint8_t trigger = trig_enable_array[sequenceIndex];

      // Get tank pressure from R-click
      float tankPressure_bar = pressureCurrentToBar(tank_RClick.get_EMA_mA(),
                                                    TANK_PRESS_CALIBRATION);

      // Convert to current
      float current =
          calculateCurrent(flow_lps_array[sequenceIndex], tankPressure_bar);

      // Proportional valve follows calculated current
      valve.set_mA(current);
      recordEvent(-1, flow_lps_array[sequenceIndex], current, tankPressure_bar);

      // Solenoid enable controls only the solenoid valve state
      if (enable && !solValveOpen) {
        openSolValve();
        solValveOpen = true;
        setLedColor(COLOR_VALVE_OPEN);
      } else if (!enable && solValveOpen) {
        closeSolValve();
        solValveOpen = false;
      }

      // Trigger column controls trigger pulses independently of solenoid state
      if (trigger && !suppressRunTriggers) {
        trigOut();
        markRunTrigger();
        performingTrigger = true;
        tick = micros();
      }

      sequenceIndex++;
    }

    // End condition: dataset duration elapsed AND all points processed
    if (now_ms >= (uint32_t)datasetDuration && sequenceIndex >= dataIndex) {
      valve.set_mA(default_valve);
      if (solValveOpen) {
        closeSolValve();
        solValveOpen = false;
      }

      mode = LoopMode::Idle;
      sequenceIndex = 0;
      setLedColor(COLOR_OFF);
      Serial.println("FINISHED");
      if (saveRunLogToFlash) {
        saveToFlash();
        dumpToSerial();
      } else {
        endRunLog();
        currentCount = 0;
      }
      saveRunLogToFlash = true;
      suppressRunTriggers = false;

      // If in multi-run mode, re-arm detection for the next droplet
      if (dropletRunsRemaining != 0) {
        if (!startDropletDetection(true)) {
          dropletRunsRemaining = 0;
        }
      }
      return true;
    }

    return false;
  };

  // =======================================================================
  // LOOP PHASE 1/4: Fast periodic service
  // =======================================================================

  // Handle trigger pulse timing
  // The trigger pulse is a short signal sent to peripheral devices when the
  // valve opens. It turns off after TRIGGER_WIDTH microseconds.
  if (performingTrigger && (micros() - tick >= TRIGGER_WIDTH)) {
    stopTrigger();
    performingTrigger = false;
  }

  // Close the cleaning nozzle when its timed burst is over
  // (unsigned subtraction keeps this correct when millis() wraps around)
  if (nozzleOpen && nozzleTimed &&
      (millis() - nozzleOpenedAt_ms >= nozzleDuration_ms)) {
    digitalWrite(PIN_NOZZLE, LOW);
    nozzleOpen = false;
    nozzleTimed = false;
    DEBUG_PRINTLN("CLEANING_NOZZLE_BURST_FINISHED");
  }

  // Pressure sensor must be called regularly to maintain exp. moving average
  tank_RClick.poll_EMA();
  neb_RClick.poll_EMA();

  // =======================================================================
  // LOOP PHASE 2/4: Mode processors
  // =======================================================================

  // Laser test mode: keep laser on and stream photodiode voltage
  processLaserTest();

  // Droplet detection monitoring
  if (processDropletDetection()) {
    return;
  }

  // Delayed flow-curve start after droplet detection / R command
  processDelayedRunStart();

  // =======================================================================
  // LOOP PHASE 3/4: Active flow-curve execution
  // =======================================================================

  // Drives the proportional valve, solenoid, and trigger based on the dataset
  if (processDatasetExecution()) {
    return;
  }

  // =======================================================================
  // LOOP PHASE 4/4: Serial command dispatch
  // =======================================================================
  if (sc.available()) {
    // Fetch and decode the latest command line
    char *command =
        sc.getCommand(); // Pointer to memory location of serial buffer contents

    enum class CommandId : uint8_t {
      IdQuery,
      ProtocolVersionQuery,
      DebugToggle,
      StatusQuery,
      Help,
      SetValve,
      SetTankPressure,
      SetNebPressure,
      OpenSolenoid,
      CloseSolenoid,
      CleaningNozzle,
      CleaningNozzleOpen,
      Quit,
      TriggerOnce,
      LaserTestToggle,
      LightToggle,
      FanSpeed,
      NebuliserToggle,
      ReadTankPressure,
      ReadNebPressure,
      ReadTempHumidity,
      WaitSet,
      WaitQuery,
      ClearMemory,
      ClearLogs,
      LoadDataset,
      DatasetStatus,
      Run,
      RunUnlogged,
      RunTriggerless,
      DropletRun,
      DropletDetect,
      Other
    };

    auto classifyCommand = [&](const char *cmd) -> CommandId {
      // Preserve matching precedence for overlapping prefixes
      if (strncmp(cmd, "id?", 3) == 0)
        return CommandId::IdQuery;
      if (strncmp(cmd, "ver?", 4) == 0)
        return CommandId::ProtocolVersionQuery;
      if (strncmp(cmd, "S?", 2) == 0)
        return CommandId::StatusQuery;
      if (strncmp(cmd, "P?", 2) == 0)
        return CommandId::ReadTankPressure;
      if (strncmp(cmd, "M?", 2) == 0)
        return CommandId::ReadNebPressure;
      if (strncmp(cmd, "T?", 2) == 0)
        return CommandId::ReadTempHumidity;
      if (strncmp(cmd, "W?", 2) == 0)
        return CommandId::WaitQuery;
      if (strncmp(cmd, "X!", 2) == 0)
        return CommandId::ClearMemory;
      if (strncmp(cmd, "L?", 2) == 0)
        return CommandId::DatasetStatus;
      if (strncmp(cmd, "D!", 2) == 0)
        return CommandId::DropletRun;
      if (strncmp(cmd, "R*", 2) == 0)
        return CommandId::RunUnlogged;
      if (strncmp(cmd, "R-", 2) == 0)
        return CommandId::RunTriggerless;
      if (strncmp(cmd, "H!", 2) == 0)
        return CommandId::CleaningNozzleOpen;
      if (strncmp(cmd, "B", 1) == 0)
        return CommandId::DebugToggle;
      if (strncmp(cmd, "V", 1) == 0)
        return CommandId::SetValve;
      if (strncmp(cmd, "P", 1) == 0)
        return CommandId::SetTankPressure;
      if (strncmp(cmd, "M", 1) == 0)
        return CommandId::SetNebPressure;
      if (strncmp(cmd, "O", 1) == 0)
        return CommandId::OpenSolenoid;
      if (strncmp(cmd, "C", 1) == 0)
        return CommandId::CloseSolenoid;
      if (strncmp(cmd, "H", 1) == 0)
        return CommandId::CleaningNozzle;
      if (strncmp(cmd, "Q", 1) == 0)
        return CommandId::Quit;
      if (strncmp(cmd, "G", 1) == 0)
        return CommandId::TriggerOnce;
      if (strncmp(cmd, "A", 1) == 0)
        return CommandId::LaserTestToggle;
      if (strncmp(cmd, "I", 1) == 0)
        return CommandId::LightToggle;
      if (strncmp(cmd, "F", 1) == 0)
        return CommandId::FanSpeed;
      if (strncmp(cmd, "N", 1) == 0)
        return CommandId::NebuliserToggle;
      if (strncmp(cmd, "W", 1) == 0)
        return CommandId::WaitSet;
      if (strncmp(cmd, "X", 1) == 0)
        return CommandId::ClearLogs;
      if (strncmp(cmd, "L", 1) == 0)
        return CommandId::LoadDataset;
      if (strncmp(cmd, "R", 1) == 0)
        return CommandId::Run;
      if (strncmp(cmd, "D", 1) == 0)
        return CommandId::DropletDetect;
      if (strncmp(cmd, "?", 1) == 0)
        return CommandId::Help;
      return CommandId::Other;
    };

    auto parseDropletRunCount = [&](const char *cmd, bool runAfterDetection,
                                    int32_t &requestedCount) -> bool {
      // Shared parser for D / D! count semantics:
      // - No explicit number => continuous mode (-1)
      // - Explicit number must be >= 1
      requestedCount = -1;

      // D has 1-char prefix, D! has 2-char prefix
      const size_t prefixLen = runAfterDetection ? 2 : 1;
      if (strlen(cmd) > prefixLen) {
        requestedCount = parseIntInString(cmd, prefixLen);
        if (requestedCount <= 0) {
          if (runAfterDetection) {
            printError("D! count must be >= 1! To run indefinitely, send D! "
                       "without a number.");
          } else {
            printError("D count must be >= 1! To run indefinitely, send D "
                       "without a number.");
          }
          return false;
        }
      }
      return true;
    };

    auto armDropletMode = [&](bool runAfterDetection, int32_t requestedCount,
                              bool resetRunSessionFiles) {
      // Step 1: force a clean mode boundary (resets mode flags and outputs).
      stopActiveModes(false);

      // Step 2: persist requested run count in global control state.
      // -1 => continuous, >0 => finite number of droplet triggers.
      dropletRunsRemaining = requestedCount;

      // Step 3: optionally reset per-session run files/counters for modes
      // that execute and log flow-curve runs (D! variants).
      if (resetRunSessionFiles) {
        startRunSession();
      }

      // Step 4: arm droplet detection state machine.
      if (!startDropletDetection(runAfterDetection)) {
        dropletRunsRemaining = 0;
      } else {
        Serial.println("DROPLET_ARMED");
      }
    };

    CommandId commandId = classifyCommand(command);
    switch (commandId) {
    case CommandId::IdQuery:
      Serial.println("TCM_control");
      break;

    case CommandId::ProtocolVersionQuery:
      Serial.print("PROTO ");
      Serial.println(TCM_PROTOCOL_VERSION);
      break;

    case CommandId::DebugToggle: {
      int enable = parseIntInString(command, 1);
      if (enable != 0 && enable != 1) {
        printError("B expects 0 or 1!");
        return;
      }
      debug_enabled = (enable == 1);
      Serial.println(debug_enabled ? "DEBUG_ON" : "DEBUG_OFF");
      break;
    }

    case CommandId::StatusQuery:
      DEBUG_PRINTLN("\n=== System Status ===");
      DEBUG_PRINT("Solenoid valve: ");
      DEBUG_PRINTLN(solValveOpen ? "OPEN" : "CLOSED");
      DEBUG_PRINT("Cleaning nozzle: ");
      DEBUG_PRINTLN(!nozzleOpen ? "CLOSED" : (nozzleTimed ? "OPEN (TIMED)" : "OPEN"));
      DEBUG_PRINT("Dataset in memory: ");
      DEBUG_PRINTLN((dataIndex == 0) ? "FALSE" : "TRUE");
      DEBUG_PRINT("Executing dataset: ");
      DEBUG_PRINTLN(mode == LoopMode::ExecutingRun ? "TRUE" : "FALSE");
      DEBUG_PRINT("Trigger: ");
      DEBUG_PRINTLN(performingTrigger ? "ACTIVE" : "IDLE");
      DEBUG_PRINT("Droplet detection: ");
      DEBUG_PRINTLN(mode == LoopMode::DropletDetect ? "ACTIVE" : "IDLE");
      if (mode == LoopMode::DropletDetect) {
        DEBUG_PRINT("Photodetector: ");
        DEBUG_PRINT(readPhotodetector());
        DEBUG_PRINTLN(" V");
      }
      DEBUG_PRINT("Wait before RUN: ");
      DEBUG_PRINT(pre_trigger_delay_us);
      DEBUG_PRINTLN(" µs");
      DEBUG_PRINT("Photodiode detection delay: ");
      DEBUG_PRINT(pda_delay);
      DEBUG_PRINTLN(" µs");
      DEBUG_PRINT("Droplet runs remaining: ");
      DEBUG_PRINTLN(dropletRunsRemaining);
      DEBUG_PRINT("Pressure (raw): ");
      DEBUG_PRINT(tank_RClick.get_EMA_mA());
      DEBUG_PRINT("Pressure (bar): ");
      DEBUG_PRINTLN(pressureCurrentToBar(tank_RClick.get_EMA_mA(),
                                         TANK_PRESS_CALIBRATION));
      DEBUG_PRINTLN(" mA");
      DEBUG_PRINT("Uptime: ");
      DEBUG_PRINT(millis() / 1000);
      DEBUG_PRINTLN(" s");
      printStoredFilesDebug();
      break;

    case CommandId::Help:
      // If debug is off, print an error
      if (!debug_enabled) {
        printError("Help menu is only available when debug output is enabled! "
                   "Enable with B 1 command.");
        return;
      }

      DEBUG_PRINTLN("\n=== Available Commands ===");
      DEBUG_PRINTLN("[Connection & Debugging]");
      DEBUG_PRINTLN("id?     - Show device ID for auto serial connection");
      DEBUG_PRINTLN("ver?    - Show protocol version");
      DEBUG_PRINTLN("B <0|1> - Toggle debug output");
      DEBUG_PRINTLN("S?      - Show system status (debug only)");
      DEBUG_PRINTLN("?       - Show the on-device help menu");
      DEBUG_PRINTLN("[Control Hardware]");
      DEBUG_PRINTLN("V <mA>  - Set proportional valve current in mA");
      DEBUG_PRINTLN("P <bar> - Set tank pressure in bar");
      DEBUG_PRINTLN("M <bar> - Set nebuliser pressure in bar");
      DEBUG_PRINTLN("O       - Open solenoid valve");
      DEBUG_PRINTLN("C       - Close solenoid valve");
      DEBUG_PRINTLN("H <ms>  - Open cleaning nozzle (Henry, pin A3) for <ms> "
                    "ms, then close it");
      DEBUG_PRINTLN("H!      - Open cleaning nozzle until H 0 or Q");
      DEBUG_PRINTLN("H 0     - Close cleaning nozzle");
      DEBUG_PRINTLN("I <0..1> - Set light level (pin 13, normalized PWM)");
      DEBUG_PRINTLN("G       - Send one trigger pulse now");
      DEBUG_PRINTLN("A <0|1> - Laser test mode off/on (streams photodiode "
                    "readings when on)");
      DEBUG_PRINTLN("F <val> - Set fan speed (pin A4, normalized PWM)");
      DEBUG_PRINTLN("N <0|1> - Nebuliser off/on (pin A5)");
      DEBUG_PRINTLN("Q       - Quit active modes and return to idle; nebuliser "
                    "off, cleaning nozzle closed, fan to default speed");
      DEBUG_PRINTLN("[Read Out Sensors]");
      DEBUG_PRINTLN("P?      - Read current tank pressure (bar)");
      DEBUG_PRINTLN("M?      - Read current nebuliser pressure (bar)");
      DEBUG_PRINTLN("T?      - Read temperature & humidity");
      DEBUG_PRINTLN("[Configuration]");
      DEBUG_PRINTLN("W <us>  - Set wait before run in microseconds");
      DEBUG_PRINTLN("W?      - Read current wait before run in microseconds");
      DEBUG_PRINTLN("X       - Delete logged CSV files (experiment_log_*.csv)");
      DEBUG_PRINTLN("X!      - X + clear persisted state and dataset");
      DEBUG_PRINTLN("[Flow curve dataset Handling]");
      DEBUG_PRINTLN("L <N> <duration_ms> <csv> - Load flow curve. CSV format: "
                    "<ms0>,<Lps0>,<e0>,<t0>,<ms1>,<Lps1>,<e1>,<t1>,...,<msN>,<"
                    "LpsN>,<eN>,<tN>");
      DEBUG_PRINTLN("         where e=solenoid enable (0/1), t=trigger event "
                    "(0/1), and trigger pulse width is fixed in firmware");
      DEBUG_PRINTLN("L?      - Show loaded flow curve status");
      DEBUG_PRINTLN("[Cough]");
      DEBUG_PRINTLN("R       - Run the loaded flow curve dataset");
      DEBUG_PRINTLN("R*      - Run the loaded flow curve without saving or "
                    "streaming its log");
      DEBUG_PRINTLN("R-      - Run the loaded flow curve without sending out "
                    "trigger pulses");
      DEBUG_PRINTLN("D       - Droplet-detect only (cont.)");
      DEBUG_PRINTLN("D <n>   - Droplet-detect only n times then stop");
      DEBUG_PRINTLN("D!      - Droplet-detect then run flow curve (cont.)");
      DEBUG_PRINTLN("D! <n>  - Droplet-detect then run flow curve n times");
      break;

    case CommandId::WaitSet:
      pre_trigger_delay_us = parseIntInString(command, 1);
      waitInitializedFromFlash = true;
      savePersistentState();
      DEBUG_PRINT("Pre-trigger wait: ");
      DEBUG_PRINT(pre_trigger_delay_us);
      DEBUG_PRINTLN(" µs");
      Serial.print("SET_WAIT ");
      Serial.println(pre_trigger_delay_us);
      break;

    case CommandId::WaitQuery:
      Serial.print("W");
      Serial.println(pre_trigger_delay_us);
      break;

    case CommandId::ClearMemory:
      clearRunCsvFiles();
      clearPersistentStateAndDataset();
      clearSessionTracking();
      Serial.println("MEMORY_CLEARED");
      break;

    case CommandId::ClearLogs:
      clearRunCsvFiles();
      clearSessionTracking();
      Serial.println("LOGS_CLEARED");
      break;

    case CommandId::SetValve: {
      // Command: V <mA>
      float current = parseFloatInString(command, 1);
      if (!current || current < min_mA_valve || current > max_mA) {
        printError("Valve mA input out of range!");
      } else {
        valve.set_mA(current);
        DEBUG_PRINT("Last set bitvalue of proportional valve: ");
        DEBUG_PRINTLN(valve.get_last_set_bitval());
        Serial.print("SET_VALVE ");
        Serial.println(current, 2);
      }
      break;
    }

    case CommandId::SetTankPressure: {
      // Command: P <bar>
      // Step 1: mark pressure as user-configured so runs can proceed.
      if (!setPressure) {
        setPressure = true;
      }

      // Step 2: parse user target and convert to regulator current.
      float bar = parseFloatInString(command, 1);
      float current = pressureBarToCurrent(bar, TANK_PRESS_CALIBRATION);

      // Step 3: validate current range before touching hardware.
      if (!current || current < min_mA_pres_reg || current > max_mA) {
        printError("Pressure input out of range!");
      } else {
        // Step 4: apply output and persist equivalent bar setpoint.
        pressure.set_mA(current);
        lastPressure_bar = bar;
        pressureInitializedFromFlash = true;
        savePersistentState();
        DEBUG_PRINT("Last set bitvalue of pressure regulator: ");
        DEBUG_PRINTLN(pressure.get_last_set_bitval());
        Serial.print("SET_PRESSURE ");
        Serial.println(lastPressure_bar, 2);
      }
      break;
    }

    case CommandId::SetNebPressure: {
      // Command: M <bar>
      float bar = parseFloatInString(command, 1);
      float current = pressureBarToCurrent(bar, NEB_PRESS_CALIBRATION);

      if (!current || current < min_mA_pres_reg || current > max_mA) {
        printError("Nebuliser pressure input out of range!");
      } else {
        neb_pressure.set_mA(current);
        DEBUG_PRINT("Last set bitvalue of pressure regulator: ");
        DEBUG_PRINTLN(neb_pressure.get_last_set_bitval());
        Serial.print("SET_NEB_PRESSURE ");
        Serial.println(bar, 2);
      }
      break;
    }

    case CommandId::OpenSolenoid:
      if (!solValveOpen) {
        openSolValve();
        solValveOpen = true;
      }
      setLedColor(COLOR_VALVE_OPEN);
      Serial.println("SOLENOID_OPENED");
      break;

    case CommandId::CloseSolenoid:
      if (solValveOpen) {
        closeSolValve();
        solValveOpen = false;
      }
      setLedColor(mode == LoopMode::ExecutingRun ? COLOR_EXECUTING
                                                 : COLOR_IDLE);
      Serial.println("SOLENOID_CLOSED");
      break;

    case CommandId::CleaningNozzle: {
      // Command: H <ms> opens the cleaning nozzle ("Henry") for <ms>
      // milliseconds, after which the fast periodic service closes it.
      // H 0 (or a bare H) closes it right away.
      int duration_ms = parseIntInString(command, 1);
      if (duration_ms < 0) {
        printError("H expects a duration >= 0 ms! Use H 0 to close the "
                   "cleaning nozzle, or H! to open it until closed.");
        return;
      }
      if (duration_ms == 0) {
        digitalWrite(PIN_NOZZLE, LOW);
        nozzleOpen = false;
        nozzleTimed = false;
        Serial.println("CLEANING_NOZZLE_CLOSED");
      } else {
        // (Re)start the burst timer, also when the nozzle is already open
        digitalWrite(PIN_NOZZLE, HIGH);
        nozzleOpen = true;
        nozzleTimed = true;
        nozzleOpenedAt_ms = millis();
        nozzleDuration_ms = (uint32_t)duration_ms;
        Serial.print("CLEANING_NOZZLE_OPENED ");
        Serial.println(duration_ms);
      }
      break;
    }

    case CommandId::CleaningNozzleOpen:
      // Command: H! opens the cleaning nozzle until H 0 or Q closes it
      digitalWrite(PIN_NOZZLE, HIGH);
      nozzleOpen = true;
      nozzleTimed = false;
      Serial.println("CLEANING_NOZZLE_OPENED");
      break;

    case CommandId::Quit:
      stopActiveModes(true);

      // Close the cleaning nozzle
      digitalWrite(PIN_NOZZLE, LOW);
      nozzleOpen = false;
      nozzleTimed = false;

      // Nebuliser pressure to zero and nebulisers off
      neb_pressure.set_mA(default_pressure);
      digitalWrite(PIN_NEB, LOW);

      // Set fan back to default speed (in case it was changed during a run)
      analogWrite(PIN_FAN, 127);

      Serial.println("RETURNED_TO_IDLE");
      break;

    case CommandId::TriggerOnce:
      trigOut();
      tick = micros();
      performingTrigger = true;
      Serial.println("TRIGGER_PULSE_SENT");
      break;

    case CommandId::LaserTestToggle: {
      // Step 1: parse desired laser-test state.
      int enable = parseIntInString(command, 1);
      if (enable != 0 && enable != 1) {
        printError("A expects 0 or 1!");
        return;
      }

      bool enableLaser = (enable == 1);
      if (enableLaser && mode != LoopMode::LaserTest) {
        // Step 2a: entering laser-test mode from another mode:
        // - clear all active modes/flags
        // - turn laser on
        // - switch loop mode + reset print ticker
        stopActiveModes(false);
        startLaser();
        setLedColor(COLOR_LASER);
        mode = LoopMode::LaserTest;
        laserTestLastPrint = 0;
        Serial.println("LASER_TEST_ON");
      } else if (!enableLaser && mode == LoopMode::LaserTest) {
        // Step 2b: leaving laser-test mode:
        // - turn laser off
        // - return to idle mode/LED
        stopLaser();
        setLedColor(COLOR_IDLE);
        mode = LoopMode::Idle;
        Serial.println("LASER_TEST_OFF");
      } else {
        // Step 2c: no state change requested; report current state.
        Serial.println(mode == LoopMode::LaserTest ? "LASER_TEST_ON"
                                                   : "LASER_TEST_OFF");
      }
      break;
    }

    case CommandId::FanSpeed: {
      // Command: F <level>
      // level is normalized PWM duty in [0.0, 1.0].
      char *valueStart = command + 1;
      while (*valueStart == ' ') {
        valueStart++;
      }

      if (*valueStart == '\0') {
        printError("F expects a value in [0.0, 1.0]!");
        return;
      }

      char *endPtr = nullptr;
      double normalized = strtod(valueStart, &endPtr);
      while (*endPtr == ' ') {
        endPtr++;
      }

      if (endPtr == valueStart || *endPtr != '\0') {
        printError("F expects a numeric value in [0.0, 1.0]!");
        return;
      }

      if (normalized < 0.0 || normalized > 1.0) {
        printError("Fan speed out of range! Use 0.0 to 1.0.");
        return;
      }

      uint8_t duty = (uint8_t)(normalized * 255.0); // Non-inverted PWM for
      // LED
      analogWrite(PIN_FAN, duty);
      // digitalWrite(PIN_FAN, normalized > 0.0 ? HIGH : LOW);

      Serial.print("SET_FAN ");
      Serial.print((float)normalized, 3);
      Serial.print(" DUTY ");
      Serial.println((int)duty);
      break;
    }

    case CommandId::NebuliserToggle: {
      int enable = parseIntInString(command, 1);
      if (enable != 0 && enable != 1) {
        printError("N expects 0 or 1!");
        return;
      }
      digitalWrite(PIN_NEB, enable == 1 ? HIGH : LOW);
      Serial.println(enable == 1 ? "NEBULISER_ON" : "NEBULISER_OFF");
      break;
    }

    case CommandId::LightToggle: {
      // Command: I <level>
      // level is normalized PWM duty in [0.0, 1.0].
      // Backward compatible: legacy I 0 and I 1 are still valid.
      char *valueStart = command + 1;
      while (*valueStart == ' ') {
        valueStart++;
      }

      if (*valueStart == '\0') {
        printError("I expects a value in [0.0, 1.0]!");
        return;
      }

      char *endPtr = nullptr;
      double normalized = strtod(valueStart, &endPtr);
      while (*endPtr == ' ') {
        endPtr++;
      }

      if (endPtr == valueStart || *endPtr != '\0') {
        printError("I expects a numeric value in [0.0, 1.0]!");
        return;
      }

      if (normalized < 0.0 || normalized > 1.0) {
        printError("Light level out of range! Use 0.0 to 1.0.");
        return;
      }

      uint8_t duty =
          (uint8_t)(255.0 - normalized * 255.0); // Inverted PWM for LED
      analogWrite(PIN_LIGHT, duty);

      Serial.print("SET_LIGHT ");
      Serial.print((float)normalized, 3);
      Serial.print(" DUTY ");
      Serial.println((int)duty);
      break;
    }

    case CommandId::ReadTankPressure:
      readPressure();
      break;

    case CommandId::ReadNebPressure:
      Serial.print("M");
      Serial.println(
          pressureCurrentToBar(neb_RClick.get_EMA_mA(), NEB_PRESS_CALIBRATION));

      DEBUG_PRINT("R Click bitvalue: ");
      DEBUG_PRINTLN(neb_RClick.get_EMA_bitval());
      DEBUG_PRINT("R Click mA: ");
      DEBUG_PRINTLN(neb_RClick.get_EMA_mA());
      break;

    case CommandId::ReadTempHumidity:
      readTemperatureHumidity(solValveOpen);
      break;

    case CommandId::LoadDataset: {
      // Parse incoming dataset. Command: "L <N_datapoints>
      // <Time0>,<Lps0>,<E0>,<T0>,<Time1>,<Lps1>,<E1>,<T1>,...,<TimeN>,<LpsN>,<EN>,<TN>"
      // where E is 0/1 solenoid enable and T is 0/1 trigger event.
      // TODO: Change comments to flow rate

      setLedColor(COLOR_RECEIVING);

      const char *delim = ","; // Serial dataset delimiter

      if (strlen(command) < 3) {
        printError("\"L\" command is not followed by dataset!");
        return;
      }

      // Step 1: parse header metadata (line count + total duration).
      // read dataset length from char 2 until space (_)
      // "L_<length>_<dataset>" and instantialize position to start reading
      // data from in strtok
      char *idx = strtok(command + 2, " ");
      incomingCount = atoi(idx); // Dataset length (int)

      idx = strtok(NULL, " ");
      datasetDuration = atoi(idx); // Dataset duration

      // Check if data length is acceptable
      if (incomingCount > MAX_DATA_LENGTH || incomingCount <= 0) {
        printError("Data length is not allowed: 0 < N <", MAX_DATA_LENGTH);
        resetDataArrays();
        return;
      }

      dataIndex = 0; // Used later to only read valuable data from data arrays

      // Step 2: parse all CSV quadruples into runtime arrays.
      // Parsing rest of the dataset after handshake
      for (int i = 0; i < incomingCount; i++) {

        idx = strtok(NULL, delim); // Get next item from buffer (str_cmd). This
                                   // item is the timestamp
        // If the item is NULL, break
        if (idx == NULL) {
          printError("Token was NULL, breaking CSV parsing. Upload new "
                     "dataset! Error at data index ",
                     dataIndex);
          resetDataArrays();
          break;
        }
        // Convert incoming csv buffer index from string to int and add to time
        // array
        time_array[i] = atoi(idx);

        idx = strtok(NULL,
                     delim); // Get next csv buffer index. This item is the flow
                             // rate value
        // Check again if item is not NULL
        if (idx == NULL) {
          printError("Token was NULL, breaking CSV parsing. Upload new "
                     "dataset! Error at data index",
                     dataIndex);
          resetDataArrays();
          break;
        }
        // Convert incoming csv buffer index from string to float and add to
        // value array
        flow_lps_array[i] = parseFloatInString(idx, 0);

        idx = strtok(NULL, delim); // Get next csv buffer index: enable flag
        if (idx == NULL) {
          printError("Token was NULL, breaking CSV parsing. Upload new "
                     "dataset! Error at data index",
                     dataIndex);
          resetDataArrays();
          break;
        }

        int enableInt = -1;
        if (strcmp(idx, "0") == 0) {
          enableInt = 0;
        } else if (strcmp(idx, "1") == 0) {
          enableInt = 1;
        }
        if (enableInt == -1) {
          printError("Enable flag must be 0 or 1. Upload new dataset! Error at "
                     "data index",
                     dataIndex);
          resetDataArrays();
          break;
        }
        sol_enable_array[i] = (uint8_t)enableInt;

        idx = strtok(NULL, delim); // Get next csv buffer index: trigger flag
        if (idx == NULL) {
          printError("Token was NULL, breaking CSV parsing. Upload new "
                     "dataset! Error at data index",
                     dataIndex);
          resetDataArrays();
          break;
        }

        int triggerInt = -1;
        if (strcmp(idx, "0") == 0) {
          triggerInt = 0;
        } else if (strcmp(idx, "1") == 0) {
          triggerInt = 1;
        }
        if (triggerInt == -1) {
          printError(
              "Trigger flag must be 0 or 1. Upload new dataset! Error at "
              "data index",
              dataIndex);
          resetDataArrays();
          break;
        }
        trig_enable_array[i] = (uint8_t)triggerInt;

        // Debug print whole received dataset
        DEBUG_PRINT("Timestamp: ");
        DEBUG_PRINT(time_array[i]);
        DEBUG_PRINT(", L/s: ");
        DEBUG_PRINT(flow_lps_array[i]);
        DEBUG_PRINT(", enable: ");
        DEBUG_PRINT(sol_enable_array[i]);
        DEBUG_PRINT(", trigger: ");
        DEBUG_PRINTLN(trig_enable_array[i]);

        // Increase working index, used later to only read valuable data from
        // data arrays
        dataIndex++;
      }

      Serial.println("DATASET_RECEIVED");

      // Step 3: persist parsed dataset to flash for reboot recovery.
      if (!saveDatasetToFlash()) {
        DEBUG_PRINTLN("Failed to persist dataset to flash!");
      } else {
        Serial.println("DATASET_SAVED");
      }

      // LED color off when whole dataset is received
      setLedColor(COLOR_OFF);
      break;
    }

    case CommandId::DatasetStatus:
      if (dataIndex == 0) {
        Serial.println("NO_DATASET");
      } else {
        Serial.print("DATASET: ");
        Serial.print(incomingCount);
        Serial.print(" LINES AND ");
        Serial.print(datasetDuration);
        Serial.println(" MS");
      }
      break;

    case CommandId::Run:
    case CommandId::RunUnlogged:
    case CommandId::RunTriggerless: {
      // Start a single run using the loaded dataset
      if (dataIndex == 0) {
        printError("Dataset is empty! Upload first using L command.");
        setLedColor(COLOR_ERROR);
        delay(300);
        setLedColor(COLOR_OFF);
      } else if (!setPressure) {
        printError("Pressure regulator not set! Set it first using P command.");
      } else {
        // Step 1: clear other active modes and reset mode flags/outputs.
        stopActiveModes(false);
        suppressRunTriggers = (commandId == CommandId::RunTriggerless);

        // Step 2: only regular runs start a new persisted log session.
        if (commandId == CommandId::RunUnlogged) {
          saveRunLogToFlash = false;
        } else {
          startRunSession();
        }

        // Step 3: branch run mode based on pre-trigger delay setting.
        if (pre_trigger_delay_us > 0) {
          // Delayed execution path: remember delay start timestamp.
          mode = LoopMode::DelayBeforeRun;
          delayedRunStartTime = micros();
        } else {
          // Immediate execution path: initialize runtime indices/outputs.
          mode = LoopMode::ExecutingRun;
          beginRunLog();
          runCallTime = micros();
          sequenceIndex = 0;
          solValveOpen = false;
          valve.set_mA(default_valve);
          if (performingTrigger) {
            stopTrigger();
            performingTrigger = false;
          }
          setLedColor(COLOR_EXECUTING);
          Serial.println("STARTING_RUN");
        }
      }
      break;
    }

    case CommandId::DropletRun: {
      // Command: D!
      // Arm droplet detection; upon droplet detection wait W delay and run
      // the currently loaded dataset.
      // Optional count: D! <n>. Without a number: run indefinitely.

      int32_t requestedCount = -1;
      if (!parseDropletRunCount(command, true, requestedCount)) {
        return;
      }

      // For D!: reset run-session files/counters because runs will be logged.
      armDropletMode(true, requestedCount, true);
      break;
    }

    case CommandId::DropletDetect: {
      // Command: D
      // Arm droplet detection only (no dataset run).
      // Optional count: D <n>. Without a number: run indefinitely.

      int32_t requestedCount = -1;
      if (!parseDropletRunCount(command, false, requestedCount)) {
        return;
      }

      // For D: no run-session reset needed because this mode does not execute
      // and log the flow-curve by itself.
      armDropletMode(false, requestedCount, false);

      break;
    }

    case CommandId::Other:
      printError("Unknown command:", command);
      break;
    }
  }
}
