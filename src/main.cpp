#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <math.h>

// --- User Settings ---
const char* BLE_DEVICE_NAME = "ESP32-SpeedTracker-1.2";

// fixed passkey, printed on the case
const uint32_t BLE_PASSKEY = 123456;

const float DEFAULT_TARGET_SPEED_KMH = 100.0f;
const float DEFAULT_TARGET_DISTANCE_METERS = 402.336f; // 1/4 mile
const bool DEFAULT_ROLLOUT_ENABLED = false;

// rollout offset
const float ROLLOUT_DISTANCE_METERS = 0.3048f; // 1 foot
const float DISTANCE_GOAL_MARGIN_METERS = 3.0f;

// Arming and launch trigger thresholds.
const float STATIONARY_THRESHOLD_KMH = 2.0f;
const float START_TRIGGER_KMH = 3.0f;
const float ACCEL_START_THRESHOLD = 0.8f; // m/s²

// Run capture and transfer settings.
const uint16_t MAX_TIMING_SECONDS = 60;
const uint8_t RUN_SAMPLE_CHUNK_SIZE = 6;
const uint16_t RUN_BUFFER_TRANSFER_INTERVAL_MS = 35;
const uint16_t PRE_TRIGGER_BUFFER_SECONDS = 1;

// BLE UUIDs
#define SERVICE_UUID        "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHAR_UUID_DATA      "beb5483e-36e1-4688-b7f5-ea07361b26a8"
#define CHAR_UUID_COMMAND   "beb5483f-36e1-4688-b7f5-ea07361b26a8"

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth is not enabled! Please run `make menuconfig` to enable it
#endif

// --- Hardware Configuration ---
#define GPS_SERIAL Serial2
#define GPS_RX_PIN 44
#define GPS_TX_PIN 43

#define STATUS_LED_PIN 48
const uint8_t STATUS_LED_LEVEL = 64; // 0-255

// hold BOOT to remove paired phones
#define PAIRING_RESET_BUTTON_PIN 0
const uint32_t PAIRING_RESET_HOLD_MS = 3000;

const uint32_t GPS_BAUD_RATE = 230400;
// match the GNSS receiver update interval
const uint16_t GNSS_UPDATE_INTERVAL_MS = 40;
const uint32_t GNSS_TIMEOUT_MS = 2000;
const uint32_t GPS_WEEK_MS = 604800000UL;

// --- UBX Protocol Constants ---
#define UBX_SYNC_CHAR_1 0xB5
#define UBX_SYNC_CHAR_2 0x62
#define UBX_CLASS_NAV 0x01
#define UBX_MSG_NAV_PVT 0x07
#define UBX_NAV_PVT_LEN 92

// --- Simple 1D Kalman Filter for Speed ---
class SimpleKalmanFilter {
public:
  void initialize(float initial_speed_ms = 0.0f) {
    estimate_ms = initial_speed_ms;
    covariance = 1.0f;
  }

  void reset(float new_speed_ms) {
    estimate_ms = new_speed_ms;
    covariance = 1.0f;
  }

  void predict(float accel_ms2, float dt_s, bool use_accel) {
    if (dt_s <= 0.0f) {
      return;
    }

    if (use_accel) {
      estimate_ms += accel_ms2 * dt_s;
    }

    float accel_term = fabsf(accel_ms2) * 0.05f;
    covariance += process_noise_per_second * dt_s + accel_term;
  }

  void update(float measurement_ms, float measurement_noise) {
    float r = measurement_noise > 0.0f ? measurement_noise : default_measurement_noise;
    float innovation = measurement_ms - estimate_ms;
    float innovation_cov = covariance + r;
    float kalman_gain = (innovation_cov > 0.0f) ? covariance / innovation_cov : 0.0f;

    estimate_ms += kalman_gain * innovation;
    covariance = (1.0f - kalman_gain) * covariance;
    covariance = max(0.0001f, covariance);
  }

  float getSpeedMs() const { return estimate_ms; }
  float getCovariance() const { return covariance; }

private:
  float estimate_ms = 0.0f;
  float covariance = 1.0f;
  const float process_noise_per_second = 20.0f;
  const float default_measurement_noise = 1.5f;
};

struct SensorData {
  float gps_gnd_speed_ms = 0.0f;
  float gps_vel_down_ms = 0.0f;
  float gps_accuracy_ms = 5.0f;
  bool gps_valid = false;
  uint32_t gnssTimeMs = 0;
  uint32_t mcuReceivedMicros = 0; // time when the NAV-PVT frame is parsed
};

struct FilterOutput {
  float speed_ms = 0.0f;
  float speed_kmh = 0.0f;
  float acceleration = 0.0f;
  float confidence = 0.0f;
  bool stationary = true;
  bool valid = false;
};

SensorData sensorData;
FilterOutput filterOutput;

void armSystem();
void resetSystem();
void stopAndSaveRun();
void setGoalSpeed(float newTarget);
void setGoalDistance(float newDistance);
void setRolloutEnabled(bool enabled);
void sendDataOverBLE();
void sendPendingRunBufferChunk();
void updateSpeedFilter(float dtSec, bool firstMeasurement);
void handlePerformanceMeasurement();
void invalidateGnssMeasurement(const char* reason);
void setStatusLed(uint8_t red, uint8_t green, uint8_t blue);

enum class CommandType : uint8_t {
  ARM,
  RESET,
  STOP,
  GOAL_SPEED,
  GOAL_DISTANCE,
  ROLLOUT,
  PING
};

struct PendingCommand {
  CommandType type;
  float targetSpeedKmh;
  float targetDistanceMeters;
  bool rolloutEnabled;
};

void processPendingCommands();

enum UbxParseState {
  UBX_PARSE_SYNC1, UBX_PARSE_SYNC2, UBX_PARSE_CLASS, UBX_PARSE_ID,
  UBX_PARSE_LEN1, UBX_PARSE_LEN2, UBX_PARSE_PAYLOAD, UBX_PARSE_CK_A, UBX_PARSE_CK_B
};

struct UbxParser {
  UbxParseState state = UBX_PARSE_SYNC1;
  uint8_t msgClass = 0, msgId = 0;
  uint16_t payloadLen = 0, payloadPos = 0;
  uint8_t ckA = 0, ckB = 0;
  uint8_t payload[UBX_NAV_PVT_LEN];
};

struct GpsData {
  uint32_t iTOW = 0;
  uint8_t fixType = 0, numSV = 0;
  bool fixValid = false;
  int32_t lon = 0, lat = 0, hMSL = 0;
  uint32_t hAcc = 0, vAcc = 0, sAcc = 0;
  int32_t velN = 0, velE = 0, velD = 0, gSpeed = 0;
  uint16_t pDOP = 0;
  uint8_t year = 0, month = 0, day = 0, hour = 0, min = 0, sec = 0;
  bool validTime = false, validDate = false, fullyResolved = false;
};

// globals
SimpleKalmanFilter speedFilter;
UbxParser ubxParser;
GpsData gpsData;

// BLE Objects
BLEServer* pServer = NULL;
BLECharacteristic* pDataCharacteristic = NULL;
BLECharacteristic* pCommandCharacteristic = NULL;
QueueHandle_t commandQueue = nullptr;
BLE2902* pDataCccd = NULL;
bool deviceConnected = false;
bool oldDeviceConnected = false;
// data is sent only over an authenticated, encrypted link
volatile bool deviceAuthenticated = false;

void recordTimingSample();

class MyServerCallbacks: public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) {
      deviceConnected = true;
      deviceAuthenticated = false;
      Serial.println("BLE Client Connected");
    };

    void onDisconnect(BLEServer* pServer) {
      deviceConnected = false;
      deviceAuthenticated = false;
      if (pDataCccd != NULL) {
        pDataCccd->setNotifications(false);
      }
      Serial.println("BLE Client Disconnected");
    }
};

// BLE security
class SecurityCallbacks: public BLESecurityCallbacks {
    uint32_t onPassKeyRequest() {
      return BLE_PASSKEY;
    }

    void onPassKeyNotify(uint32_t passKey) {}

    bool onSecurityRequest() {
      return true;
    }

    bool onConfirmPIN(uint32_t pin) {
      // no display for numeric comparison
      return false;
    }

    void onAuthenticationComplete(esp_ble_auth_cmpl_t authResult) {
      if (authResult.success) {
        deviceAuthenticated = true;
        Serial.println("BLE pairing/encryption complete");
      } else {
        deviceAuthenticated = false;
        Serial.printf("BLE authentication failed, reason 0x%x\n", authResult.fail_reason);
        esp_ble_gap_disconnect(authResult.bd_addr);
      }
    }
};

// --- BLE Command Characteristic Callbacks ---
class CommandCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) {
      std::string value = pCharacteristic->getValue();
      
      if (value.length() > 0) {
        String command = String(value.c_str());
        command.trim();
        
        Serial.println("Received command: " + command);

        PendingCommand pendingCommand;
        pendingCommand.targetSpeedKmh = 0.0f;
        pendingCommand.targetDistanceMeters = 0.0f;
        pendingCommand.rolloutEnabled = false;
        bool recognized = false;
        
        if (command == "ARM") {
          pendingCommand.type = CommandType::ARM;
          recognized = true;
        } 
        else if (command == "RESET") {
          pendingCommand.type = CommandType::RESET;
          recognized = true;
        }
        else if (command == "STOP") {
          pendingCommand.type = CommandType::STOP;
          recognized = true;
        }
        else if (command.startsWith("GOAL:SPEED:")) {
          float newSpeed = command.substring(11).toFloat();
          if (newSpeed > 3.0f && newSpeed <= 300.0f) {
            pendingCommand.type = CommandType::GOAL_SPEED;
            pendingCommand.targetSpeedKmh = newSpeed;
            recognized = true;
          } else {
            Serial.println("Invalid speed goal value");
          }
        }
        else if (command.startsWith("GOAL:DIST:")) {
          float newDistance = command.substring(10).toFloat();
          if (newDistance > 0.3048f && newDistance <= 5000.0f) {
            pendingCommand.type = CommandType::GOAL_DISTANCE;
            pendingCommand.targetDistanceMeters = newDistance;
            recognized = true;
          } else {
            Serial.println("Invalid distance goal value");
          }
        }
        else if (command.startsWith("ROLLOUT:")) {
          int enabled = command.substring(8).toInt();
          if (enabled == 0 || enabled == 1) {
            pendingCommand.type = CommandType::ROLLOUT;
            pendingCommand.rolloutEnabled = enabled == 1;
            recognized = true;
          } else {
            Serial.println("Invalid rollout value");
          }
        }
        else if (command == "PING") {
          pendingCommand.type = CommandType::PING;
          recognized = true;
        }

        if (!recognized) {
          return;
        }

        if (commandQueue == nullptr) {
          Serial.println("Command queue unavailable");
          return;
        }

        if (xQueueSend(commandQueue, &pendingCommand, 0) != pdPASS) {
          Serial.println("Command queue full; dropping command");
        }
      }
    }
};

// --- Global State Flags ---
uint32_t lastValidGPS = 0;
bool hasReceivedValidGps = false; // timestamp zero is valid too

// --- Performance Measurement ---
enum class PerformanceTestState : uint8_t { IDLE, ARMED, TIMING, FINISHED };
enum class GoalType : uint8_t { SPEED, DISTANCE };
volatile PerformanceTestState currentState = PerformanceTestState::IDLE;

float targetSpeedKmh = DEFAULT_TARGET_SPEED_KMH;
float targetDistanceMeters = DEFAULT_TARGET_DISTANCE_METERS;
GoalType goalType = GoalType::SPEED;
bool rolloutEnabled = DEFAULT_ROLLOUT_ENABLED;

volatile float currentSpeedKmh = 0.0f;
volatile float maxSpeedKmh = 0.0f;
volatile float distanceMeters = 0.0f;
uint32_t startTimeGnssMs = 0;
uint32_t lastTimingUpdateGnssMs = 0;
uint32_t startTimeMcuMicros = 0; // diagnostic clock, not used for results
volatile float elapsedTimeSec = 0.0f;

struct TimingSample {
  float elapsedTimeSec;
  float speedKmh;
  float distanceMeters;
  float acceleration;
  float confidence;
  float mcuElapsedTimeSec;
  float rawSpeedKmh; // unfiltered NAV-PVT speed
  float velDownMs;   // NAV-PVT down velocity
};

struct PreTriggerSample {
  uint32_t gnssTimeMs;
  uint32_t mcuReceivedMicros;
  float speedMs;
  float speedKmh;
  float acceleration;
  float confidence;
  bool stationary;
  bool valid;
  float rawSpeedKmh;
  float velDownMs;
};

const uint16_t MAX_TIMING_SAMPLES =
    ((MAX_TIMING_SECONDS * 1000UL + GNSS_UPDATE_INTERVAL_MS - 1) / GNSS_UPDATE_INTERVAL_MS) + 2;
const uint16_t PRE_TRIGGER_SAMPLE_COUNT =
    ((PRE_TRIGGER_BUFFER_SECONDS * 1000UL + GNSS_UPDATE_INTERVAL_MS - 1) / GNSS_UPDATE_INTERVAL_MS) + 16;

TimingSample timingBuffer[MAX_TIMING_SAMPLES];
uint16_t timingSampleCount = 0;

PreTriggerSample preTriggerBuffer[PRE_TRIGGER_SAMPLE_COUNT];
uint16_t preTriggerWriteIndex = 0;
uint16_t preTriggerCount = 0;
bool launchOriginWasStationary = false;
const char* runEndReason = "goal";
bool runHas3dFix = true; // false if any epoch since ARM had only a 2D fix

bool pendingBufferTransfer = false;
bool transferSummarySent = false;
uint16_t transferIndex = 0;
uint16_t transferSequence = 0;
unsigned long lastTransferMillis = 0;

// --- Sensor Data ---

double ref_lat = 0, ref_lon = 0;
bool ref_set = false;

// --- Utility Functions ---
void IRAM_ATTR calculateChecksum(uint8_t data, uint8_t &ckA, uint8_t &ckB) {
  ckA += data; ckB += ckA;
}

static inline uint32_t readU32LE(const uint8_t* data) {
  return ((uint32_t)data[0]) |
         ((uint32_t)data[1] << 8) |
         ((uint32_t)data[2] << 16) |
         ((uint32_t)data[3] << 24);
}

static inline int32_t readI32LE(const uint8_t* data) {
  return (int32_t)readU32LE(data);
}

// iTOW wraps weekly; subtract before converting to float to keep precision.
uint32_t gnssTimeDifferenceMs(uint32_t currentMs, uint32_t previousMs) {
  if (currentMs >= previousMs) {
    return currentMs - previousMs;
  }
  return GPS_WEEK_MS - previousMs + currentMs;
}

// convert coordinates to local meters
void gpsToLocal(double lat, double lon, float &x_local, float &y_local) {
  if (!ref_set) {
    ref_lat = lat; ref_lon = lon; ref_set = true;
    x_local = y_local = 0; return;
  }
  const double EARTH_RADIUS = 6378137.0;
  
  double dlat = (lat - ref_lat) * DEG_TO_RAD;
  double dlon = (lon - ref_lon) * DEG_TO_RAD * cos(ref_lat * DEG_TO_RAD);
  
  x_local = dlon * EARTH_RADIUS;
  y_local = dlat * EARTH_RADIUS;
}

bool IRAM_ATTR parseUbxByte(uint8_t data) {
  switch (ubxParser.state) {
    case UBX_PARSE_SYNC1:
      if (data == UBX_SYNC_CHAR_1) ubxParser.state = UBX_PARSE_SYNC2;
      break;
    case UBX_PARSE_SYNC2:
      if (data == UBX_SYNC_CHAR_2) {
        ubxParser.state = UBX_PARSE_CLASS;
        ubxParser.ckA = ubxParser.ckB = 0;
      } else ubxParser.state = UBX_PARSE_SYNC1;
      break;
    case UBX_PARSE_CLASS:
      ubxParser.msgClass = data;
      calculateChecksum(data, ubxParser.ckA, ubxParser.ckB);
      ubxParser.state = UBX_PARSE_ID;
      break;
    case UBX_PARSE_ID:
      ubxParser.msgId = data;
      calculateChecksum(data, ubxParser.ckA, ubxParser.ckB);
      ubxParser.state = UBX_PARSE_LEN1;
      break;
    case UBX_PARSE_LEN1:
      ubxParser.payloadLen = data;
      calculateChecksum(data, ubxParser.ckA, ubxParser.ckB);
      ubxParser.state = UBX_PARSE_LEN2;
      break;
    case UBX_PARSE_LEN2:
      ubxParser.payloadLen |= (data << 8);
      calculateChecksum(data, ubxParser.ckA, ubxParser.ckB);
      ubxParser.payloadPos = 0;
      ubxParser.state = (ubxParser.payloadLen == 0) ? UBX_PARSE_CK_A : UBX_PARSE_PAYLOAD;
      break;
    case UBX_PARSE_PAYLOAD:
      if (ubxParser.payloadPos < sizeof(ubxParser.payload)) {
        ubxParser.payload[ubxParser.payloadPos] = data;
      }
      calculateChecksum(data, ubxParser.ckA, ubxParser.ckB);
      ubxParser.payloadPos++;
      if (ubxParser.payloadPos >= ubxParser.payloadLen) {
        ubxParser.state = UBX_PARSE_CK_A;
      }
      break;
    case UBX_PARSE_CK_A:
      ubxParser.state = UBX_PARSE_SYNC1;
      if (data == ubxParser.ckA) ubxParser.state = UBX_PARSE_CK_B;
      break;
    case UBX_PARSE_CK_B:
      ubxParser.state = UBX_PARSE_SYNC1;
      return (data == ubxParser.ckB);
  }
  return false;
}

void IRAM_ATTR processUbxNavPvt() {
  const uint32_t receivedMicros = micros();
  if (ubxParser.payloadLen != UBX_NAV_PVT_LEN) {
    invalidateGnssMeasurement("Invalid NAV-PVT payload length");
    return;
  }
  
  uint8_t *p = ubxParser.payload;
  
  gpsData.iTOW = readU32LE(p + 0);
  gpsData.validDate = (p[11] & 0x01) != 0;
  gpsData.validTime = (p[11] & 0x02) != 0;
  gpsData.fullyResolved = (p[11] & 0x04) != 0;
  gpsData.fixType = p[20];
  gpsData.fixValid = (p[21] & 0x01) != 0;
  gpsData.numSV = p[23];
  
  gpsData.lon = readI32LE(p + 24);
  gpsData.lat = readI32LE(p + 28);
  gpsData.hMSL = readI32LE(p + 36); // Height above mean sea level in mm
  gpsData.hAcc = readU32LE(p + 40);  // Horizontal accuracy estimate in mm
  gpsData.vAcc = readU32LE(p + 44);  // Vertical accuracy estimate in mm
  
  gpsData.velN = readI32LE(p + 48);  // NED north velocity in mm/s
  gpsData.velE = readI32LE(p + 52);  // NED east velocity in mm/s
  gpsData.velD = readI32LE(p + 56);  // NED down velocity in mm/s
  gpsData.gSpeed = readI32LE(p + 60); // Ground Speed (2-D) in mm/s
  gpsData.sAcc = readU32LE(p + 68);  // Speed accuracy estimate in mm/s
  const bool validFix = gpsData.fixValid && gpsData.fixType >= 2 && gpsData.fixType <= 4;
  // Check UTC validity here; iTOW continuity is checked separately.
  if (!validFix || !gpsData.validDate || !gpsData.validTime || gpsData.iTOW >= GPS_WEEK_MS) {
    invalidateGnssMeasurement("GNSS fix or time is invalid");
    return;
  }

  const bool firstMeasurement = !filterOutput.valid;
  uint32_t intervalMs = GNSS_UPDATE_INTERVAL_MS;
  if (!firstMeasurement) {
    intervalMs = gnssTimeDifferenceMs(gpsData.iTOW, sensorData.gnssTimeMs);
    if (intervalMs == 0) {
      return; // Process each navigation epoch only once.
    }
    if (intervalMs > GNSS_TIMEOUT_MS ||
        (uint32_t)(receivedMicros - lastValidGPS) > GNSS_TIMEOUT_MS * 1000UL) {
      invalidateGnssMeasurement("GNSS time jumped or a measurement gap exceeded 2 seconds");
      return;
    }
  }

  sensorData.gps_valid = true;
  sensorData.gnssTimeMs = gpsData.iTOW;
  sensorData.mcuReceivedMicros = receivedMicros;
  sensorData.gps_gnd_speed_ms = (float)gpsData.gSpeed / 1000.0f;
  sensorData.gps_vel_down_ms = (float)gpsData.velD / 1000.0f;
  float speed_accuracy_ms = max(0.2f, (float)gpsData.sAcc / 1000.0f);
  float horizontal_accuracy_ms = max(0.5f, (float)gpsData.hAcc / 1000.0f);
  // use the more conservative accuracy estimate
  sensorData.gps_accuracy_ms = max(speed_accuracy_ms, horizontal_accuracy_ms * 0.2f);
  lastValidGPS = receivedMicros;
  hasReceivedValidGps = true;

  updateSpeedFilter(intervalMs / 1000.0f, firstMeasurement);
  handlePerformanceMeasurement();
}

void IRAM_ATTR processGpsChar(uint8_t c) {
  if (parseUbxByte(c)) {
    if (ubxParser.msgClass == UBX_CLASS_NAV && ubxParser.msgId == UBX_MSG_NAV_PVT) {
      processUbxNavPvt();
    }
  }
}

void resetTimingBuffer() {
  timingSampleCount = 0;
}

void resetPreTriggerBuffer() {
  preTriggerWriteIndex = 0;
  preTriggerCount = 0;
  launchOriginWasStationary = false;
}

void recordPreTriggerSample() {
  if (!filterOutput.valid) {
    return;
  }

  preTriggerBuffer[preTriggerWriteIndex] = {
    sensorData.gnssTimeMs,
    sensorData.mcuReceivedMicros,
    filterOutput.speed_ms,
    filterOutput.speed_kmh,
    filterOutput.acceleration,
    filterOutput.confidence,
    filterOutput.stationary,
    true,
    sensorData.gps_gnd_speed_ms * 3.6f,
    sensorData.gps_vel_down_ms
  };

  preTriggerWriteIndex = (preTriggerWriteIndex + 1) % PRE_TRIGGER_SAMPLE_COUNT;
  if (preTriggerCount < PRE_TRIGGER_SAMPLE_COUNT) {
    preTriggerCount++;
  }
}

uint16_t preTriggerPhysicalIndex(uint16_t orderedIndex) {
  const uint16_t oldestIndex =
      preTriggerCount == PRE_TRIGGER_SAMPLE_COUNT ? preTriggerWriteIndex : 0;
  return (oldestIndex + orderedIndex) % PRE_TRIGGER_SAMPLE_COUNT;
}

PreTriggerSample preTriggerOrderedSample(uint16_t orderedIndex) {
  return preTriggerBuffer[preTriggerPhysicalIndex(orderedIndex)];
}

uint16_t findLaunchOriginOrderedIndex() {
  if (preTriggerCount == 0) {
    launchOriginWasStationary = false;
    return 0;
  }

  for (int i = (int)preTriggerCount - 1; i >= 0; i--) {
    const PreTriggerSample sample = preTriggerOrderedSample((uint16_t)i);
    if (sample.valid && sample.stationary) {
      launchOriginWasStationary = true;
      return (uint16_t)i;
    }
  }

  launchOriginWasStationary = false;
  return 0;
}

void appendTimingSampleFromPreTrigger(
  const PreTriggerSample &sample,
  float rebasedDistance
) {
  if (!sample.valid || timingSampleCount >= MAX_TIMING_SAMPLES) {
    return;
  }

  timingBuffer[timingSampleCount++] = {
    gnssTimeDifferenceMs(sample.gnssTimeMs, startTimeGnssMs) / 1000.0f,
    sample.speedKmh,
    rebasedDistance,
    sample.acceleration,
    sample.confidence,
    (uint32_t)(sample.mcuReceivedMicros - startTimeMcuMicros) / 1000000.0f,
    sample.rawSpeedKmh,
    sample.velDownMs
  };
}

void startTimingFromPreTriggerBuffer() {
  resetTimingBuffer();

  if (preTriggerCount == 0) {
    startTimeGnssMs = sensorData.gnssTimeMs;
    startTimeMcuMicros = sensorData.mcuReceivedMicros;
    lastTimingUpdateGnssMs = startTimeGnssMs;
    elapsedTimeSec = 0.0f;
    distanceMeters = 0.0f;
    recordTimingSample();
    return;
  }

  const uint16_t originOrderedIndex = findLaunchOriginOrderedIndex();
  PreTriggerSample previous = preTriggerOrderedSample(originOrderedIndex);
  float rebuiltDistance = 0.0f;

  startTimeGnssMs = previous.gnssTimeMs;
  startTimeMcuMicros = previous.mcuReceivedMicros;
  appendTimingSampleFromPreTrigger(previous, rebuiltDistance);

  for (uint16_t i = originOrderedIndex + 1; i < preTriggerCount; i++) {
    const PreTriggerSample current = preTriggerOrderedSample(i);
    if (!current.valid) {
      continue;
    }

    const float dt = gnssTimeDifferenceMs(current.gnssTimeMs, previous.gnssTimeMs) / 1000.0f;
    const float averageSpeedMs = max(0.0f, (previous.speedMs + current.speedMs) * 0.5f);
    rebuiltDistance += averageSpeedMs * dt;
    appendTimingSampleFromPreTrigger(current, rebuiltDistance);
    previous = current;
  }

  elapsedTimeSec = gnssTimeDifferenceMs(sensorData.gnssTimeMs, startTimeGnssMs) / 1000.0f;
  distanceMeters = rebuiltDistance;
  lastTimingUpdateGnssMs = previous.gnssTimeMs;

  if (!launchOriginWasStationary) {
    Serial.println("Launch origin used earliest pre-trigger sample; no stationary sample found");
  }
}

void cancelRunBufferTransfer() {
  pendingBufferTransfer = false;
  transferSummarySent = false;
  transferIndex = 0;
  transferSequence = 0;
  lastTransferMillis = 0;
}

void recordTimingSample() {
  if (!filterOutput.valid || timingSampleCount >= MAX_TIMING_SAMPLES) {
    return;
  }

  timingBuffer[timingSampleCount++] = {
    elapsedTimeSec,
    filterOutput.speed_kmh,
    distanceMeters,
    filterOutput.acceleration,
    filterOutput.confidence,
    (uint32_t)(sensorData.mcuReceivedMicros - startTimeMcuMicros) / 1000000.0f,
    sensorData.gps_gnd_speed_ms * 3.6f,
    sensorData.gps_vel_down_ms
  };
}

void startRunBufferTransfer() {
  if (timingSampleCount == 0) {
    cancelRunBufferTransfer();
    return;
  }

  pendingBufferTransfer = true;
  transferSummarySent = false;
  transferIndex = 0;
  transferSequence = 0;
  lastTransferMillis = 0;
}

float activeDistanceFinishMeters() {
  if (goalType != GoalType::DISTANCE) {
    return targetDistanceMeters;
  }

  // Extra distance accounts for rollout and raw-speed integration differences.
  return targetDistanceMeters + (rolloutEnabled ? ROLLOUT_DISTANCE_METERS : 0.0f) +
         DISTANCE_GOAL_MARGIN_METERS;
}

bool hasReachedGoal() {
  if (goalType == GoalType::DISTANCE) {
    return distanceMeters >= activeDistanceFinishMeters();
  }

  // wait for rollout distance so the app has enough raw samples
  return filterOutput.speed_kmh >= targetSpeedKmh &&
         (!rolloutEnabled || distanceMeters >= ROLLOUT_DISTANCE_METERS);
}

void updateSpeedFilter(float dtSec, bool firstMeasurement) {
  const float previousSpeedMs = speedFilter.getSpeedMs();
  const bool stationary = sensorData.gps_gnd_speed_ms < 0.3f;

  if (firstMeasurement) {
    speedFilter.reset(sensorData.gps_gnd_speed_ms);
  } else {
    speedFilter.predict(0.0f, dtSec, false);
    speedFilter.update(sensorData.gps_gnd_speed_ms, sensorData.gps_accuracy_ms);
  }

  float estimatedSpeedMs = max(0.0f, speedFilter.getSpeedMs());
  if (stationary && estimatedSpeedMs < 0.5f) {
    estimatedSpeedMs = 0.0f;
    speedFilter.reset(0.0f);
  }

  filterOutput.speed_ms = estimatedSpeedMs;
  filterOutput.speed_kmh = estimatedSpeedMs * 3.6f;
  filterOutput.acceleration = firstMeasurement ? 0.0f :
      (estimatedSpeedMs - previousSpeedMs) / dtSec;
  filterOutput.confidence = 1.0f / (1.0f + speedFilter.getCovariance());
  filterOutput.stationary = stationary;
  filterOutput.valid = true;
  currentSpeedKmh = filterOutput.speed_kmh;
}

// --- Performance Measurement ---
void IRAM_ATTR handlePerformanceMeasurement() {
  if (!filterOutput.valid) return;
  
  if (filterOutput.speed_kmh > maxSpeedKmh) {
    maxSpeedKmh = filterOutput.speed_kmh;
  }
  
  // start on speed or confident acceleration
  bool gps_trigger = (gpsData.fixType >= 2) &&
                     ((sensorData.gps_gnd_speed_ms * 3.6f) >= START_TRIGGER_KMH);
  bool accel_trigger = (fabsf(filterOutput.acceleration) >= ACCEL_START_THRESHOLD) &&
                       (filterOutput.confidence > 0.7f) && !filterOutput.stationary;

  // A 2D fix has no vertical velocity for the grade calculation.
  if (gpsData.fixType == 2 && (currentState == PerformanceTestState::ARMED ||
                               currentState == PerformanceTestState::TIMING)) {
    runHas3dFix = false;
  }

  switch (currentState) {
    case PerformanceTestState::IDLE:
      break;
      
    case PerformanceTestState::ARMED:
      if (gps_trigger || accel_trigger) {
        recordPreTriggerSample();
        startTimingFromPreTriggerBuffer();
        cancelRunBufferTransfer();
        currentState = PerformanceTestState::TIMING;
      } else {
        recordPreTriggerSample();
      }
      break;
      
    case PerformanceTestState::TIMING: {
      const uint32_t currentGnssMs = sensorData.gnssTimeMs;
      elapsedTimeSec = gnssTimeDifferenceMs(currentGnssMs, startTimeGnssMs) / 1000.0f;
      
      const float timingDt =
          gnssTimeDifferenceMs(currentGnssMs, lastTimingUpdateGnssMs) / 1000.0f;
      const float previousSpeedMs = timingSampleCount > 0
          ? timingBuffer[timingSampleCount - 1].speedKmh / 3.6f
          : filterOutput.speed_ms;
      distanceMeters += ((previousSpeedMs + filterOutput.speed_ms) * 0.5f * timingDt);
      lastTimingUpdateGnssMs = currentGnssMs;
      recordTimingSample();
      
      if (hasReachedGoal() || elapsedTimeSec >= MAX_TIMING_SECONDS ||
          timingSampleCount >= MAX_TIMING_SAMPLES) {
        runEndReason = hasReachedGoal() ? "goal" : "timeout";
        currentState = PerformanceTestState::FINISHED;
        startRunBufferTransfer();
      }
      break;
    }
    
    case PerformanceTestState::FINISHED:
      break;
  }
}

// --- Control Functions ---
void armSystem() {
  if (currentState == PerformanceTestState::IDLE || currentState == PerformanceTestState::FINISHED) {
    // only arm from a almost stoped
    if (filterOutput.valid && filterOutput.speed_kmh < STATIONARY_THRESHOLD_KMH &&
        (uint32_t)(micros() - lastValidGPS) <= GNSS_TIMEOUT_MS * 1000UL) {
      cancelRunBufferTransfer();
      resetTimingBuffer();
      resetPreTriggerBuffer();
      runHas3dFix = true;
      currentState = PerformanceTestState::ARMED;
      elapsedTimeSec = 0.0f;
      lastTimingUpdateGnssMs = 0;
    }
  }
}

void resetSystem() {
  currentState = PerformanceTestState::IDLE;
  elapsedTimeSec = 0.0f;
  startTimeGnssMs = 0;
  lastTimingUpdateGnssMs = 0;
  startTimeMcuMicros = 0;
  maxSpeedKmh = 0.0f;
  distanceMeters = 0.0f;
  resetTimingBuffer();
  resetPreTriggerBuffer();
  cancelRunBufferTransfer();
}

void stopAndSaveRun() {
  if (currentState != PerformanceTestState::TIMING || timingSampleCount == 0) {
    return;
  }

  // use the last buffered epoch, not the command processing time
  runEndReason = "stop";
  currentState = PerformanceTestState::FINISHED;
  startRunBufferTransfer();
}

void invalidateGnssMeasurement(const char* reason) {
  if (filterOutput.valid) {
    Serial.println(reason);
  }
  sensorData.gps_valid = false;
  filterOutput.valid = false;

  // cancel incomplete runs, but keep finished ones available for transfer
  if (currentState == PerformanceTestState::ARMED ||
      currentState == PerformanceTestState::TIMING) {
    resetSystem();
    Serial.println("Run cancelled: GNSS measurement continuity was lost");
  }
}

void processPendingCommands() {
  if (commandQueue == nullptr) {
    return;
  }

  PendingCommand pendingCommand;
  while (xQueueReceive(commandQueue, &pendingCommand, 0) == pdTRUE) {
    switch (pendingCommand.type) {
      case CommandType::ARM:
        armSystem();
        Serial.println(currentState == PerformanceTestState::ARMED
                           ? "System armed"
                           : "ARM rejected: no valid GNSS fix or vehicle is moving");
        break;
      case CommandType::RESET:
        resetSystem();
        Serial.println("System reset");
        break;
      case CommandType::STOP:
        stopAndSaveRun();
        Serial.println("Run stopped and queued for save");
        break;
      case CommandType::GOAL_SPEED:
        setGoalSpeed(pendingCommand.targetSpeedKmh);
        Serial.println("Speed goal set: " + String(pendingCommand.targetSpeedKmh));
        break;
      case CommandType::GOAL_DISTANCE:
        setGoalDistance(pendingCommand.targetDistanceMeters);
        Serial.println("Distance goal set: " + String(pendingCommand.targetDistanceMeters));
        break;
      case CommandType::ROLLOUT:
        setRolloutEnabled(pendingCommand.rolloutEnabled);
        Serial.println(String("Rollout ") + (pendingCommand.rolloutEnabled ? "enabled" : "disabled"));
        break;
      case CommandType::PING:
        Serial.println("Ping received");
        break;
    }
  }
}

void setGoalSpeed(float newTarget) {
  if (newTarget > START_TRIGGER_KMH && newTarget <= 300.0f) {
    goalType = GoalType::SPEED;
    targetSpeedKmh = newTarget;
    if (currentState != PerformanceTestState::IDLE) resetSystem();
    sendDataOverBLE();
  }
}

void setGoalDistance(float newDistance) {
  if (newDistance > ROLLOUT_DISTANCE_METERS && newDistance <= 5000.0f) {
    goalType = GoalType::DISTANCE;
    targetDistanceMeters = newDistance;
    if (currentState != PerformanceTestState::IDLE) resetSystem();
    sendDataOverBLE();
  }
}

void setRolloutEnabled(bool enabled) {
  rolloutEnabled = enabled;
  if (currentState != PerformanceTestState::IDLE) resetSystem();
  sendDataOverBLE();
}

// --- BLE Communication ---
void sendDataOverBLE() {
  if (!deviceAuthenticated || pDataCharacteristic == NULL) {
    return;
  }
  
  String json = "{";
  json += "\"s\":" + String(filterOutput.speed_kmh, 2);
  json += ",\"t\":" + String(elapsedTimeSec, 3);
  json += ",\"maxSpeed\":" + String(maxSpeedKmh, 2);
  json += ",\"distance\":" + String(distanceMeters, 3);
  json += ",\"st\":\"";
  switch(currentState) {
    case PerformanceTestState::IDLE: json += "IDLE"; break;
    case PerformanceTestState::ARMED: json += "ARMED"; break;
    case PerformanceTestState::TIMING: json += "TIMING"; break;
    case PerformanceTestState::FINISHED: json += "FINISHED"; break;
  }
  json += "\"";
  json += ",\"c\":" + String(filterOutput.confidence, 2);
  json += ",\"ax\":" + String(filterOutput.acceleration, 2);
  json += ",\"targetSpeed\":" + String(targetSpeedKmh, 1);
  json += ",\"goalType\":\"" + String(goalType == GoalType::DISTANCE ? "distance" : "speed") + "\"";
  json += ",\"targetDistance\":" + String(targetDistanceMeters, 3);
  json += ",\"rolloutEnabled\":" + String(rolloutEnabled ? "true" : "false");
  json += ",\"rolloutDistance\":" + String(ROLLOUT_DISTANCE_METERS, 4);
  
  json += ",\"gps_fix\":" + String(gpsData.fixType);
  json += ",\"gps_sats\":" + String(gpsData.numSV);
  json += ",\"gps_lat\":" + String((double)gpsData.lat * 1e-7, 7);
  json += ",\"gps_lon\":" + String((double)gpsData.lon * 1e-7, 7);
  json += ",\"gps_h_acc\":" + String(gpsData.hAcc);
  json += ",\"gps_g_speed\":" + String(gpsData.gSpeed);
  json += ",\"gps_vel_n\":" + String(gpsData.velN);
  json += ",\"gps_vel_e\":" + String(gpsData.velE);
  
  json += ",\"filter_valid\":" + String(filterOutput.valid ? "true" : "false");
  json += ",\"filter_vel_x\":" + String(filterOutput.speed_ms, 2);
  const uint32_t gpsAgeMicros = hasReceivedValidGps ? (uint32_t)(micros() - lastValidGPS) : 0;
  json += ",\"gps_valid\":" + String((sensorData.gps_valid && gpsAgeMicros < 500000UL) ? "true" : "false");
  
  uint32_t gps_timeout_ms = gpsAgeMicros / 1000;
  json += ",\"gps_timeout_ms\":" + String(gps_timeout_ms);
  json += ",\"gps_timeout\":" + String((hasReceivedValidGps && gps_timeout_ms > GNSS_TIMEOUT_MS) ? "true" : "false");
  
  static PerformanceTestState lastReportedState = currentState;
  if (currentState != lastReportedState) {
    json += ",\"st_changed\":true";
    lastReportedState = currentState;
  } else {
    json += ",\"st_changed\":false";
  }
  
  json += "}";
  
  pDataCharacteristic->setValue(json.c_str());
  pDataCharacteristic->notify();
}

void sendPendingRunBufferChunk() {
  if (!pendingBufferTransfer || !deviceAuthenticated || pDataCharacteristic == NULL) {
    return;
  }

  unsigned long nowMillis = millis();
  if (lastTransferMillis != 0 &&
      (nowMillis - lastTransferMillis) < RUN_BUFFER_TRANSFER_INTERVAL_MS) {
    return;
  }

  String json = "{";

  if (!transferSummarySent) {
    json += "\"type\":\"run_summary\"";
    json += ",\"timeSource\":\"gnss_iTOW\"";
    json += ",\"mcuTimeSource\":\"nav_pvt_parsed\"";
    json += ",\"sampleCount\":" + String(timingSampleCount);
    json += ",\"sampleIntervalMs\":" + String(GNSS_UPDATE_INTERVAL_MS);
    json += ",\"totalTime\":" + String(elapsedTimeSec, 3);
    json += ",\"maxSpeed\":" + String(maxSpeedKmh, 2);
    json += ",\"totalDistance\":" + String(distanceMeters, 3);
    json += ",\"targetSpeed\":" + String(targetSpeedKmh, 1);
    json += ",\"goalType\":\"" + String(goalType == GoalType::DISTANCE ? "distance" : "speed") + "\"";
    json += ",\"targetDistance\":" + String(targetDistanceMeters, 3);
    json += ",\"rolloutEnabled\":" + String(rolloutEnabled ? "true" : "false");
    json += ",\"rolloutDistance\":" + String(ROLLOUT_DISTANCE_METERS, 4);
    json += ",\"launchOriginStationary\":" + String(launchOriginWasStationary ? "true" : "false");
    json += ",\"endReason\":\"" + String(runEndReason) + "\"";
    json += ",\"fix3d\":" + String(runHas3dFix ? "true" : "false");
    json += "}";

    transferSummarySent = true;
    lastTransferMillis = nowMillis;
    pDataCharacteristic->setValue(json.c_str());
    pDataCharacteristic->notify();
    return;
  }

  if (transferIndex >= timingSampleCount) {
    cancelRunBufferTransfer();
    return;
  }

  uint16_t chunkStart = transferIndex;
  uint16_t requestedEnd = transferIndex + RUN_SAMPLE_CHUNK_SIZE;
  uint16_t chunkEnd = requestedEnd < timingSampleCount ? requestedEnd : timingSampleCount;

  json += "\"type\":\"run_samples\"";
  json += ",\"seq\":" + String(transferSequence);
  json += ",\"start\":" + String(chunkStart);
  json += ",\"total\":" + String(timingSampleCount);
  json += ",\"samples\":[";

  for (uint16_t i = chunkStart; i < chunkEnd; i++) {
    if (i > chunkStart) {
      json += ",";
    }

    const TimingSample &sample = timingBuffer[i];
    json += "[";
    json += String(sample.elapsedTimeSec, 3);
    json += "," + String(sample.speedKmh, 2);
    json += "," + String(sample.distanceMeters, 3);
    json += "," + String(sample.acceleration, 2);
    json += "," + String(sample.confidence, 2);
    // ESP elapsed seconds for latency diagnostics
    json += "," + String(sample.mcuElapsedTimeSec, 6);
    // raw speed avoids filter lag at the finish
    json += "," + String(sample.rawSpeedKmh, 2);
    // down velocity for the elevation check
    json += "," + String(sample.velDownMs, 3);
    json += "]";
  }

  json += "]}";

  transferIndex = chunkEnd;
  transferSequence++;
  lastTransferMillis = nowMillis;

  pDataCharacteristic->setValue(json.c_str());
  pDataCharacteristic->notify();
}

// --- BLE Bond Management ---
void removeAllBondedDevices() {
  int bondCount = esp_ble_get_bond_device_num();
  if (bondCount > 0) {
    esp_ble_bond_dev_t *bondList =
        (esp_ble_bond_dev_t *)malloc(sizeof(esp_ble_bond_dev_t) * bondCount);
    if (bondList != NULL) {
      esp_ble_get_bond_device_list(&bondCount, bondList);
      for (int i = 0; i < bondCount; i++) {
        esp_ble_remove_bond_device(bondList[i].bd_addr);
      }
      free(bondList);
    }
  }
  Serial.printf("Removed %d bonded device(s)\n", bondCount);
}

void checkPairingResetButton() {
  static uint32_t pressedSince = 0;
  static bool handled = false;

  if (digitalRead(PAIRING_RESET_BUTTON_PIN) == HIGH) {
    pressedSince = 0;
    handled = false;
    return;
  }

  if (pressedSince == 0) {
    pressedSince = millis();
  } else if (!handled && millis() - pressedSince >= PAIRING_RESET_HOLD_MS) {
    handled = true;
    removeAllBondedDevices();
    if (deviceConnected) {
      pServer->disconnect(pServer->getConnId());
    }
    for (int i = 0; i < 5; i++) {
      setStatusLed(STATUS_LED_LEVEL, 0, 0);
      delay(50);
      setStatusLed(0, 0, 0);
      delay(50);
    }
  }
}

// only update the LED when its colour changes
void setStatusLed(uint8_t red, uint8_t green, uint8_t blue) {
  static uint32_t shown = UINT32_MAX;
  const uint32_t colour = (uint32_t)red << 16 | (uint32_t)green << 8 | blue;
  if (colour != shown) {
    shown = colour;
    neopixelWrite(STATUS_LED_PIN, red, green, blue);
  }
}

// blue: no fix, green: ready, yellow: armed, flashing white: timing
void updateStatusLed() {
  const uint8_t on = STATUS_LED_LEVEL;
  if (currentState == PerformanceTestState::ARMED) {
    setStatusLed(on, on, 0);
  } else if (currentState == PerformanceTestState::TIMING) {
    const uint8_t level = (millis() / 100) % 2 ? on : 0;
    setStatusLed(level, level, level);
  } else if (filterOutput.valid &&
             (uint32_t)(micros() - lastValidGPS) <= GNSS_TIMEOUT_MS * 1000UL) {
    setStatusLed(0, on, 0);
  } else {
    setStatusLed(0, 0, on);
  }
}

// --- Main Setup ---
void setup() {
  Serial.begin(115200);

  pinMode(PAIRING_RESET_BUTTON_PIN, INPUT_PULLUP);

  GPS_SERIAL.begin(GPS_BAUD_RATE, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

  speedFilter.initialize(0.0f);

  Serial.println("Initializing BLE...");
  BLEDevice::init(BLE_DEVICE_NAME);

  // setStaticPIN needs auth mode reapplied to enable bonding
  BLEDevice::setSecurityCallbacks(new SecurityCallbacks());
  BLESecurity *pSecurity = new BLESecurity();
  pSecurity->setStaticPIN(BLE_PASSKEY);
  pSecurity->setAuthenticationMode(ESP_LE_AUTH_REQ_SC_MITM_BOND);
  pSecurity->setRespEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
  // reject weaker pairing methods, such as Just Works
  uint8_t onlyAcceptSpecifiedAuth = ESP_BLE_ONLY_ACCEPT_SPECIFIED_AUTH_ENABLE;
  esp_ble_gap_set_security_param(ESP_BLE_SM_ONLY_ACCEPT_SPECIFIED_SEC_AUTH,
                                 &onlyAcceptSpecifiedAuth, sizeof(uint8_t));

  commandQueue = xQueueCreate(8, sizeof(PendingCommand));
  if (commandQueue == nullptr) {
    Serial.println("Failed to create command queue");
  }
  
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());
  
  BLEService *pService = pServer->createService(SERVICE_UUID);
  
  pDataCharacteristic = pService->createCharacteristic(
                      CHAR_UUID_DATA,
                      BLECharacteristic::PROPERTY_READ |
                      BLECharacteristic::PROPERTY_NOTIFY
                    );
  // require an authenticated, encrypted link
  pDataCharacteristic->setAccessPermissions(ESP_GATT_PERM_READ_ENC_MITM);
  pDataCccd = new BLE2902();
  pDataCccd->setAccessPermissions(ESP_GATT_PERM_READ_ENC_MITM | ESP_GATT_PERM_WRITE_ENC_MITM);
  pDataCharacteristic->addDescriptor(pDataCccd);

  pCommandCharacteristic = pService->createCharacteristic(
                      CHAR_UUID_COMMAND,
                      BLECharacteristic::PROPERTY_WRITE
                    );
  pCommandCharacteristic->setAccessPermissions(ESP_GATT_PERM_WRITE_ENC_MITM);
  pCommandCharacteristic->setCallbacks(new CommandCallbacks());
  
  pService->start();
  
  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);  // functions that help with iPhone connections issue
  pAdvertising->setMinPreferred(0x12);
  BLEDevice::startAdvertising();
  
  Serial.println("BLE device started!");
  Serial.print("Device name: ");
  Serial.println(BLE_DEVICE_NAME);
  Serial.println("Waiting for a client connection...");
  
  Serial.println("System initialized - Ready for performance measurement!");
  Serial.println("Commands: ARM, STOP, RESET, GOAL:SPEED:<speed>, GOAL:DIST:<meters>, ROLLOUT:<0|1>");
}

// --- Main Loop ---
void loop() {
  updateStatusLed();

  static unsigned long lastBLEDataSend = 0;

  processPendingCommands();
  checkPairingResetButton();

  if (!deviceConnected && oldDeviceConnected) {
    delay(500); // give the bluetooth stack time to get ready
    pServer->startAdvertising(); // restart advertising
    Serial.println("Start advertising");
    oldDeviceConnected = deviceConnected;
  }
  
  if (deviceConnected && !oldDeviceConnected) {
    oldDeviceConnected = deviceConnected;
  }
  
  while (GPS_SERIAL.available()) {
    processGpsChar(GPS_SERIAL.read());
  }
  
  // detect gaps with ESP time, even if GNSS time stops
  if (sensorData.gps_valid &&
      (uint32_t)(micros() - lastValidGPS) > GNSS_TIMEOUT_MS * 1000UL) {
    invalidateGnssMeasurement("GNSS communication timed out");
  }

  if (deviceAuthenticated) {
    sendPendingRunBufferChunk();
  }

  if ((millis() - lastBLEDataSend) >= 100) {
    if (deviceAuthenticated) {
      sendDataOverBLE();
    }
    lastBLEDataSend = millis();
  }
  
  yield();
}
