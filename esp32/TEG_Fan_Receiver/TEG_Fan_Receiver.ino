#include <Arduino.h>
#include <BLE.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

namespace {
const BLEUUID serviceUuid("6e400001-b5a3-f393-e0a9-e50e24dcca9e");
const BLEUUID txUuid("6e400003-b5a3-f393-e0a9-e50e24dcca9e");
constexpr char deviceName[] = "TEG_XIAO";
constexpr int fanPin = 4;  // D2 on XIAO ESP32C3.
constexpr bool enableFanOutput = false;
constexpr double setpointC = 27.0;
constexpr double kp = 20.0;  // Duty percent per degree C.
constexpr double ki = 0.2;   // Duty percent per degree C-second.
constexpr double kd = 0.0;   // Duty percent per degree C/second.
constexpr uint32_t pwmFrequencyHz = 1000;
constexpr uint8_t pwmBits = 8;
constexpr uint32_t pwmMax = 1U << pwmBits;  // Full duty in Arduino ESP32 4.0.
constexpr double minimumRunningPct = 50.0;
constexpr uint32_t startupMs = 500;
constexpr uint32_t staleAfterMs = 15000;

struct CsvRow {
  char text[256];
  uint32_t receivedAt;
};

BLEClient client;
QueueHandle_t rows = nullptr;
bool pwmReady = false;
bool haveFreshTemperature = false;
uint32_t lastTemperatureAt = 0;
double lastTemperatureC = 0.0;
double integralPct = 0.0;
double requestedPct = 0.0;
bool starting = false;
uint32_t startedAt = 0;
uint32_t lastPwmDuty = 0;

void serviceFan(uint32_t now) {
  double drivePct = 0.0;
  if (requestedPct > 0.0) {
    starting = starting && now - startedAt < startupMs;
    drivePct = starting ? 100.0 : std::max(requestedPct, minimumRunningPct);
  }

  const uint32_t duty = std::lround(drivePct * pwmMax / 100.0);
  if (duty != lastPwmDuty) {
    if (pwmReady) {
      ledcWrite(fanPin, duty);
    }
    lastPwmDuty = duty;
    Serial.printf("PWM,%lu,%.1f,%s\n", static_cast<unsigned long>(now),
                  drivePct, pwmReady ? "enabled" : "dry-run");
  }
}

void stopFan(uint32_t now) {
  haveFreshTemperature = false;
  integralPct = 0.0;
  requestedPct = 0.0;
  starting = false;
  serviceFan(now);
}

void updateTemperature(double temperatureC, uint32_t receivedAt, uint32_t now) {
  const uint32_t elapsedMs = receivedAt - lastTemperatureAt;
  const double dt = haveFreshTemperature ? elapsedMs / 1000.0 : 0.0;
  const double errorC = temperatureC - setpointC;
  const double p = kp * errorC;
  // The setpoint is constant. Differentiate the measurement to avoid setpoint kick.
  const double d = dt > 0.0 ? kd * (temperatureC - lastTemperatureC) / dt : 0.0;

  // Integrate up to the available headroom. Below the setpoint, let retained
  // cooling demand unwind even if the proportional term has already shut it off.
  const double integralStep = ki * errorC * dt;
  if (integralStep > 0.0) {
    const double headroom = std::max(0.0, 100.0 - p - d - integralPct);
    integralPct = std::min(100.0, integralPct + std::min(integralStep, headroom));
  } else {
    integralPct = std::max(0.0, integralPct + integralStep);
  }

  const double nextPct = std::clamp(p + integralPct + d, 0.0, 100.0);
  if (requestedPct == 0.0 && nextPct > 0.0) {
    starting = true;
    startedAt = now;
  }
  requestedPct = nextPct;
  haveFreshTemperature = true;
  lastTemperatureAt = receivedAt;
  lastTemperatureC = temperatureC;

  Serial.printf("PID,%lu,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n",
                static_cast<unsigned long>(receivedAt), temperatureC, setpointC,
                errorC, p, integralPct, d, requestedPct);
  serviceFan(now);
}

// Fragment state is used only from BLE callbacks.
CsvRow pending{};
size_t fragmentLength = 0;
bool discardRow = false;

void resetFragment() {
  fragmentLength = 0;
  discardRow = false;
}

void onNotification(BLERemoteCharacteristic, const uint8_t* data, size_t size, BLESubscription) {
  for (size_t i = 0; i < size; ++i) {
    const char next = static_cast<char>(data[i]);
    if (next == '\n') {
      if (!discardRow && fragmentLength > 0) {
        pending.text[fragmentLength] = '\0';
        pending.receivedAt = millis();
        if (xQueueSend(rows, &pending, 0) != pdPASS) {
          // Keep the newest rows if serial output falls behind.
          CsvRow oldest;
          xQueueReceive(rows, &oldest, 0);
          xQueueSend(rows, &pending, 0);
        }
      }
      resetFragment();
    } else if (fragmentLength == sizeof(pending.text) - 1) {
      discardRow = true;
    } else if (!discardRow) {
      pending.text[fragmentLength++] = next;
    }
  }
}

bool parseRow(const char* text, double (&fields)[15]) {
  const char* field = text;
  for (size_t i = 0; i < 15; ++i) {
    char* end = nullptr;
    fields[i] = std::strtod(field, &end);
    const char delimiter = (i == 14) ? '\0' : ',';
    if (end == field || *end != delimiter) {
      return false;
    }
    field = end + 1;
  }
  return std::isfinite(fields[0]) && fields[0] >= 0;
}

bool subscribeToSensor() {
  BLEScan scan = BLE.getScan();
  const BLEScan::Results results = scan.startBlocking(2500);
  for (const BLEAdvertisedDevice& device : results) {
    if (device.isAdvertisingService(serviceUuid) && device.getName() == deviceName) {
      if (!client.connect(device)) {
        return false;
      }
      BLERemoteService service = client.getService(serviceUuid);
      BLERemoteCharacteristic tx = service ? service.getCharacteristic(txUuid)
                                           : BLERemoteCharacteristic{};
      if (!tx || !tx.canNotify() || !tx.subscribe(BLESubscription::Notify, onNotification)) {
        Serial.println("# NUS TX subscription failed");
        client.disconnect();
        return false;
      }
      Serial.printf("# Subscribed to TEG_XIAO NUS TX, MTU=%u\n",
                    static_cast<unsigned>(client.getMTU()));
      return true;
    }
  }
  return false;
}
}  // namespace

void setup() {
  pinMode(fanPin, OUTPUT);
  digitalWrite(fanPin, LOW);
  Serial.begin(115200);
  if (enableFanOutput) {
    pwmReady = ledcAttach(fanPin, pwmFrequencyHz, pwmBits);
    if (!pwmReady) {
      Serial.println("# PWM initialization failed");
    }
  }
  Serial.printf("# ESP32C3 temperature PID. Fan GPIO %s.\n",
                pwmReady ? "enabled" : "held low");
  Serial.println("# PID,esp_ms,temperature_C,setpoint_C,error_C,P_pct,I_pct,D_pct,requested_pct");
  Serial.println("# PWM,esp_ms,drive_pct,output_mode");

  rows = xQueueCreate(6, sizeof(CsvRow));
  if (!rows || !BLE.begin("TEG_Fan")) {
    Serial.println("# Receiver initialization failed");
    return;
  }

  BLE.getScan().setActiveScan(true);
  client = BLE.createClient();
  if (client) {
    client.setMTU(247);
    client.onDisconnect([](BLEClient&, const BLEConnInfo&, uint8_t) { resetFragment(); });
  } else {
    Serial.println("# BLE client creation failed");
  }
}

void loop() {
  static bool subscribed = false;
  if (!client) {
    delay(1000);
    return;
  }

  if (!client.isConnected() || !subscribed) {
    if (subscribed) {
      Serial.println("# Sensor disconnected");
    }
    subscribed = false;
    stopFan(millis());
    xQueueReset(rows);
    if (client.isConnected()) {
      delay(50);  // Wait for a failed subscription's disconnect to complete.
      return;
    }
    subscribed = subscribeToSensor();
    if (!subscribed) {
      delay(500);
    }
    return;
  }

  CsvRow row;
  const bool received = xQueueReceive(rows, &row, pdMS_TO_TICKS(50)) == pdPASS;
  const uint32_t now = millis();
  if (!client.isConnected()) {
    stopFan(now);
    return;
  }
  if (haveFreshTemperature && now - lastTemperatureAt >= staleAfterMs) {
    stopFan(now);
  }

  if (received) {
    double fields[15];
    if (parseRow(row.text, fields)) {
      Serial.printf("RX,%lu,%s\n", static_cast<unsigned long>(row.receivedAt), row.text);
      const double temperatureC = fields[9];
      const bool fresh = now - row.receivedAt < staleAfterMs;
      if (fresh && fields[14] == 0 && std::isfinite(temperatureC) &&
          temperatureC >= -40.0 && temperatureC <= 125.0) {
        updateTemperature(temperatureC, row.receivedAt, now);
      } else {
        stopFan(now);
      }
    } else {
      Serial.println("# Dropped malformed CSV row");
      stopFan(now);
    }
  }

  serviceFan(now);
}
