#include <Arduino.h>
#include <BLE.h>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#if __has_include("FanTrialConfig.h")
#include "FanTrialConfig.h"
#endif

#ifndef FAN_TRIAL
#define FAN_TRIAL "pi_kp08_ki008"
#endif
#ifndef FAN_KP
#define FAN_KP 8.0
#endif
#ifndef FAN_KI
#define FAN_KI 0.08
#endif
#ifndef FAN_RUN_MS
#define FAN_RUN_MS 480000
#endif
#ifndef FAN_HOST_KEEPALIVE_MS
#define FAN_HOST_KEEPALIVE_MS 0
#endif

namespace {
const BLEUUID serviceUuid("6e400001-b5a3-f393-e0a9-e50e24dcca9e");
const BLEUUID txUuid("6e400003-b5a3-f393-e0a9-e50e24dcca9e");
constexpr char deviceName[] = "TEG_XIAO";
constexpr int fanPin = 4;  // D2 on XIAO ESP32C3.
constexpr double defaultSetpointC = 32.0;
constexpr double biasPct = 25.0;
constexpr double kp = FAN_KP;
constexpr double ki = FAN_KI;
constexpr uint32_t windowMs = 30000;
constexpr uint32_t runMs = FAN_RUN_MS;
constexpr uint32_t hostKeepaliveMs = FAN_HOST_KEEPALIVE_MS;
constexpr uint32_t staleAfterMs = 15000;
constexpr size_t minWindowSamples = 3;

struct CsvRow {
  char text[256];
  uint32_t receivedAt;
};

BLEClient client;
QueueHandle_t rows = nullptr;
bool haveFreshTemperature = false;
uint32_t lastTemperatureAt = 0;
double lastTemperatureC = 0.0;
bool running = false;
double setpointC = defaultSetpointC;
bool fanOn = false;
uint32_t runStartedAt = 0;
uint32_t lastHostCommandAt = 0;
uint32_t windowStartedAt = 0;
unsigned windowNumber = 0;
uint32_t fanOnMs = 0;
double integralPct = 0.0;
double windowTemperatureSum = 0.0;
size_t windowSamples = 0;

void setFan(bool on, uint32_t now) {
  if (on == fanOn) {
    return;
  }
  digitalWrite(fanPin, on ? HIGH : LOW);
  fanOn = on;
  Serial.printf("FAN,%lu,%u\n", static_cast<unsigned long>(now), on ? 1U : 0U);
}

void finishRun(const char* reason, uint32_t now) {
  setFan(false, now);
  if (running) {
    running = false;
    Serial.printf("END,%lu,%s\n", static_cast<unsigned long>(now), reason);
  }
}

bool temperatureFresh(uint32_t now) {
  return haveFreshTemperature && now - lastTemperatureAt < staleAfterMs;
}

void beginWindow(uint32_t now, double temperatureC, double dt, size_t samples) {
  const double error = temperatureC - setpointC;
  const double p = kp * error;
  const double step = ki * error * dt;
  const double demand = biasPct + p + integralPct;
  // Allow the integral to move back from saturation, and limit further windup.
  if (step > 0.0) {
    integralPct += std::min(step, std::max(0.0, 100.0 - demand));
  } else {
    integralPct += std::max(step, std::min(0.0, -demand));
  }
  integralPct = std::clamp(integralPct, -100.0, 100.0);
  const double duty = std::clamp(biasPct + p + integralPct, 0.0, 100.0);
  fanOnMs = static_cast<uint32_t>(std::lround(windowMs * duty / 100.0));
  windowStartedAt = now;
  windowNumber++;
  windowTemperatureSum = 0.0;
  windowSamples = 0;
  setFan(fanOnMs > 0, now);
  Serial.printf("WINDOW,%lu,%u,%.3f,%.3f,%.3f,%.3f,%.3f,%lu,%u\n",
                static_cast<unsigned long>(now), windowNumber, temperatureC, error,
                p, integralPct, duty, static_cast<unsigned long>(fanOnMs),
                static_cast<unsigned>(samples));
}

void serviceFan(uint32_t now) {
  if (!running) {
    return;
  }
  if (!temperatureFresh(now)) {
    finishRun("stale_temperature", now);
    return;
  }
  if (hostKeepaliveMs && now - lastHostCommandAt >= hostKeepaliveMs) {
    finishRun("host_timeout", now);
    return;
  }
  if (now - runStartedAt >= runMs) {
    finishRun("completed", now);
    return;
  }
  const uint32_t elapsed = now - windowStartedAt;
  if (elapsed >= windowMs) {
    if (windowSamples < minWindowSamples) {
      finishRun("insufficient_samples", now);
      return;
    }
    beginWindow(now, windowTemperatureSum / windowSamples, elapsed / 1000.0, windowSamples);
    return;
  }
  setFan(elapsed < fanOnMs, now);
}

void printConfig() {
  Serial.printf("CONFIG,%s,%.3f,%.3f,0,%.2f,%.1f,%lu,%lu\n",
                FAN_TRIAL, kp, ki, setpointC, biasPct,
                static_cast<unsigned long>(windowMs), static_cast<unsigned long>(runMs));
}

void setTarget(const char* text) {
  if (running) {
    Serial.println("TARGET_REJECT,trial_running");
    return;
  }
  char* end = nullptr;
  const double candidate = std::strtod(text, &end);
  if (end == text || !std::isfinite(candidate) || candidate < -40.0 || candidate > 125.0) {
    Serial.println("TARGET_REJECT,invalid_temperature");
    return;
  }
  while (std::isspace(static_cast<unsigned char>(*end))) {
    ++end;
  }
  if (*end != '\0') {
    Serial.println("TARGET_REJECT,invalid_temperature");
    return;
  }
  setpointC = std::round(candidate * 100.0) / 100.0;
  printConfig();
}

void serviceSerial(uint32_t now) {
  static char targetText[24];
  static size_t targetLength = 0;
  static bool readingTarget = false;
  static bool targetOverflow = false;

  while (Serial.available()) {
    const int command = Serial.read();
    if (command == 'S') {
      readingTarget = false;
      finishRun("operator_stop", now);
    } else if (readingTarget) {
      if (command == '\r' || command == '\n') {
        if (targetOverflow) {
          Serial.println("TARGET_REJECT,invalid_temperature");
        } else {
          targetText[targetLength] = '\0';
          setTarget(targetText);
        }
        readingTarget = false;
      } else if (command <= 0 || targetLength == sizeof(targetText) - 1) {
        targetOverflow = true;
      } else if (!targetOverflow) {
        targetText[targetLength++] = static_cast<char>(command);
      }
    } else if (command == 'T') {
      targetLength = 0;
      targetOverflow = false;
      readingTarget = true;
    } else if (command == '?') {
      printConfig();
    } else if (command == 'K' && running) {
      lastHostCommandAt = now;
    } else if (command == 'F' && !running) {
      if (!client || !client.isConnected() || !temperatureFresh(now)) {
        Serial.println("REJECT,no_fresh_temperature");
        return;
      }
      integralPct = 0.0;
      windowNumber = 0;
      runStartedAt = now;
      lastHostCommandAt = now;
      running = true;
      Serial.printf("START,%lu,%s\n", static_cast<unsigned long>(now), FAN_TRIAL);
      beginWindow(now, lastTemperatureC, 0.0, 0);
    }
  }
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
  Serial.println("# T <degrees C> sets the idle target; F starts a fan trial; S stops it.");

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
  serviceSerial(millis());
  if (!client) {
    delay(1000);
    return;
  }

  if (!client.isConnected() || !subscribed) {
    if (subscribed) {
      Serial.println("# Sensor disconnected");
    }
    subscribed = false;
    haveFreshTemperature = false;
    finishRun("ble_disconnect", millis());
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
    haveFreshTemperature = false;
    finishRun("ble_disconnect", now);
    return;
  }
  serviceFan(now);

  if (received) {
    double fields[15];
    if (parseRow(row.text, fields) && fields[14] == 0 && std::isfinite(fields[9]) &&
        fields[9] >= -40.0 && fields[9] <= 125.0 && now - row.receivedAt < staleAfterMs) {
      lastTemperatureAt = row.receivedAt;
      lastTemperatureC = fields[9];
      haveFreshTemperature = true;
      if (running && row.receivedAt - windowStartedAt <= now - windowStartedAt) {
        windowTemperatureSum += lastTemperatureC;
        windowSamples++;
      }
      Serial.printf("TEMP,%lu,%.3f,%.2f\n",
                    static_cast<unsigned long>(row.receivedAt), fields[0], lastTemperatureC);
    } else {
      haveFreshTemperature = false;
      finishRun("invalid_temperature", now);
    }
  }
}
