#include <Arduino.h>

constexpr int fanPin = 4;
constexpr unsigned pwmHz = 1000;
constexpr unsigned resolutionBits = 8;
constexpr uint32_t maxPoweredMs = 750000;
constexpr uint32_t keepaliveMs = 4000;
constexpr uint32_t windowMs = 30000;

unsigned duty = 0;
uint32_t startedAt = 0;
uint32_t lastKeepalive = 0;
bool pwmReady = false;
bool windowed = false;
bool fanOn = false;

void report() {
  Serial.printf("BASELINE_V1,%u,%u,%lu\n", duty, unsigned(pwmReady), (unsigned long)millis());
}

bool writeFan(unsigned command) {
  if (!ledcWrite(fanPin, command * 256 / 100)) {
    ledcDetach(fanPin);
    pinMode(fanPin, OUTPUT);
    digitalWrite(fanPin, LOW);
    pwmReady = false;
    return false;
  }
  return true;
}

void setFan(unsigned next, bool useWindows = false) {
  windowed = useWindows;
  fanOn = next != 0;
  duty = writeFan(useWindows ? 100 : next) ? next : 0;
  startedAt = lastKeepalive = millis();
  report();
}

void setup() {
  pinMode(fanPin, OUTPUT);
  digitalWrite(fanPin, LOW);
  Serial.begin(115200);
  pwmReady = ledcAttach(fanPin, pwmHz, resolutionBits);
  if (pwmReady) setFan(0);
}

void loop() {
  const uint32_t now = millis();
  if (duty && (now - lastKeepalive >= keepaliveMs || now - startedAt >= maxPoweredMs)) {
    setFan(0);
  }
  if (duty && windowed) {
    const bool on = (millis() - startedAt) % windowMs < windowMs * duty / 100;
    if (on != fanOn) {
      fanOn = on;
      if (!writeFan(on ? 100 : 0)) {
        duty = 0;
      }
      Serial.printf("FAN_EDGE,%u,%lu\n", unsigned(duty && fanOn), (unsigned long)millis());
    }
  }

  if (Serial.available()) {
    const int command = Serial.read();
    if (command == '?') {
      report();
    } else if (pwmReady && command == 'S') {
      setFan(0);
    } else if (pwmReady && !duty && (command == 'F' || command == 'H')) {
      setFan(command == 'F' ? 100 : 50);
    } else if (pwmReady && !duty && command >= 129 && command <= 228) {
      setFan(command - 128, true);
    } else if (pwmReady && duty && command == 'K') {
      lastKeepalive = millis();
      report();
    }
  }
  delay(5);
}
