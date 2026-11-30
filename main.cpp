#include <Arduino.h>
#include <ld2410.h>

#define RADAR_RX_PIN  18     // ESP32 RX <- sensor TX
#define RADAR_TX_PIN  17     // ESP32 TX -> sensor RX

#define MIN_ENERGY    30     // ignore detections weaker than this (0-100)
#define HOLD_MS       5000   // stay "present" for 5 s after the last valid detection

ld2410 radar;
uint32_t lastPrint = 0;
uint32_t lastValidDetection = 0;
bool present = false;

void setup() {
  Serial.begin(115200);
  uint32_t start = millis();
  while (!Serial && millis() - start < 5000) delay(10);
  delay(500);

  Serial.println("\n=== LD2410C starting ===");

  Serial1.begin(256000, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
  delay(500);

  if (radar.begin(Serial1)) {
    Serial.println("Radar connected");
  } else {
    Serial.println("Radar NOT detected - check wiring and 5V power");
  }
}

void loop() {
  radar.read();  // keep the loop fast, no long delays

  if (millis() - lastPrint < 1000) return;
  lastPrint = millis();

  if (!radar.isConnected()) {
    Serial.println("Radar not responding");
    return;
  }

  // Raw readings, including energy
  bool moving = radar.movingTargetDetected();
  bool still  = radar.stationaryTargetDetected();
  uint16_t movDist = radar.movingTargetDistance();
  uint8_t  movEn   = radar.movingTargetEnergy();
  uint16_t stDist  = radar.stationaryTargetDistance();
  uint8_t  stEn    = radar.stationaryTargetEnergy();

  // Only count detections that are strong enough
  bool movingValid = moving && movEn >= MIN_ENERGY;
  bool stillValid  = still  && stEn  >= MIN_ENERGY;

  if (movingValid || stillValid) {
    lastValidDetection = millis();
  }

  // Presence stays true for HOLD_MS after the last valid detection
  present = (lastValidDetection != 0) && (millis() - lastValidDetection < HOLD_MS);

  Serial.printf("Moving: %s %3u cm (energy %3u) | Stationary: %s %3u cm (energy %3u) | PRESENT: %s\n",
                moving ? "Y" : "N", movDist, movEn,
                still  ? "Y" : "N", stDist,  stEn,
                present ? "YES" : "NO");
}
