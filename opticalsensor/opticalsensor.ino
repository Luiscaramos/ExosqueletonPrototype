#include <Wire.h>
#include <VL6180X.h>

// Shutdown (GPIO0/CE) pins
#define SHDN_1 2
#define SHDN_2 3

// New I2C addresses
#define ADDR_1 0x30
#define ADDR_2 0x31

VL6180X sensor1;
VL6180X sensor2;

void setup() {
  Serial.begin(115200);
  Wire.begin();

  pinMode(SHDN_1, OUTPUT);
  pinMode(SHDN_2, OUTPUT);

  // 1. Hold both sensors in reset
  digitalWrite(SHDN_1, LOW);
  digitalWrite(SHDN_2, LOW);
  delay(10);

  // 2. Wake sensor 1, configure it, move it to a new address
  digitalWrite(SHDN_1, HIGH);
  delay(10);
  sensor1.init();
  sensor1.configureDefault();
  sensor1.setTimeout(500);
  sensor1.setAddress(ADDR_1);

  // 3. Wake sensor 2 (boots at 0x29, which is now free)
  digitalWrite(SHDN_2, HIGH);
  delay(10);
  sensor2.init();
  sensor2.configureDefault();
  sensor2.setTimeout(500);
  sensor2.setAddress(ADDR_2);

  Serial.println(F("Both sensors ready"));
}

void loop() {
  uint8_t range1 = sensor1.readRangeSingleMillimeters();
  bool timeout1 = sensor1.timeoutOccurred();

  uint8_t range2 = sensor2.readRangeSingleMillimeters();
  bool timeout2 = sensor2.timeoutOccurred();

  Serial.print(F("S1: "));
  if (timeout1) Serial.print(F("timeout"));
  else { Serial.print(range1); Serial.print(F(" mm")); }

  Serial.print(F("   |   S2: "));
  if (timeout2) Serial.println(F("timeout"));
  else { Serial.print(range2); Serial.println(F(" mm")); }

  delay(100);
}