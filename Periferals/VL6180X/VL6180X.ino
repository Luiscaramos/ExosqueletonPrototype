
#include <Wire.h>
#include <Adafruit_VL6180X.h>

#define SHDN_1 12
#define SHDN_2 14

#define VL6_DEFAULT_ADDR 0x29

#define REG_ADDR 0x0212
#define MODEL_ID 0x0000

const uint8_t VL6_SHDN[] = {SHDN_1, SHDN_2};
const uint8_t VN = sizeof(VL6_SHDN) / sizeof(VL6_SHDN[0]);

uint8_t VL6_ADDR[VN] = {0};

Adafruit_VL6180X* sensores[VN] = {nullptr};

// Latest valid measurements
uint8_t distance[VN] = {0};
bool validMeasurement[VN] = {false};

// Serial output timing
uint32_t lastPrintTime = 0;


// Function prototypes
uint8_t VL6_Read(uint8_t ADDR, uint16_t REG, uint8_t &data);
uint8_t VL6_Write(uint8_t ADDR, uint16_t REG, uint8_t data);


// ---------------------------------------------------------------------
// SETUP
// ---------------------------------------------------------------------

void setup() {

  Serial.begin(115200);
  delay(5000);

  Wire.begin(21, 22);

  // 1. Turn off all sensors
  for (int i = 0; i < VN; i++) {

    pinMode(VL6_SHDN[i], OUTPUT);
    digitalWrite(VL6_SHDN[i], LOW);
  }

  delay(100);

  // 2. Initialize sensors one by one and assign addresses
  for (int i = 0; i < VN; i++) {

    uint8_t new_addr = 0x30 + i;

    digitalWrite(VL6_SHDN[i], HIGH);
    delay(100);

    uint8_t result = VL6_Write(
      VL6_DEFAULT_ADDR,
      REG_ADDR,
      new_addr
    );

    if (result == 0) {

      Serial.print("Sensor ");
      Serial.print(i + 1);
      Serial.print(" address assigned: 0x");
      Serial.println(new_addr, HEX);

      VL6_ADDR[i] = new_addr;

    } else {

      Serial.print("Sensor ");
      Serial.print(i + 1);
      Serial.print(" address assignment error. Code: ");
      Serial.println(result);

      VL6_ADDR[i] = 0;
    }
  }

  // 3. Verify MODEL_ID and initialize sensors
  for (int i = 0; i < VN; i++) {

    if (VL6_ADDR[i] == 0)
      continue;

    uint8_t model_id = 0;

    uint8_t result = VL6_Read(
      VL6_ADDR[i],
      MODEL_ID,
      model_id
    );

    if (result != 0) {

      Serial.print("Sensor ");
      Serial.print(i + 1);
      Serial.print(" MODEL_ID read error: ");
      Serial.println(result);

      continue;
    }

    Serial.print("Sensor ");
    Serial.print(i + 1);
    Serial.print(" MODEL_ID: 0x");
    Serial.println(model_id, HEX);

    if (model_id != 0xB4) {

      Serial.print("Unexpected MODEL_ID for sensor ");
      Serial.println(i + 1);

      continue;
    }

    Serial.print("Sensor ");
    Serial.print(i + 1);
    Serial.println(" detected correctly");

    sensores[i] = new Adafruit_VL6180X(VL6_ADDR[i]);

    if (sensores[i]->begin()) {

      Serial.print("Sensor ");
      Serial.print(i + 1);
      Serial.println(" Adafruit initialization OK");

      // Start continuous measurements
      sensores[i]->startRangeContinuous(100);

      Serial.print("Sensor ");
      Serial.print(i + 1);
      Serial.println(" continuous ranging started");

    } else {

      Serial.print("Sensor ");
      Serial.print(i + 1);
      Serial.println(" initialization FAILED");

      delete sensores[i];
      sensores[i] = nullptr;
    }
  }

  Serial.println("Sensor initialization completed.");
}


// ---------------------------------------------------------------------
// LOOP
// ---------------------------------------------------------------------

void loop() {

  uint32_t currentTime = millis();

  // 1. Check both sensors for completed measurements
  for (int i = 0; i < VN; i++) {

    if (sensores[i] == nullptr)
      continue;

    if (sensores[i]->isRangeComplete()) {

      uint8_t status = sensores[i]->readRangeStatus();

      uint8_t result = sensores[i]->readRangeResult();

      if (status == 0) {

        // Store the latest valid measurement
        distance[i] = result;
        validMeasurement[i] = true;

      } else {

        // Diagnostic information
        Serial.print("Sensor ");
        Serial.print(i + 1);
        Serial.print(" measurement status error: ");
        Serial.println(status);
      }
    }
  }

  // 2. Print data every 10 ms
  if (currentTime - lastPrintTime >= 10) {

    lastPrintTime = currentTime;

    // Wait until BOTH sensors have produced a valid measurement
    if (validMeasurement[0] && validMeasurement[1]) {

      Serial.print("Sensor_1:");
      Serial.print(distance[0]);

      Serial.print("\tSensor_2:");
      Serial.println(distance[1]);
    }
  }
}


// ---------------------------------------------------------------------
// VL6180X I2C READ
// ---------------------------------------------------------------------

uint8_t VL6_Read(uint8_t ADDR, uint16_t REG, uint8_t &data) {

  Wire.beginTransmission(ADDR);

  Wire.write((uint8_t)(REG >> 8));
  Wire.write((uint8_t)(REG & 0xFF));

  uint8_t error = Wire.endTransmission(false);

  if (error != 0)
    return error;

  if (Wire.requestFrom(ADDR, (uint8_t)1) != 1)
    return 5;

  if (!Wire.available())
    return 5;

  data = Wire.read();

  return 0;
}


// ---------------------------------------------------------------------
// VL6180X I2C WRITE
// ---------------------------------------------------------------------

uint8_t VL6_Write(uint8_t ADDR, uint16_t REG, uint8_t data) {

  Wire.beginTransmission(ADDR);

  Wire.write((uint8_t)(REG >> 8));
  Wire.write((uint8_t)(REG & 0xFF));

  Wire.write(data);

  return Wire.endTransmission();
}
