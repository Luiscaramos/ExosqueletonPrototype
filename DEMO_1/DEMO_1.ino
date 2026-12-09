// ---------------------------------------------------------------------
// LIBRARIES
// ---------------------------------------------------------------------
#include <Wire.h>
#include <Adafruit_VL6180X.h>

#include "RosHand.h"   // also pulls in secrets.h

// ---------------------------------------------------------------------
// ROS TRANSPORT SELECTION  <-- change this line to switch
// ---------------------------------------------------------------------
//   ROS_WIFI   : micro-ROS over WiFi. Serial stays free for debug prints
//                and for typing the set point in the Serial Monitor.
//   ROS_SERIAL : micro-ROS over the USB cable. Serial belongs to micro-ROS,
//                so debug prints are muted and Serial set point input is off.
//const RosTransport ROS_TRANSPORT = ROS_SERIAL;
const RosTransport ROS_TRANSPORT = ROS_WIFI;

// Debug output: goes to Serial in WiFi mode, is discarded in cable mode
class NullPrint : public Print {
public:
  size_t write(uint8_t) override { return 1; }
  size_t write(const uint8_t*, size_t n) override { return n; }
};
NullPrint nullOut;
Print &DBG = (ROS_TRANSPORT == ROS_SERIAL) ? (Print &)nullOut : (Print &)Serial;

String rxBuffer = "";
int valor = 0;
bool nuevoValor = false;

// ---------------------------------------------------------------------
// SWEEP MODE (automatic back and forth)  <-- adjust here
// ---------------------------------------------------------------------
// BARRIDO = true : set point alternates SP_A_MM <-> SP_B_MM by itself.
//                  When every finger arrives, hold PAUSA_MS, then go to the
//                  other end. If they don't all arrive within
//                  TIMEOUT_MOV_MS, switch anyway (never push forever).
// BARRIDO = false: set point typed in the Serial Monitor (WiFi mode only).
const bool     BARRIDO        = true;
const uint8_t  SP_A_MM        = 10;     // distances already include the 5 mm offset
const uint8_t  SP_B_MM        = 40;
const uint32_t PAUSA_MS       = 1000;
const uint32_t TIMEOUT_MOV_MS = 5000;

// Safety: a finger whose distance is older than this is stopped
const uint32_t DIST_VIEJA_MS  = 300;

// ---------------------------------------------------------------------
// PINS
// ---------------------------------------------------------------------

// Motors to drive
#define IN1_M1 25
#define IN2_M1 26
#define IN1_M2 32
#define IN2_M2 33
#define IN1_M3 17   
#define IN2_M3 16   
#define IN1_M4 19   
#define IN2_M4 18   

// Sleep motors
#define SLEEP_1_2 13   
#define SLEEP_3_4 4    

// SHDN distance sensors
#define SHDN_1 27
#define SHDN_2 14
#define SHDN_3 23
#define SHDN_4 2

// ---------------------------------------------------------------------
// SHARED STATUS
// ---------------------------------------------------------------------
enum DevStatus : uint8_t { DEV_OK, DEV_STALE, DEV_OFFLINE };

// ---------------------------------------------------------------------
// VL6180X
// ---------------------------------------------------------------------
#define VL6_DEFAULT_ADDR   0x29
#define VL6_REG_ID         0x0000
#define VL6_REG_I2C_ADDR   0x0212
#define VL6_MODEL_ID       0xB4
#define VL6_REG_INT_CLEAR     0x0015
#define VL6_REG_RANGE_STATUS  0x004D
#define VL6_REG_INT_STATUS    0x004F
#define VL6_REG_RANGE_VAL     0x0062

const uint8_t VL6_MAX_FAILS = 5;
const uint8_t VL6_OFFSET_MM = 5;        // subtracted from every reading: 5 mm reads as 0

const uint8_t VL6_BASE_ADDR   = 0x30;
const uint8_t VL6_ERR_NO_DATA = 5;      // returned when the sensor sends no byte

struct VL6Sensor {
  uint8_t   shdnPin;
  uint8_t   addr        = 0;
  uint8_t   rangeMm     = 0;
  uint8_t   rangeStatus = 0;
  DevStatus status      = DEV_OFFLINE;
  uint8_t   failCount   = 0;
  uint32_t  lastGoodMs  = 0;
  uint32_t  nextRetryMs = 0;
  int64_t   sampleUs    = 0;   // esp_timer time of the last VALID distance

  VL6Sensor(uint8_t pin = 0) : shdnPin(pin) {}
};

VL6Sensor vl6[] = { SHDN_1, // INDICE
                    SHDN_2, // MEDIO
                    SHDN_3, // ANULAR
                    SHDN_4  // MENIQUE
                    };
const uint8_t VN = sizeof(vl6) / sizeof(vl6[0]);

// ---------------------------------------------------------------------
// INA219
// ---------------------------------------------------------------------
#define REG_CONFIG    0x00
#define REG_SHUNTVOLT 0x01
#define REG_BUSVOLT   0x02
#define REG_POWER     0x03
#define REG_CURRENT   0x04
#define REG_CALIB     0x05

const float    R_SHUNT     = 0.1;
const float    CURRENT_LSB = 0.00001;                                          // 100 uA
const uint16_t CAL         = (uint16_t)(0.04096 / (CURRENT_LSB * R_SHUNT));   // 4096
const float    POWER_LSB   = 20.0 * CURRENT_LSB;

const uint8_t  MAX_FAILS         = 5;
const uint32_t RETRY_INTERVAL_MS = 1000;

struct InaSensor {
  uint8_t   addr;
  float     shuntV = 0, busV = 0, power = 0, current = 0;
  DevStatus status      = DEV_OFFLINE;
  uint8_t   failCount   = 0;
  uint32_t  lastGoodMs  = 0;
  uint32_t  nextRetryMs = 0;
  int64_t   sampleUs    = 0;   // esp_timer time of the last good reading

  InaSensor(uint8_t a = 0) : addr(a) {}
};

InaSensor ina_sensor[] = { 0x40,   // INDICE
                           0x41,   // MEDIO
                           0x44,   // ANULAR
                           0x45 }; // MENIQUE
const uint8_t N = sizeof(ina_sensor) / sizeof(ina_sensor[0]);

// ---------------------------------------------------------------------
// MOTOR PINS
// ---------------------------------------------------------------------

const uint8_t MOTOR_PINS[] = { IN1_M1, IN2_M1, IN1_M2, IN2_M2,
                               IN1_M3, IN2_M3, IN1_M4, IN2_M4 };

struct MTR {
  uint8_t in1;
  uint8_t in2;
  bool    invert;   // true = flip direction (mirrored motors)
  int16_t speed;    // -255..255, positive = "forward"
  bool    sleep;    // true = driver awake
};


MTR motors[] = {
  //  in1     in2     invert speed sleep
  {IN1_M1, IN2_M1, false, 0, false},
  {IN1_M2, IN2_M2, false, 0, false},
  {IN1_M3, IN2_M3, true,  0, false},
  {IN1_M4, IN2_M4, true,  0, false},
};

const uint8_t MN = sizeof(motors) / sizeof(motors[0]);
int8_t count_calib = 0;
float motor1_calib[100];

// ---------------------------------------------------------------------
// Finger asigment and struct
// ---------------------------------------------------------------------
enum FingerId : uint8_t { INDICE, MEDIO, ANULAR, MENIQUE, FINGER_COUNT };

static_assert(FINGER_COUNT == N,  "INA count must match finger count");
static_assert(FINGER_COUNT == VN, "VL6 count must match finger count");
static_assert(FINGER_COUNT == MN, "motor count must match finger count");

struct Finger {
  // INA219
  float     shuntV  = 0;
  float     busV    = 0;
  float     power   = 0;
  float     current = 0;
  int64_t   currentUs = 0;             // esp_timer time of the INA reading
  DevStatus inaStatus = DEV_OFFLINE;

  // VL6180X
  uint8_t   distance    = 0;           // mm, matches rangeMm
  int64_t   distanceUs  = 0;           // esp_timer time of the distance reading
  uint8_t   rangeStatus = 0;
  uint8_t   set_point   = 0;
  DevStatus vl6Status   = DEV_OFFLINE;

  // Motor
  int16_t   speed = 0;                 // signed: sign = direction
  bool      sleep = false;
};

Finger fingers[FINGER_COUNT];

// ---------------------------------------------------------------------
// ROS 2 publishing (micro-ROS over WiFi)
// ---------------------------------------------------------------------
// Published on topic "esp32/sensores" as std_msgs/Float64MultiArray:
//   data[0]            = t_publish : when this message was built
//   data[1 + 6*i + k]  = finger i, field k (layout.data_offset = 1, shape [4 x 6])
//     row = [ t_distance, distance_mm, t_current, current_mA, speed, set_point ]
//     rows in order INDICE, MEDIO, ANULAR, MENIQUE
// Times are seconds since epoch on the PC clock (micro-ROS time sync), the
// same clock as MediaPipe, Captury and the rosbag. t_distance / t_current
// are when that value was READ from the sensor, not when it was sent.
// NaN: sensor OFFLINE, or clock not yet synchronized (times only).
// speed is the motor command -255..255 (sign = direction), set_point in mm.
struct FingerMsg {
  double t_distance;
  double distance_mm;
  double t_current;
  double current_mA;
  double speed;
  double set_point;
};

FingerMsg rosData[FINGER_COUNT];
RosMano   ros;

const uint32_t ROS_PUBLISH_INTERVAL_MS = 100;   // 10 Hz (VL6 updates every 100 ms)

void publishFingers(void);
// ---------------------------------------------------------------------
// Display variables
// ---------------------------------------------------------------------

const char* FINGER_NAMES[FINGER_COUNT] = { "INDICE", "MEDIO", "ANULAR", "MENIQUE" };

const uint32_t DISPLAY_INTERVAL_MS = 2000;

const char* statusName(DevStatus s);
void        displayFingers(void);

// ---------------------------------------------------------------------
// FUNCTION PROTOTYPES
// ---------------------------------------------------------------------
void leerSerial();
void ponerSetPoint(uint8_t sp);
void actualizarBarrido(bool todosEnPosicion);

void    init_VL6(void);
uint8_t VL6_Read(uint8_t addr, uint16_t reg, uint8_t &data);
uint8_t VL6_Write(uint8_t addr, uint16_t reg, uint8_t data);
void    updateVL6(VL6Sensor &s);

void    init_INA(void);
bool    readINA(uint8_t addr, uint8_t reg, uint16_t &value);
bool    writeINA(uint8_t addr, uint8_t reg, uint16_t value);
void    updateINA(InaSensor &s);

void    init_motors(void);
void    motorSet(MTR &m, int16_t speed);

void updateFingers(void);
void displayFingers(void);











// ---------------------------------------------------------------------
// SETUP / LOOP
// ---------------------------------------------------------------------
void setup() {
  delay(5000);
  Serial.begin(115200);
  Wire.begin(21, 22);

  // Init sensors
  init_VL6();
  init_INA();

  // Init motor
  init_motors();

  // Start WiFi AP + micro-ROS (connects to the agent in the background)
  ros.begin(ROS_TRANSPORT);
}







void loop() {
  static uint32_t lastDisplayMs = 0;

  // 1. Refresh sensors
  for (uint8_t i = 0; i < VN; i++) updateVL6(vl6[i]);
  for (uint8_t i = 0; i < N;  i++) updateINA(ina_sensor[i]);

  // 2. Copy into the finger snapshot
  updateFingers();

  // movement
  

  // 2. Control de cada dedo
  bool todosEnPosicion = true;
  int64_t ahoraUs = esp_timer_get_time();

  for (uint8_t i = 0; i < N; i++) {
    // Safety: no sensor, or no fresh valid distance -> motor stopped
    bool sinDato = (fingers[i].vl6Status == DEV_OFFLINE) ||
                   (fingers[i].distanceUs == 0) ||
                   (ahoraUs - fingers[i].distanceUs > (int64_t)DIST_VIEJA_MS * 1000);
    if (sinDato) {
      motorSet(motors[i], 0);
      continue;
    }
    float error = fingers[i].distance - fingers[i].set_point;

    if (error > 4) {
      motorSet(motors[i], 255);
      todosEnPosicion = false;
    }
    else if (error < -4) {
      motorSet(motors[i], -255);
      todosEnPosicion = false;
    }
    else {
      motorSet(motors[i], 0);
    }
  }

  // 3. Nuevo set_point
  if (BARRIDO) {
    actualizarBarrido(todosEnPosicion);
  }
  else if (todosEnPosicion) {
    // Aceptar nuevo set_point (Serial) solo cuando todos llegaron
    leerSerial();

    for (uint8_t i = 0; i < N; i++) {
      fingers[i].set_point = valor;
    }
  }

  // 4. ROS: keep the connection alive and publish
  ros.update();
  publishFingers();

  // 5. Mostrar cada 5 s
  uint32_t now = millis();
  if (now - lastDisplayMs >= DISPLAY_INTERVAL_MS) {
    lastDisplayMs = now;
    if (count_calib < 100){
      motor1_calib[count_calib] = fingers[MEDIO].current;
      count_calib++;
    }
    else{
      for (uint8_t i = 0; i < 100; i++) {
        DBG.print(motor1_calib[i]);  
      }
      DBG.println("");
      count_calib = 0;
    }
    


    //displayFingers();
    //DBG.println(nuevoValor); 
    //DBG.println(todosEnPosicion);
  }


  //motorSet(motors[ANULAR], 255);

  delay(10);   // don't hammer the I2C bus
}







// ---------------------------------------------------------------------
// Barrido: set point alterna entre SP_A_MM y SP_B_MM
// ---------------------------------------------------------------------
void ponerSetPoint(uint8_t sp) {
  for (uint8_t i = 0; i < FINGER_COUNT; i++) fingers[i].set_point = sp;
}

void actualizarBarrido(bool todosEnPosicion) {
  static bool     iniciado  = false;
  static bool     haciaB    = false;   // false: going to A, true: going to B
  static bool     enPausa   = false;
  static uint32_t inicioMov = 0;       // when the current move started
  static uint32_t llegada   = 0;       // when all fingers arrived

  uint32_t ahora = millis();
  if (!iniciado) {                     // first call: go to A
    iniciado  = true;
    inicioMov = ahora;
    ponerSetPoint(SP_A_MM);
    return;
  }

  bool cambiar = false;
  if (todosEnPosicion) {
    if (!enPausa) { enPausa = true; llegada = ahora; }       // arrived: hold
    else if (ahora - llegada >= PAUSA_MS) cambiar = true;    // held enough
  }
  else {
    enPausa = false;
    if (ahora - inicioMov >= TIMEOUT_MOV_MS) cambiar = true; // stuck: give up
  }

  if (cambiar) {
    haciaB    = !haciaB;
    enPausa   = false;
    inicioMov = ahora;
    ponerSetPoint(haciaB ? SP_B_MM : SP_A_MM);
  }
}

// ---------------------------------------------------------------------
// Serial y comunicacion
// ---------------------------------------------------------------------

void leerSerial() {
  if (ROS_TRANSPORT == ROS_SERIAL) return;   // Serial belongs to micro-ROS
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      if (rxBuffer.length() > 0) {
        valor = rxBuffer.toInt();
        nuevoValor = true;
      }
      rxBuffer = "";
    }
    else if (c != '\r') {
      rxBuffer += c;
    }
  }
}


// ---------------------------------------------------------------------
// VL6180X
// ---------------------------------------------------------------------

// ---------------------------------------------------------------------
// VL6180X I2C READ
// ---------------------------------------------------------------------
uint8_t VL6_Read(uint8_t addr, uint16_t reg, uint8_t &data) {

  Wire.beginTransmission(addr);
  Wire.write((uint8_t)(reg >> 8));
  Wire.write((uint8_t)(reg & 0xFF));

  uint8_t error = Wire.endTransmission(false);   // repeated start
  if (error != 0)
    return error;

  if (Wire.requestFrom(addr, (uint8_t)1) != 1)
    return VL6_ERR_NO_DATA;

  data = Wire.read();
  return 0;
}

// ---------------------------------------------------------------------
// VL6180X I2C WRITE
// ---------------------------------------------------------------------
uint8_t VL6_Write(uint8_t addr, uint16_t reg, uint8_t data) {

  Wire.beginTransmission(addr);
  Wire.write((uint8_t)(reg >> 8));
  Wire.write((uint8_t)(reg & 0xFF));
  Wire.write(data);

  return Wire.endTransmission();
}


// ---------------------------------------------------------------------
// VL6180X FLAG of use
// ---------------------------------------------------------------------
// Leaves a failed sensor silent and flagged, so it can't collide at 0x29
static void VL6_MarkOffline(VL6Sensor &s) {
  digitalWrite(s.shdnPin, LOW);
  s.addr        = 0;
  s.status      = DEV_OFFLINE;
  s.nextRetryMs = millis() + 1000;
}

// ---------------------------------------------------------------------
// VL6180X INIT
// ---------------------------------------------------------------------

void init_VL6(void) {

    // 1. Turn off all sensors
    for (uint8_t i = 0; i < VN; i++) {
      pinMode(vl6[i].shdnPin, OUTPUT);
      digitalWrite(vl6[i].shdnPin, LOW);
    }

    delay(100);

    // 2. Bring up one sensor at a time: address, ID check, init, start ranging
    for (uint8_t i = 0; i < VN; i++) {

      VL6Sensor &s = vl6[i];
      uint8_t newAddr = VL6_BASE_ADDR + i;

      digitalWrite(s.shdnPin, HIGH);
      delay(100);

      // 2a. Assign new address (the sensor wakes up at 0x29)
      uint8_t result = VL6_Write(VL6_DEFAULT_ADDR, VL6_REG_I2C_ADDR, newAddr);

      if (result != 0) {
        DBG.print("Sensor ");
        DBG.print(i + 1);
        DBG.print(" address assignment error. Code: ");
        DBG.println(result);
        VL6_MarkOffline(s);
        continue;
      }

      DBG.print("Sensor ");
      DBG.print(i + 1);
      DBG.print(" address assigned: 0x");
      DBG.println(newAddr, HEX);

      // 2b. Verify MODEL_ID at the new address
      uint8_t modelId = 0;
      result = VL6_Read(newAddr, VL6_REG_ID, modelId);

      if (result != 0) {
        DBG.print("Sensor ");
        DBG.print(i + 1);
        DBG.print(" MODEL_ID read error: ");
        DBG.println(result);
        VL6_MarkOffline(s);
        continue;
      }

      if (modelId != VL6_MODEL_ID) {
        DBG.print("Sensor ");
        DBG.print(i + 1);
        DBG.print(" unexpected MODEL_ID: 0x");
        DBG.println(modelId, HEX);
        VL6_MarkOffline(s);
        continue;
      }

      // 2c. Adafruit library used only for its init sequence.
      //     The object is local: it's destroyed at the end of this iteration,
      //     the chip keeps its configuration.
      Adafruit_VL6180X drv(newAddr);

      if (!drv.begin()) {
        DBG.print("Sensor ");
        DBG.print(i + 1);
        DBG.println(" Adafruit initialization FAILED");
        VL6_MarkOffline(s);
        continue;
      }

      drv.startRangeContinuous(100);   // continuous ranging every 100 ms

      // 2d. Success: publish the sensor as OK
      s.addr       = newAddr;
      s.status     = DEV_OK;
      s.failCount  = 0;
      s.lastGoodMs = millis();

      DBG.print("Sensor ");
      DBG.print(i + 1);
      DBG.println(" ready, continuous ranging started");
    }

    DBG.println("VL6 initialization completed.");
}

// ---------------------------------------------------------------------
// VL6180X UPDATE
// ---------------------------------------------------------------------
void updateVL6(VL6Sensor &s) {

  // Offline: nothing to read. Recovery belongs to the future supervisor task.
  // TODO supervisor: pulse SHDN, re-assign address, re-init
  if (s.status == DEV_OFFLINE) return;

  uint8_t intStatus = 0;
  bool ok = (VL6_Read(s.addr, VL6_REG_INT_STATUS, intStatus) == 0);

  // Range interrupt bits (2:0): 4 = new sample ready
  if (ok && (intStatus & 0x07) == 0x04) {

    uint8_t rStatus = 0, range = 0;

    ok = (VL6_Read(s.addr, VL6_REG_RANGE_STATUS, rStatus) == 0)
      && (VL6_Read(s.addr, VL6_REG_RANGE_VAL,    range)   == 0)
      && (VL6_Write(s.addr, VL6_REG_INT_CLEAR, 0x07)      == 0);

    if (ok) {                                  // commit together
      s.rangeStatus = rStatus >> 4;            // 0 = valid measurement
      if (s.rangeStatus == 0) {
        // only valid ranges overwrite the distance; offset applied, clamped at 0
        s.rangeMm  = (range > VL6_OFFSET_MM) ? range - VL6_OFFSET_MM : 0;
        s.sampleUs = esp_timer_get_time();     // when this distance was read
      }
      s.lastGoodMs = millis();
    }
  }
  // else: bus is fine, there is just no new sample yet. Not a failure.

  if (ok) {
    s.failCount = 0;
    s.status    = DEV_OK;
    return;
  }

  // I2C failure
  if (++s.failCount >= VL6_MAX_FAILS) {
    s.rangeMm     = 0;
    s.rangeStatus = 0;
    s.status      = DEV_OFFLINE;
    s.nextRetryMs = millis() + 1000;
  } else {
    s.status = DEV_STALE;                      // keep last good distance
  }
}

// ---------------------------------------------------------------------
// INA219
// ---------------------------------------------------------------------
void init_INA(void) {
  const uint8_t SETUP_TRIES = 3;

  for (uint8_t i = 0; i < N; i++) {
    InaSensor &s = ina_sensor[i];
    bool ok = false;

    for (uint8_t t = 0; t < SETUP_TRIES && !ok; t++) {
      ok = writeINA(s.addr, REG_CALIB, CAL);
      if (!ok) delay(50);
    }

    if (ok) {
      s.status     = DEV_OK;
      s.failCount  = 0;
      s.lastGoodMs = millis();
      DBG.print("INA 0x");
      DBG.print(s.addr, HEX);
      DBG.println(" ready");
    } else {
      s.status      = DEV_OFFLINE;
      s.nextRetryMs = millis() + RETRY_INTERVAL_MS;
      DBG.print("INA 0x");
      DBG.print(s.addr, HEX);
      DBG.println(" not found, marked OFFLINE");
    }
  }
}

// ---------------------------------------------------------------------
// INA219 I2C READ
// ---------------------------------------------------------------------
bool readINA(uint8_t addr, uint8_t reg, uint16_t &value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission() != 0)
    return false;                                // sensor didn't ACK

  if (Wire.requestFrom(addr, (uint8_t)2) != 2)
    return false;                                // fewer than 2 bytes arrived

  uint8_t high = Wire.read();
  uint8_t low  = Wire.read();
  value = ((uint16_t)high << 8) | low;
  return true;
}

// ---------------------------------------------------------------------
// INA219 I2C WRITE
// ---------------------------------------------------------------------
bool writeINA(uint8_t addr, uint8_t reg, uint16_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value >> 8);
  Wire.write(value & 0xFF);
  return Wire.endTransmission() == 0;
}

// ---------------------------------------------------------------------
// INA219 UPDATE
// ---------------------------------------------------------------------
void updateINA(InaSensor &s) {
  uint32_t now = millis();

  // Offline: only try to bring it back, at a slow rate
  if (s.status == DEV_OFFLINE) {
    if (now < s.nextRetryMs) return;
    if (writeINA(s.addr, REG_CALIB, CAL)) {      // re-calibrate = proof it's alive
      s.status = DEV_OK;
      s.failCount = 0;
    } else {
      s.nextRetryMs = now + RETRY_INTERVAL_MS;
    }
    return;                                      // real data next cycle
  }

  uint16_t rShunt, rBus, rPower, rCurrent;
  bool ok = readINA(s.addr, REG_SHUNTVOLT, rShunt) &&
            readINA(s.addr, REG_BUSVOLT,   rBus)   &&
            readINA(s.addr, REG_POWER,     rPower) &&
            readINA(s.addr, REG_CURRENT,   rCurrent);

  if (ok) {                                      // commit everything at once
    s.shuntV     = (int16_t)rShunt * 0.00001;
    s.busV       = (rBus >> 3) * 0.004;
    s.power      = rPower * POWER_LSB;
    s.current    = (int16_t)rCurrent * CURRENT_LSB;
    s.sampleUs   = esp_timer_get_time();      // when these values were read
    s.failCount  = 0;
    s.status     = DEV_OK;
    s.lastGoodMs = now;
    return;
  }

  s.failCount++;
  if (s.failCount >= MAX_FAILS) {
    s.shuntV = s.busV = s.power = s.current = 0;
    s.status = DEV_OFFLINE;
    s.nextRetryMs = now + RETRY_INTERVAL_MS;
  } else {
    s.status = DEV_STALE;                        // keep last good values
  }
}

// ---------------------------------------------------------------------
// MOTORES
// ---------------------------------------------------------------------

void init_motors(void) {

  // Wake both drivers (HIGH = awake)
  pinMode(SLEEP_1_2, OUTPUT);
  pinMode(SLEEP_3_4, OUTPUT);
  digitalWrite(SLEEP_1_2, HIGH);
  digitalWrite(SLEEP_3_4, HIGH);

  for (auto &m : motors) {
    pinMode(m.in1, OUTPUT);
    pinMode(m.in2, OUTPUT);
    analogWrite(m.in1, 0);   // start stopped
    analogWrite(m.in2, 0);
    m.sleep = true;          // mirrors the hardware state: driver awake
  }
}

// speed: 0-255
void motorSet(MTR &m, int16_t speed) {
  speed = constrain(speed, -255, 255);
  m.speed = speed;

  int16_t s = m.invert ? -speed : speed;   // flip for mirrored motors

  if (s >= 0) {
    analogWrite(m.in1, s);
    analogWrite(m.in2, 0);
  } else {
    analogWrite(m.in1, 0);
    analogWrite(m.in2, -s);
  }
}
// ---------------------------------------------------------------------
// FINGER UPDATE
// ---------------------------------------------------------------------

void updateFingers(void) {
  for (uint8_t i = 0; i < FINGER_COUNT; i++) {
    Finger &f = fingers[i];

    f.shuntV    = ina_sensor[i].shuntV;
    f.busV      = ina_sensor[i].busV;
    f.power     = ina_sensor[i].power;
    f.current   = ina_sensor[i].current;
    f.currentUs = ina_sensor[i].sampleUs;
    f.inaStatus = ina_sensor[i].status;

    f.distance    = vl6[i].rangeMm;
    f.distanceUs  = vl6[i].sampleUs;
    f.rangeStatus = vl6[i].rangeStatus;
    f.vl6Status   = vl6[i].status;

    f.speed = motors[i].speed;
    f.sleep = motors[i].sleep;
  }
}

// ---------------------------------------------------------------------
// ROS PUBLISH
// ---------------------------------------------------------------------
void publishFingers(void) {
  static uint32_t lastPublishMs = 0;

  if (!ros.conectado()) return;
  uint32_t now = millis();
  if (now - lastPublishMs < ROS_PUBLISH_INTERVAL_MS) return;
  lastPublishMs = now;

  for (uint8_t i = 0; i < FINGER_COUNT; i++) {
    const Finger &f = fingers[i];
    bool vlOff  = (f.vl6Status == DEV_OFFLINE);
    bool inaOff = (f.inaStatus == DEV_OFFLINE);
    rosData[i].t_distance  = vlOff  ? NAN : ros.tiempo(f.distanceUs);
    rosData[i].distance_mm = vlOff  ? NAN : (double)f.distance;
    rosData[i].t_current   = inaOff ? NAN : ros.tiempo(f.currentUs);
    rosData[i].current_mA  = inaOff ? NAN : f.current * 1000.0;
    rosData[i].speed       = (double)motors[i].speed;   // live value, not the snapshot
    rosData[i].set_point   = (double)f.set_point;
  }

  const double cabecera[1] = { ros.tiempo(esp_timer_get_time()) };   // t_publish
  ros.enviarStructs(cabecera, rosData);
}

// ---------------------------------------------------------------------
// DISPLAY
// ---------------------------------------------------------------------
const char* statusName(DevStatus s) {
  switch (s) {
    case DEV_OK:      return "OK";
    case DEV_STALE:   return "STALE";
    case DEV_OFFLINE: return "OFFLINE";
  }
  return "?";
}

void displayFingers(void) {
  DBG.printf("\n t = %lu ms\n", millis());
  DBG.println("FINGER   | DIST mm | SETPT | VL6       | CURR mA | BUS V  | POWER mW | SHUNT mV | INA     | SPEED");
  DBG.println("---------+---------+-------+-----------+---------+--------+----------+----------+---------+------");

  for (uint8_t i = 0; i < FINGER_COUNT; i++) {
    const Finger &f = fingers[i];

    char dist[8], vl[12], cur[10], bus[10], pwr[10], shn[10], stp[8];

    // VL6180X columns
    if (f.vl6Status == DEV_OFFLINE) {
      strcpy(dist, "--");
      strcpy(vl, "OFFLINE");
    } else {
      snprintf(dist, sizeof(dist), "%u", f.distance);
      if (f.rangeStatus != 0)
        snprintf(vl, sizeof(vl), "%s r%u", statusName(f.vl6Status), f.rangeStatus);
      else
        snprintf(vl, sizeof(vl), "%s", statusName(f.vl6Status));
    }

    // INA219 columns
    if (f.inaStatus == DEV_OFFLINE) {
      strcpy(cur, "--");
      strcpy(bus, "--");
      strcpy(pwr, "--");
      strcpy(shn, "--");
    } else {
      snprintf(cur, sizeof(cur), "%.1f", f.current * 1000.0f);
      snprintf(bus, sizeof(bus), "%.3f", f.busV);
      snprintf(pwr, sizeof(pwr), "%.1f", f.power * 1000.0f);
      snprintf(shn, sizeof(shn), "%.2f", f.shuntV * 1000.0f);
    }

    DBG.printf("%-8s | %7s | %5d | %-9s | %7s | %6s | %8s | %8s | %-7s | %5d\n",
                  FINGER_NAMES[i], dist, (int)f.set_point, vl, cur, bus, pwr, shn,
                  statusName(f.inaStatus), f.speed);
  }
}