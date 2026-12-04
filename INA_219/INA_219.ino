#include <Wire.h>


// R_shunt = 0.1;
// LSB = 1/32768 ≈ 0.00003;
const float LSB = 0.00003;
// Cal = 0.04096 / (0.00003 × 0.1) ≈ 13653
const uint16_t Cal = 13653;



//#define INA219_ADDR1 0x40
//#define INA219_ADDR2 0x41

#define REG_CONFIG  0x00
#define REG_SHUNTVOLT 0X01
#define REG_BUSVOLT 0X02
#define REG_POWER 0X03
#define REG_CURRENT 0X04
#define REG_CALIB 0X05

const uint8_t INA_ADRR[] = {0x40};
const uint8_t INA_REG[] = {REG_CONFIG, REG_SHUNTVOLT, REG_BUSVOLT, REG_POWER, REG_CURRENT, REG_CALIB};
// cuantity of ina sensors conected
const uint8_t N = sizeof(INA_ADRR) / sizeof(INA_ADRR[0]);

float BUS_Voltage[N];
float SH_Voltage[N];
float power[N];
float current[N];




uint16_t ReadINA(uint16_t ADDR, uint16_t REG);  /funtion to read


byte result;

void setup() {

  Serial.begin(115200);
  Wire.begin(21, 22);

  for (int i = 0; i < N; i++)
  {
    do
    {
      Wire.beginTransmission(INA_ADRR[i]);
      Wire.write(REG_CALIB);
      Wire.write(Cal >> 8);
      Wire.write(Cal & 0xFF);
      result = Wire.endTransmission();
      
      if (result != 0) 
      {
      Serial.print("Check connection in sensor ");
      Serial.println(i + 1);
      Serial.println(result);
      delay(500);
      }
      
    }while (result != 0);
  }
  Serial.println("I2C connection succesfull");
}

void loop() {

  // READS voltage difference at shunt of all INA's:
  for (int i = 0; i < N; i++) {
    uint16_t raw;
    if (readINA(INA_ADDR[i], REG_SHUNTVOLT, raw)) SH_Voltage[i] = (int16_t)raw * 0.00001;
    if (readINA(INA_ADDR[i], REG_BUSVOLT,   raw)) BUS_Voltage[i] = (raw >> 3) * 0.004;
    if (readINA(INA_ADDR[i], REG_POWER,     raw)) power[i]   = raw * POWER_LSB;
    if (readINA(INA_ADDR[i], REG_CURRENT,   raw)) current[i] = (int16_t)raw * CURRENT_LSB;
  }

  for (int i = 0; i < N; i++) {
    Serial.print("INA");
    Serial.print(INA_ADRR[i]-63);

    Serial.print(": VoltageSHUNT(mV): ");
    Serial.print(SH_Voltage[i]*1000, 2);

    Serial.print(",  Voltage bus(V): ");
    Serial.print(BUS_Voltage[i], 3);

    Serial.print(",  power(mW): ");
    Serial.print(power[i] * 1000, 3);

    Serial.print(",  current(A): ");
    Serial.println(current[i], 3);
  }
    
  delay(100);
}

uint16_t ReadINA(uint16_t ADDR, uint16_t REG){

  Wire.beginTransmission(ADDR);
  Wire.write(REG);
  result = Wire.endTransmission();

  Wire.requestFrom(ADDR, (size_t)2);

  byte high = Wire.read();
  byte low  = Wire.read();

  uint16_t value = (high << 8) | low;

  //Serial.println(value);
  //Serial.println(result);

  return value;
  

}
