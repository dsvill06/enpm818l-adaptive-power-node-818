/*
  SEN0291 Gravity: I2C Digital Wattmeter - Arduino Uno R3
  Module goes in series between the supply and the load.
  I2C addresses: 0x40 (A0=0,A1=0)  0x41 (A0=1,A1=0)  0x44 (A0=0,A1=1)  0x45 (A0=1,A1=1)

  Nucleo bridge: connect Nucleo PA2 (TX, 3.3V) to Uno pin 10, GND to GND.
  Nucleo baud must be 9600. Nucleo lines printed as-is; wattmeter lines prefixed [W].

  Serial commands:  z = zero current offset (run with load idle)
                    r = reset energy counter
                    e = print accumulated energy (mJ)

  Current is computed directly from shunt voltage / 0.01 ohm (bypasses
  the INA219 current register which requires a working calibration write).
  Resolution ~1 mA; readings of 0-1 mA are below instrument resolution.
*/

#include <Wire.h>
#include "DFRobot_INA219.h"
#include <SoftwareSerial.h>

DFRobot_INA219_IIC ina219(&Wire, INA219_I2C_ADDRESS4);
SoftwareSerial nucleoSerial(10, 11);  // pin 10 = RX from Nucleo PA2

float ina219Reading_mA   = 1.0;
float extMeterReading_mA = 1.0;

float    offset_mA = 0.0;
double   energy_mJ = 0.0;
uint32_t lastUs    = 0;
uint32_t lastPrint = 0;

void setup()
{
  Serial.begin(115200);
  while (!Serial);
  nucleoSerial.begin(9600);
  Serial.println();
  while (ina219.begin() != true) {
    Serial.println("INA219 begin failed");
    delay(500);
  }
  if (ina219Reading_mA != extMeterReading_mA)
    ina219.linearCalibrate(ina219Reading_mA, extMeterReading_mA);
  Serial.println("Ready. Commands: z=zero offset  r=reset energy  e=print energy");
  lastUs    = micros();
  lastPrint = millis();
}

void handleSerial()
{
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'z') {
      float sum = 0;
      for (uint8_t i = 0; i < 20; i++) {
        sum += ina219.getShuntVoltage_mV() / 0.01f;
        delay(20);
      }
      offset_mA = sum / 20.0;
      Serial.print("Offset set: "); Serial.print(offset_mA, 2); Serial.println(" mA");
    } else if (c == 'r') {
      energy_mJ = 0.0;
      Serial.println("Energy counter reset");
    } else if (c == 'e') {
      Serial.print("Energy: "); Serial.print(energy_mJ, 1); Serial.println(" mJ");
    }
  }
}

void loop()
{
  // Forward every byte from Nucleo immediately
  while (nucleoSerial.available())
    Serial.write(nucleoSerial.read());

  handleSerial();

  // Print wattmeter reading once per second
  if (millis() - lastPrint >= 1000) {
    lastPrint += 1000;

    float busV       = ina219.getBusVoltage_V();
    float current_mA = (ina219.getShuntVoltage_mV() / 0.01f) - offset_mA;
    float power_mW   = busV * current_mA;

    uint32_t nowUs = micros();
    energy_mJ += (double)power_mW * ((nowUs - lastUs) / 1.0e6);
    lastUs = nowUs;

    Serial.print("[W] ");
    Serial.print(busV, 2);       Serial.print("V  ");
    Serial.print(current_mA, 1); Serial.print("mA  ");
    Serial.print(power_mW, 1);   Serial.println("mW");
  }
}
