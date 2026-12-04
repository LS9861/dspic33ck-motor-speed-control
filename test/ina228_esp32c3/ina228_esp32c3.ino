/*
 * INA228 bring-up test for ESP32-C3 (Arduino core)
 *
 * Purpose: prove the sensor and its wiring independently of the dsPIC.
 *
 * Wiring (all 3.3 V, common ground):
 *   INA228 VCC  -> ESP32-C3 3V3
 *   INA228 GND  -> ESP32-C3 GND
 *   INA228 SDA  -> GPIO0   (change PIN_SDA if you prefer)
 *   INA228 SCL  -> GPIO1   (change PIN_SCL)
 *
 * Do NOT connect the 12 V motor supply for this test - only 3.3 V logic.
 *
 * Open Serial Monitor at 115200 baud.
 *
 * Expected output:
 *   scan finds 0x40
 *   MANUFACTURER_ID = 0x5449 ("TI")
 *   DEVICE_ID       = 0x2280 (INA228)
 *   VBUS            ~ 0 V (nothing connected to the bus input)
 */

#include <Wire.h>

static const int PIN_SDA = 0;
static const int PIN_SCL = 1;
static const uint8_t ADDR = 0x40;

static uint8_t found_addr = 0;

static uint32_t read24(uint8_t addr, uint8_t reg) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0xFFFFFFFFUL;
  if (Wire.requestFrom((int)addr, 3) != 3) return 0xFFFFFFFFUL;
  uint32_t v = 0;
  for (int i = 0; i < 3; i++) v = (v << 8) | (uint8_t)Wire.read();
  return v;
}

static uint16_t read16(uint8_t addr, uint8_t reg) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0xFFFF;
  if (Wire.requestFrom((int)addr, 2) != 2) return 0xFFFF;
  uint16_t v = 0;
  for (int i = 0; i < 2; i++) v = (v << 8) | (uint8_t)Wire.read();
  return v;
}

static void scan_bus() {
  Serial.println(F("--- I2C scan ---"));
  found_addr = 0;
  for (uint8_t a = 1; a < 0x7F; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  device at 0x%02X\n", a);
      if (found_addr == 0) found_addr = a;
    }
  }
  if (found_addr == 0) Serial.println(F("  nothing found - check SDA/SCL/VCC/GND"));
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Wire.begin(PIN_SDA, PIN_SCL, 100000);   // 100 kHz
  Wire.setTimeOut(10);
  Serial.println();
  Serial.println(F("INA228 test - ESP32-C3"));
  Serial.printf("SDA=GPIO%d  SCL=GPIO%d  %d Hz\n", PIN_SDA, PIN_SCL, 100000);
  scan_bus();

  uint8_t addr = found_addr ? found_addr : ADDR;
  Serial.printf("--- probing 0x%02X ---\n", addr);
  Serial.printf("MANUFACTURER_ID = 0x%04X (expect 0x5449)\n", read16(addr, 0x3E));
  Serial.printf("DEVICE_ID       = 0x%04X (expect 0x2280)\n", read16(addr, 0x3F));
}

void loop() {
  uint8_t addr = found_addr ? found_addr : ADDR;

  uint32_t vb = read24(addr, 0x05);          // VBUS
  uint32_t vs = read24(addr, 0x04);          // VSHUNT
  uint32_t cur = read24(addr, 0x07);         // CURRENT

  // 20-bit result, left justified in 24 bits
  int32_t vb20 = (int32_t)(vb >> 4);
  int32_t vs20 = ((int32_t)vs) >> 4;

  float vbus = vb20 * 195.3125e-6f;          // 195.3125 uV / LSB
  float vshunt = vs20 * 312.5e-9f;           // 312.5 nV / LSB (ADCRANGE = 0)
  float i_from_shunt = vshunt / 0.015f;      // 15 mOhm shunt
  float current = (((int32_t)cur) >> 4) * (3.0f / 524288.0f);  // only if SHUNT_CAL = 1125

  Serial.printf("VBUS  raw=0x%06X  %7.3f V\n", vb & 0xFFFFFF, vbus);
  Serial.printf("VSHNT raw=0x%06X  %7.3f mV  -> %6.3f A\n", vs & 0xFFFFFF, vshunt * 1000.0f, i_from_shunt);
  Serial.printf("CURR  raw=0x%06X  %7.3f A (needs SHUNT_CAL)\n", cur & 0xFFFFFF, current);
  Serial.println();

  if (vb == 0xFFFFFFUL && vs == 0xFFFFFFUL) {
    Serial.println(F("all-ones read -> device not answering (no ACK)"));
  }

  delay(1000);
}
