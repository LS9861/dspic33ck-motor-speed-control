/*
 * ina228_bridge.ino - ESP32-C3: INA228 (I2C)  ->  dsPIC33CK (UART1)
 *
 * I2C  : SDA = GPIO0, SCL = GPIO1   (INA228 at 0x40, R_shunt = 15 mOhm)
 * UART1: TX  = GPIO5  -> dsPIC UART2 RX
 *        RX  = GPIO4  (unused, wire if you ever need a reply)
 *        115200 8N1
 *
 * Frame to the dsPIC (6 bytes, 20 Hz):
 *   b0  0xA5 sync
 *   b1  V high   volts*100   (unsigned 16-bit)
 *   b2  V low
 *   b3  I high   amps*100    (signed 16-bit, two's complement)
 *   b4  I low
 *   b5  XOR of b0..b4
 *
 * The USB serial (Serial) prints a human readable line for the PC as well,
 * so you can watch it in the Arduino Serial Monitor.
 */

#include <Wire.h>

#define PIN_SDA      0
#define PIN_SCL      1
#define PIN_UART_TX  5
#define PIN_UART_RX  4

#define INA_ADDR     0x40
#define SHUNT_OHMS   0.015f

HardwareSerial DSP(1);            /* UART1 */

static bool ina_read(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(INA_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)INA_ADDR, (int)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = (uint8_t)Wire.read();
  return true;
}

static bool read_vbus(float *v) {
  uint8_t d[3];
  if (!ina_read(0x05, d, 3)) return false;
  uint32_t raw = ((uint32_t)d[0] << 16) | ((uint32_t)d[1] << 8) | d[2];
  int32_t v20 = (int32_t)(raw >> 4);          /* 20-bit unsigned */
  *v = v20 * 195.3125e-6f;
  return true;
}

static bool read_current(float *a) {
  uint8_t d[3];
  if (!ina_read(0x04, d, 3)) return false;
  uint32_t raw = ((uint32_t)d[0] << 16) | ((uint32_t)d[1] << 8) | d[2];
  int32_t vs20 = (int32_t)(raw >> 4);
  if (vs20 & 0x80000L) vs20 -= 0x100000L;     /* 20-bit two's complement */
  float vshunt = vs20 * 312.5e-9f;
  *a = vshunt / SHUNT_OHMS;
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(200);

  Wire.begin(PIN_SDA, PIN_SCL, 100000);
  Wire.setTimeOut(10);

  DSP.begin(115200, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);

  Serial.println();
  Serial.println(F("INA228 -> dsPIC bridge"));
  Serial.printf("I2C SDA=%d SCL=%d   UART1 TX=%d 115200\n", PIN_SDA, PIN_SCL, PIN_UART_TX);
}

void loop() {
  float v = 0.0f, a = 0.0f;
  bool okv = read_vbus(&v);
  bool oka = read_current(&a);

  int16_t mv = 0, ma = 0;
  if (okv) mv = (int16_t)lroundf(v * 100.0f);
  if (oka) ma = (int16_t)lroundf(a * 100.0f);

  uint8_t f[6];
  f[0] = 0xA5;
  f[1] = (uint8_t)((uint16_t)mv >> 8);
  f[2] = (uint8_t)((uint16_t)mv & 0xFF);
  f[3] = (uint8_t)((uint16_t)ma >> 8);
  f[4] = (uint8_t)((uint16_t)ma & 0xFF);
  f[5] = f[0] ^ f[1] ^ f[2] ^ f[3] ^ f[4];
  DSP.write(f, 6);

  static uint32_t last = 0;
  if (millis() - last > 500) {
    last = millis();
    if (okv && oka) {
      Serial.printf("V=%.2f V  I=%.3f A  -> frame %02X %02X %02X %02X %02X %02X\n",
                    v, a, f[0], f[1], f[2], f[3], f[4], f[5]);
    } else {
      Serial.println(F("INA228 read failed"));
    }
  }

  delay(50);   /* 20 Hz */
}
