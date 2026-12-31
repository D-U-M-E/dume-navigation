// D.U.M.E. IMU: reads the MPU6050 100 times a second and sends it over USB.
// Wiring (GY-521 board):
//   ESP32-S3:      VCC to 3V3 (not 5V), GND to GND, SDA to 8, SCL to 9
//   Uno and Nano:  VCC to 5V, GND to GND, SDA to A4, SCL to A5
// It only reads the sensor. It can't move anything.
#include <Wire.h>

uint8_t MPU = 0x68;                     // or 0x69, it tries both
const unsigned long EVERY = 10000;      // microseconds between readings
unsigned long next_time;
bool ready_to_read = false;
bool swapped = false;                   // on the ESP32 it also finds it with SDA and SCL mixed up

bool writeRegister(uint8_t where, uint8_t value) {
  Wire.beginTransmission(MPU);
  Wire.write(where);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

void startWires() {
#if defined(ARDUINO_ARCH_ESP32)
  Wire.end();
  if (swapped) Wire.begin(9, 8);
  else Wire.begin(8, 9);
#else
  Wire.begin();
#endif
  Wire.setClock(400000);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(5000, true);      // a loose wire can't freeze it
#endif
}

bool startSensor() {
  if (!writeRegister(0x6B, 0x80)) return false;   // reset
  delay(100);
  return writeRegister(0x6B, 0x01)      // wake up
      && writeRegister(0x1A, 0x03)      // smooth out shaking faster than about 44 times a second
      && writeRegister(0x1B, 0x08)      // gyroscope: up to 500 degrees a second
      && writeRegister(0x1C, 0x08);     // accelerometer: up to 4 g
}

bool readSensor(int16_t *v) {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU, (uint8_t)14) != 14) return false;
  for (uint8_t i = 0; i < 7; i++) {
    uint8_t high = Wire.read();
    uint8_t low = Wire.read();
    v[i] = (int16_t)(((uint16_t)high << 8) | low);
  }
  return true;
}

void setup() {
  Serial.begin(115200);
  Serial.println(F("# D.U.M.E. IMU starting"));
  startWires();
  next_time = micros();
}

void loop() {
  if (!ready_to_read) {
    ready_to_read = startSensor();
    if (!ready_to_read) {
      Serial.println(F("$E,can't find the MPU6050, check the 4 wires"));
      if (MPU == 0x68) {
        MPU = 0x69;
      } else {                          // tried both addresses, so try the wires the other way
        MPU = 0x68;
        swapped = !swapped;
        startWires();
      }
      delay(300);
      return;
    }
    next_time = micros();
  }
  if ((long)(micros() - next_time) < 0) return;
  next_time += EVERY;
  if ((long)(micros() - next_time) > 50000L) next_time = micros();

  int16_t v[7];                         // accel x y z, temperature, gyro x y z
  unsigned long now = micros();
  if (!readSensor(v)) {
    ready_to_read = false;
    return;
  }
  char line[80];
  int n = snprintf(line, sizeof(line), "I,%lu,%d,%d,%d,%d,%d,%d", now, v[0], v[1], v[2], v[4], v[5], v[6]);
  uint8_t check = 0;
  for (int i = 0; i < n; i++) check ^= (uint8_t)line[i];
  Serial.print('$');
  Serial.print(line);
  Serial.print('*');
  if (check < 16) Serial.print('0');
  Serial.println(check, HEX);
}
