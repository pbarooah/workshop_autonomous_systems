
#include <Wire.h>

const int MPU_ADDR = 0x68;

float gyroBiasX = 0;
float gyroBiasY = 0;
float gyroBiasZ = 0;

void setup() {

  Serial.begin(9600);

  // Initialize I2C
  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(3000, true);

  // Wake up MPU-6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission();

  delay(1000);

  /*
  // =================================================
  // ACCELEROMETER RANGE CONFIGURATION
  // Register: ACCEL_CONFIG (0x1C)
  // =================================================

  // +/- 2g
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C);
  Wire.write(0x00);
  Wire.endTransmission();

  // +/- 4g
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C);
  Wire.write(0x08);
  Wire.endTransmission();

  // +/- 8g
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C);
  Wire.write(0x10);
  Wire.endTransmission();

  // +/- 16g
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C);
  Wire.write(0x18);
  Wire.endTransmission();


  // =================================================
  // GYROSCOPE RANGE CONFIGURATION
  // Register: GYRO_CONFIG (0x1B)
  // =================================================

  // +/- 250 degrees/sec
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);
  Wire.write(0x00);
  Wire.endTransmission();

  // +/- 500 degrees/sec
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);
  Wire.write(0x08);
  Wire.endTransmission();

  // +/- 1000 degrees/sec
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);
  Wire.write(0x10);
  Wire.endTransmission();

  // +/- 2000 degrees/sec
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);
  Wire.write(0x18);
  Wire.endTransmission();
*/

  // Gyroscope calibration
  long sumX = 0, sumY = 0, sumZ = 0;

  Serial.println("Keep sensor stationary...");

  for (int i = 0; i < 500; i++) {

    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x43);
    Wire.endTransmission(false);

    Wire.requestFrom(MPU_ADDR, 6, true);

    int16_t gx = (Wire.read() << 8) | Wire.read();
    int16_t gy = (Wire.read() << 8) | Wire.read();
    int16_t gz = (Wire.read() << 8) | Wire.read();

    sumX += gx;
    sumY += gy;
    sumZ += gz;

    delay(3);
  }

  gyroBiasX = (sumX / 500.0) / 131.0;
  gyroBiasY = (sumY / 500.0) / 131.0;
  gyroBiasZ = (sumZ / 500.0) / 131.0;

  Serial.println("Calibration complete!");

  Serial.println("Time(s),ax(g),ay(g),az(g),gx(deg/s),gy(deg/s),gz(deg/s)");
}

void loop() {

  // Select starting accelerometer register
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);

  // Read 14 bytes
  Wire.requestFrom(MPU_ADDR, 14, true);

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();

  Wire.read();
  Wire.read();  // Skip temperature

  int16_t gx = (Wire.read() << 8) | Wire.read();
  int16_t gy = (Wire.read() << 8) | Wire.read();
  int16_t gz = (Wire.read() << 8) | Wire.read();

  // Convert accelerometer readings into g
  float ax_g = ax / 16384.0;
  float ay_g = ay / 16384.0;
  float az_g = az / 16384.0;

  // Convert gyroscope readings into deg/s
  float gx_ds = (gx / 131.0) - gyroBiasX;
  float gy_ds = (gy / 131.0) - gyroBiasY;
  float gz_ds = (gz / 131.0) - gyroBiasZ;

  // Calculate time
  float time_sec = millis() / 1000.0;

  // Print sensor readings
  Serial.print("time:");
  Serial.print(time_sec, 2);
  Serial.print(",");

  Serial.print("ax_g:");
  Serial.print(ax_g, 3);
  Serial.print(",");
  Serial.print("ay_g:");
  Serial.print(ay_g, 3);
  Serial.print(",");
  Serial.print("az_g:");
  Serial.print(az_g, 3);
  Serial.print(",");

  Serial.print("gx_ds:");
  Serial.print(gx_ds, 3);
  Serial.print(",");
  Serial.print("gy_ds:");
  Serial.print(gy_ds, 3);
  Serial.print(",");
  Serial.print("gz_ds:");
  Serial.println(gz_ds, 3);

  delay(250);
}
