
#include <Wire.h>
#include <math.h>
#include <EEPROM.h>

// =====================================================
// EEPROM GYROSCOPE CALIBRATION STORAGE
// =====================================================

#define EEPROM_ADDRESS 0
#define EEPROM_MAGIC 0xABCD

struct GyroCalibration {
  uint16_t magic;
  float AccBiasX;
  float GyroBiasY;
  float AccBiasZ;
};

float x_accBias = 0.0;
float y_gyroBias = 0.0;
float z_accBias = 0.0;

// =====================================================
// MPU6050 VARIABLES
// =====================================================

const int MPU_ADDR = 0x68;

// =====================================================
// MPU6050 READING
// =====================================================

bool readMPU(
  int16_t &ax,
  int16_t &ay,
  int16_t &az,
  int16_t &gx,
  int16_t &gy,
  int16_t &gz) {

  Wire.beginTransmission(MPU_ADDR);

  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  if (Wire.requestFrom(MPU_ADDR, 14, true) != 14) {
    return false;
  }

  ax = (int16_t)(Wire.read() << 8 | Wire.read());
  ay = (int16_t)(Wire.read() << 8 | Wire.read());
  az = (int16_t)(Wire.read() << 8 | Wire.read());

  Wire.read();
  Wire.read();  // Temperature skipped

  gx = (int16_t)(Wire.read() << 8 | Wire.read());
  gy = (int16_t)(Wire.read() << 8 | Wire.read());
  gz = (int16_t)(Wire.read() << 8 | Wire.read());

  return true;
}

// =====================================================
// IMU CALIBRATION
// =====================================================

bool calibrateIMU() {

  const int samples = 5000;

  long sumX = 0;
  long sumY = 0;
  long sumZ = 0;

  int n = 0;

  Serial.println("Collecting accX, gyroY, accZ samples...");

  for (int i = 0; i < samples; i++) {

    int16_t ax, ay, az, gx, gy, gz;

    if (readMPU(ax, ay, az, gx, gy, gz)) {

      sumX += ax;
      sumY += gy;
      sumZ += az;

      n++;

      digitalWrite(LED_BUILTIN, (n % 20 == 0));
    }

    delay(3);
  }

  // =================================================
  // CALCULATE GYROSCOPE BIAS
  // =================================================

  if (n > 0) {

    x_accBias = (sumX / (float)n) / 16384.0;
    y_gyroBias = (sumY / (float)n) / 131.0;
    z_accBias = (sumZ / (float)n) / 16384.0;

    Serial.println();
    Serial.println("========== GYRO BIAS ==========");

    Serial.print("ACC_BIAS_X = ");
    Serial.println(x_accBias, 6);

    Serial.print("GYRO_BIAS_Y = ");
    Serial.println(y_gyroBias, 6);

    Serial.print("ACC_BIAS_Z = ");
    Serial.println(z_accBias, 6);

    Serial.println("==============================");

    Serial.print("Valid samples: ");
    Serial.print(n);
    Serial.print(" / ");
    Serial.println(samples);

    return true;
  }

  else {

    Serial.println("ERROR: No valid gyro samples!");
    Serial.println("Calibration unsuccessful.");

    return false;
  }
}

// =====================================================
// SAVE GYROSCOPE BIAS TO EEPROM
// =====================================================

void saveIMUBias() {

  GyroCalibration data;

  data.magic = EEPROM_MAGIC;
  data.AccBiasX = x_accBias;
  data.GyroBiasY = y_gyroBias;
  data.AccBiasZ = z_accBias;

  EEPROM.put(EEPROM_ADDRESS, data);

  Serial.println("Gyroscope calibration saved to EEPROM.");
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  pinMode(LED_BUILTIN, OUTPUT);

  // ---------- I2C ----------
  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(3000, true);

  // ---------- Wake Up MPU6050 ----------
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);

  if (Wire.endTransmission(true) != 0) {

    Serial.println("MPU6050 initialization failed!");

    while (1) {
      // Remain stopped
    }
  }

  delay(100);

  // =================================================
  // CALIBRATION MODE
  // =================================================

  Serial.println();
  Serial.println("====================================");
  Serial.println("       GYROSCOPE CALIBRATION");
  Serial.println("====================================");

  Serial.println("Keep the robot completely still.");
  Serial.println("Calibration starting in 3 seconds...");

  delay(3000);

  if (calibrateIMU()) {

    // Save newly calculated biases
    saveIMUBias();

    Serial.println();
    Serial.println("Calibration completed successfully!");

    Serial.print("ACC_BIAS_X = ");
    Serial.println(x_accBias, 6);

    Serial.print("GYRO_BIAS_Y = ");
    Serial.println(y_gyroBias, 6);

    Serial.print("ACC_BIAS_Z = ");
    Serial.println(z_accBias, 6);

    // Slow blink Built-in LED for 2 times
    // Calibration data saved successfully

    digitalWrite(LED_BUILTIN, HIGH);
    delay(500);
    digitalWrite(LED_BUILTIN, LOW);
    delay(500);
    digitalWrite(LED_BUILTIN, HIGH);
    delay(500);
    digitalWrite(LED_BUILTIN, LOW);
    delay(500);

  } else {

    Serial.println("Calibration failed. EEPROM unchanged.");

    // Abrupt blink Built-in LED
    // Calibration data not saved

    digitalWrite(LED_BUILTIN, HIGH);
    delay(500);
    digitalWrite(LED_BUILTIN, LOW);
    delay(1500);
    digitalWrite(LED_BUILTIN, HIGH);
    delay(500);
    digitalWrite(LED_BUILTIN, LOW);
    delay(1500);
    digitalWrite(LED_BUILTIN, HIGH);
    delay(500);
    digitalWrite(LED_BUILTIN, LOW);
    delay(1500);
    digitalWrite(LED_BUILTIN, HIGH);
  }

  Serial.println("Robot will remain stopped.");
}

void loop() {
  // Nothing to execute
}
