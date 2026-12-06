
#include <EEPROM.h>
#include <math.h>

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
// LOAD GYROSCOPE BIAS FROM EEPROM
// =====================================================

bool loadIMUBias() {

  GyroCalibration data;

  EEPROM.get(EEPROM_ADDRESS, data);

  // Check whether valid calibration exists
  if (data.magic != EEPROM_MAGIC ||
      !isfinite(data.AccBiasX) ||
      !isfinite(data.GyroBiasY) ||
      !isfinite(data.AccBiasZ) ||
      fabs(data.AccBiasX) > 50 ||
      fabs(data.GyroBiasY) > 50 ||
      fabs(data.AccBiasZ) > 50) {

    Serial.println("ERROR: No valid calibration in EEPROM!");
    return false;
  }

  x_accBias = data.AccBiasX;
  y_gyroBias = data.GyroBiasY;
  z_accBias = data.AccBiasZ;

  return true;
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  delay(500);

  Serial.println();
  Serial.println("====================================");
  Serial.println("     EEPROM CALIBRATION READER");
  Serial.println("====================================");

  Serial.println("Loading calibration from EEPROM...");

  if (!loadIMUBias()) {

    Serial.println("Calibration loading failed!");

    digitalWrite(LED_BUILTIN, HIGH);

    while (1) {
      // Remain idle
    }
  }

  Serial.println("Calibration loaded successfully!");

  Serial.println();
  Serial.println("========== GYRO BIAS ==========");

  Serial.print("ACC_BIAS_X  = ");
  Serial.println(x_accBias, 6);

  Serial.print("GYRO_BIAS_Y = ");
  Serial.println(y_gyroBias, 6);

  Serial.print("ACC_BIAS_Z  = ");
  Serial.println(z_accBias, 6);

  Serial.println("===============================");

  Serial.println();
  Serial.println("EEPROM reading completed.");
}

// =====================================================
// LOOP
// =====================================================

void loop() {
  // Nothing to execute
}
