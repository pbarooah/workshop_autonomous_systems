// Working code with PID controller
// Updated: 04/Dec/2026 11:59 am
// By Subhadeep Paul
// List of Updates:
//               -  the tuning parameters
//               -  Added error indicator with built-in LED
//               -  Callibration code: Now calibration data is saved in EEPROM
//               -  Updated comments for better understanding of the code. 



#include <Wire.h>
#include <avr/wdt.h>
#include <math.h>
#include <EEPROM.h>

// =====================================================
// MODE SELECTION
// =====================================================

// 1 = CALIBRATION MODE. Calibration Data saved in EEPROM.
// 0 = RUNNING MODE. Calibration Data load from EEPROM.

#define CALIBRATION_MODE 0


// =====================================================
// EEPROM GYROSCOPE CALIBRATION STORAGE
// =====================================================

#define EEPROM_ADDRESS 0
#define EEPROM_MAGIC 0xABCD

struct GyroCalibration {
  uint16_t magic;
  float biasX;
  float biasY;
  float biasZ;
};


// =====================================================
// DEBUG
// =====================================================

#define DEBUG 1


// =====================================================
// MOTOR PINS
// =====================================================

const int ENA = 5;
const int IN1 = 10;
const int IN2 = 11;

const int IN3 = 9;
const int IN4 = 8;
const int ENB = 6;

// =====================================================
// PID TUNING
// =====================================================

float Kp = 33;
float Ki = 13.0;
float Kd = 2.1;

float ff = 1.0;  // Range: [0, 1]
// Forgetting factor (ff) applied to the integral term so older errors decay
// and carry less weight than recent ones (helps prevent windup/stale drift).
//   ff = 0.0: Drops all prior error history; only current error applies (P-like behavior).
//   ff = 1.0: Retains full error history with equal weight (standard I behavior).



float setpoint = 0.0;

int minPWM = 40;

int MOTOR_DIR = -1;
int GYRO_SIGN = -1;


// =====================================================
// MPU6050
// =====================================================

const int MPU_ADDR = 0x68;


// =====================================================
// LOW PASS FILTER
// =====================================================

float accelCutoff = 20.0;
float gyroCutoff = 30.0;


// =====================================================
// COMPLEMENTARY FILTER
// =====================================================

float tauComplementary = 0.25;


// =====================================================
// IMU VARIABLES
// =====================================================

float gyroBias = 0.0;

float calibrationBiasX = 0.0;
float calibrationBiasY = 0.0;
float calibrationBiasZ = 0.0;

float angle = 0;
float integral = 0;

unsigned long lastTime;


// =====================================================
// FILTERED IMU READINGS
// =====================================================

float ax_f = 0;
float ay_f = 0;
float az_f = 0;

float gx_f = 0;
float gy_f = 0;
float gz_f = 0;

bool filterInitialized = false;


// =====================================================
// SETUP
// =====================================================

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);

  Serial.begin(115200);

  // ---------- Motor Pins ----------
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopMotors();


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
      stopMotors();
    }
  }

  delay(100);


  // =================================================
  // CALIBRATION MODE
  // =================================================
#if CALIBRATION_MODE == 1

  Serial.println();
  Serial.println("====================================");
  Serial.println("       GYROSCOPE CALIBRATION");
  Serial.println("====================================");

  Serial.println("Keep the robot completely still.");
  Serial.println("Calibration starting in 3 seconds...");

  delay(3000);

  if (calibrateGyro()) {

    // Save newly calculated biases
    saveGyroBias();

    Serial.println();
    Serial.println("Calibration completed successfully!");

    Serial.print("GYRO_BIAS_X = ");
    Serial.println(calibrationBiasX, 6);

    Serial.print("GYRO_BIAS_Y = ");
    Serial.println(calibrationBiasY, 6);

    Serial.print("GYRO_BIAS_Z = ");
    Serial.println(calibrationBiasZ, 6);

    // Slow blink Built-in LED for 2 times and turn OFF LED for indecationg Calibration Data saved in EEPROM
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

    // Abrupt blink Built-in LED (ON for 0.5s and OFF for 1.5s) for 2 times and turn ON LED for indecationg Calibration Data not saved in EEPROM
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

  while (1) {
    stopMotors();
  }

#else
  // =================================================
  // LOAD CALIBRATION FROM EEPROM
  // =================================================

  Serial.println("Loading gyro calibration from EEPROM...");

  if (!loadGyroBias()) {

    Serial.println("Cannot start robot without valid calibration!");

    stopMotors();

    while (1) {
      stopMotors();
      // Abrupt blink Built-in LED (ON for 0.5s and OFF for 1s) for indecationg Calibration Data not found EEPROM
      digitalWrite(LED_BUILTIN, HIGH);
      delay(500);
      digitalWrite(LED_BUILTIN, LOW);
      delay(1000);
    }
  }

  Serial.println("Calibration loaded successfully!");

  Serial.print("Gyro Bias X: ");
  Serial.println(calibrationBiasX, 6);

  Serial.print("Gyro Bias Y: ");
  Serial.println(calibrationBiasY, 6);

  Serial.print("Gyro Bias Z: ");
  Serial.println(calibrationBiasZ, 6);

  Serial.println("Starting robot...");

  // ---------- Initial IMU Reading ----------
  int16_t ax, ay, az, gx, gy, gz;

  if (!readMPU(ax, ay, az, gx, gy, gz)) {

    Serial.println("MPU6050 reading failed!");

    while (1) {
      stopMotors();
      // Abrupt blink Built-in LED (ON for 1s and OFF for 0.5s) for indecationg IMU failed.
      digitalWrite(LED_BUILTIN, HIGH);
      delay(1000);
      digitalWrite(LED_BUILTIN, LOW);
      delay(500);
    }
  }


  // ---------- Initial Angle ----------
  angle = atan2((float)ax, (float)az) * 180.0 / PI;

  lastTime = micros();


  // ---------- Serial Header ----------
  Serial.println(
    "Time(s),ax(g),ay(g),az(g),"
    "gx_filtered(deg/s),gy_filtered(deg/s),"
    "BiasY(deg/s),GyroCorrectedY(deg/s),"
    "GyroRate(deg/s),gz_filtered(deg/s)");


  // ---------- Watchdog ----------
  wdt_enable(WDTO_2S);

#endif
}


// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

#if CALIBRATION_MODE == 0

  int16_t ax, ay, az, gx, gy, gz;


  // ---------- Read MPU6050 ----------
  if (!readMPU(ax, ay, az, gx, gy, gz)) {

    Serial.println("Unable to read IMU. Check the I2C");

    stopMotors();
    // Abrupt blink Built-in LED (ON for 1s and OFF for 0.5s) for indecationg IMU failed.
      digitalWrite(LED_BUILTIN, HIGH);
      delay(1000);
      digitalWrite(LED_BUILTIN, LOW);
      delay(500);

    return;
  }

  wdt_reset();


  // ---------- Sampling Time ----------
  unsigned long now = micros();

  float dt = (now - lastTime) / 1000000.0;

  lastTime = now;

  if (dt <= 0 || dt > 0.1) {

    stopMotors();

    integral = 0;

    return;
  }


  // =================================================
  // 1. CONVERT RAW IMU DATA
  // =================================================

  // Accelerometer (g)
  float ax_g = ax / 16384.0;
  float ay_g = ay / 16384.0;
  float az_g = az / 16384.0;

  // Gyroscope (degree/second)
  float gx_ds = gx / 131.0;
  float gy_ds = gy / 131.0;
  float gz_ds = gz / 131.0;


  // =================================================
  // 2. INITIALIZE LOW PASS FILTERS
  // =================================================

  if (!filterInitialized) {

    ax_f = ax_g;
    ay_f = ay_g;
    az_f = az_g;

    gx_f = gx_ds;
    gy_f = gy_ds;
    gz_f = gz_ds;

    filterInitialized = true;
  }


  // =================================================
  // 3. ACCELEROMETER LOW PASS FILTER
  // =================================================

  ax_f = lowPassFilter(
    ax_g, ax_f, accelCutoff, dt);

  ay_f = lowPassFilter(
    ay_g, ay_f, accelCutoff, dt);

  az_f = lowPassFilter(
    az_g, az_f, accelCutoff, dt);


  // =================================================
  // 4. GYROSCOPE LOW PASS FILTER
  // =================================================

  gx_f = lowPassFilter(
    gx_ds, gx_f, gyroCutoff, dt);

  gy_f = lowPassFilter(
    gy_ds, gy_f, gyroCutoff, dt);

  gz_f = lowPassFilter(
    gz_ds, gz_f, gyroCutoff, dt);


  // =================================================
  // 5. GYROSCOPE BIAS CORRECTION
  // =================================================

  // Filtered gyro Y reading before bias correction
  float gyroRawY = gy_f;

  // Subtract manually calibrated bias
  float gyroCorrectedY = gyroRawY - gyroBias;

  // Apply direction sign
  float gyroRate = GYRO_SIGN * gyroCorrectedY;


  // =================================================
  // 6. ACCELEROMETER ANGLE
  // =================================================

  float accAngle = atan2(ax_f, az_f) * 180.0 / PI;


  // =================================================
  // 7. COMPLEMENTARY FILTER
  // =================================================

  float alpha = tauComplementary / (tauComplementary + dt);
  // float alpha = 0.99;
  // Serial.println(alpha);

  angle = alpha * (angle + gyroRate * dt) + (1.0 - alpha) * accAngle;


  // =================================================
  // 8. PID CONTROLLER
  // =================================================

  float error = angle - setpoint;

  float output = 0;

  bool fallen = abs(error) > 40;

  if (fallen) {

    stopMotors();

    integral = 0;

  } else {

    // ---------- Integral ----------
    integral = ff * integral + error * dt;

    // for integral windup we are limiting the abs value of I error within 100.
    // This 100 is a user defined value and if your bot need any other value the change it. (Do not change these 2 line of comment)
    integral = constrain(integral, -100, 100);
    

    // ---------- PID Output ----------
    output = Kp * error
             + Ki * integral
             + Kd * gyroRate;

    // ---------- Motor Control ----------
    setMotors((int)(output * MOTOR_DIR));
  }


  // =================================================
  // 9. SERIAL DEBUGGING
  // =================================================

#if DEBUG

  static unsigned long previousPrintTime = 0;

  unsigned long currentMillis = millis();

  if (currentMillis - previousPrintTime >= 200) {

    previousPrintTime += 200;

    float time_sec = previousPrintTime / 1000.0;

    Serial.print(time_sec, 1);
    Serial.print(",");

    Serial.print(ax_f, 3);
    Serial.print(",");

    Serial.print(ay_f, 3);
    Serial.print(",");

    Serial.print(az_f, 3);
    Serial.print(",");

    Serial.print(gx_f, 4);
    Serial.print(",");

    // Filtered gyro Y (before bias correction)
    Serial.print(gyroRawY, 4);
    Serial.print(",");

    // Applied bias
    Serial.print(gyroBias, 4);
    Serial.print(",");

    // Corrected gyro Y
    Serial.print(gyroCorrectedY, 4);
    Serial.print(",");

    // Corrected gyro Y after direction sign
    Serial.print(gyroRate, 4);
    Serial.print(",");

    Serial.println(gz_f, 4);
  }

#endif

#endif
}


// =====================================================
// LOW PASS FILTER
// =====================================================

float lowPassFilter(
  float current,
  float previous,
  float cutoff,
  float dt) {

  //float tau = 1.0 / (2.0 * PI * cutoff);

  //float alpha = tau / (tau + dt);

  float alpha_lp = 0.3;

  return alpha_lp * previous + (1.0 - alpha_lp) * current;
}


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
// GYROSCOPE CALIBRATION
// =====================================================

bool calibrateGyro() {

  const int samples = 5000;

  long sumX = 0;
  long sumY = 0;
  long sumZ = 0;

  int n = 0;

  Serial.println("Collecting gyro samples...");

  for (int i = 0; i < samples; i++) {

    int16_t ax, ay, az, gx, gy, gz;

    if (readMPU(ax, ay, az, gx, gy, gz)) {

      sumX += gx;
      sumY += gy;
      sumZ += gz;

      n++;
      digitalWrite(LED_BUILTIN, (n % 20 == 0));
    }

    delay(3);
  }

  // =================================================
  // CALCULATE GYROSCOPE BIAS
  // =================================================

  if (n > 0) {

    calibrationBiasX = (sumX / (float)n) / 131.0;
    calibrationBiasY = (sumY / (float)n) / 131.0;
    calibrationBiasZ = (sumZ / (float)n) / 131.0;

    // Update Y-axis gyro bias used by the controller
    gyroBias = calibrationBiasY;

    Serial.println();
    Serial.println("========== GYRO BIAS ==========");

    Serial.print("GYRO_BIAS_X = ");
    Serial.println(calibrationBiasX, 6);

    Serial.print("GYRO_BIAS_Y = ");
    Serial.println(calibrationBiasY, 6);

    Serial.print("GYRO_BIAS_Z = ");
    Serial.println(calibrationBiasZ, 6);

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
// MOTOR CONTROL
// =====================================================

void setMotors(int speed) {

  if (abs(speed) < 3) {

    stopMotors();

    return;
  }

  bool forward = speed > 0;

  int pwm = constrain(abs(speed) + minPWM, 0, 255);

  digitalWrite(IN1, forward);
  digitalWrite(IN2, !forward);

  digitalWrite(IN3, forward);
  digitalWrite(IN4, !forward);

  analogWrite(ENA, pwm * 0.97);
  analogWrite(ENB, pwm);
}


// =====================================================
// STOP MOTORS
// =====================================================

void stopMotors() {

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);

  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

// =====================================================
// SAVE GYROSCOPE BIAS TO EEPROM
// =====================================================

void saveGyroBias() {

  GyroCalibration data;

  data.magic = EEPROM_MAGIC;
  data.biasX = calibrationBiasX;
  data.biasY = calibrationBiasY;
  data.biasZ = calibrationBiasZ;

  EEPROM.put(EEPROM_ADDRESS, data);

  Serial.println("Gyroscope calibration saved to EEPROM.");
}


// =====================================================
// LOAD GYROSCOPE BIAS FROM EEPROM
// =====================================================

bool loadGyroBias() {

  GyroCalibration data;

  EEPROM.get(EEPROM_ADDRESS, data);

  // Check whether valid calibration exists
  if (data.magic != EEPROM_MAGIC || !isfinite(data.biasX) || !isfinite(data.biasY) || !isfinite(data.biasZ) || fabs(data.biasX) > 50 || fabs(data.biasY) > 50 || fabs(data.biasZ) > 50) {

    Serial.println("ERROR: No valid calibration in EEPROM!");
    return false;
  }

  calibrationBiasX = data.biasX;
  calibrationBiasY = data.biasY;
  calibrationBiasZ = data.biasZ;

  gyroBias = calibrationBiasY;

  return true;
}
