// Working code with sparkbee circuit diagram
// Updated 5-Dec-2026 2:30am by Subhadeep Paul (spaul99)

// *** NOTE: Code is fully working in my system and bot. Your bot might need a different set of PID parameters.

//  ====================================================================================== 
//      CHANGE LOG 
//  ====================================================================================== 

// - Changed the code structure : helper function -> setup function -> loop function

// - added integral Anti-windup design and removed the saturating integral term

// - Changed bias calculation to get bias for ax, gy, and az in place of gx, gy, gz. 
//    Reason: we are not using gx & gz so no point calculating those. 
//    Although, bias correction for ax, az are not applied in this version as that brings some unstability which needs to be resolved first before release.

// - Removed unnecessary codes/variables: Removed related codes for ay, gx, and gz so reduce unnecessary complexity

// - Refined DEBUG part to print necessary parameters only

// - Renamed a lot of variable names so that the parameters and variables are understandable by just looking at the name (atleast I think that way for now, some might still be named terribly)
//      example of renames: pwm -> control_input_pwm, setpoint -> ref_angle, angle -> tilt_angle, ... many more. check !!!

// - Added correction factor (MotorA_cf & MotorB_cf) for motor speed. In case of both motor having differance in speed change those parameters.

// - Callibration follows the previous EEPROM saving method: in CALIBRATION MODE the bias data will get saved in the EEPROM and in RUNNING MODE it will load the bias data from EEPROM

// - built-in LED is used as indicator so we can debug without serial monitor. Check each point of error or successcode. there is a way to view it in built-in LED.

// -------------------------------------------------------------- x --------------------------------------------------------------

#include <Wire.h>
#include <avr/wdt.h>
#include <math.h>
#include <EEPROM.h>

// =====================================================
// MODE SELECTION
// =====================================================
#define DEBUG 1

#define CALIBRATION_MODE 0
// 1 = CALIBRATION MODE. Calibration Data saved in EEPROM.
// 0 = RUNNING MODE. Calibration Data load from EEPROM.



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



// =====================================================
// MOTOR PINS & Parameters
// =====================================================

const int ENA = 5;
const int IN1 = 11;
const int IN2 = 10;

const int IN3 = 9;
const int IN4 = 8;
const int ENB = 6;

// Motor speed correction factor. Range: [0,1]
// If both have same max speed then use 1 for both and if one have higher speed then reduce its factor to match the slower motor's speed.
const float MotorA_cf = 1.0;
const float MotorB_cf = 0.97;

// =====================================================
// PID Parameters / variables
// =====================================================

float Kp = 30;
float Ki = 13.0;
float Kd = 2.1;


float integral = 0;

float ref_angle = 0.0;
float tilt_angle = 0.0;

uint8_t control_input_pwm = 0;
uint8_t prev_control_input = 0;

unsigned long lastTime;

int minPWM = 40;

int MOTOR_DIR = -1;
int GYRO_SIGN = -1;



// =====================================================
// MPU6050 IMU VARIABLES
// =====================================================

const int MPU_ADDR = 0x68;

float x_accBias = 0.0;
float y_gyroBias = 0.0;
float z_accBias = 0.0;

float ax_f = 0;
float az_f = 0;

float gy_f = 0;

bool filterInitialized = false;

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
// MOTOR CONTROL
// =====================================================

void setMotors(int speed) {

  if (abs(speed) < 3) {

    stopMotors();

    return;
  }

  bool forward = speed > 0;

  control_input_pwm = constrain(abs(speed) + minPWM, 0, 255);


  digitalWrite(IN1, forward);
  digitalWrite(IN2, !forward);

  digitalWrite(IN3, forward);
  digitalWrite(IN4, !forward);

  analogWrite(ENA, control_input_pwm * MotorA_cf);
  analogWrite(ENB, control_input_pwm * MotorB_cf);

  prev_control_input = control_input_pwm;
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
  data.AccBiasX = x_accBias;
  data.GyroBiasY = y_gyroBias;
  data.AccBiasZ = z_accBias;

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
if (data.magic != EEPROM_MAGIC || !isfinite(data.AccBiasX) || !isfinite(data.GyroBiasY) || !isfinite(data.AccBiasZ) || fabs(data.AccBiasX) > 50 || fabs(data.GyroBiasY) > 50 || fabs(data.AccBiasZ) > 50) {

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

    Serial.print("ACC_BIAS_X = ");
    Serial.println(x_accBias, 6);

    Serial.print("GYRO_BIAS_Y = ");
    Serial.println(y_gyroBias, 6);

    Serial.print("ACC_BIAS_Z = ");
    Serial.println(z_accBias, 6);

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
    // Abrupt blink Built-in LED (ON for 0.5s and OFF for 1.5s) for 2 times and turn ON LED
    // for indecationg Calibration Data not saved in EEPROM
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

  Serial.print("Acc Bias X: ");
  Serial.println(x_accBias, 6);

  Serial.print("Gyro Bias Y: ");
  Serial.println(y_gyroBias, 6);

  Serial.print("Acc Bias Z: ");
  Serial.println(z_accBias, 6);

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


  // ---------- Initial tilt angle ----------
  tilt_angle = atan2((float)ax, (float)az) * 180.0 / PI;

  lastTime = micros();


  // ---------- Serial Header ----------
  Serial.println(
    "Time(s),ax_filtered(g),az_filtered(g),gy_filtered(deg/s),gy_corrected(deg/s),tiltAngle_acc(deg), tilt_angle(deg), Control_input(pwm)");

  // ---------- Watchdog ----------
  wdt_enable(WDTO_2S);

#endif
}


// =====================================================
// MAIN LOOP
// =====================================================

void loop() {


  int16_t ax, ay, az, gx, gy, gz;


  // ---------- Read MPU6050 ----------
  if (!readMPU(ax, ay, az, gx, gy, gz)) {
    // Serial.println("Unable to read IMU. Check the I2C");
    // stopMotors();
    return;
  }

  wdt_reset();


  // ---------- Sampling Time ----------
  unsigned long now = micros();

  float dt = (now - lastTime) / 1000000.0;

  lastTime = now;

  if (dt <= 0) {
    // to handle time reg overflow
    stopMotors();

    integral = 0;

    return;
  }


  // =================================================
  // 1. CONVERT RAW IMU DATA
  // =================================================

  // Accelerometer (g)
  float ax_g = ax / 16384.0;

  float az_g = az / 16384.0;

  // Gyroscope (degree/second)
  float gy_ds = gy / 131.0;


  // =================================================
  // 2. INITIALIZE LOW PASS FILTERS
  // =================================================

  if (!filterInitialized) {

    ax_f = ax_g;
    az_f = az_g;

    gy_f = gy_ds;

    filterInitialized = true;
  }


  // =================================================
  // LOW PASS FILTER
  // =================================================

  ax_f = lowPassFilter(
    ax_g, ax_f, accelCutoff, dt);

  az_f = lowPassFilter(
    az_g, az_f, accelCutoff, dt);

  gy_f = lowPassFilter(
    gy_ds, gy_f, gyroCutoff, dt);




  // =================================================
  // BIAS CORRECTION
  // =================================================

  // Apply direction sign and bias correction
  float gy_corrected = GYRO_SIGN * (gy_f - y_gyroBias);

  float ax_corrected = ax_f; //- x_accBias;
  float az_corrected = az_f; //- z_accBias + 1; 

  // =================================================
  // 6. ACCELEROMETER ANGLE
  // =================================================

  float tiltAngle_acc = atan2(ax_corrected, az_corrected) * 180.0 / PI;


  // =================================================
  // 7. COMPLEMENTARY FILTER
  // =================================================

  float alpha = tauComplementary / (tauComplementary + dt);

  tilt_angle = alpha * (tilt_angle + gy_corrected * dt) + (1.0 - alpha) * tiltAngle_acc;


  // =================================================
  // 8. PID CONTROLLER
  // =================================================

  float error = tilt_angle - ref_angle;

  bool fallen = abs(error) > 40;

  if (fallen) {
    stopMotors();
    integral = 0;
  } else {

    // ---------- Integral ----------
    if (prev_control_input != 255) {
      integral = integral + error * dt;
    }

    // ---------- PID Output ----------
    float pid_output = Kp * error
                       + Ki * integral
                       + Kd * gy_corrected;

    // ---------- Motor Control ----------
    setMotors((int)(pid_output * MOTOR_DIR));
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

    Serial.print(az_f, 3);
    Serial.print(",");

    Serial.print(gy_f, 4);
    Serial.print(",");

    // Corrected gyro Y after direction sign and bias
    Serial.print(gy_corrected, 4);
    Serial.print(",");

    Serial.print(tiltAngle_acc);
    Serial.print(",");

    Serial.print(tilt_angle);
    Serial.print(",");

    Serial.println(control_input_pwm);
  }

#endif
}
