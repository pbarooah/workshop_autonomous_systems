#include <Wire.h>
#include <avr/wdt.h>

#define DEBUG 1         

// ---------- Pins ----------
const int ENA = 9;       
const int IN1 = 7;      
const int IN2 = 6;      
const int ENB = 10;      
const int IN3 = 5;
const int IN4 = 4;

// ---------- Tuning ----------
float Kp = 12.0;
float Ki = 0.03;
float Kd = 1.0;
float setpoint = 0.2;
int   minPWM = 40;
int   MOTOR_DIR = -1;     
int   GYRO_SIGN = -1;     


const int MPU_ADDR = 0x68;
float gyroBias = 0;
float angle = 0;
float integral = 0;
unsigned long lastTime;


void setup() {
  Serial.begin(115200);
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stopMotors();

  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(3000, true);   

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); Wire.write(0);
  Wire.endTransmission(true);

  Serial.println("Keep robot still: calibrating gyro...");
  delay(1000);
  calibrateGyro();

  int16_t ax, ay, az, gx, gy, gz;
  readMPU(ax, ay, az, gx, gy, gz);
  angle = atan2((float)ax, (float)az) * 180.0 / PI;
  lastTime = micros();
  
  // Print CSV Header for Excel
  Serial.println("Ready.");
  Serial.println("Time(s),ax(g),ay(g),az(g),gx(deg/s),gy(deg/s),gz(deg/s)");

  wdt_enable(WDTO_2S);            
}

void loop() {
  int16_t ax, ay, az, gx, gy, gz;
  
  if (!readMPU(ax, ay, az, gx, gy, gz)) {
    Serial.println("Unable to read IMU. Check the I2C");
    stopMotors();
    return;                          
  }
  wdt_reset(); // Resets the 2-second countdown

  unsigned long now = micros();
  float dt = (now - lastTime) / 1000000.0;
  lastTime = now;

  float gyroRate = GYRO_SIGN * ((gy / 131.0) - gyroBias);
  float accAngle = atan2((float)ax, (float)az) * 180.0 / PI;

  angle = 0.98 * (angle + gyroRate * dt) + 0.02 * accAngle;
  float error = angle - setpoint;

  float output = 0;
  bool fallen = abs(error) > 40;

  if (fallen) {
    stopMotors();
    integral = 0;
  } else {
    // integral += error * dt;
    integral = integral + error * dt;
    integral = constrain(integral, -50, 50);
    output = Kp * error + Ki * integral + Kd * gyroRate;
    setMotors((int)(output * MOTOR_DIR));
  }

#if DEBUG
  static unsigned long previousPrintTime = 0;
  unsigned long currentMillis = millis();
  
  // Print every 200ms (0.2 seconds)
  if (currentMillis - previousPrintTime >= 200) {
    previousPrintTime += 200; 
    
    float time_sec = previousPrintTime / 1000.0;
    
    float ax_g = ax / 16384.0;
    float ay_g = ay / 16384.0;
    float az_g = az / 16384.0;
    
    float gx_ds = gx / 131.0;
    float gy_ds = gy / 131.0;
    float gz_ds = gz / 131.0;

    Serial.print(time_sec, 1); Serial.print(","); 
    
    Serial.print(ax_g, 2); Serial.print(",");
    Serial.print(ay_g, 2); Serial.print(",");
    Serial.print(az_g, 2); Serial.print(",");
    Serial.print(gx_ds, 2); Serial.print(",");
    Serial.print(gy_ds, 2); Serial.print(",");
    Serial.println(gz_ds, 2);
  }
#endif
}

// ---------- Helpers ----------
bool readMPU(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 14, true) != 14) return false;
  
  ax = Wire.read() << 8 | Wire.read();
  ay = Wire.read() << 8 | Wire.read();
  az = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();             // temperature (skipped)
  gx = Wire.read() << 8 | Wire.read();  // gyro X
  gy = Wire.read() << 8 | Wire.read();  // gyro Y
  gz = Wire.read() << 8 | Wire.read();  // gyro Z
  return true;
}

void calibrateGyro() {
  long sum = 0;
  int n = 0;
  for (int i = 0; i < 500; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    if (readMPU(ax, ay, az, gx, gy, gz)) { sum += gy; n++; }
    delay(3);
  }
  if (n > 0) gyroBias = (sum / (float)n) / 131.0;
}

void setMotors(int speed) {
  if (abs(speed) < 3) {
    stopMotors();
    return;
  }
  bool forward = speed > 0;
  int pwm = constrain(abs(speed) + minPWM, 0, 255);

  digitalWrite(IN1, forward);  digitalWrite(IN2, !forward);
  digitalWrite(IN3, forward);  digitalWrite(IN4, !forward);
  analogWrite(ENA, pwm);
  analogWrite(ENB, pwm);
}

void stopMotors() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}