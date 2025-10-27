/*
  FollowAxis_Day3.ino
  Magang GMRT - Day 3
  Nama : Gatier Ghighzaidel
  NIM  : 25-554878-TK-62523

  Deskripsi:
  - ESP32 membaca sensor MPU6050 (roll, pitch, yaw)
  - PIR mendeteksi gerakan eksternal
  - 5 servo bergerak sesuai aturan:
    * Roll (+/-)  → Servo1 & Servo2 bergerak melawan arah
    * Pitch (+/-) → Servo3 & Servo4 bergerak searah
    * Yaw (+/-)   → Servo5 mengikuti arah, lalu kembali setelah 1 detik
    * PIR aktif   → semua servo ke posisi alert, lalu kembali initial
*/

#include <Wire.h>
#include <ESP32Servo.h>
#include <math.h>

/* Pin Definitions */
const int servoPin1 = 13;
const int servoPin2 = 12;
const int servoPin3 = 14;
const int servoPin4 = 27;
const int servoPin5 = 26;
const int pirPin    = 34; // input PIR
const int sdaPin    = 21;
const int sclPin    = 22;
const int MPU_ADDR  = 0x68;

/* Servo Objects */
Servo s1, s2, s3, s4, s5;

/* MPU6050 Data */
int16_t ax, ay, az, gx, gy, gz;
float roll = 0, pitch = 0, yaw = 0;
float rollAcc, pitchAcc;

/* Control Variables */
int servoInitial = 90;
int alertPosition = 130;
int moveStep = 20;
float alpha = 0.98;
float dt = 0.01;
unsigned long prevTime = 0;
bool yawReturning = false;
unsigned long lastYawMoveTime = 0;

/* Helper Function */
int sClamp(int v) {
  return (v < 0) ? 0 : (v > 180 ? 180 : v);
}

void setup() {
  Serial.begin(115200);
  Wire.begin(sdaPin, sclPin);
  delay(100);

  // Wake up MPU6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);

  // Attach servos
  s1.attach(servoPin1);
  s2.attach(servoPin2);
  s3.attach(servoPin3);
  s4.attach(servoPin4);
  s5.attach(servoPin5);

  // Initial positions
  s1.write(servoInitial);
  s2.write(servoInitial);
  s3.write(servoInitial);
  s4.write(servoInitial);
  s5.write(servoInitial);

  pinMode(pirPin, INPUT);
  prevTime = millis();

  Serial.println("System initialized. Starting simulation...");
}

/* MPU6050 read raw data */
void readMPU6050Raw() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);
  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();
}

/* Compute roll & pitch */
void computeAccelAngles() {
  float a_x = ax / 16384.0;
  float a_y = ay / 16384.0;
  float a_z = az / 16384.0;
  rollAcc = atan2(a_y, a_z) * 180.0 / PI;
  pitchAcc = atan2(-a_x, sqrt(a_y*a_y + a_z*a_z)) * 180.0 / PI;
}

/* Compute gyro rates */
void computeGyroRates(float &gx_dps, float &gy_dps, float &gz_dps) {
  gx_dps = gx / 131.0;
  gy_dps = gy / 131.0;
  gz_dps = gz / 131.0;
}

/* Apply servo responses */
void applyResponses(float rollDeg, float pitchDeg, float yawRate) {
  static int p1 = servoInitial, p2 = servoInitial, p3 = servoInitial, p4 = servoInitial, p5 = servoInitial;
  float angleThresh = 5.0;

  // Roll → Servo 1 & 2 melawan arah
  if (fabs(rollDeg) > angleThresh) {
    if (rollDeg > 0) { p1 = sClamp(servoInitial - moveStep); p2 = sClamp(servoInitial - moveStep); }
    else { p1 = sClamp(servoInitial + moveStep); p2 = sClamp(servoInitial + moveStep); }
  } else { p1 = p2 = servoInitial; }
  s1.write(p1); s2.write(p2);

  // Pitch → Servo 3 & 4 searah
  if (fabs(pitchDeg) > angleThresh) {
    if (pitchDeg > 0) { p3 = sClamp(servoInitial + moveStep); p4 = sClamp(servoInitial + moveStep); }
    else { p3 = sClamp(servoInitial - moveStep); p4 = sClamp(servoInitial - moveStep); }
  } else { p3 = p4 = servoInitial; }
  s3.write(p3); s4.write(p4);

  // Yaw → Servo 5 mengikuti arah, lalu kembali
  if (fabs(yawRate) > 5.0) {
    if (yawRate > 0) p5 = sClamp(servoInitial + moveStep);
    else p5 = sClamp(servoInitial - moveStep);
    s5.write(p5);
    lastYawMoveTime = millis();
    yawReturning = true;
  } else if (yawReturning && (millis() - lastYawMoveTime) > 1000) {
    s5.write(servoInitial);
    yawReturning = false;
  }
}

/* PIR handler */
void handlePIR(bool pirState) {
  static bool inAlert = false;
  static unsigned long alertStart = 0;
  unsigned long alertDuration = 800;

  if (pirState && !inAlert) {
    inAlert = true;
    alertStart = millis();
    s1.write(alertPosition); s2.write(alertPosition);
    s3.write(alertPosition); s4.write(alertPosition);
    s5.write(alertPosition);
    Serial.println("⚠️ PIR Detected! Moving all servos to alert position.");
  }

  if (inAlert && (millis() - alertStart > alertDuration)) {
    s1.write(servoInitial); s2.write(servoInitial);
    s3.write(servoInitial); s4.write(servoInitial);
    s5.write(servoInitial);
    inAlert = false;
    Serial.println("Returning to initial position...");
  }
}

void loop() {
  unsigned long now = millis();
  dt = (now - prevTime) / 1000.0;
  prevTime = now;

  readMPU6050Raw();
  computeAccelAngles();

  float gx_dps, gy_dps, gz_dps;
  computeGyroRates(gx_dps, gy_dps, gz_dps);

  roll = alpha * (roll + gx_dps * dt) + (1 - alpha) * rollAcc;
  pitch = alpha * (pitch + gy_dps * dt) + (1 - alpha) * pitchAcc;
  yaw += gz_dps * dt;

  applyResponses(roll, pitch, gz_dps);
  handlePIR(digitalRead(pirPin) == HIGH);

  if (now % 1000 < 50) {
    Serial.printf("Roll: %.2f | Pitch: %.2f | GyroZ: %.2f\n", roll, pitch, gz_dps);
  }

  delay(10);
}
