#include <Wire.h>

// ================= MOTOR PINS =================
const int PWM_A = 9;
const int INA_A = 8;
const int INB_A = 7;

const int PWM_B = 6;
const int INA_B = 5;
const int INB_B = 4;

// ================= CONTROL =================
const float TARGET_PITCH = 95.0;

// Main balance gains
float Kp = 10.0;
float Kd = 8.5;

// Slow trim correction for motor mismatch
float Ki = 0.2;

// ================= FILTER =================
const float ALPHA = 0.985;

const float RAD2DEG = 57.2958;
const float GYRO_SCALE = 1.0 / 131.0;

// ================= MOTOR MODEL =================
const int BASE_SPEED = 70;

// Minimum usable PWM before stall
const int MIN_PWM_A = 18;
const int MIN_PWM_B = 20;

// Maximum correction magnitude
const int MAX_CONTROL = 140;

// ================= SAFETY =================
const float KILL_ANGLE = 45.0;

// ================= PID STATE =================
float pitch = 0;

float integral = 0;

unsigned long lastTime = 0;

// ================= MOTOR =================
void driveMotorA(int pwm) {
  pwm = constrain(pwm, 0, 255);

  digitalWrite(INA_A, HIGH);
  digitalWrite(INB_A, LOW);

  analogWrite(PWM_A, pwm);
}

void driveMotorB(int pwm) {
  pwm = constrain(pwm, 0, 255);

  digitalWrite(INA_B, HIGH);
  digitalWrite(INB_B, LOW);

  analogWrite(PWM_B, pwm);
}

// ================= SETUP =================
void setup() {

  Serial.begin(115200);

  pinMode(PWM_A, OUTPUT);
  pinMode(INA_A, OUTPUT);
  pinMode(INB_A, OUTPUT);

  pinMode(PWM_B, OUTPUT);
  pinMode(INA_B, OUTPUT);
  pinMode(INB_B, OUTPUT);

  driveMotorA(0);
  driveMotorB(0);

  Wire.begin();
  Wire.setClock(400000);

  // Wake MPU6050
  Wire.beginTransmission(0x68);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission(true);

  // Gyro ±250 deg/s
  Wire.beginTransmission(0x68);
  Wire.write(0x1B);
  Wire.write(0x00);
  Wire.endTransmission(true);

  delay(1000);

  lastTime = micros();

  Serial.println("=== Differential Reaction Pendulum ===");
}

// ================= LOOP =================
void loop() {

  // ---------- TIME ----------
  unsigned long now = micros();

  float dt = (now - lastTime) / 1000000.0;

  lastTime = now;

  if (dt <= 0 || dt > 0.05)
    dt = 0.005;

  // ---------- MPU6050 ----------
  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  Wire.endTransmission(false);

  Wire.requestFrom(0x68, 14, true);

  int16_t AcX = Wire.read() << 8 | Wire.read();

  Wire.read(); Wire.read();

  int16_t AcZ = Wire.read() << 8 | Wire.read();

  Wire.read(); Wire.read();

  Wire.read(); Wire.read();

  int16_t GyY = Wire.read() << 8 | Wire.read();

  Wire.read(); Wire.read();

  // ---------- ANGLE ----------
  float accelPitch =
      atan2((float)-AcX, (float)AcZ) * RAD2DEG;

  float gyroRate =
      GyY * GYRO_SCALE;

  pitch =
      ALPHA * (pitch + gyroRate * dt)
    + (1.0 - ALPHA) * accelPitch;

  // ---------- ERROR ----------
  float error = TARGET_PITCH - pitch;

  // ---------- SAFETY ----------
  if (abs(error) > KILL_ANGLE) {

    integral = 0;

    driveMotorA(0);
    driveMotorB(0);

    pitch = accelPitch;

    return;
  }

  // ---------- INTEGRAL TRIM ----------
  // Slow compensation for motor mismatch

  integral += error * dt;

  integral = constrain(integral, -100.0, 100.0);

  float trim = Ki * integral;

  // ---------- MAIN CONTROL ----------
  // Use gyro directly for derivative

  float control =
        (Kp * error)
      - (Kd * gyroRate);

  control = constrain(
      control,
      -MAX_CONTROL,
       MAX_CONTROL
  );

  // ---------- DIFFERENTIAL MOTOR MIX ----------
  float motorA =
        BASE_SPEED
      - control
      - trim;

  float motorB =
        BASE_SPEED
      + control
      + trim;

  // ---------- STALL COMPENSATION ----------
  if (motorA > 0 && motorA < MIN_PWM_A)
    motorA = MIN_PWM_A;

  if (motorB > 0 && motorB < MIN_PWM_B)
    motorB = MIN_PWM_B;

  motorA = constrain(motorA, 5, 255);
  motorB = constrain(motorB, 5, 255);

  // ---------- OUTPUT ----------
  driveMotorA((int)motorA);
  driveMotorB((int)motorB);

  // ---------- DEBUG ----------
  static int debugCounter = 0;

  if (++debugCounter >= 20) {

    debugCounter = 0;

    Serial.print("Pitch:");
    Serial.print(pitch, 2);

    Serial.print(" Err:");
    Serial.print(error, 2);

    Serial.print(" Ctrl:");
    Serial.print(control, 2);

    Serial.print(" Trim:");
    Serial.print(trim, 2);

    Serial.print(" A:");
    Serial.print((int)motorA);

    Serial.print(" B:");
    Serial.print((int)motorB);

    Serial.print(" Time:");
    Serial.println(now);


  }
}