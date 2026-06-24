#include <Servo.h>
#include <Wire.h>
#include <MPU6050.h>

// ARDUINO - giu PID on dinh nhu code goc
// Nhan lenh tu LAPTOP qua USB Serial:
//   "rpm,servo\n"
// Vi du:
//   "90,50\n"
//
// Gui ve Pi/laptop:
//   rpmFiltered,gz,ay,obstacleFlag
// Vi du:
//   88,35,-120,1
//
// obstacleFlag:
//   1 = co vat can <= 25cm
//   0 = khong co vat can gan
//
// HC-SR04:
//   TRIG = D10
//   ECHO = D6
//
// MPU6050:
//   SDA = A4
//   SCL = A5

// ================= PIN =================
#define EN_Pin     5
#define DIR_F      9
#define DIR_B      8
#define ENC_A      2
#define LED_PIN    13
#define SERVO_PIN  11
#define HC_TRIG_PIN 10
#define HC_ECHO_PIN 6

// ================= MOTOR PARAM =================
#define PPR          11
#define GEAR_RATIO   35

#define SAMPLE_MS    15

// ================= SETPOINT =================
#define TARGET_RPM   0

// ================= PWM LIMIT =================
#define PWM_MIN      45
#define PWM_MAX      255
#define RPM_MIN      0
#define RPM_MAX      200

// ================= SERVO PARAM =================
#define STEER_CENTER 50
#define STEER_LEFT   0
#define STEER_RIGHT  100
#define DEFAULT_SERVO 50

// ================= SERIAL =================
#define BAUDRATE  115200
#define REPORT_MS 100

// ================= HC-SR04 =================
#define DIST_SAMPLE_MS       80
#define DIST_TIMEOUT_US      12000UL
#define DIST_INVALID_CM      999
#define MAX_OBSTACLE_DIST_CM 25

// ================= MPU6050 =================
#define MPU_ADDR 0x68
#define MPU_SAMPLE_MS 20

Servo steeringServo;
MPU6050 mpu;

int steeringAngle = STEER_CENTER;

// ================= ENCODER =================
volatile long encoderCount = 0;
long lastEncoderCount = 0;

// ================= PID PARAM =================
float Kp = 2.0;
float Ki = 0.6;
float Kd = 0.02;

// ================= PID VARIABLE =================
float setRPM = TARGET_RPM;
float currentRPM = 0;
float rpmFiltered = 0;

float error = 0;
float lastError = 0;
float integral = 0;
float derivative = 0;

float pidOutput = 0;
int pwmOutput = 0;

// ================= TIME =================
unsigned long lastSampleTime = 0;
unsigned long lastReportTime = 0;
unsigned long lastDistTime = 0;
unsigned long lastMPUTime = 0;

int distanceCm = DIST_INVALID_CM;
int obstacleFlag = 0;

// ================= MPU VARIABLE =================
bool    imu_ok    = false;
int16_t gz_offset = 0;    // offset gyro Z
int16_t ay_offset = 0;    // offset accel Y

int16_t gz_raw    = 0;    // Giá trị sau trừ offset gửi lên laptop
int16_t ay_raw    = 0;    // Giá trị sau trừ offset gửi lên laptop

// ================= SERIAL BUFFER =================
String serialBuf = "";

// ================= ENCODER ISR =================
void encoderISR() {
  encoderCount++;
}

// ================= MOTOR CONTROL =================
void motorForward(int pwm) {
  digitalWrite(DIR_F, HIGH);
  digitalWrite(DIR_B, LOW);

  pwm = constrain(pwm, 0, 255);
  analogWrite(EN_Pin, pwm);
}

void motorStop() {
  digitalWrite(DIR_F, LOW);
  digitalWrite(DIR_B, LOW);
  analogWrite(EN_Pin, 0);

  integral = 0;
  lastError = 0;
  derivative = 0;
  pidOutput = 0;
  pwmOutput = 0;
}

// ================= STEERING CONTROL =================
void setSteeringAngle(int angle) {
  angle = constrain(angle, STEER_LEFT, STEER_RIGHT);
  steeringAngle = angle;
  steeringServo.write(steeringAngle);
}

// ================= PARSE COMMAND FROM LAPTOP =================
void parseCommand(String cmd) {
  cmd.trim();

  if (cmd.length() == 0) return;

  int commaIndex = cmd.indexOf(',');
  if (commaIndex < 0) return;

  int rpmCmd = cmd.substring(0, commaIndex).toInt();
  int servoCmd = cmd.substring(commaIndex + 1).toInt();

  setRPM = constrain(rpmCmd, RPM_MIN, RPM_MAX);
  setSteeringAngle(servoCmd);

  digitalWrite(LED_PIN, !digitalRead(LED_PIN));
}

// ================= READ SERIAL NON-BLOCKING =================
void readSerialCommand() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\n') {
      parseCommand(serialBuf);
      serialBuf = "";
    }
    else if (c != '\r') {
      serialBuf += c;

      if (serialBuf.length() > 25) {
        serialBuf = "";
      }
    }
  }
}

// ================= HC-SR04 DISTANCE =================
int readDistanceCm() {
  digitalWrite(HC_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(HC_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(HC_TRIG_PIN, LOW);

  unsigned long duration = pulseIn(HC_ECHO_PIN, HIGH, DIST_TIMEOUT_US);

  if (duration == 0) {
    return DIST_INVALID_CM;
  }

  int cm = (int)(duration / 58UL);

  if (cm > 0 && cm <= MAX_OBSTACLE_DIST_CM) {
    return cm;
  }

  return DIST_INVALID_CM;
}

// ================= MPU6050 INIT =================
void initMPU6050() {
  Wire.begin();
  Wire.setClock(400000);   // I2C 400kHz giống file MPU trước

  mpu.initialize();
  imu_ok = mpu.testConnection();

  if (imu_ok) {
    // DLPF = 3: lọc nhiễu rung motor, phù hợp xe bám line
    mpu.setDLPFMode(3);

    // Gyro ±250 deg/s, độ nhạy 131 LSB/(deg/s)
    mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);

    // Accel ±2g, độ nhạy 16384 LSB/g
    mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);

    delay(100);

    // Hiệu chuẩn khi xe đứng yên
    calibrateIMU(200);
  }
}

// ================= CALIBRATE MPU6050 =================
void calibrateIMU(int n) {
  long gz_sum = 0;
  long ay_sum = 0;

  for (int i = 0; i < n; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

    gz_sum += gz;
    ay_sum += ay;

    delay(5);
  }

  gz_offset = (int16_t)(gz_sum / n);
  ay_offset = (int16_t)(ay_sum / n);
}

// ================= MPU6050 READ DATA =================
void readMPU6050Data() {
  if (!imu_ok) return;

  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  // Trừ offset đã đo lúc xe đứng yên
  gz_raw = gz - gz_offset;
  ay_raw = ay - ay_offset;
}

// ================= SETUP =================
void setup() {
  pinMode(EN_Pin, OUTPUT);
  pinMode(DIR_F, OUTPUT);
  pinMode(DIR_B, OUTPUT);
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  pinMode(HC_TRIG_PIN, OUTPUT);
  pinMode(HC_ECHO_PIN, INPUT);
  digitalWrite(HC_TRIG_PIN, LOW);

  attachInterrupt(digitalPinToInterrupt(ENC_A), encoderISR, RISING);

  steeringServo.attach(SERVO_PIN);
  setSteeringAngle(STEER_CENTER);

  motorStop();

  Serial.begin(BAUDRATE);
  serialBuf.reserve(32);

  initMPU6050();

  setRPM = TARGET_RPM;

  Serial.println("READY");
}

// ================= LOOP =================
void loop() {
  unsigned long now = millis();

  // 1. Doc lenh tu laptop
  readSerialCommand();

  // 2. PID speed control
  if (now - lastSampleTime >= SAMPLE_MS) {
    lastSampleTime = now;

    noInterrupts();
    long countNow = encoderCount;
    interrupts();

    long pulseDiff = countNow - lastEncoderCount;
    lastEncoderCount = countNow;

    currentRPM = (float)pulseDiff * 60000.0 / (PPR * GEAR_RATIO * SAMPLE_MS);

    rpmFiltered = 0.7 * rpmFiltered + 0.3 * currentRPM;

    error = setRPM - rpmFiltered;

    float dt = SAMPLE_MS / 1000.0;

    integral += error * dt;
    integral = constrain(integral, -80, 80);

    derivative = (error - lastError) / dt;
    lastError = error;

    pidOutput = Kp * error + Ki * integral + Kd * derivative;

    pwmOutput = (int)pidOutput;

    if (setRPM > 0) {
      pwmOutput = constrain(pwmOutput, PWM_MIN, PWM_MAX);
      motorForward(pwmOutput);
    } else {
      pwmOutput = 0;
      motorStop();
    }

    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
  }

  // 3. Doc khoang cach HC-SR04 va doi sang co vat can 0/1
  if (now - lastDistTime >= DIST_SAMPLE_MS) {
    lastDistTime = now;
    distanceCm = readDistanceCm();

    if (distanceCm > 0 && distanceCm <= MAX_OBSTACLE_DIST_CM) {
      obstacleFlag = 1;
    } else {
      obstacleFlag = 0;
    }
  }

  // 4. Doc IMU (Gia tốc Y và Gyro Z) tu MPU6050
  if (now - lastMPUTime >= MPU_SAMPLE_MS) {
    lastMPUTime = now;
    readMPU6050Data();
  }

  // 5. Gui chuỗi định dạng mới về Laptop: "rpmFiltered,gz_raw,ay_raw,obstacleFlag\n"
  if (now - lastReportTime >= REPORT_MS) {
    lastReportTime = now;

    Serial.print((int)rpmFiltered);
    Serial.print(",");
    Serial.print(gz_raw);   // Gyro Z
    Serial.print(",");
    Serial.print(ay_raw);   // Accel Y
    Serial.print(",");
    Serial.println(obstacleFlag); // 1 = co vat can <= 25cm, 0 = khong co
  }
}