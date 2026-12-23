#include <Wire.h>
#include <math.h>

// ---------- Robot Parameters ----------
const float COUNTS_PER_REV = 450.0;
const float WHEEL_DIAMETER = 0.064;
const float WHEEL_TRACK = 0.180;

const float DIST_PER_COUNT =
  (PI * WHEEL_DIAMETER) / COUNTS_PER_REV;

const float DEG2RAD_F = 0.01745329252;
const float RAD2DEG_F = 57.29577951;

// ---------- Motor Pins ----------
const int LEFT_IN1 = 10;
const int LEFT_IN2 = 11;

const int RIGHT_IN1 = 12;
const int RIGHT_IN2 = 13;

// ---------- Motor Control (REVERSED) ----------
void leftForward() {
  digitalWrite(LEFT_IN1, LOW);
  digitalWrite(LEFT_IN2, HIGH);
}

void leftBackward() {
  digitalWrite(LEFT_IN1, HIGH);
  digitalWrite(LEFT_IN2, LOW);
}

void rightForward() {
  digitalWrite(RIGHT_IN1, LOW);
  digitalWrite(RIGHT_IN2, HIGH);
}

void rightBackward() {
  digitalWrite(RIGHT_IN1, HIGH);
  digitalWrite(RIGHT_IN2, LOW);
}

void stopMotors() {
  digitalWrite(LEFT_IN1, LOW);
  digitalWrite(LEFT_IN2, LOW);
  digitalWrite(RIGHT_IN1, LOW);
  digitalWrite(RIGHT_IN2, LOW);
}

void moveForward() {
  leftForward();
  rightForward();
}

void moveBackward() {
  leftBackward();
  rightBackward();
}

void turnLeft() {
  leftBackward();
  rightForward();
}

void turnRight() {
  leftForward();
  rightBackward();
}

// ---------- Serial Commands ----------
void readCommands() {
  while (Serial.available() > 0) {
    char command = Serial.read();

    switch (command) {
      case 'f':
      case 'F':
        moveForward();
        Serial.println(F("MOVING FORWARD"));
        break;

      case 'b':
      case 'B':
        moveBackward();
        Serial.println(F("MOVING BACKWARD"));
        break;

      case 'l':
      case 'L':
        turnLeft();
        Serial.println(F("TURNING LEFT"));
        break;

      case 'r':
      case 'R':
        turnRight();
        Serial.println(F("TURNING RIGHT"));
        break;

      case 's':
      case 'S':
        stopMotors();
        Serial.println(F("STOPPED"));
        break;
    }
  }
}

// ---------- Encoders ----------
volatile long count1 = 0;
volatile long count2 = 0;
volatile long count3 = 0;
volatile long count4 = 0;

volatile uint8_t lastPIND = 0;

// M1: Right rear D9/D8
ISR(PCINT0_vect) {
  uint8_t p = PINB;

  bool a = (p >> 1) & 1;
  bool b = (p >> 0) & 1;

  if (a == b) count1--;
  else count1++;
}

// M2: Left rear D7/D6
// M3: Right front D5/D4
// M4: Left front D3/D2
ISR(PCINT2_vect) {
  uint8_t p = PIND;
  uint8_t changed = (p ^ lastPIND) & 0b10101000;

  lastPIND = p;

  if (changed & (1 << 7)) {
    if (((p >> 7) & 1) == ((p >> 6) & 1))
      count2++;
    else count2--;
  }

  if (changed & (1 << 5)) {
    if (((p >> 5) & 1) == ((p >> 4) & 1))
      count3--;
    else count3++;
  }

  if (changed & (1 << 3)) {
    if (((p >> 3) & 1) == ((p >> 2) & 1))
      count4++;
    else count4--;
  }
}

// ---------- MPU6050 ----------
const uint8_t MPU_ADDR = 0x68;
const float GYRO_SENS = 65.5;

bool mpuOk = false;
float gyroZ_Bias = 0;

float filteredGyroZ = 0;
bool filterInitialized = false;

bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);

  return Wire.endTransmission() == 0;
}

bool readGyroZ(float &out) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47);

  if (Wire.endTransmission(false) != 0)
    return false;

  if (Wire.requestFrom((int)MPU_ADDR, 2) != 2)
    return false;

  uint8_t highByte = Wire.read();
  uint8_t lowByte = Wire.read();

  int16_t raw = (int16_t)(
    ((uint16_t)highByte << 8) | lowByte
  );

  out = (raw / GYRO_SENS) * DEG2RAD_F;

  return true;
}

// ---------- Odometry ----------
float posX = 0;
float posY = 0;
float yaw = 0;

float linearVelocity = 0;
float angularVelocity = 0;

long prev1 = 0;
long prev2 = 0;
long prev3 = 0;
long prev4 = 0;

unsigned long lastUpdate = 0;

const float GYRO_WEIGHT = 0.98;
const float ENCODER_WEIGHT = 0.02;

// ---------- Setup ----------
void setup() {
  Serial.begin(115200);
  Wire.begin();

#ifdef WIRE_HAS_TIMEOUT
  Wire.setWireTimeout(3000, true);
#endif

  // Encoder pins
  pinMode(8, INPUT_PULLUP);
  pinMode(9, INPUT_PULLUP);
  pinMode(2, INPUT_PULLUP);
  pinMode(3, INPUT_PULLUP);
  pinMode(4, INPUT_PULLUP);
  pinMode(5, INPUT_PULLUP);
  pinMode(6, INPUT_PULLUP);
  pinMode(7, INPUT_PULLUP);

  // Motor pins
  pinMode(LEFT_IN1, OUTPUT);
  pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT);
  pinMode(RIGHT_IN2, OUTPUT);

  stopMotors();

  lastPIND = PIND;

  PCICR |= (1 << PCIE0) | (1 << PCIE2);

  PCMSK0 |= (1 << PCINT1);

  PCMSK2 |= (1 << PCINT23) |
            (1 << PCINT21) |
            (1 << PCINT19);

  // MPU6050 initialization
  Serial.println(F("Starting MPU6050..."));

  mpuOk = mpuWrite(0x6B, 0x00);

  if (mpuOk)
    mpuOk = mpuWrite(0x1B, 0x08);

  if (mpuOk) {
    Serial.println(F("MPU6050 CONNECTED!"));
    Serial.println(F("Keep robot still for calibration"));

    delay(2000);

    float sum = 0;
    int n = 0;

    for (int i = 0; i < 2000; i++) {
      float gz;

      if (readGyroZ(gz)) {
        sum += gz;
        n++;
      }

      delay(5);
    }

    if (n > 0)
      gyroZ_Bias = sum / n;

    Serial.println(F("Calibration Complete!"));

    Serial.print(F("Bias: "));
    Serial.println(gyroZ_Bias, 6);

  } else {
    Serial.println(F("MPU NOT FOUND - Encoder mode"));
  }

  noInterrupts();

  prev1 = count1;
  prev2 = count2;
  prev3 = count3;
  prev4 = count4;

  interrupts();

  lastUpdate = micros();

  Serial.println(F("ODOMETRY STARTED"));
  Serial.println(F("Commands: F B L R S"));

  Serial.println(
    F("time_ms,posX,posY,yaw_deg,gyroZ_deg_s,count1,count2,count3,count4,linear_velocity_m_s,angular_velocity_rad_s")
  );
}

// ---------- Main Loop ----------
void loop() {

  readCommands();

  unsigned long now = micros();

  if ((unsigned long)(now - lastUpdate) < 50000)
    return;

  float dt = (now - lastUpdate) / 1000000.0;
  lastUpdate = now;

  long c1, c2, c3, c4;

  noInterrupts();

  c1 = count1;
  c2 = count2;
  c3 = count3;
  c4 = count4;

  interrupts();

  long dc1 = c1 - prev1;
  long dc2 = c2 - prev2;
  long dc3 = c3 - prev3;
  long dc4 = c4 - prev4;

  prev1 = c1;
  prev2 = c2;
  prev3 = c3;
  prev4 = c4;

  float rightCounts = (dc1 + dc3) / 2.0;
  float leftCounts = (dc2 + dc4) / 2.0;

  float dRight = rightCounts * DIST_PER_COUNT;
  float dLeft = leftCounts * DIST_PER_COUNT;

  float dS = (dRight + dLeft) / 2.0;

  float dThetaEncoder =
    (dRight - dLeft) / WHEEL_TRACK;

  // Read gyro
  float gz = 0;
  bool gyroReadOK = false;

  if (mpuOk) {
    gyroReadOK = readGyroZ(gz);

    if (gyroReadOK) {
      gz -= gyroZ_Bias;

      if (!filterInitialized) {
        filteredGyroZ = gz;
        filterInitialized = true;
      } else {
        filteredGyroZ =
          0.9 * filteredGyroZ + 0.1 * gz;
      }

      gz = filteredGyroZ;
    }
  }

  // Sensor fusion
  float dTheta;

  if (gyroReadOK) {
    dTheta =
      GYRO_WEIGHT * gz * dt +
      ENCODER_WEIGHT * dThetaEncoder;
  } else {
    dTheta = dThetaEncoder;
  }

  // Velocities
  linearVelocity = dS / dt;
  angularVelocity = dTheta / dt;

  // Position update
  float middleYaw = yaw + dTheta / 2.0;

  posX += dS * cos(middleYaw);
  posY += dS * sin(middleYaw);

  yaw += dTheta;

  while (yaw > PI)
    yaw -= 2.0 * PI;

  while (yaw < -PI)
    yaw += 2.0 * PI;

  // CSV Output
  Serial.print(millis());
  Serial.print(",");

  Serial.print(posX, 4);
  Serial.print(",");

  Serial.print(posY, 4);
  Serial.print(",");

  Serial.print(yaw * RAD2DEG_F, 2);
  Serial.print(",");

  if (gyroReadOK)
    Serial.print(gz * RAD2DEG_F, 5);
  else
    Serial.print("ERROR");

  Serial.print(",");
  Serial.print(c1);
  Serial.print(",");

  Serial.print(c2);
  Serial.print(",");

  Serial.print(c3);
  Serial.print(",");

  Serial.print(c4);
  Serial.print(",");

  Serial.print(linearVelocity, 4);
  Serial.print(",");

  Serial.println(angularVelocity, 4);
}
