
/*
  PERABOTS'26 - NEUROBOTS
  Arduino UNO + L298N + 5 IR + HC-SR04 + TCS34725

  Features:
  - Five sensor PID line following
  - TCS34725 colour classification
  - Red = LEFT instruction
  - Blue = RIGHT instruction
  - Broken-line recovery
  - HC-SR04 distance measurement
  - Three-bit green LED output
  - Serial calibration and diagnostics

  IMPORTANT:
  This is a development controller. Competition route planning,
  cube inspection movements and final-grid navigation must be
  calibrated and tested before enabling them.
*/

#include <Wire.h>
#include <Adafruit_TCS34725.h>

// =====================================================
// 1. PIN CONFIGURATION
// =====================================================

// L298N
#define ENA 9
#define IN1 5
#define IN2 6

#define IN3 7
#define IN4 8
#define ENB 10

// Five IR sensors
#define IR_FL 2
#define IR_L  3
#define IR_C  4
#define IR_R  13
#define IR_FR A0

// Ultrasonic
#define US_TRIG 11
#define US_ECHO 12

// LEDs
#define LED_L A1
#define LED_M A2
#define LED_R A3

// =====================================================
// 2. CONFIGURATION
// =====================================================

// Your IR sensors output HIGH on black.
#define LINE_STATE HIGH

// Motor direction configuration.
// Change to -1 if a motor rotates backwards when commanded forward.
#define LEFT_MOTOR_POLARITY  1
#define RIGHT_MOTOR_POLARITY 1

// Initial motor settings. Calibrate on your robot.
int baseSpeed = 100;
int maxSpeed = 170;
int minSpeed = 0;

// Your robot curves right at equal PWM.
// A small right-side correction is an initial experiment.
int leftOffset = 0;
int rightOffset = 10;

// PID starting values. Tune on the actual track.
float Kp = 22.0;
float Ki = 0.0;
float Kd = 12.0;

// Sensor-to-colour-sensor distance not measured.
// Do not use it for timing calculations yet.
const float COLOR_SENSOR_OFFSET_CM = 0.0;

// HC-SR04 initial threshold from your readings:
// cube = 5 cm, empty = 13 cm.
const float CUBE_THRESHOLD_CM = 9.0;

// Sensor timeout
const unsigned long ULTRASONIC_TIMEOUT = 30000UL;

// Safety timeout for loss of line
const unsigned long LINE_LOST_TIMEOUT = 1200;

// Colour sensor
Adafruit_TCS34725 tcs(
  TCS34725_INTEGRATIONTIME_50MS,
  TCS34725_GAIN_4X
);

// =====================================================
// 3. ENUMS AND VARIABLES
// =====================================================

enum SurfaceColor {
  COLOR_UNKNOWN,
  COLOR_WHITE,
  COLOR_BLACK,
  COLOR_RED,
  COLOR_BLUE
};

enum TurnInstruction {
  TURN_NONE,
  TURN_LEFT,
  TURN_RIGHT
};

enum RobotMode {
  MODE_CALIBRATION,
  MODE_LINE_FOLLOW,
  MODE_STOPPED,
  MODE_ERROR
};

RobotMode robotMode = MODE_CALIBRATION;

TurnInstruction pendingTurn = TURN_NONE;

float lineError = 0;
float previousError = 0;
float integral = 0;

int lastLineDirection = 0;

unsigned long lastLineSeen = 0;
unsigned long lastColorRead = 0;
unsigned long lastDebugPrint = 0;

bool tcsAvailable = false;
bool junctionDetected = false;

// Cube pattern: left=4, middle=2, right=1
byte cubeLeft = 0;
byte cubeMiddle = 0;
byte cubeRight = 0;

// =====================================================
// 4. MOTOR CONTROL
// =====================================================

void setOneMotor(
  int pwmPin,
  int pinA,
  int pinB,
  int speedValue,
  int polarity
) {
  speedValue = constrain(speedValue, -255, 255);
  speedValue *= polarity;

  if (speedValue > 0) {
    digitalWrite(pinA, HIGH);
    digitalWrite(pinB, LOW);
  }
  else if (speedValue < 0) {
    digitalWrite(pinA, LOW);
    digitalWrite(pinB, HIGH);
  }
  else {
    digitalWrite(pinA, LOW);
    digitalWrite(pinB, LOW);
  }

  analogWrite(pwmPin, abs(speedValue));
}

void setMotors(int leftSpeed, int rightSpeed) {
  leftSpeed += leftOffset;
  rightSpeed += rightOffset;

  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  setOneMotor(
    ENA, IN1, IN2,
    leftSpeed, LEFT_MOTOR_POLARITY
  );

  setOneMotor(
    ENB, IN3, IN4,
    rightSpeed, RIGHT_MOTOR_POLARITY
  );
}

void stopMotors() {
  setMotors(0, 0);
}

void moveForward(int speedValue) {
  setMotors(speedValue, speedValue);
}

void pivotLeft(int speedValue) {
  setMotors(-speedValue, speedValue);
}

void pivotRight(int speedValue) {
  setMotors(speedValue, -speedValue);
}

// =====================================================
// 5. IR SENSOR READING
// =====================================================

bool readBlack(int pin) {
  return digitalRead(pin) == LINE_STATE;
}

void readIRSensors(bool s[5]) {
  s[0] = readBlack(IR_FL);
  s[1] = readBlack(IR_L);
  s[2] = readBlack(IR_C);
  s[3] = readBlack(IR_R);
  s[4] = readBlack(IR_FR);
}

void printIRValues() {
  bool s[5];
  readIRSensors(s);

  Serial.print("IR: ");

  for (int i = 0; i < 5; i++) {
    Serial.print(s[i] ? "1 " : "0 ");
  }

  Serial.println();
}

// =====================================================
// 6. PID LINE FOLLOWING
// =====================================================

bool calculateLineError(float &error) {
  bool s[5];
  readIRSensors(s);

  // Weights from far-left to far-right.
  const int weights[5] = {-2, -1, 0, 1, 2};

  int weightedTotal = 0;
  int activeSensors = 0;

  for (int i = 0; i < 5; i++) {
    if (s[i]) {
      weightedTotal += weights[i];
      activeSensors++;
    }
  }

  if (activeSensors == 0) {
    return false;
  }

  error = (float)weightedTotal / activeSensors;

  if (error < 0) lastLineDirection = -1;
  if (error > 0) lastLineDirection = 1;

  return true;
}

void followLinePID() {
  float error;

  if (!calculateLineError(error)) {
    if (millis() - lastLineSeen > LINE_LOST_TIMEOUT) {
      stopMotors();
      robotMode = MODE_ERROR;
      Serial.println("ERROR: LINE LOST");
      return;
    }

    // Short recovery using the last known direction.
    if (lastLineDirection < 0) {
      pivotLeft(65);
    }
    else if (lastLineDirection > 0) {
      pivotRight(65);
    }
    else {
      stopMotors();
    }

    return;
  }

  lastLineSeen = millis();

  integral += error;
  integral = constrain(integral, -30, 30);

  float derivative = error - previousError;

  float correction =
    Kp * error +
    Ki * integral +
    Kd * derivative;

  previousError = error;

  int leftSpeed =
    baseSpeed - (int)correction;

  int rightSpeed =
    baseSpeed + (int)correction;

  leftSpeed = constrain(
    leftSpeed, minSpeed, maxSpeed
  );

  rightSpeed = constrain(
    rightSpeed, minSpeed, maxSpeed
  );

  setMotors(leftSpeed, rightSpeed);
}

// =====================================================
// 7. COLOUR CLASSIFICATION
// =====================================================

SurfaceColor classifyColor(
  uint16_t r,
  uint16_t g,
  uint16_t b,
  uint16_t c
) {
  if (c < 2500) {
    return COLOR_BLACK;
  }

  // Red patch
  if (
    c >= 5000 &&
    r > (uint32_t)g * 2 &&
    r > (uint32_t)b * 2
  ) {
    return COLOR_RED;
  }

  // Blue patch
  if (
    c >= 5000 &&
    b > (uint32_t)r * 2 &&
    b > (uint32_t)g * 1.5
  ) {
    return COLOR_BLUE;
  }

  // White floor
  if (
    c >= 9000 &&
    r > 0 && g > 0 && b > 0 &&
    (uint32_t)r * 10 > (uint32_t)g * 6 &&
    (uint32_t)r * 10 < (uint32_t)g * 14 &&
    (uint32_t)b * 10 > (uint32_t)g * 5 &&
    (uint32_t)b * 10 < (uint32_t)g * 15
  ) {
    return COLOR_WHITE;
  }

  return COLOR_UNKNOWN;
}

SurfaceColor readSurfaceColor() {
  if (!tcsAvailable) {
    return COLOR_UNKNOWN;
  }

  uint16_t r, g, b, c;

  tcs.getRawData(&r, &g, &b, &c);

  return classifyColor(r, g, b, c);
}

void updateColorInstruction() {
  if (!tcsAvailable) return;

  if (millis() - lastColorRead < 80) return;

  lastColorRead = millis();

  SurfaceColor color = readSurfaceColor();

  if (color == COLOR_RED) {
    pendingTurn = TURN_LEFT;
  }
  else if (color == COLOR_BLUE) {
    pendingTurn = TURN_RIGHT;
  }
}

void printColorReading() {
  if (!tcsAvailable) {
    Serial.println("TCS34725 unavailable");
    return;
  }

  uint16_t r, g, b, c;
  tcs.getRawData(&r, &g, &b, &c);

  Serial.print("R=");
  Serial.print(r);
  Serial.print(" G=");
  Serial.print(g);
  Serial.print(" B=");
  Serial.print(b);
  Serial.print(" C=");
  Serial.println(c);
}

// =====================================================
// 8. JUNCTION DETECTION
// =====================================================

// This only detects a broad line pattern.
// It does NOT identify a specific junction or route.
bool detectBroadJunction() {
  bool s[5];
  readIRSensors(s);

  int count = 0;

  for (int i = 0; i < 5; i++) {
    if (s[i]) count++;
  }

  return count >= 4;
}

// A pending colour instruction is retained.
// Actual turning is deliberately not automatic here:
// the robot's sensor-to-junction timing and turn geometry
// still need physical calibration.
void handleJunction() {
  if (pendingTurn == TURN_NONE) {
    return;
  }

  Serial.print("Junction instruction pending: ");

  if (pendingTurn == TURN_LEFT) {
    Serial.println("LEFT");
  }
  else if (pendingTurn == TURN_RIGHT) {
    Serial.println("RIGHT");
  }

  // Do not execute an uncalibrated turn.
}

// =====================================================
// 9. ULTRASONIC DISTANCE
// =====================================================

float readUltrasonicCM() {
  digitalWrite(US_TRIG, LOW);
  delayMicroseconds(2);

  digitalWrite(US_TRIG, HIGH);
  delayMicroseconds(10);

  digitalWrite(US_TRIG, LOW);

  unsigned long duration = pulseIn(
    US_ECHO,
    HIGH,
    ULTRASONIC_TIMEOUT
  );

  if (duration == 0) {
    return -1;
  }

  return duration * 0.0343 / 2.0;
}

int detectCube() {
  float distance = readUltrasonicCM();

  if (distance < 0) {
    Serial.println("No ultrasonic echo");
    return -1;
  }

  Serial.print("Cube inspection distance: ");
  Serial.print(distance);
  Serial.println(" cm");

  return distance < CUBE_THRESHOLD_CM ? 1 : 0;
}

// =====================================================
// 10. CUBE BINARY AND LED OUTPUT
// =====================================================

void displayCubePattern() {
  digitalWrite(LED_L, cubeLeft);
  digitalWrite(LED_M, cubeMiddle);
  digitalWrite(LED_R, cubeRight);
}

byte getDecimalValue() {
  return
    (cubeLeft << 2) |
    (cubeMiddle << 1) |
    cubeRight;
}

void clearCubeLEDs() {
  digitalWrite(LED_L, LOW);
  digitalWrite(LED_M, LOW);
  digitalWrite(LED_R, LOW);
}

void printCubePattern() {
  Serial.print("Binary: ");

  Serial.print(cubeLeft);
  Serial.print(cubeMiddle);
  Serial.println(cubeRight);

  Serial.print("Decimal destination: ");
  Serial.println(getDecimalValue());
}

// =====================================================
// 11. SERIAL COMMANDS
// =====================================================

void processSerialCommands() {
  if (!Serial.available()) return;

  char command = Serial.read();

  switch (command) {
    case 's':
    case 'S':
      stopMotors();
      robotMode = MODE_STOPPED;
      Serial.println("Robot stopped");
      break;

    case 'g':
    case 'G':
      integral = 0;
      previousError = 0;
      lastLineSeen = millis();
      robotMode = MODE_LINE_FOLLOW;
      Serial.println("Line following enabled");
      break;

    case 'i':
    case 'I':
      printIRValues();
      break;

    case 'c':
    case 'C':
      printColorReading();
      break;

    case 'u':
    case 'U':
      Serial.println(readUltrasonicCM());
      break;

    case 'p':
    case 'P':
      printCubePattern();
      break;

    case '0':
      cubeLeft = 0;
      cubeMiddle = 0;
      cubeRight = 0;
      displayCubePattern();
      printCubePattern();
      break;

    case '1':
      cubeLeft = 1;
      cubeMiddle = 0;
      cubeRight = 1;
      displayCubePattern();
      printCubePattern();
      break;
  }
}

// =====================================================
// 12. SETUP
// =====================================================

void setup() {
  Serial.begin(9600);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(IR_FL, INPUT);
  pinMode(IR_L, INPUT);
  pinMode(IR_C, INPUT);
  pinMode(IR_R, INPUT);
  pinMode(IR_FR, INPUT);

  pinMode(US_TRIG, OUTPUT);
  pinMode(US_ECHO, INPUT);

  pinMode(LED_L, OUTPUT);
  pinMode(LED_M, OUTPUT);
  pinMode(LED_R, OUTPUT);

  stopMotors();
  clearCubeLEDs();

  Wire.begin();

  if (tcs.begin()) {
    tcsAvailable = true;
    Serial.println("TCS34725 detected");
  }
  else {
    tcsAvailable = false;
    Serial.println("WARNING: TCS34725 not detected");
  }

  lastLineSeen = millis();

  Serial.println();
  Serial.println("==============================");
  Serial.println(" PERABOTS'26 NEUROBOTS");
  Serial.println("==============================");
  Serial.println("Calibration mode");
  Serial.println("S = Stop");
  Serial.println("G = Start line following");
  Serial.println("I = Read IR sensors");
  Serial.println("C = Read colour sensor");
  Serial.println("U = Read ultrasonic");
  Serial.println("P = Print binary pattern");
  Serial.println("==============================");
}

// =====================================================
// 13. MAIN LOOP
// =====================================================

void loop() {
  processSerialCommands();

  if (robotMode == MODE_STOPPED ||
      robotMode == MODE_ERROR ||
      robotMode == MODE_CALIBRATION) {
    stopMotors();
    return;
  }

  if (robotMode == MODE_LINE_FOLLOW) {
    updateColorInstruction();

    bool broadJunction = detectBroadJunction();

    if (broadJunction && !junctionDetected) {
      junctionDetected = true;
      handleJunction();
    }

    if (!broadJunction) {
      junctionDetected = false;
    }

    followLinePID();
  }

  if (millis() - lastDebugPrint > 500) {
    lastDebugPrint = millis();

    Serial.print("Mode: ");
    Serial.print((int)robotMode);

    Serial.print(" | Pending turn: ");
    Serial.println((int)pendingTurn);
  }
}
