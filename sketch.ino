
#include <Arduino.h>

// =====================================
// NEUROBOTS - MAZE LINE FOLLOWER
// Arduino UNO + L298N + 5 IR + HC-SR04
// =====================================

// MOTOR DRIVER
#define ENA 9
#define IN1 5
#define IN2 6
#define IN3 7
#define IN4 8
#define ENB 10

// IR SENSORS
#define S1 2
#define S2 3
#define S3 4
#define S4 13
#define S5 A0

#define LINE LOW

// ULTRASONIC
#define TRIG 11
#define ECHO 12

// LEDs
#define LED_LEFT A1
#define LED_MIDDLE A2
#define LED_RIGHT A3

// =====================================
// TUNING
// =====================================

int BASE_SPEED = 85;
int TURN_SPEED = 85;
int MAX_SPEED = 130;

float KP = 20.0;
float KD = 10.0;

int lastError = 0;

const unsigned long DEAD_END_TIME = 650;
const unsigned long TURN_TIMEOUT = 1200;
const unsigned long UTURN_TIMEOUT = 1800;

const int OBSTACLE_DISTANCE = 12;

// Junction timing
const unsigned long JUNCTION_FORWARD_TIME = 180;

// =====================================
// SENSOR VARIABLES
// =====================================

int s[5];

void readIR() {
  s[0] = digitalRead(S1);
  s[1] = digitalRead(S2);
  s[2] = digitalRead(S3);
  s[3] = digitalRead(S4);
  s[4] = digitalRead(S5);
}

bool black(int i) {
  return s[i] == LINE;
}

int blackCount() {
  int count = 0;

  for (int i = 0; i < 5; i++) {
    if (black(i)) count++;
  }

  return count;
}

bool anyLine() {
  return blackCount() > 0;
}

// =====================================
// MOTOR CONTROL
// =====================================

void leftMotor(int speed) {
  speed = constrain(speed, -255, 255);

  if (speed >= 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
  }

  analogWrite(ENA, abs(speed));
}

void rightMotor(int speed) {
  speed = constrain(speed, -255, 255);

  if (speed >= 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  }

  analogWrite(ENB, abs(speed));
}

void stopRobot() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void forward(int speed) {
  leftMotor(speed);
  rightMotor(speed);
}

void backward(int speed) {
  leftMotor(-speed);
  rightMotor(-speed);
}

void rotateLeft() {
  leftMotor(-TURN_SPEED);
  rightMotor(TURN_SPEED);
}

void rotateRight() {
  leftMotor(TURN_SPEED);
  rightMotor(-TURN_SPEED);
}

// =====================================
// ULTRASONIC
// =====================================

long distanceCM() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(3);

  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG, LOW);

  unsigned long duration =
    pulseIn(ECHO, HIGH, 25000UL);

  if (duration == 0) return 999;

  return duration * 0.0343 / 2;
}

bool obstacle() {
  long d = distanceCM();
  return d < OBSTACLE_DISTANCE;
}

// =====================================
// LINE FOLLOWING
// =====================================

int getError() {
  readIR();

  int weights[5] = {-4, -2, 0, 2, 4};

  int total = 0;
  int count = 0;

  for (int i = 0; i < 5; i++) {
    if (black(i)) {
      total += weights[i];
      count++;
    }
  }

  if (count == 0) return lastError;

  return total / count;
}

void followLine() {
  int error = getError();

  int derivative = error - lastError;

  int correction = KP * error + KD * derivative;

  int leftSpeed = BASE_SPEED + correction;
  int rightSpeed = BASE_SPEED - correction;

  leftSpeed = constrain(leftSpeed, 0, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, 0, MAX_SPEED);

  leftMotor(leftSpeed);
  rightMotor(rightSpeed);

  lastError = error;
}

// =====================================
// JUNCTION DETECTION
// =====================================

bool leftAvailable() {
  readIR();
  return black(0);
}

bool rightAvailable() {
  readIR();
  return black(4);
}

bool straightAvailable() {
  readIR();
  return black(2);
}

bool junctionDetected() {
  readIR();

  // Wide black area or both outer sensors
  if (blackCount() >= 4) return true;

  if (black(0) && black(4)) return true;

  return false;
}

// =====================================
// TURN CONTROL
// =====================================

bool findCenterLine(unsigned long timeout) {
  unsigned long start = millis();

  while (millis() - start < timeout) {
    readIR();

    if (black(2)) {
      stopRobot();
      delay(100);
      lastError = 0;
      return true;
    }
  }

  stopRobot();
  return false;
}

bool turnLeft() {
  stopRobot();
  delay(100);

  rotateLeft();

  bool found = findCenterLine(TURN_TIMEOUT);

  stopRobot();
  return found;
}

bool turnRight() {
  stopRobot();
  delay(100);

  rotateRight();

  bool found = findCenterLine(TURN_TIMEOUT);

  stopRobot();
  return found;
}

bool turnAround() {
  stopRobot();
  delay(100);

  rotateRight();

  bool found = findCenterLine(UTURN_TIMEOUT);

  stopRobot();
  return found;
}

// =====================================
// BRANCH SELECTION
// =====================================

// 0 = LEFT
// 1 = STRAIGHT
// 2 = RIGHT

byte triedBranches = 0;

bool tryNextBranch() {
  stopRobot();
  delay(100);

  readIR();

  // LEFT
  if (!(triedBranches & 0b001) && leftAvailable()) {
    triedBranches |= 0b001;

    if (turnLeft()) return true;
  }

  // STRAIGHT
  if (!(triedBranches & 0b010) && straightAvailable()) {
    triedBranches |= 0b010;

    forward(BASE_SPEED);
    delay(JUNCTION_FORWARD_TIME);

    return true;
  }

  // RIGHT
  if (!(triedBranches & 0b100) && rightAvailable()) {
    triedBranches |= 0b100;

    if (turnRight()) return true;
  }

  return false;
}

// =====================================
// DEAD END
// =====================================

unsigned long noLineSince = 0;

void handleDeadEnd() {
  stopRobot();
  delay(150);

  Serial.println("DEAD END");

  // Turn around and search for the previous path
  if (!turnAround()) {
    stopRobot();
    Serial.println("RETURN LINE NOT FOUND");
    while (true) stopRobot();
  }

  // Follow the line in reverse direction
  // until the previous junction is reached.
  unsigned long start = millis();
  bool reachedJunction = false;

  while (millis() - start < 5000) {
    if (obstacle()) {
      stopRobot();
      return;
    }

    followLine();

    if (junctionDetected()) {
      stopRobot();
      reachedJunction = true;
      break;
    }
  }

  if (!reachedJunction) {
    stopRobot();
    Serial.println("PARENT JUNCTION NOT FOUND");
    while (true) stopRobot();
  }

  // This prototype resets the branch choices.
  // A full maze solver needs a per-junction memory stack.
  triedBranches = 0;

  stopRobot();
  delay(150);
}

// =====================================
// SETUP
// =====================================

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(S1, INPUT);
  pinMode(S2, INPUT);
  pinMode(S3, INPUT);
  pinMode(S4, INPUT);
  pinMode(S5, INPUT);

  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  pinMode(LED_LEFT, OUTPUT);
  pinMode(LED_MIDDLE, OUTPUT);
  pinMode(LED_RIGHT, OUTPUT);

  stopRobot();

  Serial.begin(9600);

  delay(1000);
}

// =====================================
// MAIN LOOP
// =====================================

bool junctionLocked = false;

void loop() {

  // Obstacle protection
  if (obstacle()) {
    stopRobot();
    return;
  }

  readIR();

  // Dead-end detection
  if (!anyLine()) {
    if (noLineSince == 0) {
      noLineSince = millis();
    }

    if (millis() - noLineSince > DEAD_END_TIME) {
      handleDeadEnd();
      noLineSince = 0;
    }

    return;
  }

  noLineSince = 0;

  // Junction detection
  if (junctionDetected() && !junctionLocked) {
    stopRobot();
    delay(100);

    junctionLocked = true;

    if (!tryNextBranch()) {
      handleDeadEnd();
    }

    return;
  }

  // Unlock after leaving junction
  if (junctionLocked && blackCount() < 3) {
    junctionLocked = false;
  }

  followLine();
}
