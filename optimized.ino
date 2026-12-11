
/*
  5 SENSOR PID LINE FOLLOWER
  Arduino UNO + L298N + HC-SR04

  FEATURES:
  - PID line following
  - Dashed line recovery
  - T-junction detection
  - Configurable junction turning
  - Ultrasonic obstacle detection

  BLACK = LOW
  WHITE = HIGH
*/

// =====================================
// MOTOR DRIVER
// =====================================

#define ENA 9
#define IN1 5
#define IN2 6

#define IN3 7
#define IN4 8
#define ENB 10

// =====================================
// IR SENSORS
// =====================================

#define S1 2
#define S2 3
#define S3 4
#define S4 13
#define S5 A0

#define LINE LOW

// =====================================
// ULTRASONIC
// =====================================

#define TRIG 11
#define ECHO 12

// =====================================
// SPEED SETTINGS
// =====================================

int baseSpeed = 75;
int maxSpeed = 130;

int minSpeed = 0;

// =====================================
// PID SETTINGS
// =====================================

float Kp = 22.0;
float Ki = 0.0;
float Kd = 12.0;

float error = 0;
float previousError = 0;
float integral = 0;
float correction = 0;

int lastDirection = 0;

// =====================================
// DASHED LINE SETTINGS
// =====================================

// How long to continue forward after
// losing the line.

unsigned long gapGraceTime = 120;

// Time allowed for searching.
unsigned long searchTime = 700;

unsigned long lastLineTime = 0;

int lastLeftSpeed = 0;
int lastRightSpeed = 0;

// =====================================
// JUNCTION SETTINGS
// =====================================

//  0 = STRAIGHT
//  1 = RIGHT
// -1 = LEFT

#define JUNCTION_TURN 0

unsigned long junctionForwardTime = 100;
unsigned long junctionCooldown = 500;

unsigned long lastJunctionTime = 0;

int junctionCounter = 0;

bool junctionLocked = false;

// =====================================
// OBSTACLE SETTINGS
// =====================================

int obstacleDistance = 12;

// =====================================
// MOTOR CONTROL
// =====================================

void setMotor(int leftSpeed, int rightSpeed) {

  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  // LEFT MOTOR

  if (leftSpeed >= 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
  }

  // RIGHT MOTOR

  if (rightSpeed >= 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  }

  analogWrite(ENA, abs(leftSpeed));
  analogWrite(ENB, abs(rightSpeed));
}

// =====================================
// STOP MOTORS
// =====================================

void stopMotors() {

  analogWrite(ENA, 0);
  analogWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// =====================================
// ULTRASONIC DISTANCE
// =====================================

int getDistance() {

  digitalWrite(TRIG, LOW);
  delayMicroseconds(3);

  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG, LOW);

  unsigned long duration =
    pulseIn(ECHO, HIGH, 18000);

  if (duration == 0) {
    return 999;
  }

  return duration * 0.0343 / 2;
}

// =====================================
// READ SENSORS
// =====================================

void readSensors(int sensor[]) {

  sensor[0] = digitalRead(S1);
  sensor[1] = digitalRead(S2);
  sensor[2] = digitalRead(S3);
  sensor[3] = digitalRead(S4);
  sensor[4] = digitalRead(S5);
}

// =====================================
// COUNT ACTIVE SENSORS
// =====================================

int countActive(int sensor[]) {

  int count = 0;

  for (int i = 0; i < 5; i++) {

    if (sensor[i] == LINE) {
      count++;
    }
  }

  return count;
}

// =====================================
// CALCULATE LINE ERROR
// =====================================

bool calculateError(int sensor[]) {

  int weights[5] = {
    -2000, -1000, 0, 1000, 2000
  };

  long weightedSum = 0;
  int activeSensors = 0;

  for (int i = 0; i < 5; i++) {

    if (sensor[i] == LINE) {

      weightedSum += weights[i];
      activeSensors++;
    }
  }

  if (activeSensors == 0) {
    return false;
  }

  error =
    (float)weightedSum /
    activeSensors / 1000.0;

  if (error < -0.1) {
    lastDirection = -1;
  }

  else if (error > 0.1) {
    lastDirection = 1;
  }

  return true;
}

// =====================================
// T-JUNCTION DETECTION
// =====================================

bool isJunction(int sensor[]) {

  int active = countActive(sensor);

  // Both outer sensors detect black.
  bool bothOuter =
    sensor[0] == LINE &&
    sensor[4] == LINE;

  // Four or five sensors detect black.
  bool wideLine = active >= 4;

  if (bothOuter || wideLine) {

    junctionCounter++;

  } else {

    junctionCounter = 0;
  }

  // Require repeated detection.
  if (junctionCounter >= 3) {

    if (!junctionLocked) {

      return true;
    }
  }

  return false;
}

// =====================================
// JUNCTION TURNING
// =====================================

void turnAtJunction(int direction) {

  Serial.println("JUNCTION DETECTED");

  stopMotors();

  delay(40);

  // Move through the intersection.
  setMotor(baseSpeed, baseSpeed);

  delay(junctionForwardTime);

  if (direction == 0) {

    Serial.println("GO STRAIGHT");

    return;
  }

  Serial.println(
    direction == 1 ?
    "TURN RIGHT" :
    "TURN LEFT"
  );

  // Reset PID history.
  integral = 0;
  previousError = 0;

  unsigned long turnStart = millis();

  // Minimum pivot duration.
  unsigned long minimumTurnTime = 130;

  // Maximum search duration.
  unsigned long maximumTurnTime = 900;

  while (millis() - turnStart < maximumTurnTime) {

    if (direction == 1) {

      // RIGHT TURN
      setMotor(85, -85);

    } else {

      // LEFT TURN
      setMotor(-85, 85);
    }

    int sensor[5];

    readSensors(sensor);

    unsigned long elapsed =
      millis() - turnStart;

    // Find the next line using the center sensor.
    if (elapsed >= minimumTurnTime &&
        sensor[2] == LINE) {

      break;
    }
  }

  stopMotors();

  delay(30);

  Serial.println("LINE REACQUIRED");

  previousError = 0;
  integral = 0;

  lastLineTime = millis();
}

// =====================================
// DASHED LINE RECOVERY
// =====================================

void recoverLine() {

  unsigned long lostTime =
    millis() - lastLineTime;

  // Stage 1:
  // Continue forward briefly.
  if (lostTime <= gapGraceTime) {

    setMotor(
      lastLeftSpeed,
      lastRightSpeed
    );

    return;
  }

  // Stage 2:
  // Search in the last known direction.

  if (lostTime <= gapGraceTime + searchTime) {

    if (lastDirection == -1) {

      // Search left.
      setMotor(-55, 75);

    }

    else if (lastDirection == 1) {

      // Search right.
      setMotor(75, -55);

    }

    else {

      setMotor(baseSpeed, baseSpeed);
    }

    return;
  }

  // Stage 3:
  // Stop if the line cannot be found.

  stopMotors();

  Serial.println("LINE LOST");
}

// =====================================
// PID LINE FOLLOWING
// =====================================

void lineFollowing() {

  int sensor[5];

  readSensors(sensor);

  // JUNCTION DETECTION
  if (isJunction(sensor)) {

    junctionLocked = true;

    junctionCounter = 0;

    lastJunctionTime = millis();

    turnAtJunction(JUNCTION_TURN);

    return;
  }

  // Release junction lock after cooldown.
  if (junctionLocked &&
      millis() - lastJunctionTime >= junctionCooldown) {

    junctionLocked = false;
  }

  // LINE DETECTION
  bool lineFound = calculateError(sensor);

  // DASHED LINE / LOST LINE
  if (!lineFound) {

    integral = 0;

    recoverLine();

    return;
  }

  // LINE FOUND
  lastLineTime = millis();

  // PID
  integral += error;

  integral = constrain(
    integral, -20, 20
  );

  float derivative =
    error - previousError;

  correction =
    Kp * error +
    Ki * integral +
    Kd * derivative;

  previousError = error;

  correction = constrain(
    correction, -100, 100
  );

  // MOTOR SPEED
  int leftSpeed =
    baseSpeed + correction;

  int rightSpeed =
    baseSpeed - correction;

  leftSpeed = constrain(
    leftSpeed, minSpeed, maxSpeed
  );

  rightSpeed = constrain(
    rightSpeed, minSpeed, maxSpeed
  );

  lastLeftSpeed = leftSpeed;
  lastRightSpeed = rightSpeed;

  setMotor(leftSpeed, rightSpeed);
}

// =====================================
// SETUP
// =====================================

void setup() {

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);

  pinMode(S1, INPUT);
  pinMode(S2, INPUT);
  pinMode(S3, INPUT);
  pinMode(S4, INPUT);
  pinMode(S5, INPUT);

  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  digitalWrite(TRIG, LOW);

  Serial.begin(9600);

  stopMotors();

  delay(1000);

  lastLineTime = millis();

  Serial.println("PID LINE FOLLOWER READY");
}

// =====================================
// MAIN LOOP
// =====================================

void loop() {

  // Obstacle detection
  int distance = getDistance();

  if (distance <= obstacleDistance) {

    stopMotors();

    Serial.println("OBSTACLE DETECTED");

    while (true) {
      delay(100);
    }
  }

  // Line following
  lineFollowing();

  delay(3);
}
