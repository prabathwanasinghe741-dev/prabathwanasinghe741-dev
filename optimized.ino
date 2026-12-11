
/*
  5 SENSOR PID LINE FOLLOWER
  Arduino UNO + L298N + HC-SR04

  BLACK LINE = LOW
  WHITE FLOOR = HIGH
*/

// =====================================
// L298N MOTOR DRIVER
// =====================================

#define ENA 9
#define IN1 5
#define IN2 6

#define IN3 7
#define IN4 8
#define ENB 10

// =====================================
// 5 IR SENSORS
// =====================================

#define S1 2   // Far Left
#define S2 3   // Left
#define S3 4   // Center
#define S4 13  // Right
#define S5 A0  // Far Right

#define LINE HIGH

// =====================================
// ULTRASONIC SENSOR
// =====================================

#define TRIG 11
#define ECHO 12

// =====================================
// SETTINGS
// =====================================

int baseSpeed = 75;
int maxSpeed = 130;
int minSpeed = 0;

int obstacleDistance = 12;


float Kp = 22.0;
float Ki = 0.0;
float Kd = 12.0;

float error = 0;
float previousError = 0;
float integral = 0;
float derivative = 0;

float correction = 0;

int lastDirection = 0;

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

  unsigned long duration = pulseIn(ECHO, HIGH, 18000);

  if (duration == 0) {
    return 999;
  }

  return duration * 0.0343 / 2;
}

// =====================================
// READ IR SENSORS
// =====================================

void readSensors(int sensor[]) {

  sensor[0] = digitalRead(S1);
  sensor[1] = digitalRead(S2);
  sensor[2] = digitalRead(S3);
  sensor[3] = digitalRead(S4);
  sensor[4] = digitalRead(S5);
}

// =====================================
// CALCULATE LINE POSITION
// =====================================

bool calculateError(int sensor[]) {

  int weights[5] = { -2000, -1000, 0, 1000, 2000 };

  long weightedSum = 0;
  int activeSensors = 0;

  for (int i = 0; i < 5; i++) {

    if (sensor[i] == LINE) {

      weightedSum += weights[i];
      activeSensors++;
    }
  }

  // LINE DETECTED
  if (activeSensors > 0) {

    error = (float)weightedSum / activeSensors / 1000.0;

    if (error < -0.1) {
      lastDirection = -1;
    }

    else if (error > 0.1) {
      lastDirection = 1;
    }

    return true;
  }

  // LINE LOST
  return false;
}

// =====================================
// PID CONTROL
// =====================================

void lineFollowing() {

  int sensor[5];

  readSensors(sensor);

  bool lineFound = calculateError(sensor);

  // If line is lost, search in last known direction
  if (!lineFound) {

    integral = 0;

    if (lastDirection == -1) {
      setMotor(-65, 85);
    }

    else if (lastDirection == 1) {
      setMotor(85, -65);
    }

    else {
      stopMotors();
    }

    return;
  }

  // PID CALCULATION

  integral += error;

  integral = constrain(integral, -20, 20);

  derivative = error - previousError;

  correction =
    (Kp * error) + (Ki * integral) + (Kd * derivative);

  previousError = error;

  correction = constrain(correction, -100, 100);

  // MOTOR SPEED CALCULATION

  int leftSpeed = baseSpeed + correction;
  int rightSpeed = baseSpeed - correction;

  leftSpeed = constrain(leftSpeed, minSpeed, maxSpeed);
  rightSpeed = constrain(rightSpeed, minSpeed, maxSpeed);

  setMotor(leftSpeed, rightSpeed);
}

// =====================================
// SETUP
// =====================================

void setup() {

  // Motor pins
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);

  // IR sensors
  pinMode(S1, INPUT);
  pinMode(S2, INPUT);
  pinMode(S3, INPUT);
  pinMode(S4, INPUT);
  pinMode(S5, INPUT);

  // Ultrasonic
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  Serial.begin(9600);

  stopMotors();

  delay(1000);
}

// =====================================
// MAIN LOOP
// =====================================

void loop() {

  int distance = getDistance();

  // OBSTACLE DETECTION
  if (distance <= obstacleDistance) {

    stopMotors();

    Serial.println("Obstacle detected!");

    return;
  }

  // LINE FOLLOWING
  lineFollowing();

  delay(5);
}
