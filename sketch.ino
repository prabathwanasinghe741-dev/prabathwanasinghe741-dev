
/*
  ==============================================
       NEUROBOTS - PERABOTS'26
       ARDUINO UNO AUTONOMOUS ROBOT CONTROLLER
  ==============================================

  HARDWARE:
  Arduino UNO
  L298N Motor Driver
  5 Digital IR Sensors
  HC-SR04 Ultrasonic Sensor
  TCS34725 Colour Sensor
  3 Green LEDs

  IR OUTPUT:
  HIGH = BLACK
  LOW  = WHITE

  COLOUR INSTRUCTIONS:
  RED  = LEFT
  BLUE = RIGHT

  CUBE VALUES:
  LEFT   = 4
  MIDDLE = 2
  RIGHT  = 1

  SERIAL COMMANDS:
  G = Start line following
  S = Stop motors
  I = Read IR sensors
  C = Read colour sensor
  U = Read ultrasonic sensor
  1 = Inspect left cube position
  2 = Inspect middle cube position
  3 = Inspect right cube position
  P = Print binary pattern
  R = Reset cube pattern
  T = Print pending colour instruction
*/

#include <Wire.h>
#include <Adafruit_TCS34725.h>

// ==============================================
// 1. MOTOR DRIVER PINS
// ==============================================

#define ENA 9
#define IN1 5
#define IN2 6

#define IN3 7
#define IN4 8
#define ENB 10

// ==============================================
// 2. FIVE IR SENSOR PINS
// ==============================================

#define IR_FL 2
#define IR_L  3
#define IR_C  4
#define IR_R  13
#define IR_FR A0

#define LINE_STATE HIGH

// ==============================================
// 3. ULTRASONIC SENSOR
// ==============================================

#define US_TRIG 11
#define US_ECHO 12

// ==============================================
// 4. GREEN LED PINS
// ==============================================

#define LED_L A1
#define LED_M A2
#define LED_R A3

// ==============================================
// 5. MOTOR CALIBRATION
// ==============================================

// Change polarity to -1 if a motor runs backwards
// when forward movement is commanded.

#define LEFT_POLARITY  1
#define RIGHT_POLARITY 1

int baseSpeed = 100;
int maximumSpeed = 170;

// Initial correction based on your rightward drift.
// This is not a final calibrated value.
int leftOffset = 0;
int rightOffset = 10;

// PID starting values
float Kp = 22.0;
float Ki = 0.0;
float Kd = 12.0;

// ==============================================
// 6. SENSOR CALIBRATION
// ==============================================

// Your ultrasonic measurements:
// Cube present = 5 cm
// Cube absent  = 13 cm

const float CUBE_THRESHOLD = 9.0;

// Ultrasonic timeout
const unsigned long ECHO_TIMEOUT = 30000UL;

// Stop if the line cannot be recovered
const unsigned long LINE_TIMEOUT = 1200;

// ==============================================
// 7. TCS34725 INITIALIZATION
// ==============================================

Adafruit_TCS34725 tcs(
  TCS34725_INTEGRATIONTIME_50MS,
  TCS34725_GAIN_4X
);

bool colourSensorReady = false;

// ==============================================
// 8. ROBOT STATES
// ==============================================

enum RobotState {
  STOPPED,
  LINE_FOLLOWING,
  LINE_LOST
};

enum Colour {
  UNKNOWN,
  WHITE,
  BLACK,
  RED,
  BLUE
};

enum Direction {
  NO_DIRECTION,
  LEFT_DIRECTION,
  RIGHT_DIRECTION
};

RobotState robotState = STOPPED;

Direction pendingDirection = NO_DIRECTION;

// ==============================================
// 9. PID VARIABLES
// ==============================================

float error = 0;
float previousError = 0;
float integral = 0;

int lastDirection = 0;

unsigned long lastLineTime = 0;
unsigned long lastColourTime = 0;

// ==============================================
// 10. CUBE VARIABLES
// ==============================================

byte leftCube = 0;
byte middleCube = 0;
byte rightCube = 0;

// ==============================================
// 11. MOTOR FUNCTIONS
// ==============================================

void controlMotor(
  int pwmPin,
  int inA,
  int inB,
  int speed,
  int polarity
) {
  speed = constrain(speed, -255, 255);
  speed *= polarity;

  if (speed > 0) {
    digitalWrite(inA, HIGH);
    digitalWrite(inB, LOW);
  }
  else if (speed < 0) {
    digitalWrite(inA, LOW);
    digitalWrite(inB, HIGH);
  }
  else {
    digitalWrite(inA, LOW);
    digitalWrite(inB, LOW);
  }

  analogWrite(pwmPin, abs(speed));
}

void setMotors(int leftSpeed, int rightSpeed) {

  // Apply correction only during forward movement.
  if (leftSpeed > 0) {
    leftSpeed += leftOffset;
  }

  if (rightSpeed > 0) {
    rightSpeed += rightOffset;
  }

  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  controlMotor(
    ENA, IN1, IN2,
    leftSpeed, LEFT_POLARITY
  );

  controlMotor(
    ENB, IN3, IN4,
    rightSpeed, RIGHT_POLARITY
  );
}

void stopMotors() {
  setMotors(0, 0);
}

void forward(int speed) {
  setMotors(speed, speed);
}

void pivotLeft(int speed) {
  setMotors(-speed, speed);
}

void pivotRight(int speed) {
  setMotors(speed, -speed);
}

// ==============================================
// 12. IR SENSOR FUNCTIONS
// ==============================================

bool readIR(int pin) {
  return digitalRead(pin) == LINE_STATE;
}

void getIRValues(bool sensor[5]) {

  sensor[0] = readIR(IR_FL);
  sensor[1] = readIR(IR_L);
  sensor[2] = readIR(IR_C);
  sensor[3] = readIR(IR_R);
  sensor[4] = readIR(IR_FR);
}

void printIR() {

  bool sensor[5];
  getIRValues(sensor);

  Serial.print("Far Left | Left | Centre | Right | Far Right: ");

  for (int i = 0; i < 5; i++) {
    Serial.print(sensor[i] ? "1 " : "0 ");
  }

  Serial.println();
}

// ==============================================
// 13. PID LINE FOLLOWING
// ==============================================

bool calculateError(float &result) {

  bool sensor[5];
  getIRValues(sensor);

  const int weights[5] = {
    -2, -1, 0, 1, 2
  };

  int total = 0;
  int active = 0;

  for (int i = 0; i < 5; i++) {

    if (sensor[i]) {
      total += weights[i];
      active++;
    }
  }

  if (active == 0) {
    return false;
  }

  result = (float)total / active;

  if (result < 0) lastDirection = -1;
  if (result > 0) lastDirection = 1;

  return true;
}

void followLine() {

  float currentError;

  if (!calculateError(currentError)) {

    if (millis() - lastLineTime > LINE_TIMEOUT) {

      stopMotors();
      robotState = LINE_LOST;

      Serial.println("LINE LOST - ROBOT STOPPED");

      return;
    }

    // Temporary low-speed recovery
    if (lastDirection == -1) {
      pivotLeft(65);
    }
    else if (lastDirection == 1) {
      pivotRight(65);
    }
    else {
      stopMotors();
    }

    return;
  }

  lastLineTime = millis();

  integral += currentError;
  integral = constrain(integral, -30, 30);

  float derivative = currentError - previousError;

  float correction =
    Kp * currentError +
    Ki * integral +
    Kd * derivative;

  previousError = currentError;

  // Positive error means line is on the right.
  int leftSpeed =
    baseSpeed + (int)correction;

  int rightSpeed =
    baseSpeed - (int)correction;

  leftSpeed = constrain(
    leftSpeed, 0, maximumSpeed
  );

  rightSpeed = constrain(
    rightSpeed, 0, maximumSpeed
  );

  setMotors(leftSpeed, rightSpeed);
}

// ==============================================
// 14. COLOUR CLASSIFICATION
// ==============================================

Colour classifyColour(
  uint16_t r,
  uint16_t g,
  uint16_t b,
  uint16_t c
) {

  // Black
  if (c < 2500) {
    return BLACK;
  }

  // Red
  if (
    c >= 5000 &&
    r > (uint32_t)g * 2 &&
    r > (uint32_t)b * 2
  ) {
    return RED;
  }

  // Blue
  if (
    c >= 5000 &&
    b > (uint32_t)r * 2 &&
    b > (uint32_t)g * 1.5
  ) {
    return BLUE;
  }

  // White
  if (
    c >= 9000 &&
    r > 0 && g > 0 && b > 0 &&
    (uint32_t)r * 10 > (uint32_t)g * 6 &&
    (uint32_t)r * 10 < (uint32_t)g * 14 &&
    (uint32_t)b * 10 > (uint32_t)g * 5 &&
    (uint32_t)b * 10 < (uint32_t)g * 15
  ) {
    return WHITE;
  }

  return UNKNOWN;
}

Colour readColour() {

  if (!colourSensorReady) {
    return UNKNOWN;
  }

  uint16_t r, g, b, c;

  tcs.getRawData(&r, &g, &b, &c);

  return classifyColour(r, g, b, c);
}

void updateColour() {

  if (!colourSensorReady) return;

  if (millis() - lastColourTime < 100) {
    return;
  }

  lastColourTime = millis();

  Colour colour = readColour();

  if (colour == RED) {
    pendingDirection = LEFT_DIRECTION;
  }

  else if (colour == BLUE) {
    pendingDirection = RIGHT_DIRECTION;
  }
}

void printColour() {

  if (!colourSensorReady) {
    Serial.println("TCS34725 NOT AVAILABLE");
    return;
  }

  uint16_t r, g, b, c;

  tcs.getRawData(&r, &g, &b, &c);

  Colour colour = classifyColour(r, g, b, c);

  Serial.print("R: ");
  Serial.print(r);

  Serial.print(" G: ");
  Serial.print(g);

  Serial.print(" B: ");
  Serial.print(b);

  Serial.print(" C: ");
  Serial.println(c);

  Serial.print("Classification: ");

  switch (colour) {

    case WHITE:
      Serial.println("WHITE");
      break;

    case BLACK:
      Serial.println("BLACK");
      break;

    case RED:
      Serial.println("RED - LEFT");
      break;

    case BLUE:
      Serial.println("BLUE - RIGHT");
      break;

    default:
      Serial.println("UNKNOWN");
      break;
  }
}

// ==============================================
// 15. ULTRASONIC FUNCTIONS
// ==============================================

float readDistance() {

  digitalWrite(US_TRIG, LOW);
  delayMicroseconds(2);

  digitalWrite(US_TRIG, HIGH);
  delayMicroseconds(10);

  digitalWrite(US_TRIG, LOW);

  unsigned long duration = pulseIn(
    US_ECHO,
    HIGH,
    ECHO_TIMEOUT
  );

  if (duration == 0) {
    return -1;
  }

  return duration * 0.0343 / 2.0;
}

int inspectCube() {

  float distance = readDistance();

  if (distance < 0) {
    Serial.println("NO ECHO");
    return -1;
  }

  Serial.print("Distance: ");
  Serial.print(distance);
  Serial.println(" cm");

  if (distance < CUBE_THRESHOLD) {
    Serial.println("CUBE DETECTED");
    return 1;
  }

  Serial.println("NO CUBE DETECTED");
  return 0;
}

// ==============================================
// 16. LED OUTPUT
// ==============================================

void updateLEDs() {

  digitalWrite(LED_L, leftCube);
  digitalWrite(LED_M, middleCube);
  digitalWrite(LED_R, rightCube);
}

void clearLEDs() {

  digitalWrite(LED_L, LOW);
  digitalWrite(LED_M, LOW);
  digitalWrite(LED_R, LOW);
}

byte calculateDecimal() {

  return
    (leftCube << 2) |
    (middleCube << 1) |
    rightCube;
}

void printBinary() {

  Serial.print("Binary: ");

  Serial.print(leftCube);
  Serial.print(middleCube);
  Serial.println(rightCube);

  Serial.print("Decimal: ");
  Serial.println(calculateDecimal());

  Serial.print("Destination: ");

  if (calculateDecimal() == 0) {
    Serial.println("No numbered destination");
  }
  else {
    Serial.println(calculateDecimal());
  }
}

// ==============================================
// 17. MANUAL CUBE POSITION INSPECTION
// ==============================================

// Run these commands only when the robot is
// correctly aligned with the corresponding position.
// This function does not move the robot.

void inspectLeftPosition() {

  Serial.println("Inspecting LEFT position");

  int result = inspectCube();

  if (result >= 0) {
    leftCube = result;
    updateLEDs();
    printBinary();
  }
}

void inspectMiddlePosition() {

  Serial.println("Inspecting MIDDLE position");

  int result = inspectCube();

  if (result >= 0) {
    middleCube = result;
    updateLEDs();
    printBinary();
  }
}

void inspectRightPosition() {

  Serial.println("Inspecting RIGHT position");

  int result = inspectCube();

  if (result >= 0) {
    rightCube = result;
    updateLEDs();
    printBinary();
  }
}

// ==============================================
// 18. SERIAL COMMANDS
// ==============================================

void serialCommands() {

  if (!Serial.available()) return;

  char command = Serial.read();

  switch (command) {

    case 'G':
    case 'g':

      integral = 0;
      previousError = 0;
      lastLineTime = millis();

      robotState = LINE_FOLLOWING;

      Serial.println("LINE FOLLOWING STARTED");
      break;

    case 'S':
    case 's':

      stopMotors();
      robotState = STOPPED;

      Serial.println("ROBOT STOPPED");
      break;

    case 'I':
    case 'i':
      printIR();
      break;

    case 'C':
    case 'c':
      printColour();
      break;

    case 'U':
    case 'u':

      Serial.print("Distance: ");
      Serial.print(readDistance());
      Serial.println(" cm");
      break;

    case '1':
      inspectLeftPosition();
      break;

    case '2':
      inspectMiddlePosition();
      break;

    case '3':
      inspectRightPosition();
      break;

    case 'P':
    case 'p':
      printBinary();
      break;

    case 'R':
    case 'r':

      leftCube = 0;
      middleCube = 0;
      rightCube = 0;

      clearLEDs();

      Serial.println("CUBE PATTERN RESET");
      printBinary();
      break;

    case 'T':
    case 't':

      Serial.print("Pending direction: ");

      if (pendingDirection == LEFT_DIRECTION) {
        Serial.println("LEFT");
      }
      else if (pendingDirection == RIGHT_DIRECTION) {
        Serial.println("RIGHT");
      }
      else {
        Serial.println("NONE");
      }

      break;
  }
}

// ==============================================
// 19. SETUP
// ==============================================

void setup() {

  Serial.begin(9600);

  // Motor pins
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // IR pins
  pinMode(IR_FL, INPUT);
  pinMode(IR_L, INPUT);
  pinMode(IR_C, INPUT);
  pinMode(IR_R, INPUT);
  pinMode(IR_FR, INPUT);

  // Ultrasonic
  pinMode(US_TRIG, OUTPUT);
  pinMode(US_ECHO, INPUT);

  // LEDs
  pinMode(LED_L, OUTPUT);
  pinMode(LED_M, OUTPUT);
  pinMode(LED_R, OUTPUT);

  stopMotors();
  clearLEDs();

  // TCS34725
  Wire.begin();

  if (tcs.begin()) {

    colourSensorReady = true;

    Serial.println("TCS34725 READY");

  }
  else {

    colourSensorReady = false;

    Serial.println("WARNING: TCS34725 NOT FOUND");
  }

  robotState = STOPPED;

  Serial.println();
  Serial.println("==================================");
  Serial.println(" NEUROBOTS - PERABOTS'26");
  Serial.println(" ARDUINO UNO ROBOT CONTROLLER");
  Serial.println("==================================");

  Serial.println("G = Start line following");
  Serial.println("S = Stop");
  Serial.println("I = IR readings");
  Serial.println("C = Colour readings");
  Serial.println("U = Ultrasonic reading");
  Serial.println("1 = Inspect left cube");
  Serial.println("2 = Inspect middle cube");
  Serial.println("3 = Inspect right cube");
  Serial.println("P = Print binary");
  Serial.println("R = Reset binary");
  Serial.println("T = Pending turn");

  Serial.println("==================================");
  Serial.println("ROBOT READY - MOTORS STOPPED");
}

// ==============================================
// 20. MAIN LOOP
// ==============================================

void loop() {

  serialCommands();

  if (robotState == STOPPED ||
      robotState == LINE_LOST) {

    stopMotors();
    return;
  }

  if (robotState == LINE_FOLLOWING) {

    updateColour();

    followLine();
  }
}
