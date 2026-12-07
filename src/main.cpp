#include <Arduino.h>
#include "Sonar.h"
#include "ServoCtrl.h"
#include "Maze.h"
#include "Scanner.h"

#define motor_LB 6  // left back
#define motor_LF 11 // left forward
#define motor_RB 5  // right back
#define motor_RF 9  // right forward

#define RPM_1 3
#define RPM_2 2


const int READ_RPM_INTERVAL = 1000;
const unsigned long WHEEL_A_INTERVAL = 8000;
const unsigned long WHEEL_B_INTERVAL = 8000;

unsigned long startTime = 0;
unsigned long startTimeA = 0;
unsigned long startTimeB = 0;
unsigned long startTurningTime = 0;

float RPM_A = 0;
float RPM_B = 0;
volatile unsigned long RPM_counterA = 0;
volatile unsigned long RPM_counterB = 0;
volatile unsigned long pulse_counterA = 0;
volatile unsigned long pulse_counterB = 0;

const float WHEEL_DIAMETER = 5.0;        // in cm
const float WHEEL_WIDTH = 9.0;           // in cm
const float ROTATE_FACTOR_RIGHT = 3.0; // tune: bigger = turns more, smaller = turns less
const float ROTATE_FACTOR_LEFT = 2.9;  // tune: bigger = turns more, smaller = turns less
const int PULSES_PER_REVOLUTION = 20; // number of pulses per revolution of the wheel
const int MIN_SPEED_FORWARD = 160;    // minimum speed to prevent stalling
const int START_SPEED_FORWARD = 190;
const int MIN_SPEED_BACKWARD = 180;   // minimum speed to prevent stalling
const int START_SPEED_BACKWARD = 210; // speed to start the wheels at
const float TRIM_FORWARD = 0.87;      // .86, increasing will make it go right
const float TRIM_BACKWARD = 0.90;     // increasing will make it go right
const float CORRECTION_GAIN = 0;
const float MAX_CORRECTION = 15.0;   // maximum correction to apply to the speed of the faster wheel
const int CONTROL_INTERVAL = 20;     // interval in milliseconds to check and adjust the speed of the wheels
const int RAMP_PULSES = 15;          // number of pulses to ramp up the speed of the wheels
const int DRIVE_SPEED_FORWARD = 190; // speed to drive the wheels at
const int DRIVE_SPEED_BACKWARD = 210;
const int ROTATE_SPEED = 220; // speed to turn the wheels at
const int TURN_INNER_SPEED = 160;
const int TURN_OUTER_SPEED = 220;
const float TURN_CORRECTION = 3.0;
const float MAXIMUM_CORRECTION = 43.0;
const float SLOW_DOWN = 6.0;
const float TURN_FACTOR_LEFT = 1.0;
const float TURN_FACTOR_RIGHT = 1.0;
const float TURN_RIGHT = 33.7;
const float TURN_LEFT = 33.5;
const unsigned int STOP_DISTANCE = 15;
const unsigned long DRIVE_TIMEOUT = 5000;
const float CELL_SIZE = 50;
const int MAX_CELLS = 5;

const unsigned long TURN_TIMEOUT = 8000;

bool done = false;
int counter = 0;

void RPM_Calc();
void wheelCounterA();
void wheelCounterB();
void resetCounters();
void stopBothMotors();
void setMotors(int leftSpeed, int rightSpeed, bool forward);
void driveStraight(bool forward, float distance);
void rotate(bool right, float angle);
void arcTurn(bool right, float angle, float radius);
void driveUntilWall();
void executeMove(direction dir);

// const int MAX_SPEED = 0;
// read the wheels rpm, and correct the faster one to the slower one
void setup()
{
  pinMode(motor_LB, OUTPUT);
  pinMode(motor_LF, OUTPUT);
  pinMode(motor_RB, OUTPUT);
  pinMode(motor_RF, OUTPUT);
  pinMode(RPM_1, INPUT_PULLUP);
  pinMode(RPM_2, INPUT_PULLUP);
  
  ScannerSetup();
  attachInterrupt(digitalPinToInterrupt(RPM_1), wheelCounterA, RISING);
  attachInterrupt(digitalPinToInterrupt(RPM_2), wheelCounterB, RISING);

  Serial.begin(9600);
  Serial.println("Bluetooth connected!");
  startTime = millis();
  startTurningTime = millis();
  // delay(2000);
}

const float SQUARE_SIDE = 150.0;
const unsigned long STEP_PAUSE = 1500;
void loop()
{
  
  if (!done)
  {
    delay(2000);
    done = true;
  }
  
  if(counter < MAX_CELLS){
    walls wnow = scanWalls();
    direction dnow = decide(wnow);
    
    Serial.print(scannedDist[0]);
    Serial.print(" ");
    Serial.print(scannedDist[1]);
    Serial.print(" ");
    Serial.println(scannedDist[2]);

    executeMove(dnow);
    counter++;
  }else{
    stopBothMotors();
  }
  
}

void RPM_Calc()
{
  if (millis() - startTime > READ_RPM_INTERVAL)
  {
    noInterrupts();

    unsigned long temp1 = RPM_counterA;
    unsigned long temp2 = RPM_counterB;

    RPM_counterA = 0;
    RPM_counterB = 0;

    interrupts();

    RPM_A = (temp1 / 20.0) * (60000.0 / READ_RPM_INTERVAL);
    RPM_B = (temp2 / 20.0) * (60000.0 / READ_RPM_INTERVAL);

    /*
    Serial.print("RPM 1 ");
    Serial.print(RPM_A);
    Serial.print(" RPM 2 ");
    Serial.println(RPM_B);
    */
    startTime = millis();
  }
}

void resetCounters()
{
  noInterrupts();
  pulse_counterA = 0;
  pulse_counterB = 0;
  interrupts();
}

void stopBothMotors()
{
  analogWrite(motor_LF, 0);
  analogWrite(motor_RF, 0);
  analogWrite(motor_LB, 0);
  analogWrite(motor_RB, 0);
}

void setMotors(int leftSpeed, int rightSpeed, bool forward)
{
  if (forward)
  {
    analogWrite(motor_LB, 0);
    analogWrite(motor_RB, 0);
    analogWrite(motor_LF, leftSpeed);
    analogWrite(motor_RF, rightSpeed);
  }
  else
  {
    analogWrite(motor_LF, 0);
    analogWrite(motor_RF, 0);
    analogWrite(motor_LB, leftSpeed);
    analogWrite(motor_RB, rightSpeed);
  }
}

void driveStraight(bool forward, float distance)
{
  resetCounters();
  ScannerReset();
  float circumference = PI * WHEEL_DIAMETER;
  long targetPulses = (distance / circumference) * PULSES_PER_REVOLUTION;
  float trim = forward ? TRIM_FORWARD : TRIM_BACKWARD;
  unsigned long lastControlTime = millis();

  while (true)
  {
    ScannerUpdate(); // checking while driving
    if (millis() - lastControlTime >= CONTROL_INTERVAL)
    {
      lastControlTime = millis();
      if(scannedDist[1] < STOP_DISTANCE){ // checking the forward distance only
        stopBothMotors();
        return;
      }
      noInterrupts();

      long pulsesA = pulse_counterA;
      long pulsesB = pulse_counterB;

      interrupts();

      long average = (pulsesA + pulsesB) / 2;
      if (average >= targetPulses)
      {
        stopBothMotors();
        return;
      }
      float base_forward = DRIVE_SPEED_FORWARD;
      float base_backward = DRIVE_SPEED_BACKWARD;
      if (forward)
      {
        if (average < RAMP_PULSES)
        {
          base_forward = START_SPEED_FORWARD + (DRIVE_SPEED_FORWARD - START_SPEED_FORWARD) * (average / (float)RAMP_PULSES);
        }

        long remaining = targetPulses - average;

        if (remaining < RAMP_PULSES)
        {
          base_forward = MIN_SPEED_FORWARD + (DRIVE_SPEED_FORWARD - MIN_SPEED_FORWARD) * (remaining / (float)RAMP_PULSES);
        }
      }
      else
      {
        if (average < RAMP_PULSES)
        {
          base_backward = START_SPEED_BACKWARD + (DRIVE_SPEED_BACKWARD - START_SPEED_BACKWARD) * (average / (float)RAMP_PULSES);
        }

        long remaining = targetPulses - average;

        if (remaining < RAMP_PULSES)
        {
          base_backward = MIN_SPEED_BACKWARD + (DRIVE_SPEED_BACKWARD - MIN_SPEED_BACKWARD) * (remaining / (float)RAMP_PULSES);
        }
      }

      long diff = pulsesA - pulsesB;
      float correction = diff * CORRECTION_GAIN;
      correction = constrain(correction, -MAX_CORRECTION, MAX_CORRECTION);

      int leftSpeed;
      int rightSpeed;
      if (forward)
      {
        leftSpeed = base_forward * trim - correction;
        rightSpeed = base_forward + correction;
      }
      else
      {
        leftSpeed = base_backward * trim - correction;
        rightSpeed = base_backward + correction;
      }

      leftSpeed = constrain(leftSpeed, 0, 255);
      rightSpeed = constrain(rightSpeed, 0, 255);
      setMotors(leftSpeed, rightSpeed, forward);
    }
  }
}

void driveUntilWall()
{
  resetCounters();
  ScannerReset();
  float trim = TRIM_FORWARD;
  unsigned long lastControlTime = millis();
  unsigned long driveStart = millis();

  while (true)
  {
    
    ScannerUpdate(); // checking while driving 

    if (millis() - lastControlTime >= CONTROL_INTERVAL)
    {
      lastControlTime = millis();

      if(scannedDist[1] < STOP_DISTANCE){ // checking the forward distance only
        stopBothMotors();
        return;
      }
      if (millis() - driveStart >= DRIVE_TIMEOUT)
      {
        stopBothMotors();
        Serial.println("drive timeout");
        return;
      }

      noInterrupts();

      long pulsesA = pulse_counterA;
      long pulsesB = pulse_counterB;

      interrupts();

      long average = (pulsesA + pulsesB) / 2;
      float base_forward = DRIVE_SPEED_FORWARD;
      if (average < RAMP_PULSES)
      {
        base_forward = START_SPEED_FORWARD + (DRIVE_SPEED_FORWARD - START_SPEED_FORWARD) * (average / (float)RAMP_PULSES);
      }

      long diff = pulsesA - pulsesB;
      float correction = diff * CORRECTION_GAIN;
      correction = constrain(correction, -MAX_CORRECTION, MAX_CORRECTION);

      int leftSpeed;
      int rightSpeed;

      leftSpeed = base_forward * trim - correction;
      rightSpeed = base_forward + correction;

      leftSpeed = constrain(leftSpeed, 0, 255);
      rightSpeed = constrain(rightSpeed, 0, 255);
      setMotors(leftSpeed, rightSpeed, true);
    }
  }
}

void wheelCounterA()
{
  if (digitalRead(RPM_1) == LOW)
  {
    return;
  }
  if (micros() - startTimeA > WHEEL_A_INTERVAL)
  {
    startTimeA = micros();
    pulse_counterA++;
    RPM_counterA++;
  }
}

void wheelCounterB()
{
  if (digitalRead(RPM_2) == LOW)
  {
    return;
  }
  if (micros() - startTimeB > WHEEL_B_INTERVAL)
  {
    startTimeB = micros();
    pulse_counterB++;
    RPM_counterB++;
  }
}

void rotate(bool right, float angle)
{
  resetCounters();

  float factor = right ? ROTATE_FACTOR_RIGHT : ROTATE_FACTOR_LEFT;
  long target = (WHEEL_WIDTH * angle / 360) / WHEEL_DIAMETER * PULSES_PER_REVOLUTION * factor + 0.5;

  if (right)
  {
    analogWrite(motor_LB, 0);
    analogWrite(motor_RB, ROTATE_SPEED + 15);
    analogWrite(motor_LF, ROTATE_SPEED);
    analogWrite(motor_RF, 0);
  }
  else
  {
    analogWrite(motor_LB, ROTATE_SPEED);
    analogWrite(motor_RB, 0);
    analogWrite(motor_LF, 0);
    analogWrite(motor_RF, ROTATE_SPEED + 15);
  }

  unsigned long start = millis();
  bool leftDone = false;
  bool rightDone = false;

  while (!(leftDone && rightDone))
  {
    noInterrupts();
    long a = pulse_counterA;
    long b = pulse_counterB;
    interrupts();

    if (!leftDone && a >= target)
    {
      analogWrite(motor_LF, 0);
      analogWrite(motor_LB, 0);
      leftDone = true;
    }
    if (!rightDone && b >= target)
    {
      analogWrite(motor_RF, 0);
      analogWrite(motor_RB, 0);
      rightDone = true;
    }

    if (millis() - start > TURN_TIMEOUT)
    {
      Serial.println("turn timeout");
      break;
    }
  }
  stopBothMotors();
}

void arcTurn(bool right, float angle, float radius)
{
  resetCounters();

  if (angle <= 0)
  {
    return;
  }

  if (radius < WHEEL_WIDTH / 2.0)
  {
    Serial.println("Radius too small");
    return;
  }

  float factor = right ? TURN_FACTOR_RIGHT : TURN_FACTOR_LEFT;

  // angle in rad
  float angleRad = angle * PI / 180.0;
  float width = right ? TURN_RIGHT : TURN_LEFT;

  // distance wheel travels
  float outerDist = angleRad * (radius + width / 2.0);
  float innerDist = angleRad * (radius - width / 2.0);

  // distance - pulses
  float circumference = PI * WHEEL_DIAMETER;
  long outerTarget = (outerDist / circumference) * PULSES_PER_REVOLUTION * factor + 0.5;
  long innerTarget = (innerDist / circumference) * PULSES_PER_REVOLUTION * factor + 0.5;

  float ratio = innerDist / outerDist;

  unsigned long lastControlTime = millis();
  unsigned long turnStart = millis();

  while (true)
  {
    if (millis() - lastControlTime < CONTROL_INTERVAL)
    {
      continue;
    }

    lastControlTime = millis();

    noInterrupts();
    long pulsesA = pulse_counterA;
    long pulsesB = pulse_counterB;
    interrupts();

    long outer = right ? pulsesA : pulsesB;
    long inner = right ? pulsesB : pulsesA;

    if (outer >= outerTarget)
    {
      stopBothMotors();
      break;
    }

    if (millis() - turnStart >= TURN_TIMEOUT)
    {
      break;
    }

    float outerSpeed = TURN_OUTER_SPEED;
    long remaining = outerTarget - outer;

    if (remaining < SLOW_DOWN)
    {
      outerSpeed = TURN_INNER_SPEED + (TURN_OUTER_SPEED - TURN_INNER_SPEED) * (remaining / SLOW_DOWN);
    }

    float innerSpeed = outerSpeed * ratio;

    float expectedInner = outer * ratio;
    float error = expectedInner - inner;
    float correction = error * TURN_CORRECTION;
    correction = constrain(correction, -MAXIMUM_CORRECTION, MAXIMUM_CORRECTION);

    innerSpeed += correction;
    outerSpeed -= correction;

    // limits
    int innerPWM = constrain(innerSpeed, TURN_INNER_SPEED, 255);
    int outerPWM = constrain(outerSpeed, TURN_INNER_SPEED, 255);
    // radius == W/2 -> inner wheel should stand still
    if (ratio < 0.05)
    {
      innerPWM = 0;
    }

    if (right)
    {
      setMotors(outerPWM, innerPWM, true);
    }
    else
    {
      setMotors(innerPWM, outerPWM, true);
    }
  }

  stopBothMotors();

  // wait for coasting, then read final counts
  delay(300);
  noInterrupts();
  long finalA = pulse_counterA;
  long finalB = pulse_counterB;
  interrupts();
  long finalOuter = right ? finalA : finalB;
  long finalInner = right ? finalB : finalA;
  // debug

  Serial.print("Outer: ");
  Serial.print(finalOuter);
  Serial.print(" / ");
  Serial.print(outerTarget);
  Serial.print("  Inner: ");
  Serial.print(finalInner);
  Serial.print(" / ");
  Serial.print(innerTarget);
  Serial.print("  Ratio: ");
  Serial.println(ratio);
}

void executeMove(direction dir){
  switch (dir){
    case DIRECTION_RIGHT:
      rotate(true, 90);
      break;
    case DIRECTION_FRONT:
      break;
    case DIRECTION_LEFT:
      rotate(false, 90);
      break;
    case DIRECTION_TURN_AROUND:
      rotate(true, 180);
      break;
  }
  driveStraight(true, CELL_SIZE);
}