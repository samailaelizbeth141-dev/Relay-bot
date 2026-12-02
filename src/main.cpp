#include <Arduino.h>

#define MOTOR_A1 10   // Left forward
#define MOTOR_A2 11   // Left backward (moved from 9)
#define MOTOR_B1 5    // Right forward
#define MOTOR_B2 6    // Right backward

#define RPM_L 3
#define RPM_R 2

const float DIA = 7.0;               // Wheel diameter (cm)
const float Wheel_distance = 13.0;   // Wheel centre to wheel centre (cm)
const int   PPR = 20;                // Pulses per wheel turn
const float Cm_Per_Pulse = (DIA * 3.14) / PPR;

const int FORWARD_SPEED = 220;
const int SLOW_SPEED    = 180;
const int TURN_SPEED    = 190;
const int MIN_SPEED     = 150;
const int TURN_OVERSHOOT = 0;
const int SEARCH_SPEED = 170;

const float LEFT_TRIM  = 0.95;
const float RIGHT_TRIM = 1.0;       // Put in YOUR value from the Test C counts
const float LEFT_TRIMB = 0.95;
const float RIGHT_TRIMB = 1.0;
const float Kp = 2.0;
const unsigned long STEP_PAUSE = 1000;   // pause between moves
const unsigned long CONTROL_MS = 20;
const unsigned long TIMEOUT_MS = 10000;
const unsigned long LOST_TIMEOUT = 2000;
unsigned long lostStart = 0;
bool lost = false;


volatile long leftCount = 0;
volatile long rightCount = 0;
volatile unsigned long lastLeftPulseTime = 0;
volatile unsigned long lastRightPulseTime = 0;
long L = 0;
long R = 0;

const int irPins[8] = {A0, A1, A2, A3, A4, A5, A6, A7}; 
const int weight[8] = {-7, -5, -3, -1, 1, 3, 5, 7};
const int THRESHOLD = 750; // Threshold value for IR sensor readings
const int LF_SPEED = 190; // Base speed for left motor

const float Kp_line = 12.0; // Proportional gain for line following
float lastError = 0; // Error value for line following  

const int STOP_PULSES = 5;
const unsigned long BLACK_TIMEOUT = 1500;
unsigned long blackStart = 0;
bool onBlack = false;


void leftPulse(){
  if (digitalRead(RPM_L) == LOW) return;      // not really HIGH → noise
  unsigned long now = micros();
  if (now - lastLeftPulseTime >= 8000){       // was 2000
    leftCount++;
    lastLeftPulseTime = now;
  }
}

void rightPulse(){
  if (digitalRead(RPM_R) == LOW) return;
  unsigned long now = micros();
  if (now - lastRightPulseTime >= 8000){
    rightCount++;
    lastRightPulseTime = now;
  }
}

void readCount(){
  noInterrupts();
  L = leftCount;
  R = rightCount;
  interrupts();
}

void resetCounts(){
  noInterrupts();
  leftCount = 0;
  rightCount = 0;
  interrupts();
}


void setMotor(int pin1, int pin2, int speed){
  speed = constrain(speed, -255, 255);
  if (speed > 0){
    analogWrite(pin1, speed);
    analogWrite(pin2, 0);
  } else if (speed < 0){
    analogWrite(pin1, 0);
    analogWrite(pin2, -speed);
  } else {
    analogWrite(pin1, 0);
    analogWrite(pin2, 0);
  }
}

void drive(int leftSpeed, int rightSpeed){
  // pick the trim for the direction each wheel is going
  float lt = (leftSpeed  >= 0) ? LEFT_TRIM  : LEFT_TRIMB;
  float rt = (rightSpeed >= 0) ? RIGHT_TRIM : RIGHT_TRIMB;

  int l = leftSpeed  * lt;
  int r = rightSpeed * rt;

  // never let a moving wheel drop below the stall speed
  if (l > 0 && l < MIN_SPEED)  l = MIN_SPEED;
  if (l < 0 && l > -MIN_SPEED) l = -MIN_SPEED;
  if (r > 0 && r < MIN_SPEED)  r = MIN_SPEED;
  if (r < 0 && r > -MIN_SPEED) r = -MIN_SPEED;

  setMotor(MOTOR_A1, MOTOR_A2, l);
  setMotor(MOTOR_B1, MOTOR_B2, r);
}

void stopMotors(){
  setMotor(MOTOR_A1, MOTOR_A2, 0);
  setMotor(MOTOR_B1, MOTOR_B2, 0);
}


void kick(int leftDir, int rightDir){
  setMotor(MOTOR_A1, MOTOR_A2, leftDir  * 255 );
  setMotor(MOTOR_B1, MOTOR_B2, rightDir * 255 );
  delay(80);
}

void printCounts(){
  readCount();
  Serial.print("Left Count: ");
  Serial.print(L);
  Serial.print(" | Right Count: ");
  Serial.println(R);
}

void straight(float cm, int dir){
  long target = round( cm / Cm_Per_Pulse );                // cm → pulses
  int base = 200;
  resetCounts();
  unsigned long start = millis();
  unsigned long last = 0;

  kick(dir, dir);                            // get both wheels moving
  readCount();

  while ( (L + R) / 2 < target){                     // average of both wheels
    readCount();

    if (millis() - last >= CONTROL_MS){
      last = millis();
      if ((L + R) / 2 > target * 0.8) base = SLOW_SPEED;
      else if(base < FORWARD_SPEED) base += 10;

      long error = L - R;                     // left minus right
      int correction = Kp * error;
      correction = constrain(correction, -40, 40);
      int leftSpeed  = constrain(base - correction, 0, 255);
      int rightSpeed = constrain(base + correction, 0, 255);
      drive(dir * leftSpeed, dir * rightSpeed );                    // apply the direction
    }

    if (millis() - start > TIMEOUT_MS) break;
  }
  stopMotors();
}

void turnRight90(){
  long target = round( ((PI / 2) * Wheel_distance) / Cm_Per_Pulse ) - TURN_OVERSHOOT;
  resetCounts();
  unsigned long start = millis();

  kick( 1 , 0 );                 // left wheel only
  drive( TURN_SPEED, 0);                // left forward, right stopped
  readCount();

  while ( L < target){            
    readCount();
    if (millis() - start > TIMEOUT_MS) break;
  }
  stopMotors();
}

void turnLeft90(){
  long target = round( ((PI / 2) * Wheel_distance) / Cm_Per_Pulse ) - TURN_OVERSHOOT;
  resetCounts();
  unsigned long start = millis();

  kick(0, 1);                    // kick the right wheel only
  drive(0, TURN_SPEED);          // left stopped, right forward
  readCount();

  while (R < target){            // watch the RIGHT wheel's count
    readCount();
    if (millis() - start > TIMEOUT_MS) break;
  }
  stopMotors();
}

bool isBlack(int i){
  return analogRead(irPins[i]) > THRESHOLD;
}

void printSensor(){
  for(int i = 0; i < 8; i++){
    Serial.print(isBlack(i) ? "1" : "0");
  }
  Serial.println("");
}

void followLine(){
  int weightedSum = 0;
  int count = 0;
  for(int i = 0; i < 8; i++){
    if(isBlack(i)){
      weightedSum += weight[i];
      count++;
    }
  }

  if(count == 0){
    if(!lost){
      lost = true;
      lostStart = millis();
    }

    if(millis() - lostStart > LOST_TIMEOUT){
      stopMotors();
      while(true){}
    }

    if(lastError < 0){
      drive(0, SEARCH_SPEED);
      }else{
      drive(SEARCH_SPEED, 0);
    }
    return;
  }

  if(lost){
    if(lastError < 0) setMotor(MOTOR_A1, MOTOR_A2, 255);
    else              setMotor(MOTOR_B1, MOTOR_B2, 255);
    delay(40);
    lost = false;
}

  if(count >= 7){
  if(!onBlack){
    onBlack = false;
    resetCounts();
    blackStart = millis();
  }

  readCount();

  if((L + R) / 2 >= 3 || millis() - blackStart > 1500){
    stopMotors();
    digitalWrite(13, HIGH);
    while(true){}
  }

  drive(190, 190);
  return;
}
onBlack = false;

if(isBlack(3) & isBlack(4)){
  drive(200, 200);
  return;
}
  
  float error = (float)weightedSum / count;
  lastError = error;
  int leftSpeed =  LF_SPEED + Kp_line * error;
  int rightSpeed = LF_SPEED - Kp_line * error;
  drive(constrain(leftSpeed,-255,255), constrain(rightSpeed,-255,255));
}

void setup(){
  Serial.begin(9600);
  pinMode(MOTOR_A1, OUTPUT);
  pinMode(MOTOR_A2, OUTPUT);
  pinMode(MOTOR_B1, OUTPUT);
  pinMode(MOTOR_B2, OUTPUT);

  pinMode(RPM_L, INPUT_PULLUP);
  pinMode(RPM_R, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(RPM_L), leftPulse, RISING);
  attachInterrupt(digitalPinToInterrupt(RPM_R), rightPulse, RISING);

  Serial.println(Cm_Per_Pulse);
  delay(3000);
  kick(1, 1);
}

void loop(){
 followLine();
}  
