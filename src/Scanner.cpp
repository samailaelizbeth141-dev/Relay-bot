#include "Scanner.h"
#include "ServoCtrl.h"
#include "Sonar.h"
#include "Maze.h"

static const uint8_t SONAR_SERVO_PIN = 8;

static const uint8_t look_left = 180;
static const uint8_t look_forward = 90;
static const uint8_t look_right = 0;
static const int wallCheckWaitTime = 50;

// 0 = left, 1 = front, 2 = right
uint8_t scanAngles[3] = {look_left, look_forward, look_right};
unsigned int scannedDist[3] = {};

void ScannerSetup() {
    ServoPinSetup(SONAR_SERVO_PIN);
    ServoAngleSet(SONAR_SERVO_PIN, look_forward);
    SonarPinSetup();
}

walls scanWalls() {
    for (uint8_t i = 0; i < sizeof(scanAngles) / sizeof(scanAngles[0]); i++) {
        ServoAngleSet(SONAR_SERVO_PIN,scanAngles[i]);
        delay(wallCheckWaitTime);
        scannedDist[i] = SonarCheckNow();
    }
    ServoAngleSet(SONAR_SERVO_PIN, look_forward); 
    walls w;
    w.left = checkWall(scannedDist[0]);
    w.front = checkWall(scannedDist[1]);
    w.right = checkWall(scannedDist[2]);
    
    return w;
}