#include "Scanner.h"
#include "ServoCtrl.h"
#include "Sonar.h"
#include "Maze.h"

static const uint8_t SONAR_SERVO_PIN = 8;

static const uint8_t look_left = 180;
static const uint8_t look_forward = 90;
static const uint8_t look_right = 0;
static const int wallCheckWaitTime = 50;

static int lookWay = 0; // 0 = forward, -1 = left, 1 = right
static const unsigned long LOOK_TIME = 200;
static unsigned long startLook = 0;

// 0 = left, 1 = front, 2 = right
uint8_t scanAngles[3] = {look_left, look_forward, look_right};
unsigned int scannedDist[3] = {};

void ScannerSetup() {
    ServoPinSetup(SONAR_SERVO_PIN);
    ServoAngleSetBlocking(SONAR_SERVO_PIN, look_forward);
    SonarPinSetup();
}

walls scanWalls() {
    for (uint8_t i = 0; i < sizeof(scanAngles) / sizeof(scanAngles[0]); i++) {
        ServoAngleSetBlocking(SONAR_SERVO_PIN,scanAngles[i]);
        delay(wallCheckWaitTime);
        scannedDist[i] = SonarCheckNow();
    }
    ServoAngleSetBlocking(SONAR_SERVO_PIN, look_forward); 
    walls w;
    w.left = checkWall(scannedDist[0]);
    w.front = checkWall(scannedDist[1]);
    w.right = checkWall(scannedDist[2]);
    
    lookWay = 0;
    startLook = millis();
    return w;
}

void ScannerUpdate() {
    ServoUpdate(SONAR_SERVO_PIN);
    if (millis() - startLook >= LOOK_TIME) {
        scannedDist[lookWay + 1] = SonarCheckNow();
        lookWay = lookWay == 1 ? 0 : 1;
        ServoAngleSet(SONAR_SERVO_PIN, scanAngles[lookWay + 1]); 
        startLook = millis();
    }
}

void ScannerReset() {
    ServoAngleSetBlocking(SONAR_SERVO_PIN, look_forward);
    scannedDist[1] = SonarCheckNow();
    lookWay = 0;
    startLook = millis();
}