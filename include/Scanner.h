#pragma once
#include <Arduino.h>
#include "Maze.h"

extern unsigned int scannedDist[3];

void ScannerSetup();
walls scanWalls();
void ScannerUpdate();
void ScannerReset();