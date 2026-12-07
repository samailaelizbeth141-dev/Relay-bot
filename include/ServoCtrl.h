#pragma once
#include <Arduino.h>

void ServoPinSetup(uint8_t pin);
void ServoAngleSet(uint8_t pin, uint8_t angle);
void ServoUpdate(uint8_t pin);
void ServoAngleSetBlocking(uint8_t pin, uint8_t angle);