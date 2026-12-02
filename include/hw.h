#ifndef HW_H
#define HW_H

#include <Arduino.h>

// Motor, encoder and start button. Shared by the app and test sketches.

void hwBegin();

void motorSet(int pwm);   // signed: + forward, - reverse (MOTOR_POLARITY applied)
void motorBrake();        // DRV8833 both inputs high: short-brake
void motorCoast();        // both low: free-wheel

long encoderTicks();      // atomic read; + = forward (ENCODER_POLARITY applied)
void encoderReset();
float ticksToCm(long ticks);

// True once per debounced press. *pressMs receives the time the press began.
bool buttonPressedEvent(unsigned long* pressMs);

#endif
