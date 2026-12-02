#include "hw.h"
#include "config.h"

static_assert(PIN_ENC_A == 2 && PIN_ENC_B == 3,
              "encoderIsr reads PIND bits 2 and 3 directly");
static_assert(!MOTOR_PWM_31KHZ || (PIN_MOTOR_IN1 == 9 && PIN_MOTOR_IN2 == 10),
              "31 kHz PWM is configured on Timer1, which drives D9/D10");

// --------------------------- Encoder --------------------------------
static volatile long s_ticks = 0;
static volatile uint8_t s_prevAB = 0;

// Quadrature decode table: index = (previous AB << 2) | current AB, with
// bit0 = A and bit1 = B. Counts every edge of both channels (4x).
// A leading B (AB: 00 -> A=1 -> both 1 -> B=1 -> 00) counts up, matching the
// kit's ISR (A rising with B low = +1). Invalid double jumps count 0.
static const int8_t QDEC[16] = {0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0};

static void encoderIsr() {
  uint8_t ab = (PIND >> 2) & 0x03;   // bit0 = A (D2), bit1 = B (D3)
  s_ticks += QDEC[(s_prevAB << 2) | ab];
  s_prevAB = ab;
}

long encoderTicks() {
  noInterrupts();   // a long is 4 bytes; an ISR mid-read would tear it
  long t = s_ticks;
  interrupts();
  return t * ENCODER_POLARITY;
}

void encoderReset() {
  noInterrupts();
  s_ticks = 0;
  interrupts();
}

float ticksToCm(long ticks) { return ticks * CM_PER_TICK; }

// ---------------------------- Motor ---------------------------------
void motorSet(int pwm) {
  pwm = constrain(pwm, -PWM_MAX, PWM_MAX) * MOTOR_POLARITY;
  uint8_t duty = (uint8_t)abs(pwm);
  if (MOTOR_SLOW_DECAY) {
    // One input held high, the other PWM'd low: drives while low, brakes while high.
    if (pwm >= 0) {
      digitalWrite(PIN_MOTOR_IN2, HIGH);
      analogWrite(PIN_MOTOR_IN1, 255 - duty);
    } else {
      digitalWrite(PIN_MOTOR_IN1, HIGH);
      analogWrite(PIN_MOTOR_IN2, 255 - duty);
    }
  } else {
    // One input low, the other PWM'd high: drives while high, coasts while low.
    if (pwm >= 0) {
      analogWrite(PIN_MOTOR_IN1, 0);
      analogWrite(PIN_MOTOR_IN2, duty);
    } else {
      analogWrite(PIN_MOTOR_IN1, duty);
      analogWrite(PIN_MOTOR_IN2, 0);
    }
  }
}

void motorBrake() {
  digitalWrite(PIN_MOTOR_IN1, HIGH);   // digitalWrite also stops PWM on the pin
  digitalWrite(PIN_MOTOR_IN2, HIGH);
}

void motorCoast() {
  digitalWrite(PIN_MOTOR_IN1, LOW);
  digitalWrite(PIN_MOTOR_IN2, LOW);
}

// ---------------------------- Button --------------------------------
static bool s_btnStable = false;   // debounced state, true = pressed
static bool s_btnRaw = false;
static unsigned long s_btnChangeMs = 0;

bool buttonPressedEvent(unsigned long* pressMs) {
  bool raw = digitalRead(PIN_START_BUTTON) == LOW;
  unsigned long now = millis();
  if (raw != s_btnRaw) {
    s_btnRaw = raw;
    s_btnChangeMs = now;
  }
  if (raw != s_btnStable && now - s_btnChangeMs >= BUTTON_DEBOUNCE_MS) {
    s_btnStable = raw;
    if (raw) {
      if (pressMs) *pressMs = s_btnChangeMs;
      return true;
    }
  }
  return false;
}

// ---------------------------- Setup ---------------------------------
void hwBegin() {
  pinMode(PIN_MOTOR_IN1, OUTPUT);
  pinMode(PIN_MOTOR_IN2, OUTPUT);
  motorCoast();
  if (MOTOR_PWM_31KHZ) {
    // Timer1 prescaler 1: 16 MHz / 510 = 31.4 kHz phase-correct PWM on D9/D10.
    TCCR1B = (TCCR1B & 0xF8) | 0x01;
  }

  pinMode(PIN_START_BUTTON, INPUT_PULLUP);

  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  delayMicroseconds(50);   // let the pull-ups settle before the first sample
  s_prevAB = (PIND >> 2) & 0x03;
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), encoderIsr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), encoderIsr, CHANGE);
}
