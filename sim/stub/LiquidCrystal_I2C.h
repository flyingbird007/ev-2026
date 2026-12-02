// Host stand-in for the 16x2 I2C LCD (simulator build only). Keeps the text in
// a buffer so the simulator can show the screen, and notes any text written
// past the last visible column (it would be cut off on the real display).
#pragma once
#include "Arduino.h"

class LiquidCrystal_I2C {
 public:
  LiquidCrystal_I2C(uint8_t, uint8_t cols, uint8_t) : cols_(cols < kMaxCols ? cols : kMaxCols) { clear(); }
  void init() { clear(); }
  void backlight() {}
  void clear() {
    memset(buf_, ' ', sizeof(buf_));
    col_ = row_ = 0;
  }
  void setCursor(uint8_t col, uint8_t row) {
    col_ = col;
    row_ = row < kRows ? row : kRows - 1;
  }

  void print(const __FlashStringHelper* s) { write(reinterpret_cast<const char*>(s)); }
  void print(const char* s) { write(s); }
  void print(char c) {
    const char t[2] = {c, '\0'};
    write(t);
  }
  void print(int v) {
    char t[16];
    snprintf(t, sizeof(t), "%d", v);
    write(t);
  }
  void print(double v, int digits = 2) {
    char t[32];
    snprintf(t, sizeof(t), "%.*f", digits, v);
    write(t);
  }

  // Simulator helpers.
  void visibleRow(uint8_t row, char* out) const {   // out: at least cols + 1 chars
    memcpy(out, buf_[row], cols_);
    out[cols_] = '\0';
  }
  const char* overflowText() const { return overflow_[0] ? overflow_ : nullptr; }

 private:
  static constexpr uint8_t kRows = 2, kMaxCols = 40;   // HD44780 holds 40 per line
  void write(const char* s) {
    const char* start = s;
    for (; *s; s++, col_++) {
      if (col_ < kMaxCols) buf_[row_][col_] = *s;
      if (col_ >= cols_ && !overflow_[0]) snprintf(overflow_, sizeof(overflow_), "%s", start);
    }
  }
  char buf_[kRows][kMaxCols];
  char overflow_[48] = {0};
  uint8_t cols_, col_ = 0, row_ = 0;
};
