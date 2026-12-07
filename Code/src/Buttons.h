// Debounced buttons with short / long press events
#pragma once
#include <Arduino.h>
#include "config.h"

enum BtnEvent { BTN_NONE, BTN_SHORT, BTN_LONG };

class Button {
 public:
  explicit Button(int pin) : _pin(pin) {}
  void begin() { pinMode(_pin, INPUT_PULLUP); }

  // Events are produced by update(), which runs every few ms in its own task (see startButtonTask),
  // so presses are never missed while the screen is busy drawing. poll() hands them to loop().
  BtnEvent poll() {
    if (_qh == _qt) return BTN_NONE;
    BtnEvent e = (BtnEvent)_q[_qh];
    _qh = (_qh + 1) % 8;
    return e;
  }
  void update() {
    BtnEvent e = sample();
    if (e != BTN_NONE) { uint8_t n = (_qt + 1) % 8; if (n != _qh) { _q[_qt] = e; _qt = n; } }
  }

  BtnEvent sample() {
    bool raw = digitalRead(_pin) == LOW;
    uint32_t now = millis();
    if (raw != _raw) { _raw = raw; _changed = now; }
    if (now - _changed < 25) return BTN_NONE;      // debounce
    BtnEvent ev = BTN_NONE;
    if (_raw && !_down) { _down = true; _pressedAt = now; _longFired = false; }
    else if (_raw && _down && !_longFired && now - _pressedAt >= LONG_PRESS_MS) { _longFired = true; ev = BTN_LONG; }
    else if (!_raw && _down) { _down = false; if (!_longFired) ev = BTN_SHORT; }
    return ev;
  }
  bool held() const { return _down; }

 private:
  int _pin;
  bool _raw = false, _down = false, _longFired = false;
  uint32_t _changed = 0, _pressedAt = 0;
  volatile uint8_t _q[8] = {0};
  volatile uint8_t _qh = 0, _qt = 0;
};

inline void buttonTask(void *arg) {
  Button **b = (Button **)arg;
  for (;;) {
    for (int i = 0; b[i]; i++) b[i]->update();
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}
// call once from setup() with a nullptr-terminated list
inline void startButtonTask(Button **list) {
  xTaskCreatePinnedToCore(buttonTask, "buttons", 2048, list, 3, nullptr, 0);
}
