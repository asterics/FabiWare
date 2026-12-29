#pragma once
#include <stdint.h>
/** Joystick library: remembers what was set last */
struct HID_Joystick {
  int axes[6] = {0}, angle = -1, buttons = 0;      // axes: X, Y, Z, Rx, Ry, Rz
  void X(int v) { axes[0] = v; }
  void Y(int v) { axes[1] = v; }
  void Z(int v) { axes[2] = v; }
  void sliderLeft(int v) { axes[3] = v; }
  void sliderRight(int v) { axes[4] = v; }
  void Zrotate(int v) { axes[5] = v; }
  void hat(int v) { angle = v; }
  void button(uint8_t nr, bool v) { buttons = v ? nr : 0; }
};
extern HID_Joystick Joystick;
