/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: pressure_detector.h - converts pressure values to sip / puff / strong sip / strong puff

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#ifndef _PRESSURE_DETECTOR_H_
#define _PRESSURE_DETECTOR_H_

#include <stdint.h>

// all times are given as number of update() calls (every 5 ms)
#define PRESSURE_SETTLE_COUNT    10   // pressure must not increase any more before a normal sip / puff is reported
#define PRESSURE_MIN_HOLD_COUNT   8   // minimum duration of a sip / puff
#define PRESSURE_END_COUNT        5   // end of a normal sip / puff: a trembling value must not cause a second one
#define PRESSURE_RELEASE_COUNT   15   // end of a strong sip / puff: pressure must be low for this time
#define PRESSURE_CALM_COUNT      40   // after a strong sip / puff: ignore the overshoot until pressure is calm ...
#define PRESSURE_RECOVER_COUNT  120   // ... but at most for this time

struct PressureThresholds {
  int sip, puff, strongSip, strongPuff;
};

enum PressureEvent { PRESSURE_EVENT_NONE, PRESSURE_EVENT_SIP, PRESSURE_EVENT_PUFF, PRESSURE_EVENT_STRONGSIP, PRESSURE_EVENT_STRONGPUFF };

class PressureDetector {
public:
  bool sip = false, puff = false, strongSip = false, strongPuff = false;

  /** processes a new pressure value, returns if a sip or puff has just started (for acoustic feedback) */
  enum PressureEvent update(int pressure, const struct PressureThresholds &t)
  {
    enum PressureEvent event = PRESSURE_EVENT_NONE;

    switch (state) {
      case IDLE:
      case SETTLE:
      case HELD:
        if (pressure < t.strongSip) return startStrong(-1);
        if (pressure > t.strongPuff) return startStrong(1);
        if (state == IDLE) {
          if (pressure < t.sip) { direction = -1; event = PRESSURE_EVENT_SIP; }
          else if (pressure > t.puff) { direction = 1; event = PRESSURE_EVENT_PUFF; }
          else break;
          state = SETTLE; count = 0; peak = pressure;
        } else if (state == SETTLE) {
          if (direction > 0 ? pressure > peak : pressure < peak) {   // maybe on the way to a strong sip / puff
            peak = pressure;    // compare with the peak, so that trembling does not delay the detection
            if (count) count--;
          }
          else if (count++ > PRESSURE_SETTLE_COUNT) {
            state = HELD; count = PRESSURE_MIN_HOLD_COUNT; calm = 0;
            sip = direction < 0; puff = direction > 0;
          }
        } else {
          if (count) count--;
          else if (direction > 0 ? pressure >= t.puff : pressure <= t.sip) calm = 0;
          else if (++calm >= PRESSURE_END_COUNT) { sip = puff = false; state = IDLE; }
        }
        break;

      case STRONG:
        if (direction > 0 ? pressure < t.puff : pressure > t.sip) count++; else count = 0;
        if (count >= PRESSURE_RELEASE_COUNT) {
          strongSip = strongPuff = false;
          state = RECOVER; count = 0; calm = 0;
        }
        break;

      case RECOVER:
        if (direction > 0 ? pressure > t.strongPuff : pressure < t.strongSip) return startStrong(direction);
        if ((pressure > t.sip) && (pressure < t.puff)) calm++; else calm = 0;
        if ((calm >= PRESSURE_CALM_COUNT) || (++count >= PRESSURE_RECOVER_COUNT)) state = IDLE;
        break;
    }
    return event;
  }

  /** true during a strong sip / puff and shortly afterwards */
  bool busy() const { return (state == STRONG) || (state == RECOVER); }

  void reset() { sip = puff = strongSip = strongPuff = false; state = IDLE; count = 0; }

private:
  enum { IDLE, SETTLE, HELD, STRONG, RECOVER } state = IDLE;
  int direction = 0;      // -1: sip, 1: puff
  int peak = 512;         // strongest value of the current sip / puff
  int count = 0, calm = 0;

  enum PressureEvent startStrong(int dir)
  {
    sip = puff = false;   // a normal sip / puff ends here
    direction = dir; strongSip = dir < 0; strongPuff = dir > 0;
    state = STRONG; count = 0;
    return (dir < 0) ? PRESSURE_EVENT_STRONGSIP : PRESSURE_EVENT_STRONGPUFF;
  }
};

#endif
