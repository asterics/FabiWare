#pragma once
#include <stdint.h>
#define AUTOCALIBRATION_RESET_BASELINE  1
#define AUTOCALIBRATION_ADAPT_THRESHOLD 2

/* no signal processing: values are only passed on */
class LoadcellSensor {
public:
  int32_t idleDetectionThreshold = 0;
  bool idleDetectionUsed = false;     // was there a value while the idle detection was enabled?
  int32_t process(int32_t value) { idleDetectionUsed = idleDetectionThreshold > 0; return value; }
  void calib() {}
  bool isMoving() { return false; }
  void lockBaseline(bool) {}
  void printValues(uint8_t, int32_t) {}
  void setMovementThreshold(int32_t) {}
  void setIdleDetectionThreshold(int32_t t) { idleDetectionThreshold = t; }
  void setIdleDetectionPeriod(int32_t) {}
  void setThresholdDecay(double) {}
  void setGain(double) {}
  void setSampleRate(double) {}
  void setBaselineLowpass(double) {}
  void setNoiseLowpass(double) {}
  void setActivityLowpass(double) {}
  void setAutoCalibrationMode(uint8_t) {}
};
