#include "Force_NAU7802.h"
#include <Arduino.h>

// Access global loadcell filters defined in sensors.cpp
extern LoadcellSensor XS;
extern LoadcellSensor YS;

Adafruit_NAU7802 nau;

#define NAU_READ_ERROR       -1   // result of nau.read() if the I2C transfer failed
#define MAX_SWITCH_TIME      2000 // us from the end of a measurement until the channel is changed (a measurement takes 3125 us)
#define MAX_SAMPLE_INTERVAL  50   // ms, usually there is a value of each axis every 6 ms

// also needed after a pause, see processValue()
static int32_t idleThresholdX = 0, idleThresholdY = 0;

static void setIdleThresholds(int32_t x, int32_t y) {
  idleThresholdX = x;
  idleThresholdY = y;
  XS.setIdleDetectionThreshold(x);
  YS.setIdleDetectionThreshold(y);
}

ForceNAU7802::ForceNAU7802(int drdyPin) : drdy_(drdyPin) {}

bool ForceNAU7802::init() {
  if (nau.begin(&Wire1)) {
    #ifdef DEBUG_OUTPUT_SENSORS
      DEBUG_OUT.println("SEN: Found NAU7802");
    #endif
  } else {
    #ifdef DEBUG_OUTPUT_SENSORS
      DEBUG_OUT.println("SEN: cannot find NAU7802 sensorboard");
    #endif
    return false;
  }

  pinMode(drdy_, INPUT);

  // apply configuration 
  nau.setLDO(NAU7802_3V0);
  nau.setGain(NAU7802_GAIN_128);
  nau.setRate(NAU7802_RATE_320SPS);
  nau.setPGACap(NAU7802_CAP_OFF);

  while (!nau.calibrate(NAU7802_CALMOD_INTERNAL)) {
    Serial.println("SEN: Failed to set NAU internal calibration, retrying!");
    delay(1000);
  }

  for (uint8_t i = 0; i < 10; i++) {
    while (!nau.available()) delay(1);
    nau.read();
  }

  nau.setChannel(NAU7802_CHANNEL1);
  channel_ = 0;

  // set default signal processing parameters for X and Y axis (see sensors.cpp)
  XS.setThresholdDecay(0.95);         YS.setThresholdDecay(0.95);
  XS.setBaselineLowpass(0.25);        YS.setBaselineLowpass(0.25);
  XS.setNoiseLowpass(3);              YS.setNoiseLowpass(3);
  XS.setActivityLowpass(2);           YS.setActivityLowpass(2);
  XS.setIdleDetectionPeriod(1000);    YS.setIdleDetectionPeriod(1000);
  setIdleThresholds(3000, 3000);
  XS.setAutoCalibrationMode(AUTOCALIBRATION_RESET_BASELINE);
  YS.setAutoCalibrationMode(AUTOCALIBRATION_RESET_BASELINE);
  return true;
}

/** Selects the input for the next measurement. Returns false if this failed (the former input remains selected) */
bool ForceNAU7802::selectChannel(uint8_t channel) {
  if (!nau.setChannel(channel ? NAU7802_CHANNEL2 : NAU7802_CHANNEL1)) return false;
  channel_ = channel;
  // Usually the channel is changed shortly after the end of a measurement. After a pause (this core can be stopped while
  // flash memory is written), another measurement of the former channel is already waiting, or the current one contains both.
  if (digitalRead(drdy_) == HIGH) {
    nau.read();
    ignoreNext_ = true;
  }
  if (micros() - previousCall_ > MAX_SWITCH_TIME) ignoreNext_ = true;
  return true;
}

/** Applies the signal processing to a value. After a pause, the sensor must not be regarded as idle (which would calibrate it) */
static int32_t processValue(LoadcellSensor &sensor, int32_t raw, int32_t idleThreshold, uint32_t &lastTime) {
  uint32_t now = millis();
  bool paused = now - lastTime > MAX_SAMPLE_INTERVAL;
  lastTime = now;
  if (paused) sensor.setIdleDetectionThreshold(0);
  int32_t result = sensor.process(raw);
  if (paused) sensor.setIdleDetectionThreshold(idleThreshold);
  return result;
}

ForceSample ForceNAU7802::readForce() {
  static int32_t actX = 0, actY = 0;
  static int32_t xChange = 0, yChange = 0;
  static uint32_t lastTimeX = 0, lastTimeY = 0;
  ForceSample s{0,0,0};

  previousCall_ = thisCall_;    // the measurement was not finished at this time
  thisCall_ = micros();
  if (digitalRead(drdy_) != HIGH) return s;   // only read if DRDY pin is HIGH (data ready)

  int32_t raw = nau.read();
  if (raw == NAU_READ_ERROR) {
    thisCall_ = previousCall_;  // try again: the end of this measurement remains the same
    return s;
  }
  if (ignoreNext_) {
    ignoreNext_ = false;
    return s;
  }

  if (channel_ == 0) {    // X
    selectChannel(1);
    xChange = (processValue(XS, raw, idleThresholdX, lastTimeX) - actX) / 2;
    YS.lockBaseline(XS.isMoving());
    #ifdef DEBUG_NAU_SENSORVALUES
       XS.printValues(0x07, 40000);  // debug output loadcell values x axis
    #endif
  } else {                // Y
    selectChannel(0);
    yChange = (processValue(YS, raw, idleThresholdY, lastTimeY) - actY) / 2;
    XS.lockBaseline(YS.isMoving());
    #ifdef DEBUG_NAU_SENSORVALUES
       YS.printValues(0x07, 40000);  // debug output loadcell values y axis
    #endif
  }
  actX += xChange;
  actY += yChange;

  s.xRaw = actX / NAU_DIVIDER;
  s.yRaw = actY / NAU_DIVIDER;
  s.hasData = 1;
  return s;
}

void ForceNAU7802::calibrate() {
  XS.calib();
  YS.calib();
}


// Moved from sensors.cpp: configure signal processing profiles for XS/YS
void setSensorBoard(int sensorBoardID)
{
  switch (sensorBoardID) {
    case SENSORBOARD_SG_HIGH:
      XS.setGain(0.5);                    YS.setGain(0.5);
      XS.setMovementThreshold(2000);      YS.setMovementThreshold(2000);
      XS.setIdleDetectionPeriod(200);     YS.setIdleDetectionPeriod(200);
      setIdleThresholds(500, 500);
      XS.setAutoCalibrationMode(AUTOCALIBRATION_RESET_BASELINE); 
      YS.setAutoCalibrationMode(AUTOCALIBRATION_RESET_BASELINE); 
      break;
    case SENSORBOARD_SG_MEDIUM:
      XS.setGain(0.25);                   YS.setGain(0.25);
      XS.setMovementThreshold(1500);      YS.setMovementThreshold(1500);
      XS.setIdleDetectionPeriod(200);     YS.setIdleDetectionPeriod(200);
      setIdleThresholds(250, 250);
      XS.setAutoCalibrationMode(AUTOCALIBRATION_RESET_BASELINE); 
      YS.setAutoCalibrationMode(AUTOCALIBRATION_RESET_BASELINE); 
      break;
    case SENSORBOARD_SG_LOW:
      XS.setGain(0.1);                    YS.setGain(0.1);
      XS.setMovementThreshold(2000);      YS.setMovementThreshold(2000);
      XS.setIdleDetectionPeriod(200);     YS.setIdleDetectionPeriod(200);
      setIdleThresholds(120, 120);
      XS.setAutoCalibrationMode(AUTOCALIBRATION_RESET_BASELINE); 
      YS.setAutoCalibrationMode(AUTOCALIBRATION_RESET_BASELINE); 
      break;
    case SENSORBOARD_SG_VERY_LOW:
      XS.setGain(0.05);                   YS.setGain(0.05);
      XS.setMovementThreshold(2500);      YS.setMovementThreshold(2500);
      XS.setIdleDetectionPeriod(200);     YS.setIdleDetectionPeriod(200);
      setIdleThresholds(60, 60);
      XS.setAutoCalibrationMode(AUTOCALIBRATION_RESET_BASELINE); 
      YS.setAutoCalibrationMode(AUTOCALIBRATION_RESET_BASELINE); 
      break;
    case SENSORBOARD_SMD_HIGH:
      XS.setGain(-1.0);                   YS.setGain(-1.5);
      XS.setMovementThreshold(2000);      YS.setMovementThreshold(3000);
      XS.setIdleDetectionPeriod(200);     YS.setIdleDetectionPeriod(200);
      setIdleThresholds(500, 750);
      XS.setAutoCalibrationMode(AUTOCALIBRATION_ADAPT_THRESHOLD); 
      YS.setAutoCalibrationMode(AUTOCALIBRATION_ADAPT_THRESHOLD);
      break;
    case SENSORBOARD_SMD_MEDIUM:
      XS.setGain(-1.0);                   YS.setGain(-1.5);
      XS.setMovementThreshold(4000);      YS.setMovementThreshold(6000);
      XS.setIdleDetectionPeriod(200);     YS.setIdleDetectionPeriod(200);
      setIdleThresholds(500, 750);
      XS.setAutoCalibrationMode(AUTOCALIBRATION_ADAPT_THRESHOLD); 
      YS.setAutoCalibrationMode(AUTOCALIBRATION_ADAPT_THRESHOLD);
      break;
    case SENSORBOARD_SMD_LOW:
      XS.setGain(-0.5);                   YS.setGain(-0.75);
      XS.setMovementThreshold(3000);      YS.setMovementThreshold(4000);
      XS.setIdleDetectionPeriod(200);     YS.setIdleDetectionPeriod(200);
      setIdleThresholds(350, 500);
      XS.setAutoCalibrationMode(AUTOCALIBRATION_ADAPT_THRESHOLD); 
      YS.setAutoCalibrationMode(AUTOCALIBRATION_ADAPT_THRESHOLD);
      break;
    case SENSORBOARD_SMD_VERY_LOW:
      XS.setGain(-0.5);                   YS.setGain(-0.75);
      XS.setMovementThreshold(4000);      YS.setMovementThreshold(6000);
      XS.setIdleDetectionPeriod(200);     YS.setIdleDetectionPeriod(200);
      setIdleThresholds(350, 500);
      XS.setAutoCalibrationMode(AUTOCALIBRATION_ADAPT_THRESHOLD); 
      YS.setAutoCalibrationMode(AUTOCALIBRATION_ADAPT_THRESHOLD);
      break;
  }
}
