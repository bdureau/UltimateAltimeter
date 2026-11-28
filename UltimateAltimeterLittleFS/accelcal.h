/***********************************************************

   Description:
   Accelerometer calibration of the UltimateAltimeter (command j), adapted from the
   calibration of RocketFlightLogger 2.5 (accelero.cpp) for a single 3-axis sensor:
   QMI8658 IMU (SensorQMI8658 qmi of the main sketch). SensorLib gives the
   acceleration in g: it is converted to m/s2 for the calibration.

   - command j: the board is put on its 6 faces, in any order (the face is detected
     on the axis that sees 1g). On each face the board must not move during 0.5s,
     then the sensor is averaged during 1s. The board has no buzzer: the progress is shown on
     the screen (face done, turn the board, result).
   - offset = (up + down) / 2, gain = (up - down) / 2g, for each axis
   - the result is checked (gain 0.85..1.15, offset < 1.5 m/s2, each corrected face
     must give 1g +/- 3%), then saved in the ESP32 Preferences (namespace "accelcal")
   - any character received during the calibration stops it
   - the messages are the same as RocketFlightLogger, the BearConsole Android
     application reads them to show the progress:
       "Accelerometer calibration", "Put the board on its 6 faces in any order...",
       "X up OK (1/6)", "Calibration saved", "Calibration failed...",
       "Calibration stopped"
   - accelReadCorrected() gives the corrected acceleration:
     corrected = (measure - offset) / gain. It is used for the display, the
     telemetry and the flight logger, so the units sent are unchanged
     (g, the telemetry and the logger send 1000 x g).
 **********************************************************/
#ifndef _ACCELCAL_H
#define _ACCELCAL_H

#include <Arduino.h>

// calibration: corrected = (measure - offset) / gain, measure and offset in m/s2
struct AccelCalStruct {
  uint32_t magic;          // ACCEL_CAL_MAGIC when the calibration is valid
  float off[3];
  float gain[3];
};

extern AccelCalStruct accelCal;
extern bool accelCalibrated;   // a calibration has been loaded from the Preferences

// read the saved calibration, call it once in setup() after the sensor init
void accelCalLoad();
// corrected acceleration in g (unit of SensorLib), return false if no new sample could be read
bool accelReadCorrected(float &x, float &y, float &z);
// 6 faces calibration (command j), blocking, return true if a new calibration has been saved
bool accelCalibrate();
// print the calibration values on the console
void accelPrintCalibration();

#endif // _ACCELCAL_H
