/***********************************************************

   Description:
   Accelerometer calibration of the UltimateAltimeter, see accelcal.h

 **********************************************************/
#include "accelcal.h"
#include <Preferences.h>
#include <TFT_eSPI.h>
#include "SensorQMI8658.hpp"

// IMU and screen of the main sketch
extern SensorQMI8658 qmi;
extern TFT_eSPI tft;

AccelCalStruct accelCal;
bool accelCalibrated = false;

#define STANDARD_GRAVITY     9.80665f
#define ACCEL_CAL_MAGIC      0xCA1B0101UL
#define CAL_PREF_NAMESPACE   "accelcal"
#define CAL_PREF_KEY         "cal"
#define CAL_TIMEOUT_MS       120000UL // the 6 faces must be done in 2 minutes
#define CAL_WINDOW_MS        500      // the board must not move during this time
#define CAL_AVERAGE_MS       1000     // averaging time on each face
#define CAL_SAMPLE_MS        2        // the QMI8658 runs at 1000Hz
#define CAL_STILL_STD        0.25f    // max standard deviation (m/s2) when not moving
#define CAL_FACE_MIN         7.5f     // m/s2 on the axis that sees the gravity
#define CAL_FACE_MAX_OTHER   3.5f     // m/s2 max on the 2 other axis
#define CAL_GAIN_MIN         0.85f
#define CAL_GAIN_MAX         1.15f
#define CAL_OFF_MAX          1.5f     // m/s2
#define CAL_NORM_TOL         0.03f    // once corrected the norm must be 1g +/- 3%

static void calSetDefault(AccelCalStruct &c) {
  memset(&c, 0, sizeof(c));
  for (int i = 0; i < 3; i++)
    c.gain[i] = 1.0f;
}

/*
   calReadSensor()
   One sample of the sensor in m/s2, WITHOUT calibration
*/
static bool calReadSensor(float v[3]) {
  float x, y, z;
  // last sample of the IMU (no getDataReady(): it needs both the accelerometer and the
  // gyroscope ready, and the gyroscope is now read in the same loop by attitude.cpp)
  if (!qmi.getAccelerometer(x, y, z))
    return false;
  v[0] = x * STANDARD_GRAVITY;
  v[1] = y * STANDARD_GRAVITY;
  v[2] = z * STANDARD_GRAVITY;
  return true;
}

void accelCalLoad() {
  calSetDefault(accelCal);
  accelCalibrated = false;
  Preferences pref;
  // read only, fails if the calibration has never been saved
  if (!pref.begin(CAL_PREF_NAMESPACE, true))
    return;
  AccelCalStruct c;
  if (pref.getBytesLength(CAL_PREF_KEY) == sizeof(c) &&
      pref.getBytes(CAL_PREF_KEY, &c, sizeof(c)) == sizeof(c) &&
      c.magic == ACCEL_CAL_MAGIC) {
    accelCal = c;
    accelCalibrated = true;
  }
  pref.end();
}

static bool calSave(const AccelCalStruct &c) {
  Preferences pref;
  if (!pref.begin(CAL_PREF_NAMESPACE, false))
    return false;
  size_t n = pref.putBytes(CAL_PREF_KEY, &c, sizeof(c));
  pref.end();
  return (n == sizeof(c));
}

bool accelReadCorrected(float &x, float &y, float &z) {
  float m[3];
  if (!calReadSensor(m))
    return false;
  float c[3];
  for (int i = 0; i < 3; i++)
    c[i] = (m[i] - accelCal.off[i]) / accelCal.gain[i];
  // back to g, the unit used by the rest of the firmware
  x = c[0] / STANDARD_GRAVITY;
  y = c[1] / STANDARD_GRAVITY;
  z = c[2] / STANDARD_GRAVITY;
  return true;
}

// print on the USB serial (the Ultimate altimeter has no bluetooth)
static void calPrint(const char *msg) {
  Serial.print(msg);
}

// the board has no buzzer: what the user must do is shown on the screen
static void calScreen(const char *line1, const char *line2) {
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setCursor(0, 0);
  tft.println("Accelerometer calibration");
  tft.println("");
  tft.println(line1);
  tft.println(line2);
}
static void calStarted() {
  calScreen("Put the board on a face,", "do not move it");
}
static void calFaceDone(int face, int nbDone) {
  static const char *names[6] = {"X up", "X down", "Y up", "Y down", "Z up", "Z down"};
  char l1[40];
  snprintf(l1, sizeof(l1), "%s OK (%d/6)", names[face], nbDone);
  calScreen(l1, "Turn the board on another face");
}
static void calSucceeded() {
  calScreen("Calibration saved", "");
  delay(2000);
  tft.fillScreen(TFT_BLACK);
}
static void calFailed() {
  calScreen("Calibration failed", "previous calibration kept");
  delay(3000);
  tft.fillScreen(TFT_BLACK);
}
static void calEnded() {
  tft.fillScreen(TFT_BLACK);
}

// the user sends something during the calibration: stop it
static bool calAbortRequested() {
  bool abort = false;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r' && c != ' ')
      abort = true;
  }
  return abort;
}

/*
   calMeasure()
   Average the sensor during durationMs, values in m/s2 WITHOUT calibration.
   Also give the standard deviation of each axis (to know if the board moves).
*/
static bool calMeasure(unsigned long durationMs, float mean[3], float sd[3]) {
  double s[3] = {0, 0, 0}, q[3] = {0, 0, 0};
  long n = 0;
  unsigned long start = millis();
  while ((millis() - start) < durationMs) {
    float v[3];
    if (calReadSensor(v)) {
      for (int i = 0; i < 3; i++) {
        s[i] += v[i];
        q[i] += (double)v[i] * v[i];
      }
      n++;
    }
    delay(CAL_SAMPLE_MS);
  }
  if (n < 10)
    return false;
  for (int i = 0; i < 3; i++) {
    mean[i] = s[i] / n;
    sd[i] = sqrt(fmax(0.0, q[i] / n - (s[i] / n) * (s[i] / n)));
  }
  return true;
}

static bool calIsStill(const float sd[3]) {
  return (sd[0] < CAL_STILL_STD && sd[1] < CAL_STILL_STD && sd[2] < CAL_STILL_STD);
}

// face 0: X+  1: X-  2: Y+  3: Y-  4: Z+  5: Z-   (axis that sees +1g or -1g)
// return -1 if the board is not clearly on one face
static int calDetectFace(const float m[3]) {
  for (int k = 0; k < 3; k++) {
    if (fabs(m[k]) > CAL_FACE_MIN && fabs(m[(k + 1) % 3]) < CAL_FACE_MAX_OTHER && fabs(m[(k + 2) % 3]) < CAL_FACE_MAX_OTHER)
      return 2 * k + (m[k] > 0 ? 0 : 1);
  }
  return -1;
}

static const char *calFaceName(int face) {
  static const char *names[6] = {"X up", "X down", "Y up", "Y down", "Z up", "Z down"};
  return names[face];
}

static float calNorm(const float v[3]) {
  return sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

void accelPrintCalibration() {
  char msg[120];
  snprintf(msg, sizeof(msg), "Accelerometer calibration: %s\n", accelCalibrated ? "yes" : "no (default values)");
  calPrint(msg);
  snprintf(msg, sizeof(msg), "QMI8658 offset x=%.3f y=%.3f z=%.3f m/s2  gain x=%.4f y=%.4f z=%.4f\n",
           accelCal.off[0], accelCal.off[1], accelCal.off[2],
           accelCal.gain[0], accelCal.gain[1], accelCal.gain[2]);
  calPrint(msg);
}

/*
   accelCalibrate()
   Command j, see accelcal.h. Send any character to stop the calibration.
*/
bool accelCalibrate() {
  char msg[120];
  float probe[3];
  if (!calReadSensor(probe)) {
    // a second try: the sensor may not have had a new sample yet
    delay(20);
    if (!calReadSensor(probe)) {
      calPrint("No accelerometer found, calibration impossible\n");
      calFailed();
      return false;
    }
  }

  // forget what is left after the command
  unsigned long t0 = millis();
  while ((millis() - t0) < 50)
    calAbortRequested();

  calStarted();
  calPrint("Accelerometer calibration\n");
  calPrint("Put the board on its 6 faces in any order, do not move it until the screen says OK\n");
  calPrint("Send any character to stop\n");

  float face[6][3];
  bool done[6] = {false, false, false, false, false, false};
  int nbDone = 0;
  unsigned long start = millis();

  while (nbDone < 6) {
    if ((millis() - start) > CAL_TIMEOUT_MS) {
      calPrint("Calibration failed: timeout\n");
      calFailed();
      return false;
    }
    if (calAbortRequested()) {
      calPrint("Calibration stopped\n");
      calEnded();
      return false;
    }
    float m[3], sd[3];
    if (!calMeasure(CAL_WINDOW_MS, m, sd)) {
      calPrint("Calibration failed: cannot read the accelerometer\n");
      calFailed();
      return false;
    }
    if (!calIsStill(sd))
      continue;
    int f = calDetectFace(m);
    if (f < 0 || done[f])
      continue;

    // the board is on a new face: average during 1s
    if (!calMeasure(CAL_AVERAGE_MS, m, sd))
      continue;
    if (!calIsStill(sd) || calDetectFace(m) != f)
      continue;

    for (int i = 0; i < 3; i++)
      face[f][i] = m[i];
    done[f] = true;
    nbDone++;
    snprintf(msg, sizeof(msg), "%s OK (%d/6)\n", calFaceName(f), nbDone);
    calPrint(msg);
    if (nbDone < 6)
      calFaceDone(f, nbDone);
  }

  // compute the new calibration
  const float G = STANDARD_GRAVITY;
  AccelCalStruct c;
  calSetDefault(c);
  c.magic = ACCEL_CAL_MAGIC;
  for (int k = 0; k < 3; k++) {
    float up = face[2 * k][k], down = face[2 * k + 1][k];
    c.off[k] = (up + down) / 2.0f;
    c.gain[k] = (up - down) / (2.0f * G);
  }

  // check the result
  bool ok = true;
  for (int k = 0; k < 3; k++) {
    if (c.gain[k] < CAL_GAIN_MIN || c.gain[k] > CAL_GAIN_MAX || fabs(c.off[k]) > CAL_OFF_MAX) {
      snprintf(msg, sizeof(msg), "QMI8658 axis %c out of limits: offset=%.3f gain=%.4f\n", 'x' + k, c.off[k], c.gain[k]);
      calPrint(msg);
      ok = false;
    }
  }
  if (ok) {
    // once corrected each face must give 1g
    for (int f = 0; f < 6; f++) {
      float v[3];
      for (int k = 0; k < 3; k++)
        v[k] = (face[f][k] - c.off[k]) / c.gain[k];
      float err = fabs(calNorm(v) - G) / G;
      if (err > CAL_NORM_TOL) {
        snprintf(msg, sizeof(msg), "QMI8658 %s: corrected norm %.2f m/s2 (error %.1f%%)\n", calFaceName(f), calNorm(v), err * 100);
        calPrint(msg);
        ok = false;
      }
    }
  }
  if (!ok) {
    calPrint("Calibration failed, the previous calibration is kept\n");
    calFailed();
    return false;
  }

  if (!calSave(c)) {
    calPrint("Calibration failed: cannot save it\n");
    calFailed();
    return false;
  }
  accelCal = c;
  accelCalibrated = true;
  calPrint("Calibration saved\n");
  accelPrintCalibration();
  calSucceeded();
  return true;
}
