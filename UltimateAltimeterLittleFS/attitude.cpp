/***********************************************************

   Description:
   Attitude of the rocket measured by the gyroscope of the QMI8658, see attitude.h

 **********************************************************/
#include "attitude.h"
#include "accelcal.h"
#include "SensorQMI8658.hpp"

// IMU of the main sketch
extern SensorQMI8658 qmi;

float attGyro[3] = {0, 0, 0};
float attQ[4] = {1, 0, 0, 0};

static float padGravity[3] = {0, 0, 1};   // gravity direction on the pad (body frame, g)
static bool padGravityValid = false;
static float gyroBias[3] = {0, 0, 0};    // dps
static bool gyroBiasValid = false;
static unsigned long lastMicros = 0;
static float prevRate[3] = {0, 0, 0};    // body rates of the previous call (dps)

#define PAD_STILL_G_TOL     0.08f   // |a| = 1g +/- 8 %: the board does not accelerate
#define PAD_STILL_DPS       5.0f    // and turns slower than this
#define PAD_GRAVITY_ALPHA   0.05f   // low-pass filters on the pad
#define PAD_BIAS_ALPHA      0.02f
#define MAX_DT_S            0.2f    // a longer gap (blocking display...) is clipped

void attitudeConfigGyro() {
  // maximum range: a model rocket can roll at several hundreds of dps
  qmi.configGyroscope(SensorQMI8658::GYR_RANGE_1024DPS,
                      SensorQMI8658::GYR_ODR_896_8Hz,
                      SensorQMI8658::LPF_MODE_3);
}

static void attitudeFromPad();

/*
   On the pad the gyroscope is integrated all the time (attitudeUpdate()), and the attitude
   is set back to the measured pad tilt while the board is still. So when the liftoff is
   detected (above the liftoff altitude, about 1 s after the real start), the attitude
   already contains the rotations since the real start.
*/
void attitudePadUpdate() {
  attitudeUpdate();
  float ax, ay, az, gx, gy, gz;
  if (!accelReadCorrected(ax, ay, az))
    return;
  if (!qmi.getGyroscope(gx, gy, gz))
    return;
  float n = sqrt(ax * ax + ay * ay + az * az);
  float rate = sqrt(gx * gx + gy * gy + gz * gz);
  // only when the board is still: otherwise the accelerometer is not the gravity
  if (fabs(n - 1.0f) > PAD_STILL_G_TOL || rate > PAD_STILL_DPS + (gyroBiasValid ? 0 : 20))
    return;
  float a[3] = {ax / n, ay / n, az / n};
  float g[3] = {gx, gy, gz};
  for (int i = 0; i < 3; i++) {
    padGravity[i] = padGravityValid ? padGravity[i] + PAD_GRAVITY_ALPHA * (a[i] - padGravity[i]) : a[i];
    gyroBias[i] = gyroBiasValid ? gyroBias[i] + PAD_BIAS_ALPHA * (g[i] - gyroBias[i]) : g[i];
  }
  padGravityValid = true;
  gyroBiasValid = true;
  attitudeFromPad();
}

// quaternion product r = a * b (w, x, y, z)
static void qMul(const float a[4], const float b[4], float r[4]) {
  float w = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
  float x = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
  float y = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
  float z = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
  r[0] = w; r[1] = x; r[2] = y; r[3] = z;
}

static void qNormalize(float q[4]) {
  float n = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  if (n < 1e-9f) {
    q[0] = 1; q[1] = q[2] = q[3] = 0;
    return;
  }
  for (int i = 0; i < 4; i++) q[i] /= n;
}

/*
   At the liftoff: the attitude integrated since the last still instant on the pad is kept.
   If the pad was never seen still (recording started by the "w" command, board moving),
   the attitude starts from the last pad tilt known (vertical by default).
*/
void attitudeStart() {
  if (!padGravityValid) {
    attitudeFromPad();
  }
  if (lastMicros == 0) {
    lastMicros = micros();
  }
}

static void attitudeFromPad() {
  // Shortest rotation taking the measured "up" (body frame) to the world Z axis:
  // the pad tilt, without heading
  float u[3] = {padGravity[0], padGravity[1], padGravity[2]};
  float n = sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
  if (!padGravityValid || n < 0.5f) {
    u[0] = 0; u[1] = 0; u[2] = 1; n = 1;
  }
  for (int i = 0; i < 3; i++) u[i] /= n;
  // axis = u x z = (u.y, -u.x, 0), cos = u.z
  float c = u[2];
  if (c < -0.9999f) {
    // upside down: half turn around X
    attQ[0] = 0; attQ[1] = 1; attQ[2] = 0; attQ[3] = 0;
  } else {
    attQ[0] = 1 + c;
    attQ[1] = u[1];
    attQ[2] = -u[0];
    attQ[3] = 0;
    qNormalize(attQ);
  }
}

void attitudeUpdate() {
  float gx, gy, gz;
  if (!qmi.getGyroscope(gx, gy, gz))
    return;
  unsigned long now = micros();
  if (lastMicros == 0) {
    lastMicros = now;
    prevRate[0] = gx - gyroBias[0];
    prevRate[1] = gy - gyroBias[1];
    prevRate[2] = gz - gyroBias[2];
    return;
  }
  float dt = (now - lastMicros) * 1e-6f;
  lastMicros = now;
  if (dt <= 0)
    return;
  if (dt > MAX_DT_S)
    dt = MAX_DT_S;
  attGyro[0] = gx - gyroBias[0];
  attGyro[1] = gy - gyroBias[1];
  attGyro[2] = gz - gyroBias[2];
  // rotation of the body during dt: angle |omega| dt around omega (body frame), omega being
  // the mean of the previous and current rates (trapezoidal rule, right when the rate changes)
  const float DEG = 0.01745329252f;
  float wx = 0.5f * (attGyro[0] + prevRate[0]) * DEG;
  float wy = 0.5f * (attGyro[1] + prevRate[1]) * DEG;
  float wz = 0.5f * (attGyro[2] + prevRate[2]) * DEG;
  for (int i = 0; i < 3; i++) prevRate[i] = attGyro[i];
  float w = sqrt(wx * wx + wy * wy + wz * wz);
  float half = 0.5f * w * dt;
  float dq[4];
  if (w < 1e-9f) {
    dq[0] = 1; dq[1] = dq[2] = dq[3] = 0;
  } else {
    float s = sin(half) / w;
    dq[0] = cos(half); dq[1] = wx * s; dq[2] = wy * s; dq[3] = wz * s;
  }
  float r[4];
  qMul(attQ, dq, r);
  for (int i = 0; i < 4; i++) attQ[i] = r[i];
  qNormalize(attQ);
}
