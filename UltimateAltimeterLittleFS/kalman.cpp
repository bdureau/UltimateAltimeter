/*
 * File: kalman.cpp
 * Description: 1D Kalman filter routines for sensor data smoothing.
 * Author: Boris du Reau
 * Copyright (c) 2012-2026 Boris du Reau
 */

#include "kalman.h"

/*
 * Kalman() constructor, initializes filter variables and default covariances.
 */
Kalman::Kalman()
{
  // kalman_q: Process noise variance (system model dynamics)
  // kalman_r: Measurement noise variance (sensor measurement noise)
  kalman_q = 0.2f;
  kalman_r = 4.0f;

  kalman_x = 0.0f;
  kalman_p = 1.0f;
  kalman_x_temp = 0.0f;
  kalman_p_temp = 1.0f;

  kalman_x_last = 0.0f;
  kalman_p_last = 1.0f;
}

void Kalman::setKalmanQ(float Q) {
  kalman_q = Q;
}

void Kalman::setKalmanR(float R) {
  kalman_r = R;
}

/*
 * KalmanCalc() - Updates state estimate with a new scalar measurement.
 * val: Raw altitude measurement from sensor
 * returns: Filtered altitude estimate
 */
float Kalman::KalmanCalc(float val)
{
  // 1. Time Update / Prediction: project state and error covariance ahead
  kalman_x_temp = kalman_x_last;
  kalman_p_temp = kalman_p_last + kalman_q;

  // 2. Measurement Update / Correction: compute Kalman gain
  kalman_k = kalman_p_temp / (kalman_p_temp + kalman_r);

  // Update estimate with measurement
  kalman_x = kalman_x_temp + (kalman_k * (val - kalman_x_temp));

  // Update error covariance
  kalman_p = (f_1 - kalman_k) * kalman_p_temp;

  // Save current state for next iteration
  kalman_x_last = kalman_x;
  kalman_p_last = kalman_p;

  return kalman_x;
}
