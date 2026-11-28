/*
 * File: kalman.h
 * Description: 1D Kalman filter implementation for barometric altitude estimation.
 * Author: Boris du Reau
 * Copyright (c) 2012-2026 Boris du Reau
 */

#ifndef _KALMAN_H
#define _KALMAN_H

class Kalman {
  public:
    Kalman();
    float KalmanCalc(float altitude);
    void setKalmanQ(float Q);
    void setKalmanR(float R);

  private:
    float f_1 = 1.0f;
    float kalman_x;
    float kalman_x_last;
    float kalman_p;
    float kalman_p_last;
    float kalman_k;
    float kalman_q;
    float kalman_r;
    float kalman_x_temp;
    float kalman_p_temp;
};

#endif // _KALMAN_H
