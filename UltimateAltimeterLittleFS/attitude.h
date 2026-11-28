/***********************************************************

   Description:
   Attitude of the rocket measured by the gyroscope of the QMI8658 (UltimateAltimeter 0.8).

   - On the pad (attitudePadUpdate(), called at each turn of the main loop): the gyroscope
     is integrated all the time; when the board does not move, the gravity seen by the
     accelerometer gives the tilt of the rocket, the gyroscope reading gives its bias (both
     low-pass filtered) and the attitude is set back to this tilt (no heading: the rotation
     around the vertical is set to 0). The liftoff is detected above the liftoff altitude,
     about 1 s after the real start: the rotations of that second are not lost.
   - At the liftoff (attitudeStart()): the bias is frozen (no more pad update).
   - In flight (attitudeUpdate(), called as often as possible in the recording loop): the
     body rates (dps, bias removed) are integrated with the real elapsed time (micros()):
     q = q * exp(omega * dt / 2). Integrating at the loop rate, and not at the 150 ms
     logging rate, keeps the attitude right even with fast rolls.
   - Each logged sample stores the body rates (dps) and the quaternion.

   Frames: body frame = axes of the QMI8658; world frame = Z up, X and Y horizontal (X is
   the horizontal direction of the board X axis on the pad, or of its Y axis when X is
   vertical). The quaternion turns a body vector into a world vector.
   Limits: a gyroscope drifts; with the bias measured on the pad the drift stays small
   during a flight, but it grows during a long descent. The range is +/-1024 dps (maximum of
   SensorLib), a faster rotation is clipped.
 **********************************************************/
#ifndef _ATTITUDE_H
#define _ATTITUDE_H

#include <Arduino.h>

// last body rates (dps, bias removed) and attitude quaternion (w, x, y, z)
extern float attGyro[3];
extern float attQ[4];

// configure the gyroscope (range, rate), call it in setup() after the IMU init
void attitudeConfigGyro();
// on the pad: pad tilt and gyroscope bias (only when the board does not move)
void attitudePadUpdate();
// at the liftoff: attitude from the pad tilt, bias frozen
void attitudeStart();
// in flight: integrate the gyroscope since the last call
void attitudeUpdate();

#endif // _ATTITUDE_H
