/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef __KALMAN_MAHONY_H__
#define __KALMAN_MAHONY_H__

#include "kalman_core.h"

// Output-only Mahony companion to the EKF. Quaternion order is w, x, y, z.
typedef struct {
  float q[4];
  float bias[3];
} kalmanMahony_t;

typedef struct {
  float kp;
  float ki;
} kalmanMahonyParams_t;

#define KALMAN_MAHONY_DEFAULT_PARAMS { .kp = 0.7f, .ki = 0.03f }

// Start with the EKF's initial quaternion and zero integral feedback.
void kalmanMahonyInit(kalmanMahony_t* self, const float initialQuaternion[4]);

// acc: m/s^2, gyro: rad/s, dt: seconds; call at each EKF prediction.
// Invalid gyro/dt/state leaves the companion unchanged and returns false.
// Invalid/out-of-gate acceleration retains the original raw-gyro integration.
bool kalmanMahonyUpdate(kalmanMahony_t* self, const kalmanMahonyParams_t* params,
                        const Axis3f* acc, const Axis3f* gyro, float dt);

// Call AFTER kalmanCoreExternalizeState. Reads core only; overwrites output
// attitude, velocity and acceleration using Mahony tilt + EKF yaw. Position
// and all internal EKF state are untouched. acc is the latest sample in g.
// Disabled or invalid inputs leave *output byte-for-byte unchanged.
bool kalmanMahonyExternalize(const kalmanMahony_t* self, bool enabled, const kalmanCoreData_t* core,
                            const Axis3f* acc, state_t* output);

#endif
