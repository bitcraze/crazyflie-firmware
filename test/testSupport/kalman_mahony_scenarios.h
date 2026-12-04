/* SPDX-License-Identifier: GPL-3.0-only
 * Deterministic synthetic inputs shared by the reference generator and tests.
 * No filter equations live here. See tools/test/generate_mahony_reference.py.
 */
#pragma once
#include <math.h>
#define MAHONY_SCENARIO_STEPS 2400
#define MAHONY_CHECKPOINT_INTERVAL 40

static void mahonyScenario(int step, Axis3f* acc, Axis3f* gyro,
                           float* kp, float* ki,
                           float qKalman[4], float* dt)
{
  const int phase = step / 200;
  const float t = step * 0.01f;
  *acc = (Axis3f){ .x = 2.0f * sinf(t), .y = 3.0f * cosf(t), .z = 9.0f };
  *gyro = (Axis3f){ .x = 0.2f * cosf(t), .y = -0.1f * sinf(t), .z = 0.3f };
  *kp = 0.7f;
  *ki = 0.03f;
  *dt = (step % 7 == 0) ? 0.012f : 0.01f;
  switch (phase) {
    case 0: *acc = (Axis3f){.z = 9.81f}; *gyro = (Axis3f){0}; break;
    case 1: gyro->z = 1.6f; break; // integral gate closed
    case 2: acc->z = 16.0f; break; // raw gyro, learned bias not applied
    case 3: *acc = (Axis3f){0}; break;
    case 4: *acc = (Axis3f){.x = 3.0f, .z = 4.0f}; break; // norm exactly 5
    case 5: *acc = (Axis3f){.y = 9.0f, .z = 12.0f}; break; // norm exactly 15
    case 7: *ki = 0.0f; break;
    case 8: *kp = 0.0f; *ki = 5.0f; break;
    case 9: *acc = (Axis3f){.z = NAN}; break; // original raw-gyro fallback
    case 10: gyro->z = (step % 2 == 0) ? 1.499f : 1.5f; break;
    case 11: *kp = 1.1f; *ki = 0.06f; break;
  }
  // Independent EKF yaw sweeps through both sides of the +/- pi boundary.
  const float halfYaw = 0.5f * (-3.6f + 0.004f * step);
  qKalman[0] = cosf(halfYaw);
  qKalman[1] = 0.0f;
  qKalman[2] = 0.0f;
  qKalman[3] = sinf(halfYaw);
}

static void mahonyCollect(const float q[4], const float bias[3], const state_t* out, float values[20])
{
  for (int j = 0; j < 4; j++) values[j] = q[j];
  for (int j = 0; j < 3; j++) values[4+j] = bias[j];
  values[7] = out->attitudeQuaternion.w;
  values[8] = out->attitudeQuaternion.x;
  values[9] = out->attitudeQuaternion.y;
  values[10] = out->attitudeQuaternion.z;
  values[11] = out->velocity.x; values[12] = out->velocity.y; values[13] = out->velocity.z;
  values[14] = out->acc.x; values[15] = out->acc.y; values[16] = out->acc.z;
  values[17] = out->attitude.roll; values[18] = out->attitude.pitch; values[19] = out->attitude.yaw;
}
