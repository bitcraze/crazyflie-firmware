/* SPDX-License-Identifier: GPL-3.0-only
 * Mahony mixed output extracted from SEOSUK/FLYINGPEN-FIRMWARE
 * FLYINGPEN 738a2047fdfeee7f33b2bb69c01dc61adbeb7d14, kalman_core.c.
 * Preserve the validated arithmetic, gates and output rotation. This module
 * never feeds attitude corrections back into the EKF.
 */
#include <math.h>
#include <string.h>

#include "kalman_mahony.h"
#include "physicalConstants.h"

#define COMP_BIAS_LIMIT (0.30f)
#define COMP_GYRO_GATE (1.50f)
#define COMP_EPS (1e-6f)
#define COMP_ACC_MIN_NORM (5.0f)
#define COMP_ACC_MAX_NORM (15.0f)

static void quatEnsurePositiveWLocal(float q[4])
{
  if (q[0] < 0.0f) {
    q[0] = -q[0]; q[1] = -q[1]; q[2] = -q[2]; q[3] = -q[3];
  }
}

static void quatNormalize(float q[4])
{
  // Keep FLYINGPEN's epsilon in the denominator, including its norm offset.
  float n = arm_sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]) + COMP_EPS;
  q[0] /= n; q[1] /= n; q[2] /= n; q[3] /= n;
}

static void quatConj(const float q[4], float qc[4])
{
  qc[0] = q[0];
  qc[1] = -q[1];
  qc[2] = -q[2];
  qc[3] = -q[3];
}

static void quatMul(const float a[4], const float b[4], float out[4])
{
  out[0] = a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3];
  out[1] = a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2];
  out[2] = a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1];
  out[3] = a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0];
}

static float quatYawRad(const float q[4])
{
  const float qw = q[0], qx = q[1], qy = q[2], qz = q[3];
  return atan2f(2.0f*(qx*qy + qw*qz), (qw*qw + qx*qx - qy*qy - qz*qz));
}

static void quatFromYawRad(float yaw, float qYaw[4])
{
  const float half = 0.5f * yaw;
  qYaw[0] = arm_cos_f32(half);
  qYaw[1] = 0.0f;
  qYaw[2] = 0.0f;
  qYaw[3] = arm_sin_f32(half);
  quatNormalize(qYaw);
}

static void buildMixedQuatYawKalmanTiltComp(const float qKal[4], const float qComp[4], float qOut[4])
{
  // qOut = yaw(qKal) * conjugate(yaw(qComp)) * qComp.
  float qYawKal[4], qYawComp[4];
  quatFromYawRad(quatYawRad(qKal),  qYawKal);
  quatFromYawRad(quatYawRad(qComp), qYawComp);

  float qYawCompConj[4];
  quatConj(qYawComp, qYawCompConj);

  float qTiltComp[4];
  quatMul(qYawCompConj, qComp, qTiltComp);
  quatNormalize(qTiltComp);
  quatEnsurePositiveWLocal(qTiltComp);

  quatMul(qYawKal, qTiltComp, qOut);
  quatNormalize(qOut);

  quatEnsurePositiveWLocal(qOut);
}

static bool quatIntegrateGyro(float q[4], const Axis3f* gyro, float dt)
{
  // Right-multiply by the body angular increment: q <- q * deltaQ.
  float dtwx = dt * gyro->x;
  float dtwy = dt * gyro->y;
  float dtwz = dt * gyro->z;

  float angle = arm_sqrt(dtwx*dtwx + dtwy*dtwy + dtwz*dtwz) + COMP_EPS;
  // CMSIS sin/cos use an integer table index; reject overflow before calling them.
  if (!isfinite(angle) || angle * (0.5f / (2.0f * PI)) >= 2147483520.0f) {
    return false;
  }
  float ca = arm_cos_f32(angle * 0.5f);
  float sa = arm_sin_f32(angle * 0.5f);
  float dq[4] = { ca, sa*dtwx/angle, sa*dtwy/angle, sa*dtwz/angle };

  float q0 = dq[0]*q[0] - dq[1]*q[1] - dq[2]*q[2] - dq[3]*q[3];
  float q1 = dq[1]*q[0] + dq[0]*q[1] + dq[3]*q[2] - dq[2]*q[3];
  float q2 = dq[2]*q[0] - dq[3]*q[1] + dq[0]*q[2] + dq[1]*q[3];
  float q3 = dq[3]*q[0] + dq[2]*q[1] - dq[1]*q[2] + dq[0]*q[3];

  q[0] = q0; q[1] = q1; q[2] = q2; q[3] = q3;
  quatNormalize(q);
  return true;
}

static void quatToBodyZ(const float q[4], float g_est[3])
{
  float qw = q[0], qx = q[1], qy = q[2], qz = q[3];

  g_est[0] = 2.0f * (qx * qz - qw * qy);
  g_est[1] = 2.0f * (qw * qx + qy * qz);
  g_est[2] = qw * qw - qx * qx - qy * qy + qz * qz;
}

static inline float clampf(float x, float lo, float hi)
{
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

static bool complementaryUpdate(kalmanMahony_t* self, const kalmanMahonyParams_t* params, const Axis3f* acc, const Axis3f* gyro, float dt)
{
  const float ax = acc->x;
  const float ay = acc->y;
  const float az = acc->z;

  const float an2 = ax*ax + ay*ay + az*az;

  // Preserve raw-gyro integration outside the gate: do not apply stored bias.
  if (!isfinite(an2) || an2 < COMP_EPS) {
    return quatIntegrateGyro(self->q, gyro, dt);
  }

  const float an = arm_sqrt(an2);
  if (an < COMP_ACC_MIN_NORM || an > COMP_ACC_MAX_NORM) {
    return quatIntegrateGyro(self->q, gyro, dt);
  }

  const float inv_an = 1.0f / an;
  // A level, stationary Crazyflie measures +g on body Z.
  float g_meas[3] = { ax * inv_an, ay * inv_an, az * inv_an };

  float g_est[3];
  quatToBodyZ(self->q, g_est);

  float ex = g_meas[1]*g_est[2] - g_meas[2]*g_est[1];
  float ey = g_meas[2]*g_est[0] - g_meas[0]*g_est[2];
  // cross(measured, predicted), with its yaw component deliberately omitted.

  const float gx = gyro->x;
  const float gy = gyro->y;
  const float gz = gyro->z;
  const float gnorm = arm_sqrt(gx*gx + gy*gy + gz*gz) + COMP_EPS;

  if (gnorm < COMP_GYRO_GATE) {
    self->bias[0] += params->ki * ex * dt;
    self->bias[1] += params->ki * ey * dt;
    self->bias[2]  = 0.0f;

    const float lim = COMP_BIAS_LIMIT;
    self->bias[0] = clampf(self->bias[0], -lim, lim);
    self->bias[1] = clampf(self->bias[1], -lim, lim);
  }

  // With the gyro gate closed, hold the integral but continue applying it.
  Axis3f omegaCorr;
  omegaCorr.x = gx + params->kp * ex + self->bias[0];
  omegaCorr.y = gy + params->kp * ey + self->bias[1];
  omegaCorr.z = gz;

  return quatIntegrateGyro(self->q, &omegaCorr, dt);
}

static bool usableQuaternion(const float q[4])
{
  const float n2 = q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
  return isfinite(n2) && n2 > COMP_EPS;
}

static bool finiteAxis(const Axis3f* v)
{
  return isfinite(v->x) && isfinite(v->y) && isfinite(v->z);
}

static kalmanMahonyParams_t sanitizedParams(const kalmanMahonyParams_t* params)
{
  const kalmanMahonyParams_t defaults = KALMAN_MAHONY_DEFAULT_PARAMS;
  kalmanMahonyParams_t result = {
    .kp = isfinite(params->kp) ? clampf(params->kp, 0.0f, 50.0f) : defaults.kp,
    .ki = isfinite(params->ki) ? clampf(params->ki, 0.0f, 5.0f) : defaults.ki,
  };
  return result;
}

void kalmanMahonyInit(kalmanMahony_t* self, const float initialQuaternion[4])
{
  *self = (kalmanMahony_t){ .q = {1.0f, 0.0f, 0.0f, 0.0f} };
  if (usableQuaternion(initialQuaternion)) {
    memcpy(self->q, initialQuaternion, sizeof(self->q));
  }
}

bool kalmanMahonyUpdate(kalmanMahony_t* self, const kalmanMahonyParams_t* params,
                        const Axis3f* acc, const Axis3f* gyro, float dt)
{
  if (!isfinite(dt) || dt <= 0.0f || !finiteAxis(gyro) || !usableQuaternion(self->q)
      || !isfinite(self->bias[0]) || !isfinite(self->bias[1]) || !isfinite(self->bias[2])) {
    return false;
  }
  const kalmanMahonyParams_t gains = sanitizedParams(params);
  // Commit only a finite update. A bad gyro sample must not poison later output.
  kalmanMahony_t next = *self;
  if (!complementaryUpdate(&next, &gains, acc, gyro, dt) || !usableQuaternion(next.q)
      || !isfinite(next.bias[0]) || !isfinite(next.bias[1])) {
    return false;
  }
  *self = next;
  return true;
}

bool kalmanMahonyExternalize(const kalmanMahony_t* self, bool enabled, const kalmanCoreData_t* core,
                            const Axis3f* acc, state_t* output)
{
  if (!enabled || !usableQuaternion(self->q) || !usableQuaternion(core->q) || !finiteAxis(acc)
      || !isfinite(core->S[KC_STATE_PX]) || !isfinite(core->S[KC_STATE_PY])
      || !isfinite(core->S[KC_STATE_PZ])) {
    return false;
  }
  float qOut[4];
  buildMixedQuatYawKalmanTiltComp(core->q, self->q, qOut);
  if (!usableQuaternion(qOut)) {
    return false;
  }
  const float* qAtt = qOut;
  state_t next = *output;
  float qw = qAtt[0], qx = qAtt[1], qy = qAtt[2], qz = qAtt[3];

  float R00 = qw*qw + qx*qx - qy*qy - qz*qz;
  float R01 = 2 * qx*qy - 2 * qw*qz;
  float R02 = 2 * qx*qz + 2 * qw*qy;

  float R10 = 2 * qx*qy + 2 * qw*qz;
  float R11 = qw*qw - qx*qx + qy*qy - qz*qz;
  float R12 = 2 * qy*qz - 2 * qw*qx;

  float R20 = 2 * qx*qz - 2 * qw*qy;
  float R21 = 2 * qy*qz + 2 * qw*qx;
  float R22 = qw*qw - qx*qx - qy*qy + qz*qz;

  next.velocity = (velocity_t){
      .x = R00*core->S[KC_STATE_PX] + R01*core->S[KC_STATE_PY] + R02*core->S[KC_STATE_PZ],
      .y = R10*core->S[KC_STATE_PX] + R11*core->S[KC_STATE_PY] + R12*core->S[KC_STATE_PZ],
      .z = R20*core->S[KC_STATE_PX] + R21*core->S[KC_STATE_PY] + R22*core->S[KC_STATE_PZ]
  };

  // Latest accelerometer sample is in g; subtract world gravity on Z only.
  next.acc = (acc_t){
      .x = R00*acc->x + R01*acc->y + R02*acc->z,
      .y = R10*acc->x + R11*acc->y + R12*acc->z,
      .z = R20*acc->x + R21*acc->y + R22*acc->z - 1
  };

  float yaw   = atan2f(2*(qx*qy+qw*qz) , qw*qw + qx*qx - qy*qy - qz*qz);
  float pitch = asinf(clampf(-2*(qx*qz - qw*qy), -1.0f, 1.0f));
  float roll  = atan2f(2*(qy*qz+qw*qx) , qw*qw - qx*qx - qy*qy + qz*qz);

  next.attitude = (attitude_t){
      .roll  = roll*RAD_TO_DEG,
      .pitch = -pitch*RAD_TO_DEG,
      .yaw   = yaw*RAD_TO_DEG
  };

  next.attitudeQuaternion = (quaternion_t){
      .w = qAtt[0], .x = qAtt[1], .y = qAtt[2], .z = qAtt[3]
  };

  if (!isfinite(next.velocity.x) || !isfinite(next.velocity.y) || !isfinite(next.velocity.z)
      || !isfinite(next.acc.x) || !isfinite(next.acc.y) || !isfinite(next.acc.z)) {
    return false;
  }
  *output = next;
  return true;
}
