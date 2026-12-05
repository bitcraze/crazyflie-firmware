// File under test kalman_mahony.c
// @BUILD_LIB ARM_DSP_MATH
#include <float.h>
#include <math.h>
#include <string.h>
#include "unity.h"
#include "kalman_mahony.h"
#include "kalman_core.h"
#include "physicalConstants.h"
#include "kalman_mahony_scenarios.h"
#include "kalman_mahony_reference.h"

static kalmanMahony_t filter;
static kalmanMahonyParams_t params;
static kalmanCoreData_t core;
static state_t output;
static const Axis3f level = {.z = 9.81f};
static const Axis3f still = {0};
static const Axis3f latest = {.z = 1.0f};

void setUp(void)
{
  memset(&core, 0, sizeof(core));
  memset(&output, 0, sizeof(output));
  core.q[0] = 1;
  core.R[0][0] = core.R[1][1] = core.R[2][2] = 1;
  kalmanMahonyInit(&filter, core.q);
  params = (kalmanMahonyParams_t)KALMAN_MAHONY_DEFAULT_PARAMS;
}

void tearDown(void) {}

void testResetCopiesInitialYawAndClearsBias(void)
{
  const float initial[] = {cosf(0.8f), 0, 0, sinf(0.8f)};
  filter.bias[0] = 0.3f;
  filter.bias[1] = -0.3f;
  kalmanMahonyInit(&filter, initial);
  TEST_ASSERT_EQUAL_MEMORY(initial, filter.q, sizeof(initial));
  const float zero[3] = {0};
  TEST_ASSERT_EQUAL_MEMORY(zero, filter.bias, sizeof(zero));
}

void testInvalidInitialQuaternionFallsBackToIdentity(void)
{
  const float bad[] = {NAN, 0, 0, 0};
  kalmanMahonyInit(&filter, bad);
  TEST_ASSERT_EQUAL_FLOAT(1, filter.q[0]);
  TEST_ASSERT_EQUAL_FLOAT(0, filter.q[3]);
}

void testStaticTiltConvergesWithoutCorrectingYaw(void)
{
  // Synthetic stationary body tilted +0.3 rad about X.
  const Axis3f tilted = {.y = 9.81f * sinf(0.3f), .z = 9.81f * cosf(0.3f)};
  params.ki = 0;
  for (int i = 0; i < 3000; i++) {
    TEST_ASSERT_TRUE(kalmanMahonyUpdate(&filter, &params, &tilted, &still, 0.01f));
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, cosf(0.15f), filter.q[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, sinf(0.15f), filter.q[1]);
  TEST_ASSERT_EQUAL_FLOAT(0, filter.q[2]);
  TEST_ASSERT_EQUAL_FLOAT(0, filter.q[3]);
}

void testStationarySequenceRetainsOriginalEpsilonNormalization(void)
{
  for (int i = 0; i < 10000; i++) {
    TEST_ASSERT_TRUE(kalmanMahonyUpdate(&filter, &params, &level, &still, 0.01f));
  }
  TEST_ASSERT_FLOAT_WITHIN(2e-7f, 1.0f / (1.0f + 1e-6f), filter.q[0]);
  TEST_ASSERT_EQUAL_FLOAT(0, filter.q[1]);
}

void testAccelerationGateUsesRawGyroEvenWithLearnedBias(void)
{
  const Axis3f outOfGate[] = {{.z = 4.99f}, {.z = 15.01f}, {0}, {.z = NAN}, {.z = INFINITY}};
  filter.bias[0] = 0.2f;
  filter.bias[1] = -0.1f;
  for (unsigned i = 0; i < sizeof(outOfGate)/sizeof(outOfGate[0]); i++) {
    TEST_ASSERT_TRUE(kalmanMahonyUpdate(&filter, &params, &outOfGate[i], &still, 0.01f));
    TEST_ASSERT_EQUAL_FLOAT(0, filter.q[1]);
    TEST_ASSERT_EQUAL_FLOAT(0, filter.q[2]);
    TEST_ASSERT_EQUAL_FLOAT(0.2f, filter.bias[0]);
    TEST_ASSERT_EQUAL_FLOAT(-0.1f, filter.bias[1]);
  }
}

void testAccelerationGateIncludesFiveAndFifteen(void)
{
  const Axis3f bounds[] = {{.y = 3, .z = 4}, {.y = 9, .z = 12}};
  for (int i = 0; i < 2; i++) {
    kalmanMahonyInit(&filter, core.q);
    TEST_ASSERT_TRUE(kalmanMahonyUpdate(&filter, &params, &bounds[i], &still, 0.01f));
    TEST_ASSERT_TRUE(filter.q[1] > 0);
    TEST_ASSERT_TRUE(filter.bias[0] > 0);
  }
}

void testGyroGateFreezesIntegralButAppliesProportionalAndStoredBias(void)
{
  const Axis3f tilted = {.y = 3, .z = 9};
  const Axis3f fast = {.z = 1.5f};
  filter.bias[0] = 0.1f;
  TEST_ASSERT_TRUE(kalmanMahonyUpdate(&filter, &params, &tilted, &fast, 0.01f));
  TEST_ASSERT_EQUAL_FLOAT(0.1f, filter.bias[0]);
  TEST_ASSERT_TRUE(filter.q[1] > 0.0005f); // more than the stored bias alone
}

void testBiasSaturatesInBothDirectionsAndZeroKiRetainsIt(void)
{
  const Axis3f tilted = {.x = 5, .y = 5, .z = 5};
  params.ki = 5;
  filter.bias[0] = 0.299f;
  filter.bias[1] = -0.299f;
  TEST_ASSERT_TRUE(kalmanMahonyUpdate(&filter, &params, &tilted, &still, 0.01f));
  TEST_ASSERT_EQUAL_FLOAT(0.3f, filter.bias[0]);
  TEST_ASSERT_EQUAL_FLOAT(-0.3f, filter.bias[1]);
  TEST_ASSERT_EQUAL_FLOAT(0, filter.bias[2]);
  params.ki = 0;
  TEST_ASSERT_TRUE(kalmanMahonyUpdate(&filter, &params, &level, &still, 0.01f));
  TEST_ASSERT_EQUAL_FLOAT(0.3f, filter.bias[0]);
  TEST_ASSERT_EQUAL_FLOAT(-0.3f, filter.bias[1]);
}

void testInvalidGyroDtAndOverflowDoNotModifyCompanion(void)
{
  const kalmanMahony_t before = filter;
  const Axis3f bad[] = {{.x = NAN}, {.y = INFINITY}, {.z = FLT_MAX}, {.z = 1e15f}};
  for (unsigned i = 0; i < sizeof(bad)/sizeof(bad[0]); i++) {
    TEST_ASSERT_FALSE(kalmanMahonyUpdate(&filter, &params, &level, &bad[i], 0.01f));
    TEST_ASSERT_EQUAL_MEMORY(&before, &filter, sizeof(filter));
  }
  const float badDt[] = {0, -0.01f, NAN, INFINITY};
  for (unsigned i = 0; i < sizeof(badDt)/sizeof(badDt[0]); i++) {
    TEST_ASSERT_FALSE(kalmanMahonyUpdate(&filter, &params, &level, &still, badDt[i]));
    TEST_ASSERT_EQUAL_MEMORY(&before, &filter, sizeof(filter));
  }
}

void testNonfiniteGainsUseDefaultsAndFiniteGainsKeepOriginalClamps(void)
{
  const Axis3f tilted = {.y = 3, .z = 9};
  kalmanMahony_t expected = filter;
  kalmanMahonyUpdate(&expected, &params, &tilted, &still, 0.01f);
  params.kp = NAN; params.ki = INFINITY;
  kalmanMahonyUpdate(&filter, &params, &tilted, &still, 0.01f);
  TEST_ASSERT_EQUAL_MEMORY(&expected, &filter, sizeof(filter));
  kalmanMahonyInit(&filter, core.q);
  expected = filter;
  params.kp = 50; params.ki = 5;
  kalmanMahonyUpdate(&expected, &params, &tilted, &still, 0.01f);
  params.kp = 100; params.ki = 100;
  kalmanMahonyUpdate(&filter, &params, &tilted, &still, 0.01f);
  TEST_ASSERT_EQUAL_MEMORY(&expected, &filter, sizeof(filter));
}

void testMixedOutputUsesEkfYawAndMahonyTiltForAllRotations(void)
{
  // Mahony +30 deg roll; EKF +90 deg yaw.
  filter.q[0] = cosf(PI/12); filter.q[1] = sinf(PI/12);
  core.q[0] = cosf(PI/4); core.q[3] = sinf(PI/4);
  core.S[KC_STATE_PX] = 1;
  core.S[KC_STATE_PY] = 2;
  core.S[KC_STATE_PZ] = 3;
  output.position.x = 123;
  const kalmanCoreData_t before = core;
  TEST_ASSERT_TRUE(kalmanMahonyExternalize(&filter, true, &core, &latest, &output));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 30, output.attitude.roll);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0, output.attitude.pitch);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 90, output.attitude.yaw);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 1.5f - sqrtf(3), output.velocity.x);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 1, output.velocity.y);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 1 + 1.5f*sqrtf(3), output.velocity.z);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.5f, output.acc.x);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0, output.acc.y);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, sqrtf(3)/2 - 1, output.acc.z);
  TEST_ASSERT_EQUAL_FLOAT(123, output.position.x);
  TEST_ASSERT_EQUAL_MEMORY(&before, &core, sizeof(core));
}

void testEkfTiltAndCompanionYawAreRemovedFromMixedOutput(void)
{
  filter.q[0] = cosf(0.15f); filter.q[1] = sinf(0.15f);
  const float cy = cosf(0.6f), sy = sinf(0.6f);
  core.q[0] = cy; core.q[3] = sy;
  TEST_ASSERT_TRUE(kalmanMahonyExternalize(&filter, true, &core, &latest, &output));
  const quaternion_t expected = output.attitudeQuaternion;

  // Introduce EKF pitch and a different Mahony yaw, preserving EKF yaw and Mahony roll.
  const float cp = cosf(0.2f), sp = sinf(0.2f);
  core.q[0] = cy*cp; core.q[1] = -sy*sp; core.q[2] = cy*sp; core.q[3] = sy*cp;
  const float cc = cosf(-0.35f), sc = sinf(-0.35f);
  filter.q[0] = cc*cosf(0.15f); filter.q[1] = cc*sinf(0.15f);
  filter.q[2] = sc*sinf(0.15f); filter.q[3] = sc*cosf(0.15f);
  TEST_ASSERT_TRUE(kalmanMahonyExternalize(&filter, true, &core, &latest, &output));
  TEST_ASSERT_FLOAT_WITHIN(2e-5f, expected.w, output.attitudeQuaternion.w);
  TEST_ASSERT_FLOAT_WITHIN(2e-5f, expected.x, output.attitudeQuaternion.x);
  TEST_ASSERT_FLOAT_WITHIN(2e-5f, expected.y, output.attitudeQuaternion.y);
  TEST_ASSERT_FLOAT_WITHIN(2e-5f, expected.z, output.attitudeQuaternion.z);
}

void testDisabledAndInvalidExportLeaveOutputByteIdentical(void)
{
  memset(&output, 0x5a, sizeof(output));
  const state_t before = output;
  TEST_ASSERT_FALSE(kalmanMahonyExternalize(&filter, false, &core, &latest, &output));
  TEST_ASSERT_EQUAL_MEMORY(&before, &output, sizeof(output));
  filter.q[0] = NAN;
  TEST_ASSERT_FALSE(kalmanMahonyExternalize(&filter, true, &core, &latest, &output));
  TEST_ASSERT_EQUAL_MEMORY(&before, &output, sizeof(output));
  filter.q[0] = 1;
  const Axis3f badAcc = {.z = INFINITY};
  TEST_ASSERT_FALSE(kalmanMahonyExternalize(&filter, true, &core, &badAcc, &output));
  TEST_ASSERT_EQUAL_MEMORY(&before, &output, sizeof(output));
}

void testMixedOutputIsFiniteAtPitchSingularityAndYawWrap(void)
{
  filter.q[0] = cosf(PI/4); filter.q[2] = sinf(PI/4);
  for (int i = -1; i <= 1; i++) {
    core.q[0] = cosf((PI + i*1e-5f)/2);
    core.q[3] = sinf((PI + i*1e-5f)/2);
    TEST_ASSERT_TRUE(kalmanMahonyExternalize(&filter, true, &core, &latest, &output));
    TEST_ASSERT_TRUE(isfinite(output.attitude.pitch));
    TEST_ASSERT_TRUE(isfinite(output.attitude.yaw));
    TEST_ASSERT_TRUE(output.attitudeQuaternion.w >= 0);
  }
}

void testOriginalFlyingpenGoldenTrace(void)
{
  core.S[KC_STATE_PX] = 1.2f; core.S[KC_STATE_PY] = -0.3f; core.S[KC_STATE_PZ] = 0.4f;
  const Axis3f accLatest = {.x = 0.2f, .y = -0.1f, .z = 0.97f};
  for (int step = 0; step < MAHONY_SCENARIO_STEPS; step++) {
    Axis3f acc, gyro;
    float dt;
    mahonyScenario(step, &acc, &gyro, &params.kp, &params.ki, core.q, &dt);
    TEST_ASSERT_TRUE(kalmanMahonyUpdate(&filter, &params, &acc, &gyro, dt));
    TEST_ASSERT_TRUE(kalmanMahonyExternalize(&filter, true, &core, &accLatest, &output));
    if ((step + 1) % MAHONY_CHECKPOINT_INTERVAL == 0) {
      float actual[20];
      mahonyCollect(filter.q, filter.bias, &output, actual);
      const int checkpoint = (step + 1) / MAHONY_CHECKPOINT_INTERVAL - 1;
      for (int j = 0; j < 20; j++) {
        TEST_ASSERT_FLOAT_WITHIN(2e-6f, mahonyReference[checkpoint][j], actual[j]);
      }
    }
  }
}

void testCompanionCannotChangeEkfPredictionMeasurementOrCovariance(void)
{
  // Exercise the actual upstream core, including a coupled scalar measurement.
  kalmanCoreParams_t coreParams;
  kalmanCoreDefaultParams(&coreParams);
  kalmanCoreInit(&core, &coreParams, 0);
  kalmanMahonyInit(&filter, core.q);
  for (uint32_t now = 10; now <= 10000; now += 10) {
    Axis3f acc = level, gyro = {.z = 0.2f};
    kalmanCorePredict(&core, &coreParams, &acc, &gyro, now, false);
    kalmanCoreAddProcessNoise(&core, &coreParams, now);
    float h[KC_STATE_DIM] = {1, 0, 0, 0, 0, 0, 0, 0, 0};
    arm_matrix_instance_f32 H = {1, KC_STATE_DIM, h};
    kalmanCoreScalarUpdate(&core, &H, 0.001f, 0.1f);
    kalmanCoreFinalize(&core);
    kalmanCoreExternalizeState(&core, &output, &latest);
    const kalmanCoreData_t coreBefore = core;
    const state_t outputBefore = output;
    kalmanMahonyUpdate(&filter, &params, &acc, &gyro, 0.01f);
    TEST_ASSERT_FALSE(kalmanMahonyExternalize(&filter, false, &core, &latest, &output));
    TEST_ASSERT_EQUAL_MEMORY(&outputBefore, &output, sizeof(output));
    TEST_ASSERT_TRUE(kalmanMahonyExternalize(&filter, true, &core, &latest, &output));
    TEST_ASSERT_EQUAL_MEMORY(&coreBefore, &core, sizeof(core));
  }
}
