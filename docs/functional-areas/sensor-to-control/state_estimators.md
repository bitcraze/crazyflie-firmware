---
title: State estimation
page_id: state_estimators
---



A state estimator turns sensor signals into an estimate of the state that the crazyflie is in. This is an essential part of crazyflie's stabilizing system, as explained in the [overview page](/docs/functional-areas/sensor-to-control/index.md). State estimation is really important in quadrotors (and robotics in general). The Crazyflie needs to know first of all in which angles it is at (roll, pitch, yaw). If it would be flying at a few degrees slanted in roll, the crazyflie would accelerate into that direction. Therefore the controller needs to know good estimate of current angles’ state and compensate for it. For a step higher in autonomy, a good position estimate becomes important too, since you would like it to move reliably from A to B.

* [Complementary filter](#complementary-filter)
* [Extended Kalman filter](#extended-kalman-filter)
- [Unscented  Kalman filter](#unscented-kalman-filter) (Experimental)
* [References](#references)

## Complementary filter

![complementary filter](/docs/images/complementary_filter.png){:width="500"}

The complementary filter is very lightweight and efficient filter which in general only uses the IMU output of the gyroscope (angle rate) and the accelerometer. The estimator has been extended to also include output of the ToF distance measurement of the [Zranger deck](https://store.bitcraze.io/collections/decks/products/z-ranger-deck-v2). The estimated output is the Crazyflie’s attitude (roll, pitch, yaw) and its altitude (in the z direction). These values can be used by the controller and are meant to be used for manual control.

To checkout the implementation details, please look the firmware in `estimator_complementary.c` and `sensfusion6.c`. The complementary filter is set as the default state estimator on the Crazyflie firmware, unless a deck is mounted which requires the Extended Kalman filter.

## Extended Kalman filter

![extended kalman filter](/docs/images/extended_kalman_filter.png){:width="500"}

The (extended) Kalman filter (EKF) is step up in complexity compared to the complementary filter, as it accepts more sensor outputs of both internal and external sensors. It is a recursive filter that estimates the current state of the Crazyflie based on incoming measurements (in combination with a predicted standard deviation of the noise), the measurement model and the model of the system itself.

We will not go into detail on this but we encourage people to learn more about EKFs by reading up some material like [this](https://idsc.ethz.ch/education/lectures/recursive-estimation.html).

Because of more state estimation possibilities, we prefer the EKF for certain decks that can provide information for **full pose estimation** (position/velocity + attitude). These are: [Flowdeck v2](https://store.bitcraze.io/collections/decks/products/flow-deck-v2), [Loco positioning deck](https://store.bitcraze.io/collections/positioning/products/loco-positioning-deck), [Lighthouse deck](https://store.bitcraze.io/products/lighthouse-positioning-deck), Mocap deck [passive](https://store.bitcraze.io/products/motion-capture-marker-deck) / [active](https://store.bitcraze.io/products/active-marker-deck). The estimator preferences of these decks are set in their [deck api](/docs/userguides/deck.md).

Here we will explain a couple of important elements that are essential to the implementation, however we do encourage people also look into the code `estimator_kalman.c` and `kalman_core.c`. Also read the papers [1] and [2] for implementation details.

### Optional Mahony tilt / EKF yaw output

The Kalman estimator can optionally combine Mahony roll/pitch with EKF yaw for the attitude sent to the controller. The mixed quaternion also rotates the output velocity and acceleration. The EKF's internal state, covariance, measurement updates and position output remain unchanged.

This output mode primarily targets sustained physical interaction and quasi-static contact. Large dynamic accelerations can cause errors in the accelerometer-based tilt estimate.

First, enable **Enable optional Mahony tilt / EKF yaw output** under **Controllers and Estimators** in `make menuconfig`, then build and flash the firmware using the [kbuild instructions](/docs/development/kbuild.md). This sets `CONFIG_ESTIMATOR_KALMAN_MAHONY=y` and requires `CONFIG_ESTIMATOR_KALMAN_ENABLE=y`. For flight, leave `CONFIG_ESTIMATOR_KALMAN_GENERAL_PURPOSE` disabled.

The build option is disabled by default. When included, the feature exposes these standard Crazyflie firmware parameters:

| Parameter | Type | Firmware default | Description |
| --- | --- | --- | --- |
| `kalman.mixedAtt` | UINT8 | 0 | Set to 1 to enable mixed output; set to 0 for standard EKF output. |
| `kalman.compKp` | FLOAT | 0.7 | Mahony proportional gain. |
| `kalman.compKi` | FLOAT | 0.03 | Mahony integral gain. |

`mixedAtt` is not persistent and starts disabled after reboot. The gains support persistent storage; explicitly setting them in YAML applies the values shown below even if other values were previously stored. If the build option is disabled, these three parameters are absent from the firmware parameter table.

Set `kalman.mixedAtt` before flight and allow the attitude estimate to converge before takeoff. Switching output modes during flight can introduce discontinuities in attitude and velocity output. When the feature is included in the build, Mahony estimation continues alongside the EKF even when `kalman.mixedAtt=0`.

For Crazyswarm2, use the `cpp` (default) or `cflib` hardware backend and merge this example into the existing `all.firmware_params` section of `crazyflies.yaml`. Keep the other settings and robot definitions in your file:

```yaml
all:
  firmware_params:
    stabilizer:
      estimator: 2
    kalman:
      mixedAtt: 1
      compKp: 0.7
      compKi: 0.03
```

`stabilizer.estimator: 2` selects the existing Kalman estimator. Use integer `0` or `1` for `mixedAtt` and numeric values for the gains. Crazyswarm2 forwards these settings through its existing CRTP parameter interface; no additional YAML parser or Crazyswarm2 source changes are needed. The example uses the original Mahony gains.

Set `mixedAtt: 0` to select standard EKF output. The `kalman.mixedActive` log variable reports whether mixed output was applied. Internally, the EKF continues to use its own attitude, so its internal state and the mixed output can differ. This is a design limitation of the output selection.

### Kalman supervisor

The Kalman filter has a supervisor that resets the state estimation if the values get out of bounds. This can be found here in `kalman_supervisor.c`.

### Measurement Models

This section will explain how the signals of the sensors are transformed to state estimates. These equations are the base of the measurement models of the EKF.

* [Flowdeck Measurement Model](#flowdeck-measurement-model)
* [Locodeck Measurement Model](/docs/functional-areas/loco-positioning-system/index.md)
* [Lighthouse Measurement Model](/docs/functional-areas/lighthouse/kalman_measurement_model.md)


#### Flowdeck Measurement Model

This illustration explains how the height from the VL53L1x sensor and flow from the PMW3901 sensor are combined to calculate velocity. This has been implemented by the work of [3] and can be found in `kalman_core.c` in the function `kalmanCoreUpdateWithFlow()` for the velocity and in `mm_tof.c` for the height.

![flowdeck velocity](/docs/images/flowdeck_velocity.png){:width="600"}

## Unscented Kalman Filter
**NOTE**
*This is still in the experimental phase, so it would need to be enabled in [kbuild](/docs/development/kbuild.md) in 'Controllers and Estimators' and Enable error-state UKF estimator'*

The error-state unscented Kalman Filter (error-state UKF) is another navigational algorithm for the Crazyflie whose objective is improving navigation quality when relying on the Loco-Positioning system. It combines a strapdown navigation algorithm [4] performing a time integration of the accelerometer and gyrosope measurements with an unscented Kalman-Filter estimating the error-state between the strapdown navigation solution and the true position by means of the deck measurements. Just like the EKF described above the UKF is a recursive filter. However, compared to an EKF approach, the UKF does not rely on linearizing the nonlinear measurement equations but instead employs deterministically chosen sigma-points to approximate the mean and the covariance of the error-state. This enhances the approximation accuracy, which turns out to be particularly advantageous when using the Loco-Positioning-System for absolute positioning. The algorithm is described in more details in reference [5]. Further details on deriving error-state predictions models as well as more detailed derivation of the UKF approach can be found in [6] and [7].

In its current implementation, the algorithm is able to fuse the following measurements:

* Loco-Positioning Time difference of arrival (TdoA)
* Flow-Deck v2
 

The time-of-flight measurements of the flow-deck are also subject to a simple outlier rejection scheme, allowing the Crazyflie to pass over ground obstacles without causing height jumps. The default parameterization consideres a Crazyflie 2.1 quadcpopter fusing Loco-Positioning and/or Flow-Deck measurements. When solely fusing Flow-Deck measurments, the quality gate for time-of-flight measurments (Parameter  "ukf.qualityGateTof") has to be increased.



## References
[1] Mueller, Mark W., Michael Hamer, and Raffaello D'Andrea. "Fusing ultra-wideband range measurements with accelerometers and rate gyroscopes for quadrocopter state estimation." 2015 IEEE International Conference on Robotics and Automation (ICRA). IEEE, 2015.

[2] Mueller, Mark W., Markus Hehn, and Raffaello D’Andrea. "Covariance correction step for kalman filtering with an attitude." Journal of Guidance, Control, and Dynamics 40.9 (2017): 2301-2306.

[3] M. Greiff, Modelling and Control of the Crazyflie Quadrotor for Aggressive and Autonomous Flight by Optical Flow Driven State Estimation, Master’s thesis, Lund University, 2017

[4] D.H. Titterton, J.L. Weston, “Strapdown Inertial Navigation Technology - Second Edition”, Institution of Electrical Engineers, 2004

[5] Kefferpütz, Klaus, McGuire, Kimberly. "Error-State Unscented Kalman-Filter for UAV Indoor Navigation", 25th International Conference on Information Fusion (FUSION), Linköping, Schweden, 2022

[6] J. Sola, “Quaternion kinematics for the error-state Kalman filter”, arXiv:1711.02508, November 2017

[7] S.J. Julier, J.K. Uhlmann, “A New Extension of the Kalman Filter to Nonlinear Systems“, Signal Processing, Sensor Fusion, and Target Recognition VI, Aerosense 97, Orlando, USA, 1997
