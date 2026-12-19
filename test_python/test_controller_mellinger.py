#!/usr/bin/env python

import cffirmware

def test_controller_mellinger():

    ctrl = cffirmware.controllerMellinger_t()

    cffirmware.controllerMellingerInit(ctrl)

    control = cffirmware.control_t()
    setpoint = cffirmware.setpoint_t()
    setpoint.mode.z = cffirmware.modeAbs
    setpoint.position.z = 0
    setpoint.mode.x = cffirmware.modeVelocity
    setpoint.velocity.x = 0
    setpoint.mode.y = cffirmware.modeVelocity
    setpoint.velocity.y = 0
    setpoint.mode.yaw = cffirmware.modeVelocity
    setpoint.attitudeRate.yaw = 0

    state = cffirmware.state_t()
    state.attitude.roll = 0
    state.attitude.pitch = -0 # WARNING: This needs to be negated
    state.attitude.yaw = 0
    state.position.x = 0
    state.position.y = 0
    state.position.z = 0
    state.velocity.x = 0
    state.velocity.y = 0
    state.velocity.z = 0

    sensors = cffirmware.sensorData_t()
    sensors.gyro.x = 0
    sensors.gyro.y = 0
    sensors.gyro.z = 0

    step = 100

    cffirmware.controllerMellinger(ctrl, control, setpoint,sensors,state,step)
    assert control.controlMode == cffirmware.controlModeLegacy
    # control.thrust will be at a (tuned) hover-state
    assert control.roll == 0
    assert control.pitch == 0
    assert control.yaw == 0

def test_controller_mellinger_rate_mode():

    ctrl = cffirmware.controllerMellinger_t()

    cffirmware.controllerMellingerInit(ctrl)

    control = cffirmware.control_t()
    setpoint = cffirmware.setpoint_t()
    setpoint.mode.roll = cffirmware.modeVelocity
    setpoint.mode.pitch = cffirmware.modeVelocity
    setpoint.mode.yaw = cffirmware.modeVelocity
    setpoint.mode.z = cffirmware.modeDisable
    setpoint.thrust = 40000

    # Tilt the drone to check if we produce a torque to correct it. Should not happen in rate mode,
    # but was working that way (see https://github.com/bitcraze/crazyflie-firmware/pull/1753)
    q = cffirmware.rpy2quat(cffirmware.mkvec(0.3, 0.3, 0))
    state = cffirmware.state_t()
    state.attitudeQuaternion.x = q.x
    state.attitudeQuaternion.y = q.y
    state.attitudeQuaternion.z = q.z
    state.attitudeQuaternion.w = q.w

    sensors = cffirmware.sensorData_t()

    # Attitude integral from a previous mode
    ctrl.i_error_m_z = 10

    step = 100

    # Zero rate controls should not produce any torque even when tilted
    cffirmware.controllerMellinger(ctrl, control, setpoint,sensors,state,step)
    assert control.thrust == 40000
    assert control.roll == 0
    assert control.pitch == 0
    assert control.yaw == 0

    # Positive roll rate setpoint yields positive roll torque
    setpoint.attitudeRate.roll = 10
    cffirmware.controllerMellinger(ctrl, control, setpoint,sensors,state,step)
    assert control.roll > 0

    # Positive pitch rate setpoint yields positive pitch torque
    setpoint.attitudeRate.roll = 0
    setpoint.attitudeRate.pitch = 10
    cffirmware.controllerMellinger(ctrl, control, setpoint,sensors,state,step)
    assert control.pitch > 0
