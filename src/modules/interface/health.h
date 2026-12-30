/**
 *    ||          ____  _ __                           
 * +------+      / __ )(_) /_______________ _____  ___ 
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie control firmware
 *
 * Copyright (C) 2011-2012 Bitcraze AB
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, in version 3.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 *
 * health.h - Receive information requests and send them back to the client
 */
#ifndef __HEALTH_H__
#define __HEALTH_H__
 
#include "sensors.h"
#include "stabilizer_types.h"

/**
 * Function that returns true if a health test has been started
 */
bool healthShallWeRunTest(void);

/**
 * Function running the health tests which should be called periodically at
 * the stabilizer loop rate.
 *
 * The tests do not drive the motors directly, the caller is responsible for
 * sending the values in motorPwm to the motors after each call.
 *
 * @param sensors  Sensor data structure with recently acquired data.
 * @param motorPwm  Motor values, updated when a test needs to change them. Must
 *                  hold the values from the previous cycle when called.
 */
void healthRunTests(sensorData_t *sensors, motors_thrust_pwm_t *motorPwm);

#endif //__HEALTH_H__

