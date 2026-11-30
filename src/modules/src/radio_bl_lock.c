/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie control firmware
 *
 * Copyright (C) 2026 Bitcraze AB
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
 * radio_bl_lock.c - Radio bootloader USB lock
 */

#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "semphr.h"
#include "timers.h"

#include "radio_bl_lock.h"
#include "syslink.h"
#include "param.h"
#include "debug.h"

// Persistent setting, opt-in
static uint8_t radioBlLock = 0;
// 1 when the nRF51 has acknowledged a lock packet with the lock enabled
static uint8_t radioBlLockActive = 0;

static volatile bool usbHostPresent = false;
static volatile bool isStarted = false;
// Set when the USB interrupt could not defer a send: the periodic resend covers it
static volatile bool sendFromIsrFailed = false;

// Serializes reading the state and sending it, so that the last packet sent
// always carries the latest state.
static SemaphoreHandle_t sendMutex;
static StaticSemaphore_t sendMutexBuffer;
static uint8_t lastSentFlags = 0xFF;

// Periodic resend, covers a lost syslink frame, a failed deferred send and an
// nRF51 restart
#define RESEND_PERIOD_MS 1000
static TimerHandle_t resendTimer;
static StaticTimer_t resendTimerBuffer;

static uint8_t currentFlags(void)
{
  uint8_t flags = 0;
  if (radioBlLock) {
    flags |= RADIO_BL_LOCK_FLAG_LOCK_ENABLED;
  }
  if (usbHostPresent) {
    flags |= RADIO_BL_LOCK_FLAG_USB_HOST_PRESENT;
  }
  return flags;
}

static void sendFlags(uint8_t syslinkType)
{
  SyslinkPacket slp;

  xSemaphoreTake(sendMutex, portMAX_DELAY);

  uint8_t flags = currentFlags();
  slp.type = syslinkType;
  slp.length = 1;
  slp.data[0] = flags;
  syslinkSendPacket(&slp);

  if (flags != lastSentFlags) {
    DEBUG_PRINT("Radio bootloader lock %s, USB host %s\n",
                (flags & RADIO_BL_LOCK_FLAG_LOCK_ENABLED) ? "enabled" : "disabled",
                (flags & RADIO_BL_LOCK_FLAG_USB_HOST_PRESENT) ? "present" : "absent");
    lastSentFlags = flags;
  }

  xSemaphoreGive(sendMutex);
}

// Runs in the timer service task
static void sendLockPacketDeferred(void *param1, uint32_t param2)
{
  sendFlags(SYSLINK_SYS_RADIO_BL_LOCK);
}

// Runs in the timer service task
static void resendTimerCallback(TimerHandle_t timer)
{
  if (sendFromIsrFailed) {
    sendFromIsrFailed = false;
    DEBUG_PRINT("Radio bootloader lock update was delayed\n");
  }
  sendFlags(SYSLINK_SYS_RADIO_BL_LOCK);
}

void radioBlLockStart(void)
{
  if (isStarted) {
    return;
  }

  sendMutex = xSemaphoreCreateMutexStatic(&sendMutexBuffer);
  resendTimer = xTimerCreateStatic("radioBlLock", M2T(RESEND_PERIOD_MS), pdTRUE,
                                   NULL, resendTimerCallback, &resendTimerBuffer);
  // Set before reading the state: any change from now on triggers a new send
  isStarted = true;
  sendFlags(SYSLINK_SYS_RADIO_BL_LOCK);
  xTimerStart(resendTimer, portMAX_DELAY);
}

void radioBlLockSendRadioReady(void)
{
  radioBlLockStart();
  sendFlags(SYSLINK_RADIO_READY);
}

void radioBlLockSetUsbHostPresentFromIsr(bool present)
{
  if (present == usbHostPresent) {
    return;
  }

  usbHostPresent = present;

  // Before start, the initial packet carries the state
  if (isStarted) {
    BaseType_t higherPriorityTaskWoken = pdFALSE;
    if (xTimerPendFunctionCallFromISR(sendLockPacketDeferred, NULL, 0, &higherPriorityTaskWoken) != pdPASS) {
      sendFromIsrFailed = true;
    }
    portYIELD_FROM_ISR(higherPriorityTaskWoken);
  }
}

void radioBlLockSyslinkReceive(SyslinkPacket *slp)
{
  if (slp->length < 1) {
    return;
  }

  uint8_t active = (slp->data[0] & RADIO_BL_LOCK_FLAG_LOCK_ENABLED) ? 1 : 0;
  if (active != radioBlLockActive) {
    DEBUG_PRINT("Radio bootloader lock %s by nRF51\n", active ? "active" : "released");
  }
  radioBlLockActive = active;
}

/*
 * Enabling the lock is always allowed. Disabling it (writing 0) or clearing the
 * stored value (newValue == NULL, back to the default 0 at next boot) is only
 * allowed while USB is enumerated by a host.
 */
static bool radioBlLockSetter(const void *newValue)
{
  if (newValue != NULL && *(const uint8_t *)newValue != 0) {
    return true;
  }
  return usbHostPresent;
}

static void radioBlLockChanged(void)
{
  if (isStarted) {
    sendFlags(SYSLINK_SYS_RADIO_BL_LOCK);
  }
}

PARAM_GROUP_START(system)

/**
 * @brief Radio bootloader USB lock (persistent, default 0 = off)
 *
 * When non-zero, rebooting to the bootloader over radio or BLE is refused
 * unless USB is connected to (enumerated by) a host. Enabling is always
 * allowed; disabling, or clearing the stored value, is only allowed while USB
 * is connected. Store the value to make it survive a reboot.
 */
PARAM_ADD_CORE_WITH_SETTER_AND_CALLBACK(PARAM_UINT8 | PARAM_PERSISTENT, radioBlLock, &radioBlLock, radioBlLockSetter, radioBlLockChanged)

/**
 * @brief 1 when the radio bootloader USB lock is in force in the nRF51
 *
 * Stays 0 with an nRF51 firmware that does not support the lock.
 */
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_RONLY, radioBlLockActive, &radioBlLockActive)

PARAM_GROUP_STOP(system)
