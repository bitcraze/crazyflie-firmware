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
 * radio_bl_lock.h - Radio bootloader USB lock
 *
 * When the persistent parameter system.radioBlLock is enabled, the nRF51
 * refuses to reboot to the bootloader over radio/BLE unless the STM32 reports
 * that USB is enumerated by a host. This module keeps the nRF51 informed with
 * the SYSLINK_SYS_RADIO_BL_LOCK packet.
 */

#pragma once

#include <stdbool.h>

#include "syslink.h"

// SYSLINK_SYS_RADIO_BL_LOCK payload flags (1 byte)
#define RADIO_BL_LOCK_FLAG_LOCK_ENABLED     0x01
#define RADIO_BL_LOCK_FLAG_USB_HOST_PRESENT 0x02

/**
 * Send the initial lock state to the nRF51 and start sending updates on
 * change and periodically. Must be called once persistent parameters are
 * loaded and syslink incoming packets are enabled, and before the radio is
 * enabled (SYSLINK_RADIO_READY).
 */
void radioBlLockStart(void);

/**
 * Send SYSLINK_RADIO_READY to the nRF51 with the lock flags as payload (1 byte,
 * same flags as SYSLINK_SYS_RADIO_BL_LOCK). An nRF51 that receives an empty
 * SYSLINK_RADIO_READY considers the STM32 firmware lock-unaware and drops the lock.
 */
void radioBlLockSendRadioReady(void);

/**
 * Report whether USB is enumerated (configured) by a host.
 * Must be called from the USB interrupt.
 */
void radioBlLockSetUsbHostPresentFromIsr(bool present);

/**
 * Handle the nRF51 reply (ack) to the lock packet.
 */
void radioBlLockSyslinkReceive(SyslinkPacket *slp);
