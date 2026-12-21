/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie Firmware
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
 * @file eeprom.h
 * Driver for the 24AA64F eeprom.
 *
 */
#ifndef EERROM_H
#define EERROM_H

#include <stdbool.h>
#include "i2cdev.h"

/** The 24AA64: 64 kbit, addresses 0 to 0x1FFF. */
#define EEPROM_SIZE         0x2000

/**
 * EEPROM layout: the config block area from address 0, then the
 * persistent storage (kve) partition, see storage.c. Only the config block
 * area is exposed over CRTP, as MEM_TYPE_EEPROM: the partition may hold
 * secret values, and it has its own owner, which raw writes would bypass.
 */
#define EEPROM_KVE_PARTITION_START   1024
#define EEPROM_KVE_PARTITION_LENGTH  (7 * 1024)

/**
 * Initialize the i2c eeprom module
 * @param i2cPort  I2C port ( a CPAL_InitTypeDef) the eeprom is connected to.
 *
 * @return True on success, else false.
 */
bool eepromInit(I2C_Dev *i2cPort);

/**
 * Test that the eeprom is there
 *
 * @return True on success, else false.
 */
bool eepromTest(void);

/**
 * Test that the eeprom is there
 *
 * @return True on success, else false.
 */
bool eepromTestConnection(void);

/**
 * Read data from the eeprom into a supplied buffer
 * @param buffer  The buffer to write the data in
 * @param readAddr  The start address to read from
 * @param len  Number of bytes to read
 *
 * @return True on success, else false.
 */
bool eepromReadBuffer(uint8_t* buffer, uint16_t readAddr, uint16_t len);

/**
 * Write data to the eeprom from a supplied buffer.
 * 
 * @param buffer  The buffer to read the data from
 * @param writeAddr  The start address to write to
 * @param len  Number of bytes to write
 *
 * @return True on success, else false.
 */
bool eepromWriteBuffer(const uint8_t* buffer, uint16_t writeAddr, uint16_t len);

// TODO
bool eepromWritePage(uint8_t* buffer, uint16_t writeAddr);

#endif // EERROM_H
