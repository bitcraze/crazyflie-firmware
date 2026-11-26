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
 */

/**
 * Host tests for the EEPROM's CRTP memory (MEM_TYPE_EEPROM): only the
 * config block area, below the persistent storage partition, is exposed.
 * The I2C bus and the memory subsystem are mocked.
 *
 * @file
 */

#include <stdint.h>

#include "unity.h"

#include "eeprom.h"
#include "freertosMocks.h"
#include "mock_i2cdev.h"
#include "mock_mem.h"

#include "FreeRTOS.h"
#include "queue.h"

// The EEPROM driver's mutex, without a scheduler.
static int mutex;
QueueHandle_t xQueueCreateMutex(const uint8_t ucQueueType) {
  (void)ucQueueType;
  return (QueueHandle_t)&mutex;
}
BaseType_t xQueueSemaphoreTake(QueueHandle_t xQueue, TickType_t xTicksToWait) {
  (void)xQueue;
  (void)xTicksToWait;
  return pdTRUE;
}
BaseType_t xQueueGenericSend(QueueHandle_t xQueue, const void *const pvItemToQueue,
                             TickType_t xTicksToWait, const BaseType_t xCopyPosition) {
  (void)xQueue;
  (void)pvItemToQueue;
  (void)xTicksToWait;
  (void)xCopyPosition;
  return pdTRUE;
}

static const MemoryHandlerDef_t *handler;

static void captureHandler(const MemoryHandlerDef_t *handlerDef, int calls) {
  (void)calls;
  handler = handlerDef;
}

static I2C_Dev bus;
static uint8_t buffer[64];

void setUp(void) {
  // eepromInit() registers the handler once per test binary.
  if (handler == NULL) {
    memoryRegisterHandler_StubWithCallback(captureHandler);
    eepromInit(&bus);
  }
  TEST_ASSERT_NOT_NULL(handler);
}

void tearDown(void) {}

void testTheMemoryIsTheConfigBlockArea(void) {
  TEST_ASSERT_EQUAL_HEX8(MEM_TYPE_EEPROM, handler->type);
  TEST_ASSERT_EQUAL_UINT32(EEPROM_KVE_PARTITION_START, handler->getSize(0));
  TEST_ASSERT_EQUAL_UINT32(1024u, handler->getSize(0));
}

void testReadsInsideTheConfigBlockArea(void) {
  // What the clients do: the config block at 0, and the last bytes before
  // the partition.
  i2cdevReadReg16_ExpectAndReturn(&bus, 0x50, 0u, 21u, NULL, true);
  i2cdevReadReg16_IgnoreArg_data();
  TEST_ASSERT_TRUE(handler->read(0, 0u, 21u, buffer));
  i2cdevReadReg16_ExpectAndReturn(&bus, 0x50, 1000u, 24u, NULL, true);
  i2cdevReadReg16_IgnoreArg_data();
  TEST_ASSERT_TRUE(handler->read(0, 1000u, 24u, buffer));
}

void testReadsReachingThePartitionAreRefused(void) {
  // No I2C call is expected: the mock fails the test on any.
  TEST_ASSERT_FALSE(handler->read(0, 1000u, 25u, buffer));
  TEST_ASSERT_FALSE(handler->read(0, 1024u, 1u, buffer));
  TEST_ASSERT_FALSE(handler->read(0, 2048u, 30u, buffer));
  TEST_ASSERT_FALSE(handler->read(0, 0xfffffff0u, 30u, buffer));
}

void testWritesInsideTheConfigBlockArea(void) {
  // cfcli's erase: 32 bytes at 0, one page.
  i2cdevWriteReg16_ExpectAndReturn(&bus, 0x50, 0u, 32u, NULL, true);
  i2cdevWriteReg16_IgnoreArg_data();
  i2cdevWrite_IgnoreAndReturn(true);
  TEST_ASSERT_TRUE(handler->write(0, 0u, 32u, buffer));
}

void testWritesReachingThePartitionAreRefused(void) {
  TEST_ASSERT_FALSE(handler->write(0, 1000u, 25u, buffer));
  TEST_ASSERT_FALSE(handler->write(0, 1024u, 1u, buffer));
  TEST_ASSERT_FALSE(handler->write(0, 4096u, 10u, buffer));
  TEST_ASSERT_FALSE(handler->write(0, 0xfffffff0u, 30u, buffer));
}

void testTheDriverItselfStillReachesThePartition(void) {
  // storage.c reads and writes the partition through the same driver.
  i2cdevReadReg16_ExpectAndReturn(&bus, 0x50, EEPROM_KVE_PARTITION_START, 8u, NULL, true);
  i2cdevReadReg16_IgnoreArg_data();
  TEST_ASSERT_TRUE(eepromReadBuffer(buffer, EEPROM_KVE_PARTITION_START, 8u));
}

void testTheDriverReachesTheLastByteOfTheEeprom(void) {
  // The partition ends with the EEPROM, at 0x2000.
  TEST_ASSERT_EQUAL_UINT32(0x2000u, EEPROM_KVE_PARTITION_START + EEPROM_KVE_PARTITION_LENGTH);
  i2cdevReadReg16_ExpectAndReturn(&bus, 0x50, 0x1fffu, 1u, NULL, true);
  i2cdevReadReg16_IgnoreArg_data();
  TEST_ASSERT_TRUE(eepromReadBuffer(buffer, 0x1fffu, 1u));
  i2cdevWriteReg16_ExpectAndReturn(&bus, 0x50, 0x1fffu, 1u, NULL, true);
  i2cdevWriteReg16_IgnoreArg_data();
  i2cdevWrite_IgnoreAndReturn(true);
  TEST_ASSERT_TRUE(eepromWriteBuffer(buffer, 0x1fffu, 1u));
  // Past it, no I2C call.
  TEST_ASSERT_FALSE(eepromReadBuffer(buffer, 0x1fffu, 2u));
  TEST_ASSERT_FALSE(eepromWriteBuffer(buffer, 0x2000u, 1u));
}
