/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie Firmware
 *
 * Copyright (C) 2011 Fabio Varesano <fvaresano@yahoo.it>
 * Copyright (C) 2011-2020 Bitcraze AB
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
 * @file eeprom.c
 * Driver for the 24AA64F eeprom.
 *
 */
#define DEBUG_MODULE "EEPROM"

#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include "eeprom.h"
#include "debug.h"
#include "eprintf.h"
#include "mem.h"

#ifdef EEPROM_RUN_WRITE_READ_TEST
static bool eepromTestWriteRead(void);
#endif

/** Over CRTP, the EEPROM ends where the persistent storage partition starts. */
#define MEM_SIZE EEPROM_KVE_PARTITION_START

_Static_assert(EEPROM_KVE_PARTITION_START + EEPROM_KVE_PARTITION_LENGTH <= EEPROM_SIZE,
               "the persistent storage partition must fit the EEPROM");

static uint32_t handleMemGetSize(const uint8_t internal_id) { return MEM_SIZE; }
static bool handleMemRead(const uint8_t internal_id, const uint32_t memAddr, const uint8_t readLen, uint8_t* buffer);
static bool handleMemWrite(const uint8_t internal_id, const uint32_t memAddr, const uint8_t writeLen, const uint8_t* buffer);
static const MemoryHandlerDef_t memDef = {
  .type = MEM_TYPE_EEPROM,
  .getSize = handleMemGetSize,
  .read = handleMemRead,
  .write = handleMemWrite,
};

static uint8_t devAddr;
static I2C_Dev *I2Cx;
static bool isInit;
static SemaphoreHandle_t eepromMutex;

bool eepromInit(I2C_Dev *i2cPort)
{
  if (isInit) {
    return true;
  }

  eepromMutex = xSemaphoreCreateMutex();
  if (eepromMutex == NULL) {
    return false;
  }

  memoryRegisterHandler(&memDef);

  I2Cx = i2cPort;
  devAddr = EEPROM_I2C_ADDRESS;

  isInit = true;

  return true;
}

bool eepromTest(void)
{
  bool status;

  status = eepromTestConnection();
  if (status)
  {
    DEBUG_PRINT("I2C connection [OK].\n");
  }
  else
  {
    DEBUG_PRINT("I2C connection [FAIL].\n");
  }

#ifdef EEPROM_RUN_WRITE_READ_TEST
  status = eepromTestWriteRead();
#endif

  return status;
}

#ifdef EEPROM_RUN_WRITE_READ_TEST
static bool eepromTestWriteRead(void)
{
  bool status = true;
  int i;
  const uint8_t testData[20] = {0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19};
  uint8_t readData[20];

  for (i = 0; i < sizeof(testData) && status; i++)
  {
    // Write one byte with increasing addresses.
    eepromWriteBuffer(&testData[i], i, 1);
    // Read it all back and check
    eepromReadBuffer(readData, 0, i+1);
    status = (memcmp(testData, readData, i+1) == 0);
  }

  // Write it all.
  eepromWriteBuffer(testData, 0, sizeof(testData));
  for (i = 0; i < sizeof(testData) && status; i++)
  {
    // Read one byte with increasing addresses and check
    eepromReadBuffer(&readData[i], i, 1);
    status = (memcmp(testData, readData, i+1) == 0);
  }

  return status;
}
#endif

bool eepromTestConnection(void)
{
  uint8_t tmp;

  if (!isInit)
    return false;

  return eepromReadBuffer(&tmp, 0, 1);
}

bool eepromReadBuffer(uint8_t* buffer, uint16_t readAddr, uint16_t len)
{
  // Use a static intermediate buffer to ensure DMA-safe memory is used,
  // since callers may run from tasks with CCM stacks (not DMA-accessible).
  // Protected by eepromMutex to prevent concurrent access and ensure
  // multi-chunk transactions are atomic from the caller's point of view.
  static uint8_t dmaBuffer[32];
  uint16_t offset = 0;

  if ((uint32_t)readAddr + len > EEPROM_SIZE)
  {
     return false;
  }

  xSemaphoreTake(eepromMutex, portMAX_DELAY);

  bool result = true;
  while (offset < len) {
    uint16_t chunkLen = len - offset;
    if (chunkLen > sizeof(dmaBuffer)) {
      chunkLen = sizeof(dmaBuffer);
    }

    bool status = i2cdevRead16(I2Cx, devAddr, readAddr + offset, chunkLen, dmaBuffer);
    if (!status) {
      result = false;
      break;
    }

    memcpy(buffer + offset, dmaBuffer, chunkLen);
    offset += chunkLen;
  }

  xSemaphoreGive(eepromMutex);
  return result;
}

bool eepromWriteBuffer(const uint8_t* buffer, uint16_t writeAddr, uint16_t len)
{
  bool status;

  // Static to ensure DMA-safe memory; callers may run from tasks with CCM stacks.
  // Protected by eepromMutex to prevent concurrent access and ensure
  // multi-chunk transactions are atomic from the caller's point of view.
  static unsigned char pageBuffer[32];
  static uint8_t dummy; // DMA-safe; used only for ACK polling, not data
  int bufferIndex = 0;
  int leftToWrite = len;
  uint16_t currentAddress = writeAddr;
  uint16_t pageAddress = writeAddr;

  if ((uint32_t)writeAddr + len > EEPROM_SIZE)
  {
     return false;
  }

  xSemaphoreTake(eepromMutex, portMAX_DELAY);

  while (leftToWrite > 0) {
    int pageIndex = 0;
    pageAddress = currentAddress;
    do {
      pageBuffer[pageIndex++] = buffer[bufferIndex++];
      leftToWrite -= 1;
      currentAddress += 1;
    } while ((leftToWrite > 0) && (currentAddress % 32 != 0));

    // Writing page
    for (int retry = 0; retry < 10; retry++) {
      status = i2cdevWrite16(I2Cx, devAddr, pageAddress, pageIndex, pageBuffer);
      if (status) {
        break;
      }
      vTaskDelay(M2T(6));
    }
    if (!status) {
      xSemaphoreGive(eepromMutex);
      return false;
    }

    // Waiting for page to be written
    for (int retry = 0; retry < 30; retry++) {
      status = i2cdevWrite(I2Cx, devAddr, 1, &dummy);

      if (status) {
        break;
      }

      vTaskDelay(M2T(1));
    }
    if (!status) {
      xSemaphoreGive(eepromMutex);
      return false;
    }
  }

  xSemaphoreGive(eepromMutex);
  return status;
}

bool eepromWritePage(uint8_t* buffer, uint16_t writeAddr)
{
 //TODO: implement
  return false;
}

/** True when [memAddr, memAddr + length) is inside the CRTP memory, without overflow. */
static bool memRangeIsValid(const uint32_t memAddr, const uint8_t length) {
  return memAddr <= MEM_SIZE && length <= MEM_SIZE - memAddr;
}

static bool handleMemRead(const uint8_t internal_id, const uint32_t memAddr, const uint8_t readLen, uint8_t* buffer) {
  bool result = false;

  if (memRangeIsValid(memAddr, readLen)) {
    if (eepromReadBuffer(buffer, memAddr, readLen)) {
      result = true;
    }
  }

  return result;
}

static bool handleMemWrite(const uint8_t internal_id, const uint32_t memAddr, const uint8_t writeLen, const uint8_t* buffer) {
  bool result = false;

  if (memRangeIsValid(memAddr, writeLen)) {
    if (eepromWriteBuffer(buffer, memAddr, writeLen)) {
      result = true;
    }
  }

  return result;
}
