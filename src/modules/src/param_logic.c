/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie control firmware
 *
 * Copyright (C) 2011-2023 Bitcraze AB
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
 * param.logic.c - Crazy parameter system logic source file.
 */
#include <string.h>
#include <errno.h>

#include "config.h"
#include "FreeRTOS.h"
#include "param_logic.h"
#include "storage.h"
#include "crc32.h"
#include "debug.h"
#include "cfassert.h"
#include "autoconf.h"

#if 0
#define PARAM_DEBUG(fmt, ...) DEBUG_PRINT("D/param " fmt, ## __VA_ARGS__)
#define PARAM_ERROR(fmt, ...) DEBUG_PRINT("E/param " fmt, ## __VA_ARGS__)
#else
#define PARAM_DEBUG(...)
#define PARAM_ERROR(...)
#endif

static const uint8_t typeLength[] = {
  [PARAM_UINT8]  = 1,
  [PARAM_UINT16] = 2,
  [PARAM_UINT32] = 4,
  [PARAM_INT8]   = 1,
  [PARAM_INT16]  = 2,
  [PARAM_INT32]  = 4,
  [PARAM_FLOAT]  = 4,
};

#define CMD_RESET 0
#define CMD_GET_NEXT 1
#define CMD_GET_CRC 2

#define CMD_GET_ITEM_V2 2 // version 2: up to 16k entries
#define CMD_GET_INFO_V2 3 // version 2: up to 16k entries

#define PERSISTENT_PREFIX_STRING "prm/"

//Private functions
static int variableGetIndex(int id);
static void paramNotifyChanged(int index);
static char paramWriteByNameProcess(char* group, char* name, int type, void *valptr);


#ifndef UNIT_TEST_MODE
//These are set by the Linker
extern struct param_s _param_start;
extern struct param_s _param_stop;
#else
//When placed in ram for testing
extern struct param_s *_param_start;
extern struct param_s *_param_stop;
#endif


//Pointer to the parameters list and length of it
static struct param_s * params;
static int paramsLen;
static uint32_t paramsCrc;
static uint16_t paramsCount = 0;

// _sdata is from linker script and points to start of data section
extern int _sdata;
extern int _edata;
// sidata is from linker script and points to start of initialization data flash section
extern int _sidata;
// _stext is from linker script and points to start of flash section
extern int _stext;
extern int _etext;
static const uint64_t dummyZero64 = 0;

static void * paramGetDefault(int index)
{
  uint32_t valueRelative;
  uint32_t address;
  void *ptrDefaultValue;

  address = (uint32_t)(params[index].address);

  // Is variable in data section?
  if (address >= (uint32_t)&_sdata &&
      address <= (uint32_t)&_edata)
  {
    valueRelative =  address - (uint32_t)&_sdata;
    ptrDefaultValue = (void *)((uint32_t)&_sidata + valueRelative);
  }
  // Is variable in flash section?
  else if (address >= (uint32_t)&_stext &&
           address <= (uint32_t)&_etext)
  {
    ptrDefaultValue = (void *)(address);
  }
  // It is zero
  else
  {
    ptrDefaultValue = (void *)&dummyZero64;
  }

  return ptrDefaultValue;
}

/**
 * Set param with [index] to data
 *
 * @param index  The param index
 * @param data  The variable data
 *
 * @return number of bytes set
 **/
static int paramSet(uint16_t index, void *data)
{
  int paramLength = 0;

  switch (params[index].type & PARAM_BYTES_MASK)
  {
    case PARAM_1BYTE:
      paramLength = 1;
      break;
    case PARAM_2BYTES:
      paramLength = 2;
      break;
    case PARAM_4BYTES:
      paramLength = 4;
      break;
    case PARAM_8BYTES:
      paramLength = 8;
      break;
  }

 	memcpy(params[index].address, data, paramLength);

  return paramLength;
}

/**
 * Get param with [index]
 *
 * @param index  The param index
 * @param data  The variable data
 *
 * @return number of bytes read
 **/
static int paramGet(uint16_t index, void *data)
{
  int paramLength = 0;

  switch (params[index].type & PARAM_BYTES_MASK)
  {
    case PARAM_1BYTE:
      paramLength = 1;
      break;
    case PARAM_2BYTES:
      paramLength = 2;
      break;
    case PARAM_4BYTES:
      paramLength = 4;
      break;
    case PARAM_8BYTES:
      paramLength = 8;
      break;
  }

 	memcpy(data, params[index].address, paramLength);

  return paramLength;
}

/**
 * Get param on [index] length in bytes
 *
 * @return number of bytes
 **/
static int paramGetLen(uint16_t index)
{
  int paramLength = 0;

  switch (params[index].type & PARAM_BYTES_MASK)
  {
    case PARAM_1BYTE:
      paramLength = 1;
      break;
    case PARAM_2BYTES:
      paramLength = 2;
      break;
    case PARAM_4BYTES:
      paramLength = 4;
      break;
    case PARAM_8BYTES:
      paramLength = 8;
      break;
  }

  return paramLength;
}

/**
 * Ask the param's validating setter, if any, whether [data] may be written.
 *
 * @param index  The param index
 * @param data  The requested value, possibly unaligned. NULL asks whether the
 *              stored persistent value may be cleared.
 *
 * @return true if the param has no setter or if the setter accepts the value
 **/
static bool paramSetterAccepts(uint16_t index, const void *data)
{
  if (!params[index].setter) {
    return true;
  }

  if (data == NULL) {
    return params[index].setter(NULL);
  }

  // Hand the setter an aligned copy, the CRTP payload is not aligned
  uint64_t value = 0;
  memcpy(&value, data, paramGetLen(index));
  return params[index].setter(&value);
}

void paramLogicInit(void)
{
  int i;
  const char* group = NULL;
  int groupLength = 0;
  uint8_t buf[30];

#ifndef UNIT_TEST_MODE
  params = &_param_start;
  paramsLen = &_param_stop - &_param_start;
#else
  params = _param_start;
  paramsLen = _param_stop - _param_start;
#endif
  // Calculate a hash of the toc by chaining description of each elements
  paramsCrc = 0;
  for (int i=0; i<paramsLen; i++)
  {
    int len = 5;
    memcpy(&buf[0], &paramsCrc, 4);
    buf[4] = params[i].type;
    if (params[i].type & PARAM_GROUP) {
      if (params[i].type & PARAM_START) {
        group = params[i].name;
        groupLength = strlen(group);
      }
    } else {
      // CMD_GET_ITEM_V2 result's size is: 4 + strlen(params[i].name) + groupLength + 2
      if (strlen(params[i].name) + groupLength + 2 > 26) {
        PARAM_ERROR("'%s.%s' too long\n", group, params[i].name);
        ASSERT_FAILED();
      }
    }

    if (params[i].name) {
      memcpy(&buf[5], params[i].name, strlen(params[i].name));
      len += strlen(params[i].name);
    }
    paramsCrc = crc32CalculateBuffer(buf, len);
  }

  for (i=0; i<paramsLen; i++)
  {
    if(!(params[i].type & PARAM_GROUP))
      paramsCount++;
  }
}

void paramTOCProcess(CRTPPacket *p, int command)
{
  int ptr = 0;
  char * group = "";
  uint16_t n=0;
  uint16_t paramId=0;

  switch (command)
  {
    case CMD_GET_INFO_V2: //Get info packet about the param implementation
      ptr = 0;
      group = "";
      p->header=CRTP_HEADER(CRTP_PORT_PARAM, TOC_CH);
      p->size=7;
      p->data[0]=CMD_GET_INFO_V2;
      memcpy(&p->data[1], &paramsCount, 2);
      memcpy(&p->data[3], &paramsCrc, 4);
      crtpSendPacketBlock(p);
      break;
    case CMD_GET_ITEM_V2:  //Get param variable
      memcpy(&paramId, &p->data[1], 2);
      for (ptr=0; ptr<paramsLen; ptr++) //Ptr points a group
      {
        if (params[ptr].type & PARAM_GROUP)
        {
          if (params[ptr].type & PARAM_START)
            group = params[ptr].name;
          else
            group = "";
        }
        else                          //Ptr points a variable
        {
          if (n==paramId)
            break;
          n++;
        }
      }

      if (ptr<paramsLen)
      {
        p->header=CRTP_HEADER(CRTP_PORT_PARAM, TOC_CH);
        p->data[0]=CMD_GET_ITEM_V2;
        memcpy(&p->data[1], &paramId, 2);
        p->data[3] = params[ptr].type;
        p->size = 4 + 2 + strlen(group) + strlen(params[ptr].name);
        ASSERT(p->size <= CRTP_MAX_DATA_SIZE); // Too long! The name of the group or the parameter may be too long.
        memcpy(p->data+4, group, strlen(group)+1);
        memcpy(p->data+4+strlen(group)+1, params[ptr].name, strlen(params[ptr].name)+1);
        crtpSendPacketBlock(p);
      } else {
        p->header=CRTP_HEADER(CRTP_PORT_PARAM, TOC_CH);
        p->data[0]=CMD_GET_ITEM_V2;
        p->size=1;
        crtpSendPacketBlock(p);
      }
      break;
  }
}

void paramWriteProcess(CRTPPacket *p)
{
  uint16_t id;
  memcpy(&id, &p->data[0], 2);

  void* valptr = &p->data[2];
  int index;

  index = variableGetIndex(id);

  if (index < 0) {
    p->data[2] = PARAM_NOT_FOUND;
    p->size = 3;

    crtpSendPacketBlock(p);
    return;
  }

  if (params[index].type & PARAM_RONLY)
    return;

  if (!paramSetterAccepts(index, valptr)) {
    // Refused: nothing is written, reply with the current value so that the
    // client's cached value stays right.
    paramGet(index, valptr);
    crtpSendPacketBlock(p);
    return;
  }

  paramSet(index, valptr);

  crtpSendPacketBlock(p);

  paramNotifyChanged(index);
}

static void paramNotifyChanged(int index) {
  if (params[index].callback) {
    params[index].callback();
  }
}

static char paramWriteByNameProcess(char* group, char* name, int type, void *valptr) {
  int index;
  char *pgroup = "";

  for (index = 0; index < paramsLen; index++) //Ptr points a group
  {
    if (params[index].type & PARAM_GROUP)
    {
      if (params[index].type & PARAM_START)
        pgroup = params[index].name;
      else
        pgroup = "";
    }
    else                          //Ptr points a variable
    {
      if (!strcmp(params[index].name, name) && !strcmp(pgroup, group))
        break;
    }
  }

  if (index >= paramsLen) {
    return ENOENT;
  }

  if (type != (params[index].type & (~(PARAM_CORE | PARAM_RONLY | PARAM_EXTENDED)))) {
    return EINVAL;
  }

  if (params[index].type & PARAM_RONLY) {
    return EACCES;
  }

  if (!paramSetterAccepts(index, valptr)) {
    return EPERM;
  }

  paramSet(index, valptr);

  paramNotifyChanged(index);

  return 0;
}

void paramReadProcess(CRTPPacket *p)
{
  uint16_t id;
  memcpy(&id, &p->data[0], 2);
  int index = variableGetIndex(id);

  if (index<0) {
    p->data[2] = ENOENT;
    p->size = 3;

    crtpSendPacketBlock(p);
    return;
  }
  p->data[2] = 0;
  p->size = 3 + paramGet(index, &p->data[3]);

  crtpSendPacketBlock(p);
}

static int variableGetIndex(int id)
{
  int i;
  int n = 0;

  for (i = 0; i < paramsLen; i++)
  {
    if(!(params[i].type & PARAM_GROUP))
    {
      if(n == id) {
        break;
      }
      n++;
    }
  }

  if (i >= paramsLen)
    return -1;

  return i;
}

/* Public API to access param TOC from within the copter */
static paramVarId_t invalidVarId = {0xffffu, 0xffffu};

paramVarId_t paramGetVarIdFromComplete(const char* completeName)
{
  char group[32] = { 0, };

  char *dot = strchr(completeName, '.');
  if (!dot) {
    return invalidVarId;
  }

  size_t group_len = dot - completeName;
  memcpy(group, completeName, group_len);
  char *name = (char *) (dot + 1);

  return paramGetVarId(group, name);
}

paramVarId_t paramGetVarId(const char* group, const char* name)
{
  uint16_t index;
  uint16_t id = 0;
  paramVarId_t varId = invalidVarId;
  char * currgroup = "";

  for(index = 0; index < paramsLen; index++)
  {
    if (params[index].type & PARAM_GROUP) {
      if (params[index].type & PARAM_START) {
        currgroup = params[index].name;
      }
    } else {
      id += 1;
    }

    if ((!strcmp(group, currgroup)) && (!strcmp(name, params[index].name))) {
      varId.index = index;
      varId.id = id - 1;
      return varId;
    }
  }

  return invalidVarId;
}

int paramGetType(paramVarId_t varid)
{
  return params[varid.index].type;
}

void paramGetGroupAndName(paramVarId_t varid, char** group, char** name)
{
  char * currgroup = "";
  *group = 0;
  *name = 0;

  for(int index = 0; index < paramsLen; index++) {
    if (params[index].type & PARAM_GROUP) {
      if (params[index].type & PARAM_START) {
        currgroup = params[index].name;
      }
    }

    if (index == varid.index) {
      *group = currgroup;
      *name = params[index].name;
      break;
    }
  }
}

uint8_t paramVarSize(int type)
{
  return typeLength[type];
}

int paramGetInt(paramVarId_t varid)
{
  int valuei = 0;

  ASSERT(PARAM_VARID_IS_VALID(varid));
  ASSERT((params[varid.index].type & PARAM_TYPE_INT) == PARAM_TYPE_INT);

  paramGet(varid.index, (void *)&valuei);

  return valuei;
}

float paramGetFloat(paramVarId_t varid)
{
  ASSERT(PARAM_VARID_IS_VALID(varid));
  ASSERT((params[varid.index].type & PARAM_TYPE_FLOAT) == PARAM_TYPE_FLOAT);

  return *(float *)params[varid.index].address;
}

unsigned int paramGetUint(paramVarId_t varid)
{
  return (unsigned int)paramGetInt(varid);
}

void paramSetInt(paramVarId_t varid, int valuei)
{
  uint8_t paramSize;

  ASSERT(PARAM_VARID_IS_VALID(varid));
  ASSERT((params[varid.index].type & (PARAM_TYPE_INT | PARAM_RONLY)) == PARAM_TYPE_INT);

  if (!paramSetterAccepts(varid.index, &valuei)) {
    return;
  }

  paramSize = paramSet(varid.index, (void *)&valuei);

#ifndef CONFIG_PARAM_SILENT_UPDATES
  if (crtpIsConnected())
  {
    static CRTPPacket pk;
    pk.header=CRTP_HEADER(CRTP_PORT_PARAM, MISC_CH);
    pk.data[0] = MISC_VALUE_UPDATED;
    pk.data[1] = varid.id & 0xffu;
    pk.data[2] = (varid.id >> 8) & 0xffu;
    memcpy(&pk.data[3], &valuei, paramSize);
    pk.size = 3 + paramSize;
    const int sendResult = crtpSendPacket(&pk);
    if (sendResult == errQUEUE_FULL)
    {
      DEBUG_PRINT("WARNING: Param update not sent\n");
    }
  }
#endif

  paramNotifyChanged(varid.index);
}

void paramSetFloat(paramVarId_t varid, float valuef)
{
  ASSERT(PARAM_VARID_IS_VALID(varid));
  ASSERT((params[varid.index].type & (PARAM_TYPE_FLOAT | PARAM_RONLY)) == PARAM_TYPE_FLOAT);

  if (!paramSetterAccepts(varid.index, &valuef)) {
    return;
  }

  *(float *)params[varid.index].address = valuef;

#ifndef CONFIG_PARAM_SILENT_UPDATES
  if (crtpIsConnected())
  {
    static CRTPPacket pk;
    pk.header  = CRTP_HEADER(CRTP_PORT_PARAM, MISC_CH);
    pk.data[0] = MISC_VALUE_UPDATED;
    pk.data[1] = varid.id & 0xffu;
    pk.data[2] = (varid.id >> 8) & 0xffu;
    memcpy(&pk.data[3], &valuef, 4);
    pk.size = 3 + 4;
    const int sendResult = crtpSendPacket(&pk);
    if (sendResult == errQUEUE_FULL)
    {
      DEBUG_PRINT("WARNING: Param update not sent\n");
    }
  }
#endif

  paramNotifyChanged(varid.index);
}

void paramSetByName(CRTPPacket *p)
{
  int i, nzero = 0;
  char *group;
  char *name;
  uint8_t type;
  void * valPtr;
  int error;

  // If the packet contains at least 2 zeros in the first 28 bytes
  // The packet decoding algorithm will not crash
  for (i = 0; i < CRTP_MAX_DATA_SIZE; i++) {
    if (p->data[i] == '\0') nzero++;
  }

  if (nzero < 2) return;

  group = (char*)&p->data[1];
  name = (char*)&p->data[1 + strlen(group) + 1];
  type = p->data[1 + strlen(group) + 1 + strlen(name) + 1];
  valPtr = &p->data[1 + strlen(group) + 1 + strlen(name) + 2];

  error = paramWriteByNameProcess(group, name, type, valPtr);  /* calls callback */

  p->data[1 + strlen(group) + 1 + strlen(name) + 1] = error;
  p->size = 1 + strlen(group) + 1 + strlen(name) + 1 + 1;
  crtpSendPacketBlock(p);

}

#define KEY_LEN 30  // FIXME

// Deprecated: Use paramGetExtendedTypeV2() (MISC_GET_EXTENDED_TYPE_V2) instead.
// This version may have ambiguous responses if extended_type value equals an error code (e.g., PARAM_NOT_FOUND=2).
// Currently not an issue (only extended_type=1 exists), but kept for backward compatibility.
void paramGetExtendedType(CRTPPacket *p)
{
  int index;
  uint16_t id;

  memcpy(&id, &p->data[1], 2);
  index = variableGetIndex(id);

  if (index < 0 || !(params[index].type & PARAM_EXTENDED)) {
    p->data[3] = PARAM_NOT_FOUND;
    p->size = 4;
    crtpSendPacketBlock(p);
    return;
  }

  p->data[3] = params[index].extended_type;
  p->size = 4;

  crtpSendPacketBlock(p);
}

void paramGetExtendedTypeV2(CRTPPacket *p)
{
  int index;
  uint16_t id;

  memcpy(&id, &p->data[1], 2);
  index = variableGetIndex(id);

  if (index < 0 || !(params[index].type & PARAM_EXTENDED)) {
    p->data[3] = ENOENT;
    p->size = 4;
    crtpSendPacketBlock(p);
    return;
  }

  // CRTP protocol v11+: Unambiguous format with status byte
  // Success: [CMD, ID_LOW, ID_HIGH, STATUS=0x00, EXTENDED_TYPE] - size = 5
  // Error:   [CMD, ID_LOW, ID_HIGH, ERROR_CODE] - size = 4
  p->data[3] = 0x00;  // Status: success
  p->data[4] = params[index].extended_type;
  p->size = 5;

  crtpSendPacketBlock(p);
}

static void generateStorageKey(const uint16_t index, char key[KEY_LEN])
{
  char *group;
  char *name;
  paramVarId_t paramId;

  paramId.index = (uint16_t)index;
  paramGetGroupAndName(paramId, &group, &name);

  // Assemble key string, e.g. "prm/pid_rate.kp"
  strcpy(key, PERSISTENT_PREFIX_STRING);
  strcat(key, group);
  strcat(key, ".");
  strcat(key, name);
}

static bool paramIsPersistent(int index)
{
  return (params[index].extended_type & (PARAM_PERSISTENT >> 8)) != 0;
}

bool paramPersistentStoreByVarId(paramVarId_t varid)
{
  ASSERT(PARAM_VARID_IS_VALID(varid));

  if (!paramIsPersistent(varid.index)) {
    return false;
  }

  char key[KEY_LEN] = {0};
  generateStorageKey(varid.index, key);

  return storageStore(key, params[varid.index].address, paramGetLen(varid.index));
}

bool paramPersistentClearAllAllowed(void)
{
  for (int index = 0; index < paramsLen; index++) {
    if ((params[index].type & PARAM_GROUP) || !params[index].setter || !paramIsPersistent(index)) {
      continue;
    }

    char key[KEY_LEN] = {0};
    generateStorageKey(index, key);
    uint8_t value[8];
    const bool isValueStored = (storageFetch(key, &value, paramGetLen(index)) > 0);

    if (isValueStored && !paramSetterAccepts(index, NULL)) {
      return false;
    }
  }

  return true;
}

void paramPersistentStore(CRTPPacket *p)
{
  uint16_t id;
  memcpy(&id, &p->data[1], 2);
  int index = variableGetIndex(id);

  if (index < 0) {
    p->data[3] = ENOENT;
    p->size = 4;
    crtpSendPacketBlock(p);
    return;
  }

  paramVarId_t varid = { .id = id, .index = (uint16_t)index };
  bool result = paramPersistentStoreByVarId(varid);

  p->data[3] = result ? 0 : ENOENT;
  p->size = 4;
  crtpSendPacketBlock(p);
}

// Deprecated: Use paramGetDefaultValueV2() (MISC_GET_DEFAULT_VALUE_V2) instead.
// This version has ambiguous responses for U8 parameters with default value 2 (PARAM_NOT_FOUND):
// both success [CMD, ID_L, ID_H, 0x02] and error [CMD, ID_L, ID_H, PARAM_NOT_FOUND=0x02] are identical.
// Kept for backward compatibility with older clients.
void paramGetDefaultValue(CRTPPacket *p)
{
  uint16_t id;

  memcpy(&id, &p->data[1], sizeof(id));
  int index = variableGetIndex(id);

  const bool doesParamExist = (index >= 0);
  // Read-only parameters have no default value
  if (!doesParamExist || params[index].type & PARAM_RONLY) {
    p->data[3] = PARAM_NOT_FOUND;
    p->size = 4;
    crtpSendPacketBlock(p);
    return;
  }

  // Add default value
  uint8_t paramLen = paramGetLen(index);
  if (params[index].getter) {
    memcpy(&p->data[3], params[index].getter(), paramLen);
  } else {
    memcpy(&p->data[3], paramGetDefault(index), paramLen);
  }
  p->size = 3 + paramLen;
  crtpSendPacketBlock(p);
}

void paramGetDefaultValueV2(CRTPPacket *p)
{
  uint16_t id;

  memcpy(&id, &p->data[1], sizeof(id));
  int index = variableGetIndex(id);

  const bool doesParamExist = (index >= 0);
  // Read-only parameters have no default value
  if (!doesParamExist || params[index].type & PARAM_RONLY) {
    p->data[3] = ENOENT;
    p->size = 4;
    crtpSendPacketBlock(p);
    return;
  }

  // CRTP protocol v11+: Unambiguous format with status byte
  // Success: [CMD, ID_LOW, ID_HIGH, STATUS=0x00, VALUE...] - size = 4 + paramLen
  // Error:   [CMD, ID_LOW, ID_HIGH, ERROR_CODE] - size = 4
  p->data[3] = 0x00;  // Status: success

  // Add default value after status byte
  uint8_t paramLen = paramGetLen(index);
  if (params[index].getter) {
    memcpy(&p->data[4], params[index].getter(), paramLen);
  } else {
    memcpy(&p->data[4], paramGetDefault(index), paramLen);
  }
  p->size = 4 + paramLen;
  crtpSendPacketBlock(p);
}

void paramPersistentGetState(CRTPPacket *p)
{
  uint16_t id;

  memcpy(&id, &p->data[1], 2);
  int index = variableGetIndex(id);

  const bool doesParamExist = (index >= 0);
  if (! doesParamExist) {
    p->data[3] = PARAM_NOT_FOUND;
    p->size = 4;
    crtpSendPacketBlock(p);
    return;
  }

  char key[KEY_LEN] = {0};
  generateStorageKey(index, key);

  uint8_t paramLen = paramGetLen(index);

  // First part of data use 4 bytes
  p->size = 4;

  // Add default value
  if (params[index].getter) {
    memcpy(&p->data[p->size], params[index].getter(), paramLen);
  } else {
    memcpy(&p->data[p->size], paramGetDefault(index), paramLen);
  }
  p->size += paramLen;

  // Add stored value if avialable
  uint8_t value[8];
  const bool isValueStored = (storageFetch(key, &value, paramLen) > 0);
  if (isValueStored) {
    p->data[3] = PARAM_PERSISTENT_STORED;
    memcpy(&p->data[p->size], &value, paramLen);
    p->size += paramLen;
  } else {
    p->data[3] = PARAM_PERSISTENT_NOT_STORED;
  }

  crtpSendPacketBlock(p);
}

void paramPersistentClear(CRTPPacket *p)
{
  int index;
  uint16_t id;
  bool result = true;

  memcpy(&id, &p->data[1], 2);
  index = variableGetIndex(id);

  if (index < 0) {
    p->data[3] = ENOENT;
    p->size = 4;
    crtpSendPacketBlock(p);
    return;
  }

  // Clearing reverts the param to its default value at next boot, the
  // validating setter gets to refuse it.
  if (!paramSetterAccepts(index, NULL)) {
    p->data[3] = EPERM;
    p->size = 4;
    crtpSendPacketBlock(p);
    return;
  }

  // Assemble key string, e.g. "prm/pid_rate.kp"
  char key[KEY_LEN] = {0};
  generateStorageKey(index, key);

  result = storageDelete(key);

  p->data[3] = result ? 0: ENOENT;
  p->size = 4;
  crtpSendPacketBlock(p);
}

static bool persistentParamFromStorage(const char *key, void *buffer, size_t length)
{
  //
  // The key is of format "prm/group.name", we need group and name.
  //
  char *completeName = (char *) key + strlen(PERSISTENT_PREFIX_STRING);
  paramVarId_t varId = paramGetVarIdFromComplete(completeName);

  if (PARAM_VARID_IS_VALID(varId) && paramIsPersistent(varId.index)) {
    // Loading the stored value bypasses the validating setter on purpose
    paramSet(varId.index, buffer);
  }

  return true;
}

void paramLogicStorageInit()
{
  storageForeach(PERSISTENT_PREFIX_STRING, persistentParamFromStorage);
}
