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
 * Host tests for API storage (bitcraze.storage on cf:stm32), through the
 * local endpoint's dispatcher, the real router, fake endpoints and a fake
 * persistent storage.
 *
 * The expected sizes assume the Kconfig defaults: 180-byte scripts, a
 * 1024-byte budget and 8 scripts.
 *
 * @file
 */

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include "apiservice.h"
#include "apiservice_local.h"
#include "apiservice_protocol.h" // @NO_MODULE
#include "apiservice_storage.h"
#include "crc32.h"
#include "storage.h" // @NO_MODULE
#include "unity.h"

void vPortEnterCritical(void) {}
void vPortExitCritical(void) {}

#define BUDGET 1024u
#define MAX_SCRIPT 180u
#define MAX_SCRIPTS 8u

/** The longest target path and a 40-byte name, the longest; script_id of 70 bytes. */
#define LONG_PATH "deck:a234567890123456789012"
#define LONG_NAME(first) first "23456789.123456789_123456789.123456789."
#define LONG_ID_LENGTH 70u

// ---- Fake persistent storage ----

typedef struct {
  bool present;
  char key[16];
  uint8_t data[300];
  size_t length;
} FakeEntry;

static FakeEntry entries[32];
static bool failStores;
/** The next store that appends fails, after kve already removed the old value. */
static bool failAppend;
static unsigned stores;

static FakeEntry *findEntry(const char *key) {
  for (size_t i = 0; i < sizeof(entries) / sizeof(entries[0]); i++) {
    if (entries[i].present && strcmp(entries[i].key, key) == 0) {
      return &entries[i];
    }
  }
  return NULL;
}

static FakeEntry *newEntry(const char *key, size_t length) {
  for (size_t i = 0; i < sizeof(entries) / sizeof(entries[0]); i++) {
    if (!entries[i].present) {
      entries[i].present = true;
      snprintf(entries[i].key, sizeof(entries[i].key), "%s", key);
      entries[i].length = length;
      memset(entries[i].data, 0xff, sizeof(entries[i].data));
      return &entries[i];
    }
  }
  TEST_FAIL_MESSAGE("fake storage full");
  return NULL;
}

bool storageStore(const char *key, const void *buffer, size_t length) {
  stores++;
  TEST_ASSERT_LESS_OR_EQUAL(sizeof(entries[0].data), length);
  if (failStores) {
    return false;
  }
  // Like kve: a value of the same length is rewritten in place; one of
  // another length is removed (a hole), then appended, which can fail.
  FakeEntry *entry = findEntry(key);
  if (entry == NULL || entry->length != length) {
    if (entry != NULL) {
      entry->present = false;
    }
    if (failAppend) {
      failAppend = false;
      return false;
    }
    entry = newEntry(key, length);
  }
  memcpy(entry->data, buffer, length);
  return true;
}

bool storageForeach(const char *prefix, storageFunc_t func) {
  for (size_t i = 0; i < sizeof(entries) / sizeof(entries[0]); i++) {
    if (entries[i].present && strncmp(entries[i].key, prefix, strlen(prefix)) == 0) {
      const size_t length = entries[i].length < 8u ? entries[i].length : 8u;
      if (!func(entries[i].key, entries[i].data, length)) {
        return false;
      }
    }
  }
  return true;
}

size_t storageFetch(const char *key, void *buffer, size_t length) {
  const FakeEntry *entry = findEntry(key);
  if (entry == NULL) {
    return 0u;
  }
  const size_t count = entry->length < length ? entry->length : length;
  memcpy(buffer, entry->data, count);
  return count;
}

static uint32_t formatCount;

uint32_t storageFormatCount(void) {
  return formatCount;
}

/** What system.storageReformat does, from another task. */
static void reformat(void) {
  memset(entries, 0, sizeof(entries));
  formatCount++;
}

bool storageDelete(const char *key) {
  FakeEntry *entry = findEntry(key);
  if (entry == NULL) {
    return false;
  }
  entry->present = false;
  return true;
}

static void putEntry(const char *key, const uint8_t *data, size_t length) {
  FakeEntry *entry = findEntry(key);
  if (entry != NULL) {
    entry->present = false;
  }
  entry = newEntry(key, length);
  memcpy(entry->data, data, length);
}

static unsigned entryCount(void) {
  unsigned count = 0u;
  for (size_t i = 0; i < sizeof(entries) / sizeof(entries[0]); i++) {
    count += entries[i].present ? 1u : 0u;
  }
  return count;
}

// ---- Fake endpoints ----

typedef struct {
  bool ready;
  bool hold;             ///< Accept and never complete.
  unsigned errorOnCall;  ///< 1-based submit answered with ERROR errorCode.
  uint8_t errorCode;
  unsigned linkDownOnCall; ///< 1-based submit failed by the link going down.
  int linkDownStatus;       ///< Its status; 0 for ENOTCONN.
  int refuse;            ///< Refuse every submit with this error, as a full link does.
  const uint8_t *answer; ///< Answer every submit with these bytes, byte 1 the wire ID.
  size_t answerLength;
  unsigned busyCount;    ///< Answer the first busyCount submits with BUSY.
  bool offlineAfterBusy; ///< Go not ready after a BUSY answer.
  uint32_t answerMs;     ///< Test clock time each answer takes.
  unsigned submits;
  ApiserviceRequest *last;
  uint8_t messages[16][64];
  size_t lengths[16];
  uint32_t times[16];    ///< The store's test clock at each submit.
} FakeProvider;

static FakeProvider cam;
static FakeProvider other;
static ApiserviceEndpoint camEndpoint;
static ApiserviceEndpoint otherEndpoint;

/**
 * More online endpoints, for the targets that tests write scripts for:
 * scripts are only written to an online target.
 */
static const char *const extraPaths[] = {LONG_PATH, "deck:a", "d:x", "deck:x"};
#define EXTRA_COUNT (sizeof(extraPaths) / sizeof(extraPaths[0]))
static FakeProvider extra;
static ApiserviceEndpoint extraEndpoints[EXTRA_COUNT];

static bool fakeIsReady(const ApiserviceEndpoint *endpoint) {
  return ((FakeProvider *)endpoint->context)->ready;
}

static int fakeSubmit(const ApiserviceEndpoint *endpoint, ApiserviceRequest *request,
                      const uint8_t *message, size_t length) {
  FakeProvider *fake = endpoint->context;
  if (fake->submits < 16u) {
    memcpy(fake->messages[fake->submits], message, length < 64u ? length : 64u);
    fake->lengths[fake->submits] = length;
    fake->times[fake->submits] = apiserviceStorageNowMsForTest();
  }
  fake->submits++;
  fake->last = request;
  if (fake->refuse != 0) {
    return fake->refuse;
  }
  if (fake->hold) {
    return 0;
  }
  apiserviceStorageAdvanceMsForTest(fake->answerMs);
  if (fake->answer != NULL) {
    uint8_t answer[8];
    TEST_ASSERT_LESS_OR_EQUAL(sizeof(answer), fake->answerLength);
    memcpy(answer, fake->answer, fake->answerLength);
    answer[1] = message[1];
    apiserviceRequestComplete(request, 0, answer, fake->answerLength);
  } else if (fake->submits <= fake->busyCount) {
    const uint8_t busy[] = {0x82, message[1], APISERVICE_ERROR_BUSY, 0u};
    if (fake->offlineAfterBusy) {
      fake->ready = false;
    }
    apiserviceRequestComplete(request, 0, busy, sizeof(busy));
  } else if (fake->linkDownOnCall == fake->submits) {
    apiserviceRequestComplete(request, fake->linkDownStatus != 0 ? fake->linkDownStatus : ENOTCONN,
                              NULL, 0u);
  } else if (fake->errorOnCall == fake->submits) {
    const uint8_t error[] = {0x82, message[1], fake->errorCode, 0u};
    apiserviceRequestComplete(request, 0, error, sizeof(error));
  } else {
    const uint8_t ok[] = {0x80, message[1]};
    apiserviceRequestComplete(request, 0, ok, sizeof(ok));
  }
  return 0;
}

static const ApiserviceEndpointOps fakeOps = {fakeIsReady, fakeSubmit};

static void initEndpoint(ApiserviceEndpoint *endpoint, const char *path, FakeProvider *fake) {
  memset(endpoint, 0, sizeof(*endpoint));
  memset(fake, 0, sizeof(*fake));
  endpoint->path = path;
  endpoint->ops = &fakeOps;
  endpoint->context = fake;
  // Any step fits; a test lowers it to the Camera Deck's 64 bytes.
  endpoint->maxRequest = 256u;
  endpoint->maxResponse = 64u;
  fake->ready = true;
}

// ---- Encodings ----

/** Golden vectors from the spec. */
static const uint8_t camDefault[] = {
  0x00, 0x0a, 0x64, 0x65, 0x63, 0x6b, 0x3a, 0x62, 0x63, 0x43, 0x61, 0x6d, 0x00,
};
static const uint8_t camMySettings[] = {
  0x00, 0x0a, 0x64, 0x65, 0x63, 0x6b, 0x3a, 0x62, 0x63, 0x43, 0x61, 0x6d,
  0x0b, 0x6d, 0x79, 0x5f, 0x73, 0x65, 0x74, 0x74, 0x69, 0x6e, 0x67, 0x73,
};
static const uint8_t stepAutoExposure[] = {
  0x1a, 0x02, 0x00, 0x14, 0x63, 0x61, 0x6d, 0x65, 0x72, 0x61, 0x2e, 0x61, 0x75, 0x74,
  0x6f, 0x5f, 0x65, 0x78, 0x70, 0x6f, 0x73, 0x75, 0x72, 0x65, 0x01, 0x01, 0x00,
};
static const uint8_t stepExposure[] = {
  0x16, 0x02, 0x00, 0x0f, 0x63, 0x61, 0x6d, 0x65, 0x72, 0x61, 0x2e, 0x65, 0x78, 0x70,
  0x6f, 0x73, 0x75, 0x72, 0x65, 0x12, 0x02, 0x90, 0x01,
};

typedef struct {
  uint8_t bytes[256];
  size_t length;
} Buffer;

static void append(Buffer *buffer, const void *data, size_t length) {
  TEST_ASSERT_LESS_OR_EQUAL(sizeof(buffer->bytes), buffer->length + length);
  memcpy(&buffer->bytes[buffer->length], data, length);
  buffer->length += length;
}

static void appendByte(Buffer *buffer, uint8_t byte) {
  append(buffer, &byte, 1u);
}

static void scriptId(Buffer *buffer, const char *path, const char *name) {
  appendByte(buffer, 0x00);
  appendByte(buffer, (uint8_t)strlen(path));
  append(buffer, path, strlen(path));
  appendByte(buffer, (uint8_t)strlen(name));
  append(buffer, name, strlen(name));
}

/** A SET step with a u8 value. */
static void setStepU8(Buffer *buffer, const char *path, uint8_t flags, uint8_t value) {
  appendByte(buffer, (uint8_t)(3u + strlen(path) + 3u));
  appendByte(buffer, APISERVICE_KIND_SET);
  appendByte(buffer, flags);
  appendByte(buffer, (uint8_t)strlen(path));
  append(buffer, path, strlen(path));
  appendByte(buffer, APISERVICE_TYPE_U8);
  appendByte(buffer, 1u);
  appendByte(buffer, value);
}

/** A SET step with a bytes value of n bytes, total 1 + 3 + strlen(path) + 2 + n. */
static void setStepBytes(Buffer *buffer, const char *path, uint8_t n) {
  appendByte(buffer, (uint8_t)(3u + strlen(path) + 2u + n));
  appendByte(buffer, APISERVICE_KIND_SET);
  appendByte(buffer, 0u);
  appendByte(buffer, (uint8_t)strlen(path));
  append(buffer, path, strlen(path));
  appendByte(buffer, APISERVICE_TYPE_BYTES);
  appendByte(buffer, n);
  for (uint8_t i = 0; i < n; i++) {
    appendByte(buffer, (uint8_t)(0xa0u + i));
  }
}

// ---- Requests ----

static uint8_t response[APISERVICE_LOCAL_MAX_MESSAGE];
static size_t responseLength;

/** Send [kind, 0x42, path] and, when type >= 0, a TLV. */
static void request(uint8_t kind, const char *path, int type, const uint8_t *data, size_t length) {
  uint8_t message[300];
  size_t at = 0u;
  message[at++] = kind;
  message[at++] = 0x42u;
  message[at++] = (uint8_t)strlen(path);
  memcpy(&message[at], path, strlen(path));
  at += strlen(path);
  if (type >= 0) {
    TEST_ASSERT_LESS_OR_EQUAL(255u, length);
    message[at++] = (uint8_t)type;
    message[at++] = (uint8_t)length;
    memcpy(&message[at], data, length);
    at += length;
  }
  TEST_ASSERT_LESS_OR_EQUAL(APISERVICE_LOCAL_MAX_MESSAGE, at);
  memset(response, 0xee, sizeof(response));
  responseLength = apiserviceLocalDispatch(message, at, response, sizeof(response));
}

static void command(const char *path, const Buffer *argument) {
  request(APISERVICE_KIND_CMD, path, APISERVICE_TYPE_BYTES, argument->bytes, argument->length);
}

static void assertOk(void) {
  const uint8_t expected[] = {0x80, 0x42};
  TEST_ASSERT_EQUAL_UINT(sizeof(expected), responseLength);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, response, sizeof(expected));
}

static void assertError(uint8_t code, const char *detail) {
  TEST_ASSERT_GREATER_OR_EQUAL(4u, responseLength);
  TEST_ASSERT_EQUAL_HEX8(0x82, response[0]);
  TEST_ASSERT_EQUAL_UINT8(code, response[2]);
  TEST_ASSERT_EQUAL_UINT(4u + response[3], responseLength);
  if (detail != NULL) {
    TEST_ASSERT_EQUAL_UINT(strlen(detail), response[3]);
    TEST_ASSERT_EQUAL_MEMORY(detail, &response[4], strlen(detail));
  }
}

/** The VALUE data, after checking its type. */
static const uint8_t *valueData(uint8_t type, size_t *length) {
  TEST_ASSERT_GREATER_OR_EQUAL(4u, responseLength);
  TEST_ASSERT_EQUAL_HEX8(0x81, response[0]);
  TEST_ASSERT_EQUAL_HEX8(type, response[2]);
  TEST_ASSERT_EQUAL_UINT(4u + response[3], responseLength);
  *length = response[3];
  return &response[4];
}

static void assertBytes(const uint8_t *expected, size_t length) {
  size_t actual;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &actual);
  TEST_ASSERT_EQUAL_UINT(length, actual);
  if (length > 0u) {
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, data, length);
  }
}

static uint16_t getU16Value(const char *path) {
  request(APISERVICE_KIND_GET, path, -1, NULL, 0u);
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_U16, &length);
  TEST_ASSERT_EQUAL_UINT(2u, length);
  return (uint16_t)(data[0] | (data[1] << 8));
}

static uint8_t getCount(void) {
  request(APISERVICE_KIND_GET, "storage.count", -1, NULL, 0u);
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_U8, &length);
  TEST_ASSERT_EQUAL_UINT(1u, length);
  return data[0];
}

static void writeScript(const uint8_t *id, size_t idLength, const Buffer *steps) {
  Buffer argument = {.length = 0};
  append(&argument, id, idLength);
  if (steps != NULL) {
    append(&argument, steps->bytes, steps->length);
  }
  command("storage.write", &argument);
}

static Buffer goldenSteps(void) {
  Buffer steps = {.length = 0};
  append(&steps, stepAutoExposure, sizeof(stepAutoExposure));
  append(&steps, stepExposure, sizeof(stepExposure));
  return steps;
}

static void assertRead(const uint8_t *id, size_t idLength, const Buffer *expectedSteps) {
  Buffer argument = {.length = 0};
  append(&argument, id, idLength);
  command("storage.read", &argument);
  Buffer expected = {.length = 0};
  const uint32_t crc = expectedSteps != NULL
                           ? crc32CalculateBuffer(expectedSteps->bytes, expectedSteps->length)
                           : 0u;
  for (int i = 0; i < 4; i++) {
    appendByte(&expected, (uint8_t)(crc >> (8 * i)));
  }
  if (expectedSteps != NULL) {
    append(&expected, expectedSteps->bytes, expectedSteps->length);
  }
  assertBytes(expected.bytes, expected.length);
}

/**
 * Budget a script in slots 0..9 takes: kve's 3-byte item header, the 5-byte
 * key "aps/<n>", and the blob [script_id, steps].
 */
static uint32_t costOf(size_t idLength, size_t stepsLength) {
  return (uint32_t)(3u + 5u + idLength + stepsLength);
}

// ---- Setup ----

static void boot(void) {
  apiserviceStorageResetForTest();
  apiserviceLocalStartForTest();
}

void setUp(void) {
  memset(entries, 0, sizeof(entries));
  formatCount = 0u;
  failStores = false;
  failAppend = false;
  stores = 0u;
  apiserviceResetForTest();
  apiserviceLocalResetForTest();
  apiserviceStorageResetForTest();
  apiserviceStorageInit();
  apiserviceLocalInit();
  initEndpoint(&camEndpoint, "deck:bcCam", &cam);
  initEndpoint(&otherEndpoint, "deck:aaa", &other);
  TEST_ASSERT_EQUAL(0, apiserviceEndpointRegister(&camEndpoint));
  TEST_ASSERT_EQUAL(0, apiserviceEndpointRegister(&otherEndpoint));
  for (size_t i = 0; i < EXTRA_COUNT; i++) {
    initEndpoint(&extraEndpoints[i], extraPaths[i], &extra);
    TEST_ASSERT_EQUAL(0, apiserviceEndpointRegister(&extraEndpoints[i]));
  }
  apiserviceEndpointFreeze();
  boot();
}

void tearDown(void) {}

// ---- Schema and sizes ----

void testSchemaModulesGoldenBytes(void) {
  request(APISERVICE_KIND_GET, "meta.schema_modules", -1, NULL, 0u);
  const uint8_t expected[] = {
    1u, 7u, 's', 't', 'o', 'r', 'a', 'g', 'e',
    16u, 'b', 'i', 't', 'c', 'r', 'a', 'z', 'e', '.', 's', 't', 'o', 'r', 'a', 'g', 'e',
    0u, 1u,
  };
  assertBytes(expected, sizeof(expected));
}

void testEmptyStoreSizes(void) {
  TEST_ASSERT_EQUAL_UINT16(BUDGET, getU16Value("storage.free"));
  TEST_ASSERT_EQUAL_UINT16(MAX_SCRIPT, getU16Value("storage.max_script"));
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());
}

void testPathAndOperationErrors(void) {
  request(APISERVICE_KIND_GET, "storage.nope", -1, NULL, 0u);
  assertError(APISERVICE_ERROR_UNKNOWN_PATH, NULL);
  request(APISERVICE_KIND_GET, "storage.write", -1, NULL, 0u);
  assertError(APISERVICE_ERROR_UNKNOWN_PATH, NULL);
  request(APISERVICE_KIND_CMD, "storage.free", -1, NULL, 0u);
  assertError(APISERVICE_ERROR_UNKNOWN_PATH, NULL);
  const uint8_t value[2] = {0u, 0u};
  request(APISERVICE_KIND_SET, "storage.free", APISERVICE_TYPE_U16, value, 2u);
  assertError(APISERVICE_ERROR_OPERATION_NOT_SUPPORTED, NULL);
}

void testWrongArgumentTypes(void) {
  const uint8_t one = 1u;
  request(APISERVICE_KIND_CMD, "storage.write", APISERVICE_TYPE_U8, &one, 1u);
  assertError(APISERVICE_ERROR_UNSUPPORTED_VALUE_TYPE, NULL);
  request(APISERVICE_KIND_CMD, "storage.write", -1, NULL, 0u);
  assertError(APISERVICE_ERROR_UNSUPPORTED_VALUE_TYPE, NULL);
  request(APISERVICE_KIND_CMD, "storage.read", APISERVICE_TYPE_STRING, camDefault, sizeof(camDefault));
  assertError(APISERVICE_ERROR_UNSUPPORTED_VALUE_TYPE, NULL);
  request(APISERVICE_KIND_CMD, "storage.results", -1, NULL, 0u);
  assertError(APISERVICE_ERROR_UNSUPPORTED_VALUE_TYPE, NULL);
  request(APISERVICE_KIND_CMD, "storage.list", APISERVICE_TYPE_BYTES, &one, 1u);
  assertError(APISERVICE_ERROR_UNSUPPORTED_VALUE_TYPE, NULL);
  request(APISERVICE_KIND_CMD, "storage.run", APISERVICE_TYPE_U8, &one, 1u);
  assertError(APISERVICE_ERROR_UNSUPPORTED_VALUE_TYPE, NULL);
}

// ---- script_id and steps ----

void testWriteGoldenScriptAndReadItBack(void) {
  const Buffer steps = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();
  TEST_ASSERT_EQUAL_UINT8(1u, getCount());
  assertRead(camDefault, sizeof(camDefault), &steps);
  TEST_ASSERT_EQUAL_UINT16(BUDGET - costOf(sizeof(camDefault), steps.length),
                           getU16Value("storage.free"));
}

void testNamedScriptIsSeparateFromDefault(void) {
  const Buffer steps = goldenSteps();
  writeScript(camMySettings, sizeof(camMySettings), &steps);
  assertOk();
  assertRead(camMySettings, sizeof(camMySettings), &steps);
  assertRead(camDefault, sizeof(camDefault), NULL);
}

void testReadUnknownScriptIsCrcZeroWithoutSteps(void) {
  assertRead(camDefault, sizeof(camDefault), NULL);
}

void testContractTargetIsRefused(void) {
  const uint8_t contractId[] = {0x01, 0x03, 'a', '.', 'b', 0x00};
  Buffer steps = goldenSteps();
  writeScript(contractId, sizeof(contractId), &steps);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "contract targets are not supported yet");
}

void testBadScriptIdsAreInvalid(void) {
  const Buffer steps = goldenSteps();
  const uint8_t unknownTarget[] = {0x02, 0x01, 'a', 0x00};
  writeScript(unknownTarget, sizeof(unknownTarget), &steps);
  assertError(APISERVICE_ERROR_INVALID_VALUE, NULL);

  const uint8_t emptyPath[] = {0x00, 0x00, 0x00};
  writeScript(emptyPath, sizeof(emptyPath), &steps);
  assertError(APISERVICE_ERROR_INVALID_VALUE, NULL);

  Buffer longPath = {.length = 0};
  scriptId(&longPath, "a234567890123456789012345678", "");
  writeScript(longPath.bytes, longPath.length, &steps);
  assertError(APISERVICE_ERROR_INVALID_VALUE, NULL);

  Buffer upperName = {.length = 0};
  scriptId(&upperName, "deck:bcCam", "Mine");
  writeScript(upperName.bytes, upperName.length, &steps);
  assertError(APISERVICE_ERROR_INVALID_VALUE, NULL);

  Buffer longName = {.length = 0};
  scriptId(&longName, "deck:bcCam", LONG_NAME("ab"));
  TEST_ASSERT_EQUAL_UINT(3u + 10u + 41u, longName.length);
  writeScript(longName.bytes, longName.length, &steps);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "bad script name");

  const char *const badNames[] = {"my-settings", "a b", "a/b", "a:b", "caf\xc3\xa9", "a\x7f"};
  for (size_t i = 0; i < sizeof(badNames) / sizeof(badNames[0]); i++) {
    Buffer id = {.length = 0};
    scriptId(&id, "deck:bcCam", badNames[i]);
    writeScript(id.bytes, id.length, &steps);
    assertError(APISERVICE_ERROR_INVALID_VALUE, "bad script name");
  }

  const uint8_t truncated[] = {0x00, 0x0a, 'd', 'e', 'c', 'k'};
  writeScript(truncated, sizeof(truncated), NULL);
  assertError(APISERVICE_ERROR_INVALID_VALUE, NULL);

  // read, run and results take exactly one script_id.
  Buffer trailing = {.length = 0};
  append(&trailing, camDefault, sizeof(camDefault));
  appendByte(&trailing, 0u);
  command("storage.read", &trailing);
  assertError(APISERVICE_ERROR_INVALID_VALUE, NULL);
  command("storage.results", &trailing);
  assertError(APISERVICE_ERROR_INVALID_VALUE, NULL);
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());
}

void testMalformedStepsAreInvalid(void) {
  const uint8_t truncatedStep[] = {0x10, 0x02, 0x00, 0x01, 'x'};
  const uint8_t getStep[] = {0x04, 0x01, 0x00, 0x01, 'x'};
  const uint8_t unknownFlags[] = {0x06, 0x02, 0x02, 0x01, 'x', 0x00, 0x00};
  const uint8_t setWithoutValue[] = {0x04, 0x02, 0x00, 0x01, 'x'};
  const uint8_t emptyPath[] = {0x05, 0x02, 0x00, 0x00, 0x10, 0x01, 0x00};
  const uint8_t valueTooLong[] = {0x06, 0x02, 0x00, 0x01, 'x', 0x10, 0x02};
  const uint8_t valueTooShort[] = {0x08, 0x02, 0x00, 0x01, 'x', 0x10, 0x01, 0x00, 0x00};
  const uint8_t badFixedLength[] = {0x07, 0x02, 0x00, 0x01, 'x', 0x12, 0x01, 0x00};
  const uint8_t *cases[] = {truncatedStep, getStep, unknownFlags, setWithoutValue, emptyPath,
                            valueTooLong, valueTooShort, badFixedLength};
  const size_t lengths[] = {sizeof(truncatedStep), sizeof(getStep), sizeof(unknownFlags),
                            sizeof(setWithoutValue), sizeof(emptyPath), sizeof(valueTooLong),
                            sizeof(valueTooShort), sizeof(badFixedLength)};
  for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
    Buffer steps = {.length = 0};
    append(&steps, cases[i], lengths[i]);
    writeScript(camDefault, sizeof(camDefault), &steps);
    char message[32];
    snprintf(message, sizeof(message), "case %u", (unsigned)i);
    TEST_ASSERT_EQUAL_HEX8_MESSAGE(0x82, response[0], message);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(APISERVICE_ERROR_INVALID_VALUE, response[2], message);
  }
  TEST_ASSERT_EQUAL_UINT(0u, stores);
}

void testCommandStepWithAndWithoutValue(void) {
  Buffer steps = {.length = 0};
  const uint8_t noValue[] = {0x07, 0x03, 0x00, 0x04, 'r', 'e', 'b', 'o'};
  const uint8_t withValue[] = {0x0a, 0x03, 0x00, 0x04, 'r', 'e', 'b', 'o', 0x10, 0x01, 0x05};
  append(&steps, noValue, sizeof(noValue));
  append(&steps, withValue, sizeof(withValue));
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();
  assertRead(camDefault, sizeof(camDefault), &steps);
}

void testUnknownValueTypesAreStored(void) {
  // An unknown type, such as 0x22, is opaque to the store, whatever its length.
  Buffer steps = {.length = 0};
  const uint8_t fourBytes[] = {0x0c, 0x02, 0x00, 0x03, 'x', '.', 'a', 0x22, 0x04, 1, 2, 3, 4};
  const uint8_t threeBytes[] = {0x0b, 0x02, 0x00, 0x03, 'x', '.', 'b', 0x22, 0x03, 1, 2, 3};
  const uint8_t unknown[] = {0x0b, 0x02, 0x00, 0x03, 'x', '.', 'y', 0x7f, 0x03, 1, 2, 3};
  append(&steps, fourBytes, sizeof(fourBytes));
  append(&steps, threeBytes, sizeof(threeBytes));
  append(&steps, unknown, sizeof(unknown));
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();
  assertRead(camDefault, sizeof(camDefault), &steps);

  // A known fixed-size type must still have its length.
  Buffer bad = {.length = 0};
  const uint8_t shortU32[] = {0x0b, 0x02, 0x00, 0x03, 'x', '.', 'a', 0x14, 0x03, 1, 2, 3};
  append(&bad, shortU32, sizeof(shortU32));
  writeScript(camMySettings, sizeof(camMySettings), &bad);
  assertError(APISERVICE_ERROR_INVALID_VALUE, NULL);
}

void testNonPrintablePathsAreInvalid(void) {
  Buffer steps = {.length = 0};
  const uint8_t controlByte[] = {0x08, 0x02, 0x00, 0x02, 'a', '\n', 0x10, 0x01, 0x00};
  append(&steps, controlByte, sizeof(controlByte));
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertError(APISERVICE_ERROR_INVALID_VALUE, NULL);

  steps.length = 0;
  const uint8_t highByte[] = {0x08, 0x02, 0x00, 0x02, 'a', 0xc3, 0x10, 0x01, 0x00};
  append(&steps, highByte, sizeof(highByte));
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertError(APISERVICE_ERROR_INVALID_VALUE, NULL);

  const uint8_t badTarget[] = {0x00, 0x02, 'a', 0x7f, 0x00};
  const Buffer good = goldenSteps();
  writeScript(badTarget, sizeof(badTarget), &good);
  assertError(APISERVICE_ERROR_INVALID_VALUE, NULL);

  // A space is printable.
  steps.length = 0;
  const uint8_t space[] = {0x08, 0x02, 0x00, 0x02, 'a', ' ', 0x10, 0x01, 0x00};
  append(&steps, space, sizeof(space));
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();
  TEST_ASSERT_EQUAL_UINT8(1u, getCount());
}

void testScriptTooLarge(void) {
  Buffer steps = {.length = 0};
  // 1 + 3 + 1 + 2 + 174 = 181 bytes.
  setStepBytes(&steps, "x", 174u);
  TEST_ASSERT_EQUAL_UINT(MAX_SCRIPT + 1u, steps.length);
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "script too large");

  steps.length = 0;
  setStepBytes(&steps, "x", 173u);
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();
  TEST_ASSERT_EQUAL_UINT16(BUDGET - costOf(sizeof(camDefault), MAX_SCRIPT),
                           getU16Value("storage.free"));
}

void testScriptForTheLocalEndpointIsRefused(void) {
  Buffer id = {.length = 0};
  scriptId(&id, "cf:stm32", "");
  const Buffer steps = goldenSteps();
  writeScript(id.bytes, id.length, &steps);
  assertError(APISERVICE_ERROR_INVALID_VALUE, NULL);
}

// ---- Secrets ----

void testSecretValueIsMaskedOnRead(void) {
  Buffer steps = {.length = 0};
  setStepU8(&steps, "wifi.psk", 0x01, 0x77);
  append(&steps, stepExposure, sizeof(stepExposure));
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();

  Buffer argument = {.length = 0};
  append(&argument, camDefault, sizeof(camDefault));
  command("storage.read", &argument);
  const uint8_t masked[] = {0x0d, 0x02, 0x01, 0x08, 'w', 'i', 'f', 'i', '.', 'p', 's', 'k',
                            0x00, 0x00};
  Buffer published = {.length = 0};
  append(&published, masked, sizeof(masked));
  append(&published, stepExposure, sizeof(stepExposure));
  // The CRC is that of the steps as read back.
  Buffer expected = {.length = 0};
  const uint32_t crc = crc32CalculateBuffer(published.bytes, published.length);
  for (int i = 0; i < 4; i++) {
    appendByte(&expected, (uint8_t)(crc >> (8 * i)));
  }
  append(&expected, published.bytes, published.length);
  assertBytes(expected.bytes, expected.length);
}

/** The crc and size storage.list publishes for the first script. */
static void listFirst(uint32_t *crc, uint16_t *size, size_t idLength) {
  const uint8_t first = 0u;
  request(APISERVICE_KIND_CMD, "storage.list", APISERVICE_TYPE_U8, &first, 1u);
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  TEST_ASSERT_EQUAL_UINT(idLength + 6u, length);
  const uint8_t *tail = &data[idLength];
  *crc = (uint32_t)tail[0] | ((uint32_t)tail[1] << 8) | ((uint32_t)tail[2] << 16) |
         ((uint32_t)tail[3] << 24);
  *size = (uint16_t)(tail[4] | (tail[5] << 8));
}

/** A SET step with a secret string value. */
static void secretStringStep(Buffer *buffer, const char *path, const char *value) {
  appendByte(buffer, (uint8_t)(3u + strlen(path) + 2u + strlen(value)));
  appendByte(buffer, APISERVICE_KIND_SET);
  appendByte(buffer, 0x01);
  appendByte(buffer, (uint8_t)strlen(path));
  append(buffer, path, strlen(path));
  appendByte(buffer, APISERVICE_TYPE_STRING);
  appendByte(buffer, (uint8_t)strlen(value));
  append(buffer, value, strlen(value));
}

void testPublishedCrcAndSizeDoNotDependOnSecretValues(void) {
  Buffer short_ = {.length = 0};
  secretStringStep(&short_, "wifi.psk", "a");
  append(&short_, stepExposure, sizeof(stepExposure));
  Buffer long_ = {.length = 0};
  secretStringStep(&long_, "wifi.psk", "a much longer passphrase");
  append(&long_, stepExposure, sizeof(stepExposure));

  writeScript(camDefault, sizeof(camDefault), &short_);
  assertOk();
  uint32_t crcShort;
  uint16_t sizeShort;
  listFirst(&crcShort, &sizeShort, sizeof(camDefault));

  writeScript(camDefault, sizeof(camDefault), &long_);
  assertOk();
  uint32_t crcLong;
  uint16_t sizeLong;
  listFirst(&crcLong, &sizeLong, sizeof(camDefault));
  TEST_ASSERT_EQUAL_HEX32(crcShort, crcLong);
  TEST_ASSERT_EQUAL_UINT16(sizeShort, sizeLong);

  // They are the CRC and size of what storage.read returns, which a client
  // can check.
  Buffer argument = {.length = 0};
  append(&argument, camDefault, sizeof(camDefault));
  command("storage.read", &argument);
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  TEST_ASSERT_EQUAL_UINT(4u + sizeLong, length);
  const uint32_t readCrc = (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
                           ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
  TEST_ASSERT_EQUAL_HEX32(crcLong, readCrc);
  TEST_ASSERT_EQUAL_HEX32(crc32CalculateBuffer(&data[4], length - 4u), readCrc);
  TEST_ASSERT_TRUE(apiserviceStorageBuffersAreClearForTest());

  // And the same after a reboot, from the stored copy.
  boot();
  uint32_t crcBoot;
  uint16_t sizeBoot;
  listFirst(&crcBoot, &sizeBoot, sizeof(camDefault));
  TEST_ASSERT_EQUAL_HEX32(crcLong, crcBoot);
  TEST_ASSERT_EQUAL_UINT16(sizeLong, sizeBoot);
}

// ---- List ----

void testListInReplayOrderWithPaging(void) {
  // A record is its script_id + 6 bytes: 16 for the short one, 36 for "",
  // 76 for a 40-byte name. The first 252-byte page holds 4 of them.
  const char *names[] = {LONG_NAME("z"), "", LONG_NAME("b"), LONG_NAME("a"), LONG_NAME("c"),
                         LONG_NAME("d")};
  Buffer steps = {.length = 0};
  setStepU8(&steps, "a", 0, 1);
  for (size_t i = 0; i < 6u; i++) {
    Buffer id = {.length = 0};
    scriptId(&id, LONG_PATH, names[i]);
    writeScript(id.bytes, id.length, &steps);
    assertOk();
  }
  Buffer shortId = {.length = 0};
  scriptId(&shortId, "deck:a", "z");
  writeScript(shortId.bytes, shortId.length, &steps);
  assertOk();
  TEST_ASSERT_EQUAL_UINT8(7u, getCount());

  const uint32_t crc = crc32CalculateBuffer(steps.bytes, steps.length);
  const char *order[] = {"z", "", LONG_NAME("a"), LONG_NAME("b"), LONG_NAME("c"), LONG_NAME("d"),
                         LONG_NAME("z")};
  unsigned firstPage = 0u;
  uint8_t first = 0u;
  size_t listed = 0u;
  unsigned pages = 0u;
  while (true) {
    request(APISERVICE_KIND_CMD, "storage.list", APISERVICE_TYPE_U8, &first, 1u);
    size_t length;
    const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
    if (length == 0u) {
      break;
    }
    size_t at = 0u;
    while (at < length) {
      Buffer expected = {.length = 0};
      scriptId(&expected, listed == 0u ? "deck:a" : LONG_PATH, order[listed]);
      TEST_ASSERT_EQUAL_HEX8_ARRAY(expected.bytes, &data[at], expected.length);
      at += expected.length;
      const uint32_t listedCrc = (uint32_t)data[at] | ((uint32_t)data[at + 1] << 8) |
                                 ((uint32_t)data[at + 2] << 16) | ((uint32_t)data[at + 3] << 24);
      TEST_ASSERT_EQUAL_HEX32(crc, listedCrc);
      TEST_ASSERT_EQUAL_UINT16(steps.length, data[at + 4] | (data[at + 5] << 8));
      at += 6u;
      listed++;
    }
    TEST_ASSERT_EQUAL_UINT(length, at);
    if (pages == 0u) {
      firstPage = (unsigned)listed;
    }
    first = (uint8_t)listed;
    pages++;
  }
  TEST_ASSERT_EQUAL_UINT(7u, listed);
  TEST_ASSERT_EQUAL_UINT(2u, pages);
  TEST_ASSERT_EQUAL_UINT(4u, firstPage);

  // Past the end, and without argument (from 0).
  first = 200u;
  request(APISERVICE_KIND_CMD, "storage.list", APISERVICE_TYPE_U8, &first, 1u);
  assertBytes(NULL, 0u);
  request(APISERVICE_KIND_CMD, "storage.list", -1, NULL, 0u);
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(shortId.bytes, data, shortId.length);
}

void testFirstListPageHoldsWholeRecordsOnly(void) {
  Buffer steps = {.length = 0};
  setStepU8(&steps, "a", 0, 1);
  const char *names[] = {LONG_NAME("a"), LONG_NAME("b"), LONG_NAME("c"), LONG_NAME("d")};
  for (size_t i = 0; i < 4u; i++) {
    Buffer id = {.length = 0};
    scriptId(&id, LONG_PATH, names[i]);
    writeScript(id.bytes, id.length, &steps);
    assertOk();
  }
  const uint8_t first = 0u;
  request(APISERVICE_KIND_CMD, "storage.list", APISERVICE_TYPE_U8, &first, 1u);
  size_t length;
  (void)valueData(APISERVICE_TYPE_BYTES, &length);
  // Records of 70 + 6 = 76 bytes: 3 fit the 252 bytes of a response.
  TEST_ASSERT_EQUAL_UINT(3u * (LONG_ID_LENGTH + 6u), length);
}

// ---- Write, replace, delete ----

void testRewriteReplacesTheBlobUnderTheSameKey(void) {
  Buffer v1 = {.length = 0};
  setStepU8(&v1, "a.b", 0, 1);
  Buffer v2 = {.length = 0};
  setStepBytes(&v2, "a.b", 20u);

  writeScript(camDefault, sizeof(camDefault), &v1);
  assertOk();
  writeScript(camDefault, sizeof(camDefault), &v2);
  assertOk();
  // One put per write, under the slot's single key, and the blob is the
  // storage.write argument: [script_id, steps].
  TEST_ASSERT_EQUAL_UINT(2u, stores);
  TEST_ASSERT_EQUAL_UINT(1u, entryCount());
  const FakeEntry *entry = findEntry("aps/0");
  TEST_ASSERT_NOT_NULL(entry);
  TEST_ASSERT_EQUAL_UINT(sizeof(camDefault) + v2.length, entry->length);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(camDefault, entry->data, sizeof(camDefault));
  TEST_ASSERT_EQUAL_HEX8_ARRAY(v2.bytes, &entry->data[sizeof(camDefault)], v2.length);
  assertRead(camDefault, sizeof(camDefault), &v2);

  boot();
  assertRead(camDefault, sizeof(camDefault), &v2);
  TEST_ASSERT_EQUAL_UINT8(1u, getCount());
}

void testFreeFollowsRewritesThatGrowAndShrink(void) {
  Buffer small = {.length = 0};
  setStepU8(&small, "a.b", 0, 1);
  const Buffer large = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &small);
  TEST_ASSERT_EQUAL_UINT16(BUDGET - costOf(sizeof(camDefault), small.length),
                           getU16Value("storage.free"));
  writeScript(camDefault, sizeof(camDefault), &large);
  TEST_ASSERT_EQUAL_UINT16(BUDGET - costOf(sizeof(camDefault), large.length),
                           getU16Value("storage.free"));
  writeScript(camDefault, sizeof(camDefault), &small);
  TEST_ASSERT_EQUAL_UINT16(BUDGET - costOf(sizeof(camDefault), small.length),
                           getU16Value("storage.free"));
  boot();
  TEST_ASSERT_EQUAL_UINT16(BUDGET - costOf(sizeof(camDefault), small.length),
                           getU16Value("storage.free"));
}

void testDeleteRemovesTheKey(void) {
  const Buffer steps = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &steps);
  writeScript(camMySettings, sizeof(camMySettings), &steps);
  TEST_ASSERT_EQUAL_UINT(2u, entryCount());

  writeScript(camDefault, sizeof(camDefault), NULL);
  assertOk();
  TEST_ASSERT_NULL(findEntry("aps/0"));
  TEST_ASSERT_EQUAL_UINT8(1u, getCount());
  assertRead(camDefault, sizeof(camDefault), NULL);
  assertRead(camMySettings, sizeof(camMySettings), &steps);

  // Deleting an absent script is OK.
  writeScript(camDefault, sizeof(camDefault), NULL);
  assertOk();

  writeScript(camMySettings, sizeof(camMySettings), NULL);
  assertOk();
  TEST_ASSERT_EQUAL_UINT(0u, entryCount());
  TEST_ASSERT_EQUAL_UINT16(BUDGET, getU16Value("storage.free"));
  boot();
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());
}

void testStorageWriteFailureIsInternalError(void) {
  const Buffer steps = goldenSteps();
  failStores = true;
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertError(APISERVICE_ERROR_INTERNAL_ERROR, NULL);
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());
}

void testFailedWriteKeepsTheResults(void) {
  const Buffer steps = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &steps);
  Buffer argument = {.length = 0};
  append(&argument, camDefault, sizeof(camDefault));
  command("storage.run", &argument);
  failStores = true;
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertError(APISERVICE_ERROR_INTERNAL_ERROR, NULL);
  command("storage.results", &argument);
  TEST_ASSERT_EQUAL_UINT8(2u, response[4 + sizeof(camDefault)]);
}

void testFailedReplaceOfAnotherSizeMayLoseTheScript(void) {
  // The store treats a kve put as atomic. kve is not: it removes a value of
  // another length before appending the new one, and the append can fail,
  // for example when kve, shared with the parameters, is full.
  Buffer v1 = {.length = 0};
  setStepU8(&v1, "a.b", 0, 1);
  Buffer same = {.length = 0};
  setStepU8(&same, "a.b", 0, 2);
  Buffer longer = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &v1);
  assertOk();

  // The same length is rewritten in place: no append to fail.
  failAppend = true;
  writeScript(camDefault, sizeof(camDefault), &same);
  assertOk();
  assertRead(camDefault, sizeof(camDefault), &same);

  writeScript(camDefault, sizeof(camDefault), &longer);
  assertError(APISERVICE_ERROR_INTERNAL_ERROR, "storage write failed");
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());
  assertRead(camDefault, sizeof(camDefault), NULL);
  TEST_ASSERT_EQUAL_UINT16(BUDGET, getU16Value("storage.free"));
}

// ---- Online targets ----

void testWriteNeedsAnOnlineTarget(void) {
  const Buffer steps = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();
  const unsigned storesBefore = stores;
  const uint16_t freeBefore = getU16Value("storage.free");

  // Registered but not ready: no write with steps, nothing touched.
  cam.ready = false;
  Buffer changed = {.length = 0};
  setStepU8(&changed, "a.b", 0, 1);
  writeScript(camDefault, sizeof(camDefault), &changed);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "target not online");
  writeScript(camMySettings, sizeof(camMySettings), &changed);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "target not online");
  TEST_ASSERT_EQUAL_UINT(storesBefore, stores);
  TEST_ASSERT_EQUAL_UINT8(1u, getCount());
  TEST_ASSERT_EQUAL_UINT16(freeBefore, getU16Value("storage.free"));

  // Reading and listing still work while it is offline.
  assertRead(camDefault, sizeof(camDefault), &steps);
  request(APISERVICE_KIND_CMD, "storage.list", -1, NULL, 0u);
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  TEST_ASSERT_EQUAL_UINT(sizeof(camDefault) + 6u, length);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(camDefault, data, sizeof(camDefault));

  // Back online: accepted.
  cam.ready = true;
  writeScript(camDefault, sizeof(camDefault), &changed);
  assertOk();
  assertRead(camDefault, sizeof(camDefault), &changed);
}

void testWriteForAnUnknownEndpointIsRefused(void) {
  Buffer id = {.length = 0};
  scriptId(&id, "deck:gone", "");
  const Buffer steps = goldenSteps();
  writeScript(id.bytes, id.length, &steps);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "target not online");
  TEST_ASSERT_EQUAL_UINT(0u, stores);
  TEST_ASSERT_EQUAL_UINT(0u, entryCount());
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());
  TEST_ASSERT_EQUAL_UINT16(BUDGET, getU16Value("storage.free"));
}

void testDeleteForANotReadyTarget(void) {
  const Buffer steps = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &steps);
  writeScript(camMySettings, sizeof(camMySettings), &steps);
  TEST_ASSERT_EQUAL_UINT8(2u, getCount());
  const unsigned submitsBefore = cam.submits;

  cam.ready = false;
  writeScript(camDefault, sizeof(camDefault), NULL);
  assertOk();
  TEST_ASSERT_EQUAL_UINT8(1u, getCount());
  assertRead(camDefault, sizeof(camDefault), NULL);
  assertRead(camMySettings, sizeof(camMySettings), &steps);
  // OK also when there is nothing to delete.
  writeScript(camDefault, sizeof(camDefault), NULL);
  assertOk();
  TEST_ASSERT_EQUAL_UINT(1u, entryCount());
  // Nothing was sent to the endpoint.
  TEST_ASSERT_EQUAL_UINT(submitsBefore, cam.submits);
}

static void putBlob(const char *key, const uint8_t *id, size_t idLength, const Buffer *steps);

void testDeleteForAnUnknownEndpoint(void) {
  // A script left by a deck that is no longer there.
  Buffer id = {.length = 0};
  scriptId(&id, "deck:gone", "my_settings");
  const Buffer steps = goldenSteps();
  putBlob("aps/0", id.bytes, id.length, &steps);
  boot();
  TEST_ASSERT_EQUAL_UINT8(1u, getCount());

  writeScript(id.bytes, id.length, NULL);
  assertOk();
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());
  TEST_ASSERT_EQUAL_UINT(0u, entryCount());
  TEST_ASSERT_EQUAL_UINT16(BUDGET, getU16Value("storage.free"));

  // OK also when there is nothing to delete.
  writeScript(id.bytes, id.length, NULL);
  assertOk();
}

void testDeleteBeforeAPendingReplay(void) {
  const Buffer steps = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &steps);
  cam.ready = false;
  apiserviceLocalPollForTest(0u);

  // Deleted while down: coming up replays nothing.
  writeScript(camDefault, sizeof(camDefault), NULL);
  assertOk();
  cam.ready = true;
  apiserviceLocalPollForTest(100u);
  TEST_ASSERT_EQUAL_UINT(0u, cam.submits);
}

static void neverAnswer(void) {}

void testDeleteWhileTheRouterStillHoldsAStep(void) {
  // A replay whose step the endpoint never answered: the router still owns
  // the store's request, and the deck then went down.
  Buffer steps = {.length = 0};
  setStepU8(&steps, "a.b", 0, 1);
  writeScript(camDefault, sizeof(camDefault), &steps);
  cam.hold = true;
  apiserviceStorageSetWaitHookForTest(neverAnswer);
  cam.ready = false;
  apiserviceLocalPollForTest(0u);
  cam.ready = true;
  apiserviceLocalPollForTest(100u);
  TEST_ASSERT_EQUAL_UINT(1u, cam.submits);
  cam.ready = false;

  writeScript(camDefault, sizeof(camDefault), NULL);
  assertOk();
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());
  TEST_ASSERT_EQUAL_UINT(0u, entryCount());

  // The late completion is still taken, and nothing is left to replay.
  const uint8_t ok[] = {0x80, cam.last->wireId};
  apiserviceRequestComplete(cam.last, 0, ok, sizeof(ok));
  TEST_ASSERT_TRUE(apiserviceStorageBuffersAreClearForTest());
  cam.hold = false;
  cam.ready = true;
  apiserviceLocalPollForTest(200u);
  TEST_ASSERT_EQUAL_UINT(1u, cam.submits);
}

void testMalformedWriteToAnOfflineTargetIsStillInvalid(void) {
  cam.ready = false;
  Buffer bad = {.length = 0};
  const uint8_t truncatedStep[] = {0x10, 0x02, 0x00, 0x01, 'x'};
  append(&bad, truncatedStep, sizeof(truncatedStep));
  writeScript(camDefault, sizeof(camDefault), &bad);
  assertError(APISERVICE_ERROR_INVALID_VALUE, NULL);
  const uint8_t contractId[] = {0x01, 0x03, 'a', '.', 'b', 0x00};
  writeScript(contractId, sizeof(contractId), NULL);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "contract targets are not supported yet");
}

// ---- Boot ----

void testStepLargerThanTheTargetMaxRequestIsRefused(void) {
  // Like the Camera Deck: requests of up to 64 bytes.
  camEndpoint.maxRequest = 64u;
  Buffer steps = {.length = 0};
  setStepU8(&steps, "a.b", 0, 1);
  setStepBytes(&steps, "camera.x", 52u); // A 65-byte request.
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "step too large for target");
  TEST_ASSERT_EQUAL_UINT(0u, stores);
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());

  // 64 bytes fit.
  steps.length = 0u;
  setStepU8(&steps, "a.b", 0, 1);
  setStepBytes(&steps, "camera.x", 51u);
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();
  TEST_ASSERT_EQUAL_UINT8(1u, getCount());
}

static void putBlob(const char *key, const uint8_t *id, size_t idLength, const Buffer *steps) {
  uint8_t data[300];
  memcpy(data, id, idLength);
  memcpy(&data[idLength], steps->bytes, steps->length);
  putEntry(key, data, idLength + steps->length);
}

void testBootDeletesMalformedBlobs(void) {
  const Buffer steps = goldenSteps();
  putBlob("aps/1", camMySettings, sizeof(camMySettings), &steps);
  // Bad step framing: the last step is cut short.
  Buffer truncated = goldenSteps();
  truncated.length -= 1u;
  putBlob("aps/2", camDefault, sizeof(camDefault), &truncated);
  // A contract target, and a script_id without steps.
  const uint8_t contractId[] = {0x01, 0x03, 'a', '.', 'b', 0x00};
  putBlob("aps/3", contractId, sizeof(contractId), &steps);
  const Buffer none = {.length = 0};
  putBlob("aps/4", camDefault, sizeof(camDefault), &none);

  boot();
  TEST_ASSERT_EQUAL_UINT8(1u, getCount());
  assertRead(camMySettings, sizeof(camMySettings), &steps);
  TEST_ASSERT_NULL(findEntry("aps/2"));
  TEST_ASSERT_NULL(findEntry("aps/3"));
  TEST_ASSERT_NULL(findEntry("aps/4"));
  TEST_ASSERT_EQUAL_UINT16(BUDGET - costOf(sizeof(camMySettings), steps.length),
                           getU16Value("storage.free"));

  // The freed slots take new scripts.
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();
}

void testBootDeletesBlobsTheStoreCannotUse(void) {
  const Buffer steps = goldenSteps();
  Buffer local = {.length = 0};
  scriptId(&local, "cf:stm32", "");
  putBlob("aps/2", local.bytes, local.length, &steps);
  // A later copy of a script_id already indexed.
  putBlob("aps/0", camDefault, sizeof(camDefault), &steps);
  Buffer other = {.length = 0};
  setStepU8(&other, "a.b", 0, 1);
  putBlob("aps/5", camDefault, sizeof(camDefault), &other);
  // Keys beyond the 8 script slots, left by a build with more of them.
  putBlob("aps/8", camMySettings, sizeof(camMySettings), &steps);
  putBlob("aps/31", camMySettings, sizeof(camMySettings), &steps);
  const uint8_t junk[] = {1, 2, 3};
  putEntry("aps/x", junk, sizeof(junk));
  putEntry("prm/keep", junk, sizeof(junk));

  boot();
  TEST_ASSERT_EQUAL_UINT8(1u, getCount());
  assertRead(camDefault, sizeof(camDefault), &steps);
  TEST_ASSERT_NOT_NULL(findEntry("aps/0"));
  TEST_ASSERT_NULL(findEntry("aps/2"));
  TEST_ASSERT_NULL(findEntry("aps/5"));
  TEST_ASSERT_NULL(findEntry("aps/8"));
  TEST_ASSERT_NULL(findEntry("aps/31"));
  TEST_ASSERT_NOT_NULL(findEntry("aps/x"));
  TEST_ASSERT_NOT_NULL(findEntry("prm/keep"));
  TEST_ASSERT_EQUAL_UINT16(BUDGET - costOf(sizeof(camDefault), steps.length),
                           getU16Value("storage.free"));
}

// ---- Budget and slots ----

void testBudgetExhaustion(void) {
  // 180-byte steps and 14-byte script_ids: 3 + 5 + 14 + 180 = 202 bytes each,
  // so 5 fit the 1024-byte budget, with 14 bytes left.
  Buffer steps = {.length = 0};
  setStepBytes(&steps, "x", 173u);
  const char *names[] = {"a", "b", "c", "d", "e", "f"};
  for (size_t i = 0; i < 5u; i++) {
    Buffer id = {.length = 0};
    scriptId(&id, "deck:bcCam", names[i]);
    writeScript(id.bytes, id.length, &steps);
    assertOk();
  }
  TEST_ASSERT_EQUAL_UINT16(BUDGET - 5u * costOf(14u, 180u), getU16Value("storage.free"));
  TEST_ASSERT_EQUAL_UINT16(14u, getU16Value("storage.free"));
  Buffer sixth = {.length = 0};
  scriptId(&sixth, "deck:bcCam", names[5]);
  writeScript(sixth.bytes, sixth.length, &steps);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "storage full");
  TEST_ASSERT_EQUAL_UINT8(5u, getCount());

  // A rewrite only needs room for the difference: the same size goes in a
  // full store,
  Buffer first = {.length = 0};
  scriptId(&first, "deck:bcCam", names[0]);
  Buffer changed = {.length = 0};
  setStepBytes(&changed, "y", 173u);
  writeScript(first.bytes, first.length, &changed);
  assertOk();
  TEST_ASSERT_EQUAL_UINT16(14u, getU16Value("storage.free"));

  // a shrink frees bytes for another script,
  Buffer shrunk = {.length = 0};
  setStepBytes(&shrunk, "y", 163u);
  writeScript(first.bytes, first.length, &shrunk);
  assertOk();
  TEST_ASSERT_EQUAL_UINT16(24u, getU16Value("storage.free"));
  Buffer small = {.length = 0};
  setStepU8(&small, "a", 0, 1);
  Buffer smallId = {.length = 0};
  scriptId(&smallId, "d:x", "");
  writeScript(smallId.bytes, smallId.length, &small);   // 3 + 5 + 6 + 8 = 22
  assertOk();
  TEST_ASSERT_EQUAL_UINT16(2u, getU16Value("storage.free"));

  // and growing by more than is left is refused, the script unchanged.
  writeScript(first.bytes, first.length, &changed);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "storage full");
  assertRead(first.bytes, first.length, &shrunk);
  TEST_ASSERT_EQUAL_UINT16(2u, getU16Value("storage.free"));
}

void testSlotExhaustion(void) {
  Buffer steps = {.length = 0};
  setStepU8(&steps, "a", 0, 1);
  char name[4];
  for (unsigned i = 0; i < MAX_SCRIPTS; i++) {
    snprintf(name, sizeof(name), "s%u", i);
    Buffer id = {.length = 0};
    scriptId(&id, "deck:x", name);
    writeScript(id.bytes, id.length, &steps);
    assertOk();
  }
  Buffer id = {.length = 0};
  scriptId(&id, "deck:x", "more");
  writeScript(id.bytes, id.length, &steps);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "storage full");
  TEST_ASSERT_EQUAL_UINT8(MAX_SCRIPTS, getCount());

  // Replacing one still works, and deleting one frees a slot.
  Buffer first = {.length = 0};
  scriptId(&first, "deck:x", "s0");
  writeScript(first.bytes, first.length, &steps);
  assertOk();
  writeScript(first.bytes, first.length, NULL);
  assertOk();
  writeScript(id.bytes, id.length, &steps);
  assertOk();
}

// ---- Runs ----

typedef struct {
  uint8_t step;
  uint8_t endpoint;
  uint8_t status;
  uint8_t apiError;
} Record;

/** Check one results group at data, return its length. */
static size_t assertGroup(const uint8_t *data, const uint8_t *id, size_t idLength,
                          const Record *records, uint8_t count) {
  TEST_ASSERT_EQUAL_HEX8_ARRAY(id, data, idLength);
  TEST_ASSERT_EQUAL_UINT8(count, data[idLength]);
  for (uint8_t i = 0; i < count; i++) {
    const uint8_t *record = &data[idLength + 1u + 4u * i];
    char message[32];
    snprintf(message, sizeof(message), "record %u", i);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(records[i].step, record[0], message);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(records[i].endpoint, record[1], message);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(records[i].status, record[2], message);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(records[i].apiError, record[3], message);
  }
  return idLength + 1u + 4u * count;
}

static void runScript(const uint8_t *id, size_t idLength) {
  Buffer argument = {.length = 0};
  append(&argument, id, idLength);
  command("storage.run", &argument);
}

static void results(const uint8_t *id, size_t idLength) {
  Buffer argument = {.length = 0};
  append(&argument, id, idLength);
  command("storage.results", &argument);
}

void testRunSendsTheStepsAsRequests(void) {
  const Buffer steps = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &steps);
  runScript(camDefault, sizeof(camDefault));
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record ok[] = {{0, camEndpoint.id, 0, 0}, {1, camEndpoint.id, 0, 0}};
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, camDefault, sizeof(camDefault), ok, 2u), length);

  // Each step is its request from kind on; byte 1 is the router's wire ID.
  TEST_ASSERT_EQUAL_UINT(2u, cam.submits);
  TEST_ASSERT_EQUAL_UINT(sizeof(stepAutoExposure) - 1u, cam.lengths[0]);
  TEST_ASSERT_EQUAL_HEX8(0x02, cam.messages[0][0]);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(&stepAutoExposure[3], &cam.messages[0][2],
                               sizeof(stepAutoExposure) - 3u);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(&stepExposure[3], &cam.messages[1][2], sizeof(stepExposure) - 3u);

  results(camDefault, sizeof(camDefault));
  data = valueData(APISERVICE_TYPE_BYTES, &length);
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, camDefault, sizeof(camDefault), ok, 2u), length);
}

void testSecretFlagIsNotSentToTheEndpoint(void) {
  Buffer steps = {.length = 0};
  setStepU8(&steps, "wifi.psk", 0x01, 0x77);
  writeScript(camDefault, sizeof(camDefault), &steps);
  cam.ready = true;
  runScript(camDefault, sizeof(camDefault));
  TEST_ASSERT_EQUAL_UINT(1u, cam.submits);
  // The flags byte became the router's wire ID, the value went as is.
  TEST_ASSERT_EQUAL_HEX8(0x77, cam.messages[0][cam.lengths[0] - 1u]);
}

void testFailedStepStopsItsScript(void) {
  Buffer steps = goldenSteps();
  setStepU8(&steps, "a.b", 0, 1);
  writeScript(camDefault, sizeof(camDefault), &steps);
  cam.errorOnCall = 2u;
  cam.errorCode = APISERVICE_ERROR_INVALID_VALUE;
  runScript(camDefault, sizeof(camDefault));
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record expected[] = {
    {0, camEndpoint.id, 0, 0},
    {1, camEndpoint.id, 0, APISERVICE_ERROR_INVALID_VALUE},
    {2, camEndpoint.id, ECANCELED, 0},
  };
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, camDefault, sizeof(camDefault), expected, 3u), length);
  TEST_ASSERT_EQUAL_UINT(2u, cam.submits);
}

/** Run the default bcCam script, which has two steps, and check its group. */
static void assertDefaultRun(int status0, uint8_t apiError0) {
  runScript(camDefault, sizeof(camDefault));
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record expected[] = {
    {0, camEndpoint.id, (uint8_t)status0, apiError0},
    {1, camEndpoint.id, ECANCELED, 0},
  };
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, camDefault, sizeof(camDefault), expected, 2u),
                         length);
}

void testErrorResponseTooShortIsAProtocolError(void) {
  const Buffer steps = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &steps);
  // An ERROR without its code.
  const uint8_t shortError[] = {0x82, 0x00};
  cam.answer = shortError;
  cam.answerLength = sizeof(shortError);
  assertDefaultRun(EPROTO, 0u);
  TEST_ASSERT_EQUAL_UINT(1u, cam.submits);
  TEST_ASSERT_TRUE(apiserviceStorageBuffersAreClearForTest());
}

void testErrorResponseWithCodeZeroIsAnInternalError(void) {
  const Buffer steps = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &steps);
  // An ERROR always fails its step, even with no code.
  const uint8_t noCode[] = {0x82, 0x00, 0x00, 0x00};
  cam.answer = noCode;
  cam.answerLength = sizeof(noCode);
  assertDefaultRun(0, APISERVICE_ERROR_INTERNAL_ERROR);
  TEST_ASSERT_EQUAL_UINT(1u, cam.submits);
  TEST_ASSERT_TRUE(apiserviceStorageBuffersAreClearForTest());
}

void testSubmitRefusedByTheRouterOrTheLink(void) {
  Buffer steps = {.length = 0};
  setStepBytes(&steps, "camera.x", 52u); // A 65-byte request.
  setStepU8(&steps, "a.b", 0, 1);
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();

  // The router refuses a request over the endpoint's maxRequest, which the
  // endpoint may have lowered since the write (a deck with a newer
  // firmware, for example).
  camEndpoint.maxRequest = 64u;
  assertDefaultRun(EMSGSIZE, 0u);
  TEST_ASSERT_EQUAL_UINT(0u, cam.submits);
  TEST_ASSERT_TRUE(apiserviceStorageBuffersAreClearForTest());

  // The link refuses it, with no room left.
  camEndpoint.maxRequest = 256u;
  cam.refuse = ENOBUFS;
  assertDefaultRun(ENOBUFS, 0u);
  TEST_ASSERT_EQUAL_UINT(1u, cam.submits);
  TEST_ASSERT_TRUE(apiserviceStorageBuffersAreClearForTest());
}

void testRunAllRunsEveryScriptInReplayOrderAfterAFailure(void) {
  const Buffer steps = goldenSteps();
  Buffer otherId = {.length = 0};
  scriptId(&otherId, "deck:aaa", "");
  writeScript(camMySettings, sizeof(camMySettings), &steps);
  writeScript(camDefault, sizeof(camDefault), &steps);
  writeScript(otherId.bytes, otherId.length, &steps);
  // The first script, on deck:aaa, fails at once.
  other.ready = false;

  request(APISERVICE_KIND_CMD, "storage.run", -1, NULL, 0u);
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record failed[] = {{0, otherEndpoint.id, ENOTCONN, 0}, {1, otherEndpoint.id, ECANCELED, 0}};
  const Record ok[] = {{0, camEndpoint.id, 0, 0}, {1, camEndpoint.id, 0, 0}};
  size_t at = assertGroup(data, otherId.bytes, otherId.length, failed, 2u);
  at += assertGroup(&data[at], camDefault, sizeof(camDefault), ok, 2u);
  at += assertGroup(&data[at], camMySettings, sizeof(camMySettings), ok, 2u);
  TEST_ASSERT_EQUAL_UINT(length, at);
  TEST_ASSERT_EQUAL_UINT(4u, cam.submits);
  TEST_ASSERT_EQUAL_UINT(0u, other.submits);
}

void testRunScriptOfAnAbsentEndpoint(void) {
  // Written while its deck was there, which is gone since.
  Buffer id = {.length = 0};
  scriptId(&id, "deck:gone", "");
  const Buffer steps = goldenSteps();
  putBlob("aps/0", id.bytes, id.length, &steps);
  boot();
  runScript(id.bytes, id.length);
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record expected[] = {{0, 0xff, ENOENT, 0}, {1, 0xff, ECANCELED, 0}};
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, id.bytes, id.length, expected, 2u), length);
}

void testRunAndResultsOfUnknownScriptHaveNoRecords(void) {
  runScript(camDefault, sizeof(camDefault));
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, camDefault, sizeof(camDefault), NULL, 0u), length);
  results(camMySettings, sizeof(camMySettings));
  data = valueData(APISERVICE_TYPE_BYTES, &length);
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, camMySettings, sizeof(camMySettings), NULL, 0u), length);
}

void testResultsBeforeAnyRunHaveNoRecords(void) {
  const Buffer steps = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &steps);
  results(camDefault, sizeof(camDefault));
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, camDefault, sizeof(camDefault), NULL, 0u), length);
}

static void neverComplete(void) {}

void testProviderThatNeverAnswersTimesOutThenRecovers(void) {
  Buffer steps = {.length = 0};
  setStepU8(&steps, "a.b", 0, 1);
  setStepU8(&steps, "a.c", 0, 2);
  writeScript(camDefault, sizeof(camDefault), &steps);
  cam.hold = true;
  apiserviceStorageSetWaitHookForTest(neverComplete);

  runScript(camDefault, sizeof(camDefault));
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record timedOut[] = {{0, camEndpoint.id, ETIMEDOUT, 0}, {1, camEndpoint.id, ECANCELED, 0}};
  assertGroup(data, camDefault, sizeof(camDefault), timedOut, 2u);

  // The router still owns the request: the next run does not reuse it.
  runScript(camDefault, sizeof(camDefault));
  data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record busy[] = {{0, camEndpoint.id, EBUSY, 0}, {1, camEndpoint.id, ECANCELED, 0}};
  assertGroup(data, camDefault, sizeof(camDefault), busy, 2u);
  TEST_ASSERT_EQUAL_UINT(1u, cam.submits);

  // The late completion frees it, and clears the step it carried.
  TEST_ASSERT_FALSE(apiserviceStorageBuffersAreClearForTest());
  const uint8_t ok[] = {0x80, cam.last->wireId};
  apiserviceRequestComplete(cam.last, 0, ok, sizeof(ok));
  TEST_ASSERT_TRUE(apiserviceStorageBuffersAreClearForTest());
  cam.hold = false;
  runScript(camDefault, sizeof(camDefault));
  data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record good[] = {{0, camEndpoint.id, 0, 0}, {1, camEndpoint.id, 0, 0}};
  assertGroup(data, camDefault, sizeof(camDefault), good, 2u);
}

static void completeHeld(void) {
  const uint8_t value[] = {0x81, cam.last->wireId, APISERVICE_TYPE_U8, 1u, 0u};
  apiserviceRequestComplete(cam.last, 0, value, sizeof(value));
}

void testStepCompletedLaterInTheWait(void) {
  Buffer steps = {.length = 0};
  setStepU8(&steps, "a.b", 0, 1);
  writeScript(camDefault, sizeof(camDefault), &steps);
  cam.hold = true;
  apiserviceStorageSetWaitHookForTest(completeHeld);
  runScript(camDefault, sizeof(camDefault));
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record ok[] = {{0, camEndpoint.id, 0, 0}};
  assertGroup(data, camDefault, sizeof(camDefault), ok, 1u);
}

void testRewriteClearsTheResults(void) {
  const Buffer steps = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &steps);
  runScript(camDefault, sizeof(camDefault));
  writeScript(camDefault, sizeof(camDefault), &steps);
  results(camDefault, sizeof(camDefault));
  TEST_ASSERT_EQUAL_UINT8(0u, response[4 + sizeof(camDefault)]);
}

void testRunAllAnswersOnlyTheGroupsThatFit(void) {
  // Six CMD steps of 5 bytes, 70-byte script_ids: groups of 70 + 1 + 24 = 95
  // bytes, so 2 of 4 fit the 252 bytes of a response.
  Buffer steps = {.length = 0};
  const uint8_t cmd[] = {0x04, 0x03, 0x00, 0x01, 'a'};
  for (int i = 0; i < 6; i++) {
    append(&steps, cmd, sizeof(cmd));
  }
  const char *names[] = {LONG_NAME("a"), LONG_NAME("b"), LONG_NAME("c"), LONG_NAME("d")};
  Buffer ids[4];
  for (int i = 0; i < 4; i++) {
    ids[i].length = 0;
    scriptId(&ids[i], LONG_PATH, names[i]);
    TEST_ASSERT_EQUAL_UINT(LONG_ID_LENGTH, ids[i].length);
    writeScript(ids[i].bytes, ids[i].length, &steps);
    assertOk();
  }
  extra.ready = false;
  request(APISERVICE_KIND_CMD, "storage.run", -1, NULL, 0u);
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const uint8_t target = extraEndpoints[0].id;
  const Record absent[] = {
    {0, target, ENOTCONN, 0}, {1, target, ECANCELED, 0}, {2, target, ECANCELED, 0},
    {3, target, ECANCELED, 0}, {4, target, ECANCELED, 0}, {5, target, ECANCELED, 0},
  };
  size_t at = 0u;
  for (int i = 0; i < 2; i++) {
    at += assertGroup(&data[at], ids[i].bytes, ids[i].length, absent, 6u);
  }
  TEST_ASSERT_EQUAL_UINT(length, at);

  // The others ran too: storage.results has their groups.
  for (int i = 2; i < 4; i++) {
    results(ids[i].bytes, ids[i].length);
    data = valueData(APISERVICE_TYPE_BYTES, &length);
    TEST_ASSERT_EQUAL_UINT(assertGroup(data, ids[i].bytes, ids[i].length, absent, 6u), length);
  }
}

static char lines[8][192];
static unsigned lineCount;

static void capture(const char *line) {
  if (lineCount < 8u) {
    snprintf(lines[lineCount], sizeof(lines[0]), "%s", line);
  }
  lineCount++;
}

void testConsoleLinesNeverHoldValues(void) {
  lineCount = 0u;
  apiserviceStorageSetPrintHookForTest(capture);
  Buffer steps = {.length = 0};
  secretStringStep(&steps, "wifi.psk", "hunter2secret");
  const uint8_t plain[] = {0x13, 0x02, 0x00, 0x09, 'w', 'i', 'f', 'i', '.', 's', 's', 'i', 'd',
                           APISERVICE_TYPE_STRING, 0x05, 'p', 'l', 'a', 'i', 'n'};
  append(&steps, plain, sizeof(plain));
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();

  // A run that succeeds, one that fails at the secret step, and one that
  // fails at the plain one.
  Buffer argument = {.length = 0};
  append(&argument, camDefault, sizeof(camDefault));
  command("storage.run", &argument);
  cam.errorOnCall = 3u;
  cam.errorCode = APISERVICE_ERROR_INVALID_VALUE;
  command("storage.run", &argument);
  cam.errorOnCall = 0u;
  cam.ready = false;
  command("storage.run", &argument);
  cam.ready = true;
  cam.submits = 0u;
  cam.errorOnCall = 2u;
  command("storage.run", &argument);

  TEST_ASSERT_EQUAL_UINT(4u, lineCount);
  TEST_ASSERT_EQUAL_STRING("deck:bcCam \"\": 2 steps OK\n", lines[0]);
  TEST_ASSERT_EQUAL_STRING("deck:bcCam \"\": step 0 SET wifi.psk: invalid_value, 1 skipped\n",
                           lines[1]);
  char expected[96];
  snprintf(expected, sizeof(expected),
           "deck:bcCam \"\": step 0 SET wifi.psk: errno %d, 1 skipped\n", ENOTCONN);
  TEST_ASSERT_EQUAL_STRING(expected, lines[2]);
  TEST_ASSERT_EQUAL_STRING("deck:bcCam \"\": step 1 SET wifi.ssid: invalid_value, 0 skipped\n",
                           lines[3]);
  for (unsigned i = 0; i < 4u; i++) {
    TEST_ASSERT_NULL(strstr(lines[i], "hunter2"));
    TEST_ASSERT_NULL(strstr(lines[i], "plain"));
  }
  TEST_ASSERT_TRUE(apiserviceStorageBuffersAreClearForTest());
}

/**
 * Replace the stored blob of the default bcCam script, behind the index, by
 * one with the same script_id and length, then check that it is neither
 * read nor run.
 */
static void assertReplacedBlobIsNotUsed(const Buffer *replacement) {
  Buffer blob = {.length = 0};
  append(&blob, camDefault, sizeof(camDefault));
  append(&blob, replacement->bytes, replacement->length);
  FakeEntry *entry = findEntry("aps/0");
  TEST_ASSERT_NOT_NULL(entry);
  TEST_ASSERT_EQUAL_UINT(entry->length, blob.length);
  memcpy(entry->data, blob.bytes, blob.length);

  Buffer argument = {.length = 0};
  append(&argument, camDefault, sizeof(camDefault));
  command("storage.read", &argument);
  assertError(APISERVICE_ERROR_INTERNAL_ERROR, "storage read failed");

  lineCount = 0u;
  apiserviceStorageSetPrintHookForTest(capture);
  cam.submits = 0u;
  runScript(camDefault, sizeof(camDefault));
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record expected[] = {
    {0, camEndpoint.id, EIO, 0},
    {1, camEndpoint.id, ECANCELED, 0},
  };
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, camDefault, sizeof(camDefault), expected, 2u),
                         length);
  TEST_ASSERT_EQUAL_UINT(0u, cam.submits);
  TEST_ASSERT_EQUAL_UINT(1u, lineCount);
  TEST_ASSERT_EQUAL_STRING("deck:bcCam \"\": cannot read the steps, 1 skipped\n", lines[0]);
  TEST_ASSERT_TRUE(apiserviceStorageBuffersAreClearForTest());
}

void testBlobReplacedByOtherStepsOfTheSameLengthIsNotRun(void) {
  const Buffer steps = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();

  // One step instead of two, as long as the golden steps together.
  Buffer one = {.length = 0};
  setStepBytes(&one, "camera.x", (uint8_t)(steps.length - 14u));
  TEST_ASSERT_EQUAL_UINT(steps.length, one.length);
  assertReplacedBlobIsNotUsed(&one);

  // Two steps of the same lengths, another value.
  Buffer other = goldenSteps();
  other.bytes[other.length - 1u] ^= 0x01u;
  assertReplacedBlobIsNotUsed(&other);
}

void testRunWithANullArgumentRunsEverything(void) {
  const Buffer steps = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &steps);
  writeScript(camMySettings, sizeof(camMySettings), &steps);
  request(APISERVICE_KIND_CMD, "storage.run", APISERVICE_TYPE_NULL, NULL, 0u);
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record ok[] = {{0, camEndpoint.id, 0, 0}, {1, camEndpoint.id, 0, 0}};
  size_t at = assertGroup(data, camDefault, sizeof(camDefault), ok, 2u);
  at += assertGroup(&data[at], camMySettings, sizeof(camMySettings), ok, 2u);
  TEST_ASSERT_EQUAL_UINT(length, at);
  TEST_ASSERT_EQUAL_UINT(4u, cam.submits);
}

// ---- Busy retries ----

#define BUSY_RETRY_MS 100u
#define BUSY_TIMEOUT_MS 3000u

static void writeGoldenAndCapture(void) {
  lineCount = 0u;
  apiserviceStorageSetPrintHookForTest(capture);
  const Buffer steps = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();
}

void testBusyStepIsRetriedUntilItSucceeds(void) {
  writeGoldenAndCapture();
  cam.busyCount = 3u;
  runScript(camDefault, sizeof(camDefault));
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record ok[] = {{0, camEndpoint.id, 0, 0}, {1, camEndpoint.id, 0, 0}};
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, camDefault, sizeof(camDefault), ok, 2u), length);

  // Step 0 four times, the same request, one retry period apart; step 1
  // only after step 0 succeeded.
  TEST_ASSERT_EQUAL_UINT(5u, cam.submits);
  for (unsigned i = 0; i < 4u; i++) {
    TEST_ASSERT_EQUAL_UINT(cam.lengths[0], cam.lengths[i]);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(&cam.messages[0][2], &cam.messages[i][2], cam.lengths[0] - 2u);
    TEST_ASSERT_EQUAL_UINT32(i * BUSY_RETRY_MS, cam.times[i]);
  }
  TEST_ASSERT_EQUAL_HEX8_ARRAY(&stepExposure[3], &cam.messages[4][2], sizeof(stepExposure) - 3u);
  TEST_ASSERT_EQUAL_UINT32(3u * BUSY_RETRY_MS, cam.times[4]);
  TEST_ASSERT_EQUAL_UINT(1u, lineCount);
  TEST_ASSERT_EQUAL_STRING("deck:bcCam \"\": 2 steps OK after 3 busy retries\n", lines[0]);
}

void testBusyUntilTheTimeoutFailsTheStep(void) {
  writeGoldenAndCapture();
  cam.busyCount = 1000u;
  runScript(camDefault, sizeof(camDefault));
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record busy[] = {
    {0, camEndpoint.id, 0, APISERVICE_ERROR_BUSY}, {1, camEndpoint.id, ECANCELED, 0},
  };
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, camDefault, sizeof(camDefault), busy, 2u), length);
  // Sends at 0, 100, ... 3000, the last one at the end of the window.
  TEST_ASSERT_EQUAL_UINT32(BUSY_TIMEOUT_MS, apiserviceStorageNowMsForTest());
  TEST_ASSERT_EQUAL_UINT(BUSY_TIMEOUT_MS / BUSY_RETRY_MS + 1u, cam.submits);
  TEST_ASSERT_EQUAL_STRING("deck:bcCam \"\": step 0 SET camera.auto_exposure: busy, 1 skipped\n",
                           lines[0]);
}

void testBusyRetriesStayInsideTheWindow(void) {
  // Answers taking 70 ms: sends every 170 ms. The one after 2890 would go
  // at 3060, past the 3000 ms window: it is not sent.
  writeGoldenAndCapture();
  cam.busyCount = 1000u;
  cam.answerMs = 70u;
  runScript(camDefault, sizeof(camDefault));
  TEST_ASSERT_EQUAL_UINT(18u, cam.submits);
  TEST_ASSERT_EQUAL_UINT32(15u * 170u, cam.times[15]);
  TEST_ASSERT_EQUAL_UINT32(17u * 170u + 70u, apiserviceStorageNowMsForTest());
  results(camDefault, sizeof(camDefault));
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record busy[] = {
    {0, camEndpoint.id, 0, APISERVICE_ERROR_BUSY}, {1, camEndpoint.id, ECANCELED, 0},
  };
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, camDefault, sizeof(camDefault), busy, 2u), length);
}

void testBusyThenNotConnectedIsNotRetriedFurther(void) {
  writeGoldenAndCapture();
  cam.busyCount = 1000u;
  cam.offlineAfterBusy = true;
  runScript(camDefault, sizeof(camDefault));
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record failed[] = {{0, camEndpoint.id, ENOTCONN, 0}, {1, camEndpoint.id, ECANCELED, 0}};
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, camDefault, sizeof(camDefault), failed, 2u), length);
  // One BUSY, one retry refused by the router, no more.
  TEST_ASSERT_EQUAL_UINT(1u, cam.submits);
  TEST_ASSERT_EQUAL_UINT32(BUSY_RETRY_MS, apiserviceStorageNowMsForTest());
}

void testOtherErrorsAreNotRetried(void) {
  const uint8_t codes[] = {APISERVICE_ERROR_INVALID_VALUE, APISERVICE_ERROR_COMMAND_REJECTED,
                           APISERVICE_ERROR_INTERNAL_ERROR};
  writeGoldenAndCapture();
  for (size_t i = 0; i < sizeof(codes); i++) {
    cam.submits = 0u;
    cam.errorOnCall = 1u;
    cam.errorCode = codes[i];
    runScript(camDefault, sizeof(camDefault));
    size_t length;
    const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
    const Record failed[] = {{0, camEndpoint.id, 0, codes[i]}, {1, camEndpoint.id, ECANCELED, 0}};
    TEST_ASSERT_EQUAL_UINT(assertGroup(data, camDefault, sizeof(camDefault), failed, 2u), length);
    TEST_ASSERT_EQUAL_UINT(1u, cam.submits);
  }
  TEST_ASSERT_EQUAL_UINT32(0u, apiserviceStorageNowMsForTest());
}

void testReplayRetriesBusyToo(void) {
  writeGoldenAndCapture();
  cam.ready = false;
  apiserviceLocalPollForTest(0u);
  cam.ready = true;
  cam.busyCount = 2u;
  apiserviceLocalPollForTest(100u);
  TEST_ASSERT_EQUAL_UINT(4u, cam.submits);
  results(camDefault, sizeof(camDefault));
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record ok[] = {{0, camEndpoint.id, 0, 0}, {1, camEndpoint.id, 0, 0}};
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, camDefault, sizeof(camDefault), ok, 2u), length);
}

// ---- Replay ----

/** The link drops during a replay, failing its first step with status. */
static void assertLinkDropDuringAReplayAllowsTheNextOne(int status) {
  const Buffer steps = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &steps);
  cam.ready = false;
  apiserviceLocalPollForTest(0u);

  // The link drops during the replay and is up again by the next poll,
  // which therefore sees no edge of its own.
  cam.ready = true;
  cam.linkDownOnCall = 1u;
  cam.linkDownStatus = status;
  apiserviceLocalPollForTest(100u);
  TEST_ASSERT_EQUAL_UINT(1u, cam.submits);
  apiserviceLocalPollForTest(200u);
  TEST_ASSERT_EQUAL_UINT(3u, cam.submits);
  // That replay went through: no more.
  apiserviceLocalPollForTest(300u);
  TEST_ASSERT_EQUAL_UINT(3u, cam.submits);
  results(camDefault, sizeof(camDefault));
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record ok[] = {{0, camEndpoint.id, 0, 0}, {1, camEndpoint.id, 0, 0}};
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, camDefault, sizeof(camDefault), ok, 2u), length);
}

void testLinkDownDuringAReplayAllowsTheNextOne(void) {
  // The step found the link down.
  assertLinkDropDuringAReplayAllowsTheNextOne(ENOTCONN);
}

void testLinkResetDuringAReplayAllowsTheNextOne(void) {
  // The link went down with the step in flight: the Camera Deck aborts it.
  assertLinkDropDuringAReplayAllowsTheNextOne(ECONNRESET);
}

void testReformatDropsTheScriptsWithoutAReboot(void) {
  lineCount = 0u;
  apiserviceStorageSetPrintHookForTest(capture);
  const Buffer steps = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();
  runScript(camDefault, sizeof(camDefault));
  TEST_ASSERT_EQUAL_UINT(1u, lineCount);

  // A replay finds no script to run.
  reformat();
  cam.ready = false;
  apiserviceLocalPollForTest(0u);
  cam.ready = true;
  apiserviceLocalPollForTest(100u);
  TEST_ASSERT_EQUAL_UINT(1u, lineCount);
  TEST_ASSERT_EQUAL_UINT(2u, cam.submits);
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());
  TEST_ASSERT_EQUAL_UINT16(BUDGET, getU16Value("storage.free"));
  results(camDefault, sizeof(camDefault));
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, camDefault, sizeof(camDefault), NULL, 0u), length);

  // Nor does a request; the script can be written again.
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();
  TEST_ASSERT_EQUAL_UINT8(1u, getCount());
  reformat();
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());
}

void testReplayOnTheReadyEdgeOnly(void) {
  const Buffer steps = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &steps);
  cam.ready = false;

  apiserviceLocalPollForTest(0u);
  TEST_ASSERT_EQUAL_UINT(0u, cam.submits);

  cam.ready = true;
  apiserviceLocalPollForTest(50u);    // not due yet
  TEST_ASSERT_EQUAL_UINT(0u, cam.submits);
  apiserviceLocalPollForTest(100u);
  TEST_ASSERT_EQUAL_UINT(2u, cam.submits);
  apiserviceLocalPollForTest(200u);
  TEST_ASSERT_EQUAL_UINT(2u, cam.submits);

  cam.ready = false;
  apiserviceLocalPollForTest(300u);
  cam.ready = true;
  apiserviceLocalPollForTest(400u);
  TEST_ASSERT_EQUAL_UINT(4u, cam.submits);
  TEST_ASSERT_EQUAL_UINT(0u, other.submits);

  results(camDefault, sizeof(camDefault));
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record ok[] = {{0, camEndpoint.id, 0, 0}, {1, camEndpoint.id, 0, 0}};
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, camDefault, sizeof(camDefault), ok, 2u), length);
}

void testFirstPollAfterBootReplaysReadyEndpoints(void) {
  Buffer a = {.length = 0};
  setStepU8(&a, "first", 0, 1);
  Buffer b = {.length = 0};
  setStepU8(&b, "second", 0, 2);
  Buffer c = {.length = 0};
  setStepU8(&c, "third", 0, 3);
  Buffer named = {.length = 0};
  scriptId(&named, "deck:bcCam", "b");
  Buffer namedA = {.length = 0};
  scriptId(&namedA, "deck:bcCam", "a");
  writeScript(named.bytes, named.length, &c);
  writeScript(namedA.bytes, namedA.length, &b);
  writeScript(camDefault, sizeof(camDefault), &a);
  boot();

  apiserviceLocalPollForTest(0u);
  // Default script first, then the named ones in byte order.
  TEST_ASSERT_EQUAL_UINT(3u, cam.submits);
  TEST_ASSERT_EQUAL_MEMORY("first", &cam.messages[0][3], 5u);
  TEST_ASSERT_EQUAL_MEMORY("second", &cam.messages[1][3], 6u);
  TEST_ASSERT_EQUAL_MEMORY("third", &cam.messages[2][3], 5u);
}

// ---- Script names and message size ----

void testScriptNamesTakeDotsUpTo40Bytes(void) {
  const Buffer steps = goldenSteps();
  const char *const names[] = {"camera.exposure", ".", "a.b.c_9", LONG_NAME("x")};
  for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
    Buffer id = {.length = 0};
    scriptId(&id, "deck:bcCam", names[i]);
    writeScript(id.bytes, id.length, &steps);
    assertOk();
    assertRead(id.bytes, id.length, &steps);
  }
  TEST_ASSERT_EQUAL_UINT8(4u, getCount());

  Buffer longest = {.length = 0};
  scriptId(&longest, "deck:bcCam", LONG_NAME("x"));
  const Record ok[] = {{0, camEndpoint.id, 0, 0}, {1, camEndpoint.id, 0, 0}};
  size_t length;
  runScript(longest.bytes, longest.length);
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, longest.bytes, longest.length, ok, 2u), length);
  results(longest.bytes, longest.length);
  data = valueData(APISERVICE_TYPE_BYTES, &length);
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, longest.bytes, longest.length, ok, 2u), length);

  // read, run and results check the name like write does.
  Buffer tooLong = {.length = 0};
  scriptId(&tooLong, "deck:bcCam", LONG_NAME("xy"));
  Buffer dash = {.length = 0};
  scriptId(&dash, "deck:bcCam", "camera-exposure");
  const Buffer *const bad[] = {&tooLong, &dash};
  const char *const commands[] = {"storage.read", "storage.run", "storage.results"};
  for (size_t i = 0; i < 2u; i++) {
    for (size_t j = 0; j < 3u; j++) {
      command(commands[j], bad[i]);
      assertError(APISERVICE_ERROR_INVALID_VALUE, "bad script name");
    }
  }
  TEST_ASSERT_EQUAL_UINT8(4u, getCount());
}

void testLongNameScriptAtTheMessageLimit(void) {
  // 18 bytes of CMD overhead + a 70-byte script_id + 168 bytes of steps: the
  // largest storage.write a 256-byte message holds with the longest script_id.
  Buffer id = {.length = 0};
  scriptId(&id, LONG_PATH, LONG_NAME("a"));
  TEST_ASSERT_EQUAL_UINT(LONG_ID_LENGTH, id.length);
  Buffer steps = {.length = 0};
  setStepBytes(&steps, "x", 161u);
  TEST_ASSERT_EQUAL_UINT(APISERVICE_LOCAL_MAX_MESSAGE - 18u - LONG_ID_LENGTH, steps.length);
  writeScript(id.bytes, id.length, &steps);
  assertOk();
  assertRead(id.bytes, id.length, &steps);

  // A default script of max_script bytes still fits, on the longest path.
  Buffer defaultId = {.length = 0};
  scriptId(&defaultId, LONG_PATH, "");
  Buffer largest = {.length = 0};
  setStepBytes(&largest, "x", 173u);
  TEST_ASSERT_EQUAL_UINT(MAX_SCRIPT, largest.length);
  writeScript(defaultId.bytes, defaultId.length, &largest);
  assertOk();
  assertRead(defaultId.bytes, defaultId.length, &largest);

  TEST_ASSERT_EQUAL_UINT8(2u, getCount());
  TEST_ASSERT_EQUAL_UINT16(BUDGET - costOf(id.length, steps.length) -
                               costOf(defaultId.length, largest.length),
                           getU16Value("storage.free"));
}

void testBootKeepsDottedNamesAndDeletesNamesBeyondTheLimits(void) {
  const Buffer steps = goldenSteps();
  Buffer dotted = {.length = 0};
  scriptId(&dotted, "deck:bcCam", LONG_NAME("c"));
  putBlob("aps/0", dotted.bytes, dotted.length, &steps);
  // As a later firmware with longer names, or more characters, could leave them.
  Buffer tooLong = {.length = 0};
  scriptId(&tooLong, "deck:bcCam", LONG_NAME("cd"));
  putBlob("aps/1", tooLong.bytes, tooLong.length, &steps);
  Buffer dash = {.length = 0};
  scriptId(&dash, "deck:bcCam", "camera-exposure");
  putBlob("aps/2", dash.bytes, dash.length, &steps);

  boot();
  TEST_ASSERT_EQUAL_UINT8(1u, getCount());
  assertRead(dotted.bytes, dotted.length, &steps);
  TEST_ASSERT_NOT_NULL(findEntry("aps/0"));
  TEST_ASSERT_NULL(findEntry("aps/1"));
  TEST_ASSERT_NULL(findEntry("aps/2"));

  // It is replayed like any script.
  apiserviceLocalPollForTest(0u);
  TEST_ASSERT_EQUAL_UINT(2u, cam.submits);
}

void testConsoleLineHoldsTheLongestNames(void) {
  lineCount = 0u;
  apiserviceStorageSetPrintHookForTest(capture);
#define LONG_STEP_PATH "camera.a23456789012345678901234567890123456789"
  Buffer id = {.length = 0};
  scriptId(&id, LONG_PATH, LONG_NAME("a"));
  Buffer steps = {.length = 0};
  setStepU8(&steps, LONG_STEP_PATH, 0, 1);
  writeScript(id.bytes, id.length, &steps);
  assertOk();
  extra.errorOnCall = 1u;
  extra.errorCode = APISERVICE_ERROR_OPERATION_NOT_SUPPORTED;
  runScript(id.bytes, id.length);

  TEST_ASSERT_EQUAL_UINT(1u, lineCount);
  TEST_ASSERT_EQUAL_STRING(LONG_PATH " \"" LONG_NAME("a") "\": step 0 SET " LONG_STEP_PATH
                                     ": operation_not_supported, 0 skipped\n",
                           lines[0]);
#undef LONG_STEP_PATH
}
