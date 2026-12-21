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
 * Host tests for API storage (storage on cf:stm32), through the
 * local endpoint's dispatcher, the real router, fake endpoints and a fake
 * persistent storage.
 *
 * The expected sizes assume the Kconfig defaults: 1024-byte scripts of up to
 * 40 steps, a 2048-byte budget, 8 scripts and a 10 s write session timeout.
 *
 * @file
 */

#include <errno.h>
#include <stdio.h>
#include <string.h>

// newlib's value, the wire value; a host may lack it.
#ifndef ENOTUNIQ
#define ENOTUNIQ 80
#endif

#include "apiservice.h"
#include "apiservice_local.h"
#include "apiservice_protocol.h" // @NO_MODULE
#include "apiservice_storage.h"
#include "crc32.h"
#include "storage.h" // @NO_MODULE
#include "unity.h"

void vPortEnterCritical(void) {}
void vPortExitCritical(void) {}

#define BUDGET 2048u
#define MAX_SCRIPT 1024u
#define MAX_STEPS 40u
#define MAX_SCRIPTS 8u
#define WRITE_TIMEOUT_MS 10000u

/** The longest target path and a 40-byte name, the longest; script_id of 70 bytes. */
#define LONG_PATH "deck:a234567890123456789012"
#define LONG_NAME(first) first "23456789.123456789_123456789.123456789."
#define LONG_ID_LENGTH 70u

// ---- Fake persistent storage ----

typedef struct {
  bool present;
  bool pending;          ///< A streamed value not committed yet: invisible.
  char key[16];
  uint8_t data[2200];
  size_t length;
} FakeEntry;

static FakeEntry entries[32];
/** kve cannot make room for the pending value. */
static bool failStreamBegin;
static bool failStreamWrite;
/** The commit fails before it touches the live value. */
static bool failStreamCommit;
/** The commit removes the live value, then fails to make the new one live. */
static bool failStreamCommitLate;
/** Streamed stores begun. */
static unsigned stores;
static unsigned fetches;
static unsigned streamWrites;

static FakeEntry *findEntryOf(const char *key, bool pending) {
  for (size_t i = 0; i < sizeof(entries) / sizeof(entries[0]); i++) {
    if (entries[i].present && entries[i].pending == pending &&
        strcmp(entries[i].key, key) == 0) {
      return &entries[i];
    }
  }
  return NULL;
}

static FakeEntry *findEntry(const char *key) {
  return findEntryOf(key, false);
}

static FakeEntry *newEntry(const char *key, size_t length) {
  for (size_t i = 0; i < sizeof(entries) / sizeof(entries[0]); i++) {
    if (!entries[i].present) {
      entries[i].present = true;
      entries[i].pending = false;
      snprintf(entries[i].key, sizeof(entries[i].key), "%s", key);
      entries[i].length = length;
      memset(entries[i].data, 0xff, sizeof(entries[i].data));
      return &entries[i];
    }
  }
  TEST_FAIL_MESSAGE("fake storage full");
  return NULL;
}

bool storageForeach(const char *prefix, storageFunc_t func) {
  for (size_t i = 0; i < sizeof(entries) / sizeof(entries[0]); i++) {
    if (entries[i].present && !entries[i].pending && strncmp(entries[i].key, prefix, strlen(prefix)) == 0) {
      const size_t length = entries[i].length < 8u ? entries[i].length : 8u;
      if (!func(entries[i].key, entries[i].data, length)) {
        return false;
      }
    }
  }
  return true;
}

size_t storageFetchAt(const char *key, size_t offset, void *buffer, size_t length) {
  fetches++;
  const FakeEntry *entry = findEntry(key);
  if (entry == NULL || offset >= entry->length) {
    return 0u;
  }
  const size_t left = entry->length - offset;
  const size_t count = left < length ? left : length;
  memcpy(buffer, &entry->data[offset], count);
  return count;
}

bool storageGetSize(const char *key, size_t *size) {
  const FakeEntry *entry = findEntry(key);
  if (entry == NULL) {
    return false;
  }
  *size = entry->length;
  return true;
}

bool storageStreamAbort(const char *key) {
  FakeEntry *entry = findEntryOf(key, true);
  if (entry != NULL) {
    entry->present = false;
  }
  return true;
}

bool storageStreamBegin(const char *key, size_t length) {
  stores++;
  TEST_ASSERT_LESS_OR_EQUAL(sizeof(entries[0].data), length);
  storageStreamAbort(key);
  if (failStreamBegin) {
    return false;
  }
  FakeEntry *entry = newEntry(key, length);
  entry->pending = true;
  return true;
}

bool storageStreamWrite(const char *key, size_t offset, const void *data, size_t length) {
  streamWrites++;
  FakeEntry *entry = findEntryOf(key, true);
  if (entry == NULL || failStreamWrite || offset > entry->length || length > entry->length - offset) {
    return false;
  }
  memcpy(&entry->data[offset], data, length);
  return true;
}

bool storageStreamCommit(const char *key) {
  FakeEntry *entry = findEntryOf(key, true);
  if (entry == NULL || failStreamCommit) {
    return false;
  }
  FakeEntry *live = findEntry(key);
  if (live != NULL) {
    live->present = false;
  }
  if (failStreamCommitLate) {
    return false;
  }
  entry->pending = false;
  return true;
}

static unsigned pendingCount(void) {
  unsigned count = 0u;
  for (size_t i = 0; i < sizeof(entries) / sizeof(entries[0]); i++) {
    count += (entries[i].present && entries[i].pending) ? 1u : 0u;
  }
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
    count += (entries[i].present && !entries[i].pending) ? 1u : 0u;
  }
  return count;
}

// ---- Fake endpoints ----

/** A contract a fake endpoint serves, found by its ID. */
typedef struct {
  const char *id;
  const char *ns;
  uint8_t major;
  uint8_t minor;
  uint8_t flags;
} FakeContract;

typedef struct {
  bool ready;
  FakeContract contracts[2];
  uint8_t contractCount;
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
  /** The endpoint does not know its contracts now. */
  bool contractsUnknown;
  unsigned submits;
  bool trusted[16];      ///< Of each submit.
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
    fake->trusted[fake->submits] = request->trusted;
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

/** Every fake endpoint mounts a trusted-write contract at "wifi". */
static bool fakeNamespaceFlags(const ApiserviceEndpoint *endpoint, const uint8_t *ns,
                               size_t length, uint8_t *flags) {
  const FakeProvider *fake = endpoint->context;
  *flags = length == 4u && memcmp(ns, "wifi", 4u) == 0 ? APISERVICE_CONTRACT_TRUSTED_WRITE : 0u;
  return !fake->contractsUnknown;
}

/** As the Camera Deck: the contracts are only known while ready. */
static bool fakeFindContract(const ApiserviceEndpoint *endpoint, const uint8_t *id,
                             size_t length, ApiserviceContract *contract) {
  const FakeProvider *fake = endpoint->context;
  if (!fake->ready || fake->contractsUnknown) {
    return false;
  }
  for (uint8_t i = 0; i < fake->contractCount; i++) {
    const FakeContract *candidate = &fake->contracts[i];
    if (strlen(candidate->id) == length && memcmp(candidate->id, id, length) == 0) {
      memcpy(contract->ns, candidate->ns, strlen(candidate->ns));
      contract->nsLength = (uint8_t)strlen(candidate->ns);
      contract->major = candidate->major;
      contract->minor = candidate->minor;
      contract->flags = candidate->flags;
      return true;
    }
  }
  return false;
}

static const ApiserviceEndpointOps fakeOps = {
  .isReady = fakeIsReady,
  .submit = fakeSubmit,
  .namespaceFlags = fakeNamespaceFlags,
  .findContract = fakeFindContract,
};

/** The fake Camera Deck's contracts. */
static const FakeContract cameraContract = {"bcCam.camera", "camera", 1u, 2u, 0u};
static const FakeContract wifiContract = {"wifi", "wifi", 0u, 1u,
                                          APISERVICE_CONTRACT_TRUSTED_WRITE};

static void initEndpoint(ApiserviceEndpoint *endpoint, const char *path, FakeProvider *fake) {
  memset(endpoint, 0, sizeof(*endpoint));
  memset(fake, 0, sizeof(*fake));
  endpoint->path = path;
  endpoint->ops = &fakeOps;
  endpoint->context = fake;
  // Any step fits; a test lowers it to the Camera Deck's 85 bytes.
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
  uint8_t bytes[2200];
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

/** A contract target: [type, id_len, contract_id, major, minor, name_len, name]. */
static void contractScriptIdOfType(Buffer *buffer, uint8_t type, const char *contract,
                                   uint8_t major, uint8_t minor, const char *name) {
  appendByte(buffer, type);
  appendByte(buffer, (uint8_t)strlen(contract));
  append(buffer, contract, strlen(contract));
  appendByte(buffer, major);
  appendByte(buffer, minor);
  appendByte(buffer, (uint8_t)strlen(name));
  append(buffer, name, strlen(name));
}

/** A contract target for one endpoint (0x01). */
static void contractScriptId(Buffer *buffer, const char *contract, uint8_t major, uint8_t minor,
                             const char *name) {
  contractScriptIdOfType(buffer, 0x01, contract, major, minor, name);
}

/** A contract target for every endpoint (0x02). */
static void everyScriptId(Buffer *buffer, const char *contract, uint8_t major, uint8_t minor,
                          const char *name) {
  contractScriptIdOfType(buffer, 0x02, contract, major, minor, name);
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
/** The trust request() gives its requests: true but in the trust tests. */
static bool requestTrusted;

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
  responseLength = apiserviceLocalDispatch(message, at, requestTrusted, response,
                                           sizeof(response));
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

// ---- Write sessions and paged reads ----

/** Most step bytes a storage.write_chunk carries. */
#define CHUNK_ROOM 229u

static uint8_t beginWrite(const uint8_t *id, size_t idLength, size_t size) {
  Buffer argument = {.length = 0};
  append(&argument, id, idLength);
  appendByte(&argument, (uint8_t)size);
  appendByte(&argument, (uint8_t)(size >> 8));
  command("storage.write_begin", &argument);
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_U8, &length);
  TEST_ASSERT_EQUAL_UINT(1u, length);
  TEST_ASSERT_NOT_EQUAL(0u, data[0]);
  return data[0];
}

static void beginWriteRaw(const uint8_t *id, size_t idLength, size_t size) {
  Buffer argument = {.length = 0};
  append(&argument, id, idLength);
  appendByte(&argument, (uint8_t)size);
  appendByte(&argument, (uint8_t)(size >> 8));
  command("storage.write_begin", &argument);
}

static void writeChunk(uint8_t token, size_t offset, const uint8_t *steps, size_t length) {
  Buffer argument = {.length = 0};
  appendByte(&argument, token);
  appendByte(&argument, (uint8_t)offset);
  appendByte(&argument, (uint8_t)(offset >> 8));
  append(&argument, steps, length);
  command("storage.write_chunk", &argument);
}

static void writeCommit(uint8_t token, uint32_t crc) {
  Buffer argument = {.length = 0};
  appendByte(&argument, token);
  for (int i = 0; i < 4; i++) {
    appendByte(&argument, (uint8_t)(crc >> (8 * i)));
  }
  command("storage.write_commit", &argument);
}

static void writeAbort(uint8_t token) {
  request(APISERVICE_KIND_CMD, "storage.write_abort", APISERVICE_TYPE_U8, &token, 1u);
}

/** Size of the chunk from at: whole steps, as many as fit the chunk room. */
static size_t chunkAt(const Buffer *steps, size_t at) {
  size_t end = at;
  while (end < steps->length && end + 1u + steps->bytes[end] - at <= CHUNK_ROOM) {
    end += 1u + steps->bytes[end];
  }
  TEST_ASSERT_GREATER_THAN(at, end);
  return end - at;
}

/** Send the chunks of a session, each answered OK. */
static void writeChunks(uint8_t token, const Buffer *steps) {
  for (size_t at = 0u; at < steps->length;) {
    const size_t length = chunkAt(steps, at);
    writeChunk(token, at, &steps->bytes[at], length);
    assertOk();
    at += length;
  }
}

/** Write a script with a write session, as a client does. */
static void streamScript(const uint8_t *id, size_t idLength, const Buffer *steps) {
  const uint8_t token = beginWrite(id, idLength, steps->length);
  writeChunks(token, steps);
  writeCommit(token, crc32CalculateBuffer(steps->bytes, steps->length));
  assertOk();
}

/** Read a script page by page, as a client does; check each page's CRC. */
static uint32_t readPaged(const uint8_t *id, size_t idLength, Buffer *out) {
  out->length = 0u;
  uint32_t crc = 0u;
  uint8_t first = 0u;
  for (;;) {
    Buffer argument = {.length = 0};
    append(&argument, id, idLength);
    appendByte(&argument, first);
    command("storage.read", &argument);
    size_t length;
    const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
    TEST_ASSERT_GREATER_OR_EQUAL(4u, length);
    const uint32_t pageCrc = (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
                             ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
    if (first > 0u) {
      TEST_ASSERT_EQUAL_HEX32(crc, pageCrc);
    }
    crc = pageCrc;
    if (length == 4u) {
      return crc;
    }
    // Count the whole steps of the page.
    for (size_t at = 4u; at < length; at += 1u + data[at]) {
      first++;
    }
    append(out, &data[4], length - 4u);
  }
}

/** A paged read gives the steps and their CRC. */
static void assertReadPaged(const uint8_t *id, size_t idLength, const Buffer *expectedSteps) {
  Buffer steps;
  const uint32_t crc = readPaged(id, idLength, &steps);
  TEST_ASSERT_EQUAL_HEX32(crc32CalculateBuffer(expectedSteps->bytes, expectedSteps->length), crc);
  TEST_ASSERT_EQUAL_UINT(expectedSteps->length, steps.length);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expectedSteps->bytes, steps.bytes, steps.length);
}

/**
 * Steps of exactly total bytes: 200-byte SET steps with a bytes value, and
 * the rest in a last, smaller one of at least 7 bytes.
 */
static void fillSteps(Buffer *steps, size_t total) {
  const size_t start = steps->length;
  while (steps->length - start + 200u + 7u <= total) {
    setStepBytes(steps, "x", 193u);
  }
  const size_t left = total - (steps->length - start);
  if (left > 0u) {
    TEST_ASSERT_GREATER_OR_EQUAL(7u, left);
    TEST_ASSERT_LESS_OR_EQUAL(CHUNK_ROOM, left);
    setStepBytes(steps, "x", (uint8_t)(left - 7u));
  }
  TEST_ASSERT_EQUAL_UINT(total, steps->length - start);
}

/** count steps of 5 bytes: CMD x without value. */
static void tinySteps(Buffer *steps, unsigned count) {
  for (unsigned i = 0; i < count; i++) {
    const uint8_t step[] = {4u, APISERVICE_KIND_CMD, 0u, 1u, 'x'};
    append(steps, step, sizeof(step));
  }
}

static uint32_t pollAtMs;

/** Run the store's poll, as the local task does every 100 ms. */
static void poll(void) {
  pollAtMs += 100u;
  apiserviceLocalPollForTest(pollAtMs);
}

// ---- Setup ----

static void boot(void) {
  apiserviceStorageResetForTest();
  apiserviceLocalStartForTest();
}

void setUp(void) {
  memset(entries, 0, sizeof(entries));
  pollAtMs = 0u;
  requestTrusted = true;
  formatCount = 0u;
  failStreamBegin = false;
  failStreamWrite = false;
  failStreamCommit = false;
  failStreamCommitLate = false;
  stores = 0u;
  fetches = 0u;
  streamWrites = 0u;
  apiserviceResetForTest();
  apiserviceLocalResetForTest();
  apiserviceStorageResetForTest();
  apiserviceStorageInit();
  apiserviceLocalInit();
  initEndpoint(&camEndpoint, "deck:bcCam", &cam);
  cam.contracts[0] = cameraContract;
  cam.contracts[1] = wifiContract;
  cam.contractCount = 2u;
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

// ---- Contract and sizes ----

void testContractGoldenBytes(void) {
  request(APISERVICE_KIND_GET, "meta.contract_count", -1, NULL, 0u);
  size_t length;
  const uint8_t *count = valueData(APISERVICE_TYPE_U8, &length);
  TEST_ASSERT_EQUAL_UINT(1u, length);
  TEST_ASSERT_EQUAL_UINT8(1u, count[0]);
  const uint8_t index = 0u;
  request(APISERVICE_KIND_CMD, "meta.contract", APISERVICE_TYPE_U8, &index, 1u);
  // storage 0.3, not trusted-write.
  const uint8_t expected[] = {
    7u, 's', 't', 'o', 'r', 'a', 'g', 'e',
    7u, 's', 't', 'o', 'r', 'a', 'g', 'e',
    0u, 3u, 0x00,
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

void testBadContractIdsAreInvalid(void) {
  const Buffer steps = goldenSteps();
  // No version after the contract ID: a delete, so nothing follows it.
  const uint8_t noVersion[] = {0x01, 0x03, 'a', '.', 'b', 0x00};
  writeScript(noVersion, sizeof(noVersion), NULL);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "bad contract id");
  const uint8_t empty[] = {0x01, 0x00, 0x01, 0x00, 0x00};
  writeScript(empty, sizeof(empty), &steps);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "bad contract id");
  // 25 bytes, one more than the longest contract ID.
  Buffer tooLong = {.length = 0};
  contractScriptId(&tooLong, "a234567890123456789012345", 1u, 0u, "");
  writeScript(tooLong.bytes, tooLong.length, &steps);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "bad contract id");
  Buffer badName = {.length = 0};
  contractScriptId(&badName, "bcCam.camera", 1u, 0u, "Settings");
  writeScript(badName.bytes, badName.length, &steps);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "bad script name");
}

void testBadScriptIdsAreInvalid(void) {
  const Buffer steps = goldenSteps();
  const uint8_t unknownTarget[] = {0x03, 0x01, 'a', 0x00};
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

  // run and results take exactly one script_id, read takes a first step too.
  Buffer trailing = {.length = 0};
  append(&trailing, camDefault, sizeof(camDefault));
  appendByte(&trailing, 0u);
  command("storage.results", &trailing);
  assertError(APISERVICE_ERROR_INVALID_VALUE, NULL);
  appendByte(&trailing, 0u);
  command("storage.read", &trailing);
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
  beginWriteRaw(camDefault, sizeof(camDefault), MAX_SCRIPT + 1u);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "script too large");

  Buffer steps = {.length = 0};
  fillSteps(&steps, MAX_SCRIPT);
  streamScript(camDefault, sizeof(camDefault), &steps);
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
  // One streamed store per write, under the slot's single key, and the blob
  // is the storage.write argument: [script_id, steps].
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
  failStreamWrite = true;
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertError(APISERVICE_ERROR_INTERNAL_ERROR, "storage write failed");
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());
  TEST_ASSERT_EQUAL_UINT(0u, pendingCount());
}

void testNoRoomInPersistentStorageIsAStableRefusal(void) {
  const Buffer steps = goldenSteps();
  failStreamBegin = true;
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "not enough room in persistent storage");
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());
  TEST_ASSERT_EQUAL_UINT16(BUDGET, getU16Value("storage.free"));
}

void testFailedWriteKeepsTheResults(void) {
  const Buffer steps = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &steps);
  Buffer argument = {.length = 0};
  append(&argument, camDefault, sizeof(camDefault));
  command("storage.run", &argument);
  failStreamCommit = true;
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertError(APISERVICE_ERROR_INTERNAL_ERROR, NULL);
  command("storage.results", &argument);
  TEST_ASSERT_EQUAL_UINT8(2u, response[4 + sizeof(camDefault)]);
}

void testFailedReplaceKeepsTheOldScript(void) {
  Buffer v1 = {.length = 0};
  setStepU8(&v1, "a.b", 0, 1);
  const Buffer longer = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &v1);
  assertOk();

  // kve has no room for the new script: the old one stays.
  failStreamBegin = true;
  writeScript(camDefault, sizeof(camDefault), &longer);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "not enough room in persistent storage");
  assertRead(camDefault, sizeof(camDefault), &v1);
  failStreamBegin = false;

  // Its writes or its commit fail: the old one stays.
  failStreamWrite = true;
  writeScript(camDefault, sizeof(camDefault), &longer);
  assertError(APISERVICE_ERROR_INTERNAL_ERROR, "storage write failed");
  assertRead(camDefault, sizeof(camDefault), &v1);
  failStreamWrite = false;
  failStreamCommit = true;
  writeScript(camDefault, sizeof(camDefault), &longer);
  assertError(APISERVICE_ERROR_INTERNAL_ERROR, "storage write failed");
  assertRead(camDefault, sizeof(camDefault), &v1);
  TEST_ASSERT_EQUAL_UINT(0u, pendingCount());
  TEST_ASSERT_EQUAL_UINT16(BUDGET - costOf(sizeof(camDefault), v1.length),
                           getU16Value("storage.free"));
}

void testCommitThatFailsAfterRemovingTheOldScriptIsSeen(void) {
  Buffer v1 = {.length = 0};
  setStepU8(&v1, "a.b", 0, 1);
  const Buffer longer = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &v1);
  assertOk();

  // kve removed the old value, then failed its last write.
  failStreamCommitLate = true;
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
  const uint8_t unknownTarget[] = {0x03, 0x01, 'a', 0x00};
  writeScript(unknownTarget, sizeof(unknownTarget), NULL);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "unknown target type");
}

// ---- Boot ----

void testStepLargerThanTheTargetMaxRequestIsRefused(void) {
  // Like the Camera Deck: requests of up to 85 bytes.
  camEndpoint.maxRequest = 85u;
  Buffer steps = {.length = 0};
  setStepU8(&steps, "a.b", 0, 1);
  setStepBytes(&steps, "camera.x", 73u); // An 86-byte request.
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "step too large for target");
  TEST_ASSERT_EQUAL_UINT(0u, stores);
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());

  // 85 bytes fit.
  steps.length = 0u;
  setStepU8(&steps, "a.b", 0, 1);
  setStepBytes(&steps, "camera.x", 72u);
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();
  TEST_ASSERT_EQUAL_UINT8(1u, getCount());
}

static void putBlob(const char *key, const uint8_t *id, size_t idLength, const Buffer *steps) {
  uint8_t data[2300];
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
  // 386-byte steps and 14-byte script_ids: 3 + 5 + 14 + 386 = 408 bytes each,
  // so 5 fit the 2048-byte budget, with 8 bytes left.
  Buffer steps = {.length = 0};
  setStepBytes(&steps, "x", 186u);
  setStepBytes(&steps, "x", 186u);
  TEST_ASSERT_EQUAL_UINT(386u, steps.length);
  const char *names[] = {"a", "b", "c", "d", "e", "f"};
  for (size_t i = 0; i < 5u; i++) {
    Buffer id = {.length = 0};
    scriptId(&id, "deck:bcCam", names[i]);
    streamScript(id.bytes, id.length, &steps);
  }
  TEST_ASSERT_EQUAL_UINT16(BUDGET - 5u * costOf(14u, 386u), getU16Value("storage.free"));
  TEST_ASSERT_EQUAL_UINT16(8u, getU16Value("storage.free"));
  Buffer sixth = {.length = 0};
  scriptId(&sixth, "deck:bcCam", names[5]);
  beginWriteRaw(sixth.bytes, sixth.length, steps.length);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "storage full");
  TEST_ASSERT_EQUAL_UINT8(5u, getCount());
  TEST_ASSERT_EQUAL_UINT(0u, pendingCount());

  // A rewrite only needs room for the difference: the same size goes in a
  // full store,
  Buffer first = {.length = 0};
  scriptId(&first, "deck:bcCam", names[0]);
  Buffer changed = {.length = 0};
  setStepBytes(&changed, "y", 186u);
  setStepBytes(&changed, "y", 186u);
  streamScript(first.bytes, first.length, &changed);
  TEST_ASSERT_EQUAL_UINT16(8u, getU16Value("storage.free"));

  // a shrink frees bytes for another script,
  Buffer shrunk = {.length = 0};
  setStepBytes(&shrunk, "y", 186u);
  setStepBytes(&shrunk, "y", 170u);
  streamScript(first.bytes, first.length, &shrunk);
  TEST_ASSERT_EQUAL_UINT16(24u, getU16Value("storage.free"));
  Buffer small = {.length = 0};
  setStepU8(&small, "a", 0, 1);
  Buffer smallId = {.length = 0};
  scriptId(&smallId, "d:x", "");
  writeScript(smallId.bytes, smallId.length, &small);   // 3 + 5 + 6 + 8 = 22
  assertOk();
  TEST_ASSERT_EQUAL_UINT16(2u, getU16Value("storage.free"));

  // and growing by more than is left is refused, the script unchanged.
  beginWriteRaw(first.bytes, first.length, changed.length);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "storage full");
  assertReadPaged(first.bytes, first.length, &shrunk);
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

  // A script of max_script bytes is written in chunks, whatever its name.
  Buffer defaultId = {.length = 0};
  scriptId(&defaultId, LONG_PATH, LONG_NAME("b"));
  Buffer largest = {.length = 0};
  fillSteps(&largest, MAX_SCRIPT);
  streamScript(defaultId.bytes, defaultId.length, &largest);
  assertReadPaged(defaultId.bytes, defaultId.length, &largest);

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

// ---- Write sessions ----

void testMaxSteps(void) {
  request(APISERVICE_KIND_GET, "storage.max_steps", -1, NULL, 0u);
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_U8, &length);
  TEST_ASSERT_EQUAL_UINT(1u, length);
  TEST_ASSERT_EQUAL_UINT8(MAX_STEPS, data[0]);
}

void testStreamedScriptIsReadBackInPages(void) {
  Buffer steps = {.length = 0};
  fillSteps(&steps, MAX_SCRIPT);
  streamScript(camMySettings, sizeof(camMySettings), &steps);

  TEST_ASSERT_EQUAL_UINT(1u, stores);
  TEST_ASSERT_EQUAL_UINT(0u, pendingCount());
  TEST_ASSERT_EQUAL_UINT8(1u, getCount());
  TEST_ASSERT_EQUAL_UINT16(BUDGET - costOf(sizeof(camMySettings), MAX_SCRIPT),
                           getU16Value("storage.free"));
  // The same layout as a one-shot write: [script_id, steps] under aps/0.
  const FakeEntry *entry = findEntry("aps/0");
  TEST_ASSERT_NOT_NULL(entry);
  TEST_ASSERT_EQUAL_UINT(sizeof(camMySettings) + MAX_SCRIPT, entry->length);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(camMySettings, entry->data, sizeof(camMySettings));
  TEST_ASSERT_EQUAL_HEX8_ARRAY(steps.bytes, &entry->data[sizeof(camMySettings)], steps.length);

  uint32_t crc;
  uint16_t size;
  listFirst(&crc, &size, sizeof(camMySettings));
  TEST_ASSERT_EQUAL_HEX32(crc32CalculateBuffer(steps.bytes, steps.length), crc);
  TEST_ASSERT_EQUAL_UINT16(MAX_SCRIPT, size);
  assertReadPaged(camMySettings, sizeof(camMySettings), &steps);
  TEST_ASSERT_TRUE(apiserviceStorageBuffersAreClearForTest());
}

void testReadWithoutFirstRefusesAScriptLargerThanOneAnswer(void) {
  Buffer steps = {.length = 0};
  // 248 bytes fit an answer with the CRC, 249 do not.
  fillSteps(&steps, 248u);
  streamScript(camDefault, sizeof(camDefault), &steps);
  assertRead(camDefault, sizeof(camDefault), &steps);

  steps.length = 0;
  fillSteps(&steps, 249u);
  streamScript(camDefault, sizeof(camDefault), &steps);
  Buffer argument = {.length = 0};
  append(&argument, camDefault, sizeof(camDefault));
  command("storage.read", &argument);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "script too large for one read");
  assertReadPaged(camDefault, sizeof(camDefault), &steps);
}

void testPagedReadFromAnyStepPastTheEndAndOfAnUnknownScript(void) {
  Buffer steps = {.length = 0};
  tinySteps(&steps, 3u);
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();
  const uint32_t crc = crc32CalculateBuffer(steps.bytes, steps.length);

  for (uint8_t first = 0u; first <= 4u; first++) {
    Buffer argument = {.length = 0};
    append(&argument, camDefault, sizeof(camDefault));
    appendByte(&argument, first);
    command("storage.read", &argument);
    Buffer expected = {.length = 0};
    for (int i = 0; i < 4; i++) {
      appendByte(&expected, (uint8_t)(crc >> (8 * i)));
    }
    if (first < 3u) {
      append(&expected, &steps.bytes[5u * first], 5u * (3u - first));
    }
    assertBytes(expected.bytes, expected.length);
  }

  Buffer unknown = {.length = 0};
  append(&unknown, camMySettings, sizeof(camMySettings));
  appendByte(&unknown, 0u);
  command("storage.read", &unknown);
  const uint8_t zero[] = {0, 0, 0, 0};
  assertBytes(zero, sizeof(zero));
}

void testPagedReadMasksSecrets(void) {
  Buffer steps = {.length = 0};
  Buffer masked = {.length = 0};
  for (int i = 0; i < 5; i++) {
    setStepBytes(&steps, "x", 150u);
    setStepBytes(&masked, "x", 150u);
    secretStringStep(&steps, "wifi.password", "hunter2hunter2");
    const uint8_t maskedStep[] = {0x12, 0x02, 0x01, 0x0d, 'w', 'i', 'f', 'i', '.', 'p', 'a',
                                  's', 's', 'w', 'o', 'r', 'd', 0x00, 0x00};
    append(&masked, maskedStep, sizeof(maskedStep));
  }
  streamScript(camDefault, sizeof(camDefault), &steps);

  assertReadPaged(camDefault, sizeof(camDefault), &masked);
  uint32_t crc;
  uint16_t size;
  listFirst(&crc, &size, sizeof(camDefault));
  TEST_ASSERT_EQUAL_HEX32(crc32CalculateBuffer(masked.bytes, masked.length), crc);
  TEST_ASSERT_EQUAL_UINT16(masked.length, size);
  TEST_ASSERT_TRUE(apiserviceStorageBuffersAreClearForTest());
}

void testTheOldScriptStaysLiveUntilTheCommit(void) {
  const Buffer old = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &old);
  assertOk();
  Buffer steps = {.length = 0};
  setStepU8(&steps, "camera.gain", 0, 3);

  const uint8_t token = beginWrite(camDefault, sizeof(camDefault), steps.length);
  writeChunks(token, &steps);
  assertRead(camDefault, sizeof(camDefault), &old);
  // A run between chunks runs the old script.
  runScript(camDefault, sizeof(camDefault));
  TEST_ASSERT_EQUAL_UINT(2u, cam.submits);
  TEST_ASSERT_EQUAL_UINT(1u, pendingCount());

  writeCommit(token, crc32CalculateBuffer(steps.bytes, steps.length));
  assertOk();
  assertRead(camDefault, sizeof(camDefault), &steps);
  TEST_ASSERT_EQUAL_UINT(0u, pendingCount());
  // A commit does not run the script, and clears the results.
  TEST_ASSERT_EQUAL_UINT(2u, cam.submits);
  results(camDefault, sizeof(camDefault));
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  TEST_ASSERT_EQUAL_UINT(sizeof(camDefault) + 1u, length);
  TEST_ASSERT_EQUAL_UINT8(0u, data[sizeof(camDefault)]);
}

void testBeginChecksInOrder(void) {
  const uint8_t badContract[] = {0x01, 0x00, 0x01, 0x00, 0x00};
  beginWriteRaw(badContract, sizeof(badContract), 10u);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "bad contract id");
  Buffer local = {.length = 0};
  scriptId(&local, "cf:stm32", "");
  beginWriteRaw(local.bytes, local.length, 10u);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "cannot target cf:stm32");
  command("storage.write_begin", &(Buffer){.bytes = {0x00, 0x01, 'a', 0x00, 0x05}, .length = 5});
  assertError(APISERVICE_ERROR_INVALID_VALUE, "expected script_id and size");

  cam.ready = false;
  beginWriteRaw(camDefault, sizeof(camDefault), 0u);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "no steps");
  beginWriteRaw(camDefault, sizeof(camDefault), MAX_SCRIPT + 1u);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "script too large");
  beginWriteRaw(camDefault, sizeof(camDefault), 10u);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "target not online");
  cam.ready = true;

  failStreamBegin = true;
  beginWriteRaw(camDefault, sizeof(camDefault), 10u);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "not enough room in persistent storage");
  TEST_ASSERT_EQUAL_UINT(0u, pendingCount());
  TEST_ASSERT_EQUAL_UINT16(BUDGET, getU16Value("storage.free"));
  failStreamBegin = false;

  // The id write after the reservation fails.
  failStreamWrite = true;
  beginWriteRaw(camDefault, sizeof(camDefault), 10u);
  assertError(APISERVICE_ERROR_INTERNAL_ERROR, "storage write failed");
  TEST_ASSERT_EQUAL_UINT(0u, pendingCount());
}

void testBeginWithoutAFreeSlotIsStorageFull(void) {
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
  beginWriteRaw(id.bytes, id.length, steps.length);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "storage full");
}

void testSessionTakesItsSlotAndItsBudget(void) {
  Buffer steps = {.length = 0};
  fillSteps(&steps, 500u);
  const uint8_t token = beginWrite(camMySettings, sizeof(camMySettings), steps.length);
  TEST_ASSERT_EQUAL_UINT16(BUDGET - costOf(sizeof(camMySettings), 500u),
                           getU16Value("storage.free"));
  // Another script takes another slot, and sees the session's size.
  Buffer small = {.length = 0};
  setStepU8(&small, "a", 0, 1);
  writeScript(camDefault, sizeof(camDefault), &small);
  assertOk();
  TEST_ASSERT_EQUAL_UINT16(BUDGET - costOf(sizeof(camMySettings), 500u) -
                               costOf(sizeof(camDefault), small.length),
                           getU16Value("storage.free"));
  // The other six slots fill up; none takes the session's.
  Buffer big = {.length = 0};
  setStepBytes(&big, "x", 200u);
  for (int i = 0; i < 6; i++) {
    const char name[2] = {(char)('a' + i), '\0'};
    Buffer id = {.length = 0};
    scriptId(&id, "deck:x", name);
    writeScript(id.bytes, id.length, &big);
    assertOk();
  }
  TEST_ASSERT_EQUAL_UINT8(MAX_SCRIPTS - 1u, getCount());
  // The session goes on and lands in its own slot.
  writeChunks(token, &steps);
  writeCommit(token, crc32CalculateBuffer(steps.bytes, steps.length));
  assertOk();
  assertReadPaged(camMySettings, sizeof(camMySettings), &steps);
  assertRead(camDefault, sizeof(camDefault), &small);
}

void testTokensChangeAndAreNeverZero(void) {
  uint8_t last = 0u;
  for (int i = 0; i < 300; i++) {
    const uint8_t token = beginWrite(camDefault, sizeof(camDefault), 10u);
    TEST_ASSERT_NOT_EQUAL(last, token);
    last = token;
    writeAbort(token);
    assertOk();
  }
  TEST_ASSERT_EQUAL_UINT(0u, pendingCount());
}

void testABeginWhileASessionIsOpenIsBusy(void) {
  const Buffer steps = goldenSteps();
  const uint8_t token = beginWrite(camDefault, sizeof(camDefault), steps.length);

  // Another begin, of this script or another, waits for the session.
  beginWriteRaw(camDefault, sizeof(camDefault), steps.length);
  assertError(APISERVICE_ERROR_BUSY, NULL);
  beginWriteRaw(camMySettings, sizeof(camMySettings), steps.length);
  assertError(APISERVICE_ERROR_BUSY, NULL);
  // A begin that could never succeed gets its own error, not busy.
  beginWriteRaw(camMySettings, sizeof(camMySettings), 0u);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "no steps");
  cam.ready = false;
  beginWriteRaw(camDefault, sizeof(camDefault), steps.length);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "target not online");
  cam.ready = true;
  // Neither a wrong value type.
  request(APISERVICE_KIND_CMD, "storage.write_begin", APISERVICE_TYPE_U8, &token, 1u);
  assertError(APISERVICE_ERROR_UNSUPPORTED_VALUE_TYPE, NULL);
  TEST_ASSERT_EQUAL_UINT(1u, pendingCount());

  // The session goes on.
  writeChunks(token, &steps);
  writeCommit(token, crc32CalculateBuffer(steps.bytes, steps.length));
  assertOk();
  assertRead(camDefault, sizeof(camDefault), &steps);

  // Once it ended, the same begin succeeds.
  const uint8_t next = beginWrite(camMySettings, sizeof(camMySettings), steps.length);
  TEST_ASSERT_NOT_EQUAL(token, next);
}

void testWrongValueTypesLeaveTheSessionOpen(void) {
  const Buffer steps = goldenSteps();
  const uint8_t token = beginWrite(camDefault, sizeof(camDefault), steps.length);
  request(APISERVICE_KIND_CMD, "storage.write_chunk", APISERVICE_TYPE_U8, &token, 1u);
  assertError(APISERVICE_ERROR_UNSUPPORTED_VALUE_TYPE, NULL);
  request(APISERVICE_KIND_CMD, "storage.write_commit", APISERVICE_TYPE_U8, &token, 1u);
  assertError(APISERVICE_ERROR_UNSUPPORTED_VALUE_TYPE, NULL);
  command("storage.write_abort", &steps);
  assertError(APISERVICE_ERROR_UNSUPPORTED_VALUE_TYPE, NULL);
  TEST_ASSERT_EQUAL_UINT(1u, pendingCount());

  writeChunks(token, &steps);
  writeCommit(token, crc32CalculateBuffer(steps.bytes, steps.length));
  assertOk();
}

void testWrongTokenIsNoWriteSessionAndKeepsTheSession(void) {
  Buffer steps = goldenSteps();
  const uint8_t token = beginWrite(camDefault, sizeof(camDefault), steps.length);
  writeChunk((uint8_t)(token + 1u), 0u, steps.bytes, steps.length);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "no write session");
  writeCommit((uint8_t)(token + 1u), 0u);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "no write session");
  writeAbort((uint8_t)(token + 1u));
  assertOk();

  writeChunks(token, &steps);
  writeCommit(token, crc32CalculateBuffer(steps.bytes, steps.length));
  assertOk();
  assertRead(camDefault, sizeof(camDefault), &steps);
}

/** An error answer to a chunk ends the session and drops its blob. */
static void assertChunkEndsSession(uint8_t token, size_t offset, const Buffer *chunk,
                                   const char *detail) {
  writeChunk(token, offset, chunk->bytes, chunk->length);
  assertError(APISERVICE_ERROR_INVALID_VALUE, detail);
  TEST_ASSERT_EQUAL_UINT(0u, pendingCount());
  writeChunk(token, offset, chunk->bytes, chunk->length);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "no write session");
}

void testChunkErrorsEndTheSession(void) {
  const Buffer old = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &old);
  assertOk();
  const Buffer steps = goldenSteps();

  uint8_t token = beginWrite(camDefault, sizeof(camDefault), steps.length);
  assertChunkEndsSession(token, 1u, &steps, "chunk out of order");

  token = beginWrite(camDefault, sizeof(camDefault), steps.length - 1u);
  assertChunkEndsSession(token, 0u, &steps, "chunk past the declared size");

  Buffer cut = steps;
  cut.length = steps.length - 1u;
  token = beginWrite(camDefault, sizeof(camDefault), steps.length);
  assertChunkEndsSession(token, 0u, &cut, "truncated step");

  Buffer empty = {.length = 0};
  token = beginWrite(camDefault, sizeof(camDefault), steps.length);
  assertChunkEndsSession(token, 0u, &empty, "no steps");

  Buffer flags = {.length = 0};
  setStepU8(&flags, "a", 0x02, 1);
  token = beginWrite(camDefault, sizeof(camDefault), flags.length);
  assertChunkEndsSession(token, 0u, &flags, "unknown step flags");

  camEndpoint.maxRequest = 25u;
  token = beginWrite(camDefault, sizeof(camDefault), steps.length);
  assertChunkEndsSession(token, 0u, &steps, "step too large for target");
  camEndpoint.maxRequest = 256u;

  Buffer header = {.length = 0};
  token = beginWrite(camDefault, sizeof(camDefault), steps.length);
  appendByte(&header, token);
  appendByte(&header, 0u);
  command("storage.write_chunk", &header);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "expected session and offset");
  TEST_ASSERT_EQUAL_UINT(0u, pendingCount());

  // The old script was never touched.
  assertRead(camDefault, sizeof(camDefault), &old);
}

void testStepsAreLimitedToMaxSteps(void) {
  Buffer steps = {.length = 0};
  tinySteps(&steps, MAX_STEPS + 1u);
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "too many steps");
  steps.length -= 5u;
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();

  // Counted across the chunks.
  Buffer more = steps;
  tinySteps(&more, 1u);
  const uint8_t token = beginWrite(camMySettings, sizeof(camMySettings), more.length);
  writeChunk(token, 0u, steps.bytes, steps.length);
  assertOk();
  writeChunk(token, steps.length, &more.bytes[steps.length], 5u);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "too many steps");
}

void testCommitErrorsEndTheSession(void) {
  const Buffer old = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &old);
  assertOk();
  Buffer steps = {.length = 0};
  setStepU8(&steps, "a", 0, 1);
  setStepU8(&steps, "b", 0, 2);
  const uint32_t crc = crc32CalculateBuffer(steps.bytes, steps.length);

  uint8_t token = beginWrite(camDefault, sizeof(camDefault), steps.length);
  writeChunk(token, 0u, steps.bytes, 8u);
  assertOk();
  writeCommit(token, crc);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "script incomplete");
  TEST_ASSERT_EQUAL_UINT(0u, pendingCount());
  writeCommit(token, crc);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "no write session");

  token = beginWrite(camDefault, sizeof(camDefault), steps.length);
  writeChunks(token, &steps);
  writeCommit(token, crc ^ 1u);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "crc mismatch");
  TEST_ASSERT_EQUAL_UINT(0u, pendingCount());

  token = beginWrite(camDefault, sizeof(camDefault), steps.length);
  writeChunks(token, &steps);
  command("storage.write_commit", &(Buffer){.bytes = {token, 1, 2}, .length = 3});
  assertError(APISERVICE_ERROR_INVALID_VALUE, "expected session and crc");
  TEST_ASSERT_EQUAL_UINT(0u, pendingCount());

  token = beginWrite(camDefault, sizeof(camDefault), steps.length);
  writeChunks(token, &steps);
  failStreamCommit = true;
  writeCommit(token, crc);
  assertError(APISERVICE_ERROR_INTERNAL_ERROR, "storage write failed");
  TEST_ASSERT_EQUAL_UINT(0u, pendingCount());

  assertRead(camDefault, sizeof(camDefault), &old);
}

void testCommitNeedsTheTargetOnline(void) {
  const Buffer old = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &old);
  assertOk();
  Buffer steps = {.length = 0};
  setStepU8(&steps, "a", 0, 1);

  const uint8_t token = beginWrite(camDefault, sizeof(camDefault), steps.length);
  cam.ready = false;
  // Chunks are still taken,
  writeChunks(token, &steps);
  // the commit is not.
  writeCommit(token, crc32CalculateBuffer(steps.bytes, steps.length));
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "target not online");
  TEST_ASSERT_EQUAL_UINT(0u, pendingCount());
  assertRead(camDefault, sizeof(camDefault), &old);
}

void testWriteAbort(void) {
  const Buffer steps = goldenSteps();
  const uint8_t token = beginWrite(camDefault, sizeof(camDefault), steps.length);
  writeAbort(token);
  assertOk();
  TEST_ASSERT_EQUAL_UINT(0u, pendingCount());
  writeChunk(token, 0u, steps.bytes, steps.length);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "no write session");
  writeAbort(token);
  assertOk();
  command("storage.write_abort", &steps);
  assertError(APISERVICE_ERROR_UNSUPPORTED_VALUE_TYPE, NULL);
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());
}

void testOneShotWriteOrDeleteOfTheSessionScriptIsBusy(void) {
  const Buffer old = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &old);
  assertOk();
  Buffer steps = {.length = 0};
  setStepU8(&steps, "a", 0, 1);

  const uint8_t token = beginWrite(camDefault, sizeof(camDefault), steps.length);
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertError(APISERVICE_ERROR_BUSY, NULL);
  writeScript(camDefault, sizeof(camDefault), NULL);
  assertError(APISERVICE_ERROR_BUSY, NULL);
  // A malformed write still answers its error.
  Buffer bad = {.length = 0};
  setStepU8(&bad, "a", 0x02, 1);
  writeScript(camDefault, sizeof(camDefault), &bad);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "unknown step flags");
  assertRead(camDefault, sizeof(camDefault), &old);
  TEST_ASSERT_EQUAL_UINT(1u, pendingCount());

  // A write or delete of another script goes through.
  writeScript(camMySettings, sizeof(camMySettings), &steps);
  assertOk();
  writeScript(camMySettings, sizeof(camMySettings), NULL);
  assertOk();

  writeChunks(token, &steps);
  writeCommit(token, crc32CalculateBuffer(steps.bytes, steps.length));
  assertOk();
  assertRead(camDefault, sizeof(camDefault), &steps);

  // Once the session ended, the delete goes through.
  writeScript(camDefault, sizeof(camDefault), NULL);
  assertOk();
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());
}

void testIdleSessionTimesOut(void) {
  const Buffer steps = goldenSteps();
  uint8_t token = beginWrite(camDefault, sizeof(camDefault), steps.length);
  apiserviceStorageAdvanceMsForTest(WRITE_TIMEOUT_MS - 1u);
  poll();
  writeChunks(token, &steps);
  apiserviceStorageAdvanceMsForTest(WRITE_TIMEOUT_MS - 1u);
  poll();
  writeCommit(token, crc32CalculateBuffer(steps.bytes, steps.length));
  assertOk();

  token = beginWrite(camMySettings, sizeof(camMySettings), steps.length);
  apiserviceStorageAdvanceMsForTest(WRITE_TIMEOUT_MS);
  poll();
  TEST_ASSERT_EQUAL_UINT(0u, pendingCount());
  writeChunk(token, 0u, steps.bytes, steps.length);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "no write session");
}

void testTimeSpentRunningDoesNotCountForTheTimeout(void) {
  const Buffer steps = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();
  const uint8_t token = beginWrite(camMySettings, sizeof(camMySettings), steps.length);
  apiserviceStorageAdvanceMsForTest(WRITE_TIMEOUT_MS - 1000u);
  // A run that takes 3 s of busy retries.
  cam.busyCount = 30u;
  runScript(camDefault, sizeof(camDefault));
  TEST_ASSERT_GREATER_OR_EQUAL(WRITE_TIMEOUT_MS + 1000u, apiserviceStorageNowMsForTest());
  poll();
  writeChunks(token, &steps);
}

void testReformatEndsTheSession(void) {
  const Buffer steps = goldenSteps();
  const uint8_t token = beginWrite(camDefault, sizeof(camDefault), steps.length);
  reformat();
  writeChunk(token, 0u, steps.bytes, steps.length);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "no write session");
  TEST_ASSERT_EQUAL_UINT16(BUDGET, getU16Value("storage.free"));
}

void testRebootDropsTheSession(void) {
  const Buffer old = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &old);
  assertOk();
  Buffer steps = {.length = 0};
  setStepU8(&steps, "a", 0, 1);
  const uint8_t token = beginWrite(camDefault, sizeof(camDefault), steps.length);
  writeChunks(token, &steps);
  // kve drops pending values at boot; the store does not see them.
  boot();
  writeCommit(token, crc32CalculateBuffer(steps.bytes, steps.length));
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "no write session");
  assertRead(camDefault, sizeof(camDefault), &old);
}

void testBootIndexesAStreamedScriptAndRunsItInWindows(void) {
  Buffer steps = {.length = 0};
  tinySteps(&steps, MAX_STEPS);
  streamScript(camDefault, sizeof(camDefault), &steps);
  boot();
  TEST_ASSERT_EQUAL_UINT8(1u, getCount());

  fetches = 0u;
  runScript(camDefault, sizeof(camDefault));
  TEST_ASSERT_EQUAL_UINT(MAX_STEPS, cam.submits);
  // A check pass and a send pass, each a single window: not a fetch per step.
  TEST_ASSERT_EQUAL_UINT(2u, fetches);
  TEST_ASSERT_TRUE(apiserviceStorageBuffersAreClearForTest());
}

void testLargeScriptIsReadInAFewWindows(void) {
  Buffer steps = {.length = 0};
  fillSteps(&steps, MAX_SCRIPT);
  streamScript(camDefault, sizeof(camDefault), &steps);
  fetches = 0u;
  runScript(camDefault, sizeof(camDefault));
  // 1037 bytes through a 256-byte window, cut on whole steps, twice.
  TEST_ASSERT_LESS_OR_EQUAL(2u * 7u, fetches);
  const unsigned stepCount = (unsigned)(MAX_SCRIPT / 200u + 1u);
  TEST_ASSERT_EQUAL_UINT(stepCount, cam.submits);
}

void testBootDeletesAScriptWithTooManySteps(void) {
  Buffer steps = {.length = 0};
  tinySteps(&steps, MAX_STEPS + 1u);
  putBlob("aps/0", camDefault, sizeof(camDefault), &steps);
  Buffer ok = {.length = 0};
  tinySteps(&ok, MAX_STEPS);
  putBlob("aps/1", camMySettings, sizeof(camMySettings), &ok);
  boot();
  TEST_ASSERT_EQUAL_UINT8(1u, getCount());
  TEST_ASSERT_NULL(findEntry("aps/0"));
  assertRead(camMySettings, sizeof(camMySettings), &ok);
}

void testCorruptedStreamedScriptSendsNothing(void) {
  Buffer steps = {.length = 0};
  fillSteps(&steps, 600u);
  streamScript(camDefault, sizeof(camDefault), &steps);
  // A byte of the last step changes in the storage.
  FakeEntry *entry = findEntry("aps/0");
  entry->data[entry->length - 1u] ^= 0xffu;
  runScript(camDefault, sizeof(camDefault));
  TEST_ASSERT_EQUAL_UINT(0u, cam.submits);
  Buffer argument = {.length = 0};
  append(&argument, camDefault, sizeof(camDefault));
  appendByte(&argument, 0u);
  command("storage.read", &argument);
  assertError(APISERVICE_ERROR_INTERNAL_ERROR, "storage read failed");
  TEST_ASSERT_TRUE(apiserviceStorageBuffersAreClearForTest());
}

// ---- Trusted-write steps ----

/** A script with a step under the fake endpoints' trusted-write "wifi". */
static Buffer wifiSteps(void) {
  Buffer steps = {.length = 0};
  setStepU8(&steps, "camera.auto_exposure", 0x00, 1u);
  setStepU8(&steps, "wifi.mode", 0x00, 2u);
  return steps;
}

void testUntrustedWriteOfAProtectedStepIsDenied(void) {
  const Buffer steps = wifiSteps();
  requestTrusted = false;
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertError(APISERVICE_ERROR_ACCESS_DENIED, "trusted link required for a step");
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());
  TEST_ASSERT_EQUAL_UINT(0u, stores);
}

void testUntrustedWriteOfUnprotectedStepsIsStored(void) {
  const Buffer steps = goldenSteps();
  requestTrusted = false;
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();
  assertRead(camDefault, sizeof(camDefault), &steps);
}

void testNamespaceIsTheFirstPathSegment(void) {
  // "wifis.mode" and "wif.mode" are not under "wifi".
  Buffer steps = {.length = 0};
  setStepU8(&steps, "wifis.mode", 0x00, 2u);
  setStepU8(&steps, "wif.mode", 0x00, 2u);
  requestTrusted = false;
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();
  // A path without '.' is its own namespace.
  steps.length = 0u;
  setStepU8(&steps, "wifi", 0x00, 2u);
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertError(APISERVICE_ERROR_ACCESS_DENIED, NULL);
}

void testTrustedWriteOfAProtectedStepIsStoredAndReplayedTrusted(void) {
  const Buffer steps = wifiSteps();
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();
  // Anyone may run it, and its steps go out trusted: what the store holds
  // passed the write rule.
  requestTrusted = false;
  runScript(camDefault, sizeof(camDefault));
  TEST_ASSERT_EQUAL_UINT(2u, cam.submits);
  TEST_ASSERT_TRUE(cam.trusted[0]);
  TEST_ASSERT_TRUE(cam.trusted[1]);
  TEST_ASSERT_EQUAL_HEX8(0x02, cam.messages[1][0]);
}

void testUntrustedDeleteOfAProtectedScriptIsAccepted(void) {
  // A known, accepted limitation: deleting is open.
  const Buffer steps = wifiSteps();
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();
  requestTrusted = false;
  writeScript(camDefault, sizeof(camDefault), NULL);
  assertOk();
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());
}

void testUntrustedOverwriteWithUnprotectedStepsIsAccepted(void) {
  const Buffer protectedSteps = wifiSteps();
  const Buffer steps = goldenSteps();
  writeScript(camDefault, sizeof(camDefault), &protectedSteps);
  assertOk();
  requestTrusted = false;
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();
  assertRead(camDefault, sizeof(camDefault), &steps);
}

void testUntrustedWriteWhileTheTargetDoesNotKnowItsContractsIsRefused(void) {
  const Buffer steps = goldenSteps();
  cam.contractsUnknown = true;
  requestTrusted = false;
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "target not online");
  // A trusted write does not need them.
  requestTrusted = true;
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();
}

void testUntrustedChunkWithAProtectedStepIsDeniedAndEndsTheSession(void) {
  const Buffer steps = wifiSteps();
  requestTrusted = false;
  const uint8_t token = beginWrite(camDefault, sizeof(camDefault), steps.length);
  writeChunk(token, 0u, steps.bytes, steps.length);
  assertError(APISERVICE_ERROR_ACCESS_DENIED, "trusted link required for a step");
  writeCommit(token, crc32CalculateBuffer(steps.bytes, steps.length));
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "no write session");
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());
}

void testTrustedChunksWithAProtectedStepAreStored(void) {
  const Buffer steps = wifiSteps();
  streamScript(camDefault, sizeof(camDefault), &steps);
  assertRead(camDefault, sizeof(camDefault), &steps);
}

// ---- Contract targets ----

/** Script "settings" for bcCam.camera 1.0, which the fake Camera Deck serves at 1.2. */
static Buffer cameraSettingsId(void) {
  Buffer id = {.length = 0};
  contractScriptId(&id, "bcCam.camera", 1u, 0u, "settings");
  return id;
}

/** A step with a path relative to the contract's namespace. */
static Buffer relativeSteps(void) {
  Buffer steps = {.length = 0};
  setStepU8(&steps, "auto_exposure_target", 0, 120u);
  return steps;
}

/** The fake got a SET of a u8 at path as its index'th request. */
static void assertSentU8(const FakeProvider *fake, unsigned index, const char *path,
                         uint8_t value) {
  const uint8_t *message = fake->messages[index];
  const size_t pathLength = strlen(path);
  TEST_ASSERT_EQUAL_UINT(3u + pathLength + 3u, fake->lengths[index]);
  TEST_ASSERT_EQUAL_HEX8(APISERVICE_KIND_SET, message[0]);
  TEST_ASSERT_EQUAL_UINT8(pathLength, message[2]);
  TEST_ASSERT_EQUAL_MEMORY(path, &message[3], pathLength);
  const uint8_t tlv[] = {APISERVICE_TYPE_U8, 1u, value};
  TEST_ASSERT_EQUAL_HEX8_ARRAY(tlv, &message[3u + pathLength], sizeof(tlv));
}

void testContractScriptIsWrittenListedAndReadAsStored(void) {
  const Buffer id = cameraSettingsId();
  const Buffer steps = relativeSteps();
  writeScript(id.bytes, id.length, &steps);
  assertOk();
  TEST_ASSERT_EQUAL_UINT8(1u, getCount());
  // The steps are kept as written: without the namespace.
  assertRead(id.bytes, id.length, &steps);
  request(APISERVICE_KIND_CMD, "storage.list", -1, NULL, 0u);
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  TEST_ASSERT_EQUAL_UINT(id.length + 6u, length);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(id.bytes, data, id.length);
  TEST_ASSERT_EQUAL_UINT16(BUDGET - costOf(id.length, steps.length), getU16Value("storage.free"));
}

void testContractScriptReplaysUnderTheNamespace(void) {
  const Buffer id = cameraSettingsId();
  const Buffer steps = relativeSteps();
  writeScript(id.bytes, id.length, &steps);
  assertOk();

  poll();
  TEST_ASSERT_EQUAL_UINT(1u, cam.submits);
  assertSentU8(&cam, 0u, "camera.auto_exposure_target", 120u);
  TEST_ASSERT_EQUAL_UINT(0u, other.submits);
  TEST_ASSERT_EQUAL_UINT(0u, extra.submits);

  results(id.bytes, id.length);
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record ok[] = {{0, camEndpoint.id, 0, 0}};
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, id.bytes, id.length, ok, 1u), length);
}

void testContractVersionMustMatchTheEndpoint(void) {
  // The fake Camera Deck serves bcCam.camera 1.2: the same major, and a minor
  // up to 2.
  const struct {
    uint8_t major;
    uint8_t minor;
    bool online;
  } cases[] = {{1u, 0u, true}, {1u, 2u, true}, {1u, 3u, false}, {0u, 2u, false}, {2u, 0u, false}};
  const Buffer steps = relativeSteps();
  for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
    Buffer id = {.length = 0};
    contractScriptId(&id, "bcCam.camera", cases[i].major, cases[i].minor, "");
    writeScript(id.bytes, id.length, &steps);
    if (cases[i].online) {
      assertOk();
    } else {
      assertError(APISERVICE_ERROR_COMMAND_REJECTED, "target not online");
    }
  }
  TEST_ASSERT_EQUAL_UINT8(2u, getCount());
}

void testContractScriptDoesNotReplayToAnOlderMinor(void) {
  Buffer id = {.length = 0};
  contractScriptId(&id, "bcCam.camera", 1u, 2u, "");
  const Buffer steps = relativeSteps();
  writeScript(id.bytes, id.length, &steps);
  assertOk();

  // The deck came back with an older firmware.
  cam.contracts[0].minor = 1u;
  poll();
  TEST_ASSERT_EQUAL_UINT(0u, cam.submits);

  // And with a newer one.
  cam.contracts[0].minor = 3u;
  cam.ready = false;
  poll();
  cam.ready = true;
  poll();
  TEST_ASSERT_EQUAL_UINT(1u, cam.submits);
}

void testContractNotServedIsNotOnlineButDeletes(void) {
  const Buffer steps = relativeSteps();
  Buffer unknown = {.length = 0};
  contractScriptId(&unknown, "nothing", 0u, 1u, "");
  writeScript(unknown.bytes, unknown.length, &steps);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "target not online");

  const Buffer id = cameraSettingsId();
  cam.contractsUnknown = true;
  writeScript(id.bytes, id.length, &steps);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "target not online");
  cam.contractsUnknown = false;
  writeScript(id.bytes, id.length, &steps);
  assertOk();

  // A delete does not need the target.
  cam.ready = false;
  writeScript(id.bytes, id.length, NULL);
  assertOk();
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());
}

void testContractStepMustFitWithItsNamespace(void) {
  // A step of 7 bytes after its len; "camera." adds 7.
  Buffer steps = {.length = 0};
  setStepU8(&steps, "x", 0, 1u);
  const Buffer id = cameraSettingsId();
  camEndpoint.maxRequest = 7u + 6u;
  writeScript(id.bytes, id.length, &steps);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "step too large for target");
  // The same step for the endpoint itself fits.
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();
  camEndpoint.maxRequest = 7u + 7u;
  writeScript(id.bytes, id.length, &steps);
  assertOk();
}

void testUntrustedWriteForATrustedWriteContractIsDenied(void) {
  Buffer wifi = {.length = 0};
  contractScriptId(&wifi, "wifi", 0u, 1u, "");
  Buffer steps = {.length = 0};
  setStepU8(&steps, "channel", 0, 6u);
  requestTrusted = false;
  writeScript(wifi.bytes, wifi.length, &steps);
  assertError(APISERVICE_ERROR_ACCESS_DENIED, "trusted link required for a step");
  // bcCam.camera is not trusted-write.
  const Buffer id = cameraSettingsId();
  writeScript(id.bytes, id.length, &steps);
  assertOk();
  requestTrusted = true;
  writeScript(wifi.bytes, wifi.length, &steps);
  assertOk();
  TEST_ASSERT_EQUAL_UINT8(2u, getCount());
}

void testUntrustedChunkForATrustedWriteContractEndsTheSession(void) {
  Buffer wifi = {.length = 0};
  contractScriptId(&wifi, "wifi", 0u, 1u, "");
  Buffer steps = {.length = 0};
  setStepU8(&steps, "channel", 0, 6u);
  requestTrusted = false;
  const uint8_t token = beginWrite(wifi.bytes, wifi.length, steps.length);
  writeChunk(token, 0u, steps.bytes, steps.length);
  assertError(APISERVICE_ERROR_ACCESS_DENIED, "trusted link required for a step");
  writeCommit(token, crc32CalculateBuffer(steps.bytes, steps.length));
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "no write session");
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());
}

void testStreamedContractScriptReplaysUnderTheNamespace(void) {
  // Three steps: 200, 200 and 100 bytes, each SET x with a bytes value.
  Buffer steps = {.length = 0};
  fillSteps(&steps, 500u);
  const Buffer id = cameraSettingsId();
  streamScript(id.bytes, id.length, &steps);
  assertReadPaged(id.bytes, id.length, &steps);

  poll();
  TEST_ASSERT_EQUAL_UINT(3u, cam.submits);
  for (unsigned i = 0; i < 3u; i++) {
    TEST_ASSERT_EQUAL_UINT8(8u, cam.messages[i][2]);
    TEST_ASSERT_EQUAL_MEMORY("camera.x", &cam.messages[i][3], 8u);
    TEST_ASSERT_EQUAL_HEX8(APISERVICE_TYPE_BYTES, cam.messages[i][11]);
  }
  // 199 bytes stored, 7 more with the namespace.
  TEST_ASSERT_EQUAL_UINT(206u, cam.lengths[0]);
}

void testCommitIsRefusedWhenTheContractMovedDuringTheSession(void) {
  const Buffer id = cameraSettingsId();
  const Buffer old = relativeSteps();
  writeScript(id.bytes, id.length, &old);
  assertOk();
  Buffer steps = {.length = 0};
  fillSteps(&steps, 500u);
  const uint8_t token = beginWrite(id.bytes, id.length, steps.length);
  writeChunks(token, &steps);

  // The deck restarted and now mounts bcCam.camera at another namespace: the
  // chunks were checked for "camera.".
  cam.contracts[0].ns = "cam";
  writeCommit(token, crc32CalculateBuffer(steps.bytes, steps.length));
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "target not online");

  // The old script is kept, and the session has ended.
  assertRead(id.bytes, id.length, &old);
  writeCommit(token, crc32CalculateBuffer(steps.bytes, steps.length));
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "no write session");
}

void testCommitIsRefusedWhenTheContractFlagsChangedDuringTheSession(void) {
  const Buffer id = cameraSettingsId();
  Buffer steps = {.length = 0};
  fillSteps(&steps, 500u);
  requestTrusted = false;
  const uint8_t token = beginWrite(id.bytes, id.length, steps.length);
  writeChunks(token, &steps);

  // Now trusted-write: the chunks were allowed over this untrusted link.
  cam.contracts[0].flags = APISERVICE_CONTRACT_TRUSTED_WRITE;
  writeCommit(token, crc32CalculateBuffer(steps.bytes, steps.length));
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "target not online");
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());
}

void testContractScriptsReplayBeforeEndpointScripts(void) {
  Buffer contractSteps = {.length = 0};
  setStepU8(&contractSteps, "first", 0, 1u);
  Buffer endpointSteps = {.length = 0};
  setStepU8(&endpointSteps, "camera.second", 0, 2u);
  const Buffer id = cameraSettingsId();
  writeScript(camDefault, sizeof(camDefault), &endpointSteps);
  assertOk();
  writeScript(id.bytes, id.length, &contractSteps);
  assertOk();
  boot();

  poll();
  TEST_ASSERT_EQUAL_UINT(2u, cam.submits);
  assertSentU8(&cam, 0u, "camera.first", 1u);
  assertSentU8(&cam, 1u, "camera.second", 2u);

  request(APISERVICE_KIND_CMD, "storage.list", -1, NULL, 0u);
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(id.bytes, data, id.length);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(camDefault, &data[id.length + 6u], sizeof(camDefault));
}

void testRunContractScriptWithoutAnEndpointIsNotFound(void) {
  const Buffer id = cameraSettingsId();
  const Buffer steps = relativeSteps();
  writeScript(id.bytes, id.length, &steps);
  assertOk();

  cam.ready = false;
  runScript(id.bytes, id.length);
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record notFound[] = {{0, 0xff, ENOENT, 0}};
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, id.bytes, id.length, notFound, 1u), length);
  TEST_ASSERT_EQUAL_UINT(0u, cam.submits);

  cam.ready = true;
  runScript(id.bytes, id.length);
  data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record ok[] = {{0, camEndpoint.id, 0, 0}};
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, id.bytes, id.length, ok, 1u), length);
  assertSentU8(&cam, 0u, "camera.auto_exposure_target", 120u);
}

void testContractScriptsAreKeptAtBoot(void) {
  const Buffer id = cameraSettingsId();
  const Buffer steps = relativeSteps();
  writeScript(id.bytes, id.length, &steps);
  assertOk();
  boot();
  TEST_ASSERT_EQUAL_UINT8(1u, getCount());
  assertRead(id.bytes, id.length, &steps);
}

void testConsoleLineNamesTheContractAndVersion(void) {
  lineCount = 0u;
  apiserviceStorageSetPrintHookForTest(capture);
  const Buffer id = cameraSettingsId();
  const Buffer steps = relativeSteps();
  writeScript(id.bytes, id.length, &steps);
  runScript(id.bytes, id.length);
  TEST_ASSERT_EQUAL_UINT(1u, lineCount);
  TEST_ASSERT_EQUAL_STRING("bcCam.camera 1.0 \"settings\": 1 step OK\n", lines[0]);
}

// ---- Contract targets for one endpoint, or for every endpoint ----

/** The fake other deck serves bcCam.camera 1.2 too, at namespace ns. */
static FakeContract otherCamera;

static void otherServesTheCamera(const char *ns, uint8_t flags) {
  otherCamera = cameraContract;
  otherCamera.ns = ns;
  otherCamera.flags = flags;
  other.contracts[0] = otherCamera;
  other.contractCount = 1u;
}

/** The default script of bcCam.camera 1.0, for every endpoint. */
static Buffer everyCameraId(void) {
  Buffer id = {.length = 0};
  everyScriptId(&id, "bcCam.camera", 1u, 0u, "");
  return id;
}

void testEveryTargetIsListedBeforeTheOthers(void) {
  const Buffer steps = relativeSteps();
  const Buffer every = everyCameraId();
  const Buffer one = cameraSettingsId();
  writeScript(every.bytes, every.length, &steps);
  assertOk();
  writeScript(one.bytes, one.length, &steps);
  assertOk();
  writeScript(camDefault, sizeof(camDefault), &steps);
  assertOk();
  assertRead(every.bytes, every.length, &steps);

  request(APISERVICE_KIND_CMD, "storage.list", -1, NULL, 0u);
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  // Each entry is its script_id and 6 bytes: every, then one, then endpoint.
  size_t at = 0u;
  TEST_ASSERT_EQUAL_HEX8_ARRAY(every.bytes, &data[at], every.length);
  at += every.length + 6u;
  TEST_ASSERT_EQUAL_HEX8_ARRAY(one.bytes, &data[at], one.length);
  at += one.length + 6u;
  TEST_ASSERT_EQUAL_HEX8_ARRAY(camDefault, &data[at], sizeof(camDefault));
  TEST_ASSERT_EQUAL_UINT(at + sizeof(camDefault) + 6u, length);
}

void testOneTargetIsRefusedWhileSeveralServeIt(void) {
  otherServesTheCamera("cam", 0u);
  const Buffer steps = relativeSteps();
  const Buffer one = cameraSettingsId();
  writeScript(one.bytes, one.length, &steps);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "target ambiguous");
  beginWriteRaw(one.bytes, one.length, steps.length);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "target ambiguous");
  // For every endpoint, it is fine.
  const Buffer every = everyCameraId();
  writeScript(every.bytes, every.length, &steps);
  assertOk();
  // And once the other deck is gone, so is the one target.
  other.ready = false;
  writeScript(one.bytes, one.length, &steps);
  assertOk();
}

void testOneTargetIsNotReplayedWhenBothComeUpTogether(void) {
  const Buffer steps = relativeSteps();
  const Buffer one = cameraSettingsId();
  writeScript(one.bytes, one.length, &steps);
  assertOk();
  otherServesTheCamera("cam", 0u);
  boot();
  lineCount = 0u;
  apiserviceStorageSetPrintHookForTest(capture);

  poll();
  TEST_ASSERT_EQUAL_UINT(0u, cam.submits);
  TEST_ASSERT_EQUAL_UINT(0u, other.submits);
  results(one.bytes, one.length);
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record ambiguous[] = {{0, 0xff, ENOTUNIQ, 0}};
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, one.bytes, one.length, ambiguous, 1u), length);
  // Once for each deck that came up.
  TEST_ASSERT_EQUAL_UINT(2u, lineCount);
  TEST_ASSERT_EQUAL_STRING("bcCam.camera 1.0 \"settings\": served by several endpoints, not run\n",
                           lines[0]);
}

void testOneTargetSkipsASecondDeckThatComesUpLater(void) {
  const Buffer steps = relativeSteps();
  const Buffer one = cameraSettingsId();
  writeScript(one.bytes, one.length, &steps);
  assertOk();
  poll();
  TEST_ASSERT_EQUAL_UINT(1u, cam.submits);

  // A second deck with the contract comes up: it does not get the script.
  otherServesTheCamera("cam", 0u);
  other.ready = false;
  poll();
  other.ready = true;
  poll();
  TEST_ASSERT_EQUAL_UINT(1u, cam.submits);
  TEST_ASSERT_EQUAL_UINT(0u, other.submits);
}

void testRunOfOneTargetWhileSeveralServeSendsNothing(void) {
  const Buffer steps = relativeSteps();
  const Buffer one = cameraSettingsId();
  writeScript(one.bytes, one.length, &steps);
  assertOk();
  otherServesTheCamera("cam", 0u);

  runScript(one.bytes, one.length);
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record ambiguous[] = {{0, 0xff, ENOTUNIQ, 0}};
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, one.bytes, one.length, ambiguous, 1u), length);
  TEST_ASSERT_EQUAL_UINT(0u, cam.submits);
  TEST_ASSERT_EQUAL_UINT(0u, other.submits);
}

void testEveryTargetReplaysToEachEndpointUnderItsNamespace(void) {
  otherServesTheCamera("cam", 0u);
  const Buffer steps = relativeSteps();
  const Buffer every = everyCameraId();
  writeScript(every.bytes, every.length, &steps);
  assertOk();

  poll();
  TEST_ASSERT_EQUAL_UINT(1u, cam.submits);
  assertSentU8(&cam, 0u, "camera.auto_exposure_target", 120u);
  TEST_ASSERT_EQUAL_UINT(1u, other.submits);
  assertSentU8(&other, 0u, "cam.auto_exposure_target", 120u);
}

void testEveryTargetStepMustFitEachEndpoint(void) {
  otherServesTheCamera("cam", 0u);
  // SET x u8 is 7 bytes: 14 under "camera.", 11 under "cam.".
  Buffer steps = {.length = 0};
  setStepU8(&steps, "x", 0, 1u);
  const Buffer every = everyCameraId();
  otherEndpoint.maxRequest = 10u;
  writeScript(every.bytes, every.length, &steps);
  assertError(APISERVICE_ERROR_INVALID_VALUE, "step too large for target");
  otherEndpoint.maxRequest = 11u;
  writeScript(every.bytes, every.length, &steps);
  assertOk();
}

void testEveryTargetNeedsATrustedLinkWhenAnyEndpointProtectsTheContract(void) {
  otherServesTheCamera("cam", APISERVICE_CONTRACT_TRUSTED_WRITE);
  const Buffer steps = relativeSteps();
  const Buffer every = everyCameraId();
  requestTrusted = false;
  writeScript(every.bytes, every.length, &steps);
  assertError(APISERVICE_ERROR_ACCESS_DENIED, "trusted link required for a step");
  requestTrusted = true;
  writeScript(every.bytes, every.length, &steps);
  assertOk();
}

void testRunOfEveryTargetKeepsTheFirstFailure(void) {
  otherServesTheCamera("cam", 0u);
  const Buffer steps = relativeSteps();
  const Buffer every = everyCameraId();
  writeScript(every.bytes, every.length, &steps);
  assertOk();

  // The Camera Deck, first by catalog ID, fails; the other deck takes it.
  cam.errorOnCall = 1u;
  cam.errorCode = APISERVICE_ERROR_INVALID_VALUE;
  runScript(every.bytes, every.length);
  TEST_ASSERT_EQUAL_UINT(1u, cam.submits);
  TEST_ASSERT_EQUAL_UINT(1u, other.submits);
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record camFailed[] = {{0, camEndpoint.id, 0, APISERVICE_ERROR_INVALID_VALUE}};
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, every.bytes, every.length, camFailed, 1u), length);

  // Both take it: the results are the last run's.
  runScript(every.bytes, every.length);
  data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record otherOk[] = {{0, otherEndpoint.id, 0, 0}};
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, every.bytes, every.length, otherOk, 1u), length);
}

void testEveryTargetSessionEndsWhenAnotherEndpointStartsServing(void) {
  Buffer steps = {.length = 0};
  fillSteps(&steps, 500u);
  const Buffer every = everyCameraId();
  const uint8_t token = beginWrite(every.bytes, every.length, steps.length);
  writeChunk(token, 0u, steps.bytes, chunkAt(&steps, 0u));
  assertOk();

  // A second deck with the contract comes up: the next chunk was not checked
  // against it.
  otherServesTheCamera("cam", 0u);
  const size_t at = chunkAt(&steps, 0u);
  writeChunk(token, at, &steps.bytes[at], chunkAt(&steps, at));
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "target not online");
  writeCommit(token, crc32CalculateBuffer(steps.bytes, steps.length));
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "no write session");
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());
}

void testRunOfEveryTargetKeepsAFailureOnALaterEndpoint(void) {
  otherServesTheCamera("cam", 0u);
  const Buffer steps = relativeSteps();
  const Buffer every = everyCameraId();
  writeScript(every.bytes, every.length, &steps);
  assertOk();

  // The Camera Deck, first by catalog ID, takes it; the other deck fails.
  other.errorOnCall = 1u;
  other.errorCode = APISERVICE_ERROR_INVALID_VALUE;
  runScript(every.bytes, every.length);
  TEST_ASSERT_EQUAL_UINT(1u, cam.submits);
  TEST_ASSERT_EQUAL_UINT(1u, other.submits);
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record otherFailed[] = {{0, otherEndpoint.id, 0, APISERVICE_ERROR_INVALID_VALUE}};
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, every.bytes, every.length, otherFailed, 1u), length);
}

/** A script for one endpoint, large enough for a session of several chunks. */
static uint8_t beginOneTargetSession(Buffer *steps) {
  fillSteps(steps, 500u);
  const Buffer one = cameraSettingsId();
  const uint8_t token = beginWrite(one.bytes, one.length, steps->length);
  writeChunk(token, 0u, steps->bytes, chunkAt(steps, 0u));
  assertOk();
  return token;
}

void testOneTargetSessionChunkIsAmbiguousWhenASecondDeckServesIt(void) {
  Buffer steps = {.length = 0};
  const uint8_t token = beginOneTargetSession(&steps);

  otherServesTheCamera("cam", 0u);
  const size_t at = chunkAt(&steps, 0u);
  writeChunk(token, at, &steps.bytes[at], chunkAt(&steps, at));
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "target ambiguous");
  writeCommit(token, crc32CalculateBuffer(steps.bytes, steps.length));
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "no write session");
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());
}

void testOneTargetSessionCommitIsAmbiguousWhenASecondDeckServesIt(void) {
  Buffer steps = {.length = 0};
  const uint8_t token = beginOneTargetSession(&steps);
  size_t at = chunkAt(&steps, 0u);
  while (at < steps.length) {
    const size_t length = chunkAt(&steps, at);
    writeChunk(token, at, &steps.bytes[at], length);
    assertOk();
    at += length;
  }

  otherServesTheCamera("cam", 0u);
  writeCommit(token, crc32CalculateBuffer(steps.bytes, steps.length));
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "target ambiguous");
  TEST_ASSERT_EQUAL_UINT8(0u, getCount());
}

void testMajorZeroContractNeedsTheExactMinor(void) {
  // The fake Camera Deck serves wifi 0.1.
  const Buffer steps = relativeSteps();
  Buffer older = {.length = 0};
  contractScriptId(&older, "wifi", 0u, 0u, "");
  writeScript(older.bytes, older.length, &steps);
  assertError(APISERVICE_ERROR_COMMAND_REJECTED, "target not online");

  Buffer exact = {.length = 0};
  contractScriptId(&exact, "wifi", 0u, 1u, "");
  writeScript(exact.bytes, exact.length, &steps);
  assertOk();
  runScript(exact.bytes, exact.length);
  TEST_ASSERT_EQUAL_UINT(1u, cam.submits);
  assertSentU8(&cam, 0u, "wifi.auto_exposure_target", 120u);

  // A deck at wifi 0.2 does not serve it.
  cam.contracts[1].minor = 2u;
  runScript(exact.bytes, exact.length);
  size_t length;
  const uint8_t *data = valueData(APISERVICE_TYPE_BYTES, &length);
  const Record notFound[] = {{0, 0xff, ENOENT, 0}};
  TEST_ASSERT_EQUAL_UINT(assertGroup(data, exact.bytes, exact.length, notFound, 1u), length);
  TEST_ASSERT_EQUAL_UINT(1u, cam.submits);
}

void testReplayRunsEveryThenOneByVersionThenEndpointScripts(void) {
  Buffer endpointSteps = {.length = 0};
  setStepU8(&endpointSteps, "camera.d", 0, 4u);
  Buffer newerSteps = {.length = 0};
  setStepU8(&newerSteps, "c", 0, 3u);
  Buffer oneSteps = {.length = 0};
  setStepU8(&oneSteps, "b", 0, 2u);
  Buffer everySteps = {.length = 0};
  setStepU8(&everySteps, "a", 0, 1u);
  Buffer newer = {.length = 0};
  contractScriptId(&newer, "bcCam.camera", 1u, 1u, "");
  const Buffer one = cameraSettingsId();
  const Buffer every = everyCameraId();
  // Written in the reverse of the replay order.
  writeScript(camDefault, sizeof(camDefault), &endpointSteps);
  assertOk();
  writeScript(newer.bytes, newer.length, &newerSteps);
  assertOk();
  writeScript(one.bytes, one.length, &oneSteps);
  assertOk();
  writeScript(every.bytes, every.length, &everySteps);
  assertOk();
  boot();

  poll();
  // Every, then one: 1.0 "settings" before 1.1 "", by version first; then the
  // endpoint's own script.
  TEST_ASSERT_EQUAL_UINT(4u, cam.submits);
  assertSentU8(&cam, 0u, "camera.a", 1u);
  assertSentU8(&cam, 1u, "camera.b", 2u);
  assertSentU8(&cam, 2u, "camera.c", 3u);
  assertSentU8(&cam, 3u, "camera.d", 4u);
}

void testConsoleLineNamesAnEveryTarget(void) {
  lineCount = 0u;
  apiserviceStorageSetPrintHookForTest(capture);
  const Buffer every = everyCameraId();
  const Buffer steps = relativeSteps();
  writeScript(every.bytes, every.length, &steps);
  runScript(every.bytes, every.length);
  TEST_ASSERT_EQUAL_UINT(1u, lineCount);
  TEST_ASSERT_EQUAL_STRING("bcCam.camera 1.0 every \"\": 1 step OK\n", lines[0]);
}

void testEveryTargetsAreKeptAtBoot(void) {
  const Buffer every = everyCameraId();
  const Buffer steps = relativeSteps();
  writeScript(every.bytes, every.length, &steps);
  assertOk();
  boot();
  TEST_ASSERT_EQUAL_UINT8(1u, getCount());
  assertRead(every.bytes, every.length, &steps);
}
