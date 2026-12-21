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
 * apiservice_storage.c - API storage: stored API Service scripts, replayed
 * to an endpoint each time it comes up.
 *
 * Each script lives in a slot, stored under the key "aps/<n>" as one blob,
 * [script_id, steps], written with the streamed store: storageStreamBegin(),
 * storageStreamWrite() and storageStreamCommit(). A one-shot storage.write
 * writes the whole blob at once; a write session writes it a chunk at a
 * time. Either way the old script stays live until the commit, and a failed
 * write keeps it. The store treats a commit as atomic; making kve power-safe
 * is not its job.
 *
 * The index of the scripts stays in RAM; the steps are read from the storage
 * when needed, a window at a time, so no buffer holds a whole script.
 * Buffers that held steps are cleared after use, as steps may carry secret
 * values.
 */

#include "apiservice_storage.h"

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "FreeRTOS.h"
#include "autoconf.h"
#include "task.h"

#include "apiservice.h"
#include "apiservice_local.h"
#include "apiservice_protocol.h"
#include "crc32.h"
#include "storage.h"

#define DEBUG_MODULE "APISTORE"
#include "debug.h"

#ifdef UNIT_TEST_MODE
#include <stdarg.h>
#include <stdio.h>
#else
#include "semphr.h"
#endif

#ifndef CONFIG_APISERVICE_STORAGE_MAX_SCRIPT
#define CONFIG_APISERVICE_STORAGE_MAX_SCRIPT 1024
#endif
#ifndef CONFIG_APISERVICE_STORAGE_MAX_STEPS
#define CONFIG_APISERVICE_STORAGE_MAX_STEPS 40
#endif
#ifndef CONFIG_APISERVICE_STORAGE_BYTES
#define CONFIG_APISERVICE_STORAGE_BYTES 2048
#endif
#ifndef CONFIG_APISERVICE_STORAGE_MAX_SCRIPTS
#define CONFIG_APISERVICE_STORAGE_MAX_SCRIPTS 8
#endif
#ifndef CONFIG_APISERVICE_STORAGE_POLL_MS
#define CONFIG_APISERVICE_STORAGE_POLL_MS 100
#endif
#ifndef CONFIG_APISERVICE_STORAGE_BUSY_RETRY_MS
#define CONFIG_APISERVICE_STORAGE_BUSY_RETRY_MS 100
#endif
#ifndef CONFIG_APISERVICE_STORAGE_BUSY_TIMEOUT_MS
#define CONFIG_APISERVICE_STORAGE_BUSY_TIMEOUT_MS 3000
#endif
#ifndef CONFIG_APISERVICE_STORAGE_WRITE_TIMEOUT_MS
#define CONFIG_APISERVICE_STORAGE_WRITE_TIMEOUT_MS 10000
#endif

#define MAX_SCRIPT CONFIG_APISERVICE_STORAGE_MAX_SCRIPT
#define MAX_STEPS CONFIG_APISERVICE_STORAGE_MAX_STEPS
#define BUDGET CONFIG_APISERVICE_STORAGE_BYTES
#define MAX_SCRIPTS CONFIG_APISERVICE_STORAGE_MAX_SCRIPTS

/**
 * The providers time their requests out themselves (the Camera Deck after
 * 1 s). This only stops a run from hanging on a provider that never
 * completes.
 */
#define STEP_GUARD_MS 5000u

/**
 * BUSY means transient: the same request, sent again unchanged, will
 * succeed. A step answered BUSY is sent again every BUSY_RETRY_MS until it
 * gets another answer; no send goes later than BUSY_TIMEOUT_MS after its
 * first one. An endpoint such as the Camera Deck can then answer BUSY for a path
 * whose hardware is not up yet, right after its link comes up.
 */
#define BUSY_RETRY_MS CONFIG_APISERVICE_STORAGE_BUSY_RETRY_MS
#define BUSY_TIMEOUT_MS CONFIG_APISERVICE_STORAGE_BUSY_TIMEOUT_MS

#define CONTRACT_MAJOR 0u
#define CONTRACT_MINOR 3u

/**
 * A write session not used for this long is aborted. Time the store spends
 * running scripts does not count: see touchSession().
 */
#define WRITE_TIMEOUT_MS CONFIG_APISERVICE_STORAGE_WRITE_TIMEOUT_MS

/**
 * script_id, by target:
 *   endpoint:          [0x00, path_len, path, name_len, name]
 *   contract, one:     [0x01, id_len, contract_id, major, minor, name_len, name]
 *   contract, every:   [0x02, id_len, contract_id, major, minor, name_len, name]
 * A contract target for one endpoint runs only while a single endpoint
 * serves the contract; one for every endpoint runs on each of them.
 */
#define TARGET_ENDPOINT 0x00u
#define TARGET_CONTRACT_ONE 0x01u
#define TARGET_CONTRACT_EVERY 0x02u

/*
 * The step status of a script for one endpoint while several serve its
 * contract. newlib's value, which is the wire value; a host build may lack it.
 */
#ifndef ENOTUNIQ
#define ENOTUNIQ 80
#endif
#define NAME_MAX_LENGTH 40u
#define ENDPOINT_ID_MAX (3u + APISERVICE_ENDPOINT_PATH_MAX_LENGTH + NAME_MAX_LENGTH)
#define CONTRACT_ID_MAX (5u + APISERVICE_CONTRACT_ID_MAX_LENGTH + NAME_MAX_LENGTH)
#define SCRIPT_ID_MAX (ENDPOINT_ID_MAX > CONTRACT_ID_MAX ? ENDPOINT_ID_MAX : CONTRACT_ID_MAX)
/** Shortest script_id: a 1-byte path and the empty name. */
#define SCRIPT_ID_MIN 4u
/**
 * A storage.write request around its [script_id, steps]: kind, request_id,
 * path_len, "storage.write", TLV type and len.
 */
#define WRITE_OVERHEAD (3u + 13u + APISERVICE_TLV_HEADER)
/** The largest step a storage.write can carry, its len byte included. */
#define WRITE_STEP_MAX (APISERVICE_LOCAL_MAX_MESSAGE - WRITE_OVERHEAD - SCRIPT_ID_MIN)
/**
 * A storage.write_chunk request around its steps: kind, request_id,
 * path_len, "storage.write_chunk", TLV type and len, session u8, offset u16.
 */
#define CHUNK_OVERHEAD (3u + 19u + APISERVICE_TLV_HEADER + 3u)

/** Bytes of a step before its path: len, kind, flags, path_len. */
#define STEP_HEADER 4u
#define STEP_FLAG_SECRET 0x01u

#define CRC_SIZE 4u
#define BLOB_MAX (SCRIPT_ID_MAX + MAX_SCRIPT)
/** Holds the largest step, its len byte included, and the largest script_id. */
#define WINDOW_SIZE 256u
/** kve's item header: full_length u16, key_length u8. The key follows it. */
#define KVE_ITEM_HEADER 3u

/** storage.list record after the script_id: crc u32, size u16. */
#define LIST_RECORD_TAIL 6u
/** results record: step, endpoint_id, status, api_error. */
#define RESULT_RECORD 4u
#define ENDPOINT_NONE 0xffu

/** Room for the data of a VALUE response: kind, request_id, type, len before it. */
#define RESPONSE_DATA_MAX (APISERVICE_LOCAL_MAX_MESSAGE - 4u)

/**
 * A paged storage.read answers at least one step: the largest step that a
 * storage.write or a storage.write_chunk can carry fits a page. The CRTP
 * bridge carries the same messages: Kconfig keeps its
 * CRTP_APISERVICE_MAX_MESSAGE at 256 bytes or more when API storage is built.
 */
_Static_assert(CRC_SIZE + WRITE_STEP_MAX <= RESPONSE_DATA_MAX, "a step must fit a read page");
_Static_assert(CHUNK_OVERHEAD >= WRITE_OVERHEAD + SCRIPT_ID_MIN,
               "a chunk carries no larger step than a storage.write");
/** storage.results answers one script's results whole. */
_Static_assert(SCRIPT_ID_MAX + 1u + MAX_STEPS * RESULT_RECORD <= RESPONSE_DATA_MAX,
               "a results group must fit a response");
_Static_assert(MAX_STEPS <= UINT8_MAX, "step indexes are u8");
_Static_assert(MAX_SCRIPT <= BUDGET, "a script of MAX_SCRIPT bytes must fit the budget");
_Static_assert(SCRIPT_ID_MAX <= WINDOW_SIZE && UINT8_MAX + 1u <= WINDOW_SIZE,
               "the window holds a script_id and a step");

#define KEY_PREFIX "aps/"
/** "aps/<n>", n up to two digits, and its terminator. */
#define KEY_LENGTH 7u

#ifdef UNIT_TEST_MODE
#define STORAGE_PRINT storagePrint
#else
#define STORAGE_PRINT DEBUG_PRINT
#endif

typedef struct {
  const uint8_t *bytes;
  uint8_t length;               ///< Of the whole script_id.
  uint8_t type;                 ///< TARGET_*.
  bool isContract;              ///< A contract target, not an endpoint target.
  bool every;                   ///< A contract target for every endpoint.
  /** The endpoint path, or for a contract target the contract ID. */
  const uint8_t *path;
  uint8_t pathLength;
  uint8_t major;                ///< Contract targets only.
  uint8_t minor;                ///< Contract targets only.
  const uint8_t *name;
  uint8_t nameLength;
} scriptId_t;

/**
 * Where a script's steps go: the endpoint, and for a contract target the
 * namespace the endpoint mounts the contract at, which goes before each step's
 * path, and the contract's flags.
 */
typedef struct {
  ApiserviceEndpoint *endpoint;
  /** No endpoint: a script for one endpoint while several serve the contract. */
  bool ambiguous;
  bool isContract;
  uint8_t ns[APISERVICE_CONTRACT_NAMESPACE_MAX_LENGTH];
  uint8_t nsLength;
  uint8_t flags;
} target_t;

/** Bytes the namespace and its '.' add before each step's path. */
static size_t prefixLength(const target_t *target)
{
  return target->isContract ? (size_t)target->nsLength + 1u : 0u;
}

typedef struct {
  bool used;
  uint8_t idLength;
  uint8_t id[SCRIPT_ID_MAX];
  uint16_t stepsLength;         ///< Of the stored steps.
  uint8_t stepCount;
  /**
   * CRC-32 and size of the steps as storage.read returns them, secret values
   * masked: a CRC of the stored steps would leak short secrets.
   */
  uint32_t publishedCrc;
  uint16_t publishedLength;
  /** Bytes of the blob under the slot's key; 0 when there is none. */
  uint16_t blobSize;

  /** Results of the last run since boot; resultCount 0 when never run. */
  uint8_t resultCount;
  uint8_t resultEndpoint;
  uint8_t resultStatus[MAX_STEPS];
  uint8_t resultError[MAX_STEPS];
} slot_t;

typedef enum {
  STEP_IDLE = 0,
  STEP_WAITING,
  STEP_DONE,
  STEP_ABANDONED,   ///< Timed out; still owned by the router until it completes.
} stepState_t;

static slot_t slots[MAX_SCRIPTS];
/** One bit per endpoint ID: ready at the last poll. */
static uint32_t wasReady[(APISERVICE_ENDPOINT_MAX + 31u) / 32u];

/** Part of a blob, read from the storage. */
static uint8_t window[WINDOW_SIZE];

/** The write session, at most one; token 0 when there is none. */
typedef struct {
  uint8_t token;
  slot_t *slot;
  uint32_t targets;             ///< targetsFingerprint() at write_begin.
  uint8_t idLength;
  uint8_t id[SCRIPT_ID_MAX];
  uint16_t size;                ///< Of the steps, as write_begin declared it.
  uint16_t received;            ///< Bytes of steps written so far.
  uint8_t stepCount;
  uint16_t publishedLength;
  crc32Context_t publishedCrc;  ///< Of the steps as storage.read returns them.
  crc32Context_t rawCrc;        ///< Of the steps as received.
  uint32_t lastActivityMs;
} session_t;

static session_t session;
static uint8_t lastToken;

/** The step in flight. Its state is shared with the provider's task. */
static ApiserviceRequest stepRequest;
static uint8_t stepMessage[APISERVICE_LOCAL_MAX_MESSAGE];
static uint8_t stepResponse[APISERVICE_LOCAL_MAX_MESSAGE];
static stepState_t stepState;
static int stepStatus;
static size_t stepLength;

#ifdef UNIT_TEST_MODE
static void (*waitHook)(void);
/** The test clock: only the busy retry delays move it. */
static uint32_t testNowMs;
static void (*printHook)(const char *line);

/** Format the console line where a test can see it. */
static void storagePrint(const char *format, ...)
{
  // The longest line: a 27-byte path, a 40-byte name, a 47-byte step path.
  char line[192];
  va_list arguments;
  va_start(arguments, format);
  vsnprintf(line, sizeof(line), format, arguments);
  va_end(arguments);
  printf("%s: %s", DEBUG_MODULE, line);
  if (printHook != NULL) {
    printHook(line);
  }
}
#else
static SemaphoreHandle_t stepDone;
static StaticSemaphore_t stepDoneBuffer;
#endif

static void wipeWindow(void)
{
  memset(window, 0, sizeof(window));
}

// ---- Encodings ----

static void putU16(uint8_t *at, uint16_t value)
{
  at[0] = (uint8_t)value;
  at[1] = (uint8_t)(value >> 8);
}

static void putU32(uint8_t *at, uint32_t value)
{
  for (int i = 0; i < 4; i++) {
    at[i] = (uint8_t)(value >> (8 * i));
  }
}

static bool nameCharIsValid(uint8_t c)
{
  return (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '.';
}

/** Paths are printed on the console: printable ASCII only. */
static bool isPrintable(const uint8_t *bytes, size_t length)
{
  for (size_t i = 0u; i < length; i++) {
    if (bytes[i] < 0x20u || bytes[i] > 0x7eu) {
      return false;
    }
  }
  return true;
}

/**
 * Parse the script_id at the start of data.
 * @return its length, or 0 with *detail set when it is not valid.
 */
static size_t parseScriptId(const uint8_t *data, size_t length, scriptId_t *id,
                            const char **detail)
{
  if (length < 1u) {
    *detail = "missing script_id";
    return 0u;
  }
  const bool isContract = data[0] == TARGET_CONTRACT_ONE || data[0] == TARGET_CONTRACT_EVERY;
  if (data[0] != TARGET_ENDPOINT && !isContract) {
    *detail = "unknown target type";
    return 0u;
  }
  // A contract target has its version after the contract ID.
  const size_t versionLength = isContract ? 2u : 0u;
  const size_t maxLength = isContract ? APISERVICE_CONTRACT_ID_MAX_LENGTH
                                      : APISERVICE_ENDPOINT_PATH_MAX_LENGTH;
  if (length < 2u || data[1] < 1u || data[1] > maxLength ||
      length < 3u + (size_t)data[1] + versionLength || !isPrintable(&data[2], data[1])) {
    *detail = isContract ? "bad contract id" : "bad target path";
    return 0u;
  }
  const uint8_t pathLength = data[1];
  const size_t nameAt = 2u + pathLength + versionLength;
  const uint8_t nameLength = data[nameAt];
  if (nameLength > NAME_MAX_LENGTH || length < nameAt + 1u + nameLength) {
    *detail = "bad script name";
    return 0u;
  }
  for (uint8_t i = 0u; i < nameLength; i++) {
    if (!nameCharIsValid(data[nameAt + 1u + i])) {
      *detail = "bad script name";
      return 0u;
    }
  }
  id->bytes = data;
  id->length = (uint8_t)(nameAt + 1u + nameLength);
  id->type = data[0];
  id->isContract = isContract;
  id->every = data[0] == TARGET_CONTRACT_EVERY;
  id->path = &data[2];
  id->pathLength = pathLength;
  id->major = isContract ? data[2u + pathLength] : 0u;
  id->minor = isContract ? data[3u + pathLength] : 0u;
  id->name = &data[nameAt + 1u];
  id->nameLength = nameLength;
  return id->length;
}

/** Parse a whole argument that is exactly one script_id. */
static bool parseScriptIdOnly(const uint8_t *data, size_t length, scriptId_t *id,
                              const char **detail)
{
  const size_t used = parseScriptId(data, length, id, detail);
  if (used == 0u) {
    return false;
  }
  if (used != length) {
    *detail = "trailing bytes after script_id";
    return false;
  }
  return true;
}

/** A step: [len, kind, flags, path_len, path, TLV?]. */
typedef struct {
  const uint8_t *request;       ///< From kind on: an API Service request.
  uint8_t requestLength;
  uint8_t kind;
  uint8_t flags;
  const uint8_t *path;
  uint8_t pathLength;
  bool hasValue;
} step_t;

/**
 * Parse the step at offset *at and move past it. Only the framing of the
 * value is checked: known fixed-size types must have their length, other
 * types are opaque. The endpoint validates the values.
 * @return false with *detail set when it is not valid.
 */
static bool parseStep(const uint8_t *steps, size_t length, size_t *at, step_t *step,
                      const char **detail)
{
  const size_t start = *at;
  const size_t stepLength = steps[start];
  if (start + 1u + stepLength > length || stepLength < STEP_HEADER - 1u) {
    *detail = "truncated step";
    return false;
  }
  const uint8_t *request = &steps[start + 1u];
  step->request = request;
  step->requestLength = (uint8_t)stepLength;
  step->kind = request[0];
  step->flags = request[1];
  step->pathLength = request[2];
  step->path = &request[3];
  if (step->kind != APISERVICE_KIND_SET && step->kind != APISERVICE_KIND_CMD) {
    *detail = "step kind must be SET or CMD";
    return false;
  }
  if ((step->flags & (uint8_t)~STEP_FLAG_SECRET) != 0u) {
    *detail = "unknown step flags";
    return false;
  }
  if (step->pathLength < 1u || 3u + (size_t)step->pathLength > stepLength ||
      !isPrintable(step->path, step->pathLength)) {
    *detail = "bad step path";
    return false;
  }
  const size_t valueAt = 3u + step->pathLength;
  const size_t valueLength = stepLength - valueAt;
  step->hasValue = valueLength > 0u;
  if (!step->hasValue) {
    if (step->kind == APISERVICE_KIND_SET) {
      *detail = "SET step without value";
      return false;
    }
  } else {
    const uint8_t *value = &request[valueAt];
    if (valueLength < APISERVICE_TLV_HEADER ||
        APISERVICE_TLV_HEADER + (size_t)value[1] != valueLength) {
      *detail = "step value does not fit the step";
      return false;
    }
    const int fixed = apiserviceValueFixedLength(value[0]);
    if (fixed >= 0 && fixed != value[1]) {
      *detail = "bad step value length";
      return false;
    }
  }
  *at = start + 1u + stepLength;
  return true;
}

/**
 * Check all the steps, which must not take the count over MAX_STEPS.
 * @return the step count, or 0 with *detail set.
 */
static uint8_t checkSteps(const uint8_t *steps, size_t length, uint8_t count,
                          const char **detail)
{
  if (length == 0u) {
    *detail = "no steps";
    return 0u;
  }
  size_t at = 0u;
  while (at < length) {
    step_t step;
    if (!parseStep(steps, length, &at, &step, detail)) {
      return 0u;
    }
    if (count >= MAX_STEPS) {
      *detail = "too many steps";
      return 0u;
    }
    count++;
  }
  return count;
}

static bool isMasked(const step_t *step)
{
  return (step->flags & STEP_FLAG_SECRET) != 0u && step->hasValue;
}

/**
 * Write a step as storage.read returns it: a secret value becomes a null
 * TLV, and len is fixed to match.
 * @return the bytes written.
 */
static size_t publishStep(const uint8_t *raw, const step_t *step, uint8_t *out)
{
  if (!isMasked(step)) {
    memcpy(out, raw, 1u + step->requestLength);
    return 1u + step->requestLength;
  }
  const size_t keep = 3u + step->pathLength;
  out[0] = (uint8_t)(keep + APISERVICE_TLV_HEADER);
  memcpy(&out[1], step->request, keep);
  out[1u + keep] = APISERVICE_TYPE_NULL;
  out[2u + keep] = 0u;
  return 1u + keep + APISERVICE_TLV_HEADER;
}

/** Size of a step as publishStep() writes it. */
static size_t publishedSize(const step_t *step)
{
  return isMasked(step) ? 1u + 3u + step->pathLength + APISERVICE_TLV_HEADER
                        : 1u + step->requestLength;
}

/**
 * Add a step, raw from its len byte, to the CRC-32 of the steps as
 * publishStep() writes them. @return its published size.
 */
static size_t publishedUpdate(crc32Context_t *context, const uint8_t *raw, const step_t *step)
{
  static const uint8_t nullValue[APISERVICE_TLV_HEADER] = {APISERVICE_TYPE_NULL, 0u};
  if (isMasked(step)) {
    const size_t keep = 3u + step->pathLength;
    const uint8_t len = (uint8_t)(keep + APISERVICE_TLV_HEADER);
    crc32Update(context, &len, 1u);
    crc32Update(context, step->request, keep);
    crc32Update(context, nullValue, sizeof(nullValue));
  } else {
    crc32Update(context, raw, 1u + step->requestLength);
  }
  return publishedSize(step);
}

/** CRC-32 and size of the steps as publishStep() writes them. */
static void publishedDigest(const uint8_t *steps, size_t length, uint32_t *crc,
                            uint16_t *size)
{
  crc32Context_t context;
  crc32ContextInit(&context);
  size_t total = 0u;
  size_t at = 0u;
  while (at < length) {
    const size_t start = at;
    step_t step;
    const char *detail;
    // Checked before: cannot fail.
    (void)parseStep(steps, length, &at, &step, &detail);
    total += publishedUpdate(&context, &steps[start], &step);
  }
  *crc = crc32Out(&context);
  *size = (uint16_t)total;
}

/** Replay order: endpoint path bytes, then the name; "" sorts first. */
static int compareBytes(const uint8_t *a, size_t aLength, const uint8_t *b, size_t bLength)
{
  const size_t common = aLength < bLength ? aLength : bLength;
  const int result = memcmp(a, b, common);
  if (result != 0) {
    return result;
  }
  return (aLength > bLength) - (aLength < bLength);
}

static void slotScriptId(const slot_t *slot, scriptId_t *id)
{
  const char *detail;
  (void)parseScriptId(slot->id, slot->idLength, id, &detail);
}

/**
 * The rank of a target type in replay order: the broadest scope first, so
 * that a narrower one can change what it set. Contract targets for every
 * endpoint, then for one endpoint, then endpoint targets.
 */
static uint8_t typeRank(uint8_t type)
{
  switch (type) {
  case TARGET_CONTRACT_EVERY:
    return 0u;
  case TARGET_CONTRACT_ONE:
    return 1u;
  default:
    return 2u;
  }
}

/**
 * Replay order: by target type (contract targets for every endpoint, then for
 * one endpoint, then endpoint targets); then the endpoint path or the
 * contract ID, the contract version, and the name.
 */
static int compareSlots(const slot_t *a, const slot_t *b)
{
  scriptId_t idA;
  scriptId_t idB;
  slotScriptId(a, &idA);
  slotScriptId(b, &idB);
  if (idA.type != idB.type) {
    return typeRank(idA.type) < typeRank(idB.type) ? -1 : 1;
  }
  const int byPath = compareBytes(idA.path, idA.pathLength, idB.path, idB.pathLength);
  if (byPath != 0) {
    return byPath;
  }
  if (idA.major != idB.major) {
    return idA.major < idB.major ? -1 : 1;
  }
  if (idA.minor != idB.minor) {
    return idA.minor < idB.minor ? -1 : 1;
  }
  return compareBytes(idA.name, idA.nameLength, idB.name, idB.nameLength);
}

/** The used slots in replay order. @return their count. */
static uint8_t sortedSlots(uint8_t *order)
{
  uint8_t count = 0u;
  for (uint8_t i = 0u; i < MAX_SCRIPTS; i++) {
    if (!slots[i].used) {
      continue;
    }
    uint8_t at = count++;
    while (at > 0u && compareSlots(&slots[order[at - 1u]], &slots[i]) > 0) {
      order[at] = order[at - 1u];
      at--;
    }
    order[at] = i;
  }
  return count;
}

static slot_t *findSlot(const scriptId_t *id)
{
  for (uint8_t i = 0u; i < MAX_SCRIPTS; i++) {
    if (slots[i].used && slots[i].idLength == id->length &&
        memcmp(slots[i].id, id->bytes, id->length) == 0) {
      return &slots[i];
    }
  }
  return NULL;
}

static uint8_t scriptCount(void)
{
  uint8_t count = 0u;
  for (uint8_t i = 0u; i < MAX_SCRIPTS; i++) {
    count = (uint8_t)(count + (slots[i].used ? 1u : 0u));
  }
  return count;
}

// ---- Budget ----

static size_t keyLength(const slot_t *slot)
{
  const unsigned index = (unsigned)(slot - slots);
  return strlen(KEY_PREFIX) + (index >= 10u ? 2u : 1u);
}

/** Bytes a blob of this size takes in kve, with its item header and key. */
static uint32_t blobCost(const slot_t *slot, size_t size)
{
  return size == 0u ? 0u : (uint32_t)(KVE_ITEM_HEADER + keyLength(slot) + size);
}

/**
 * Budget the scripts take. A write session counts with the size it
 * declared, in place of the script it replaces.
 */
static uint32_t usedBytes(void)
{
  uint32_t used = 0u;
  for (uint8_t i = 0u; i < MAX_SCRIPTS; i++) {
    if (session.token != 0u && session.slot == &slots[i]) {
      used += blobCost(&slots[i], (size_t)session.idLength + session.size);
    } else {
      used += blobCost(&slots[i], slots[i].blobSize);
    }
  }
  return used;
}

/** A slot for a new script: not used, and not taken by the write session. */
static slot_t *freeSlot(void)
{
  for (uint8_t i = 0u; i < MAX_SCRIPTS; i++) {
    if (!slots[i].used && !(session.token != 0u && session.slot == &slots[i])) {
      return &slots[i];
    }
  }
  return NULL;
}

// ---- Storage ----

/** The slot's key, "aps/<n>". */
static void makeKey(char *key, const slot_t *slot)
{
  const unsigned index = (unsigned)(slot - slots);
  size_t at = 0u;
  memcpy(key, KEY_PREFIX, strlen(KEY_PREFIX));
  at += strlen(KEY_PREFIX);
  if (index >= 10u) {
    key[at++] = (char)('0' + index / 10u);
  }
  key[at++] = (char)('0' + index % 10u);
  key[at] = '\0';
}

typedef struct {
  bool valid;
  uint16_t size;
  uint8_t idLength;
  uint8_t id[SCRIPT_ID_MAX];
  uint16_t stepsLength;
  uint8_t stepCount;
  uint32_t publishedCrc;
  uint16_t publishedLength;
} blobInfo_t;

/** A script for cf:stm32 would wait in the local task for the local task. */
static bool targetsLocalEndpoint(const scriptId_t *id)
{
  const size_t length = strlen(APISERVICE_LOCAL_ENDPOINT_PATH);
  // A contract target cannot reach cf:stm32: it cannot be found by contract.
  return !id->isContract && id->pathLength == length &&
         memcmp(id->path, APISERVICE_LOCAL_ENDPOINT_PATH, length) == 0;
}

/**
 * Reads a slot's blob through window, a step at a time. One fetch brings
 * every whole step that fits the window, so a script takes a few fetches,
 * each a walk of the kve table, not one per step.
 */
typedef struct {
  char key[KEY_LENGTH];
  size_t end;            ///< Size of the blob.
  size_t windowAt;       ///< Blob offset of window[0].
  size_t windowLength;
  size_t at;             ///< Blob offset of the next step.
} reader_t;

/** Fill the window from blob offset at. False when the storage has less. */
static bool fetchWindow(reader_t *reader, size_t at)
{
  const size_t left = reader->end - at;
  const size_t length = left < sizeof(window) ? left : sizeof(window);
  reader->windowAt = at;
  reader->windowLength = storageFetchAt(reader->key, at, window, length);
  return reader->windowLength == length;
}

/** Start reading a blob of size bytes: the window holds its start. */
static bool readerStart(reader_t *reader, const slot_t *slot, size_t size)
{
  makeKey(reader->key, slot);
  reader->end = size;
  reader->at = 0u;
  return fetchWindow(reader, 0u);
}

static bool readerDone(const reader_t *reader)
{
  return reader->at >= reader->end;
}

/**
 * Parse the next step. *raw is the step from its len byte, in the window:
 * valid until the next call.
 * @return false with *detail set when it cannot be read or does not parse.
 */
static bool readerNext(reader_t *reader, step_t *step, const uint8_t **raw,
                       const char **detail)
{
  size_t start = reader->at - reader->windowAt;
  if (start >= reader->windowLength || start + 1u + window[start] > reader->windowLength) {
    // Cut by the end of the window: fetch from it.
    if (!fetchWindow(reader, reader->at)) {
      *detail = "storage read failed";
      return false;
    }
    start = 0u;
  }
  size_t next = start;
  if (!parseStep(window, reader->windowLength, &next, step, detail)) {
    return false;
  }
  *raw = &window[start];
  reader->at += next - start;
  return true;
}

/** Read a slot's blob and check it. The caller wipes the window. */
static void readBlob(const slot_t *slot, blobInfo_t *info)
{
  char key[KEY_LENGTH];
  makeKey(key, slot);
  memset(info, 0, sizeof(*info));
  size_t size = 0u;
  if (!storageGetSize(key, &size)) {
    return;
  }
  info->size = size > UINT16_MAX ? UINT16_MAX : (uint16_t)size;
  reader_t reader;
  if (size > BLOB_MAX || !readerStart(&reader, slot, size)) {
    return;
  }
  scriptId_t id;
  const char *detail;
  const size_t idLength = parseScriptId(window, reader.windowLength, &id, &detail);
  if (idLength == 0u || idLength == size || size - idLength > MAX_SCRIPT ||
      targetsLocalEndpoint(&id)) {
    return;
  }
  memcpy(info->id, window, idLength);
  reader.at = idLength;
  crc32Context_t context;
  crc32ContextInit(&context);
  size_t published = 0u;
  uint8_t count = 0u;
  while (!readerDone(&reader)) {
    step_t step;
    const uint8_t *raw;
    if (count >= MAX_STEPS || !readerNext(&reader, &step, &raw, &detail)) {
      return;
    }
    published += publishedUpdate(&context, raw, &step);
    count++;
  }
  info->valid = true;
  info->idLength = (uint8_t)idLength;
  info->stepsLength = (uint16_t)(size - idLength);
  info->stepCount = count;
  info->publishedCrc = crc32Out(&context);
  info->publishedLength = (uint16_t)published;
}

static void clearResults(slot_t *slot)
{
  slot->resultCount = 0u;
}

/**
 * Rebuild a slot's index entry from its blob. The results are kept when the
 * slot still holds the same script.
 */
static void loadSlot(slot_t *slot)
{
  const bool hadScript = slot->used;
  const uint8_t oldIdLength = slot->idLength;
  uint8_t oldId[SCRIPT_ID_MAX];
  memcpy(oldId, slot->id, sizeof(oldId));

  blobInfo_t info;
  readBlob(slot, &info);
  slot->used = info.valid;
  slot->blobSize = info.size;
  if (info.valid) {
    slot->idLength = info.idLength;
    memcpy(slot->id, info.id, info.idLength);
    slot->stepsLength = info.stepsLength;
    slot->stepCount = info.stepCount;
    slot->publishedCrc = info.publishedCrc;
    slot->publishedLength = info.publishedLength;
  }
  wipeWindow();
  if (!info.valid || !hadScript || oldIdLength != slot->idLength ||
      memcmp(oldId, slot->id, slot->idLength) != 0) {
    clearResults(slot);
  }
}

/** Delete a key if it is there. True when it was. */
static bool deleteKey(const slot_t *slot)
{
  char key[KEY_LENGTH];
  makeKey(key, slot);
  return storageDelete(key);
}

/** Delete a slot's blob that the index cannot use, and say so once. */
static void dropBlob(slot_t *slot, const char *why)
{
  char key[KEY_LENGTH];
  makeKey(key, slot);
  if (storageDelete(key)) {
    slot->blobSize = 0u;
    DEBUG_PRINT("%s: %s, deleted\n", key, why);
  }
  slot->used = false;
}

/** "aps/<n>" keys with n >= MAX_SCRIPTS, left after MAX_SCRIPTS was lowered. */
#define ORPHAN_MAX 8u
static char orphans[ORPHAN_MAX][KEY_LENGTH];
static uint8_t orphanCount;

/** storageForeach() callback: it holds the storage lock, so only collect. */
static bool collectOrphan(const char *key, void *buffer, size_t length)
{
  (void)buffer;
  (void)length;
  const char *digits = &key[strlen(KEY_PREFIX)];
  const size_t count = strlen(digits);
  unsigned index = 0u;
  if (count < 1u || count > 2u) {
    return true;
  }
  for (size_t i = 0u; i < count; i++) {
    if (digits[i] < '0' || digits[i] > '9') {
      return true;
    }
    index = index * 10u + (unsigned)(digits[i] - '0');
  }
  if (index >= MAX_SCRIPTS && orphanCount < ORPHAN_MAX) {
    memcpy(orphans[orphanCount++], key, strlen(key) + 1u);
  }
  return true;
}

/**
 * Index every slot. A blob the store cannot use is deleted, so it does not
 * hold budget forever: one that does not parse or targets cf:stm32, a later
 * copy of a script_id already indexed, and a slot key beyond MAX_SCRIPTS.
 */
static void loadAll(void)
{
  for (uint8_t i = 0u; i < MAX_SCRIPTS; i++) {
    slot_t *slot = &slots[i];
    loadSlot(slot);
    if (!slot->used && slot->blobSize > 0u) {
      dropBlob(slot, "bad stored script");
      continue;
    }
    for (uint8_t j = 0u; j < i && slot->used; j++) {
      if (slots[j].used && slots[j].idLength == slot->idLength &&
          memcmp(slots[j].id, slot->id, slot->idLength) == 0) {
        dropBlob(slot, "duplicate script");
      }
    }
  }
  orphanCount = 0u;
  (void)storageForeach(KEY_PREFIX, collectOrphan);
  for (uint8_t i = 0u; i < orphanCount; i++) {
    if (storageDelete(orphans[i])) {
      DEBUG_PRINT("%s: beyond the script slots, deleted\n", orphans[i]);
    }
  }
}

/** storageFormatCount() when the index was last built. */
static uint32_t indexedFormatCount;

/** Build the index from the storage. */
static void loadIndex(void)
{
  // Before reading: a reformat during loadAll() is seen at the next check.
  indexedFormatCount = storageFormatCount();
  loadAll();
}

/**
 * A reformat (system.storageReformat) erased every script, in another task:
 * rebuild the index, which drops the scripts and their results. Called before
 * each use of the index.
 */
static void followReformat(void)
{
  if (storageFormatCount() != indexedFormatCount) {
    DEBUG_PRINT("storage reformatted, scripts gone\n");
    // The reformat took the session's pending blob too.
    memset(&session, 0, sizeof(session));
    loadIndex();
  }
}

/**
 * The write session is never ended by another request: a request that would
 * need it ended answers BUSY, and succeeds once the session ends by its
 * commit, its abort, an error answer to it, or the timeout.
 */
static uint8_t replySessionOpen(ApiserviceLocalReply *reply)
{
  return apiserviceLocalReplyError(reply, APISERVICE_ERROR_BUSY, "write session open");
}

/** End the write session, if any. abort drops its pending blob. */
static void endSession(bool abort)
{
  if (session.token == 0u) {
    return;
  }
  if (abort) {
    char key[KEY_LENGTH];
    makeKey(key, session.slot);
    (void)storageStreamAbort(key);
  }
  memset(&session, 0, sizeof(session));
}

/** True when the write session is for this script. */
static bool isSessionScript(const scriptId_t *id)
{
  return session.token != 0u && session.idLength == id->length &&
         memcmp(session.id, id->bytes, id->length) == 0;
}

/**
 * Check that a script's blob is still the script the index describes, then
 * start reading its steps: a script whose blob is corrupted sends nothing.
 * The caller wipes the window after use.
 * @return false when the blob is no longer valid or no longer that script.
 */
static bool startSteps(const slot_t *slot, reader_t *reader)
{
  blobInfo_t info;
  readBlob(slot, &info);
  if (!info.valid || info.idLength != slot->idLength ||
      memcmp(info.id, slot->id, slot->idLength) != 0 ||
      info.stepsLength != slot->stepsLength || info.stepCount != slot->stepCount ||
      info.publishedCrc != slot->publishedCrc ||
      info.publishedLength != slot->publishedLength) {
    return false;
  }
  if (!readerStart(reader, slot, info.size)) {
    return false;
  }
  reader->at = slot->idLength;
  return true;
}

static uint8_t replyNoRoom(ApiserviceLocalReply *reply)
{
  return apiserviceLocalReplyError(reply, APISERVICE_ERROR_COMMAND_REJECTED,
                                   "not enough room in persistent storage");
}

/** Store [script_id, steps], already whole and checked, replacing the slot's. */
static uint8_t storeScript(slot_t *slot, const scriptId_t *id, const uint8_t *data,
                           size_t length, uint8_t stepCount, ApiserviceLocalReply *reply)
{
  if (slot == NULL) {
    slot = freeSlot();
    if (slot == NULL) {
      return apiserviceLocalReplyError(reply, APISERVICE_ERROR_COMMAND_REJECTED,
                                       "storage full");
    }
  }
  if (usedBytes() - blobCost(slot, slot->blobSize) + blobCost(slot, length) > BUDGET) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_COMMAND_REJECTED,
                                     "storage full");
  }

  char key[KEY_LENGTH];
  makeKey(key, slot);
  if (!storageStreamBegin(key, length)) {
    return replyNoRoom(reply);
  }
  if (!storageStreamWrite(key, 0u, data, length) || !storageStreamCommit(key)) {
    (void)storageStreamAbort(key);
    // Read back what the storage holds.
    loadSlot(slot);
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INTERNAL_ERROR,
                                     "storage write failed");
  }

  const uint8_t *steps = &data[id->length];
  const size_t stepsLength = length - id->length;
  slot->used = true;
  slot->blobSize = (uint16_t)length;
  slot->idLength = id->length;
  memcpy(slot->id, id->bytes, id->length);
  slot->stepsLength = (uint16_t)stepsLength;
  slot->stepCount = stepCount;
  publishedDigest(steps, stepsLength, &slot->publishedCrc, &slot->publishedLength);
  // The results were for steps that are gone.
  clearResults(slot);
  return 0u;
}

static uint8_t deleteScript(slot_t *slot, ApiserviceLocalReply *reply)
{
  if (slot == NULL) {
    return 0u;
  }
  if (!deleteKey(slot)) {
    loadSlot(slot);
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INTERNAL_ERROR,
                                     "storage write failed");
  }
  slot->used = false;
  slot->blobSize = 0u;
  clearResults(slot);
  return 0u;
}

// ---- Runs ----

static void wipeStep(void);

static void onStepComplete(ApiserviceRequest *request, int status, size_t length)
{
  (void)request;
  bool wake = false;
  taskENTER_CRITICAL();
  if (stepState == STEP_WAITING) {
    stepStatus = status;
    stepLength = length;
    stepState = STEP_DONE;
    wake = true;
  }
  taskEXIT_CRITICAL();
  if (!wake) {
    // The late completion of a step that timed out: the request and its
    // buffers are free again, and may hold a secret value. The store does
    // not touch them until the state says so.
    wipeStep();
    taskENTER_CRITICAL();
    stepState = STEP_IDLE;
    taskEXIT_CRITICAL();
  }
#ifndef UNIT_TEST_MODE
  if (wake) {
    xSemaphoreGive(stepDone);
  }
#else
  (void)wake;
#endif
}

static void waitStep(void)
{
#ifdef UNIT_TEST_MODE
  if (waitHook != NULL) {
    waitHook();
  }
#else
  (void)xSemaphoreTake(stepDone, M2T(STEP_GUARD_MS));
#endif
}

static uint32_t nowMs(void)
{
#ifdef UNIT_TEST_MODE
  return testNowMs;
#else
  return T2M(xTaskGetTickCount());
#endif
}

/** Sleep the local task; the router and the other tasks go on. */
static void sleepMs(uint32_t ms)
{
#ifdef UNIT_TEST_MODE
  testNowMs += ms;
#else
  vTaskDelay(M2T(ms));
#endif
}

static uint8_t statusByte(int status)
{
  return (status > 0 && status <= UINT8_MAX) ? (uint8_t)status : (uint8_t)EIO;
}

/** Clear the step buffers, which may hold a secret value. */
static void wipeStep(void)
{
  memset(stepMessage, 0, sizeof(stepMessage));
  memset(stepResponse, 0, sizeof(stepResponse));
}

/** The result of a completed step, from its response. */
static int stepOutcome(uint8_t *apiError)
{
  if (stepStatus != 0) {
    return stepStatus;
  }
  switch (stepResponse[0]) {
    case APISERVICE_KIND_OK:
    case APISERVICE_KIND_VALUE:
      return 0;
    case APISERVICE_KIND_ERROR:
      if (stepLength < 3u) {
        return EPROTO;
      }
      // An ERROR always fails the step, even with a code of 0.
      *apiError = stepResponse[2] != 0u ? stepResponse[2] : APISERVICE_ERROR_INTERNAL_ERROR;
      return 0;
    default:
      return EPROTO;
  }
}

/**
 * Send one step through the router once and wait for its response. For a
 * contract target, the namespace and a '.' go before the step's path.
 * @return the errno status; *apiError the ERROR code, or 0.
 */
static int sendStep(const target_t *target, const step_t *step, uint8_t *apiError)
{
  *apiError = 0u;
  const size_t prefix = prefixLength(target);
  const size_t pathLength = prefix + step->pathLength;
  const size_t length = prefix + step->requestLength;
  if (pathLength > UINT8_MAX || length > sizeof(stepMessage)) {
    return EMSGSIZE;
  }
  taskENTER_CRITICAL();
  const stepState_t state = stepState;
  if (state != STEP_ABANDONED) {
    stepState = STEP_WAITING;
  }
  taskEXIT_CRITICAL();
  if (state == STEP_ABANDONED) {
    // The router still owns the request of a step that timed out.
    return EBUSY;
  }
#ifndef UNIT_TEST_MODE
  // A completion racing with the last timeout may have left a give.
  (void)xSemaphoreTake(stepDone, 0);
#endif

  if (prefix == 0u) {
    memcpy(stepMessage, step->request, step->requestLength);
  } else {
    // [kind, flags, path_len, ns, '.', path, value TLV?]
    const size_t valueAt = 3u + step->pathLength;
    stepMessage[0] = step->kind;
    stepMessage[2] = (uint8_t)pathLength;
    memcpy(&stepMessage[3], target->ns, target->nsLength);
    stepMessage[3u + target->nsLength] = '.';
    memcpy(&stepMessage[3u + prefix], step->path, step->pathLength);
    memcpy(&stepMessage[3u + pathLength], &step->request[valueAt],
           step->requestLength - valueAt);
  }
  // Byte 1 holds the step flags; the router puts its own ID there.
  stepMessage[1] = 0u;
  stepRequest.response = stepResponse;
  stepRequest.responseCapacity = sizeof(stepResponse);
  stepRequest.complete = onStepComplete;
  stepRequest.user = NULL;
  // Replays and storage.run: what the store holds passed the write rule.
  stepRequest.trusted = true;
  const int result = apiserviceSubmit(target->endpoint, &stepRequest, stepMessage, length);
  if (result != 0) {
    taskENTER_CRITICAL();
    stepState = STEP_IDLE;
    taskEXIT_CRITICAL();
    wipeStep();
    return result;
  }

  waitStep();
  taskENTER_CRITICAL();
  const bool done = stepState == STEP_DONE;
  stepState = done ? STEP_IDLE : STEP_ABANDONED;
  taskEXIT_CRITICAL();
  if (!done) {
    // Not wiped: the router and the provider still use the buffers.
    return ETIMEDOUT;
  }
  const int outcome = stepOutcome(apiError);
  wipeStep();
  return outcome;
}

/**
 * Run one step: send it, and again while it is answered BUSY, see
 * BUSY_RETRY_MS. A transport failure is not retried. The last answer is the
 * step's result. *retries counts the sends after the first.
 */
static int runStep(const target_t *target, const step_t *step, uint8_t *apiError,
                   unsigned *retries)
{
  const uint32_t firstSendMs = nowMs();
  for (;;) {
    const int status = sendStep(target, step, apiError);
    // No send after the window: the next one would go at now + retry.
    if (status != 0 || *apiError != APISERVICE_ERROR_BUSY ||
        nowMs() - firstSendMs + BUSY_RETRY_MS > BUSY_TIMEOUT_MS) {
      return status;
    }
    sleepMs(BUSY_RETRY_MS);
    (*retries)++;
  }
}

/** True when the endpoint has the path of the script's endpoint target. */
static bool isEndpointOf(const scriptId_t *id, const ApiserviceEndpoint *endpoint)
{
  return !id->isContract && endpoint->pathLength == id->pathLength &&
         memcmp(endpoint->path, id->path, id->pathLength) == 0;
}

/**
 * True when a contract at major.minor serves a request for wantMajor.wantMinor:
 * the same major and, for a major of 1 or more, at least the minor asked for;
 * for a major of 0, exactly that minor (see the contracts documentation).
 */
static bool versionServes(uint8_t major, uint8_t minor, uint8_t wantMajor, uint8_t wantMinor)
{
  if (major != wantMajor) {
    return false;
  }
  return major == 0u ? minor == wantMinor : minor >= wantMinor;
}

/**
 * True when the endpoint is ready and serves the script's contract now at a
 * matching version (versionServes()), with *target set.
 */
static bool servesContractOf(const scriptId_t *id, ApiserviceEndpoint *endpoint,
                             target_t *target)
{
  ApiserviceContract contract;
  if (!id->isContract || !apiserviceEndpointIsReady(endpoint) ||
      !apiserviceEndpointFindContract(endpoint, id->path, id->pathLength, &contract) ||
      !versionServes(contract.major, contract.minor, id->major, id->minor) ||
      contract.nsLength < 1u || contract.nsLength > sizeof(target->ns)) {
    return false;
  }
  target->endpoint = endpoint;
  target->isContract = true;
  memcpy(target->ns, contract.ns, contract.nsLength);
  target->nsLength = contract.nsLength;
  target->flags = contract.flags;
  return true;
}

/**
 * The script's next target from catalog ID *from on, and *from moved past
 * it: for an endpoint target the endpoint with its path, ready or not; for a
 * contract target an endpoint that serves the contract now.
 * @return false with target->endpoint NULL when there is none left.
 */
static bool nextTarget(const scriptId_t *id, uint16_t *from, target_t *target)
{
  memset(target, 0, sizeof(*target));
  const uint8_t count = apiserviceEndpointCount();
  while (*from < count) {
    ApiserviceEndpoint *endpoint = apiserviceEndpointById((uint8_t)(*from)++);
    if (isEndpointOf(id, endpoint)) {
      target->endpoint = endpoint;
      return true;
    }
    if (servesContractOf(id, endpoint, target)) {
      return true;
    }
  }
  return false;
}

/** The script's targets now: their count, and the first in *first. */
static uint8_t countTargets(const scriptId_t *id, target_t *first)
{
  uint16_t from = 0u;
  uint8_t count = 0u;
  target_t target;
  memset(first, 0, sizeof(*first));
  while (nextTarget(id, &from, &target)) {
    if (count++ == 0u) {
      *first = target;
    }
  }
  return count;
}

/**
 * A fingerprint of the script's targets now: each endpoint, what it takes,
 * and where and how it mounts the contract. The steps of a write session are
 * checked against the targets write_begin found; a changed fingerprint means
 * they may not fit or be allowed on the targets now.
 */
static uint32_t targetsFingerprint(const scriptId_t *id)
{
  crc32Context_t context;
  crc32ContextInit(&context);
  uint16_t from = 0u;
  target_t target;
  while (nextTarget(id, &from, &target)) {
    const uint8_t fields[] = {
      target.endpoint->id,
      (uint8_t)target.endpoint->maxRequest,
      (uint8_t)(target.endpoint->maxRequest >> 8),
      target.flags,
      target.nsLength,
    };
    crc32Update(&context, fields, sizeof(fields));
    crc32Update(&context, target.ns, target.nsLength);
  }
  return crc32Out(&context);
}

static const char *apiErrorName(uint8_t code)
{
  static const char *const names[] = {
    "malformed_message", "unknown_operation", "unknown_path",
    "unsupported_value_type", "invalid_value", "operation_not_supported",
    "command_rejected", "busy", "internal_error",
  };
  if (code >= 1u && code <= sizeof(names) / sizeof(names[0])) {
    return names[code - 1u];
  }
  return "api error";
}

/** Copy bytes into a NUL-terminated string, cut to fit. */
static void toString(char *out, size_t size, const uint8_t *bytes, size_t length)
{
  if (length >= size) {
    length = size - 1u;
  }
  memcpy(out, bytes, length);
  out[length] = '\0';
}

/** Append the decimal digits of value at out[*at]. */
static void appendDecimal(char *out, size_t *at, uint8_t value)
{
  if (value >= 100u) {
    out[(*at)++] = (char)('0' + value / 100u);
  }
  if (value >= 10u) {
    out[(*at)++] = (char)('0' + (value / 10u) % 10u);
  }
  out[(*at)++] = (char)('0' + value % 10u);
}

/** " 255.255 every": what follows a contract ID, and its terminator. */
#define VERSION_TEXT_MAX 15u
#define TARGET_TEXT_SIZE (APISERVICE_CONTRACT_ID_MAX_LENGTH + VERSION_TEXT_MAX)

/**
 * The script's target as text: "deck:bcCam", "bcCam.camera 1.0", or for
 * every endpoint "led.ring 1.0 every".
 */
static void targetText(char *out, const scriptId_t *id)
{
  toString(out, TARGET_TEXT_SIZE, id->path, id->pathLength);
  if (id->isContract) {
    size_t at = strlen(out);
    out[at++] = ' ';
    appendDecimal(out, &at, id->major);
    out[at++] = '.';
    appendDecimal(out, &at, id->minor);
    if (id->every) {
      memcpy(&out[at], " every", 6u);
      at += 6u;
    }
    out[at] = '\0';
  }
}

/**
 * One console line per run. It holds the target, the script name, and for
 * a failure the step's index, kind and path as stored: never a value, which
 * may be secret.
 */
static void printRun(const slot_t *slot, const step_t *failed, uint8_t failedIndex,
                     unsigned retries)
{
  scriptId_t id;
  slotScriptId(slot, &id);
  _Static_assert(TARGET_TEXT_SIZE > APISERVICE_ENDPOINT_PATH_MAX_LENGTH, "an endpoint path fits");
  char path[TARGET_TEXT_SIZE];
  char name[NAME_MAX_LENGTH + 1u];
  targetText(path, &id);
  toString(name, sizeof(name), id.name, id.nameLength);

  if (failed == NULL && failedIndex == UINT8_MAX) {
    if (retries == 0u) {
      STORAGE_PRINT("%s \"%s\": %d %s OK\n", path, name, slot->stepCount,
                    slot->stepCount == 1u ? "step" : "steps");
    } else {
      STORAGE_PRINT("%s \"%s\": %d %s OK after %d busy retries\n", path, name,
                    slot->stepCount, slot->stepCount == 1u ? "step" : "steps", (int)retries);
    }
    return;
  }
  const unsigned skipped = slot->stepCount - failedIndex - 1u;
  if (slot->resultStatus[failedIndex] == ENOTUNIQ) {
    STORAGE_PRINT("%s \"%s\": served by several endpoints, not run\n", path, name);
    return;
  }
  if (failed == NULL) {
    STORAGE_PRINT("%s \"%s\": cannot read the steps, %d skipped\n", path, name, (int)skipped);
    return;
  }
  char stepPath[48];
  toString(stepPath, sizeof(stepPath), failed->path, failed->pathLength);
  const char *kind = failed->kind == APISERVICE_KIND_SET ? "SET" : "CMD";
  const uint8_t apiError = slot->resultError[failedIndex];
  if (apiError != 0u) {
    STORAGE_PRINT("%s \"%s\": step %d %s %s: %s, %d skipped\n", path, name, failedIndex,
                  kind, stepPath, apiErrorName(apiError), (int)skipped);
  } else {
    STORAGE_PRINT("%s \"%s\": step %d %s %s: errno %d, %d skipped\n", path, name, failedIndex,
                  kind, stepPath, slot->resultStatus[failedIndex], (int)skipped);
  }
}

/**
 * Restart the write session's idle timer. Called after each session request
 * and after each run, so the time the store spends busy never counts.
 */
static void touchSession(void)
{
  session.lastActivityMs = nowMs();
}

/**
 * Run one script to its target, and keep its results. A failed step stops the
 * script. target->endpoint is NULL when there is no target: the first step
 * then fails with ENOENT, or ENOTUNIQ when target->ambiguous.
 */
static void runScript(slot_t *slot, const target_t *target)
{
  ApiserviceEndpoint *endpoint = target->endpoint;
  slot->resultEndpoint = endpoint != NULL ? endpoint->id : ENDPOINT_NONE;
  slot->resultCount = slot->stepCount;

  reader_t reader;
  const bool readable = startSteps(slot, &reader);
  bool failed = false;
  bool unreadable = false;
  bool linkDown = false;
  step_t failedStep = {0};
  uint8_t failedIndex = UINT8_MAX;
  unsigned retries = 0u;
  for (uint8_t i = 0u; i < slot->stepCount; i++) {
    step_t step;
    const uint8_t *raw;
    const char *detail;
    int status;
    uint8_t apiError = 0u;
    if (failed) {
      status = ECANCELED;
    } else if (!readable || !readerNext(&reader, &step, &raw, &detail)) {
      // startSteps() checked the blob against the index, so a step can
      // only fail to read here if the storage fails or is reformatted
      // during the run; nothing of that step is sent.
      status = EIO;
      unreadable = true;
    } else if (target->ambiguous) {
      status = ENOTUNIQ;
    } else if (endpoint == NULL) {
      status = ENOENT;
    } else {
      status = runStep(target, &step, &apiError, &retries);
    }
    slot->resultStatus[i] = status == 0 ? 0u : statusByte(status);
    slot->resultError[i] = apiError;
    // ENOTCONN: the link was down when the step was sent. ECONNRESET: it
    // went down with the step in flight, which the Camera Deck aborts.
    linkDown = linkDown || status == ENOTCONN || status == ECONNRESET;
    if (!failed && (status != 0 || apiError != 0u)) {
      failed = true;
      if (!unreadable) {
        failedStep = step;
      }
      failedIndex = i;
    }
  }
  // failedStep points into the window: print before wiping it.
  printRun(slot, failed && !unreadable ? &failedStep : NULL, failedIndex, retries);
  wipeWindow();
  touchSession();
  if (linkDown && endpoint != NULL) {
    // The link went down during the run. It may be up again before the next
    // poll, which would then see no edge: make it see one.
    wasReady[endpoint->id / 32u] &= ~(1uL << (endpoint->id % 32u));
  }
}

/** True when the slot's last run had a failed step. */
static bool runFailed(const slot_t *slot)
{
  for (uint8_t i = 0u; i < slot->resultCount; i++) {
    if (slot->resultStatus[i] != 0u || slot->resultError[i] != 0u) {
      return true;
    }
  }
  return false;
}

/** A slot's results, kept aside while the script runs on other endpoints. */
typedef struct {
  uint8_t count;
  uint8_t endpoint;
  uint8_t status[MAX_STEPS];
  uint8_t error[MAX_STEPS];
} results_t;

static results_t keptResults;

/**
 * storage.run of a script for every endpoint: run it on each endpoint that
 * serves its contract, in catalog order. Its results are those of the first
 * failed run, or of the last run when every run succeeded, so that they only
 * say OK when every endpoint took the script.
 */
static void runOnEveryTarget(slot_t *slot, const scriptId_t *id)
{
  uint16_t from = 0u;
  target_t target;
  bool kept = false;
  while (nextTarget(id, &from, &target)) {
    runScript(slot, &target);
    if (!kept && runFailed(slot)) {
      keptResults.count = slot->resultCount;
      keptResults.endpoint = slot->resultEndpoint;
      memcpy(keptResults.status, slot->resultStatus, sizeof(keptResults.status));
      memcpy(keptResults.error, slot->resultError, sizeof(keptResults.error));
      kept = true;
    }
  }
  if (kept) {
    slot->resultCount = keptResults.count;
    slot->resultEndpoint = keptResults.endpoint;
    memcpy(slot->resultStatus, keptResults.status, sizeof(keptResults.status));
    memcpy(slot->resultError, keptResults.error, sizeof(keptResults.error));
  }
}

/**
 * storage.run: run one script now. An endpoint target runs on its endpoint,
 * ready or not. A contract target for one endpoint runs on the endpoint that
 * serves the contract, and on none when several do; one for every endpoint
 * runs on each of them. With no target, the first step fails with ENOENT.
 */
static void runSlot(slot_t *slot)
{
  scriptId_t id;
  slotScriptId(slot, &id);
  target_t target;
  const uint8_t count = countTargets(&id, &target);
  if (id.every && count > 0u) {
    runOnEveryTarget(slot, &id);
    return;
  }
  if (id.isContract && count > 1u) {
    memset(&target, 0, sizeof(target));
    target.ambiguous = true;
  }
  runScript(slot, &target);
}

/**
 * Run every script of one endpoint that just came up, in replay order: the
 * scripts for the contracts it serves, then the scripts for its path. A
 * script for one endpoint is not run when another ready endpoint serves its
 * contract too: its results then say ENOTUNIQ. When both come up in the same
 * poll, neither gets it.
 */
static void runEndpointScripts(ApiserviceEndpoint *endpoint)
{
  uint8_t order[MAX_SCRIPTS];
  const uint8_t count = sortedSlots(order);
  for (uint8_t i = 0u; i < count; i++) {
    slot_t *slot = &slots[order[i]];
    scriptId_t id;
    slotScriptId(slot, &id);
    target_t target;
    memset(&target, 0, sizeof(target));
    if (isEndpointOf(&id, endpoint)) {
      target.endpoint = endpoint;
      runScript(slot, &target);
    } else if (servesContractOf(&id, endpoint, &target)) {
      target_t first;
      if (!id.every && countTargets(&id, &first) > 1u) {
        memset(&target, 0, sizeof(target));
        target.ambiguous = true;
      }
      runScript(slot, &target);
    }
  }
}

/** Replay: run an endpoint's scripts when it goes from not ready to ready. */
static void replayPoll(void)
{
  followReformat();
  if (session.token != 0u && nowMs() - session.lastActivityMs >= WRITE_TIMEOUT_MS) {
    DEBUG_PRINT("write session timed out\n");
    endSession(true);
  }
  const uint8_t count = apiserviceEndpointCount();
  for (uint16_t i = 0u; i < count; i++) {
    ApiserviceEndpoint *endpoint = apiserviceEndpointById((uint8_t)i);
    const uint32_t bit = 1uL << (i % 32u);
    const bool ready = apiserviceEndpointIsReady(endpoint);
    const bool was = (wasReady[i / 32u] & bit) != 0u;
    if (ready) {
      wasReady[i / 32u] |= bit;
    } else {
      wasReady[i / 32u] &= ~bit;
    }
    if (ready && !was) {
      runEndpointScripts(endpoint);
    }
  }
}

// ---- Paths ----

static uint8_t getFree(ApiserviceLocalReply *reply)
{
  followReformat();
  const uint32_t used = usedBytes();
  uint8_t value[2];
  putU16(value, (uint16_t)(used >= BUDGET ? 0u : BUDGET - used));
  return apiserviceLocalReplyValue(reply, APISERVICE_TYPE_U16, value, sizeof(value));
}

static uint8_t getMaxScript(ApiserviceLocalReply *reply)
{
  uint8_t value[2];
  putU16(value, MAX_SCRIPT);
  return apiserviceLocalReplyValue(reply, APISERVICE_TYPE_U16, value, sizeof(value));
}

static uint8_t getMaxSteps(ApiserviceLocalReply *reply)
{
  const uint8_t value = MAX_STEPS;
  return apiserviceLocalReplyValue(reply, APISERVICE_TYPE_U8, &value, sizeof(value));
}

static uint8_t getCount(ApiserviceLocalReply *reply)
{
  followReformat();
  const uint8_t value = scriptCount();
  return apiserviceLocalReplyValue(reply, APISERVICE_TYPE_U8, &value, sizeof(value));
}

/** No argument, or a null value. */
static bool isNoArgument(const ApiserviceLocalValue *argument)
{
  return !argument->present || argument->type == APISERVICE_TYPE_NULL;
}

static uint8_t expectBytes(const ApiserviceLocalValue *argument, ApiserviceLocalReply *reply)
{
  if (!argument->present || argument->type != APISERVICE_TYPE_BYTES) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_UNSUPPORTED_VALUE_TYPE,
                                     "expected bytes");
  }
  return 0u;
}

static uint8_t cmdList(const ApiserviceLocalValue *argument, ApiserviceLocalReply *reply)
{
  followReformat();
  uint8_t first = 0u;
  if (!isNoArgument(argument)) {
    if (argument->type != APISERVICE_TYPE_U8) {
      return apiserviceLocalReplyError(reply, APISERVICE_ERROR_UNSUPPORTED_VALUE_TYPE,
                                       "expected u8");
    }
    first = argument->data[0];
  }
  uint8_t order[MAX_SCRIPTS];
  const uint8_t count = sortedSlots(order);
  size_t at = 0u;
  for (uint8_t i = first; i < count; i++) {
    const slot_t *slot = &slots[order[i]];
    if (at + slot->idLength + LIST_RECORD_TAIL > reply->capacity) {
      break;
    }
    memcpy(&reply->data[at], slot->id, slot->idLength);
    at += slot->idLength;
    putU32(&reply->data[at], slot->publishedCrc);
    putU16(&reply->data[at + 4u], slot->publishedLength);
    at += LIST_RECORD_TAIL;
  }
  return apiserviceLocalReplySetValue(reply, APISERVICE_TYPE_BYTES, (uint8_t)at);
}

/**
 * [script_id] answers the whole script; [script_id, first u8] answers a
 * page: as many whole steps as fit, from step index first.
 */
static uint8_t cmdRead(const ApiserviceLocalValue *argument, ApiserviceLocalReply *reply)
{
  followReformat();
  const uint8_t error = expectBytes(argument, reply);
  if (error != 0u) {
    return error;
  }
  scriptId_t id;
  const char *detail;
  const size_t idLength = parseScriptId(argument->data, argument->length, &id, &detail);
  if (idLength == 0u) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INVALID_VALUE, detail);
  }
  if (argument->length > idLength + 1u) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INVALID_VALUE,
                                     "trailing bytes after script_id");
  }
  const bool paged = argument->length == idLength + 1u;
  const uint8_t first = paged ? argument->data[idLength] : 0u;
  const slot_t *slot = findSlot(&id);
  if (slot == NULL) {
    memset(reply->data, 0, CRC_SIZE);
    return apiserviceLocalReplySetValue(reply, APISERVICE_TYPE_BYTES, CRC_SIZE);
  }
  if (!paged && CRC_SIZE + (size_t)slot->publishedLength > reply->capacity) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_COMMAND_REJECTED,
                                     "script too large for one read");
  }
  reader_t reader;
  if (!startSteps(slot, &reader)) {
    wipeWindow();
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INTERNAL_ERROR,
                                     "storage read failed");
  }
  putU32(reply->data, slot->publishedCrc);
  size_t out = CRC_SIZE;
  for (uint8_t i = 0u; i < slot->stepCount; i++) {
    step_t step;
    const uint8_t *raw;
    if (!readerNext(&reader, &step, &raw, &detail)) {
      wipeWindow();
      memset(reply->data, 0, out);
      return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INTERNAL_ERROR,
                                       "storage read failed");
    }
    if (i < first) {
      continue;
    }
    // Whole steps only. Any step fits an empty page, see WRITE_STEP_MAX.
    if (out + publishedSize(&step) > reply->capacity) {
      break;
    }
    out += publishStep(raw, &step, &reply->data[out]);
  }
  wipeWindow();
  return apiserviceLocalReplySetValue(reply, APISERVICE_TYPE_BYTES, (uint8_t)out);
}

/**
 * True when every step's request fits the endpoint's maxRequest once the
 * namespace of a contract target is put before its path. The router would
 * refuse a larger one at every run. The steps are already checked.
 */
static bool stepsFitTarget(const uint8_t *steps, size_t length, const target_t *target)
{
  const size_t prefix = prefixLength(target);
  for (size_t at = 0u; at < length; at += 1u + steps[at]) {
    const size_t pathLength = prefix + steps[at + 3u];
    if (steps[at] + prefix > target->endpoint->maxRequest || pathLength > UINT8_MAX ||
        steps[at] + prefix > APISERVICE_LOCAL_MAX_MESSAGE) {
      return false;
    }
  }
  return true;
}

static uint8_t replyNotOnline(ApiserviceLocalReply *reply)
{
  return apiserviceLocalReplyError(reply, APISERVICE_ERROR_COMMAND_REJECTED,
                                   "target not online");
}

static uint8_t replyAccessDenied(ApiserviceLocalReply *reply)
{
  return apiserviceLocalReplyError(reply, APISERVICE_ERROR_ACCESS_DENIED,
                                   "trusted link required for a step");
}

/**
 * Writing a step under a trusted-write namespace of the target needs a
 * trusted link, as sending it would. Every step of a contract target is under
 * its contract. Replays and runs are trusted: under this rule, every
 * protected step in the store came over a trusted link. The steps are already
 * checked.
 * @return 0 when the steps may be written, or an error code with the reply set.
 */
static uint8_t checkStepAccess(const uint8_t *steps, size_t length, const target_t *target,
                               bool trusted, ApiserviceLocalReply *reply)
{
  if (trusted) {
    return 0u;
  }
  if (target->isContract) {
    return (target->flags & APISERVICE_CONTRACT_TRUSTED_WRITE) != 0u ? replyAccessDenied(reply)
                                                                     : 0u;
  }
  const ApiserviceEndpoint *endpoint = target->endpoint;
  size_t at = 0u;
  while (at < length) {
    step_t step;
    const char *detail;
    // Checked: cannot fail.
    (void)parseStep(steps, length, &at, &step, &detail);
    uint8_t flags;
    if (!apiserviceEndpointPathFlags(endpoint, step.path, step.pathLength, &flags)) {
      return replyNotOnline(reply);
    }
    if ((flags & APISERVICE_CONTRACT_TRUSTED_WRITE) != 0u) {
      return replyAccessDenied(reply);
    }
  }
  return 0u;
}

/**
 * Check that the script's target is online: its endpoint is registered and
 * ready, as the replay poll sees it; for a contract target, a ready endpoint
 * serves the contract, and for one endpoint only one does. Scripts with steps
 * are only written then, so settings such as a Wi-Fi network cannot be
 * changed for a deck that is not there, nor sent to two. Deletes do not need
 * it.
 * @return 0 with *fingerprint set when not NULL, or an error code with the
 *         reply set.
 */
static uint8_t checkTargetOnline(const scriptId_t *id, uint32_t *fingerprint,
                                 ApiserviceLocalReply *reply)
{
  target_t first;
  const uint8_t count = countTargets(id, &first);
  if (count == 0u || !apiserviceEndpointIsReady(first.endpoint)) {
    return replyNotOnline(reply);
  }
  if (id->isContract && !id->every && count > 1u) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_COMMAND_REJECTED,
                                     "target ambiguous");
  }
  if (fingerprint != NULL) {
    *fingerprint = targetsFingerprint(id);
  }
  return 0u;
}

/**
 * Check the steps against every target of the script: each step must fit
 * each target, then each must be allowed on each. The steps are already
 * checked.
 * @return 0 when the steps may be written, or an error code with the reply set.
 */
static uint8_t checkStepsForTargets(const scriptId_t *id, const uint8_t *steps, size_t length,
                                    bool trusted, ApiserviceLocalReply *reply)
{
  uint16_t from = 0u;
  target_t target;
  while (nextTarget(id, &from, &target)) {
    if (!stepsFitTarget(steps, length, &target)) {
      return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INVALID_VALUE,
                                       "step too large for target");
    }
  }
  from = 0u;
  while (nextTarget(id, &from, &target)) {
    const uint8_t access = checkStepAccess(steps, length, &target, trusted, reply);
    if (access != 0u) {
      return access;
    }
  }
  return 0u;
}

static uint8_t cmdWrite(const ApiserviceLocalValue *argument, ApiserviceLocalReply *reply)
{
  followReformat();
  const uint8_t error = expectBytes(argument, reply);
  if (error != 0u) {
    return error;
  }
  scriptId_t id;
  const char *detail;
  const size_t idLength = parseScriptId(argument->data, argument->length, &id, &detail);
  if (idLength == 0u) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INVALID_VALUE, detail);
  }
  const uint8_t *steps = &argument->data[idLength];
  const size_t stepsLength = argument->length - idLength;
  slot_t *slot = findSlot(&id);
  if (stepsLength == 0u) {
    // A delete is accepted with the target offline or gone: a removed deck's
    // scripts must be removable, and so must a script that crashes its deck
    // at each replay. It sends nothing to the endpoint, and as requests and
    // replays run in the same task it never overlaps a run.
    if (isSessionScript(&id)) {
      return replySessionOpen(reply);
    }
    return deleteScript(slot, reply);
  }
  if (stepsLength > MAX_SCRIPT) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INVALID_VALUE,
                                     "script too large");
  }
  const uint8_t stepCount = checkSteps(steps, stepsLength, 0u, &detail);
  if (stepCount == 0u) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INVALID_VALUE, detail);
  }
  if (targetsLocalEndpoint(&id)) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INVALID_VALUE,
                                     "cannot target " APISERVICE_LOCAL_ENDPOINT_PATH);
  }
  uint8_t check = checkTargetOnline(&id, NULL, reply);
  if (check == 0u) {
    check = checkStepsForTargets(&id, steps, stepsLength, argument->trusted, reply);
  }
  if (check != 0u) {
    return check;
  }
  if (isSessionScript(&id)) {
    return replySessionOpen(reply);
  }
  return storeScript(slot, &id, argument->data, argument->length, stepCount, reply);
}

// ---- Write session ----

static uint16_t getU16(const uint8_t *at)
{
  return (uint16_t)(at[0] | (at[1] << 8));
}

static uint32_t getU32(const uint8_t *at)
{
  return (uint32_t)at[0] | ((uint32_t)at[1] << 8) | ((uint32_t)at[2] << 16) |
         ((uint32_t)at[3] << 24);
}

/** Answer an error that ends the write session, and drop its pending blob. */
static uint8_t failSession(ApiserviceLocalReply *reply, uint8_t code, const char *detail)
{
  endSession(true);
  return apiserviceLocalReplyError(reply, code, detail);
}

static uint8_t replyNoSession(ApiserviceLocalReply *reply)
{
  return apiserviceLocalReplyError(reply, APISERVICE_ERROR_COMMAND_REJECTED,
                                   "no write session");
}

/** True when the argument starts with the open session's token. */
static bool isSessionToken(const ApiserviceLocalValue *argument)
{
  return session.token != 0u && argument->length >= 1u && argument->data[0] == session.token;
}

/**
 * [script_id, size u16]: open a write session for a script of size bytes of
 * steps, and answer its token. The script's blob is reserved in kve as a
 * pending value; the script it replaces stays live until the commit.
 */
static uint8_t cmdWriteBegin(const ApiserviceLocalValue *argument, ApiserviceLocalReply *reply)
{
  followReformat();
  const uint8_t error = expectBytes(argument, reply);
  if (error != 0u) {
    return error;
  }
  scriptId_t id;
  const char *detail;
  const size_t idLength = parseScriptId(argument->data, argument->length, &id, &detail);
  if (idLength == 0u) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INVALID_VALUE, detail);
  }
  if (targetsLocalEndpoint(&id)) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INVALID_VALUE,
                                     "cannot target " APISERVICE_LOCAL_ENDPOINT_PATH);
  }
  if (argument->length != idLength + 2u) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INVALID_VALUE,
                                     "expected script_id and size");
  }
  const uint16_t size = getU16(&argument->data[idLength]);
  if (size == 0u) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INVALID_VALUE, "no steps");
  }
  if (size > MAX_SCRIPT) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INVALID_VALUE,
                                     "script too large");
  }
  uint32_t targets;
  const uint8_t online = checkTargetOnline(&id, &targets, reply);
  if (online != 0u) {
    return online;
  }
  if (session.token != 0u) {
    return replySessionOpen(reply);
  }
  slot_t *slot = findSlot(&id);
  if (slot == NULL) {
    slot = freeSlot();
  }
  if (slot == NULL ||
      usedBytes() - blobCost(slot, slot->blobSize) + blobCost(slot, idLength + size) > BUDGET) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_COMMAND_REJECTED,
                                     "storage full");
  }
  char key[KEY_LENGTH];
  makeKey(key, slot);
  if (!storageStreamBegin(key, idLength + size)) {
    return replyNoRoom(reply);
  }
  if (!storageStreamWrite(key, 0u, id.bytes, idLength)) {
    (void)storageStreamAbort(key);
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INTERNAL_ERROR,
                                     "storage write failed");
  }

  lastToken = (uint8_t)(lastToken + 1u);
  if (lastToken == 0u) {
    lastToken = 1u;
  }
  session.token = lastToken;
  session.slot = slot;
  session.targets = targets;
  session.idLength = (uint8_t)idLength;
  memcpy(session.id, id.bytes, idLength);
  session.size = size;
  session.received = 0u;
  session.stepCount = 0u;
  session.publishedLength = 0u;
  crc32ContextInit(&session.publishedCrc);
  crc32ContextInit(&session.rawCrc);
  touchSession();
  return apiserviceLocalReplyValue(reply, APISERVICE_TYPE_U8, &session.token,
                                   sizeof(session.token));
}

/**
 * [session u8, offset u16, steps]: write whole steps at offset, which must be
 * the bytes received so far. The steps are checked as they arrive.
 */
static uint8_t cmdWriteChunk(const ApiserviceLocalValue *argument, ApiserviceLocalReply *reply)
{
  followReformat();
  const uint8_t error = expectBytes(argument, reply);
  if (error != 0u) {
    return error;
  }
  if (!isSessionToken(argument)) {
    return replyNoSession(reply);
  }
  if (argument->length < 3u) {
    return failSession(reply, APISERVICE_ERROR_INVALID_VALUE, "expected session and offset");
  }
  const uint16_t offset = getU16(&argument->data[1]);
  const uint8_t *steps = &argument->data[3];
  const size_t length = argument->length - 3u;
  if (offset != session.received) {
    return failSession(reply, APISERVICE_ERROR_INVALID_VALUE, "chunk out of order");
  }
  if (length > (size_t)(session.size - session.received)) {
    return failSession(reply, APISERVICE_ERROR_INVALID_VALUE, "chunk past the declared size");
  }
  const char *detail;
  const uint8_t stepCount = checkSteps(steps, length, session.stepCount, &detail);
  if (stepCount == 0u) {
    return failSession(reply, APISERVICE_ERROR_INVALID_VALUE, detail);
  }
  // The chunk is checked against the targets write_begin found: refuse when
  // they changed since, such as a deck that came back with its contract
  // mounted at another namespace. A second endpoint serving the contract of
  // a script for one is "target ambiguous", as write_commit says. An
  // endpoint target that is not ready keeps its fingerprint: its chunks are
  // still taken, and write_commit checks it is online.
  scriptId_t id;
  (void)parseScriptId(session.id, session.idLength, &id, &detail);
  if (targetsFingerprint(&id) != session.targets) {
    uint32_t targets;
    const uint8_t online = checkTargetOnline(&id, &targets, reply);
    if (online != 0u) {
      endSession(true);
      return online;
    }
    return failSession(reply, APISERVICE_ERROR_COMMAND_REJECTED, "target not online");
  }
  const uint8_t check = checkStepsForTargets(&id, steps, length, argument->trusted, reply);
  if (check != 0u) {
    // Ends the session like any refused chunk: nothing of it is kept.
    endSession(true);
    return check;
  }
  char key[KEY_LENGTH];
  makeKey(key, session.slot);
  if (!storageStreamWrite(key, (size_t)session.idLength + offset, steps, length)) {
    return failSession(reply, APISERVICE_ERROR_INTERNAL_ERROR, "storage write failed");
  }

  size_t at = 0u;
  while (at < length) {
    const size_t start = at;
    step_t step;
    // Checked above: cannot fail.
    (void)parseStep(steps, length, &at, &step, &detail);
    session.publishedLength = (uint16_t)(session.publishedLength +
                                         publishedUpdate(&session.publishedCrc,
                                                         &steps[start], &step));
  }
  crc32Update(&session.rawCrc, steps, length);
  session.received = (uint16_t)(session.received + length);
  session.stepCount = stepCount;
  touchSession();
  return 0u;
}

/**
 * [session u8, crc u32]: make the streamed script the script, if every byte
 * arrived and crc is the CRC-32 of the steps as sent. The session ends,
 * whatever the answer.
 */
static uint8_t cmdWriteCommit(const ApiserviceLocalValue *argument, ApiserviceLocalReply *reply)
{
  followReformat();
  const uint8_t error = expectBytes(argument, reply);
  if (error != 0u) {
    return error;
  }
  if (!isSessionToken(argument)) {
    return replyNoSession(reply);
  }
  if (argument->length != 1u + CRC_SIZE) {
    return failSession(reply, APISERVICE_ERROR_INVALID_VALUE, "expected session and crc");
  }
  if (session.received != session.size) {
    return failSession(reply, APISERVICE_ERROR_INVALID_VALUE, "script incomplete");
  }
  if (crc32Out(&session.rawCrc) != getU32(&argument->data[1])) {
    return failSession(reply, APISERVICE_ERROR_INVALID_VALUE, "crc mismatch");
  }
  scriptId_t id;
  const char *detail;
  (void)parseScriptId(session.id, session.idLength, &id, &detail);
  // The chunks were checked against the targets write_begin found: refuse
  // when they changed since, such as a deck that came back with its contract
  // mounted at another namespace.
  uint32_t targets;
  const uint8_t online = checkTargetOnline(&id, &targets, reply);
  if (online != 0u) {
    endSession(true);
    return online;
  }
  if (targets != session.targets) {
    endSession(true);
    return replyNotOnline(reply);
  }
  slot_t *slot = session.slot;
  char key[KEY_LENGTH];
  makeKey(key, slot);
  if (!storageStreamCommit(key)) {
    endSession(true);
    // Read back what the storage holds.
    loadSlot(slot);
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INTERNAL_ERROR,
                                     "storage write failed");
  }

  slot->used = true;
  slot->blobSize = (uint16_t)(session.idLength + session.size);
  slot->idLength = session.idLength;
  memcpy(slot->id, session.id, session.idLength);
  slot->stepsLength = session.size;
  slot->stepCount = session.stepCount;
  slot->publishedCrc = crc32Out(&session.publishedCrc);
  slot->publishedLength = session.publishedLength;
  // The results were for steps that are gone.
  clearResults(slot);
  endSession(false);
  return 0u;
}

/** u8 session: end that session and drop what it wrote. OK when it is not open. */
static uint8_t cmdWriteAbort(const ApiserviceLocalValue *argument, ApiserviceLocalReply *reply)
{
  followReformat();
  if (!argument->present || argument->type != APISERVICE_TYPE_U8) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_UNSUPPORTED_VALUE_TYPE,
                                     "expected u8");
  }
  if (isSessionToken(argument)) {
    endSession(true);
  }
  return 0u;
}

/** Append a results group. False when it does not fit. */
static bool appendResults(ApiserviceLocalReply *reply, size_t *at, const uint8_t *id,
                          uint8_t idLength, const slot_t *slot)
{
  const uint8_t count = slot != NULL ? slot->resultCount : 0u;
  const size_t size = idLength + 1u + (size_t)count * RESULT_RECORD;
  if (*at + size > reply->capacity) {
    return false;
  }
  uint8_t *out = &reply->data[*at];
  memcpy(out, id, idLength);
  out += idLength;
  *out++ = count;
  for (uint8_t i = 0u; i < count; i++) {
    *out++ = i;
    *out++ = slot->resultEndpoint;
    *out++ = slot->resultStatus[i];
    *out++ = slot->resultError[i];
  }
  *at += size;
  return true;
}

static uint8_t cmdRun(const ApiserviceLocalValue *argument, ApiserviceLocalReply *reply)
{
  followReformat();
  size_t at = 0u;
  if (isNoArgument(argument)) {
    uint8_t order[MAX_SCRIPTS];
    const uint8_t count = sortedSlots(order);
    for (uint8_t i = 0u; i < count; i++) {
      runSlot(&slots[order[i]]);
    }
    // Every script ran; the groups that do not fit the response are left
    // out, and storage.results still has them.
    for (uint8_t i = 0u; i < count; i++) {
      const slot_t *slot = &slots[order[i]];
      if (!appendResults(reply, &at, slot->id, slot->idLength, slot)) {
        break;
      }
    }
    return apiserviceLocalReplySetValue(reply, APISERVICE_TYPE_BYTES, (uint8_t)at);
  }
  const uint8_t error = expectBytes(argument, reply);
  if (error != 0u) {
    return error;
  }
  scriptId_t id;
  const char *detail;
  if (!parseScriptIdOnly(argument->data, argument->length, &id, &detail)) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INVALID_VALUE, detail);
  }
  slot_t *slot = findSlot(&id);
  if (slot != NULL) {
    runSlot(slot);
  }
  (void)appendResults(reply, &at, id.bytes, id.length, slot);
  return apiserviceLocalReplySetValue(reply, APISERVICE_TYPE_BYTES, (uint8_t)at);
}

static uint8_t cmdResults(const ApiserviceLocalValue *argument, ApiserviceLocalReply *reply)
{
  followReformat();
  const uint8_t error = expectBytes(argument, reply);
  if (error != 0u) {
    return error;
  }
  scriptId_t id;
  const char *detail;
  if (!parseScriptIdOnly(argument->data, argument->length, &id, &detail)) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INVALID_VALUE, detail);
  }
  size_t at = 0u;
  (void)appendResults(reply, &at, id.bytes, id.length, findSlot(&id));
  return apiserviceLocalReplySetValue(reply, APISERVICE_TYPE_BYTES, (uint8_t)at);
}

static const ApiserviceLocalPath paths[] = {
  {.name = "free", .get = getFree},
  {.name = "max_script", .get = getMaxScript},
  {.name = "max_steps", .get = getMaxSteps},
  {.name = "count", .get = getCount},
  {.name = "list", .command = cmdList},
  {.name = "read", .command = cmdRead},
  {.name = "write", .command = cmdWrite},
  {.name = "write_begin", .command = cmdWriteBegin},
  {.name = "write_chunk", .command = cmdWriteChunk},
  {.name = "write_commit", .command = cmdWriteCommit},
  {.name = "write_abort", .command = cmdWriteAbort},
  {.name = "run", .command = cmdRun},
  {.name = "results", .command = cmdResults},
};

static ApiserviceLocalModule module = {
  .ns = "storage",
  .contract = "storage",
  .major = CONTRACT_MAJOR,
  .minor = CONTRACT_MINOR,
  // Not trusted-write: camera settings can be stored over the radio. Writing
  // a step under a protected namespace checks the link, see checkStepAccess().
  .flags = 0u,
  .paths = paths,
  .pathCount = sizeof(paths) / sizeof(paths[0]),
  .start = loadIndex,
  .poll = replayPoll,
  .pollPeriodMs = CONFIG_APISERVICE_STORAGE_POLL_MS,
};

void apiserviceStorageInit(void)
{
#ifndef UNIT_TEST_MODE
  if (stepDone == NULL) {
    stepDone = xSemaphoreCreateBinaryStatic(&stepDoneBuffer);
  }
#endif
  (void)apiserviceLocalModuleRegister(&module);
}

#ifdef UNIT_TEST_MODE
void apiserviceStorageResetForTest(void)
{
  memset(slots, 0, sizeof(slots));
  memset(wasReady, 0, sizeof(wasReady));
  memset(&session, 0, sizeof(session));
  lastToken = 0u;
  indexedFormatCount = 0u;
  stepState = STEP_IDLE;
  waitHook = NULL;
  testNowMs = 0u;
  printHook = NULL;
}

void apiserviceStorageSetWaitHookForTest(void (*hook)(void))
{
  waitHook = hook;
}

uint32_t apiserviceStorageNowMsForTest(void)
{
  return testNowMs;
}

void apiserviceStorageAdvanceMsForTest(uint32_t ms)
{
  testNowMs += ms;
}

void apiserviceStorageSetPrintHookForTest(void (*hook)(const char *line))
{
  printHook = hook;
}

static bool isClear(const uint8_t *bytes, size_t length)
{
  for (size_t i = 0u; i < length; i++) {
    if (bytes[i] != 0u) {
      return false;
    }
  }
  return true;
}

bool apiserviceStorageBuffersAreClearForTest(void)
{
  return isClear(window, sizeof(window)) && isClear(stepMessage, sizeof(stepMessage)) &&
         isClear(stepResponse, sizeof(stepResponse));
}
#endif
