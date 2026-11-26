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
 * [script_id, steps]: exactly the argument of the storage.write that wrote
 * it, put with one storageStore(). The store treats a put as atomic; making
 * kve power-safe is not its job.
 *
 * The index of the scripts stays in RAM; the steps are read from the storage
 * when needed. Buffers that held steps are cleared after use, as steps may
 * carry secret values.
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
#define CONFIG_APISERVICE_STORAGE_MAX_SCRIPT 180
#endif
#ifndef CONFIG_APISERVICE_STORAGE_BYTES
#define CONFIG_APISERVICE_STORAGE_BYTES 1024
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

#define MAX_SCRIPT CONFIG_APISERVICE_STORAGE_MAX_SCRIPT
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
#define CONTRACT_MINOR 1u

/** script_id: [target_type, path_len, path, name_len, name]. */
#define TARGET_ENDPOINT 0x00u
#define TARGET_CONTRACT 0x01u
#define NAME_MAX_LENGTH 31u
#define SCRIPT_ID_MAX (3u + APISERVICE_ENDPOINT_PATH_MAX_LENGTH + NAME_MAX_LENGTH)
/** script_id of a default script (empty name) on the longest target path. */
#define DEFAULT_SCRIPT_ID_MAX (3u + APISERVICE_ENDPOINT_PATH_MAX_LENGTH)
/**
 * A storage.write request around its [script_id, steps]: kind, request_id,
 * path_len, "storage.write", TLV type and len.
 */
#define WRITE_OVERHEAD (3u + 13u + APISERVICE_TLV_HEADER)

/** Smallest step: len, kind, flags, path_len and a 1-byte path. */
#define STEP_MIN 5u
#define MAX_STEPS (MAX_SCRIPT / STEP_MIN)
/** Bytes of a step before its path: len, kind, flags, path_len. */
#define STEP_HEADER 4u
#define STEP_FLAG_SECRET 0x01u

#define CRC_SIZE 4u
#define BLOB_MAX (SCRIPT_ID_MAX + MAX_SCRIPT)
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
 * The whole storage.write must fit a request: a long name leaves less room
 * for the steps, but a default script of MAX_SCRIPT bytes always fits. The
 * CRTP bridge carries the same messages: Kconfig keeps its
 * CRTP_APISERVICE_MAX_MESSAGE at 256 bytes or more when API storage is built.
 */
_Static_assert(WRITE_OVERHEAD + DEFAULT_SCRIPT_ID_MAX + MAX_SCRIPT <= APISERVICE_LOCAL_MAX_MESSAGE,
               "a default script of MAX_SCRIPT bytes must fit a storage.write");
/** storage.read and storage.results answer one script whole. */
_Static_assert(CRC_SIZE + MAX_SCRIPT <= RESPONSE_DATA_MAX, "storage.read must fit a response");
_Static_assert(SCRIPT_ID_MAX + 1u + MAX_STEPS * RESULT_RECORD <= RESPONSE_DATA_MAX,
               "a results group must fit a response");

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
  const uint8_t *path;
  uint8_t pathLength;
  const uint8_t *name;
  uint8_t nameLength;
} scriptId_t;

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

/** A copy read from or written to the storage. */
static uint8_t blob[BLOB_MAX + 1u];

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
  // The longest line: a 27-byte path, a 31-byte name, a 47-byte step path.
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

static void wipeBlob(void)
{
  memset(blob, 0, sizeof(blob));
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
  if (data[0] == TARGET_CONTRACT) {
    *detail = "contract targets are not supported yet";
    return 0u;
  }
  if (data[0] != TARGET_ENDPOINT) {
    *detail = "unknown target type";
    return 0u;
  }
  if (length < 2u || data[1] < 1u || data[1] > APISERVICE_ENDPOINT_PATH_MAX_LENGTH ||
      length < 3u + (size_t)data[1] || !isPrintable(&data[2], data[1])) {
    *detail = "bad target path";
    return 0u;
  }
  const uint8_t pathLength = data[1];
  const size_t nameAt = 2u + pathLength;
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
  id->path = &data[2];
  id->pathLength = pathLength;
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

/** Check all the steps. @return the step count, or 0 with *detail set. */
static uint8_t checkSteps(const uint8_t *steps, size_t length, const char **detail)
{
  if (length == 0u) {
    *detail = "no steps";
    return 0u;
  }
  uint8_t count = 0u;
  size_t at = 0u;
  while (at < length) {
    step_t step;
    if (!parseStep(steps, length, &at, &step, detail)) {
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

/** CRC-32 and size of the steps as publishStep() writes them. */
static void publishedDigest(const uint8_t *steps, size_t length, uint32_t *crc,
                            uint16_t *size)
{
  static const uint8_t nullValue[APISERVICE_TLV_HEADER] = {APISERVICE_TYPE_NULL, 0u};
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
    if (isMasked(&step)) {
      const size_t keep = 3u + step.pathLength;
      const uint8_t len = (uint8_t)(keep + APISERVICE_TLV_HEADER);
      crc32Update(&context, &len, 1u);
      crc32Update(&context, step.request, keep);
      crc32Update(&context, nullValue, sizeof(nullValue));
      total += 1u + len;
    } else {
      crc32Update(&context, &steps[start], at - start);
      total += at - start;
    }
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

static int compareSlots(const slot_t *a, const slot_t *b)
{
  scriptId_t idA;
  scriptId_t idB;
  slotScriptId(a, &idA);
  slotScriptId(b, &idB);
  const int byPath = compareBytes(idA.path, idA.pathLength, idB.path, idB.pathLength);
  if (byPath != 0) {
    return byPath;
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

static uint32_t usedBytes(void)
{
  uint32_t used = 0u;
  for (uint8_t i = 0u; i < MAX_SCRIPTS; i++) {
    used += blobCost(&slots[i], slots[i].blobSize);
  }
  return used;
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
  uint16_t stepsLength;
  uint8_t stepCount;
  uint32_t publishedCrc;
  uint16_t publishedLength;
} blobInfo_t;

/** A script for cf:stm32 would wait in the local task for the local task. */
static bool targetsLocalEndpoint(const scriptId_t *id)
{
  const size_t length = strlen(APISERVICE_LOCAL_ENDPOINT_PATH);
  return id->pathLength == length &&
         memcmp(id->path, APISERVICE_LOCAL_ENDPOINT_PATH, length) == 0;
}

/** Read a slot's blob into blob and check it. */
static void readBlob(const slot_t *slot, blobInfo_t *info)
{
  char key[KEY_LENGTH];
  makeKey(key, slot);
  memset(info, 0, sizeof(*info));
  // One byte more than a valid blob can take, to see a blob too large.
  const size_t length = storageFetch(key, blob, sizeof(blob));
  info->size = (uint16_t)length;
  if (length > BLOB_MAX) {
    return;
  }
  scriptId_t id;
  const char *detail;
  const size_t idLength = parseScriptId(blob, length, &id, &detail);
  if (idLength == 0u || length - idLength > MAX_SCRIPT || targetsLocalEndpoint(&id)) {
    return;
  }
  const uint8_t stepCount = checkSteps(&blob[idLength], length - idLength, &detail);
  if (stepCount == 0u) {
    return;
  }
  info->valid = true;
  info->idLength = (uint8_t)idLength;
  info->stepsLength = (uint16_t)(length - idLength);
  info->stepCount = stepCount;
  publishedDigest(&blob[idLength], info->stepsLength, &info->publishedCrc,
                  &info->publishedLength);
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
    memcpy(slot->id, blob, info.idLength);
    slot->stepsLength = info.stepsLength;
    slot->stepCount = info.stepCount;
    slot->publishedCrc = info.publishedCrc;
    slot->publishedLength = info.publishedLength;
  }
  wipeBlob();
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
    loadIndex();
  }
}

/**
 * Read a script's blob into blob. The caller wipes blob after use.
 * @return the steps in blob, or NULL when the blob is no longer valid or no
 *         longer the script the index describes.
 */
static const uint8_t *fetchSteps(const slot_t *slot)
{
  blobInfo_t info;
  readBlob(slot, &info);
  if (!info.valid || info.idLength != slot->idLength ||
      memcmp(blob, slot->id, slot->idLength) != 0 ||
      info.stepsLength != slot->stepsLength || info.stepCount != slot->stepCount ||
      info.publishedCrc != slot->publishedCrc) {
    return NULL;
  }
  return &blob[slot->idLength];
}

/** Store [script_id, steps], already whole and checked, with one put. */
static uint8_t storeScript(slot_t *slot, const scriptId_t *id, const uint8_t *data,
                           size_t length, uint8_t stepCount, ApiserviceLocalReply *reply)
{
  if (slot == NULL) {
    for (uint8_t i = 0u; i < MAX_SCRIPTS && slot == NULL; i++) {
      if (!slots[i].used) {
        slot = &slots[i];
      }
    }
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
  if (!storageStore(key, data, length)) {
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
 * Send one step through the router once and wait for its response.
 * @return the errno status; *apiError the ERROR code, or 0.
 */
static int sendStep(ApiserviceEndpoint *endpoint, const step_t *step, uint8_t *apiError)
{
  *apiError = 0u;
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

  memcpy(stepMessage, step->request, step->requestLength);
  // Byte 1 holds the step flags; the router puts its own ID there.
  stepMessage[1] = 0u;
  stepRequest.response = stepResponse;
  stepRequest.responseCapacity = sizeof(stepResponse);
  stepRequest.complete = onStepComplete;
  stepRequest.user = NULL;
  const int result = apiserviceSubmit(endpoint, &stepRequest, stepMessage,
                                      step->requestLength);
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
static int runStep(ApiserviceEndpoint *endpoint, const step_t *step, uint8_t *apiError,
                   unsigned *retries)
{
  const uint32_t firstSendMs = nowMs();
  for (;;) {
    const int status = sendStep(endpoint, step, apiError);
    // No send after the window: the next one would go at now + retry.
    if (status != 0 || *apiError != APISERVICE_ERROR_BUSY ||
        nowMs() - firstSendMs + BUSY_RETRY_MS > BUSY_TIMEOUT_MS) {
      return status;
    }
    sleepMs(BUSY_RETRY_MS);
    (*retries)++;
  }
}

static ApiserviceEndpoint *findEndpoint(const scriptId_t *id)
{
  const uint8_t count = apiserviceEndpointCount();
  for (uint16_t i = 0u; i < count; i++) {
    ApiserviceEndpoint *endpoint = apiserviceEndpointById((uint8_t)i);
    if (endpoint->pathLength == id->pathLength &&
        memcmp(endpoint->path, id->path, id->pathLength) == 0) {
      return endpoint;
    }
  }
  return NULL;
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

/**
 * One console line per run. It holds the endpoint, the script name, and for
 * a failure the step's index, kind and path: never a value, which may be
 * secret.
 */
static void printRun(const slot_t *slot, const step_t *failed, uint8_t failedIndex,
                     unsigned retries)
{
  scriptId_t id;
  slotScriptId(slot, &id);
  char path[APISERVICE_ENDPOINT_PATH_MAX_LENGTH + 1u];
  char name[NAME_MAX_LENGTH + 1u];
  toString(path, sizeof(path), id.path, id.pathLength);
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

/** Run one script and keep its results. A failed step stops the script. */
static void runScript(slot_t *slot)
{
  scriptId_t id;
  slotScriptId(slot, &id);
  ApiserviceEndpoint *endpoint = findEndpoint(&id);
  slot->resultEndpoint = endpoint != NULL ? endpoint->id : ENDPOINT_NONE;
  slot->resultCount = slot->stepCount;

  const uint8_t *steps = fetchSteps(slot);
  bool failed = false;
  bool unreadable = false;
  bool linkDown = false;
  step_t failedStep = {0};
  uint8_t failedIndex = UINT8_MAX;
  unsigned retries = 0u;
  size_t at = 0u;
  for (uint8_t i = 0u; i < slot->stepCount; i++) {
    step_t step;
    const char *detail;
    int status;
    uint8_t apiError = 0u;
    if (failed) {
      status = ECANCELED;
    } else if (steps == NULL || !parseStep(steps, slot->stepsLength, &at, &step, &detail)) {
      // fetchSteps() checked the copy against the index, so a step cannot
      // fail to parse here; if one did, nothing of it is sent.
      status = EIO;
      unreadable = true;
    } else if (endpoint == NULL) {
      status = ENOENT;
    } else {
      status = runStep(endpoint, &step, &apiError, &retries);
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
  // failedStep points into blob: print before wiping it.
  printRun(slot, failed && !unreadable ? &failedStep : NULL, failedIndex, retries);
  wipeBlob();
  if (linkDown && endpoint != NULL) {
    // The link went down during the run. It may be up again before the next
    // poll, which would then see no edge: make it see one.
    wasReady[endpoint->id / 32u] &= ~(1uL << (endpoint->id % 32u));
  }
}

/** Run every script of one endpoint, in replay order. */
static void runEndpointScripts(const ApiserviceEndpoint *endpoint)
{
  uint8_t order[MAX_SCRIPTS];
  const uint8_t count = sortedSlots(order);
  for (uint8_t i = 0u; i < count; i++) {
    slot_t *slot = &slots[order[i]];
    scriptId_t id;
    slotScriptId(slot, &id);
    if (id.pathLength == endpoint->pathLength &&
        memcmp(id.path, endpoint->path, id.pathLength) == 0) {
      runScript(slot);
    }
  }
}

/** Replay: run an endpoint's scripts when it goes from not ready to ready. */
static void replayPoll(void)
{
  followReformat();
  const uint8_t count = apiserviceEndpointCount();
  for (uint16_t i = 0u; i < count; i++) {
    const ApiserviceEndpoint *endpoint = apiserviceEndpointById((uint8_t)i);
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

static uint8_t cmdRead(const ApiserviceLocalValue *argument, ApiserviceLocalReply *reply)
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
  const slot_t *slot = findSlot(&id);
  if (slot == NULL) {
    memset(reply->data, 0, CRC_SIZE);
    return apiserviceLocalReplySetValue(reply, APISERVICE_TYPE_BYTES, CRC_SIZE);
  }
  const uint8_t *steps = fetchSteps(slot);
  if (steps == NULL) {
    wipeBlob();
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INTERNAL_ERROR,
                                     "storage read failed");
  }
  // A published step is never longer than the stored one, and the stored
  // steps fit the reply (MAX_SCRIPT + 4 is checked in Kconfig).
  putU32(reply->data, slot->publishedCrc);
  size_t out = CRC_SIZE;
  size_t at = 0u;
  while (at < slot->stepsLength) {
    const size_t start = at;
    step_t step;
    (void)parseStep(steps, slot->stepsLength, &at, &step, &detail);
    out += publishStep(&steps[start], &step, &reply->data[out]);
  }
  wipeBlob();
  return apiserviceLocalReplySetValue(reply, APISERVICE_TYPE_BYTES, (uint8_t)out);
}

/**
 * The script's target endpoint when it is registered and ready, as the
 * replay poll sees it; NULL otherwise. Scripts with steps are only written
 * then, so settings such as a Wi-Fi network cannot be changed for a deck
 * that is not there. Deletes do not need it.
 */
static const ApiserviceEndpoint *onlineTarget(const scriptId_t *id)
{
  const ApiserviceEndpoint *endpoint = findEndpoint(id);
  return endpoint != NULL && apiserviceEndpointIsReady(endpoint) ? endpoint : NULL;
}

/**
 * True when every step's request fits the endpoint's maxRequest. The router
 * would refuse a larger one at every run. The steps are already checked.
 */
static bool stepsFitEndpoint(const uint8_t *steps, size_t length,
                             const ApiserviceEndpoint *endpoint)
{
  for (size_t at = 0u; at < length; at += 1u + steps[at]) {
    if (steps[at] > endpoint->maxRequest) {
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
    return deleteScript(slot, reply);
  }
  if (stepsLength > MAX_SCRIPT) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INVALID_VALUE,
                                     "script too large");
  }
  const uint8_t stepCount = checkSteps(steps, stepsLength, &detail);
  if (stepCount == 0u) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INVALID_VALUE, detail);
  }
  if (targetsLocalEndpoint(&id)) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INVALID_VALUE,
                                     "cannot target " APISERVICE_LOCAL_ENDPOINT_PATH);
  }
  const ApiserviceEndpoint *endpoint = onlineTarget(&id);
  if (endpoint == NULL) {
    return replyNotOnline(reply);
  }
  if (!stepsFitEndpoint(steps, stepsLength, endpoint)) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INVALID_VALUE,
                                     "step too large for target");
  }
  return storeScript(slot, &id, argument->data, argument->length, stepCount, reply);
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
      runScript(&slots[order[i]]);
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
    runScript(slot);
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
  {.name = "count", .get = getCount},
  {.name = "list", .command = cmdList},
  {.name = "read", .command = cmdRead},
  {.name = "write", .command = cmdWrite},
  {.name = "run", .command = cmdRun},
  {.name = "results", .command = cmdResults},
};

static ApiserviceLocalModule module = {
  .ns = "storage",
  .contract = "bitcraze.storage",
  .major = CONTRACT_MAJOR,
  .minor = CONTRACT_MINOR,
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
  return isClear(blob, sizeof(blob)) && isClear(stepMessage, sizeof(stepMessage)) &&
         isClear(stepResponse, sizeof(stepResponse));
}
#endif
