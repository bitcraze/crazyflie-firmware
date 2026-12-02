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
 * apiservice_local.c - API Service endpoint served by the STM32 itself.
 *
 * submit() copies the request into one of a few static slots and queues the
 * slot index for the local task, so the originator's task, typically the CRTP
 * bridge, never waits for a handler. The task answers with
 * apiserviceRequestComplete(), in task context as the router requires.
 */

#include "apiservice_local.h"

#include <errno.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "apiservice_protocol.h"

#ifndef UNIT_TEST_MODE
#include "queue.h"
#include "config.h"
#include "static_mem.h"
#include "system.h"
#endif

/** Requests the local endpoint holds at once; more answer ENOBUFS. */
#define REQUEST_SLOTS 2u

/** Bytes before the data of a VALUE response, and of an ERROR detail. */
#define RESPONSE_HEADER 4u

#define META_SCHEMA_MODULE_COUNT "meta.schema_module_count"
#define META_SCHEMA_MODULE "meta.schema_module"

typedef struct {
  bool used;                        ///< Written in a critical section.
  bool trusted;                     ///< Of the request.
  ApiserviceRequest *request;
  uint16_t length;
  uint8_t message[APISERVICE_LOCAL_MAX_MESSAGE];
} requestSlot_t;

static requestSlot_t requestSlots[REQUEST_SLOTS];
static ApiserviceLocalModule *moduleHead;
static bool isInit;

static bool isReady(const ApiserviceEndpoint *endpoint);
static int submit(const ApiserviceEndpoint *endpoint, ApiserviceRequest *request,
                  const uint8_t *message, size_t length);
static bool namespaceFlags(const ApiserviceEndpoint *endpoint, const uint8_t *ns,
                           size_t length, uint8_t *flags);

static const ApiserviceEndpointOps ops = {
  .isReady = isReady,
  .submit = submit,
  .namespaceFlags = namespaceFlags,
};

static ApiserviceEndpoint endpoint = {
  .path = APISERVICE_LOCAL_ENDPOINT_PATH,
  .ops = &ops,
  .maxRequest = APISERVICE_LOCAL_MAX_MESSAGE,
  .maxResponse = APISERVICE_LOCAL_MAX_MESSAGE,
};

#ifndef UNIT_TEST_MODE
static xQueueHandle requestQueue;
STATIC_MEM_QUEUE_ALLOC(requestQueue, REQUEST_SLOTS, sizeof(uint8_t));
STATIC_MEM_TASK_ALLOC(apiserviceLocalTask, APISERVICE_LOCAL_TASK_STACKSIZE);
#endif

/** The response buffer of the local task. */
static uint8_t response[APISERVICE_LOCAL_MAX_MESSAGE];

// ---- Replies ----

uint8_t apiserviceLocalReplyValue(ApiserviceLocalReply *reply, uint8_t type,
                                  const void *data, uint8_t length)
{
  if (length > reply->capacity) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INTERNAL_ERROR,
                                     "response too large");
  }
  memmove(reply->data, data, length);
  return apiserviceLocalReplySetValue(reply, type, length);
}

uint8_t apiserviceLocalReplySetValue(ApiserviceLocalReply *reply, uint8_t type,
                                     uint8_t length)
{
  reply->hasValue = true;
  reply->type = type;
  reply->length = length;
  return 0u;
}

uint8_t apiserviceLocalReplyError(ApiserviceLocalReply *reply, uint8_t code,
                                  const char *detail)
{
  reply->hasValue = false;
  reply->detail = detail;
  return code;
}

// ---- Modules ----

int apiserviceLocalModuleRegister(ApiserviceLocalModule *module)
{
  if (module == NULL || module->ns == NULL || module->ns[0] == '\0' ||
      module->contract == NULL || module->contract[0] == '\0' ||
      (module->pathCount > 0u && module->paths == NULL)) {
    return EINVAL;
  }
  for (uint8_t i = 0u; i < module->pathCount; i++) {
    const ApiserviceLocalPath *path = &module->paths[i];
    const bool isCommand = path->command != NULL;
    if (path->name == NULL ||
        (isCommand && (path->get != NULL || path->set != NULL)) ||
        (!isCommand && path->get == NULL)) {
      return EINVAL;
    }
  }
  // No lock: registration only happens from the startup task before the
  // freeze, as for the endpoints.
  if (apiserviceEndpointsAreFrozen()) {
    return EBUSY;
  }
  for (ApiserviceLocalModule *entry = moduleHead; entry != NULL; entry = entry->next) {
    if (entry == module || strcmp(entry->ns, module->ns) == 0) {
      return EEXIST;
    }
  }
  // Appended, so meta.schema_module lists the modules in registration order.
  module->next = NULL;
  ApiserviceLocalModule **tail = &moduleHead;
  while (*tail != NULL) {
    tail = &(*tail)->next;
  }
  *tail = module;
  return 0;
}

static uint8_t moduleCount(void)
{
  uint8_t count = 0u;
  for (const ApiserviceLocalModule *module = moduleHead; module != NULL; module = module->next) {
    count++;
  }
  return count;
}

/** meta.schema_module_count: the number of modules, u8. */
static uint8_t getSchemaModuleCount(ApiserviceLocalReply *reply)
{
  const uint8_t count = moduleCount();
  return apiserviceLocalReplyValue(reply, APISERVICE_TYPE_U8, &count, sizeof(count));
}

/**
 * meta.schema_module <u8 index>: one module, as bytes
 * [ns_len, ns, id_len, id, major, minor, flags].
 */
static uint8_t cmdSchemaModule(const ApiserviceLocalValue *argument, ApiserviceLocalReply *reply)
{
  if (!argument->present || argument->type != APISERVICE_TYPE_U8) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INVALID_VALUE,
                                     "expected u8 index");
  }
  const ApiserviceLocalModule *module = moduleHead;
  for (uint8_t i = 0u; module != NULL && i < argument->data[0]; i++) {
    module = module->next;
  }
  if (module == NULL) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INVALID_VALUE,
                                     "index out of range");
  }
  const size_t nsLength = strlen(module->ns);
  const size_t idLength = strlen(module->contract);
  if (nsLength > UINT8_MAX || idLength > UINT8_MAX ||
      1u + nsLength + 1u + idLength + 3u > reply->capacity) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_INTERNAL_ERROR,
                                     "schema module too large");
  }
  size_t at = 0u;
  reply->data[at++] = (uint8_t)nsLength;
  memcpy(&reply->data[at], module->ns, nsLength);
  at += nsLength;
  reply->data[at++] = (uint8_t)idLength;
  memcpy(&reply->data[at], module->contract, idLength);
  at += idLength;
  reply->data[at++] = module->major;
  reply->data[at++] = module->minor;
  reply->data[at++] = module->flags;
  return apiserviceLocalReplySetValue(reply, APISERVICE_TYPE_BYTES, (uint8_t)at);
}

static const ApiserviceLocalPath metaPaths[] = {
  {.name = META_SCHEMA_MODULE_COUNT, .get = getSchemaModuleCount},
  {.name = META_SCHEMA_MODULE, .command = cmdSchemaModule},
};

/** True when path[0..length) is "<ns>.<name>". */
static bool pathMatches(const uint8_t *path, size_t length, const char *ns,
                        const char *name)
{
  const size_t nsLength = strlen(ns);
  const size_t nameLength = strlen(name);
  return length == nsLength + 1u + nameLength &&
         memcmp(path, ns, nsLength) == 0 && path[nsLength] == '.' &&
         memcmp(&path[nsLength + 1u], name, nameLength) == 0;
}

static const ApiserviceLocalPath *findPath(const uint8_t *path, size_t length)
{
  for (size_t i = 0u; i < sizeof(metaPaths) / sizeof(metaPaths[0]); i++) {
    if (length == strlen(metaPaths[i].name) &&
        memcmp(path, metaPaths[i].name, length) == 0) {
      return &metaPaths[i];
    }
  }
  for (const ApiserviceLocalModule *module = moduleHead; module != NULL; module = module->next) {
    for (uint8_t i = 0u; i < module->pathCount; i++) {
      if (pathMatches(path, length, module->ns, module->paths[i].name)) {
        return &module->paths[i];
      }
    }
  }
  return NULL;
}

// ---- Dispatcher ----

/** Check a value's type and length. 0 when the handler may read it. */
static uint8_t checkValue(const ApiserviceLocalValue *value, ApiserviceLocalReply *reply)
{
  if (!value->present) {
    return 0u;
  }
  const int fixed = apiserviceValueFixedLength(value->type);
  if (fixed == -2) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_UNSUPPORTED_VALUE_TYPE,
                                     "unknown value type");
  }
  if (fixed >= 0 && fixed != value->length) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_MALFORMED_MESSAGE,
                                     "bad value length");
  }
  return 0u;
}

static uint8_t handle(const uint8_t *message, size_t length, bool trusted,
                     ApiserviceLocalReply *reply)
{
  if (length < 2u) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_MALFORMED_MESSAGE,
                                     "message too short");
  }
  const uint8_t kind = message[0];
  if (kind != APISERVICE_KIND_GET && kind != APISERVICE_KIND_SET &&
      kind != APISERVICE_KIND_CMD) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_UNKNOWN_OPERATION,
                                     "unknown operation");
  }
  if (length < 3u || 3u + (size_t)message[2] > length) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_MALFORMED_MESSAGE,
                                     "truncated path");
  }
  const uint8_t *path = &message[3];
  const size_t pathLength = message[2];
  const uint8_t *rest = &path[pathLength];
  const size_t restLength = length - 3u - pathLength;

  ApiserviceLocalValue value = {.trusted = trusted};
  if (restLength > 0u) {
    if (kind == APISERVICE_KIND_GET) {
      return apiserviceLocalReplyError(reply, APISERVICE_ERROR_MALFORMED_MESSAGE,
                                       "unexpected value");
    }
    if (restLength < APISERVICE_TLV_HEADER ||
        APISERVICE_TLV_HEADER + (size_t)rest[1] != restLength) {
      return apiserviceLocalReplyError(reply, APISERVICE_ERROR_MALFORMED_MESSAGE,
                                       "bad value length");
    }
    value.present = true;
    value.type = rest[0];
    value.length = rest[1];
    value.data = &rest[APISERVICE_TLV_HEADER];
  } else if (kind == APISERVICE_KIND_SET) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_MALFORMED_MESSAGE,
                                     "missing value");
  }

  // A path is a state or a command, and only answers its own operations:
  // GET or SET on a command, or CMD on a state, is an unknown path.
  const ApiserviceLocalPath *entry = findPath(path, pathLength);
  const bool isCommand = entry != NULL && entry->command != NULL;
  if (entry == NULL || isCommand != (kind == APISERVICE_KIND_CMD)) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_UNKNOWN_PATH,
                                     "unknown path");
  }
  switch (kind) {
    case APISERVICE_KIND_GET:
      return entry->get(reply);
    case APISERVICE_KIND_SET: {
      if (entry->set == NULL) {
        return apiserviceLocalReplyError(reply, APISERVICE_ERROR_OPERATION_NOT_SUPPORTED,
                                         "read-only path");
      }
      const uint8_t error = checkValue(&value, reply);
      return error != 0u ? error : entry->set(&value, reply);
    }
    default: {
      const uint8_t error = checkValue(&value, reply);
      return error != 0u ? error : entry->command(&value, reply);
    }
  }
}

size_t apiserviceLocalDispatch(const uint8_t *message, size_t length, bool trusted,
                               uint8_t *out, size_t capacity)
{
  if (capacity < RESPONSE_HEADER) {
    return 0u;
  }
  const uint8_t requestId = length >= 2u ? message[1] : 0u;
  size_t room = capacity - RESPONSE_HEADER;
  if (room > UINT8_MAX) {
    room = UINT8_MAX;
  }
  ApiserviceLocalReply reply = {
    .data = &out[RESPONSE_HEADER],
    .capacity = (uint8_t)room,
  };
  const uint8_t error = handle(message, length, trusted, &reply);

  out[1] = requestId;
  if (error != 0u) {
    const char *detail = reply.detail != NULL ? reply.detail : "";
    size_t detailLength = strlen(detail);
    if (detailLength > room) {
      detailLength = room;
    }
    out[0] = APISERVICE_KIND_ERROR;
    out[2] = error;
    out[3] = (uint8_t)detailLength;
    memcpy(&out[RESPONSE_HEADER], detail, detailLength);
    return RESPONSE_HEADER + detailLength;
  }
  if (reply.hasValue) {
    out[0] = APISERVICE_KIND_VALUE;
    out[2] = reply.type;
    out[3] = reply.length;
    return RESPONSE_HEADER + reply.length;
  }
  out[0] = APISERVICE_KIND_OK;
  return 2u;
}

// ---- Provider ----

static bool isReady(const ApiserviceEndpoint *ep)
{
  (void)ep;
  return true;
}

/** The registered modules are the contracts; meta has no flags. */
static bool namespaceFlags(const ApiserviceEndpoint *ep, const uint8_t *ns,
                           size_t length, uint8_t *flags)
{
  (void)ep;
  *flags = 0u;
  for (const ApiserviceLocalModule *module = moduleHead; module != NULL; module = module->next) {
    if (strlen(module->ns) == length && memcmp(module->ns, ns, length) == 0) {
      *flags = module->flags;
      break;
    }
  }
  return true;
}

static void serve(uint8_t index)
{
  requestSlot_t *slot = &requestSlots[index];
  const size_t length = apiserviceLocalDispatch(slot->message, slot->length, slot->trusted,
                                                response, sizeof(response));
  ApiserviceRequest *request = slot->request;
  // Requests and responses may carry secret values: clear them once used.
  memset(slot->message, 0, slot->length);
  // Free before completing: the originator may submit again from its
  // completion.
  taskENTER_CRITICAL();
  slot->used = false;
  taskEXIT_CRITICAL();
  apiserviceRequestComplete(request, 0, response, length);
  memset(response, 0, length);
}

static int submit(const ApiserviceEndpoint *ep, ApiserviceRequest *request,
                  const uint8_t *message, size_t length)
{
  (void)ep;
  if (length > APISERVICE_LOCAL_MAX_MESSAGE) {
    return EMSGSIZE;
  }
  uint8_t index = REQUEST_SLOTS;
  taskENTER_CRITICAL();
  for (uint8_t i = 0u; i < REQUEST_SLOTS; i++) {
    if (!requestSlots[i].used) {
      requestSlots[i].used = true;
      index = i;
      break;
    }
  }
  taskEXIT_CRITICAL();
  if (index == REQUEST_SLOTS) {
    return ENOBUFS;
  }
  // The slot is ours now: copy outside the critical section.
  requestSlot_t *slot = &requestSlots[index];
  slot->request = request;
  slot->trusted = request->trusted;
  slot->length = (uint16_t)length;
  memcpy(slot->message, message, length);
#ifdef UNIT_TEST_MODE
  // Host tests have no task: answer inline, which the provider contract
  // allows.
  serve(index);
#else
  // Cannot fail: the queue has one place per slot.
  (void)xQueueSend(requestQueue, &index, 0);
#endif
  return 0;
}

// ---- Task ----

static void runStarts(void)
{
  for (ApiserviceLocalModule *module = moduleHead; module != NULL; module = module->next) {
    if (module->start != NULL) {
      module->start();
    }
  }
}

static void runPolls(uint32_t nowMs)
{
  for (ApiserviceLocalModule *module = moduleHead; module != NULL; module = module->next) {
    if (module->poll != NULL && nowMs - module->lastPollMs >= module->pollPeriodMs) {
      module->lastPollMs = nowMs;
      module->poll();
    }
  }
}

#ifndef UNIT_TEST_MODE
/** Ticks until the next poll is due, or portMAX_DELAY without polls. */
static TickType_t nextPollWait(uint32_t nowMs)
{
  TickType_t wait = portMAX_DELAY;
  for (const ApiserviceLocalModule *module = moduleHead; module != NULL; module = module->next) {
    if (module->poll == NULL) {
      continue;
    }
    const uint32_t elapsed = nowMs - module->lastPollMs;
    const uint32_t left = elapsed >= module->pollPeriodMs ? 0u : module->pollPeriodMs - elapsed;
    if (M2T(left) < wait) {
      wait = M2T(left);
    }
  }
  return wait;
}

static void apiserviceLocalTask(void *arg)
{
  (void)arg;
  // Modules may read the storage, which is checked (and maybe formatted)
  // before systemStart().
  systemWaitStart();
  runStarts();
  // The first polls are due at once.
  const uint32_t startMs = T2M(xTaskGetTickCount());
  for (ApiserviceLocalModule *module = moduleHead; module != NULL; module = module->next) {
    module->lastPollMs = startMs - module->pollPeriodMs;
  }
  for (;;) {
    uint8_t index;
    if (xQueueReceive(requestQueue, &index, nextPollWait(T2M(xTaskGetTickCount()))) == pdTRUE) {
      serve(index);
    }
    runPolls(T2M(xTaskGetTickCount()));
  }
}
#endif

void apiserviceLocalInit(void)
{
  if (isInit) {
    return;
  }
#ifndef UNIT_TEST_MODE
  requestQueue = STATIC_MEM_QUEUE_CREATE(requestQueue);
  STATIC_MEM_TASK_CREATE(apiserviceLocalTask, apiserviceLocalTask,
                         APISERVICE_LOCAL_TASK_NAME, NULL, APISERVICE_LOCAL_TASK_PRI);
#endif
  (void)apiserviceEndpointRegister(&endpoint);
  isInit = true;
}

ApiserviceEndpoint *apiserviceLocalEndpoint(void)
{
  return &endpoint;
}

#ifdef UNIT_TEST_MODE
void apiserviceLocalResetForTest(void)
{
  moduleHead = NULL;
  isInit = false;
  memset(requestSlots, 0, sizeof(requestSlots));
}

void apiserviceLocalPollForTest(uint32_t nowMs)
{
  runPolls(nowMs);
}

bool apiserviceLocalBuffersAreClearForTest(void)
{
  for (size_t i = 0u; i < sizeof(response); i++) {
    if (response[i] != 0u) {
      return false;
    }
  }
  for (uint8_t slot = 0u; slot < REQUEST_SLOTS; slot++) {
    for (size_t i = 0u; i < sizeof(requestSlots[slot].message); i++) {
      if (requestSlots[slot].message[i] != 0u) {
        return false;
      }
    }
  }
  return true;
}

void apiserviceLocalStartForTest(void)
{
  runStarts();
  for (ApiserviceLocalModule *module = moduleHead; module != NULL; module = module->next) {
    module->lastPollMs = 0u - module->pollPeriodMs;
  }
}
#endif
