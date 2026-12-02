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
 * apiservice_local.h - API Service endpoint served by the STM32 itself.
 */

#ifndef APISERVICE_LOCAL_H_
#define APISERVICE_LOCAL_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "apiservice.h"

/**
 * The local endpoint `cf:stm32` serves bitcraze.api requests in the
 * Crazyflie firmware itself. It is an ordinary provider for the router: its
 * submit copies the request into a small queue, and the local task answers
 * it. Handlers run in that task, so they may block, for example on an EEPROM
 * write, without holding up the router's other endpoints or the CRTP bridge.
 *
 * Firmware modules add paths by registering an ApiserviceLocalModule: a
 * namespace, the service contract it implements (listed by
 * `meta.schema_module_count` and `meta.schema_module`) and a table of paths.
 * A module can also ask for periodic work in the local task.
 */

#define APISERVICE_LOCAL_ENDPOINT_PATH "cf:stm32"
/** Largest request and response of the local endpoint. */
#define APISERVICE_LOCAL_MAX_MESSAGE 256u

/** The argument of a SET or CMD. */
typedef struct {
  /**
   * The request comes from a trusted link, or from the firmware itself
   * (ApiserviceRequest.trusted). Set also when present is false.
   */
  bool trusted;
  bool present;            ///< False for a CMD without argument.
  uint8_t type;            ///< APISERVICE_TYPE_*, known and of a valid length.
  uint8_t length;
  const uint8_t *data;
} ApiserviceLocalValue;

/**
 * Where a handler puts its answer. Leave it untouched to answer OK; call
 * apiserviceLocalReplyValue() (or write data[] and call
 * apiserviceLocalReplySetValue()) to answer VALUE; set detail and return an
 * error code to answer ERROR.
 */
typedef struct {
  uint8_t *data;           ///< Room for the VALUE data.
  uint8_t capacity;        ///< Bytes available at data.
  bool hasValue;
  uint8_t type;
  uint8_t length;
  const char *detail;      ///< Static string for an ERROR, or NULL.
} ApiserviceLocalReply;

/**
 * Handlers return 0 on success, or an APISERVICE_ERROR_* code. They run in
 * the local task.
 */
typedef uint8_t (*ApiserviceLocalGetFn)(ApiserviceLocalReply *reply);
typedef uint8_t (*ApiserviceLocalSetFn)(const ApiserviceLocalValue *value,
                                        ApiserviceLocalReply *reply);
typedef uint8_t (*ApiserviceLocalCommandFn)(const ApiserviceLocalValue *argument,
                                            ApiserviceLocalReply *reply);

/**
 * One path of a module. A state path has get, and set unless it is read
 * only. A command path has command only.
 */
typedef struct {
  const char *name;                 ///< After "<namespace>.", e.g. "free".
  ApiserviceLocalGetFn get;
  ApiserviceLocalSetFn set;
  ApiserviceLocalCommandFn command;
} ApiserviceLocalPath;

typedef struct ApiserviceLocalModule ApiserviceLocalModule;

/**
 * Caller-provided module node. Set the caller fields before registration.
 * The node and everything it points to stay valid and unchanged for the
 * firmware lifetime.
 */
struct ApiserviceLocalModule {
  const char *ns;                   ///< Caller: namespace, e.g. "storage".
  const char *contract;             ///< Caller: contract ID, e.g. "bitcraze.storage".
  uint8_t major;                    ///< Caller: contract version.
  uint8_t minor;
  /**
   * Caller: APISERVICE_CONTRACT_* flags. With TRUSTED_WRITE, the router
   * refuses the module's SET and CMD from untrusted links.
   */
  uint8_t flags;
  const ApiserviceLocalPath *paths; ///< Caller.
  uint8_t pathCount;                ///< Caller.
  /** Caller, optional: run once in the local task after systemStart(). */
  void (*start)(void);
  /** Caller, optional: run in the local task every pollPeriodMs. */
  void (*poll)(void);
  uint32_t pollPeriodMs;            ///< Caller.

  ApiserviceLocalModule *next;      ///< Local endpoint-owned list link.
  uint32_t lastPollMs;              ///< Local endpoint-owned.
};

/**
 * Register a module. Call only from the startup task, before
 * apiserviceEndpointFreeze().
 *
 * @return 0 on success; EINVAL for a NULL node, a missing namespace or
 *         contract or a path without handler; EEXIST for a node or namespace
 *         already registered; EBUSY after the freeze.
 */
int apiserviceLocalModuleRegister(ApiserviceLocalModule *module);

/**
 * Register the `cf:stm32` endpoint with the router and start the local task.
 * Call from the startup task, before apiserviceEndpointFreeze().
 */
void apiserviceLocalInit(void);

/** The `cf:stm32` endpoint node. */
ApiserviceEndpoint *apiserviceLocalEndpoint(void);

/** Answer VALUE with a copy of data. Returns 0, for `return apiserviceLocalReplyValue(...)`. */
uint8_t apiserviceLocalReplyValue(ApiserviceLocalReply *reply, uint8_t type,
                                  const void *data, uint8_t length);

/** Answer VALUE with the length bytes the handler wrote at reply->data. */
uint8_t apiserviceLocalReplySetValue(ApiserviceLocalReply *reply, uint8_t type,
                                     uint8_t length);

/** Answer ERROR with a static detail string. Returns code. */
uint8_t apiserviceLocalReplyError(ApiserviceLocalReply *reply, uint8_t code,
                                  const char *detail);

/**
 * Answer one API Service request: parse it, find the path and call its
 * handler, telling it whether the request is trusted. Local task only.
 *
 * @return the response length in response, at least 2; 0 when capacity is
 *         below 4.
 */
size_t apiserviceLocalDispatch(const uint8_t *message, size_t length, bool trusted,
                               uint8_t *response, size_t capacity);

#ifdef UNIT_TEST_MODE
/** Forget the registered modules between host tests. */
void apiserviceLocalResetForTest(void);
/** Run the polls that are due at nowMs, as the local task does. */
void apiserviceLocalPollForTest(uint32_t nowMs);
/** Run the start hooks, as the local task does. */
void apiserviceLocalStartForTest(void);
/** True when no request slot or response buffer holds message bytes. */
bool apiserviceLocalBuffersAreClearForTest(void);
#endif

#endif /* APISERVICE_LOCAL_H_ */
