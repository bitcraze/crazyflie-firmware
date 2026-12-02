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
 * Host tests for the local API Service endpoint cf:stm32: request parsing,
 * path table, operations and errors, with a test module. Responses are
 * compared byte for byte.
 *
 * @file
 */

#include <errno.h>
#include <string.h>

#include "apiservice.h"
#include "apiservice_local.h"
#include "apiservice_protocol.h" // @NO_MODULE
#include "unity.h"

void vPortEnterCritical(void) {}
void vPortExitCritical(void) {}

// ---- Test module "test" ----

static uint8_t level;
static unsigned commandCalls;
static ApiserviceLocalValue lastArgument;
static unsigned polls;
static unsigned starts;

static uint8_t getLevel(ApiserviceLocalReply *reply) {
  return apiserviceLocalReplyValue(reply, APISERVICE_TYPE_U8, &level, 1u);
}

static uint8_t setLevel(const ApiserviceLocalValue *value, ApiserviceLocalReply *reply) {
  if (value->type != APISERVICE_TYPE_U8) {
    return apiserviceLocalReplyError(reply, APISERVICE_ERROR_UNSUPPORTED_VALUE_TYPE, "expected u8");
  }
  level = value->data[0];
  return 0u;
}

static uint8_t getConstant(ApiserviceLocalReply *reply) {
  const uint8_t value[2] = {0x34, 0x12};
  return apiserviceLocalReplyValue(reply, APISERVICE_TYPE_U16, value, sizeof(value));
}

static uint8_t doPing(const ApiserviceLocalValue *argument, ApiserviceLocalReply *reply) {
  (void)reply;
  commandCalls++;
  lastArgument = *argument;
  return 0u;
}

static uint8_t doReject(const ApiserviceLocalValue *argument, ApiserviceLocalReply *reply) {
  (void)argument;
  return apiserviceLocalReplyError(reply, APISERVICE_ERROR_COMMAND_REJECTED, "no");
}

static void onStart(void) { starts++; }
static void onPoll(void) { polls++; }

static const ApiserviceLocalPath testPaths[] = {
  {.name = "level", .get = getLevel, .set = setLevel},
  {.name = "constant", .get = getConstant},
  {.name = "ping", .command = doPing},
  {.name = "reject", .command = doReject},
};

static ApiserviceLocalModule testModule;

// ---- Trusted-write module "secure" ----

static uint8_t secret;
static unsigned secureCalls;

static uint8_t getSecret(ApiserviceLocalReply *reply) {
  return apiserviceLocalReplyValue(reply, APISERVICE_TYPE_U8, &secret, 1u);
}

static uint8_t setSecret(const ApiserviceLocalValue *value, ApiserviceLocalReply *reply) {
  (void)reply;
  secureCalls++;
  secret = value->data[0];
  return 0u;
}

static uint8_t doSecure(const ApiserviceLocalValue *argument, ApiserviceLocalReply *reply) {
  (void)argument;
  (void)reply;
  secureCalls++;
  return 0u;
}

static const ApiserviceLocalPath securePaths[] = {
  {.name = "value", .get = getSecret, .set = setSecret},
  {.name = "go", .command = doSecure},
};

static ApiserviceLocalModule secureModule;

static void initSecureModule(void) {
  memset(&secureModule, 0, sizeof(secureModule));
  secureModule.ns = "secure";
  secureModule.contract = "bitcraze.secure";
  secureModule.major = 0u;
  secureModule.minor = 1u;
  secureModule.flags = APISERVICE_CONTRACT_TRUSTED_WRITE;
  secureModule.paths = securePaths;
  secureModule.pathCount = sizeof(securePaths) / sizeof(securePaths[0]);
}

static void initTestModule(void) {
  memset(&testModule, 0, sizeof(testModule));
  testModule.ns = "test";
  testModule.contract = "bitcraze.test";
  testModule.major = 2u;
  testModule.minor = 3u;
  testModule.paths = testPaths;
  testModule.pathCount = sizeof(testPaths) / sizeof(testPaths[0]);
  testModule.start = onStart;
  testModule.poll = onPoll;
  testModule.pollPeriodMs = 100u;
}

// ---- Requests ----

static uint8_t response[APISERVICE_LOCAL_MAX_MESSAGE];
static size_t responseLength;
/** The trust the dispatches below give their requests. */
static bool requestTrusted;

static void dispatch(const uint8_t *message, size_t length) {
  memset(response, 0xee, sizeof(response));
  responseLength = apiserviceLocalDispatch(message, length, requestTrusted, response,
                                           sizeof(response));
}

/** Send [kind, 0x42, path] and, when type >= 0, a TLV. */
static void request(uint8_t kind, const char *path, int type, const uint8_t *data, uint8_t length) {
  uint8_t message[APISERVICE_LOCAL_MAX_MESSAGE];
  size_t at = 0u;
  message[at++] = kind;
  message[at++] = 0x42u;
  message[at++] = (uint8_t)strlen(path);
  memcpy(&message[at], path, strlen(path));
  at += strlen(path);
  if (type >= 0) {
    message[at++] = (uint8_t)type;
    message[at++] = length;
    memcpy(&message[at], data, length);
    at += length;
  }
  dispatch(message, at);
}

static void assertOk(void) {
  const uint8_t expected[] = {0x80, 0x42};
  TEST_ASSERT_EQUAL_UINT(sizeof(expected), responseLength);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, response, sizeof(expected));
}

static void assertError(uint8_t code) {
  TEST_ASSERT_GREATER_OR_EQUAL(4u, responseLength);
  TEST_ASSERT_EQUAL_HEX8(0x82, response[0]);
  TEST_ASSERT_EQUAL_HEX8(0x42, response[1]);
  TEST_ASSERT_EQUAL_UINT8(code, response[2]);
  TEST_ASSERT_EQUAL_UINT(4u + response[3], responseLength);
}

static void assertValue(uint8_t type, const uint8_t *data, uint8_t length) {
  TEST_ASSERT_EQUAL_UINT(4u + length, responseLength);
  TEST_ASSERT_EQUAL_HEX8(0x81, response[0]);
  TEST_ASSERT_EQUAL_HEX8(0x42, response[1]);
  TEST_ASSERT_EQUAL_HEX8(type, response[2]);
  TEST_ASSERT_EQUAL_UINT8(length, response[3]);
  if (length > 0u) {
    TEST_ASSERT_EQUAL_HEX8_ARRAY(data, &response[4], length);
  }
}

void setUp(void) {
  apiserviceResetForTest();
  apiserviceLocalResetForTest();
  initTestModule();
  level = 0u;
  commandCalls = 0u;
  polls = 0u;
  starts = 0u;
  memset(&lastArgument, 0, sizeof(lastArgument));
  secret = 0u;
  secureCalls = 0u;
  requestTrusted = true;
  TEST_ASSERT_EQUAL(0, apiserviceLocalModuleRegister(&testModule));
  initSecureModule();
  TEST_ASSERT_EQUAL(0, apiserviceLocalModuleRegister(&secureModule));
  apiserviceLocalInit();
  apiserviceEndpointFreeze();
}

void tearDown(void) {}

// ---- Registration ----

void testEndpointIsRegisteredAndAlwaysReady(void) {
  ApiserviceEndpoint *endpoint = apiserviceLocalEndpoint();
  TEST_ASSERT_EQUAL_PTR(endpoint, apiserviceEndpointById(endpoint->id));
  TEST_ASSERT_EQUAL_STRING("cf:stm32", endpoint->path);
  TEST_ASSERT_EQUAL_UINT16(256u, endpoint->maxRequest);
  TEST_ASSERT_EQUAL_UINT16(256u, endpoint->maxResponse);
  TEST_ASSERT_TRUE(apiserviceEndpointIsReady(endpoint));
}

void testModuleRegistrationChecks(void) {
  apiserviceResetForTest();
  apiserviceLocalResetForTest();
  TEST_ASSERT_EQUAL(EINVAL, apiserviceLocalModuleRegister(NULL));

  ApiserviceLocalModule bad = testModule;
  bad.ns = "";
  TEST_ASSERT_EQUAL(EINVAL, apiserviceLocalModuleRegister(&bad));
  bad = testModule;
  bad.contract = NULL;
  TEST_ASSERT_EQUAL(EINVAL, apiserviceLocalModuleRegister(&bad));

  static const ApiserviceLocalPath commandWithGet[] = {
    {.name = "x", .get = getLevel, .command = doPing},
  };
  bad = testModule;
  bad.paths = commandWithGet;
  bad.pathCount = 1u;
  TEST_ASSERT_EQUAL(EINVAL, apiserviceLocalModuleRegister(&bad));
  static const ApiserviceLocalPath stateWithoutGet[] = {
    {.name = "x", .set = setLevel},
  };
  bad.paths = stateWithoutGet;
  TEST_ASSERT_EQUAL(EINVAL, apiserviceLocalModuleRegister(&bad));

  initTestModule();
  TEST_ASSERT_EQUAL(0, apiserviceLocalModuleRegister(&testModule));
  TEST_ASSERT_EQUAL(EEXIST, apiserviceLocalModuleRegister(&testModule));
  ApiserviceLocalModule sameNamespace = testModule;
  TEST_ASSERT_EQUAL(EEXIST, apiserviceLocalModuleRegister(&sameNamespace));

  apiserviceEndpointFreeze();
  ApiserviceLocalModule late = testModule;
  late.ns = "late";
  TEST_ASSERT_EQUAL(EBUSY, apiserviceLocalModuleRegister(&late));
}

// ---- meta.schema_module_count and meta.schema_module ----

void testSchemaModuleCountCountsTheModules(void) {
  request(APISERVICE_KIND_GET, "meta.schema_module_count", -1, NULL, 0u);
  const uint8_t expected = 2u;
  assertValue(APISERVICE_TYPE_U8, &expected, 1u);
}

void testSchemaModuleListsTheModulesInRegistrationOrder(void) {
  uint8_t index = 0u;
  request(APISERVICE_KIND_CMD, "meta.schema_module", APISERVICE_TYPE_U8, &index, 1u);
  const uint8_t test[] = {
    4u, 't', 'e', 's', 't',
    13u, 'b', 'i', 't', 'c', 'r', 'a', 'z', 'e', '.', 't', 'e', 's', 't',
    2u, 3u, 0x00,
  };
  assertValue(APISERVICE_TYPE_BYTES, test, sizeof(test));

  index = 1u;
  request(APISERVICE_KIND_CMD, "meta.schema_module", APISERVICE_TYPE_U8, &index, 1u);
  const uint8_t secure[] = {
    6u, 's', 'e', 'c', 'u', 'r', 'e',
    15u, 'b', 'i', 't', 'c', 'r', 'a', 'z', 'e', '.', 's', 'e', 'c', 'u', 'r', 'e',
    0u, 1u, APISERVICE_CONTRACT_TRUSTED_WRITE,
  };
  assertValue(APISERVICE_TYPE_BYTES, secure, sizeof(secure));
}

void testSchemaModuleChecksItsIndex(void) {
  const uint8_t index = 2u;
  request(APISERVICE_KIND_CMD, "meta.schema_module", APISERVICE_TYPE_U8, &index, 1u);
  assertError(APISERVICE_ERROR_INVALID_VALUE);
  TEST_ASSERT_EQUAL_MEMORY("index out of range", &response[4], response[3]);
  request(APISERVICE_KIND_CMD, "meta.schema_module", -1, NULL, 0u);
  assertError(APISERVICE_ERROR_INVALID_VALUE);
  const uint8_t wide[2] = {0u, 0u};
  request(APISERVICE_KIND_CMD, "meta.schema_module", APISERVICE_TYPE_U16, wide, 2u);
  assertError(APISERVICE_ERROR_INVALID_VALUE);
}

void testSchemaModulePathsHaveOnlyTheirOperation(void) {
  const uint8_t value = 1u;
  request(APISERVICE_KIND_SET, "meta.schema_module_count", APISERVICE_TYPE_U8, &value, 1u);
  assertError(APISERVICE_ERROR_OPERATION_NOT_SUPPORTED);
  request(APISERVICE_KIND_CMD, "meta.schema_module_count", -1, NULL, 0u);
  assertError(APISERVICE_ERROR_UNKNOWN_PATH);
  request(APISERVICE_KIND_GET, "meta.schema_module", -1, NULL, 0u);
  assertError(APISERVICE_ERROR_UNKNOWN_PATH);
  // The old table is gone.
  request(APISERVICE_KIND_GET, "meta.schema_modules", -1, NULL, 0u);
  assertError(APISERVICE_ERROR_UNKNOWN_PATH);
}

// ---- Trust ----

void testHandlersSeeTheTrustOfTheRequest(void) {
  requestTrusted = false;
  request(APISERVICE_KIND_CMD, "test.ping", -1, NULL, 0u);
  assertOk();
  TEST_ASSERT_FALSE(lastArgument.trusted);
  requestTrusted = true;
  request(APISERVICE_KIND_CMD, "test.ping", -1, NULL, 0u);
  assertOk();
  TEST_ASSERT_TRUE(lastArgument.trusted);
}

void testEndpointGivesTheFlagsOfItsNamespaces(void) {
  const ApiserviceEndpoint *endpoint = apiserviceLocalEndpoint();
  uint8_t flags = 0xffu;
  TEST_ASSERT_TRUE(apiserviceEndpointPathFlags(endpoint, (const uint8_t *)"secure.value", 12u,
                                               &flags));
  TEST_ASSERT_EQUAL_HEX8(APISERVICE_CONTRACT_TRUSTED_WRITE, flags);
  TEST_ASSERT_TRUE(apiserviceEndpointPathFlags(endpoint, (const uint8_t *)"test.level", 10u,
                                               &flags));
  TEST_ASSERT_EQUAL_HEX8(0u, flags);
  TEST_ASSERT_TRUE(apiserviceEndpointPathFlags(endpoint, (const uint8_t *)"meta.schema_module",
                                               18u, &flags));
  TEST_ASSERT_EQUAL_HEX8(0u, flags);
  // "secur" is not the namespace "secure".
  TEST_ASSERT_TRUE(apiserviceEndpointPathFlags(endpoint, (const uint8_t *)"secur.value", 11u,
                                               &flags));
  TEST_ASSERT_EQUAL_HEX8(0u, flags);
}

// ---- Operations ----

void testGetAndSetState(void) {
  const uint8_t value = 7u;
  request(APISERVICE_KIND_SET, "test.level", APISERVICE_TYPE_U8, &value, 1u);
  assertOk();
  request(APISERVICE_KIND_GET, "test.level", -1, NULL, 0u);
  assertValue(APISERVICE_TYPE_U8, &value, 1u);
}

void testSetOnReadOnlyPathIsNotSupported(void) {
  const uint8_t value[2] = {0u, 0u};
  request(APISERVICE_KIND_SET, "test.constant", APISERVICE_TYPE_U16, value, 2u);
  assertError(APISERVICE_ERROR_OPERATION_NOT_SUPPORTED);
}

void testCommandWithAndWithoutArgument(void) {
  request(APISERVICE_KIND_CMD, "test.ping", -1, NULL, 0u);
  assertOk();
  TEST_ASSERT_EQUAL_UINT(1u, commandCalls);
  TEST_ASSERT_FALSE(lastArgument.present);

  const uint8_t bytes[3] = {1u, 2u, 3u};
  request(APISERVICE_KIND_CMD, "test.ping", APISERVICE_TYPE_BYTES, bytes, 3u);
  assertOk();
  TEST_ASSERT_TRUE(lastArgument.present);
  TEST_ASSERT_EQUAL_HEX8(APISERVICE_TYPE_BYTES, lastArgument.type);
  TEST_ASSERT_EQUAL_UINT8(3u, lastArgument.length);

  const uint8_t word[4] = {1u, 2u, 3u, 4u};
  request(APISERVICE_KIND_CMD, "test.ping", APISERVICE_TYPE_I32, word, 4u);
  assertOk();
  TEST_ASSERT_EQUAL_HEX8(APISERVICE_TYPE_I32, lastArgument.type);
  TEST_ASSERT_EQUAL_UINT8(4u, lastArgument.length);
}

void testHandlerErrorCarriesItsDetail(void) {
  request(APISERVICE_KIND_CMD, "test.reject", -1, NULL, 0u);
  const uint8_t expected[] = {0x82, 0x42, APISERVICE_ERROR_COMMAND_REJECTED, 2u, 'n', 'o'};
  TEST_ASSERT_EQUAL_UINT(sizeof(expected), responseLength);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, response, sizeof(expected));
}

// ---- Path errors ----

void testUnknownPaths(void) {
  request(APISERVICE_KIND_GET, "test.nope", -1, NULL, 0u);
  assertError(APISERVICE_ERROR_UNKNOWN_PATH);
  request(APISERVICE_KIND_GET, "test", -1, NULL, 0u);
  assertError(APISERVICE_ERROR_UNKNOWN_PATH);
  request(APISERVICE_KIND_GET, "test.levelx", -1, NULL, 0u);
  assertError(APISERVICE_ERROR_UNKNOWN_PATH);
  request(APISERVICE_KIND_GET, "other.level", -1, NULL, 0u);
  assertError(APISERVICE_ERROR_UNKNOWN_PATH);
  request(APISERVICE_KIND_GET, "", -1, NULL, 0u);
  assertError(APISERVICE_ERROR_UNKNOWN_PATH);
}

void testOperationOnTheWrongPathKindIsAnUnknownPath(void) {
  request(APISERVICE_KIND_GET, "test.ping", -1, NULL, 0u);
  assertError(APISERVICE_ERROR_UNKNOWN_PATH);
  const uint8_t value = 1u;
  request(APISERVICE_KIND_SET, "test.ping", APISERVICE_TYPE_U8, &value, 1u);
  assertError(APISERVICE_ERROR_UNKNOWN_PATH);
  request(APISERVICE_KIND_CMD, "test.level", -1, NULL, 0u);
  assertError(APISERVICE_ERROR_UNKNOWN_PATH);
  TEST_ASSERT_EQUAL_UINT(0u, commandCalls);
}

// ---- Message errors ----

void testUnknownOperation(void) {
  const uint8_t message[] = {0x04, 0x42, 1u, 'x'};
  dispatch(message, sizeof(message));
  assertError(APISERVICE_ERROR_UNKNOWN_OPERATION);
  const uint8_t zero[] = {0x00, 0x42, 1u, 'x'};
  dispatch(zero, sizeof(zero));
  assertError(APISERVICE_ERROR_UNKNOWN_OPERATION);
}

void testMalformedMessages(void) {
  const uint8_t noPath[] = {APISERVICE_KIND_GET, 0x42};
  dispatch(noPath, sizeof(noPath));
  assertError(APISERVICE_ERROR_MALFORMED_MESSAGE);

  const uint8_t shortPath[] = {APISERVICE_KIND_GET, 0x42, 5u, 'a', 'b'};
  dispatch(shortPath, sizeof(shortPath));
  assertError(APISERVICE_ERROR_MALFORMED_MESSAGE);

  const uint8_t getWithValue[] = {APISERVICE_KIND_GET, 0x42, 10u,
                                  't', 'e', 's', 't', '.', 'l', 'e', 'v', 'e', 'l',
                                  APISERVICE_TYPE_U8, 1u, 0u};
  dispatch(getWithValue, sizeof(getWithValue));
  assertError(APISERVICE_ERROR_MALFORMED_MESSAGE);

  const uint8_t setWithoutValue[] = {APISERVICE_KIND_SET, 0x42, 10u,
                                     't', 'e', 's', 't', '.', 'l', 'e', 'v', 'e', 'l'};
  dispatch(setWithoutValue, sizeof(setWithoutValue));
  assertError(APISERVICE_ERROR_MALFORMED_MESSAGE);

  const uint8_t valueTooLong[] = {APISERVICE_KIND_SET, 0x42, 10u,
                                  't', 'e', 's', 't', '.', 'l', 'e', 'v', 'e', 'l',
                                  APISERVICE_TYPE_U8, 2u, 0u};
  dispatch(valueTooLong, sizeof(valueTooLong));
  assertError(APISERVICE_ERROR_MALFORMED_MESSAGE);

  const uint8_t trailing[] = {APISERVICE_KIND_SET, 0x42, 10u,
                              't', 'e', 's', 't', '.', 'l', 'e', 'v', 'e', 'l',
                              APISERVICE_TYPE_U8, 1u, 0u, 0u};
  dispatch(trailing, sizeof(trailing));
  assertError(APISERVICE_ERROR_MALFORMED_MESSAGE);

  const uint8_t halfTlv[] = {APISERVICE_KIND_CMD, 0x42, 9u,
                             't', 'e', 's', 't', '.', 'p', 'i', 'n', 'g',
                             APISERVICE_TYPE_U8};
  dispatch(halfTlv, sizeof(halfTlv));
  assertError(APISERVICE_ERROR_MALFORMED_MESSAGE);
  TEST_ASSERT_EQUAL_UINT(0u, commandCalls);
}

void testFixedSizeValueWithWrongLengthIsMalformed(void) {
  const uint8_t value[2] = {7u, 0u};
  request(APISERVICE_KIND_SET, "test.level", APISERVICE_TYPE_U8, value, 2u);
  assertError(APISERVICE_ERROR_MALFORMED_MESSAGE);
  request(APISERVICE_KIND_CMD, "test.ping", APISERVICE_TYPE_U32, value, 2u);
  assertError(APISERVICE_ERROR_MALFORMED_MESSAGE);
  TEST_ASSERT_EQUAL_UINT8(0u, level);
}

void testUnknownValueTypeIsUnsupported(void) {
  const uint8_t value = 7u;
  request(APISERVICE_KIND_SET, "test.level", 0x30, &value, 1u);
  assertError(APISERVICE_ERROR_UNSUPPORTED_VALUE_TYPE);
  request(APISERVICE_KIND_CMD, "test.ping", 0x30, &value, 1u);
  assertError(APISERVICE_ERROR_UNSUPPORTED_VALUE_TYPE);
  // An unknown type (0x22) is unsupported, whatever its length.
  const uint8_t word[4] = {1u, 2u, 3u, 4u};
  request(APISERVICE_KIND_CMD, "test.ping", 0x22, word, 4u);
  assertError(APISERVICE_ERROR_UNSUPPORTED_VALUE_TYPE);
  request(APISERVICE_KIND_CMD, "test.ping", 0x22, word, 2u);
  assertError(APISERVICE_ERROR_UNSUPPORTED_VALUE_TYPE);
  TEST_ASSERT_EQUAL_UINT(0u, commandCalls);
}

// ---- Through the router ----

typedef struct {
  unsigned calls;
  int status;
  size_t length;
} Completion;

static void recordComplete(ApiserviceRequest *request, int status, size_t length) {
  Completion *completion = request->user;
  completion->calls++;
  completion->status = status;
  completion->length = length;
}

void testRequestThroughTheRouterIsAnswered(void) {
  uint8_t buffer[64] = {APISERVICE_KIND_GET, 9u, 13u,
                        't', 'e', 's', 't', '.', 'c', 'o', 'n', 's', 't', 'a', 'n', 't'};
  Completion completion = {0};
  ApiserviceRequest req = {
    .response = buffer,
    .responseCapacity = sizeof(buffer),
    .complete = recordComplete,
    .user = &completion,
  };
  TEST_ASSERT_EQUAL(0, apiserviceSubmit(apiserviceLocalEndpoint(), &req, buffer, 16u));
  TEST_ASSERT_EQUAL_UINT(1u, completion.calls);
  TEST_ASSERT_EQUAL(0, completion.status);
  const uint8_t expected[] = {0x81, 9u, APISERVICE_TYPE_U16, 2u, 0x34, 0x12};
  TEST_ASSERT_EQUAL_UINT(sizeof(expected), completion.length);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, buffer, sizeof(expected));
}

/** Submit [kind, 7, path] and, when value is not NULL, a u8 TLV. */
static void submitThroughRouter(uint8_t kind, const char *path, const uint8_t *value,
                                bool trusted, Completion *completion, uint8_t *buffer,
                                size_t capacity) {
  size_t at = 0u;
  buffer[at++] = kind;
  buffer[at++] = 7u;
  buffer[at++] = (uint8_t)strlen(path);
  memcpy(&buffer[at], path, strlen(path));
  at += strlen(path);
  if (value != NULL) {
    buffer[at++] = APISERVICE_TYPE_U8;
    buffer[at++] = 1u;
    buffer[at++] = *value;
  }
  memset(completion, 0, sizeof(*completion));
  static ApiserviceRequest req;
  memset(&req, 0, sizeof(req));
  req.response = buffer;
  req.responseCapacity = capacity;
  req.complete = recordComplete;
  req.user = completion;
  req.trusted = trusted;
  TEST_ASSERT_EQUAL(0, apiserviceSubmit(apiserviceLocalEndpoint(), &req, buffer, at));
  TEST_ASSERT_EQUAL_UINT(1u, completion->calls);
  TEST_ASSERT_EQUAL(0, completion->status);
}

void testUntrustedWriteToATrustedWriteModuleIsDenied(void) {
  uint8_t buffer[64];
  Completion completion;
  const uint8_t value = 9u;
  submitThroughRouter(APISERVICE_KIND_SET, "secure.value", &value, false, &completion,
                      buffer, sizeof(buffer));
  TEST_ASSERT_EQUAL_HEX8(0x82, buffer[0]);
  TEST_ASSERT_EQUAL_HEX8(7u, buffer[1]);
  TEST_ASSERT_EQUAL_HEX8(APISERVICE_ERROR_ACCESS_DENIED, buffer[2]);
  submitThroughRouter(APISERVICE_KIND_CMD, "secure.go", NULL, false, &completion,
                      buffer, sizeof(buffer));
  TEST_ASSERT_EQUAL_HEX8(APISERVICE_ERROR_ACCESS_DENIED, buffer[2]);
  TEST_ASSERT_EQUAL_UINT(0u, secureCalls);
  TEST_ASSERT_EQUAL_UINT8(0u, secret);

  // Reading stays open, and a trusted request may write.
  submitThroughRouter(APISERVICE_KIND_GET, "secure.value", NULL, false, &completion,
                      buffer, sizeof(buffer));
  TEST_ASSERT_EQUAL_HEX8(0x81, buffer[0]);
  submitThroughRouter(APISERVICE_KIND_SET, "secure.value", &value, true, &completion,
                      buffer, sizeof(buffer));
  TEST_ASSERT_EQUAL_HEX8(0x80, buffer[0]);
  TEST_ASSERT_EQUAL_UINT8(9u, secret);
}

void testUntrustedWriteToOtherModulesPasses(void) {
  uint8_t buffer[64];
  Completion completion;
  const uint8_t value = 4u;
  submitThroughRouter(APISERVICE_KIND_SET, "test.level", &value, false, &completion,
                      buffer, sizeof(buffer));
  TEST_ASSERT_EQUAL_HEX8(0x80, buffer[0]);
  TEST_ASSERT_EQUAL_UINT8(4u, level);
  const uint8_t index = 1u;
  submitThroughRouter(APISERVICE_KIND_CMD, "meta.schema_module", &index, false, &completion,
                      buffer, sizeof(buffer));
  TEST_ASSERT_EQUAL_HEX8(0x81, buffer[0]);
}

void testServedRequestAndResponseAreCleared(void) {
  // A SET carries a value, and the VALUE of a GET another: neither stays in
  // the local endpoint's buffers once the originator has the response.
  uint8_t buffer[64] = {APISERVICE_KIND_SET, 3u, 10u,
                        't', 'e', 's', 't', '.', 'l', 'e', 'v', 'e', 'l',
                        APISERVICE_TYPE_U8, 1u, 0x5a};
  Completion completion = {0};
  ApiserviceRequest req = {
    .response = buffer,
    .responseCapacity = sizeof(buffer),
    .complete = recordComplete,
    .user = &completion,
  };
  TEST_ASSERT_EQUAL(0, apiserviceSubmit(apiserviceLocalEndpoint(), &req, buffer, 16u));
  TEST_ASSERT_EQUAL_UINT(1u, completion.calls);
  TEST_ASSERT_TRUE(apiserviceLocalBuffersAreClearForTest());

  const uint8_t get[] = {APISERVICE_KIND_GET, 4u, 10u,
                         't', 'e', 's', 't', '.', 'l', 'e', 'v', 'e', 'l'};
  memcpy(buffer, get, sizeof(get));
  TEST_ASSERT_EQUAL(0, apiserviceSubmit(apiserviceLocalEndpoint(), &req, buffer, sizeof(get)));
  const uint8_t expected[] = {0x81, 4u, APISERVICE_TYPE_U8, 1u, 0x5a};
  TEST_ASSERT_EQUAL_UINT(sizeof(expected), completion.length);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, buffer, sizeof(expected));
  TEST_ASSERT_TRUE(apiserviceLocalBuffersAreClearForTest());
}

// ---- Task hooks ----

void testStartAndPollsAtTheirPeriod(void) {
  apiserviceLocalStartForTest();
  TEST_ASSERT_EQUAL_UINT(1u, starts);
  apiserviceLocalPollForTest(0u);
  TEST_ASSERT_EQUAL_UINT(1u, polls);
  apiserviceLocalPollForTest(99u);
  TEST_ASSERT_EQUAL_UINT(1u, polls);
  apiserviceLocalPollForTest(100u);
  TEST_ASSERT_EQUAL_UINT(2u, polls);
  apiserviceLocalPollForTest(150u);
  TEST_ASSERT_EQUAL_UINT(2u, polls);
}

void testDispatchIntoATooSmallBufferAnswersNothing(void) {
  const uint8_t message[] = {APISERVICE_KIND_GET, 0x42, 1u, 'x'};
  uint8_t small[3] = {0xee, 0xee, 0xee};
  TEST_ASSERT_EQUAL_UINT(0u, apiserviceLocalDispatch(message, sizeof(message), true, small,
                                                      sizeof(small)));
  TEST_ASSERT_EQUAL_HEX8(0xee, small[0]);
}
