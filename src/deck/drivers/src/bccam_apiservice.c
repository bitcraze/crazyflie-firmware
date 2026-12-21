/**
 * Camera Deck API Service endpoint: adapts the link API Service
 * (syslink2_apiservice_*) to the API Service router's ApiserviceEndpointOps.
 *
 * The router gives every request in flight on this endpoint a unique wire ID
 * in byte 1. The link service reports a raw completion with only that ID,
 * through a callback without context, so a small table maps the wire ID back
 * to the router's request. The raw response already is an API Service response
 * with the wire ID in byte 1, so it goes to the router as is.
 */
#include "bccam_apiservice.h"

#include <errno.h>
#include <stddef.h>
#include <string.h>

#include "FreeRTOS.h"
#include "autoconf.h"
#include "task.h"

#include "syslink2_apiservice_request_queue.h"
#include "syslink2_apiservice.h"
#include "syslink2_apiservice_types.h"

/*
 * find_contract() hands the router what the probe kept. A shorter ID limit
 * here would make contracts the store accepts unfindable on the deck, and a
 * longer namespace would not fit ApiserviceContract.
 */
_Static_assert(BCCAM_UART_APISERVICE_CONTRACT_ID_MAX_LEN == APISERVICE_CONTRACT_ID_MAX_LENGTH,
               "the deck keeps every contract ID the router can look up");
_Static_assert(BCCAM_UART_APISERVICE_NAMESPACE_MAX_LEN == APISERVICE_CONTRACT_NAMESPACE_MAX_LENGTH,
               "a namespace the deck keeps fits ApiserviceContract");

/** At most queue + outstanding requests live in the link service. */
#define BCCAM_APISERVICE_PENDING (SYSLINK2_APISERVICE_REQUEST_QUEUE_LENGTH + 1u)

/*
 * The router's originators can all have requests in flight on this endpoint
 * at once: every slot of the CRTP bridge, and the one step API storage sends
 * at a time. The link must take them all, or a replay step sent while a
 * client fills the bridge fails with ENOBUFS. The check lives here, as the
 * bridge and the store do not know which endpoints exist.
 */
#ifdef CONFIG_CRTP_APISERVICE
#define BCCAM_APISERVICE_BRIDGE_IN_FLIGHT CONFIG_CRTP_APISERVICE_SLOTS
#else
#define BCCAM_APISERVICE_BRIDGE_IN_FLIGHT 0
#endif
#ifdef CONFIG_APISERVICE_STORAGE
#define BCCAM_APISERVICE_STORAGE_IN_FLIGHT 1
#else
#define BCCAM_APISERVICE_STORAGE_IN_FLIGHT 0
#endif
_Static_assert(BCCAM_APISERVICE_BRIDGE_IN_FLIGHT + BCCAM_APISERVICE_STORAGE_IN_FLIGHT <=
                 BCCAM_APISERVICE_PENDING,
               "CRTP_APISERVICE_SLOTS, plus 1 with API storage, must not exceed the "
               "Camera Deck link's requests in flight");

typedef struct {
  ApiserviceRequest *request;
  uint8_t wire_id;
} pending_t;

static pending_t pending[BCCAM_APISERVICE_PENDING];

static bool is_ready(const ApiserviceEndpoint *endpoint);
static int submit(const ApiserviceEndpoint *endpoint, ApiserviceRequest *request,
                  const uint8_t *message, size_t length);
static bool namespace_flags(const ApiserviceEndpoint *endpoint, const uint8_t *ns,
                            size_t length, uint8_t *flags);
static bool find_contract(const ApiserviceEndpoint *endpoint, const uint8_t *id,
                          size_t length, ApiserviceContract *contract);

static const ApiserviceEndpointOps ops = {
  .isReady = is_ready,
  .submit = submit,
  .namespaceFlags = namespace_flags,
  .findContract = find_contract,
};

static ApiserviceEndpoint endpoint = {
  .path = BCCAM_APISERVICE_ENDPOINT_PATH,
  .ops = &ops,
  .maxRequest = SYSLINK2_APISERVICE_FRAME_MAX_LEN,
  .maxResponse = SYSLINK2_APISERVICE_FRAME_MAX_LEN,
};

static bool pending_add(ApiserviceRequest *request, uint8_t wire_id) {
  bool added = false;
  taskENTER_CRITICAL();
  for (size_t i = 0; i < BCCAM_APISERVICE_PENDING; i++) {
    if (pending[i].request == NULL) {
      pending[i].request = request;
      pending[i].wire_id = wire_id;
      added = true;
      break;
    }
  }
  taskEXIT_CRITICAL();
  return added;
}

static ApiserviceRequest *pending_remove(uint8_t wire_id) {
  ApiserviceRequest *request = NULL;
  taskENTER_CRITICAL();
  for (size_t i = 0; i < BCCAM_APISERVICE_PENDING; i++) {
    if (pending[i].request != NULL && pending[i].wire_id == wire_id) {
      request = pending[i].request;
      pending[i].request = NULL;
      break;
    }
  }
  taskEXIT_CRITICAL();
  return request;
}

/** Runs in the API Service task. */
static void on_complete_raw(syslink2_apiservice_outcome_t outcome,
                            uint8_t user_request_id, const uint8_t *data,
                            uint8_t len) {
  ApiserviceRequest *request = pending_remove(user_request_id);
  if (request == NULL) {
    return;
  }
  int status;
  switch (outcome) {
    case SYSLINK2_APISERVICE_OUTCOME_OK:
    case SYSLINK2_APISERVICE_OUTCOME_VALUE:
    case SYSLINK2_APISERVICE_OUTCOME_ERROR:
      status = 0;
      break;
    case SYSLINK2_APISERVICE_OUTCOME_NOT_READY:
      status = ENOTCONN;
      break;
    case SYSLINK2_APISERVICE_OUTCOME_ABORTED:
      status = ECONNRESET;
      break;
    case SYSLINK2_APISERVICE_OUTCOME_TIMEOUT:
      status = ETIMEDOUT;
      break;
    case SYSLINK2_APISERVICE_OUTCOME_PROTOCOL_ERROR:
      status = EPROTO;
      break;
    case SYSLINK2_APISERVICE_OUTCOME_SEND_FAILED:
    default:
      status = EIO;
      break;
  }
  apiserviceRequestComplete(request, status, status == 0 ? data : NULL,
                         status == 0 ? len : 0u);
}

static bool is_ready(const ApiserviceEndpoint *ep) {
  (void)ep;
  return syslink2_apiservice_is_ready();
}

/** From the contracts the runtime's probe read; unknown while not ready. */
static bool namespace_flags(const ApiserviceEndpoint *ep, const uint8_t *ns,
                            size_t length, uint8_t *flags) {
  (void)ep;
  return syslink2_apiservice_namespace_flags(ns, length, flags);
}

/** From the contracts the runtime's probe read; not found while not ready. */
static bool find_contract(const ApiserviceEndpoint *ep, const uint8_t *id,
                          size_t length, ApiserviceContract *contract) {
  (void)ep;
  bccam_uart_apiservice_contract_t found;
  if (!syslink2_apiservice_find_contract(id, length, &found) ||
      found.namespace_len > sizeof(contract->ns)) {
    return false;
  }
  memcpy(contract->ns, found.namespace, found.namespace_len);
  contract->nsLength = found.namespace_len;
  contract->major = found.major;
  contract->minor = found.minor;
  contract->flags = found.flags;
  return true;
}

static int submit(const ApiserviceEndpoint *ep, ApiserviceRequest *request,
                  const uint8_t *message, size_t length) {
  (void)ep;
  if (length > SYSLINK2_APISERVICE_FRAME_MAX_LEN) {
    return EMSGSIZE;
  }
  // Before submitting: the API Service task may complete the request before
  // submit_raw() returns.
  if (!pending_add(request, message[1])) {
    return ENOBUFS;
  }
  switch (syslink2_apiservice_submit_raw(message, (uint8_t)length,
                                              on_complete_raw)) {
    case SYSLINK2_APISERVICE_SUBMIT_ACCEPTED:
      return 0;
    case SYSLINK2_APISERVICE_SUBMIT_QUEUE_FULL:
      pending_remove(message[1]);
      return ENOBUFS;
    case SYSLINK2_APISERVICE_SUBMIT_INVALID:
      pending_remove(message[1]);
      return EINVAL;
    case SYSLINK2_APISERVICE_SUBMIT_NOT_INITIALIZED:
    default:
      pending_remove(message[1]);
      return ENOTCONN;
  }
}

/** Runs in the API Service task. */
static void on_unsolicited(const uint8_t *data, uint8_t len) {
  apiserviceEndpointNotify(&endpoint, data, len);
}

int bccam_apiservice_init(void) {
  const int result = apiserviceEndpointRegister(&endpoint);
  if (result == 0) {
    syslink2_apiservice_set_unsolicited_handler(on_unsolicited);
  }
  return result;
}

ApiserviceEndpoint *bccam_apiservice_endpoint(void) {
  return &endpoint;
}

#if defined(UNIT_TEST) || defined(UNIT_TEST_MODE)
void bccam_apiservice_test_reset(void) {
  for (size_t i = 0; i < BCCAM_APISERVICE_PENDING; i++) {
    pending[i].request = NULL;
  }
}
#endif
