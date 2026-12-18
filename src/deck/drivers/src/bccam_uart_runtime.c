#include "bccam_uart_runtime.h"

#include <stddef.h>
#include <string.h>

#if !defined(UNIT_TEST) && !defined(UNIT_TEST_MODE)
#include "FreeRTOS.h"
#include "task.h"
/* Protects apiservice_mailbox, shared by the API Service task and bcCamUartTask. */
#define APISERVICE_MAILBOX_LOCK() taskENTER_CRITICAL()
#define APISERVICE_MAILBOX_UNLOCK() taskEXIT_CRITICAL()
#else
#define APISERVICE_MAILBOX_LOCK()
#define APISERVICE_MAILBOX_UNLOCK()
#endif

#define APISERVICE_MAX_GRANTS_PENDING 127u

/*
 * The probe reads the deck's contracts: GET meta.contract_count with
 * request ID 0, then CMD meta.contract <u8 i> with request ID i + 1, one
 * request at a time.
 */
static const char apiservice_count_path[] = "meta.contract_count";
static const char apiservice_entry_path[] = "meta.contract";

/** Bytes of an entry around its strings: ns_len, id_len, major, minor, flags. */
#define APISERVICE_ENTRY_FIXED_BYTES 5u
/** Longest probe request: kind, request ID, path_len, path, and a u8 TLV. */
#define APISERVICE_PROBE_REQUEST_MAX 32u
_Static_assert(3u + sizeof(apiservice_count_path) - 1u <= APISERVICE_PROBE_REQUEST_MAX &&
               3u + sizeof(apiservice_entry_path) - 1u + 3u <= APISERVICE_PROBE_REQUEST_MAX,
               "the probe requests must fit their buffer");

static void set_last_error(bccam_uart_runtime_t *runtime, int result) {
  if (runtime != NULL && result != BCCAM_UART_OK) {
    runtime->last_error = result;
  }
}

static bool temporary_result(int result) {
  return result == BCCAM_UART_ERR_TRANSACTION_BUSY ||
         result == BCCAM_UART_ERR_NO_CREDIT;
}

/** Empty the API Service mailbox and publish not ready. */
static void clear_apiservice_mailbox(bccam_uart_runtime_t *runtime) {
  bccam_uart_apiservice_mailbox_t *mailbox = &runtime->apiservice_mailbox;
  APISERVICE_MAILBOX_LOCK();
  if (mailbox->ready) {
    mailbox->ready_lost_unobserved = true;
  }
  mailbox->ready = false;
  mailbox->payload_mtu = 0u;
  mailbox->grants_pending = 0u;
  mailbox->tx_full = false;
  mailbox->rx_full = false;
  APISERVICE_MAILBOX_UNLOCK();
}

static void clear_apiservice_state(bccam_uart_runtime_t *runtime) {
  clear_apiservice_mailbox(runtime);
  runtime->apiservice_bound = false;
  runtime->apiservice_id = 0u;
  runtime->apiservice_rx_credit_opened = false;
  runtime->apiservice_request_sent = false;
  runtime->apiservice_probe_done = false;
  runtime->apiservice_rx_release_pending = false;
  runtime->apiservice_rx_malformed = 0u;
  runtime->apiservice_contract_count_known = false;
  runtime->apiservice_contracts_declared = 0u;
  runtime->apiservice_contract_count = 0u;
  runtime->apiservice_refusal = BCCAM_UART_APISERVICE_REFUSAL_NONE;
  memset(runtime->apiservice_contracts, 0, sizeof(runtime->apiservice_contracts));
}

static void reset_runtime_session(bccam_uart_runtime_t *runtime) {
  runtime->next_descriptor_ordinal = 0u;
  clear_apiservice_state(runtime);
  runtime->apiservice_mailbox.closed = false;
  bccam_uart_frame_parser_configure(&runtime->parser,
                                    BCCAM_UART_LINK_VERSION_1,
                                    BCCAM_UART_BOOTSTRAP_PAYLOAD_MTU);
}

static void sync_parser_counters(bccam_uart_runtime_t *runtime) {
  runtime->link.counters.rx_crc_errors = runtime->parser.rx_crc_errors;
  runtime->link.counters.rx_length_errors = runtime->parser.rx_length_errors;
  runtime->link.counters.rx_version_errors = runtime->parser.rx_version_errors;
  runtime->link.counters.rx_resyncs = runtime->parser.rx_resyncs;
}

static bool contains_nul(const uint8_t *data, uint8_t len) {
  for (uint8_t i = 0u; i < len; i++) {
    if (data[i] == 0u) {
      return true;
    }
  }
  return false;
}

/** Build the next probe request. @return its length. */
static uint16_t build_probe_request(const bccam_uart_runtime_t *runtime,
                                    uint8_t *out) {
  uint16_t at = 0u;
  if (!runtime->apiservice_contract_count_known) {
    const uint8_t path_len = sizeof(apiservice_count_path) - 1u;
    out[at++] = SYSLINK2_APISERVICE_KIND_GET;
    out[at++] = 0u;
    out[at++] = path_len;
    memcpy(&out[at], apiservice_count_path, path_len);
    return (uint16_t)(at + path_len);
  }
  const uint8_t path_len = sizeof(apiservice_entry_path) - 1u;
  out[at++] = SYSLINK2_APISERVICE_KIND_CMD;
  out[at++] = (uint8_t)(runtime->apiservice_contract_count + 1u);
  out[at++] = path_len;
  memcpy(&out[at], apiservice_entry_path, path_len);
  at = (uint16_t)(at + path_len);
  out[at++] = SYSLINK2_APISERVICE_TYPE_U8;
  out[at++] = 1u;
  out[at++] = runtime->apiservice_contract_count;
  return at;
}

static uint8_t probe_request_id(const bccam_uart_runtime_t *runtime) {
  return runtime->apiservice_contract_count_known ?
    (uint8_t)(runtime->apiservice_contract_count + 1u) : 0u;
}

typedef enum {
  /** Not an answer to the request in flight: dropped, the probe waits on. */
  PROBE_ANSWER_UNEXPECTED = 0,
  /** Read: the probe asks for the next entry. */
  PROBE_ANSWER_NEXT,
  /** The last entry, or a count of 0, was read. */
  PROBE_ANSWER_DONE,
  /** The deck is refused, see apiservice_refusal. */
  PROBE_ANSWER_REFUSED,
} probe_answer_t;

static probe_answer_t refuse(bccam_uart_runtime_t *runtime,
                             bccam_uart_apiservice_refusal_t refusal) {
  runtime->apiservice_refusal = refusal;
  return PROBE_ANSWER_REFUSED;
}

static probe_answer_t contract_read(bccam_uart_runtime_t *runtime) {
  return runtime->apiservice_contract_count >= runtime->apiservice_contracts_declared ?
    PROBE_ANSWER_DONE : PROBE_ANSWER_NEXT;
}

/** data[0..len): [ns_len, ns, id_len, id, major, minor, flags]. */
static probe_answer_t parse_contract_entry(bccam_uart_runtime_t *runtime,
                                           const uint8_t *data, uint8_t len) {
  if (len < APISERVICE_ENTRY_FIXED_BYTES) {
    return refuse(runtime, BCCAM_UART_APISERVICE_REFUSAL_MALFORMED);
  }
  const uint8_t ns_len = data[0];
  if ((uint16_t)1u + ns_len + 1u > len) {
    return refuse(runtime, BCCAM_UART_APISERVICE_REFUSAL_MALFORMED);
  }
  const uint8_t id_len = data[1u + ns_len];
  if (ns_len == 0u || id_len == 0u ||
      (uint16_t)ns_len + id_len + APISERVICE_ENTRY_FIXED_BYTES != len ||
      contains_nul(&data[1], ns_len) ||
      contains_nul(&data[2u + ns_len], id_len)) {
    return refuse(runtime, BCCAM_UART_APISERVICE_REFUSAL_MALFORMED);
  }
  if (ns_len > BCCAM_UART_APISERVICE_NAMESPACE_MAX_LEN) {
    return refuse(runtime, BCCAM_UART_APISERVICE_REFUSAL_NAMESPACE_TOO_LONG);
  }
  for (uint8_t i = 0u; i < runtime->apiservice_contract_count; i++) {
    const bccam_uart_apiservice_contract_t *other = &runtime->apiservice_contracts[i];
    if (other->namespace_len == ns_len &&
        memcmp(other->namespace, &data[1], ns_len) == 0) {
      return refuse(runtime, BCCAM_UART_APISERVICE_REFUSAL_MALFORMED);
    }
  }
  bccam_uart_apiservice_contract_t *contract =
    &runtime->apiservice_contracts[runtime->apiservice_contract_count];
  memset(contract, 0, sizeof(*contract));
  memcpy(contract->namespace, &data[1], ns_len);
  contract->namespace_len = ns_len;
  if (id_len <= BCCAM_UART_APISERVICE_CONTRACT_ID_MAX_LEN) {
    memcpy(contract->id, &data[2u + ns_len], id_len);
    contract->id_len = id_len;
  }
  const uint8_t *version = &data[2u + ns_len + id_len];
  contract->major = version[0];
  contract->minor = version[1];
  contract->flags = version[2];
  runtime->apiservice_contract_count++;
  return contract_read(runtime);
}

static probe_answer_t handle_probe_answer(bccam_uart_runtime_t *runtime,
                                          const uint8_t *payload,
                                          uint16_t payload_len) {
  if (payload_len < 2u || payload[1] != probe_request_id(runtime)) {
    return PROBE_ANSWER_UNEXPECTED;
  }
  if (payload[0] == SYSLINK2_APISERVICE_KIND_ERROR) {
    return refuse(runtime, BCCAM_UART_APISERVICE_REFUSAL_ERROR_ANSWER);
  }
  if (payload[0] != SYSLINK2_APISERVICE_KIND_VALUE) {
    return PROBE_ANSWER_UNEXPECTED;
  }
  if (payload_len < 4u || payload_len != (uint16_t)(4u + payload[3])) {
    return refuse(runtime, BCCAM_UART_APISERVICE_REFUSAL_MALFORMED);
  }
  const uint8_t *data = &payload[4];
  if (!runtime->apiservice_contract_count_known) {
    if (payload[2] != SYSLINK2_APISERVICE_TYPE_U8 || payload[3] != 1u) {
      return refuse(runtime, BCCAM_UART_APISERVICE_REFUSAL_MALFORMED);
    }
    runtime->apiservice_contract_count_known = true;
    runtime->apiservice_contracts_declared = data[0];
    if (data[0] > BCCAM_UART_APISERVICE_MAX_CONTRACTS) {
      return refuse(runtime, BCCAM_UART_APISERVICE_REFUSAL_TOO_MANY_CONTRACTS);
    }
    return contract_read(runtime);
  }
  if (payload[2] != SYSLINK2_APISERVICE_TYPE_BYTES) {
    return refuse(runtime, BCCAM_UART_APISERVICE_REFUSAL_MALFORMED);
  }
  return parse_contract_entry(runtime, data, payload[3]);
}

static void refresh_apiservice_binding(bccam_uart_runtime_t *runtime) {
  bccam_uart_service_descriptor_t descriptor;
  if (!bccam_uart_link_apiservice_binding(&runtime->link, &descriptor)) {
    runtime->apiservice_bound = false;
    runtime->apiservice_id = 0u;
    return;
  }
  if (!runtime->apiservice_bound ||
      runtime->apiservice_id != descriptor.handle) {
    const uint16_t malformed = runtime->apiservice_rx_malformed;
    clear_apiservice_state(runtime);
    runtime->apiservice_rx_malformed = malformed;
  }
  runtime->apiservice_bound = true;
  runtime->apiservice_id = descriptor.handle;
}

/** Resolve the compatible Console handle bound in the current Link session. */
static bool console_service_id(const bccam_uart_runtime_t *runtime,
                               uint8_t *service_id)
{
  bccam_uart_service_descriptor_t descriptor;
  if (runtime == NULL ||
      !bccam_uart_link_console_binding(&runtime->link, &descriptor)) {
    return false;
  }
  if (service_id != NULL) {
    *service_id = descriptor.handle;
  }
  return true;
}

void bccam_uart_runtime_init(bccam_uart_runtime_t *runtime) {
  if (runtime == NULL) {
    return;
  }
  memset(runtime, 0, sizeof(*runtime));
  bccam_uart_link_init(&runtime->link);
  bccam_uart_frame_parser_init(&runtime->parser,
                               BCCAM_UART_BOOTSTRAP_PAYLOAD_MTU);
  runtime->last_error = BCCAM_UART_OK;
}

static int begin_new_session(bccam_uart_runtime_t *runtime) {
  reset_runtime_session(runtime);
  runtime->restart_requested = false;
  const int result = bccam_uart_link_start_establishment(&runtime->link);
  set_last_error(runtime, result);
  return result;
}

int bccam_uart_runtime_on_firmware_boot(bccam_uart_runtime_t *runtime) {
  if (runtime == NULL) {
    return BCCAM_UART_ERR_BAD_ARGUMENT;
  }
  bccam_uart_link_init(&runtime->link);
  runtime->last_error = BCCAM_UART_OK;
  return begin_new_session(runtime);
}

int bccam_uart_runtime_reestablish(bccam_uart_runtime_t *runtime) {
  if (runtime == NULL) {
    return BCCAM_UART_ERR_BAD_ARGUMENT;
  }
  (void)bccam_uart_link_clear_fault(&runtime->link);
  return begin_new_session(runtime);
}

int bccam_uart_runtime_retry_establishment(bccam_uart_runtime_t *runtime) {
  if (runtime == NULL) {
    return BCCAM_UART_ERR_BAD_ARGUMENT;
  }
  if (runtime->link.pending != BCCAM_UART_PENDING_ESTABLISH ||
      runtime->link.tx_pending) {
    return BCCAM_UART_OK;
  }
  const int result = bccam_uart_link_start_establishment(&runtime->link);
  set_last_error(runtime, result);
  return result;
}

void bccam_uart_runtime_on_bootloader_enter(bccam_uart_runtime_t *runtime) {
  if (runtime == NULL) {
    return;
  }
  bccam_uart_link_init(&runtime->link);
  reset_runtime_session(runtime);
  runtime->restart_requested = false;
  runtime->last_error = BCCAM_UART_OK;
}

static int receive_frame(bccam_uart_runtime_t *runtime,
                         const bccam_uart_frame_t *frame) {
  const bccam_uart_link_state_t before = runtime->link.state;
  const int result = bccam_uart_link_receive_unit(&runtime->link,
                                                   frame->link_version,
                                                   frame->service,
                                                   frame->payload,
                                                   frame->payload_len);
  if (result == BCCAM_UART_OK) {
    if (bccam_uart_link_boot_notice_received(&runtime->link)) {
      reset_runtime_session(runtime);
      runtime->restart_requested = true;
    } else if (before != BCCAM_UART_LINK_ACTIVE &&
               runtime->link.state == BCCAM_UART_LINK_ACTIVE) {
      bccam_uart_frame_parser_configure(&runtime->parser,
                                        runtime->link.active_link_version,
                                        runtime->link.negotiated_payload);
    }
    refresh_apiservice_binding(runtime);
  }
  set_last_error(runtime, result);
  return result;
}

int bccam_uart_runtime_receive_byte(bccam_uart_runtime_t *runtime, uint8_t byte) {
  if (runtime == NULL) {
    return BCCAM_UART_ERR_BAD_ARGUMENT;
  }
  bccam_uart_frame_t frame;
  bool ready = false;
  const int result = bccam_uart_frame_parser_feed(&runtime->parser, byte,
                                                   &frame, &ready);
  runtime->rx_bytes++;
  sync_parser_counters(runtime);
  if (result != BCCAM_UART_OK) {
    if (runtime->link.state == BCCAM_UART_LINK_ACTIVE) {
      (void)bccam_uart_link_enter_fault(&runtime->link);
    }
    set_last_error(runtime, result);
    return result;
  }
  return ready ? receive_frame(runtime, &frame) : BCCAM_UART_OK;
}

int bccam_uart_runtime_on_raw_frame(bccam_uart_runtime_t *runtime,
                                    const uint8_t *raw,
                                    uint16_t raw_len) {
  if (runtime == NULL || raw == NULL) {
    return BCCAM_UART_ERR_BAD_ARGUMENT;
  }
  bccam_uart_frame_parser_t parser;
  bccam_uart_frame_t frame;
  bool ready = false;
  const uint8_t version = runtime->link.state == BCCAM_UART_LINK_ACTIVE ?
    runtime->link.active_link_version : BCCAM_UART_LINK_VERSION_1;
  const uint16_t mtu = runtime->link.state == BCCAM_UART_LINK_ACTIVE ?
    runtime->link.negotiated_payload : BCCAM_UART_BOOTSTRAP_PAYLOAD_MTU;
  bccam_uart_frame_parser_init(&parser, mtu);
  bccam_uart_frame_parser_configure(&parser, version, mtu);
  int result = BCCAM_UART_OK;
  for (uint16_t i = 0u; i < raw_len; i++) {
    result = bccam_uart_frame_parser_feed(&parser, raw[i], &frame, &ready);
    if (result != BCCAM_UART_OK) {
      break;
    }
    if (ready && i != raw_len - 1u) {
      result = BCCAM_UART_ERR_BAD_LENGTH;
      ready = false;
      break;
    }
  }
  runtime->rx_bytes = (uint16_t)(runtime->rx_bytes + raw_len);
  if (result == BCCAM_UART_OK && !ready) {
    result = BCCAM_UART_ERR_BAD_LENGTH;
  }
  if (result != BCCAM_UART_OK) {
    runtime->link.counters.rx_crc_errors += parser.rx_crc_errors;
    runtime->link.counters.rx_length_errors += parser.rx_length_errors;
    runtime->link.counters.rx_version_errors += parser.rx_version_errors;
    runtime->link.counters.rx_resyncs += parser.rx_resyncs;
    if (runtime->link.state == BCCAM_UART_LINK_ACTIVE) {
      (void)bccam_uart_link_enter_fault(&runtime->link);
    }
    set_last_error(runtime, result);
    return result;
  }
  return receive_frame(runtime, &frame);
}

int bccam_uart_runtime_on_rx_fault(bccam_uart_runtime_t *runtime,
                                   bccam_uart_rx_fault_t fault) {
  (void)fault;
  if (runtime == NULL) {
    return BCCAM_UART_ERR_BAD_ARGUMENT;
  }
  if (runtime->link.state != BCCAM_UART_LINK_ACTIVE) {
    return BCCAM_UART_OK;
  }
  const int result = bccam_uart_link_enter_fault(&runtime->link);
  set_last_error(runtime, result);
  return result;
}

int bccam_uart_runtime_flush_tx(bccam_uart_runtime_t *runtime,
                                bccam_uart_runtime_send_t send,
                                void *send_context) {
  if (runtime == NULL || send == NULL) {
    return BCCAM_UART_ERR_BAD_ARGUMENT;
  }
  const bool had_pending_unit = runtime->link.tx_pending;
  uint8_t version = 0u;
  uint8_t service = 0u;
  uint8_t payload[BCCAM_UART_NORMAL_MAX_PAYLOAD];
  uint16_t payload_len = 0u;
  int result = bccam_uart_link_take_tx_unit(&runtime->link, &version, &service,
                                            payload, sizeof(payload),
                                            &payload_len);
  if (result != BCCAM_UART_OK || !had_pending_unit) {
    set_last_error(runtime, result);
    return result;
  }
  uint8_t frame[BCCAM_UART_FRAME_MAX_ENCODED_SIZE];
  size_t frame_len = 0u;
  result = bccam_uart_frame_encode_version(version, service, payload, payload_len,
                                           frame, sizeof(frame), &frame_len);
  if (result != BCCAM_UART_OK) {
    (void)bccam_uart_link_enter_fault(&runtime->link);
    set_last_error(runtime, result);
    return result;
  }
  if (!send(send_context, frame, (uint32_t)frame_len)) {
    result = bccam_uart_link_note_tx_failure(&runtime->link);
    set_last_error(runtime, result);
    return result;
  }
  runtime->tx_bytes = (uint16_t)(runtime->tx_bytes + frame_len);
  runtime->tx_flushes++;
  return BCCAM_UART_OK;
}

int bccam_uart_runtime_pump_tx(bccam_uart_runtime_t *runtime,
                               bccam_uart_runtime_send_t send,
                               void *send_context) {
  return bccam_uart_runtime_flush_tx(runtime, send, send_context);
}

static bool ordinal_seen(const bccam_uart_link_endpoint_t *link, uint8_t ordinal) {
  return (link->seen_ordinals[ordinal >> 3] &
          (uint8_t)(1u << (ordinal & 7u))) != 0u;
}

static int release_apiservice_rx(bccam_uart_runtime_t *runtime) {
  const int result = bccam_uart_link_release_rx_slot(
    &runtime->link, runtime->apiservice_id);
  if (result == BCCAM_UART_OK) {
    runtime->apiservice_rx_release_pending = false;
    return BCCAM_UART_OK;
  }
  if (temporary_result(result)) {
    return BCCAM_UART_OK;
  }
  set_last_error(runtime, result);
  return result;
}

int bccam_uart_runtime_step_apiservice_probe(bccam_uart_runtime_t *runtime) {
  if (runtime == NULL) {
    return BCCAM_UART_ERR_BAD_ARGUMENT;
  }
  if (runtime->link.state == BCCAM_UART_LINK_FAULT) {
    return BCCAM_UART_OK;
  }
  if (runtime->link.state == BCCAM_UART_LINK_INACTIVE) {
    if (runtime->restart_requested &&
        runtime->link.pending == BCCAM_UART_PENDING_NONE &&
        !runtime->link.tx_pending) {
      runtime->restart_requested = false;
      bccam_uart_link_clear_boot_notice(&runtime->link);
      const int result = bccam_uart_link_start_establishment(&runtime->link);
      set_last_error(runtime, result);
      return result;
    }
    return BCCAM_UART_OK;
  }
  if (runtime->link.pending != BCCAM_UART_PENDING_NONE ||
      runtime->link.tx_pending) {
    return BCCAM_UART_OK;
  }
  if (!runtime->link.service_count_known) {
    const int result = bccam_uart_link_start_service_count(&runtime->link);
    set_last_error(runtime, result);
    return result;
  }
  while (runtime->next_descriptor_ordinal < runtime->link.service_count &&
         ordinal_seen(&runtime->link, runtime->next_descriptor_ordinal)) {
    runtime->next_descriptor_ordinal++;
  }
  if (runtime->next_descriptor_ordinal < runtime->link.service_count) {
    const int result = bccam_uart_link_start_service_descriptor(
      &runtime->link, runtime->next_descriptor_ordinal);
    set_last_error(runtime, result);
    return result;
  }
  refresh_apiservice_binding(runtime);
  if (!bccam_uart_link_catalog_complete(&runtime->link) ||
      !runtime->apiservice_bound) {
    return BCCAM_UART_OK;
  }
  if (runtime->apiservice_rx_release_pending) {
    const int result = release_apiservice_rx(runtime);
    if (result != BCCAM_UART_OK || runtime->apiservice_rx_release_pending) {
      return result;
    }
  }
  if (runtime->apiservice_probe_done ||
      runtime->apiservice_refusal != BCCAM_UART_APISERVICE_REFUSAL_NONE) {
    return BCCAM_UART_OK;
  }
  if (!runtime->apiservice_rx_credit_opened) {
    const int result = bccam_uart_link_send_credit_update(
      &runtime->link, runtime->apiservice_id, 1u);
    if (result == BCCAM_UART_OK) {
      runtime->apiservice_rx_credit_opened = true;
      return BCCAM_UART_OK;
    }
    if (temporary_result(result)) {
      return BCCAM_UART_OK;
    }
    set_last_error(runtime, result);
    return result;
  }
  if (!runtime->apiservice_request_sent &&
      bccam_uart_link_get_tx_credit(&runtime->link,
                                    runtime->apiservice_id) > 0u) {
    uint8_t request[APISERVICE_PROBE_REQUEST_MAX];
    const uint16_t request_len = build_probe_request(runtime, request);
    const int result = bccam_uart_link_send_normal(
      &runtime->link, runtime->apiservice_id, request, request_len);
    if (result == BCCAM_UART_OK) {
      runtime->apiservice_request_sent = true;
      return BCCAM_UART_OK;
    }
    if (temporary_result(result)) {
      return BCCAM_UART_OK;
    }
    set_last_error(runtime, result);
    return result;
  }
  uint8_t payload[BCCAM_UART_NORMAL_MAX_PAYLOAD];
  uint16_t payload_len = 0u;
  bool unit_present = false;
  const int result = bccam_uart_link_take_rx_for_service(
    &runtime->link, runtime->apiservice_id, payload, sizeof(payload),
    &payload_len, &unit_present);
  if (result != BCCAM_UART_OK) {
    set_last_error(runtime, result);
    return result;
  }
  if (!unit_present) {
    return BCCAM_UART_OK;
  }
  if (runtime->apiservice_request_sent) {
    switch (handle_probe_answer(runtime, payload, payload_len)) {
      case PROBE_ANSWER_DONE:
        /* The slot of the last answer goes to the API Service task, which
         * grants its own receive credit once ready. */
        runtime->apiservice_probe_done = true;
        runtime->apiservice_rx_release_pending = false;
        return BCCAM_UART_OK;
      case PROBE_ANSWER_REFUSED:
        /* Never ready: no more requests, nothing more to receive. */
        runtime->apiservice_rx_release_pending = false;
        return BCCAM_UART_OK;
      case PROBE_ANSWER_NEXT:
        runtime->apiservice_request_sent = false;
        runtime->apiservice_rx_release_pending = true;
        return release_apiservice_rx(runtime);
      case PROBE_ANSWER_UNEXPECTED:
      default:
        break;
    }
  }
  runtime->apiservice_rx_malformed++;
  runtime->apiservice_rx_release_pending = true;
  return release_apiservice_rx(runtime);
}

bool bccam_uart_runtime_apiservice_probe_done(const bccam_uart_runtime_t *runtime) {
  return runtime != NULL && runtime->apiservice_probe_done;
}

bool bccam_uart_runtime_apiservice_bound(const bccam_uart_runtime_t *runtime) {
  return runtime != NULL && runtime->apiservice_bound;
}

bool bccam_uart_runtime_console_service_bound(const bccam_uart_runtime_t *runtime)
{
  return console_service_id(runtime, NULL);
}

int bccam_uart_runtime_open_console_rx(bccam_uart_runtime_t *runtime)
{
  uint8_t service = 0u;
  if (runtime == NULL) {
    return BCCAM_UART_ERR_BAD_ARGUMENT;
  }
  if (!console_service_id(runtime, &service)) {
    return BCCAM_UART_ERR_UNKNOWN_SERVICE;
  }
  if (bccam_uart_link_get_rx_advertised_credit(&runtime->link, service) > 0u) {
    return BCCAM_UART_OK;
  }
  const int result = bccam_uart_link_send_credit_update(&runtime->link,
                                                         service, 1u);
  if (!temporary_result(result)) {
    set_last_error(runtime, result);
  }
  return result;
}

int bccam_uart_runtime_take_console_rx(bccam_uart_runtime_t *runtime,
                                       uint8_t *payload,
                                       size_t payload_capacity,
                                       uint16_t *payload_len,
                                       bool *unit_present)
{
  uint8_t console_service = 0u;
  if (payload_len == NULL || unit_present == NULL) {
    return BCCAM_UART_ERR_BAD_ARGUMENT;
  }
  *payload_len = 0u;
  *unit_present = false;
  if (runtime == NULL || payload == NULL) {
    return BCCAM_UART_ERR_BAD_ARGUMENT;
  }
  if (!console_service_id(runtime, &console_service)) {
    return BCCAM_UART_ERR_UNKNOWN_SERVICE;
  }
  return bccam_uart_link_take_rx_for_service(
    &runtime->link, console_service, payload, payload_capacity, payload_len,
    unit_present);
}

int bccam_uart_runtime_release_console_rx(bccam_uart_runtime_t *runtime)
{
  uint8_t service = 0u;
  if (runtime == NULL) {
    return BCCAM_UART_ERR_BAD_ARGUMENT;
  }
  if (!console_service_id(runtime, &service)) {
    return BCCAM_UART_ERR_UNKNOWN_SERVICE;
  }
  const int result = bccam_uart_link_release_rx_slot(&runtime->link, service);
  if (!temporary_result(result)) {
    set_last_error(runtime, result);
  }
  return result;
}

uint8_t bccam_uart_runtime_apiservice_id(const bccam_uart_runtime_t *runtime) {
  return runtime == NULL || !runtime->apiservice_bound ? 0u :
    runtime->apiservice_id;
}

bccam_uart_apiservice_probe_phase_t bccam_uart_runtime_apiservice_probe_phase(
  const bccam_uart_runtime_t *runtime) {
  if (runtime == NULL || runtime->link.state != BCCAM_UART_LINK_ACTIVE ||
      !bccam_uart_link_catalog_complete(&runtime->link)) {
    return BCCAM_UART_APISERVICE_PROBE_WAITING_FOR_LINK;
  }
  if (!runtime->apiservice_bound) {
    return BCCAM_UART_APISERVICE_PROBE_WAITING_FOR_APISERVICE;
  }
  if (runtime->apiservice_probe_done) {
    return BCCAM_UART_APISERVICE_PROBE_DONE;
  }
  if (runtime->apiservice_refusal != BCCAM_UART_APISERVICE_REFUSAL_NONE) {
    return BCCAM_UART_APISERVICE_PROBE_REFUSED;
  }
  if (!runtime->apiservice_rx_credit_opened) {
    return BCCAM_UART_APISERVICE_PROBE_WAITING_FOR_LOCAL_RX_CREDIT;
  }
  if (!runtime->apiservice_request_sent) {
    return BCCAM_UART_APISERVICE_PROBE_WAITING_FOR_TARGET_TX_CREDIT;
  }
  return BCCAM_UART_APISERVICE_PROBE_WAITING_FOR_RESPONSE;
}

bccam_uart_firmware_startup_result_t bccam_uart_runtime_firmware_startup_result(
  const bccam_uart_runtime_t *runtime) {
  if (runtime == NULL || runtime->link.state == BCCAM_UART_LINK_FAULT) {
    return BCCAM_UART_FIRMWARE_STARTUP_ABNORMAL;
  }
  if (runtime->link.state != BCCAM_UART_LINK_ACTIVE ||
      !bccam_uart_link_catalog_complete(&runtime->link)) {
    return BCCAM_UART_FIRMWARE_STARTUP_WAITING;
  }
  if (!runtime->apiservice_bound ||
      runtime->apiservice_refusal != BCCAM_UART_APISERVICE_REFUSAL_NONE) {
    return BCCAM_UART_FIRMWARE_STARTUP_INCOMPATIBLE;
  }
  return runtime->apiservice_probe_done ? BCCAM_UART_FIRMWARE_STARTUP_READY :
    BCCAM_UART_FIRMWARE_STARTUP_WAITING;
}

uint8_t bccam_uart_runtime_apiservice_tx_credit(const bccam_uart_runtime_t *runtime) {
  return runtime == NULL || !runtime->apiservice_bound ? 0u :
    bccam_uart_link_get_tx_credit(&runtime->link, runtime->apiservice_id);
}

uint8_t bccam_uart_runtime_apiservice_rx_slots(const bccam_uart_runtime_t *runtime) {
  return runtime == NULL || !runtime->apiservice_bound ? 0u :
    bccam_uart_link_get_rx_advertised_credit(&runtime->link,
                                             runtime->apiservice_id);
}

uint8_t bccam_uart_runtime_apiservice_contract_count(
  const bccam_uart_runtime_t *runtime) {
  return runtime == NULL ? 0u : runtime->apiservice_contract_count;
}

const bccam_uart_apiservice_contract_t *bccam_uart_runtime_apiservice_contract(
  const bccam_uart_runtime_t *runtime, uint8_t index) {
  return runtime == NULL || index >= runtime->apiservice_contract_count ? NULL :
    &runtime->apiservice_contracts[index];
}

bccam_uart_apiservice_refusal_t bccam_uart_runtime_apiservice_refusal(
  const bccam_uart_runtime_t *runtime) {
  return runtime == NULL ? BCCAM_UART_APISERVICE_REFUSAL_NONE :
    runtime->apiservice_refusal;
}

uint8_t bccam_uart_runtime_apiservice_contracts_declared(
  const bccam_uart_runtime_t *runtime) {
  return runtime == NULL ? 0u : runtime->apiservice_contracts_declared;
}

uint16_t bccam_uart_runtime_get_apiservice_malformed_count(
  const bccam_uart_runtime_t *runtime) {
  return runtime == NULL ? 0u : runtime->apiservice_rx_malformed;
}

bccam_uart_link_state_t bccam_uart_runtime_get_state(
  const bccam_uart_runtime_t *runtime) {
  return runtime == NULL ? BCCAM_UART_LINK_FAULT : runtime->link.state;
}

const bccam_uart_link_counters_t *bccam_uart_runtime_get_counters(
  const bccam_uart_runtime_t *runtime) {
  return runtime == NULL ? NULL : &runtime->link.counters;
}

/* API Service mailbox: API Service task side. */

bool bccam_uart_runtime_apiservice_ready(bccam_uart_runtime_t *runtime) {
  if (runtime == NULL) {
    return false;
  }
  bccam_uart_apiservice_mailbox_t *mailbox = &runtime->apiservice_mailbox;
  APISERVICE_MAILBOX_LOCK();
  const bool ready = mailbox->ready && !mailbox->ready_lost_unobserved;
  mailbox->ready_lost_unobserved = false;
  APISERVICE_MAILBOX_UNLOCK();
  return ready;
}

bool bccam_uart_runtime_apiservice_namespace_flags(bccam_uart_runtime_t *runtime,
                                                   const uint8_t *ns, size_t length,
                                                   uint8_t *flags) {
  if (runtime == NULL || flags == NULL || (ns == NULL && length > 0u)) {
    return false;
  }
  /* The contracts only change while the mailbox is not ready: clearing them
   * first publishes not ready, and the probe fills them before ready. */
  bool known = false;
  *flags = 0u;
  APISERVICE_MAILBOX_LOCK();
  if (runtime->apiservice_mailbox.ready) {
    known = true;
    for (uint8_t i = 0u; i < runtime->apiservice_contract_count; i++) {
      const bccam_uart_apiservice_contract_t *contract = &runtime->apiservice_contracts[i];
      if (contract->namespace_len == length &&
          memcmp(contract->namespace, ns, length) == 0) {
        *flags = contract->flags;
        break;
      }
    }
  }
  APISERVICE_MAILBOX_UNLOCK();
  return known;
}

bool bccam_uart_runtime_apiservice_find_contract(bccam_uart_runtime_t *runtime,
                                                 const uint8_t *id, size_t length,
                                                 bccam_uart_apiservice_contract_t *contract) {
  if (runtime == NULL || contract == NULL || id == NULL || length == 0u) {
    return false;
  }
  /* As namespace_flags: the contracts only change while not ready. */
  bool found = false;
  APISERVICE_MAILBOX_LOCK();
  if (runtime->apiservice_mailbox.ready) {
    for (uint8_t i = 0u; i < runtime->apiservice_contract_count; i++) {
      const bccam_uart_apiservice_contract_t *candidate = &runtime->apiservice_contracts[i];
      if (candidate->id_len == length && memcmp(candidate->id, id, length) == 0) {
        *contract = *candidate;
        found = true;
        break;
      }
    }
  }
  APISERVICE_MAILBOX_UNLOCK();
  return found;
}

void bccam_uart_runtime_grant_apiservice_rx_credit(bccam_uart_runtime_t *runtime) {
  if (runtime == NULL) {
    return;
  }
  bccam_uart_apiservice_mailbox_t *mailbox = &runtime->apiservice_mailbox;
  APISERVICE_MAILBOX_LOCK();
  if (mailbox->ready && mailbox->grants_pending < APISERVICE_MAX_GRANTS_PENDING) {
    mailbox->grants_pending++;
  }
  APISERVICE_MAILBOX_UNLOCK();
}

int bccam_uart_runtime_send_apiservice(bccam_uart_runtime_t *runtime,
                                    const syslink2_apiservice_frame_t *frame) {
  if (runtime == NULL || frame == NULL) {
    return BCCAM_UART_ERR_BAD_ARGUMENT;
  }
  if (frame->len > SYSLINK2_APISERVICE_FRAME_MAX_LEN) {
    return BCCAM_UART_ERR_PAYLOAD_TOO_LONG;
  }
  bccam_uart_apiservice_mailbox_t *mailbox = &runtime->apiservice_mailbox;
  int result = BCCAM_UART_OK;
  APISERVICE_MAILBOX_LOCK();
  if (!mailbox->ready) {
    result = BCCAM_UART_ERR_NOT_ACTIVE;
  } else if (frame->len > mailbox->payload_mtu) {
    result = BCCAM_UART_ERR_PAYLOAD_TOO_LONG;
  } else if (mailbox->tx_full) {
    result = BCCAM_UART_ERR_TRANSACTION_BUSY;
  } else {
    mailbox->tx_frame = *frame;
    mailbox->tx_full = true;
  }
  APISERVICE_MAILBOX_UNLOCK();
  return result;
}

bool bccam_uart_runtime_take_apiservice_rx(bccam_uart_runtime_t *runtime,
                                        syslink2_apiservice_frame_t *frame) {
  if (runtime == NULL || frame == NULL) {
    return false;
  }
  bccam_uart_apiservice_mailbox_t *mailbox = &runtime->apiservice_mailbox;
  bool taken = false;
  APISERVICE_MAILBOX_LOCK();
  if (mailbox->rx_full) {
    *frame = mailbox->rx_frame;
    mailbox->rx_full = false;
    taken = true;
  }
  APISERVICE_MAILBOX_UNLOCK();
  return taken;
}

/* API Service mailbox: bcCamUartTask side. */

void bccam_uart_runtime_close_apiservice(bccam_uart_runtime_t *runtime) {
  if (runtime == NULL) {
    return;
  }
  clear_apiservice_mailbox(runtime);
  runtime->apiservice_mailbox.closed = true;
}

static bool apiservice_link_ready(const bccam_uart_runtime_t *runtime) {
  return !runtime->apiservice_mailbox.closed &&
         runtime->link.state == BCCAM_UART_LINK_ACTIVE &&
         runtime->apiservice_bound && runtime->apiservice_probe_done;
}

void bccam_uart_runtime_stage_apiservice_rx(bccam_uart_runtime_t *runtime) {
  if (runtime == NULL || !apiservice_link_ready(runtime)) {
    return;
  }
  bccam_uart_apiservice_mailbox_t *mailbox = &runtime->apiservice_mailbox;
  APISERVICE_MAILBOX_LOCK();
  const bool rx_full = mailbox->rx_full;
  APISERVICE_MAILBOX_UNLOCK();
  if (rx_full) {
    /* Stays staged in the Link until the API Service task has taken the last. */
    return;
  }
  uint8_t payload[BCCAM_UART_NORMAL_MAX_PAYLOAD];
  uint16_t payload_len = 0u;
  bool present = false;
  const int result = bccam_uart_link_take_rx_for_service(
    &runtime->link, runtime->apiservice_id, payload, sizeof(payload),
    &payload_len, &present);
  if (result != BCCAM_UART_OK || !present) {
    set_last_error(runtime, result);
    return;
  }
  if (payload_len > SYSLINK2_APISERVICE_FRAME_MAX_LEN) {
    /* Cannot be an API Service frame in scope. Drop it and return its slot. */
    runtime->apiservice_rx_malformed++;
    APISERVICE_MAILBOX_LOCK();
    if (mailbox->grants_pending < APISERVICE_MAX_GRANTS_PENDING) {
      mailbox->grants_pending++;
    }
    APISERVICE_MAILBOX_UNLOCK();
    return;
  }
  APISERVICE_MAILBOX_LOCK();
  memcpy(mailbox->rx_frame.data, payload, payload_len);
  mailbox->rx_frame.len = (uint8_t)payload_len;
  mailbox->rx_full = true;
  APISERVICE_MAILBOX_UNLOCK();
}

int bccam_uart_runtime_step_apiservice_mailbox(bccam_uart_runtime_t *runtime) {
  if (runtime == NULL) {
    return BCCAM_UART_ERR_BAD_ARGUMENT;
  }
  bccam_uart_apiservice_mailbox_t *mailbox = &runtime->apiservice_mailbox;
  if (!apiservice_link_ready(runtime)) {
    APISERVICE_MAILBOX_LOCK();
    const bool was_ready = mailbox->ready;
    APISERVICE_MAILBOX_UNLOCK();
    if (was_ready) {
      clear_apiservice_mailbox(runtime);
    }
    return BCCAM_UART_OK;
  }

  APISERVICE_MAILBOX_LOCK();
  mailbox->payload_mtu = runtime->link.negotiated_payload;
  mailbox->ready = true;
  const bool grant_pending = mailbox->grants_pending > 0u;
  APISERVICE_MAILBOX_UNLOCK();

  bccam_uart_runtime_stage_apiservice_rx(runtime);

  if (grant_pending) {
    const int result = bccam_uart_link_release_rx_slot(
      &runtime->link, runtime->apiservice_id);
    if (result == BCCAM_UART_OK) {
      APISERVICE_MAILBOX_LOCK();
      mailbox->grants_pending--;
      APISERVICE_MAILBOX_UNLOCK();
    } else if (!temporary_result(result)) {
      set_last_error(runtime, result);
      return result;
    }
    /* The Link has a single transmit slot: one unit per step. */
    return BCCAM_UART_OK;
  }

  syslink2_apiservice_frame_t frame;
  APISERVICE_MAILBOX_LOCK();
  const bool tx_full = mailbox->tx_full;
  if (tx_full) {
    frame = mailbox->tx_frame;
  }
  APISERVICE_MAILBOX_UNLOCK();
  if (!tx_full) {
    return BCCAM_UART_OK;
  }
  const int result = bccam_uart_link_send_normal(
    &runtime->link, runtime->apiservice_id, frame.data, frame.len);
  if (temporary_result(result)) {
    return BCCAM_UART_OK;
  }
  APISERVICE_MAILBOX_LOCK();
  mailbox->tx_full = false;
  APISERVICE_MAILBOX_UNLOCK();
  set_last_error(runtime, result);
  return result;
}
