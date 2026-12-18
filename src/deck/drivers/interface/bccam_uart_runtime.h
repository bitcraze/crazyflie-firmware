#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bccam_uart_frame.h"
#include "bccam_uart_link.h"
#include "bccam_uart_rx_collector.h"
#include "syslink2_apiservice_types.h"

/* true means the complete packet finished local transmission. false means
 * ambiguous completion and forces fail-stop Link Fault; the packet is never
 * retried. */
typedef bool (*bccam_uart_runtime_send_t)(void *context,
                                          const uint8_t *data,
                                          uint32_t length);

/**
 * The contracts of the deck's API Service, read by the probe with
 * meta.contract_count and meta.contract. A deck that declares more,
 * or a longer namespace, is refused as incompatible: the router needs the
 * flags of every namespace.
 */
#define BCCAM_UART_APISERVICE_MAX_CONTRACTS 8u
#define BCCAM_UART_APISERVICE_NAMESPACE_MAX_LEN 24u
/**
 * A longer contract ID is not refused: the contract is kept without its ID,
 * so it cannot be found by ID.
 */
#define BCCAM_UART_APISERVICE_CONTRACT_ID_MAX_LEN 24u

/** What the probe keeps of a contract: its namespace, ID, version and flags. */
typedef struct {
  char namespace[BCCAM_UART_APISERVICE_NAMESPACE_MAX_LEN + 1u];  ///< NUL-terminated.
  uint8_t namespace_len;
  char id[BCCAM_UART_APISERVICE_CONTRACT_ID_MAX_LEN + 1u];  ///< NUL-terminated.
  uint8_t id_len;             ///< 0 when the ID was too long to keep.
  uint8_t major;
  uint8_t minor;
  uint8_t flags;              ///< APISERVICE_CONTRACT_* bits as sent.
} bccam_uart_apiservice_contract_t;

/** Why the probe refused the deck. */
typedef enum {
  BCCAM_UART_APISERVICE_REFUSAL_NONE = 0,
  /** More contracts than BCCAM_UART_APISERVICE_MAX_CONTRACTS. */
  BCCAM_UART_APISERVICE_REFUSAL_TOO_MANY_CONTRACTS,
  /** A namespace longer than BCCAM_UART_APISERVICE_NAMESPACE_MAX_LEN. */
  BCCAM_UART_APISERVICE_REFUSAL_NAMESPACE_TOO_LONG,
  /** A count or entry that is not as the protocol says, or a namespace twice. */
  BCCAM_UART_APISERVICE_REFUSAL_MALFORMED,
  /** The count or an entry was answered ERROR, as by firmware without them. */
  BCCAM_UART_APISERVICE_REFUSAL_ERROR_ANSWER,
} bccam_uart_apiservice_refusal_t;

typedef enum {
  BCCAM_UART_APISERVICE_PROBE_WAITING_FOR_LINK = 0,
  BCCAM_UART_APISERVICE_PROBE_WAITING_FOR_APISERVICE,
  BCCAM_UART_APISERVICE_PROBE_WAITING_FOR_LOCAL_RX_CREDIT,
  BCCAM_UART_APISERVICE_PROBE_WAITING_FOR_TARGET_TX_CREDIT,
  BCCAM_UART_APISERVICE_PROBE_WAITING_FOR_RESPONSE,
  BCCAM_UART_APISERVICE_PROBE_DONE,
  BCCAM_UART_APISERVICE_PROBE_REFUSED,
} bccam_uart_apiservice_probe_phase_t;

typedef enum {
  BCCAM_UART_FIRMWARE_STARTUP_WAITING = 0,
  BCCAM_UART_FIRMWARE_STARTUP_READY,
  BCCAM_UART_FIRMWARE_STARTUP_INCOMPATIBLE,
  BCCAM_UART_FIRMWARE_STARTUP_ABNORMAL,
} bccam_uart_firmware_startup_result_t;

/**
 * Hand-over between the API Service task and bcCamUartTask for the API
 * Service, after the probe. The API Service task only reads and writes this block,
 * under a short critical section; bcCamUartTask moves frames and grants
 * between it and the Link in bccam_uart_runtime_step_apiservice_mailbox() and
 * bccam_uart_runtime_stage_apiservice_rx().
 */
typedef struct {
  /** API Service bound and every contract read, as last published. */
  bool ready;
  /** Ready went false and the API Service task has not yet seen it. */
  bool ready_lost_unobserved;
  /** bcCamUartTask has left the session (for example while the deck is
   * reset). Ready is not published again until a new session starts.
   * Written only by bcCamUartTask. */
  bool closed;
  /** Negotiated Link payload MTU, as last published. */
  uint16_t payload_mtu;
  /** Receive credit grants not yet given to the Link. */
  uint8_t grants_pending;
  /** A frame from the API Service task waits to be given to the Link. */
  bool tx_full;
  syslink2_apiservice_frame_t tx_frame;
  /** A received frame waits to be taken by the API Service task. */
  bool rx_full;
  syslink2_apiservice_frame_t rx_frame;
} bccam_uart_apiservice_mailbox_t;

typedef struct bccam_uart_runtime_t {
  bccam_uart_link_endpoint_t link;
  bccam_uart_frame_parser_t parser;
  uint16_t rx_bytes;
  uint16_t tx_bytes;
  uint16_t tx_flushes;
  int last_error;
  bool restart_requested;
  uint8_t next_descriptor_ordinal;
  bool apiservice_bound;
  uint8_t apiservice_id;
  bool apiservice_rx_credit_opened;
  bool apiservice_request_sent;
  bool apiservice_probe_done;
  bool apiservice_rx_release_pending;
  uint16_t apiservice_rx_malformed;
  /** The probe sends the count request, then one entry request per contract. */
  bool apiservice_contract_count_known;
  /** The count the deck declared. */
  uint8_t apiservice_contracts_declared;
  /** Entries read, the next index to ask for. */
  uint8_t apiservice_contract_count;
  bccam_uart_apiservice_refusal_t apiservice_refusal;
  /**
   * Written by bcCamUartTask while the mailbox is not ready, read by other
   * tasks under the mailbox lock while it is ready.
   */
  bccam_uart_apiservice_contract_t
    apiservice_contracts[BCCAM_UART_APISERVICE_MAX_CONTRACTS];
  bccam_uart_apiservice_mailbox_t apiservice_mailbox;
} bccam_uart_runtime_t;

void bccam_uart_runtime_init(bccam_uart_runtime_t *runtime);

int bccam_uart_runtime_on_firmware_boot(bccam_uart_runtime_t *runtime);

/**
 * Start a new Link session with a peer that was not rebooted.
 *
 * Clears a Link Fault and the session state, and keeps the link counters and
 * the last error for diagnostics. A valid ESTABLISH replaces any session the
 * peer still considers Active.
 *
 * @param runtime Runtime to recover.
 * @return BCCAM_UART_OK when ESTABLISH was queued, otherwise a UART error code.
 */
int bccam_uart_runtime_reestablish(bccam_uart_runtime_t *runtime);

/**
 * Send ESTABLISH again if the previous one is still unanswered.
 *
 * It carries a new transaction ID, so a late reply to the previous one is
 * rejected without affecting the establishment. Does nothing when no
 * ESTABLISH is outstanding, such as after a rejection, or before the previous
 * one was sent.
 *
 * @param runtime Runtime that is establishing.
 * @return BCCAM_UART_OK when there was nothing to do or ESTABLISH was queued,
 *         otherwise a UART error code.
 */
int bccam_uart_runtime_retry_establishment(bccam_uart_runtime_t *runtime);

void bccam_uart_runtime_on_bootloader_enter(bccam_uart_runtime_t *runtime);

int bccam_uart_runtime_receive_byte(bccam_uart_runtime_t *runtime, uint8_t byte);

int bccam_uart_runtime_on_raw_frame(bccam_uart_runtime_t *runtime,
                                    const uint8_t *frame,
                                    uint16_t frame_len);

int bccam_uart_runtime_on_rx_fault(bccam_uart_runtime_t *runtime,
                                   bccam_uart_rx_fault_t fault);

int bccam_uart_runtime_flush_tx(bccam_uart_runtime_t *runtime,
                                bccam_uart_runtime_send_t send,
                                void *send_context);

int bccam_uart_runtime_pump_tx(bccam_uart_runtime_t *runtime,
                               bccam_uart_runtime_send_t send,
                               void *send_context);

int bccam_uart_runtime_step_apiservice_probe(bccam_uart_runtime_t *runtime);

bool bccam_uart_runtime_apiservice_probe_done(const bccam_uart_runtime_t *runtime);

bool bccam_uart_runtime_apiservice_bound(const bccam_uart_runtime_t *runtime);

/**
 * Check whether this session discovered a compatible Console service.
 *
 * @param runtime Runtime containing the current Link session.
 * @return true when a compatible bitcraze.console service is bound, otherwise
 *         false. A NULL runtime returns false.
 */
bool bccam_uart_runtime_console_service_bound(const bccam_uart_runtime_t *runtime);

/**
 * Make one receive slot available to the bound Console service.
 *
 * Opening an already advertised slot is idempotent. Console and API Service own
 * independent receive staging slots, so either service may make progress
 * while the other is stalled.
 *
 * @param runtime Runtime that owns the Link endpoint and receive slot.
 * @return BCCAM_UART_OK when the slot is open or already open;
 *         BCCAM_UART_ERR_BAD_ARGUMENT for NULL;
 *         BCCAM_UART_ERR_UNKNOWN_SERVICE when Console is not bound; otherwise
 *         the Link error produced while queuing the credit update.
 */
int bccam_uart_runtime_open_console_rx(bccam_uart_runtime_t *runtime);

/**
 * Take a pending Console frame from the runtime receive staging slot.
 *
 * Taking a frame removes it from the staging slot but does not return its Link
 * credit. After the downstream consumer has accepted the complete frame, the
 * caller must call bccam_uart_runtime_release_console_rx().
 *
 * @param runtime Runtime that owns the pending receive frame.
 * @param payload Buffer that receives the frame payload when one is present.
 *                Must not be NULL and must remain valid for this call.
 * @param payload_capacity Number of bytes available in payload.
 * @param payload_len Output set to the received payload length, or zero when
 *                    no Console frame is pending. Must not be NULL.
 * @param unit_present Output set true only when a frame was copied. Must not
 *                     be NULL.
 * @return BCCAM_UART_OK when a frame was taken or none was pending;
 *         BCCAM_UART_ERR_BAD_ARGUMENT for invalid pointers;
 *         BCCAM_UART_ERR_UNKNOWN_SERVICE when Console is not bound;
 *         BCCAM_UART_ERR_BUFFER_TOO_SMALL when payload cannot hold the frame;
 *         otherwise the error returned by the Link receive operation.
 */
int bccam_uart_runtime_take_console_rx(bccam_uart_runtime_t *runtime,
                                       uint8_t *payload,
                                       size_t payload_capacity,
                                       uint16_t *payload_len,
                                       bool *unit_present);

/**
 * Return the consumed Console receive slot to the peer.
 *
 * Call this exactly once for each frame successfully taken and fully accepted
 * by the downstream consumer. This advertises one new Console receive credit.
 *
 * @param runtime Runtime that owns the consumed Console receive slot.
 * @return BCCAM_UART_OK when the credit update was queued;
 *         BCCAM_UART_ERR_BAD_ARGUMENT for NULL;
 *         BCCAM_UART_ERR_UNKNOWN_SERVICE when Console is not bound; otherwise
 *         the Link error produced while releasing the slot.
 */
int bccam_uart_runtime_release_console_rx(bccam_uart_runtime_t *runtime);

uint8_t bccam_uart_runtime_apiservice_id(const bccam_uart_runtime_t *runtime);

bccam_uart_apiservice_probe_phase_t bccam_uart_runtime_apiservice_probe_phase(
  const bccam_uart_runtime_t *runtime);

bccam_uart_firmware_startup_result_t bccam_uart_runtime_firmware_startup_result(
  const bccam_uart_runtime_t *runtime);

/**
 * Transmit credit of the API Service, 0 when it is not bound.
 *
 * Also called from the API Service task. It reads two single-byte fields of the
 * Link without a lock, which may be one bcCamUartTask step stale.
 */
uint8_t bccam_uart_runtime_apiservice_tx_credit(const bccam_uart_runtime_t *runtime);

/*
 * API Service interface used by the API Service task
 * (syslink2_apiservice_channel). Safe to call from a task other than
 * bcCamUartTask; none blocks for longer than a short critical section.
 */

/**
 * True when the API Service is bound and the probe has read every contract.
 * After ready has been lost, returns false at least once, also when ready has
 * come back since.
 */
bool bccam_uart_runtime_apiservice_ready(bccam_uart_runtime_t *runtime);

/**
 * Grant one receive credit to the deck. Kept pending until bcCamUartTask can
 * give it to the Link. Ignored while not ready.
 */
void bccam_uart_runtime_grant_apiservice_rx_credit(bccam_uart_runtime_t *runtime);

/**
 * Hand a frame over for sending on the API Service.
 *
 * The frame is put in the mailbox and sent by bcCamUartTask on a later step,
 * so the result is not that of bccam_uart_link_send_normal:
 * BCCAM_UART_OK when the frame was accepted into the mailbox;
 * BCCAM_UART_ERR_TRANSACTION_BUSY when a frame is already waiting;
 * BCCAM_UART_ERR_NOT_ACTIVE when not ready;
 * BCCAM_UART_ERR_PAYLOAD_TOO_LONG when the frame exceeds the Link MTU;
 * BCCAM_UART_ERR_BAD_ARGUMENT for NULL.
 */
int bccam_uart_runtime_send_apiservice(bccam_uart_runtime_t *runtime,
                                    const syslink2_apiservice_frame_t *frame);

/**
 * Copy a received API Service frame out of the mailbox. False when there was
 * none; frame must then not be used. Does not grant receive credit.
 */
bool bccam_uart_runtime_take_apiservice_rx(bccam_uart_runtime_t *runtime,
                                        syslink2_apiservice_frame_t *frame);

/*
 * bcCamUartTask side of the API Service mailbox.
 */

/**
 * Publish ready, and move pending grants and a waiting frame from the mailbox
 * to the Link. Gives at most one unit to the Link per call. Temporary Link
 * results keep the grant or frame pending for a later call.
 */
int bccam_uart_runtime_step_apiservice_mailbox(bccam_uart_runtime_t *runtime);

/**
 * End the API Service for the current session at once, for example when
 * the deck is being reset. Publishes not ready and empties the mailbox; ready
 * is published again only after a new session has been established.
 */
void bccam_uart_runtime_close_apiservice(bccam_uart_runtime_t *runtime);

/**
 * Move a received API Service frame from the Link to the mailbox, if the mailbox
 * is empty and the probe is done. Called after every RX event, so that the
 * frame is in the mailbox before a later credit update is processed.
 */
void bccam_uart_runtime_stage_apiservice_rx(bccam_uart_runtime_t *runtime);

uint8_t bccam_uart_runtime_apiservice_rx_slots(const bccam_uart_runtime_t *runtime);

/** Contracts read by the probe, all of them once the probe is done. */
uint8_t bccam_uart_runtime_apiservice_contract_count(
  const bccam_uart_runtime_t *runtime);

const bccam_uart_apiservice_contract_t *
bccam_uart_runtime_apiservice_contract(const bccam_uart_runtime_t *runtime,
                                       uint8_t index);

/** Why the probe refused the deck, NONE while it has not. */
bccam_uart_apiservice_refusal_t bccam_uart_runtime_apiservice_refusal(
  const bccam_uart_runtime_t *runtime);

/** The contract count the deck declared, 0 before the probe read it. */
uint8_t bccam_uart_runtime_apiservice_contracts_declared(
  const bccam_uart_runtime_t *runtime);

/**
 * The flags of the contract at namespace ns[0..length), 0 when there is none.
 * Callable from any task: false, without flags, while the API Service is not
 * ready, as the contracts are then not known.
 */
bool bccam_uart_runtime_apiservice_namespace_flags(bccam_uart_runtime_t *runtime,
                                                   const uint8_t *ns, size_t length,
                                                   uint8_t *flags);

/**
 * The contract with ID id[0..length), copied to *contract. Callable from any
 * task: false while the API Service is not ready, as the contracts are then
 * not known, and when the deck does not declare that contract.
 */
bool bccam_uart_runtime_apiservice_find_contract(bccam_uart_runtime_t *runtime,
                                                 const uint8_t *id, size_t length,
                                                 bccam_uart_apiservice_contract_t *contract);

uint16_t bccam_uart_runtime_get_apiservice_malformed_count(
  const bccam_uart_runtime_t *runtime);

bccam_uart_link_state_t bccam_uart_runtime_get_state(const bccam_uart_runtime_t *runtime);

const bccam_uart_link_counters_t *bccam_uart_runtime_get_counters(
  const bccam_uart_runtime_t *runtime);
