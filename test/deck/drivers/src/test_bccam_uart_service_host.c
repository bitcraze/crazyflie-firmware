#include <stdint.h>
#include <string.h>

#include "unity.h"
#include "bccam_firmware_uart_client.h"
#include "bccam_uart_service.h"
#include "console.h" // @NO_MODULE
#include "crtp.h" // @NO_MODULE
// @MODULE "bccam_bootloader_uart_client.c"
// @MODULE "bccam_uart_crc.c"
// @MODULE "bccam_deck_controller.c"
// @MODULE "bccam_uart_frame.c"
// @MODULE "bccam_uart_link.c"
// @MODULE "bccam_uart_runtime.c"

void bccam_bootloader_uart_client_test_set_uart_in_use(bool in_use);
void bccam_bootloader_uart_client_test_queue_rx(const uint8_t *bytes,
                                                uint32_t length);
void bccam_bootloader_uart_client_test_trace_reset(void);

static const DeckDriver uart1_driver = { .name = "bcLighthouse4" };
static const DeckInfo uart1_deck = { .driver = &uart1_driver };
static const DeckInfo *uart1_user;
const DeckInfo *deckFindPeriphUser(const DeckInfo *self, uint32_t periph) {
  (void)self;
  TEST_ASSERT_EQUAL_HEX32(DECK_USING_UART1, periph);
  return uart1_user;
}

static bool console_accept_output;
static uint8_t console_output[128];
static size_t console_output_length;
static uint8_t console_enabled_check_count;
static bool console_enabled_after_first_check;
static unsigned int critical_depth;

void vPortEnterCritical(void) {
  critical_depth++;
}

void vPortExitCritical(void) {
  TEST_ASSERT_GREATER_THAN(0u, critical_depth);
  critical_depth--;
}

bool consoleSourceIsEnabled(const ConsoleSource *source) {
  (void)source;
  const bool enabled = console_enabled_check_count == 0u ||
    console_enabled_after_first_check;
  console_enabled_check_count++;
  return enabled;
}

bool consoleSourceSend(const ConsoleSource *source, const uint8_t *data, size_t length) {
  (void)source;
  if (!console_accept_output) {
    return false;
  }
  TEST_ASSERT_TRUE(console_enabled_after_first_check);
  TEST_ASSERT_TRUE(console_output_length + length <= sizeof(console_output));
  memcpy(&console_output[console_output_length], data, length);
  console_output_length += length;
  return true;
}

void setUp(void) {
  uart1_user = NULL;
  bccam_bootloader_uart_client_test_set_uart_in_use(false);
  console_accept_output = false;
  console_output_length = 0u;
  console_enabled_check_count = 0u;
  console_enabled_after_first_check = false;
  critical_depth = 0u;
  bccam_uart_service_test_reset();
}
void tearDown(void) {}

static const bccam_firmware_uart_client_test_trace_entry_t *last_uart_send(void) {
  const bccam_firmware_uart_client_test_trace_entry_t *result = NULL;
  for (uint8_t i = 0; i < bccam_firmware_uart_client_test_trace_count(); i++) {
    const bccam_firmware_uart_client_test_trace_entry_t *entry =
      bccam_firmware_uart_client_test_trace_entry(i);
    if (entry != NULL &&
        entry->event == BCCAM_FIRMWARE_UART_CLIENT_TEST_UART_SEND) {
      result = entry;
    }
  }
  TEST_ASSERT_NOT_NULL(result);
  return result;
}

static void service_receive_management(const uint8_t *payload,
                                       uint16_t payload_len) {
  bccam_uart_rx_event_t event = { .type = BCCAM_UART_RX_EVENT_RAW_FRAME };
  size_t frame_len = 0;
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_OK,
    bccam_uart_frame_encode_version(1, 0, payload, payload_len,
                                    event.raw_frame.bytes,
                                    sizeof(event.raw_frame.bytes),
                                    &frame_len));
  event.raw_frame.length = (uint16_t)frame_len;
  bccam_uart_service_test_handle_rx_event(&event);
}

static uint8_t uart_send_count(void) {
  uint8_t count = 0;
  for (uint8_t i = 0; i < bccam_firmware_uart_client_test_trace_count(); i++) {
    const bccam_firmware_uart_client_test_trace_entry_t *entry =
      bccam_firmware_uart_client_test_trace_entry(i);
    if (entry != NULL &&
        entry->event == BCCAM_FIRMWARE_UART_CLIENT_TEST_UART_SEND) {
      count++;
    }
  }
  return count;
}

static void complete_service_link_establishment(void)
{
  const bccam_firmware_uart_client_test_trace_entry_t *establish =
    last_uart_send();
  TEST_ASSERT_EQUAL_UINT8(BCCAM_UART_LINK_OP_ESTABLISH, establish->bytes[6]);
  const uint8_t reply[] = {
    BCCAM_UART_LINK_OP_ESTABLISH_REPLY, establish->bytes[7],
    BCCAM_UART_ESTABLISH_ACCEPTED, 1, BCCAM_UART_CAMERA_PROFILE_MTU, 0
  };
  service_receive_management(reply, sizeof(reply));
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_ACTIVE,
                        bccam_uart_service_get_state());
}

static void establish_service_link(void) {
  bccam_uart_service_test_start_firmware_establishment();
  bccam_uart_service_test_poll_once();
  complete_service_link_establishment();
}

static void complete_console_service_link_establishment(void)
{
  complete_service_link_establishment();

  const bccam_firmware_uart_client_test_trace_entry_t *count_request =
    last_uart_send();
  TEST_ASSERT_EQUAL_UINT8(BCCAM_UART_LINK_OP_GET_SERVICE_COUNT,
                          count_request->bytes[6]);
  const uint8_t count_reply[] = {
    BCCAM_UART_LINK_OP_SERVICE_COUNT, count_request->bytes[7], 1
  };
  service_receive_management(count_reply, sizeof(count_reply));

  const bccam_firmware_uart_client_test_trace_entry_t *descriptor_request =
    last_uart_send();
  TEST_ASSERT_EQUAL_UINT8(BCCAM_UART_LINK_OP_GET_SERVICE_DESCRIPTOR,
                          descriptor_request->bytes[6]);
  const uint8_t descriptor_reply[] = {
    BCCAM_UART_LINK_OP_SERVICE_DESCRIPTOR, descriptor_request->bytes[7], 0,
    7, BCCAM_UART_CONSOLE_CONTRACT_MAJOR, 0, 7,
    'c','o','n','s','o','l','e'
  };
  service_receive_management(descriptor_reply, sizeof(descriptor_reply));
  bccam_uart_service_test_set_console_source_registered(true);
}

static void establish_console_service_link(void) {
  bccam_uart_service_test_start_firmware_establishment();
  bccam_uart_service_test_poll_once();
  complete_console_service_link_establishment();
}

void testDisableDuringForwardingDoesNotPublishFreshConsoleCredit(void) {
  establish_console_service_link();
  const uint8_t sends_before_forward = uart_send_count();

  TEST_ASSERT_EQUAL_INT(BCCAM_UART_OK,
                        bccam_uart_service_test_forward_console());
  bccam_uart_service_test_poll_once();

  TEST_ASSERT_EQUAL_UINT8(sends_before_forward, uart_send_count());
}

void testInitialStateIsUninitialized(void) {
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_UNINITIALIZED,
                        bccam_uart_service_get_state());
}

void testBootloaderIsActiveOnlyWhileReadyOrBusy(void) {
  TEST_ASSERT_FALSE(bccam_uart_service_state_has_active_bootloader(
    BCCAM_UART_SERVICE_STATE_ISP_ENTERING));
  TEST_ASSERT_TRUE(bccam_uart_service_state_has_active_bootloader(
    BCCAM_UART_SERVICE_STATE_ISP_READY));
  TEST_ASSERT_TRUE(bccam_uart_service_state_has_active_bootloader(
    BCCAM_UART_SERVICE_STATE_ISP_BUSY));
  TEST_ASSERT_FALSE(bccam_uart_service_state_has_active_bootloader(
    BCCAM_UART_SERVICE_STATE_ISP_COMPLETE));
}

void testCompatibleStartupBecomesFirmwareActive(void) {
  bccam_uart_service_test_set_state(BCCAM_UART_SERVICE_STATE_FW_ESTABLISHING);
  bccam_uart_service_test_set_firmware_startup_result(
    BCCAM_UART_FIRMWARE_STARTUP_READY);
  bccam_uart_service_test_poll_once();
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_ACTIVE,
                        bccam_uart_service_get_state());
}

void testApiserviceIncompatibilityStopsWithoutResetLoop(void) {
  bccam_uart_service_test_startup_recovery_report_t report = {0};
  bccam_uart_service_test_set_state(BCCAM_UART_SERVICE_STATE_FW_ESTABLISHING);
  bccam_uart_service_test_set_firmware_startup_result(
    BCCAM_UART_FIRMWARE_STARTUP_INCOMPATIBLE);
  bccam_uart_service_test_set_firmware_apiservice_probe_phase(
    BCCAM_UART_APISERVICE_PROBE_WAITING_FOR_APISERVICE);

  bccam_uart_service_test_poll_once();
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_INCOMPATIBLE,
                        bccam_uart_service_get_state());
  TEST_ASSERT_FALSE(bccam_uart_service_test_update_startup_watchdog(100000,
                                                                    &report));
  TEST_ASSERT_EQUAL_UINT32(0, report.reset_count);
}

void testIncompatibleSessionBootNoticeStartsFreshEstablishment(void) {
  bccam_uart_service_test_startup_recovery_report_t report = {0};
  establish_service_link();

  const bccam_firmware_uart_client_test_trace_entry_t *count_request =
    last_uart_send();
  TEST_ASSERT_EQUAL_UINT8(BCCAM_UART_LINK_OP_GET_SERVICE_COUNT,
                          count_request->bytes[6]);
  const uint8_t count_reply[] = {
    BCCAM_UART_LINK_OP_SERVICE_COUNT, count_request->bytes[7], 1
  };
  service_receive_management(count_reply, sizeof(count_reply));

  const bccam_firmware_uart_client_test_trace_entry_t *descriptor_request =
    last_uart_send();
  TEST_ASSERT_EQUAL_UINT8(BCCAM_UART_LINK_OP_GET_SERVICE_DESCRIPTOR,
                          descriptor_request->bytes[6]);
  const uint8_t descriptor_reply[] = {
    BCCAM_UART_LINK_OP_SERVICE_DESCRIPTOR, descriptor_request->bytes[7], 0,
    7, BCCAM_UART_APISERVICE_CONTRACT_MAJOR + 1u, 0, 3,
    'a','p','i'
  };
  const uint8_t sends_before_incompatible = uart_send_count();
  service_receive_management(descriptor_reply, sizeof(descriptor_reply));
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_INCOMPATIBLE,
                        bccam_uart_service_get_state());
  TEST_ASSERT_EQUAL_UINT8(sends_before_incompatible, uart_send_count());
  TEST_ASSERT_EQUAL_UINT16(1,
    bccam_uart_service_test_incompatible_report_count());

  bccam_uart_service_test_poll_once();
  bccam_uart_service_test_poll_once();
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_INCOMPATIBLE,
                        bccam_uart_service_get_state());
  TEST_ASSERT_EQUAL_UINT8(sends_before_incompatible, uart_send_count());
  TEST_ASSERT_EQUAL_UINT16(1,
    bccam_uart_service_test_incompatible_report_count());
  TEST_ASSERT_FALSE(bccam_uart_service_test_update_startup_watchdog(100000,
                                                                    &report));
  TEST_ASSERT_EQUAL_UINT32(0, report.reset_count);

  const uint8_t boot_notice[] = { BCCAM_UART_LINK_OP_BOOT_NOTICE, 0 };
  service_receive_management(boot_notice, sizeof(boot_notice));
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_ESTABLISHING,
                        bccam_uart_service_get_state());
  TEST_ASSERT_EQUAL_UINT8((uint8_t)(sends_before_incompatible + 1u),
                          uart_send_count());
  const bccam_firmware_uart_client_test_trace_entry_t *new_establish =
    last_uart_send();
  TEST_ASSERT_EQUAL_UINT8(BCCAM_UART_LINK_OP_ESTABLISH,
                          new_establish->bytes[6]);
}

void testCompatibleActiveBootNoticeMapsServiceToFreshEstablishment(void) {
  establish_service_link();
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_ACTIVE,
                        bccam_uart_service_get_state());
  const uint8_t sends_before_boot = uart_send_count();
  const uint8_t boot_notice[] = { BCCAM_UART_LINK_OP_BOOT_NOTICE, 0 };
  service_receive_management(boot_notice, sizeof(boot_notice));
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_ESTABLISHING,
                        bccam_uart_service_get_state());
  TEST_ASSERT_EQUAL_UINT8((uint8_t)(sends_before_boot + 1u), uart_send_count());
  TEST_ASSERT_EQUAL_UINT8(BCCAM_UART_LINK_OP_ESTABLISH,
                          last_uart_send()->bytes[6]);
}

void testAbnormalLinkFaultRequestsExternalFirmwareRecovery(void) {
  bccam_uart_service_test_set_state(BCCAM_UART_SERVICE_STATE_FW_ESTABLISHING);
  bccam_uart_service_test_set_firmware_startup_result(
    BCCAM_UART_FIRMWARE_STARTUP_ABNORMAL);
  bccam_uart_service_test_poll_once();
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_RESETTING,
                        bccam_uart_service_get_state());
}

void testRxFaultBeforeEstablishmentDoesNotCreateLinkFault(void) {
  bccam_uart_service_test_start_firmware_establishment();
  const bccam_uart_rx_event_t event = {
    .type = BCCAM_UART_RX_EVENT_FAULT,
    .fault = BCCAM_UART_RX_FAULT_UART_ERROR,
  };
  bccam_uart_service_test_handle_rx_event(&event);
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_ESTABLISHING,
                        bccam_uart_service_get_state());
}

void testBootloaderRequestRemainsAvailableFromIncompatibleState(void) {
  bccam_uart_service_test_set_state(BCCAM_UART_SERVICE_STATE_FW_INCOMPATIBLE);
  bccam_uart_service_test_set_bootloader_enter_result(true);
  TEST_ASSERT_TRUE(bccam_uart_service_test_handle_request(
    BCCAM_UART_SERVICE_TEST_REQ_ENTER_BOOTLOADER));
  bccam_uart_service_test_poll_once();
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_ISP_READY,
                        bccam_uart_service_get_state());
}

void testBootloaderRequestIsRefusedWithoutTouchingTheDeckWhenUart1IsUsed(void) {
  TEST_ASSERT_NULL(bccam_uart_service_bootloader_blocked_by());
  establish_service_link();
  const uint8_t client_events = bccam_firmware_uart_client_test_trace_count();
  const uint8_t controller_events = bccam_deck_controller_test_trace_count();
  uart1_user = &uart1_deck;

  TEST_ASSERT_EQUAL_STRING("bcLighthouse4",
                           bccam_uart_service_bootloader_blocked_by());
  TEST_ASSERT_FALSE(bccam_uart_service_test_handle_request(
    BCCAM_UART_SERVICE_TEST_REQ_ENTER_BOOTLOADER));

  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_ACTIVE,
                        bccam_uart_service_get_state());
  TEST_ASSERT_EQUAL_UINT8(client_events,
                          bccam_firmware_uart_client_test_trace_count());
  TEST_ASSERT_EQUAL_UINT8(controller_events,
                          bccam_deck_controller_test_trace_count());
}

void testBootloaderRequestIsRefusedWhenAnAppUsesUart1(void) {
  establish_service_link();
  bccam_bootloader_uart_client_test_set_uart_in_use(true);

  TEST_ASSERT_NOT_NULL(bccam_uart_service_bootloader_blocked_by());
  TEST_ASSERT_FALSE(bccam_uart_service_test_handle_request(
    BCCAM_UART_SERVICE_TEST_REQ_ENTER_BOOTLOADER));
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_ACTIVE,
                        bccam_uart_service_get_state());
}

void testFlashWriteRequiresReadyBootloader(void) {
  const uint8_t bytes[] = {1, 2, 3, 4};
  TEST_ASSERT_FALSE(bccam_uart_service_write_flash(0, sizeof(bytes), bytes,
                                                    sizeof(bytes)));
  bccam_uart_service_test_set_state(BCCAM_UART_SERVICE_STATE_ISP_READY);
  TEST_ASSERT_TRUE(bccam_uart_service_test_flash_write_allowed());
}

void testHashIsIdleBeforeAnyRequest(void) {
  uint8_t sha256[DECK_MEMORY_SHA256_SIZE];
  TEST_ASSERT_EQUAL_INT(DECK_MEMORY_HASH_IDLE,
                        bccam_uart_service_hash_result(sha256));
}

void testHashFailsWhenBootloaderIsNotReady(void) {
  uint8_t sha256[DECK_MEMORY_SHA256_SIZE];
  TEST_ASSERT_FALSE(bccam_uart_service_hash_start(0, 1024));
  TEST_ASSERT_EQUAL_INT(DECK_MEMORY_HASH_FAILED,
                        bccam_uart_service_hash_result(sha256));
}

void testHashReturnsRomResultWhenBootloaderIsReady(void) {
  uint8_t response[4 + DECK_MEMORY_SHA256_SIZE] = { 'O', 'K', 32, 0 };
  for (uint8_t i = 0; i < DECK_MEMORY_SHA256_SIZE; i++) {
    response[4 + i] = i;
  }
  bccam_uart_service_test_set_state(BCCAM_UART_SERVICE_STATE_ISP_READY);
  bccam_bootloader_uart_client_test_trace_reset();
  bccam_bootloader_uart_client_test_queue_rx(response, sizeof(response));

  TEST_ASSERT_TRUE(bccam_uart_service_hash_start(0, 1024));

  uint8_t sha256[DECK_MEMORY_SHA256_SIZE];
  TEST_ASSERT_EQUAL_INT(DECK_MEMORY_HASH_DONE,
                        bccam_uart_service_hash_result(sha256));
  TEST_ASSERT_EQUAL_UINT8_ARRAY(&response[4], sha256, sizeof(sha256));
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_ISP_READY,
                        bccam_uart_service_get_state());
}

void testHashIsRefusedWhileAnotherIsInProgress(void) {
  bccam_uart_service_test_set_state(BCCAM_UART_SERVICE_STATE_ISP_READY);
  bccam_uart_service_test_set_hash_status(DECK_MEMORY_HASH_BUSY);

  TEST_ASSERT_FALSE(bccam_uart_service_hash_start(0, 1024));

  uint8_t sha256[DECK_MEMORY_SHA256_SIZE];
  TEST_ASSERT_EQUAL_INT(DECK_MEMORY_HASH_BUSY,
                        bccam_uart_service_hash_result(sha256));
}

void testHashFailsWhenRomRefuses(void) {
  const uint8_t response[] = { 'F', 'L', 0x01, 0x02 };
  bccam_uart_service_test_set_state(BCCAM_UART_SERVICE_STATE_ISP_READY);
  bccam_bootloader_uart_client_test_trace_reset();
  bccam_bootloader_uart_client_test_queue_rx(response, sizeof(response));

  TEST_ASSERT_FALSE(bccam_uart_service_hash_start(0, 1024));

  uint8_t sha256[DECK_MEMORY_SHA256_SIZE];
  TEST_ASSERT_EQUAL_INT(DECK_MEMORY_HASH_FAILED,
                        bccam_uart_service_hash_result(sha256));
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_ISP_READY,
                        bccam_uart_service_get_state());
}

void testIdleBootloaderIsEnteredAgainWhenKeepAliveFails(void) {
  bccam_uart_service_test_set_state(BCCAM_UART_SERVICE_STATE_ISP_READY);
  bccam_bootloader_uart_client_test_trace_reset();

  bccam_uart_service_test_poll_once_at(M2T(600));

  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_ISP_ENTERING,
                        bccam_uart_service_get_state());
}

void testLostBootloaderDuringFlashingLeavesTheBootloader(void) {
  const uint8_t ok[] = { 'O', 'K' };
  const uint8_t data[] = { 1, 2, 3, 4 };
  bccam_uart_service_test_set_state(BCCAM_UART_SERVICE_STATE_ISP_READY);
  bccam_bootloader_uart_client_test_trace_reset();
  bccam_bootloader_uart_client_test_queue_rx(ok, sizeof(ok));
  // The first write erases and buffers the data, the session is in progress
  TEST_ASSERT_TRUE(bccam_uart_service_write_flash(0, sizeof(data), data, 100000));

  bccam_uart_service_test_poll_once_at(M2T(600));

  TEST_ASSERT_NOT_EQUAL(BCCAM_UART_SERVICE_STATE_ISP_ENTERING,
                        bccam_uart_service_get_state());
  TEST_ASSERT_FALSE(bccam_uart_service_state_has_active_bootloader(
    bccam_uart_service_get_state()));
  TEST_ASSERT_FALSE(bccam_uart_service_write_flash(sizeof(data), sizeof(data),
                                                   data, 100000));
}

void testIdleBootloaderStaysReadyWhenKeepAliveIsAnswered(void) {
  const uint8_t response[] = { 'O', 'K', 0, 0 };
  bccam_uart_service_test_set_state(BCCAM_UART_SERVICE_STATE_ISP_READY);
  bccam_bootloader_uart_client_test_trace_reset();
  bccam_bootloader_uart_client_test_queue_rx(response, sizeof(response));

  bccam_uart_service_test_poll_once_at(M2T(600));

  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_ISP_READY,
                        bccam_uart_service_get_state());
}

void testPollFailureFormattingKeepsLinkDiagnostics(void) {
  char text[256];
  bccam_firmware_uart_client_observation_t observation = {0};
  observation.link_state = BCCAM_UART_LINK_FAULT;
  observation.apiservice_probe_phase =
    BCCAM_UART_APISERVICE_PROBE_WAITING_FOR_LINK;
  observation.startup_result = BCCAM_UART_FIRMWARE_STARTUP_ABNORMAL;
  observation.counters.tx_failures = 1;
  observation.counters.link_faults = 1;
  bccam_uart_service_test_format_poll_failure(text, sizeof(text),
                                               BCCAM_UART_ERR_LINK_FAULT,
                                               &observation, true);
  TEST_ASSERT_NOT_NULL(strstr(text, "LINK_FAULT"));
  TEST_ASSERT_NOT_NULL(strstr(text, "FAULT"));
}

static const bccam_uart_rx_event_t uart_error_event = {
  .type = BCCAM_UART_RX_EVENT_FAULT,
  .fault = BCCAM_UART_RX_FAULT_UART_ERROR,
};

static void encode_raw_frame_event(bccam_uart_rx_event_t *event,
                                   const uint8_t *payload,
                                   size_t payload_len)
{
  size_t length = 0u;
  event->type = BCCAM_UART_RX_EVENT_RAW_FRAME;
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_OK,
    bccam_uart_frame_encode_version(1, 7, payload, payload_len,
      event->raw_frame.bytes, sizeof(event->raw_frame.bytes), &length));
  event->raw_frame.length = (uint16_t)length;
}

/** Verify byte loss starts a new session, on a deck that was not reset. */
void testUartErrorWhileLinkActiveReestablishesWithoutResettingDeck(void) {
  establish_service_link();
  const uint8_t sends_before_fault = uart_send_count();

  bccam_uart_service_test_handle_rx_event(&uart_error_event);

  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_ESTABLISHING,
                        bccam_uart_service_get_state());
  TEST_ASSERT_EQUAL_UINT8((uint8_t)(sends_before_fault + 1u), uart_send_count());
  complete_service_link_establishment();

  bccam_uart_service_status_t status;
  bccam_uart_service_get_status(&status);
  TEST_ASSERT_EQUAL_UINT16(1u, status.link_faults);
  TEST_ASSERT_EQUAL_UINT16(1u, status.uart_errors);
}

/** Verify a frame failing its CRC is handled like any other byte loss. */
void testCorruptedFrameWhileLinkActiveReestablishesWithoutResettingDeck(void) {
  establish_service_link();
  bccam_uart_rx_event_t event;
  const uint8_t payload[] = { 1, 2, 3 };
  encode_raw_frame_event(&event, payload, sizeof(payload));
  event.raw_frame.bytes[event.raw_frame.length - 1u] ^= 0xffu;

  bccam_uart_service_test_handle_rx_event(&event);

  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_ESTABLISHING,
                        bccam_uart_service_get_state());
}

/** Verify frames the deck sent before seeing ESTABLISH do not reset it. */
void testOldSessionFramesDuringReestablishmentAreIgnored(void) {
  establish_service_link();
  bccam_uart_service_test_handle_rx_event(&uart_error_event);

  bccam_uart_rx_event_t event;
  const uint8_t small[] = { 1, 2, 3 };
  uint8_t large[64] = { 0 };
  encode_raw_frame_event(&event, small, sizeof(small));
  bccam_uart_service_test_handle_rx_event(&event);
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_ESTABLISHING,
                        bccam_uart_service_get_state());

  encode_raw_frame_event(&event, large, sizeof(large));
  bccam_uart_service_test_handle_rx_event(&event);
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_ESTABLISHING,
                        bccam_uart_service_get_state());

  complete_service_link_establishment();
}

/** Verify a session that does not come back still ends in a deck reset. */
void testFailedReestablishmentResetsDeckAfterStartupTimeout(void) {
  establish_service_link();
  bccam_uart_service_test_handle_rx_event(&uart_error_event);

  bccam_uart_service_test_startup_recovery_report_t report;
  TEST_ASSERT_FALSE(bccam_uart_service_test_update_startup_watchdog(
    M2T(500u), &report));
  bccam_uart_service_test_poll_once();
  TEST_ASSERT_FALSE(bccam_uart_service_test_update_startup_watchdog(
    M2T(2999u), &report));
  TEST_ASSERT_TRUE(bccam_uart_service_test_update_startup_watchdog(
    M2T(3000u), &report));
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_RESETTING,
                        bccam_uart_service_get_state());
}

/** Verify overruns in quick succession, as in the field, never reset the deck. */
void testRepeatedLinkFaultsWithoutStableLinkDoNotResetDeck(void) {
  establish_service_link();
  for (unsigned int i = 0u; i < 20u; i++) {
    bccam_uart_service_test_handle_rx_event(&uart_error_event);
    TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_ESTABLISHING,
                          bccam_uart_service_get_state());
    complete_service_link_establishment();
  }

  bccam_uart_service_status_t status;
  bccam_uart_service_get_status(&status);
  TEST_ASSERT_EQUAL_UINT16(20u, status.link_faults);
  TEST_ASSERT_EQUAL_UINT16(20u, status.uart_errors);
}

/** Verify a lost ESTABLISH reply is recovered by sending ESTABLISH again. */
void testLostEstablishReplyIsRetriedWithoutResettingDeck(void) {
  bccam_uart_service_test_startup_recovery_report_t report;
  establish_service_link();
  bccam_uart_service_test_handle_rx_event(&uart_error_event);
  const uint8_t sends_before_retry = uart_send_count();

  // The reply is lost to another overrun, which does not fault an Inactive link.
  bccam_uart_service_test_handle_rx_event(&uart_error_event);
  TEST_ASSERT_EQUAL_UINT8(sends_before_retry, uart_send_count());

  TEST_ASSERT_FALSE(bccam_uart_service_test_update_startup_watchdog(
    M2T(499u), &report));
  bccam_uart_service_test_poll_once();
  TEST_ASSERT_EQUAL_UINT8(sends_before_retry, uart_send_count());

  TEST_ASSERT_FALSE(bccam_uart_service_test_update_startup_watchdog(
    M2T(500u), &report));
  bccam_uart_service_test_poll_once();
  TEST_ASSERT_EQUAL_UINT8((uint8_t)(sends_before_retry + 1u), uart_send_count());

  complete_service_link_establishment();
}

/** Verify a late reply to the previous ESTABLISH does not disturb the retry. */
void testLateReplyToPreviousEstablishIsIgnored(void) {
  bccam_uart_service_test_startup_recovery_report_t report;
  establish_service_link();
  bccam_uart_service_test_handle_rx_event(&uart_error_event);
  const uint8_t late_reply[] = {
    BCCAM_UART_LINK_OP_ESTABLISH_REPLY, last_uart_send()->bytes[7],
    BCCAM_UART_ESTABLISH_ACCEPTED, 1, BCCAM_UART_CAMERA_PROFILE_MTU, 0
  };

  TEST_ASSERT_FALSE(bccam_uart_service_test_update_startup_watchdog(
    M2T(500u), &report));
  bccam_uart_service_test_poll_once();
  service_receive_management(late_reply, sizeof(late_reply));
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_ESTABLISHING,
                        bccam_uart_service_get_state());

  complete_service_link_establishment();
}

/** Verify ESTABLISH is not repeated to a deck that may still be booting. */
void testEstablishIsNotRetriedAfterDeckReset(void) {
  bccam_uart_service_test_startup_recovery_report_t report;
  bccam_uart_service_test_start_firmware_establishment();
  bccam_uart_service_test_poll_once();
  const uint8_t sends_before = uart_send_count();

  TEST_ASSERT_FALSE(bccam_uart_service_test_update_startup_watchdog(
    M2T(500u), &report));
  TEST_ASSERT_FALSE(bccam_uart_service_test_update_startup_watchdog(
    M2T(1000u), &report));
  bccam_uart_service_test_poll_once();
  TEST_ASSERT_EQUAL_UINT8(sends_before, uart_send_count());
}

/** Verify a protocol violation by the deck still resets it. */
void testProtocolViolationWhileLinkActiveResetsDeck(void) {
  establish_service_link();
  const uint8_t malformed[] = { 0xeeu };
  service_receive_management(malformed, sizeof(malformed));
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_RESETTING,
                        bccam_uart_service_get_state());
}

void testRxFaultEventsAreIgnoredOutsideRxFirmwareStates(void) {
  const bccam_uart_rx_event_t event = {
    .type = BCCAM_UART_RX_EVENT_FAULT,
    .fault = BCCAM_UART_RX_FAULT_SYNC_LOST,
  };
  const bccam_uart_service_state_t states[] = {
    BCCAM_UART_SERVICE_STATE_FW_RESETTING,
    BCCAM_UART_SERVICE_STATE_ISP_READY,
  };
  for (size_t i = 0; i < sizeof(states) / sizeof(states[0]); i++) {
    bccam_uart_service_test_set_state(states[i]);
    bccam_uart_service_test_handle_rx_event(&event);
    TEST_ASSERT_EQUAL_INT(states[i], bccam_uart_service_get_state());
  }
}

void testRxFaultInTransportAttachedIncompatibleStateTriggersRecovery(void) {
  establish_service_link();
  bccam_uart_service_test_set_firmware_startup_result(
    BCCAM_UART_FIRMWARE_STARTUP_INCOMPATIBLE);
  bccam_uart_service_test_poll_once();
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_INCOMPATIBLE,
                        bccam_uart_service_get_state());
  const bccam_uart_rx_event_t event = {
    .type = BCCAM_UART_RX_EVENT_FAULT,
    .fault = BCCAM_UART_RX_FAULT_SYNC_LOST,
  };
  // A new session has not re-evaluated compatibility yet.
  bccam_uart_service_test_set_firmware_startup_result(
    BCCAM_UART_FIRMWARE_STARTUP_WAITING);
  bccam_uart_service_test_handle_rx_event(&event);
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_ESTABLISHING,
                        bccam_uart_service_get_state());
}

void testRxEventBatchPollsFirmwareOnceAfterDrain(void) {
  const bccam_uart_rx_event_t events[] = {
    { .type = BCCAM_UART_RX_EVENT_FAULT,
      .fault = BCCAM_UART_RX_FAULT_UART_ERROR },
    { .type = BCCAM_UART_RX_EVENT_FAULT,
      .fault = BCCAM_UART_RX_FAULT_SYNC_LOST },
  };
  bccam_uart_service_test_start_firmware_establishment();
  bccam_uart_service_test_handle_rx_events(events, 2);
  TEST_ASSERT_EQUAL_UINT16(1,
    bccam_uart_service_test_rx_post_drain_poll_count());
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_ESTABLISHING,
                        bccam_uart_service_get_state());
}

void testBootloaderAndFirmwareLifecycleRequestTransitions(void) {
  bccam_uart_service_test_set_state(BCCAM_UART_SERVICE_STATE_FW_ACTIVE);
  TEST_ASSERT_TRUE(bccam_uart_service_test_handle_request(
    BCCAM_UART_SERVICE_TEST_REQ_ENTER_BOOTLOADER));
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_ISP_ENTERING,
                        bccam_uart_service_get_state());

  bccam_uart_service_test_set_state(BCCAM_UART_SERVICE_STATE_ISP_READY);
  TEST_ASSERT_FALSE(bccam_uart_service_test_handle_request(
    BCCAM_UART_SERVICE_TEST_REQ_ENTER_BOOTLOADER));
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_ISP_READY,
                        bccam_uart_service_get_state());

  bccam_uart_service_test_set_state(BCCAM_UART_SERVICE_STATE_ISP_BUSY);
  TEST_ASSERT_TRUE(bccam_uart_service_test_handle_request(
    BCCAM_UART_SERVICE_TEST_REQ_RESET_TO_FIRMWARE));
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_RESETTING,
                        bccam_uart_service_get_state());
}

void testResetRequestRestartsAllFirmwareLifecycleStates(void) {
  const bccam_uart_service_state_t states[] = {
    BCCAM_UART_SERVICE_STATE_FW_ESTABLISHING,
    BCCAM_UART_SERVICE_STATE_FW_ACTIVE,
    BCCAM_UART_SERVICE_STATE_FW_INCOMPATIBLE,
  };
  for (size_t i = 0; i < sizeof(states) / sizeof(states[0]); i++) {
    bccam_uart_service_test_set_state(states[i]);
    TEST_ASSERT_TRUE(bccam_uart_service_test_handle_request(
      BCCAM_UART_SERVICE_TEST_REQ_RESET_TO_FIRMWARE));
    TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_RESETTING,
                          bccam_uart_service_get_state());
  }
}

void testServiceStatusSnapshotAndCacheTrackState(void) {
  bccam_uart_service_status_t status;
  bccam_uart_service_test_set_state(BCCAM_UART_SERVICE_STATE_FW_ACTIVE);
  bccam_uart_service_test_set_firmware_startup_result(
    BCCAM_UART_FIRMWARE_STARTUP_READY);
  memset(&status, 0xff, sizeof(status));
  bccam_uart_service_get_status(&status);
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_ACTIVE,
                        status.service_state);
  TEST_ASSERT_EQUAL_UINT8(BCCAM_UART_LINK_ACTIVE, status.link_state);
  TEST_ASSERT_EQUAL_UINT8(1, status.apiservice_probe_done);
  TEST_ASSERT_EQUAL_INT32(BCCAM_UART_OK, status.last_error);

  bccam_uart_service_test_set_state(BCCAM_UART_SERVICE_STATE_ISP_READY);
  bccam_uart_service_get_status(&status);
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_ISP_READY,
                        status.service_state);
}

void testBootloaderEntrySuspendsFirmwareSession(void) {
  bccam_uart_service_status_t status;
  bccam_uart_service_test_start_firmware_establishment();
  TEST_ASSERT_TRUE(bccam_uart_service_test_handle_request(
    BCCAM_UART_SERVICE_TEST_REQ_ENTER_BOOTLOADER));
  bccam_uart_service_get_status(&status);
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_LINK_INACTIVE, status.link_state);
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_ISP_ENTERING,
                        status.service_state);
}

/**
 * Verify the startup timeout runs from the first poll of the link, not from
 * before the reset of the deck: the reset can take longer than the timeout when
 * another deck keeps the I2C bus busy.
 */
void testStartupDeadlineEdgesAndPhaseDiagnostics(void) {
  const uint32_t first_poll = 5000;
  bccam_uart_service_test_startup_recovery_report_t report = {0};
  bccam_uart_service_test_start_firmware_establishment();
  TEST_ASSERT_EQUAL_STRING(
    "startup stopped while waiting for Camera Link establishment or catalog enumeration.",
    bccam_uart_service_test_startup_phase_message());
  TEST_ASSERT_FALSE(bccam_uart_service_test_update_startup_watchdog(
    first_poll, &report));
  TEST_ASSERT_FALSE(bccam_uart_service_test_update_startup_watchdog(
    first_poll + 2999, &report));
  TEST_ASSERT_EQUAL_UINT32(0, report.reset_count);
  TEST_ASSERT_TRUE(bccam_uart_service_test_update_startup_watchdog(
    first_poll + 3000, &report));
  TEST_ASSERT_EQUAL_UINT32(1, report.reset_count);
  TEST_ASSERT_EQUAL_UINT32(3000, report.timeout_ms);
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_RESETTING,
                        bccam_uart_service_get_state());
}

void testIncompatibleAndReadyStartupDisableDeadlineRecovery(void) {
  bccam_uart_service_test_startup_recovery_report_t report = {0};
  bccam_uart_service_test_set_state(BCCAM_UART_SERVICE_STATE_FW_INCOMPATIBLE);
  bccam_uart_service_test_set_firmware_startup_result(
    BCCAM_UART_FIRMWARE_STARTUP_INCOMPATIBLE);
  TEST_ASSERT_FALSE(bccam_uart_service_test_update_startup_watchdog(3000,
                                                                    &report));
  TEST_ASSERT_EQUAL_UINT32(0, report.reset_count);

  bccam_uart_service_test_set_state(BCCAM_UART_SERVICE_STATE_FW_ACTIVE);
  bccam_uart_service_test_set_firmware_startup_result(
    BCCAM_UART_FIRMWARE_STARTUP_READY);
  TEST_ASSERT_FALSE(bccam_uart_service_test_update_startup_watchdog(6000,
                                                                    &report));
  TEST_ASSERT_EQUAL_UINT32(0, report.reset_count);
}

/** Verify an active link is never reset and a stall above it is reported once. */
void testActiveLinkWithStalledStartupReportsOnceWithoutReset(void) {
  bccam_uart_service_test_startup_recovery_report_t report = {0};
  establish_service_link();
  bccam_uart_service_test_set_firmware_apiservice_probe_phase(
    BCCAM_UART_APISERVICE_PROBE_WAITING_FOR_RESPONSE);

  TEST_ASSERT_FALSE(bccam_uart_service_test_update_startup_watchdog(2999,
                                                                    &report));
  TEST_ASSERT_EQUAL_UINT16(0,
    bccam_uart_service_test_startup_stall_report_count());
  TEST_ASSERT_FALSE(bccam_uart_service_test_update_startup_watchdog(3000,
                                                                    &report));
  TEST_ASSERT_EQUAL_UINT16(1,
    bccam_uart_service_test_startup_stall_report_count());
  TEST_ASSERT_FALSE(bccam_uart_service_test_update_startup_watchdog(100000,
                                                                    &report));
  TEST_ASSERT_EQUAL_UINT16(1,
    bccam_uart_service_test_startup_stall_report_count());
  TEST_ASSERT_EQUAL_UINT32(0, report.reset_count);
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_ACTIVE,
                        bccam_uart_service_get_state());
}

/** Verify a new link session can report its own startup stall. */
void testStartupStallIsReportedAgainAfterLinkRecovery(void) {
  bccam_uart_service_test_startup_recovery_report_t report = {0};
  establish_service_link();
  TEST_ASSERT_FALSE(bccam_uart_service_test_update_startup_watchdog(3000,
                                                                    &report));
  TEST_ASSERT_EQUAL_UINT16(1,
    bccam_uart_service_test_startup_stall_report_count());

  TEST_ASSERT_TRUE(bccam_uart_service_test_handle_request(
    BCCAM_UART_SERVICE_TEST_REQ_RESET_TO_FIRMWARE));
  bccam_uart_service_test_poll_once();
  complete_service_link_establishment();
  TEST_ASSERT_FALSE(bccam_uart_service_test_update_startup_watchdog(3000,
                                                                    &report));
  TEST_ASSERT_EQUAL_UINT16(2,
    bccam_uart_service_test_startup_stall_report_count());
}

void testPollFailureFormattingBoundariesRemainTerminated(void) {
  char one[1] = { 'x' };
  char short_text[8];
  char debug[96];
  memset(short_text, 'x', sizeof(short_text));
  bccam_uart_service_test_format_poll_failure(one, sizeof(one),
                                               BCCAM_UART_ERR_BAD_CRC,
                                               NULL, true);
  bccam_uart_service_test_format_poll_failure(short_text, sizeof(short_text),
                                               BCCAM_UART_ERR_BAD_CRC,
                                               NULL, true);
  bccam_uart_service_test_format_poll_failure(debug, sizeof(debug),
                                               (int)INT32_MIN,
                                               NULL, true);
  TEST_ASSERT_EQUAL_CHAR('\0', one[0]);
  TEST_ASSERT_EQUAL_STRING("UART li", short_text);
  TEST_ASSERT_EQUAL_CHAR('\0', short_text[sizeof(short_text) - 1u]);
  TEST_ASSERT_EQUAL_STRING("UART link poll failed: UNKNOWN (-2147483648)", debug);
}

void testInactiveDiagnosticUsesFinalizedLifecycleName(void) {
  char text[256];
  bccam_firmware_uart_client_observation_t observation = {0};
  observation.link_state = BCCAM_UART_LINK_INACTIVE;
  observation.apiservice_probe_phase =
    BCCAM_UART_APISERVICE_PROBE_WAITING_FOR_LINK;
  observation.startup_result = BCCAM_UART_FIRMWARE_STARTUP_WAITING;
  bccam_uart_service_test_format_poll_failure(text, sizeof(text),
                                               BCCAM_UART_ERR_BAD_CRC,
                                               &observation, true);
  TEST_ASSERT_NOT_NULL(strstr(text, "link=INACTIVE"));
}

static void receive_console_frame(const uint8_t *text, size_t length)
{
  bccam_uart_rx_event_t event = { .type = BCCAM_UART_RX_EVENT_RAW_FRAME };
  size_t frame_length = 0u;
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_OK,
    bccam_uart_frame_encode_version(1, 7, text, length,
      event.raw_frame.bytes, sizeof(event.raw_frame.bytes), &frame_length));
  event.raw_frame.length = (uint16_t)frame_length;
  bccam_uart_service_test_handle_rx_event(&event);
}

static void accept_console_frame(const uint8_t *text, size_t length)
{
  establish_console_service_link();
  console_enabled_after_first_check = true;
  console_accept_output = true;
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_OK, bccam_uart_service_test_forward_console());
  bccam_uart_service_test_poll_once();
  receive_console_frame(text, length);
}

static void recover_firmware_while_disabled(void)
{
  TEST_ASSERT_TRUE(bccam_uart_service_test_handle_request(
    BCCAM_UART_SERVICE_TEST_REQ_RESET_TO_FIRMWARE));
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_RESETTING, bccam_uart_service_get_state());
  bccam_uart_service_test_poll_once();
  complete_console_service_link_establishment();
}

void testAcceptedConsoleFrameSurvivesDisableWithoutRecovery(void)
{
  const uint8_t text[] = "retained console";
  accept_console_frame(text, sizeof(text));
  console_enabled_after_first_check = false;
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_OK, bccam_uart_service_test_forward_console());
  TEST_ASSERT_EQUAL_UINT(0u, console_output_length);
  console_enabled_after_first_check = true;
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_OK, bccam_uart_service_test_forward_console());
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_OK, bccam_uart_service_test_forward_console());
  TEST_ASSERT_EQUAL_UINT(sizeof(text), console_output_length);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(text, console_output, sizeof(text));
}

void testAcceptedConsoleFrameSurvivesRecoveryWhileDisabled(void)
{
  const uint8_t text[] = "retained console";
  accept_console_frame(text, sizeof(text));
  console_enabled_after_first_check = false;
  // Recover before forwarding gets another turn to stage the accepted frame.
  recover_firmware_while_disabled();
  const uint8_t sends_before_forward = uart_send_count();
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_OK, bccam_uart_service_test_forward_console());
  bccam_uart_service_test_poll_once();
  TEST_ASSERT_EQUAL_UINT8(sends_before_forward, uart_send_count());
  TEST_ASSERT_EQUAL_UINT(0u, console_output_length);
  console_enabled_after_first_check = true;
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_OK, bccam_uart_service_test_forward_console());
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_OK, bccam_uart_service_test_forward_console());
  TEST_ASSERT_EQUAL_UINT(sizeof(text), console_output_length);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(text, console_output, sizeof(text));
}

void testPartiallyForwardedConsoleFrameSurvivesRepeatedRecovery(void)
{
  const uint8_t text[] = "console output spanning more than one CRTP packet";
  const uint8_t live[] = "live";
  accept_console_frame(text, sizeof(text));
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_OK, bccam_uart_service_test_forward_console());
  TEST_ASSERT_EQUAL_UINT(CRTP_MAX_DATA_SIZE - 1u, console_output_length);
  console_enabled_after_first_check = false;
  recover_firmware_while_disabled();
  recover_firmware_while_disabled();
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_OK, bccam_uart_service_test_forward_console());
  TEST_ASSERT_EQUAL_UINT(CRTP_MAX_DATA_SIZE - 1u, console_output_length);

  console_enabled_after_first_check = true;
  const uint8_t sends_before_forward = uart_send_count();
  for (unsigned int i = 0u; i < 4u; i++) {
    TEST_ASSERT_EQUAL_INT(BCCAM_UART_OK, bccam_uart_service_test_forward_console());
    bccam_uart_service_test_poll_once();
  }
  TEST_ASSERT_EQUAL_UINT(sizeof(text), console_output_length);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(text, console_output, sizeof(text));
  // Recovery must open one fresh credit, without releasing an old-session slot.
  TEST_ASSERT_EQUAL_UINT8(sends_before_forward + 1u, uart_send_count());
  const bccam_firmware_uart_client_test_trace_entry_t *credit = last_uart_send();
  TEST_ASSERT_EQUAL_UINT8(BCCAM_UART_LINK_OP_CREDIT_UPDATE, credit->bytes[6]);
  TEST_ASSERT_EQUAL_UINT8(7u, credit->bytes[8]);
  TEST_ASSERT_EQUAL_UINT8(1u, credit->bytes[9]);

  receive_console_frame(live, sizeof(live));
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_OK, bccam_uart_service_test_forward_console());
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_OK, bccam_uart_service_test_forward_console());
  TEST_ASSERT_EQUAL_UINT(sizeof(text) + sizeof(live), console_output_length);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(live, &console_output[sizeof(text)], sizeof(live));
}

/** Forward until the console output stops growing. */
static void forward_all_console_output(void)
{
  for (unsigned int i = 0u; i < 8u; i++) {
    TEST_ASSERT_EQUAL_INT(BCCAM_UART_OK, bccam_uart_service_test_forward_console());
    bccam_uart_service_test_poll_once();
  }
}

/** Verify output sent just before a camera reboot is not lost. */
void testConsoleFrameSurvivesCameraBootNotice(void)
{
  const uint8_t text[] = "last words before reboot";
  const uint8_t boot_notice[] = { BCCAM_UART_LINK_OP_BOOT_NOTICE, 0 };
  accept_console_frame(text, sizeof(text));

  service_receive_management(boot_notice, sizeof(boot_notice));
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_ESTABLISHING,
                        bccam_uart_service_get_state());
  complete_console_service_link_establishment();

  forward_all_console_output();
  TEST_ASSERT_EQUAL_UINT(sizeof(text), console_output_length);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(text, console_output, sizeof(text));
}

/** Verify output received before a link fault is not lost. */
void testConsoleFrameSurvivesLinkFault(void)
{
  const uint8_t text[] = "output before fault";
  const uint8_t malformed[] = { 0xeeu };
  accept_console_frame(text, sizeof(text));

  service_receive_management(malformed, sizeof(malformed));
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_RESETTING,
                        bccam_uart_service_get_state());
  bccam_uart_service_test_poll_once();
  complete_console_service_link_establishment();

  forward_all_console_output();
  TEST_ASSERT_EQUAL_UINT(sizeof(text), console_output_length);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(text, console_output, sizeof(text));
}

/** Verify clients see the loss after retained output and before new output. */
void testConsoleLossMarkerFollowsRetainedFrameAfterByteLoss(void)
{
  const uint8_t text[] = "output before loss";
  const uint8_t live[] = "live";
  const uint8_t marker[] = "\r\n[console data lost]\r\n";
  accept_console_frame(text, sizeof(text));

  bccam_uart_service_test_handle_rx_event(&uart_error_event);
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_SERVICE_STATE_FW_ESTABLISHING,
                        bccam_uart_service_get_state());
  complete_console_service_link_establishment();

  forward_all_console_output();
  TEST_ASSERT_EQUAL_UINT(sizeof(text) + sizeof(marker) - 1u,
                         console_output_length);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(text, console_output, sizeof(text));
  TEST_ASSERT_EQUAL_UINT8_ARRAY(marker, &console_output[sizeof(text)],
                                sizeof(marker) - 1u);

  receive_console_frame(live, sizeof(live));
  forward_all_console_output();
  TEST_ASSERT_EQUAL_UINT8_ARRAY(
    live, &console_output[sizeof(text) + sizeof(marker) - 1u], sizeof(live));
}

/** Verify byte loss on a disabled source does not report lost output. */
void testNoConsoleLossMarkerWhenSourceWasDisabled(void)
{
  establish_console_service_link();
  console_enabled_after_first_check = false;
  console_accept_output = true;
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_OK, bccam_uart_service_test_forward_console());

  bccam_uart_service_test_handle_rx_event(&uart_error_event);
  complete_console_service_link_establishment();

  console_enabled_after_first_check = true;
  forward_all_console_output();
  TEST_ASSERT_EQUAL_UINT(0u, console_output_length);
}

/** Verify a frame received after a disable waits until the next enable. */
void testConsoleFrameReceivedWhileDisabledIsForwardedAfterEnable(void)
{
  const uint8_t text[] = "late frame";
  establish_console_service_link();
  console_enabled_after_first_check = true;
  console_accept_output = true;
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_OK, bccam_uart_service_test_forward_console());
  bccam_uart_service_test_poll_once();

  console_enabled_after_first_check = false;
  receive_console_frame(text, sizeof(text));
  TEST_ASSERT_EQUAL_INT(BCCAM_UART_OK, bccam_uart_service_test_forward_console());
  TEST_ASSERT_EQUAL_UINT(0u, console_output_length);

  console_enabled_after_first_check = true;
  forward_all_console_output();
  TEST_ASSERT_EQUAL_UINT(sizeof(text), console_output_length);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(text, console_output, sizeof(text));
}
