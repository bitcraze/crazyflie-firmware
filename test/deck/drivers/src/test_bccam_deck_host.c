#include <stdint.h>
#include <string.h>

#include "unity.h"
#include "deck_core.h" // @NO_MODULE
#include "deckctrl_gpio.h" // @NO_MODULE
#include "bccam_uart_service.h" // @NO_MODULE
#include "syslink2_apiservice.h" // @NO_MODULE
#include "bccam_apiservice.h" // @NO_MODULE
#include "task.h" // @NO_MODULE
// @MODULE "bccam_deck.c"

extern const DeckDriver *driver_bccam_deck;
void bccam_deck_test_reset(void);

uint8_t bccam_uart_service_link_state_log;
static uint8_t gpio_direction_count;
static uint8_t gpio_write_count;
static uint8_t service_init_count;
static uint8_t delay_count;
static DeckCtrlGPIOPin direction_pins[2];
static DeckCtrlGPIOPin write_pins[2];
static uint32_t write_values[2];
static bccam_uart_service_state_t service_state;
static DeckInfo deck_info;

bool deckctrl_gpio_set_direction(DeckInfo *info, DeckCtrlGPIOPin pin,
                                 uint32_t direction) {
  (void)info;
  TEST_ASSERT_EQUAL_UINT32(OUTPUT, direction);
  direction_pins[gpio_direction_count++] = pin;
  return true;
}

bool deckctrl_gpio_write(DeckInfo *info, DeckCtrlGPIOPin pin, uint32_t value) {
  (void)info;
  write_pins[gpio_write_count] = pin;
  write_values[gpio_write_count] = value;
  gpio_write_count++;
  return true;
}

void vTaskDelay(const TickType_t ticks) {
  TEST_ASSERT_EQUAL_UINT32(M2T(50), ticks);
  delay_count++;
}

void bccam_uart_service_init(DeckInfo *info) {
  TEST_ASSERT_EQUAL_PTR(&deck_info, info);
  service_init_count++;
}
static bccam_uart_runtime_t fake_runtime;
static uint8_t apiservice_init_count;
static bccam_uart_runtime_t *apiservice_init_runtime;
bccam_uart_runtime_t *bccam_uart_service_runtime(void) {
  return &fake_runtime;
}
void syslink2_apiservice_init(bccam_uart_runtime_t *runtime) {
  TEST_ASSERT_EQUAL_UINT8(1, service_init_count);
  apiservice_init_runtime = runtime;
  apiservice_init_count++;
}
static uint8_t endpoint_init_count;
int bccam_apiservice_init(void) {
  TEST_ASSERT_EQUAL_UINT8(1, apiservice_init_count);
  endpoint_init_count++;
  return 0;
}
void bccam_uart_service_get_status(bccam_uart_service_status_t *status) {
  memset(status, 0, sizeof(*status));
  status->service_state = service_state;
}
bool bccam_uart_service_state_has_active_bootloader(
  bccam_uart_service_state_t state) {
  return state == BCCAM_UART_SERVICE_STATE_ISP_READY ||
         state == BCCAM_UART_SERVICE_STATE_ISP_BUSY;
}
static const char *blocked_by;
const char *bccam_uart_service_bootloader_blocked_by(void) { return blocked_by; }
void bccam_uart_service_request_bootloader(void) {}
void bccam_uart_service_request_firmware(void) {}
bool bccam_uart_service_write_flash(uint32_t address, uint8_t length,
                                    const uint8_t *data, uint32_t image_size) {
  (void)address; (void)length; (void)data; (void)image_size; return true;
}
bool bccam_uart_service_read_flash(uint32_t address, uint8_t length,
                                   uint8_t *data) {
  (void)address; (void)length; (void)data; return true;
}
bool bccam_uart_service_hash_start(uint32_t address, uint32_t length) {
  (void)address; (void)length; return true;
}
deckMemoryHashStatus_t bccam_uart_service_hash_result(uint8_t *sha256) {
  (void)sha256; return DECK_MEMORY_HASH_IDLE;
}

void setUp(void) {
  memset(&deck_info, 0, sizeof(deck_info));
  gpio_direction_count = 0;
  gpio_write_count = 0;
  service_init_count = 0;
  apiservice_init_count = 0;
  apiservice_init_runtime = NULL;
  endpoint_init_count = 0;
  delay_count = 0;
  blocked_by = NULL;
  service_state = BCCAM_UART_SERVICE_STATE_UNINITIALIZED;
  bccam_deck_test_reset();
}

void tearDown(void) {}

static void assert_no_init_side_effects(void) {
  TEST_ASSERT_EQUAL_UINT8(0, gpio_direction_count);
  TEST_ASSERT_EQUAL_UINT8(0, gpio_write_count);
  TEST_ASSERT_EQUAL_UINT8(0, service_init_count);
  TEST_ASSERT_EQUAL_UINT8(0, apiservice_init_count);
  TEST_ASSERT_EQUAL_UINT8(0, endpoint_init_count);
  TEST_ASSERT_EQUAL_UINT8(0, delay_count);
  TEST_ASSERT_FALSE(driver_bccam_deck->test());
}

void testMissingBoardRevisionIsRejectedWithoutHardwareOrProtocolSideEffects(void) {
  deck_info.boardRevision = NULL;
  driver_bccam_deck->init(&deck_info);
  assert_no_init_side_effects();
}

void testInitPowersDeckAndSelectsConnectorUart2(void) {
  deck_info.boardRevision = "G";
  driver_bccam_deck->init(&deck_info);

  TEST_ASSERT_EQUAL_UINT8(2, gpio_direction_count);
  TEST_ASSERT_EQUAL_UINT8(2, gpio_write_count);
  // UART_SEL is set before the deck is powered, so the QCC never boots with
  // it undefined. LOW tells the deck firmware to use connector UART2.
  TEST_ASSERT_EQUAL_INT(DECKCTRL_GPIO_PIN_0, direction_pins[0]);
  TEST_ASSERT_EQUAL_INT(DECKCTRL_GPIO_PIN_12, direction_pins[1]);
  TEST_ASSERT_EQUAL_INT(DECKCTRL_GPIO_PIN_0, write_pins[0]);
  TEST_ASSERT_EQUAL_INT(DECKCTRL_GPIO_PIN_12, write_pins[1]);
  TEST_ASSERT_EQUAL_UINT32(LOW, write_values[0]);
  TEST_ASSERT_EQUAL_UINT32(HIGH, write_values[1]);
  TEST_ASSERT_EQUAL_UINT8(1, delay_count);
  TEST_ASSERT_EQUAL_UINT8(1, service_init_count);
  TEST_ASSERT_EQUAL_UINT8(1, apiservice_init_count);
  TEST_ASSERT_EQUAL_PTR(&fake_runtime, apiservice_init_runtime);
  TEST_ASSERT_EQUAL_UINT8(1, endpoint_init_count);
  TEST_ASSERT_TRUE(driver_bccam_deck->test());
  TEST_ASSERT_BITS_HIGH(DECK_MEMORY_MASK_STARTED,
                        driver_bccam_deck->memoryDef->properties());
}

void testUart1IsNotClaimedToAllowDecksUsingIt(void) {
  TEST_ASSERT_EQUAL_HEX32(DECK_USING_UART2, driver_bccam_deck->usedPeriph);
}

void testDeckPropertiesReportUpgradeBlocked(void) {
  TEST_ASSERT_BITS_LOW(DECK_MEMORY_MASK_UPGRADE_BLOCKED,
                       driver_bccam_deck->memoryDef->properties());
  blocked_by = "bcLighthouse4";
  TEST_ASSERT_BITS_HIGH(DECK_MEMORY_MASK_UPGRADE_BLOCKED,
                        driver_bccam_deck->memoryDef->properties());
}

void testDeckPropertiesOnlyReportBootloaderActiveForReadyAndBusy(void) {
  service_state = BCCAM_UART_SERVICE_STATE_ISP_ENTERING;
  TEST_ASSERT_BITS_LOW(DECK_MEMORY_MASK_BOOT_LOADER_ACTIVE,
                       driver_bccam_deck->memoryDef->properties());
  service_state = BCCAM_UART_SERVICE_STATE_ISP_READY;
  TEST_ASSERT_BITS_HIGH(DECK_MEMORY_MASK_BOOT_LOADER_ACTIVE,
                        driver_bccam_deck->memoryDef->properties());
  service_state = BCCAM_UART_SERVICE_STATE_ISP_BUSY;
  TEST_ASSERT_BITS_HIGH(DECK_MEMORY_MASK_BOOT_LOADER_ACTIVE,
                        driver_bccam_deck->memoryDef->properties());
}
