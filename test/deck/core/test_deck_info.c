// File under test deck_info.c
#include <string.h>

#include "unity.h"
#include "deck_core.h" // @NO_MODULE
#include "deck_discovery.h" // @NO_MODULE
// @MODULE "deck_info.c"

void deckInfoInit();
void deckInfoTestReset(void);

static const DeckDriver camera = { .pid = 1, .name = "camera", .usedPeriph = DECK_USING_UART2 };
static const DeckDriver lighthouse = { .pid = 2, .name = "lighthouse", .usedPeriph = DECK_USING_UART1 };
static const DeckDriver loco = {
  .pid = 3, .name = "loco", .usedPeriph = DECK_USING_SPI,
  .usedGpio = DECK_USING_IO_1 | DECK_USING_PC10 | DECK_USING_PC11
};
static const DeckDriver flow = {
  .pid = 4, .name = "flow", .usedPeriph = DECK_USING_I2C | DECK_USING_SPI, .usedGpio = DECK_USING_IO_3
};
static const DeckDriver led = { .pid = 5, .name = "led", .usedGpio = DECK_USING_IO_2 | DECK_USING_IO_3 };
static const DeckDriver ai = { .pid = 6, .name = "ai", .usedPeriph = DECK_USING_UART2 };
static const DeckDriver *drivers[] = { &camera, &lighthouse, &loco, &flow, &led, &ai };

static DeckInfo found[DECK_MAX_COUNT];
static int foundCount;
static int nextFound;

static bool backendInit(void) { return true; }
static DeckInfo *backendGetNextDeck(void) {
  return nextFound < foundCount ? &found[nextFound++] : NULL;
}
static const DeckDiscoveryBackend_t backend = {
  .name = "test", .init = backendInit, .getNextDeck = backendGetNextDeck
};

int deckDiscoveryBackendCount(void) { return 1; }
const DeckDiscoveryBackend_t *deckDiscoveryGetBackend(int i) { (void)i; return &backend; }
const DeckDriver *deckFindDriverByVidPid(uint8_t vid, uint8_t pid) {
  (void)vid;
  for (size_t i = 0; i < sizeof(drivers) / sizeof(drivers[0]); i++) {
    if (drivers[i]->pid == pid) {
      return drivers[i];
    }
  }
  return NULL;
}
const DeckDriver *deckFindDriverByName(char *name) { (void)name; return NULL; }

static void install(const DeckDriver *driver) {
  found[foundCount].vid = 0xBC;
  found[foundCount].pid = driver->pid;
  foundCount++;
}

void setUp(void) {
  memset(found, 0, sizeof(found));
  foundCount = 0;
  nextFound = 0;
  deckInfoTestReset();
}

void tearDown(void) {}

void testDecksWithoutConflictAreKept(void) {
  install(&camera);
  install(&lighthouse);
  deckInfoInit();
  TEST_ASSERT_EQUAL_INT(2, deckCount());
}

void testDecksSharingABusAreKept(void) {
  install(&loco);
  install(&flow);
  deckInfoInit();
  TEST_ASSERT_EQUAL_INT(2, deckCount());
}

void testTwoDecksOfTheSameKindDisableAllDecks(void) {
  install(&camera);
  install(&flow);
  install(&camera);
  deckInfoInit();
  TEST_ASSERT_EQUAL_INT(0, deckCount());
}

void testPeripheralConflictDisablesAllDecks(void) {
  install(&ai);
  install(&camera);
  deckInfoInit();
  TEST_ASSERT_EQUAL_INT(0, deckCount());
}

void testGpioConflictDisablesAllDecks(void) {
  install(&flow);
  install(&led);
  deckInfoInit();
  TEST_ASSERT_EQUAL_INT(0, deckCount());
}

void testUserOfAPeripheralIsFound(void) {
  install(&camera);
  install(&flow);
  install(&lighthouse);
  deckInfoInit();
  TEST_ASSERT_EQUAL_PTR(deckInfo(2), deckFindPeriphUser(deckInfo(0), DECK_USING_UART1));
}

void testDeckUsingThePinsAsGpioIsAUserOfThePeripheral(void) {
  install(&loco);
  install(&camera);
  deckInfoInit();
  TEST_ASSERT_EQUAL_PTR(deckInfo(0), deckFindPeriphUser(deckInfo(1), DECK_USING_UART1));
}

void testUnusedPeripheralHasNoUser(void) {
  install(&camera);
  install(&flow);
  deckInfoInit();
  TEST_ASSERT_NULL(deckFindPeriphUser(deckInfo(0), DECK_USING_UART1));
}

void testTheDeckAskingIsNotAUser(void) {
  install(&camera);
  deckInfoInit();
  TEST_ASSERT_NULL(deckFindPeriphUser(deckInfo(0), DECK_USING_UART2));
  TEST_ASSERT_EQUAL_PTR(deckInfo(0), deckFindPeriphUser(NULL, DECK_USING_UART2));
}

void testSharedBusesHaveNoUser(void) {
  install(&camera);
  install(&flow);
  deckInfoInit();
  TEST_ASSERT_NULL(deckFindPeriphUser(deckInfo(0), DECK_USING_SPI | DECK_USING_I2C));
}
