// File under test deck_memory.c
#include "deck_memory.h"

#include "unity.h"
#include "mock_deck_core.h"
#include "mock_mem.h"

#include <string.h>

// Functions under test
bool handleMemRead(const uint8_t internal_id, const uint32_t memAddr, const uint8_t readLen, uint8_t* buffer);
bool handleMemWrite(const uint8_t internal_id, const uint32_t memAddr, const uint8_t writeLen, const uint8_t* buffer);


// Fixtures
uint8_t stockDeckPropertiesPrimary;
uint8_t stockDeckPropertiesPrimaryFcn() { return stockDeckPropertiesPrimary; }

uint8_t stockDeckPropertiesSecondary;
uint8_t stockDeckPropertiesSecondaryFcn() { return stockDeckPropertiesSecondary; }

uint32_t read_vAddr;
uint8_t read_len;
bool read_isCalled;
bool mockRead(const uint32_t vAddr, const uint8_t len, uint8_t* buffer) { read_isCalled = true; read_vAddr = vAddr; read_len = len; return true; }

uint32_t write_vAddr;
uint8_t write_len;
bool write_isCalled;
const DeckMemDef_t* write_memDef;
bool mockWrite(const uint32_t vAddr, const uint8_t len, const uint8_t* buffer, const DeckMemDef_t* memDef) { write_isCalled = true; write_vAddr = vAddr; write_len = len; write_memDef = memDef; return true; }

bool command_isCalled;
void mockCommand() {command_isCalled = true;}

bool hashStart_isCalled;
uint32_t hashStart_vAddr;
uint32_t hashStart_len;
bool hashStart_result;
bool mockHashStart(const uint32_t vAddr, const uint32_t len) {
    hashStart_isCalled = true;
    hashStart_vAddr = vAddr;
    hashStart_len = len;
    return hashStart_result;
}

deckMemoryHashStatus_t hashResult_status;
uint8_t hashResult_value[DECK_MEMORY_SHA256_SIZE];
deckMemoryHashStatus_t mockHashResult(uint8_t sha256[DECK_MEMORY_SHA256_SIZE]) {
    memcpy(sha256, hashResult_value, DECK_MEMORY_SHA256_SIZE);
    return hashResult_status;
}


char* stockName = "A name";
DeckMemDef_t stockPrimaryMemDef;
DeckMemDef_t stockSecondaryMemDef;
DeckDriver stockDriver;
DeckInfo stockInfo;

DeckDriver driverNoMem = { .memoryDef = 0 };
DeckInfo deckNoMem = { .driver = &driverNoMem };


// Constants
#define DECK_INFO_START 1
#define SIZE_ONE_DECK_INFO 0x20

#define DECK_0_INFO_PRIMARY   (DECK_INFO_START + 0 * SIZE_ONE_DECK_INFO)
#define DECK_0_INFO_SECONDARY (DECK_INFO_START + 1 * SIZE_ONE_DECK_INFO)
#define DECK_1_INFO_PRIMARY   (DECK_INFO_START + 2 * SIZE_ONE_DECK_INFO)
#define DECK_1_INFO_SECONDARY (DECK_INFO_START + 3 * SIZE_ONE_DECK_INFO)
#define DECK_2_INFO_PRIMARY   (DECK_INFO_START + 4 * SIZE_ONE_DECK_INFO)
#define DECK_2_INFO_SECONDARY (DECK_INFO_START + 5 * SIZE_ONE_DECK_INFO)
#define DECK_3_INFO_PRIMARY   (DECK_INFO_START + 6 * SIZE_ONE_DECK_INFO)
#define DECK_3_INFO_SECONDARY (DECK_INFO_START + 7 * SIZE_ONE_DECK_INFO)

#define DECK_COMMAND_START 0x1000
#define SIZE_ONE_DECK_COMMAND 0x20

#define DECK_0_CMD_PRIMARY   (DECK_COMMAND_START + 0 * SIZE_ONE_DECK_INFO)
#define DECK_0_CMD_SECONDARY (DECK_COMMAND_START + 1 * SIZE_ONE_DECK_INFO)
#define DECK_1_CMD_PRIMARY   (DECK_COMMAND_START + 2 * SIZE_ONE_DECK_INFO)
#define DECK_1_CMD_SECONDARY (DECK_COMMAND_START + 3 * SIZE_ONE_DECK_INFO)
#define DECK_2_CMD_PRIMARY   (DECK_COMMAND_START + 4 * SIZE_ONE_DECK_INFO)
#define DECK_2_CMD_SECONDARY (DECK_COMMAND_START + 5 * SIZE_ONE_DECK_INFO)
#define DECK_3_CMD_PRIMARY   (DECK_COMMAND_START + 6 * SIZE_ONE_DECK_INFO)
#define DECK_3_CMD_SECONDARY (DECK_COMMAND_START + 7 * SIZE_ONE_DECK_INFO)

#define BUF_SIZE 0xff
uint8_t buffer[BUF_SIZE];

#define DECK_MEM_MAP_SIZE 0x10000000

// Bit field 1
const uint8_t MASK_IS_VALID                      = 1;
const uint8_t MASK_IS_STARTED                    = 2;
const uint8_t MASK_SUPPORTS_READ                 = 4;
const uint8_t MASK_SUPPORTS_WRITE                = 8;
const uint8_t MASK_SUPPORTS_UPGRADE              = 16;
const uint8_t MASK_UPGRADE_REQUIRED              = 32;
const uint8_t MASK_BOOTLOADER_ACTIVE             = 64;

// Bit field 2
const uint8_t MASK_RESET_TO_FW_SUPPORTED         = 1;
const uint8_t MASK_RESET_TO_BOOTLOADER_SUPPORTED = 2;
const uint8_t MASK_SHA256_SUPPORTED              = 4;

// Commands
const uint8_t MASK_RESET_TO_FW         = 1;
const uint8_t MASK_RESET_TO_BOOTLOADER = 2;
const uint8_t MASK_SHA256              = 4;

const uint32_t COMMAND_ADR = 4;
const uint32_t HASH_ADDRESS_ADR = 8;
const uint32_t HASH_LENGTH_ADR = 12;

#define HASH_RESULT_START 0x2000
#define SIZE_ONE_HASH_RESULT 0x40
#define DECK_0_HASH_PRIMARY   (HASH_RESULT_START + 0 * SIZE_ONE_HASH_RESULT)
#define DECK_0_HASH_SECONDARY (HASH_RESULT_START + 1 * SIZE_ONE_HASH_RESULT)
#define DECK_1_HASH_PRIMARY   (HASH_RESULT_START + 2 * SIZE_ONE_HASH_RESULT)

#define HASH_OFFS_STATUS  0x00
#define HASH_OFFS_ADDRESS 0x04
#define HASH_OFFS_LENGTH  0x08
#define HASH_OFFS_VALUE   0x0C

void setUp() {
    memset(buffer, 0, BUF_SIZE);
    stockDeckPropertiesPrimary = 0;
    stockDeckPropertiesSecondary = 0;

    // Stock deck definition
    memset(&stockPrimaryMemDef, 0, sizeof(stockPrimaryMemDef));
    stockPrimaryMemDef.properties = stockDeckPropertiesPrimaryFcn;
    stockPrimaryMemDef.id = "anId";

    memset(&stockSecondaryMemDef, 0, sizeof(stockSecondaryMemDef));
    stockSecondaryMemDef.properties = stockDeckPropertiesSecondaryFcn;

    memset(&stockDriver, 0, sizeof(stockDriver));
    stockDriver.memoryDef = &stockPrimaryMemDef;

    // Set no secondary memory as default to simplify testing
    stockDriver.memoryDefSecondary = 0;

    stockDriver.name = stockName;

    memset(&stockInfo, 0, sizeof(stockInfo));
    stockInfo.driver = &stockDriver;

    read_isCalled = false;
    read_vAddr = 0;
    read_len = 0;

    write_isCalled = false;
    write_vAddr = 0;
    write_len = 0;
    write_memDef = 0;

    command_isCalled = false;

    hashStart_isCalled = false;
    hashStart_vAddr = 0;
    hashStart_len = 0;
    hashStart_result = true;
    hashResult_status = DECK_MEMORY_HASH_IDLE;
    for (int i = 0; i < DECK_MEMORY_SHA256_SIZE; i++) {
        hashResult_value[i] = 0x80 + i;
    }
}

static void requestHash(uint32_t commandAdr, uint32_t address, uint32_t length) {
    uint8_t range[8];
    memcpy(&range[0], &address, 4);
    memcpy(&range[4], &length, 4);
    uint8_t command = MASK_SHA256;

    deckCount_ExpectAndReturn(2);
    handleMemWrite(0, commandAdr + HASH_ADDRESS_ADR, sizeof(range), range);
    deckCount_ExpectAndReturn(2);
    handleMemWrite(0, commandAdr + COMMAND_ADR, 1, &command);
}

void testFirstByteOfInfoIsVersion() {
    // Fixture
    deckCount_ExpectAndReturn(0);

    // Test
    handleMemRead(0, 0, 1, buffer);

    // Assert
    TEST_ASSERT_EQUAL_UINT8(3, buffer[0]);
}

void testNoInstalledDecks() {
    // Fixture
    deckCount_ExpectAndReturn(0);

    // Test
    handleMemRead(0, 0, BUF_SIZE, buffer);

    // Assert
    TEST_ASSERT_EQUAL_UINT8(0, buffer[DECK_0_INFO_PRIMARY] & MASK_IS_VALID);
    TEST_ASSERT_EQUAL_UINT8(0, buffer[DECK_0_INFO_SECONDARY] & MASK_IS_VALID);
    TEST_ASSERT_EQUAL_UINT8(0, buffer[DECK_1_INFO_PRIMARY] & MASK_IS_VALID);
    TEST_ASSERT_EQUAL_UINT8(0, buffer[DECK_1_INFO_SECONDARY] & MASK_IS_VALID);
    TEST_ASSERT_EQUAL_UINT8(0, buffer[DECK_2_INFO_PRIMARY] & MASK_IS_VALID);
    TEST_ASSERT_EQUAL_UINT8(0, buffer[DECK_2_INFO_SECONDARY] & MASK_IS_VALID);
    TEST_ASSERT_EQUAL_UINT8(0, buffer[DECK_3_INFO_PRIMARY] & MASK_IS_VALID);
    TEST_ASSERT_EQUAL_UINT8(0, buffer[DECK_3_INFO_SECONDARY] & MASK_IS_VALID);
}

void testTwoDecksWithoutMemorySupport() {
    // Fixture
    deckCount_ExpectAndReturn(2);
    deckInfo_ExpectAndReturn(0, &deckNoMem);
    deckInfo_ExpectAndReturn(1, &deckNoMem);

    // Test
    handleMemRead(0, 0, BUF_SIZE, buffer);

    // Assert
    TEST_ASSERT_EQUAL_UINT8(0, buffer[DECK_0_INFO_PRIMARY] & MASK_IS_VALID);
    TEST_ASSERT_EQUAL_UINT8(0, buffer[DECK_0_INFO_SECONDARY] & MASK_IS_VALID);
    TEST_ASSERT_EQUAL_UINT8(0, buffer[DECK_1_INFO_PRIMARY] & MASK_IS_VALID);
    TEST_ASSERT_EQUAL_UINT8(0, buffer[DECK_1_INFO_SECONDARY] & MASK_IS_VALID);
}

void testOneDeckReadPrimarySupported() {
    // Fixture
    stockPrimaryMemDef.read = mockRead;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    handleMemRead(0, 0, BUF_SIZE, buffer);

    // Assert
    TEST_ASSERT_EQUAL_UINT8(MASK_IS_VALID | MASK_SUPPORTS_READ, buffer[DECK_0_INFO_PRIMARY]);
}

void testOneDeckWritePrimarySupported() {
    // Fixture
    stockPrimaryMemDef.write = mockWrite;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    handleMemRead(0, 0, BUF_SIZE, buffer);

    // Assert
    TEST_ASSERT_EQUAL_UINT8(MASK_IS_VALID | MASK_SUPPORTS_WRITE, buffer[DECK_0_INFO_PRIMARY]);
}

void testOneDeckUpgradePrimarySupported() {
    // Fixture
    stockPrimaryMemDef.write = mockWrite;
    stockPrimaryMemDef.supportsUpgrade = true;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    handleMemRead(0, 0, BUF_SIZE, buffer);

    // Assert
    TEST_ASSERT_EQUAL_UINT8(MASK_IS_VALID | MASK_SUPPORTS_WRITE | MASK_SUPPORTS_UPGRADE, buffer[DECK_0_INFO_PRIMARY]);
}

void testOneDeckUpgradeBlockedIsNotSupported() {
    // Fixture
    stockPrimaryMemDef.write = mockWrite;
    stockPrimaryMemDef.supportsUpgrade = true;
    stockDeckPropertiesPrimary = DECK_MEMORY_MASK_UPGRADE_BLOCKED;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    handleMemRead(0, 0, BUF_SIZE, buffer);

    // Assert
    TEST_ASSERT_EQUAL_UINT8(MASK_IS_VALID | MASK_SUPPORTS_WRITE, buffer[DECK_0_INFO_PRIMARY]);
}

void testOneDeckPrimaryStarted() {
    // Fixture
    stockDeckPropertiesPrimary = DECK_MEMORY_MASK_STARTED;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    handleMemRead(0, 0, BUF_SIZE, buffer);

    // Assert
    TEST_ASSERT_EQUAL_UINT8(MASK_IS_VALID | MASK_IS_STARTED, buffer[DECK_0_INFO_PRIMARY]);
}

void testOneDeckRequiresPrimaryUpgrade() {
    // Fixture
    stockDeckPropertiesPrimary = DECK_MEMORY_MASK_UPGRADE_REQUIRED;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    handleMemRead(0, 0, BUF_SIZE, buffer);

    // Assert
    TEST_ASSERT_EQUAL_UINT8(MASK_IS_VALID | MASK_UPGRADE_REQUIRED, buffer[DECK_0_INFO_PRIMARY]);
}

void testOneDeckPrimaryInBootloaderMode() {
    // Fixture
    stockDeckPropertiesPrimary = DECK_MEMORY_MASK_BOOT_LOADER_ACTIVE;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    handleMemRead(0, 0, BUF_SIZE, buffer);

    // Assert
    TEST_ASSERT_EQUAL_UINT8(MASK_IS_VALID | MASK_BOOTLOADER_ACTIVE, buffer[DECK_0_INFO_PRIMARY]);
}

void testOneDeckPrimaryNoSupportForCommands() {
    // Fixture
    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    handleMemRead(0, 0, BUF_SIZE, buffer);

    // Assert
    TEST_ASSERT_EQUAL_UINT8(0, buffer[DECK_0_INFO_PRIMARY + 1]);
}

void testOneDeckPrimaryBitFieldSupportsResetToFw() {
    // Fixture
    stockPrimaryMemDef.commandResetToFw = mockCommand;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    handleMemRead(0, 0, BUF_SIZE, buffer);

    // Assert
    TEST_ASSERT_EQUAL_UINT8(MASK_RESET_TO_FW_SUPPORTED, buffer[DECK_0_INFO_PRIMARY + 1]);
}

void testOneDeckPrimaryBitFieldSupportsResetToBootloader() {
    // Fixture
    stockPrimaryMemDef.commandResetToBootloader = mockCommand;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    handleMemRead(0, 0, BUF_SIZE, buffer);

    // Assert
    TEST_ASSERT_EQUAL_UINT8(MASK_RESET_TO_BOOTLOADER_SUPPORTED, buffer[DECK_0_INFO_PRIMARY + 1]);
}

void testOneDeckPrimaryResetToFw() {
    // Fixture
    stockPrimaryMemDef.commandResetToFw = mockCommand;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);
    uint8_t commandBitField = MASK_RESET_TO_FW;

    // Test
    handleMemWrite(0, DECK_0_CMD_PRIMARY + COMMAND_ADR, 1, &commandBitField);

    // Assert
    TEST_ASSERT_TRUE(command_isCalled);
}

void testSecondDeckSecondaryResetToBootloader() {
    // Fixture
    stockSecondaryMemDef.commandResetToBootloader = mockCommand;
    stockDriver.memoryDefSecondary = &stockSecondaryMemDef;

    deckCount_ExpectAndReturn(2);
    deckInfo_ExpectAndReturn(1, &stockInfo);
    uint8_t commandBitField = MASK_RESET_TO_BOOTLOADER;

    // Test
    handleMemWrite(0, DECK_1_CMD_SECONDARY + COMMAND_ADR, 1, &commandBitField);

    // Assert
    TEST_ASSERT_TRUE(command_isCalled);
}

void testCommandForNonExistingDeck() {
    // Fixture
    stockPrimaryMemDef.commandResetToFw = mockCommand;

    deckCount_ExpectAndReturn(0);
    uint8_t commandBitField = MASK_RESET_TO_FW;

    // Test
    bool actual = handleMemWrite(0, DECK_0_CMD_PRIMARY + COMMAND_ADR, 1, &commandBitField);

    // Assert
    TEST_ASSERT_TRUE(actual); // Always true, regardless of "bad" address/data
    TEST_ASSERT_FALSE(command_isCalled);
}

void testOneDeckPrimaryFlashBinarySize() {
    // Fixture
    deckCount_ExpectAndReturn(1);
    // Called 4 times, use Ignore
    deckInfo_IgnoreAndReturn(&stockInfo);
    uint32_t actual = 0;
    stockPrimaryMemDef.newFwSizeP = &actual;
    uint32_t expected = 0x12345678;

    // Test
    handleMemWrite(0, DECK_0_CMD_PRIMARY + 0, 4, (uint8_t*)&expected);

    // Assert
    TEST_ASSERT_EQUAL_UINT32(expected, actual);
}

void testOneDeckPrimaryFlashBinarySizeNoReceptorSet() {
    // Fixture
    deckCount_ExpectAndReturn(1);
    // Called 4 times, use Ignore
    deckInfo_IgnoreAndReturn(&stockInfo);
    uint32_t someData = 4711;

    // Test
    handleMemWrite(0, DECK_0_CMD_PRIMARY + 0, 4, (uint8_t*)&someData);

    // Assert
    // Not testable, but would write to invalid address
}

void testOneDeckSecondaryInfoNotSetByPrimary() {
    // Fixture
    stockPrimaryMemDef.write = mockWrite;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    handleMemRead(0, 0, BUF_SIZE, buffer);

    // Assert
    TEST_ASSERT_EQUAL_UINT8(MASK_IS_VALID | MASK_SUPPORTS_WRITE, buffer[DECK_0_INFO_PRIMARY]);
    TEST_ASSERT_EQUAL_UINT8(0, buffer[DECK_0_INFO_SECONDARY]);
}

void testOneDeckAtleastOneSecondaryInfoBitIsSet() {
    // Fixture
    stockPrimaryMemDef.write = mockWrite;

    stockDriver.memoryDefSecondary = &stockSecondaryMemDef;
    stockSecondaryMemDef.read = mockRead;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    handleMemRead(0, 0, BUF_SIZE, buffer);

    // Assert
    TEST_ASSERT_EQUAL_UINT8(MASK_IS_VALID | MASK_SUPPORTS_WRITE, buffer[DECK_0_INFO_PRIMARY]);
    TEST_ASSERT_EQUAL_UINT8(MASK_IS_VALID | MASK_SUPPORTS_READ, buffer[DECK_0_INFO_SECONDARY]);
}

void testOneDeckRequiredHashPrimary() {
    // Fixture
    stockPrimaryMemDef.requiredHash = 0x12345678;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    handleMemRead(0, 0, BUF_SIZE, buffer);

    // Assert
    TEST_ASSERT_EQUAL_UINT8(0x78, buffer[DECK_0_INFO_PRIMARY + 2]);
    TEST_ASSERT_EQUAL_UINT8(0x56, buffer[DECK_0_INFO_PRIMARY + 3]);
    TEST_ASSERT_EQUAL_UINT8(0x34, buffer[DECK_0_INFO_PRIMARY + 4]);
    TEST_ASSERT_EQUAL_UINT8(0x12, buffer[DECK_0_INFO_PRIMARY + 5]);
}

void testOneDeckRequiredLengthPrimary() {
    // Fixture
    stockPrimaryMemDef.requiredSize = 0x12345678;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    handleMemRead(0, 0, BUF_SIZE, buffer);

    // Assert
    TEST_ASSERT_EQUAL_UINT8(0x78, buffer[DECK_0_INFO_PRIMARY + 6]);
    TEST_ASSERT_EQUAL_UINT8(0x56, buffer[DECK_0_INFO_PRIMARY + 7]);
    TEST_ASSERT_EQUAL_UINT8(0x34, buffer[DECK_0_INFO_PRIMARY + 8]);
    TEST_ASSERT_EQUAL_UINT8(0x12, buffer[DECK_0_INFO_PRIMARY + 9]);
}

void testBaseAddressSecondDeckPrimary() {
    // Fixture
    deckCount_ExpectAndReturn(2);
    deckInfo_ExpectAndReturn(0, &stockInfo);
    deckInfo_ExpectAndReturn(1, &stockInfo);

    uint32_t expected = DECK_MEM_MAP_SIZE * 3;

    // Test
    handleMemRead(0, 0, BUF_SIZE, buffer);

    // Assert
    uint32_t actual = 0;
    memcpy(&actual, &buffer[DECK_1_INFO_PRIMARY + 0x000A], 4);

    TEST_ASSERT_EQUAL_UINT32(expected, actual);
}

void testBaseAddressSecondDeckSecondary() {
    // Fixture
    deckCount_ExpectAndReturn(2);
    deckInfo_ExpectAndReturn(0, &stockInfo);
    deckInfo_ExpectAndReturn(1, &stockInfo);

    stockDriver.memoryDefSecondary = &stockSecondaryMemDef;

    uint32_t expected = DECK_MEM_MAP_SIZE * 3 + DECK_MEM_MAP_SIZE;

    // Test
    handleMemRead(0, 0, BUF_SIZE, buffer);

    // Assert
    uint32_t actual = 0;
    memcpy(&actual, &buffer[DECK_1_INFO_SECONDARY + 0x000A], 4);

    TEST_ASSERT_EQUAL_UINT32(expected, actual);
}

void testNameFirstDeckPrimary() {
    // Fixture
    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    stockDriver.memoryDefSecondary = &stockSecondaryMemDef;

    // Test
    handleMemRead(0, DECK_0_INFO_PRIMARY + 0xe, BUF_SIZE, buffer);

    // Assert
    TEST_ASSERT_EQUAL_STRING("A name:anId", buffer);
}

void testReadOfFiveFirstBytes() {
    // Fixture
    stockPrimaryMemDef.requiredHash = 0x12345678;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    handleMemRead(0, 0, 5, buffer);

    // Assert
    TEST_ASSERT_EQUAL_UINT8(3, buffer[0]);      // Version
    TEST_ASSERT_EQUAL_UINT32(1, buffer[1]);     // valid bit
    TEST_ASSERT_EQUAL_UINT32(0, buffer[2]);     // no bits set
    TEST_ASSERT_EQUAL_UINT32(0x78, buffer[3]);  // Required hash
    TEST_ASSERT_EQUAL_UINT32(0x56, buffer[4]);  // Required hash
}

void testReadNotFromZero() {
    // Fixture
    stockPrimaryMemDef.requiredHash = 0x12345678;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    handleMemRead(0, 4, 2, buffer);

    // Assert
    TEST_ASSERT_EQUAL_UINT32(0x56, buffer[0]);  // Required hash
    TEST_ASSERT_EQUAL_UINT32(0x34, buffer[1]);  // Required hash
}

void testReadFromPrimaryDeckMemory() {
    // Fixture
    stockPrimaryMemDef.read = mockRead;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    bool actual = handleMemRead(0, DECK_MEM_MAP_SIZE + 100, 30, buffer);

    // Assert
    TEST_ASSERT_TRUE(read_isCalled);
    TEST_ASSERT_EQUAL_UINT32(100, read_vAddr);
    TEST_ASSERT_EQUAL_UINT8(30, read_len);
    TEST_ASSERT_TRUE(actual);
}

void testReadFromSecondaryDeckMemory() {
    // Fixture
    stockDriver.memoryDefSecondary = &stockSecondaryMemDef;
    stockSecondaryMemDef.read = mockRead;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    bool actual = handleMemRead(0, DECK_MEM_MAP_SIZE * 2 + 100, 30, buffer);

    // Assert
    TEST_ASSERT_TRUE(read_isCalled);
    TEST_ASSERT_EQUAL_UINT32(100, read_vAddr);
    TEST_ASSERT_EQUAL_UINT8(30, read_len);
    TEST_ASSERT_TRUE(actual);
}

void testReadFromDeckWithoutReadFunction() {
    // Fixture
    stockPrimaryMemDef.read = 0;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    bool actual = handleMemRead(0, DECK_MEM_MAP_SIZE + 100, 30, buffer);

    // Assert
    TEST_ASSERT_FALSE(read_isCalled);
    TEST_ASSERT_FALSE(actual);
}

void testReadFromNonExistingDeck() {
    // Fixture
    deckCount_ExpectAndReturn(0);

    // Test
    bool actual = handleMemRead(0, DECK_MEM_MAP_SIZE + 100, 30, buffer);

    // Assert
    TEST_ASSERT_FALSE(read_isCalled);
    TEST_ASSERT_FALSE(actual);
}

void testWriteToPrimaryDeckMemory() {
    // Fixture
    stockPrimaryMemDef.write = mockWrite;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    bool actual = handleMemWrite(0, DECK_MEM_MAP_SIZE + 100, 30, buffer);

    // Assert
    TEST_ASSERT_TRUE(write_isCalled);
    TEST_ASSERT_EQUAL_UINT32(100, write_vAddr);
    TEST_ASSERT_EQUAL_UINT8(30, write_len);
    TEST_ASSERT_TRUE(actual);
}

void testWriteToSecondaryDeckMemory() {
    // Fixture
    stockSecondaryMemDef.write = mockWrite;
    stockDriver.memoryDefSecondary = &stockSecondaryMemDef;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    bool actual = handleMemWrite(0, DECK_MEM_MAP_SIZE * 2 + 100, 30, buffer);

    // Assert
    TEST_ASSERT_TRUE(write_isCalled);
    TEST_ASSERT_EQUAL_UINT32(100, write_vAddr);
    TEST_ASSERT_EQUAL_UINT8(30, write_len);
    TEST_ASSERT_TRUE(actual);
}

void testWriteToSecondDeckPrimaryMemory() {
    // // Fixture
    stockPrimaryMemDef.write = mockWrite;

    deckCount_ExpectAndReturn(2);
    deckInfo_ExpectAndReturn(1, &stockInfo);

    // Test
    bool actual = handleMemWrite(0, DECK_MEM_MAP_SIZE * 3 + 100, 30, buffer);

    // Assert
    TEST_ASSERT_TRUE(write_isCalled);
    TEST_ASSERT_EQUAL_UINT32(100, write_vAddr);
    TEST_ASSERT_EQUAL_UINT8(30, write_len);
    TEST_ASSERT_TRUE(actual);
}


void testWriteToSecondaryDeckMemoryPassesInMemDef() {
    // Fixture
    stockSecondaryMemDef.write = mockWrite;
    stockDriver.memoryDefSecondary = &stockSecondaryMemDef;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    handleMemWrite(0, DECK_MEM_MAP_SIZE * 2 + 100, 30, buffer);

    // Assert
    TEST_ASSERT_EQUAL_PTR(stockDriver.memoryDefSecondary, write_memDef);
}

void testWriteToSecondDeckSecondaryMemory() {
    // Fixture
    stockSecondaryMemDef.write = mockWrite;
    stockDriver.memoryDefSecondary = &stockSecondaryMemDef;

    deckCount_ExpectAndReturn(2);
    deckInfo_ExpectAndReturn(1, &stockInfo);

    // Test
    bool actual = handleMemWrite(0, DECK_MEM_MAP_SIZE * 4 + 100, 30, buffer);

    // Assert
    TEST_ASSERT_TRUE(write_isCalled);
    TEST_ASSERT_EQUAL_UINT32(100, write_vAddr);
    TEST_ASSERT_EQUAL_UINT8(30, write_len);
    TEST_ASSERT_TRUE(actual);
}

void testWriteToDeckWithoutWriteFunction() {
    // Fixture
    stockPrimaryMemDef.write = 0;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    bool actual = handleMemWrite(0, DECK_MEM_MAP_SIZE + 100, 30, buffer);

    // Assert
    TEST_ASSERT_FALSE(write_isCalled);
    TEST_ASSERT_FALSE(actual);
}

void testWriteToNonExistingDeck() {
    // Fixture
    deckCount_ExpectAndReturn(0);

    // Test
    bool actual = handleMemWrite(0, DECK_MEM_MAP_SIZE + 100, 30, buffer);

    // Assert
    TEST_ASSERT_FALSE(write_isCalled);
    TEST_ASSERT_FALSE(actual);
}

void testOneDeckPrimaryBitFieldSupportsSha256() {
    // Fixture
    stockPrimaryMemDef.hashStart = mockHashStart;
    stockPrimaryMemDef.hashResult = mockHashResult;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    handleMemRead(0, 0, BUF_SIZE, buffer);

    // Assert
    TEST_ASSERT_EQUAL_UINT8(MASK_SHA256_SUPPORTED, buffer[DECK_0_INFO_PRIMARY + 1]);
}

void testSha256NotSupportedWithoutResultFunction() {
    // Fixture
    stockPrimaryMemDef.hashStart = mockHashStart;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    handleMemRead(0, 0, BUF_SIZE, buffer);

    // Assert
    TEST_ASSERT_EQUAL_UINT8(0, buffer[DECK_0_INFO_PRIMARY + 1]);
}

void testSha256CommandStartsHashWithWrittenRange() {
    // Fixture
    stockPrimaryMemDef.hashStart = mockHashStart;
    stockPrimaryMemDef.hashResult = mockHashResult;
    deckInfo_IgnoreAndReturn(&stockInfo);

    // Test
    requestHash(DECK_0_CMD_PRIMARY, 0x12345678, 964128);

    // Assert
    TEST_ASSERT_TRUE(hashStart_isCalled);
    TEST_ASSERT_EQUAL_UINT32(0x12345678, hashStart_vAddr);
    TEST_ASSERT_EQUAL_UINT32(964128, hashStart_len);
}

void testSha256CommandIgnoredWithoutHashSupport() {
    // Fixture
    stockPrimaryMemDef.hashStart = mockHashStart;
    deckInfo_IgnoreAndReturn(&stockInfo);

    // Test
    requestHash(DECK_0_CMD_PRIMARY, 0, 100);

    // Assert
    TEST_ASSERT_FALSE(hashStart_isCalled);
}

void testSha256CommandOnSecondaryMemory() {
    // Fixture
    stockSecondaryMemDef.hashStart = mockHashStart;
    stockSecondaryMemDef.hashResult = mockHashResult;
    stockDriver.memoryDefSecondary = &stockSecondaryMemDef;
    deckInfo_IgnoreAndReturn(&stockInfo);

    // Test
    requestHash(DECK_1_CMD_SECONDARY, 0x100, 0x200);

    // Assert
    TEST_ASSERT_TRUE(hashStart_isCalled);
    TEST_ASSERT_EQUAL_UINT32(0x100, hashStart_vAddr);
    TEST_ASSERT_EQUAL_UINT32(0x200, hashStart_len);
}

void testSha256ResultWhenDone() {
    // Fixture
    stockPrimaryMemDef.hashStart = mockHashStart;
    stockPrimaryMemDef.hashResult = mockHashResult;
    deckInfo_IgnoreAndReturn(&stockInfo);
    requestHash(DECK_0_CMD_PRIMARY, 0x10, 964128);
    hashResult_status = DECK_MEMORY_HASH_DONE;

    deckCount_ExpectAndReturn(2);

    // Test
    bool actual = handleMemRead(0, DECK_0_HASH_PRIMARY, SIZE_ONE_HASH_RESULT, buffer);

    // Assert
    TEST_ASSERT_TRUE(actual);
    TEST_ASSERT_EQUAL_UINT8(DECK_MEMORY_HASH_DONE, buffer[HASH_OFFS_STATUS]);
    uint32_t address;
    uint32_t length;
    memcpy(&address, &buffer[HASH_OFFS_ADDRESS], 4);
    memcpy(&length, &buffer[HASH_OFFS_LENGTH], 4);
    TEST_ASSERT_EQUAL_UINT32(0x10, address);
    TEST_ASSERT_EQUAL_UINT32(964128, length);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(hashResult_value, &buffer[HASH_OFFS_VALUE], DECK_MEMORY_SHA256_SIZE);
}

void testSha256ResultIsReadableInParts() {
    // Fixture
    stockPrimaryMemDef.hashStart = mockHashStart;
    stockPrimaryMemDef.hashResult = mockHashResult;
    deckInfo_IgnoreAndReturn(&stockInfo);
    requestHash(DECK_0_CMD_PRIMARY, 0, 100);
    hashResult_status = DECK_MEMORY_HASH_DONE;

    deckCount_ExpectAndReturn(2);

    // Test
    handleMemRead(0, DECK_0_HASH_PRIMARY + HASH_OFFS_VALUE + 20, 12, buffer);

    // Assert
    TEST_ASSERT_EQUAL_UINT8_ARRAY(&hashResult_value[20], buffer, 12);
}

void testSha256ResultHasNoHashWhileBusy() {
    // Fixture
    stockPrimaryMemDef.hashStart = mockHashStart;
    stockPrimaryMemDef.hashResult = mockHashResult;
    deckInfo_IgnoreAndReturn(&stockInfo);
    requestHash(DECK_0_CMD_PRIMARY, 0, 100);
    hashResult_status = DECK_MEMORY_HASH_BUSY;

    deckCount_ExpectAndReturn(2);

    // Test
    handleMemRead(0, DECK_0_HASH_PRIMARY, SIZE_ONE_HASH_RESULT, buffer);

    // Assert
    uint8_t zeros[DECK_MEMORY_SHA256_SIZE] = {0};
    TEST_ASSERT_EQUAL_UINT8(DECK_MEMORY_HASH_BUSY, buffer[HASH_OFFS_STATUS]);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(zeros, &buffer[HASH_OFFS_VALUE], DECK_MEMORY_SHA256_SIZE);
}

void testSha256ResultFailedWhenStartIsRefused() {
    // Fixture
    stockPrimaryMemDef.hashStart = mockHashStart;
    stockPrimaryMemDef.hashResult = mockHashResult;
    hashStart_result = false;
    hashResult_status = DECK_MEMORY_HASH_DONE;
    deckInfo_IgnoreAndReturn(&stockInfo);
    requestHash(DECK_0_CMD_PRIMARY, 0, 100);

    deckCount_ExpectAndReturn(2);

    // Test
    handleMemRead(0, DECK_0_HASH_PRIMARY, SIZE_ONE_HASH_RESULT, buffer);

    // Assert
    uint8_t zeros[DECK_MEMORY_SHA256_SIZE] = {0};
    TEST_ASSERT_EQUAL_UINT8(DECK_MEMORY_HASH_FAILED, buffer[HASH_OFFS_STATUS]);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(zeros, &buffer[HASH_OFFS_VALUE], DECK_MEMORY_SHA256_SIZE);
}

void testSha256ResultIsEmptyWithoutHashSupport() {
    // Fixture
    deckCount_ExpectAndReturn(1);
    deckInfo_IgnoreAndReturn(&stockInfo);
    memset(buffer, 0xff, BUF_SIZE);

    // Test
    bool actual = handleMemRead(0, DECK_0_HASH_PRIMARY, SIZE_ONE_HASH_RESULT, buffer);

    // Assert
    uint8_t zeros[SIZE_ONE_HASH_RESULT] = {0};
    TEST_ASSERT_TRUE(actual);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(zeros, buffer, SIZE_ONE_HASH_RESULT);
}

void testSha256ResultOfSecondDeck() {
    // Fixture
    stockPrimaryMemDef.hashStart = mockHashStart;
    stockPrimaryMemDef.hashResult = mockHashResult;
    deckInfo_IgnoreAndReturn(&stockInfo);
    requestHash(DECK_1_CMD_PRIMARY, 0x40, 0x80);
    hashResult_status = DECK_MEMORY_HASH_DONE;

    deckCount_ExpectAndReturn(2);

    // Test
    handleMemRead(0, DECK_1_HASH_PRIMARY, SIZE_ONE_HASH_RESULT, buffer);

    // Assert
    uint32_t length;
    memcpy(&length, &buffer[HASH_OFFS_LENGTH], 4);
    TEST_ASSERT_EQUAL_UINT8(DECK_MEMORY_HASH_DONE, buffer[HASH_OFFS_STATUS]);
    TEST_ASSERT_EQUAL_UINT32(0x80, length);
}

void testSha256ResultFromNonExistingDeck() {
    // Fixture
    deckCount_ExpectAndReturn(1);
    memset(buffer, 0xff, BUF_SIZE);

    // Test
    bool actual = handleMemRead(0, DECK_1_HASH_PRIMARY, SIZE_ONE_HASH_RESULT, buffer);

    // Assert
    uint8_t zeros[SIZE_ONE_HASH_RESULT] = {0};
    TEST_ASSERT_TRUE(actual);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(zeros, buffer, SIZE_ONE_HASH_RESULT);
}

void testCommandToDeckWithoutMemoryIsIgnored() {
    // Fixture
    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &deckNoMem);
    uint8_t commandBitField = MASK_RESET_TO_FW | MASK_SHA256;

    // Test
    bool actual = handleMemWrite(0, DECK_0_CMD_PRIMARY + COMMAND_ADR, 1, &commandBitField);

    // Assert
    TEST_ASSERT_TRUE(actual);
}

void testSha256NotSupportedWithoutStartFunction() {
    // Fixture
    stockPrimaryMemDef.hashResult = mockHashResult;

    deckCount_ExpectAndReturn(1);
    deckInfo_ExpectAndReturn(0, &stockInfo);

    // Test
    handleMemRead(0, 0, BUF_SIZE, buffer);

    // Assert
    TEST_ASSERT_EQUAL_UINT8(0, buffer[DECK_0_INFO_PRIMARY + 1]);
}

void testSha256CommandWrittenTogetherWithRangeUsesTheNewRange() {
    // Fixture
    stockPrimaryMemDef.hashStart = mockHashStart;
    stockPrimaryMemDef.hashResult = mockHashResult;
    deckInfo_IgnoreAndReturn(&stockInfo);

    uint8_t data[12] = {0};
    const uint32_t address = 0x100;
    const uint32_t length = 0x2000;
    data[0] = MASK_SHA256;
    memcpy(&data[HASH_ADDRESS_ADR - COMMAND_ADR], &address, 4);
    memcpy(&data[HASH_LENGTH_ADR - COMMAND_ADR], &length, 4);

    deckCount_ExpectAndReturn(1);

    // Test
    handleMemWrite(0, DECK_0_CMD_PRIMARY + COMMAND_ADR, sizeof(data), data);

    // Assert
    TEST_ASSERT_TRUE(hashStart_isCalled);
    TEST_ASSERT_EQUAL_UINT32(address, hashStart_vAddr);
    TEST_ASSERT_EQUAL_UINT32(length, hashStart_len);
}
