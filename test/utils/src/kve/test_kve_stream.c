// File under test kve.c: streamed writes, fetch at an offset, sizes
#include "kve/kve.h"
#include "kve/kve_storage.h"

#include <string.h>

#include "unity.h"

#define KVE_PARTITION_LENGTH (7*1024)

static uint8_t kveData[KVE_PARTITION_LENGTH];
static unsigned writes;
/** Writes that still succeed; the later ones fail, as on an I2C error. */
static unsigned writesBeforeFailure;

static size_t read(size_t address, void* data, size_t length)
{
  if ((length == 0) || (address + length > KVE_PARTITION_LENGTH)) {
    return 0;
  }
  memcpy(data, &kveData[address], length);
  return length;
}

static size_t write(size_t address, const void* data, size_t length)
{
  if ((length == 0) || (address + length > KVE_PARTITION_LENGTH)) {
    return 0;
  }
  if (writesBeforeFailure == 0) {
    return 0;
  }
  writesBeforeFailure--;
  memcpy(&kveData[address], data, length);
  writes++;
  return length;
}

static void flush(void)
{
}

static kveMemory_t kve = {
  .memorySize = KVE_PARTITION_LENGTH,
  .read = read,
  .write = write,
  .flush = flush,
};

static uint8_t pattern[2048];
static uint8_t readBack[2048];

/** Stream pattern[0..length) into key in chunks of chunk bytes. */
static void streamPattern(const char *key, size_t length, size_t chunk)
{
  TEST_ASSERT_TRUE(kveStreamBegin(&kve, key, length));
  for (size_t at = 0; at < length; at += chunk) {
    const size_t n = (length - at) < chunk ? (length - at) : chunk;
    TEST_ASSERT_TRUE(kveStreamWrite(&kve, key, at, &pattern[at], n));
  }
}

static void assertValue(const char *key, const void *expected, size_t length)
{
  size_t size = 0;
  TEST_ASSERT_TRUE(kveGetSize(&kve, key, &size));
  TEST_ASSERT_EQUAL_UINT(length, size);
  memset(readBack, 0, sizeof(readBack));
  TEST_ASSERT_EQUAL_UINT(length, kveFetch(&kve, key, readBack, sizeof(readBack)));
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, readBack, length);
}

static void assertAbsent(const char *key)
{
  size_t size = 1234;
  TEST_ASSERT_FALSE(kveGetSize(&kve, key, &size));
  TEST_ASSERT_EQUAL_UINT(1234, size);
  TEST_ASSERT_EQUAL_UINT(0, kveFetch(&kve, key, readBack, sizeof(readBack)));
}

static unsigned foreachCount;
static char foreachKeys[4][64];

static bool collect(const char *key, void *buffer, size_t length)
{
  (void)buffer;
  (void)length;
  if (foreachCount < 4) {
    strcpy(foreachKeys[foreachCount], key);
  }
  foreachCount++;
  return true;
}

void setUp(void) {
  writesBeforeFailure = UINT32_MAX;
  memset(kveData, 0, sizeof(kveData));
  kveFormat(&kve);
  for (size_t i = 0; i < sizeof(pattern); i++) {
    // Bytes of both halves, and lengths with bit 7 set in both bytes
    pattern[i] = (uint8_t)(i * 7 + 3);
  }
  writes = 0;
  foreachCount = 0;
}

void tearDown(void) {
}

// ---- Fetch at an offset and size ----

void testFetchAtReadsFromTheOffset(void) {
  TEST_ASSERT_TRUE(kveStore(&kve, "aps/0", pattern, 10));

  uint8_t buffer[16];
  TEST_ASSERT_EQUAL_UINT(6, kveFetchAt(&kve, "aps/0", 4, buffer, sizeof(buffer)));
  TEST_ASSERT_EQUAL_HEX8_ARRAY(&pattern[4], buffer, 6);
  TEST_ASSERT_EQUAL_UINT(3, kveFetchAt(&kve, "aps/0", 2, buffer, 3));
  TEST_ASSERT_EQUAL_HEX8_ARRAY(&pattern[2], buffer, 3);
  TEST_ASSERT_EQUAL_UINT(1, kveFetchAt(&kve, "aps/0", 9, buffer, sizeof(buffer)));
}

void testFetchAtTheEndOrPastItOrOfAnAbsentKeyReadsNothing(void) {
  TEST_ASSERT_TRUE(kveStore(&kve, "aps/0", pattern, 10));

  uint8_t buffer[16];
  TEST_ASSERT_EQUAL_UINT(0, kveFetchAt(&kve, "aps/0", 10, buffer, sizeof(buffer)));
  TEST_ASSERT_EQUAL_UINT(0, kveFetchAt(&kve, "aps/0", 11, buffer, sizeof(buffer)));
  TEST_ASSERT_EQUAL_UINT(0, kveFetchAt(&kve, "aps/1", 0, buffer, sizeof(buffer)));
}

void testGetSize(void) {
  TEST_ASSERT_TRUE(kveStore(&kve, "aps/0", pattern, 10));
  size_t size = 0;
  TEST_ASSERT_TRUE(kveGetSize(&kve, "aps/0", &size));
  TEST_ASSERT_EQUAL_UINT(10, size);
  assertAbsent("aps/1");
}

/** Lookups walk over items whose length bytes have bit 7 set. */
void testLookupsWalkOverLargeItems(void) {
  TEST_ASSERT_TRUE(kveStore(&kve, "big", pattern, 1000));
  TEST_ASSERT_TRUE(kveStore(&kve, "prm/x", pattern, 4));
  assertValue("prm/x", pattern, 4);
  assertValue("big", pattern, 1000);
}

// ---- Streamed write ----

void testStreamANewKey(void) {
  streamPattern("aps/0", 1000, 229);
  assertAbsent("aps/0");

  TEST_ASSERT_TRUE(kveStreamCommit(&kve, "aps/0"));

  assertValue("aps/0", pattern, 1000);
  TEST_ASSERT_TRUE(kveCheck(&kve));
}

void testTheLiveValueStaysUntilTheCommit(void) {
  const uint8_t old[] = {1, 2, 3};
  TEST_ASSERT_TRUE(kveStore(&kve, "aps/0", old, sizeof(old)));

  streamPattern("aps/0", 600, 200);
  assertValue("aps/0", old, sizeof(old));

  TEST_ASSERT_TRUE(kveStreamCommit(&kve, "aps/0"));
  assertValue("aps/0", pattern, 600);

  // The old item is a hole now: one item left
  kveStats_t stats;
  kveGetStats(&kve, &stats);
  TEST_ASSERT_EQUAL_UINT(1, stats.totalItems);
  TEST_ASSERT_EQUAL_UINT(3 + 5 + sizeof(old), stats.holeSize);
}

void testCommitOfTheSameSizeReplacesTheValue(void) {
  TEST_ASSERT_TRUE(kveStore(&kve, "aps/0", &pattern[100], 50));
  streamPattern("aps/0", 50, 50);
  TEST_ASSERT_TRUE(kveStreamCommit(&kve, "aps/0"));
  assertValue("aps/0", pattern, 50);
}

void testPendingValueIsInvisibleToForeach(void) {
  TEST_ASSERT_TRUE(kveStore(&kve, "aps/0", pattern, 4));
  streamPattern("aps/1", 40, 40);
  streamPattern("aps/0", 40, 40);

  TEST_ASSERT_TRUE(kveForeach(&kve, "aps/", collect));
  TEST_ASSERT_EQUAL_UINT(1, foreachCount);
  TEST_ASSERT_EQUAL_STRING("aps/0", foreachKeys[0]);

  foreachCount = 0;
  TEST_ASSERT_TRUE(kveForeach(&kve, "", collect));
  TEST_ASSERT_EQUAL_UINT(1, foreachCount);
}

void testStoreAndDeleteDoNotTouchThePendingValue(void) {
  streamPattern("aps/0", 40, 40);
  TEST_ASSERT_TRUE(kveStore(&kve, "aps/0", &pattern[100], 4));
  TEST_ASSERT_TRUE(kveDelete(&kve, "aps/0"));
  TEST_ASSERT_FALSE(kveDelete(&kve, "aps/0"));

  TEST_ASSERT_TRUE(kveStreamCommit(&kve, "aps/0"));
  assertValue("aps/0", pattern, 40);
}

void testWriteOutsideThePendingValueIsRefused(void) {
  TEST_ASSERT_TRUE(kveStreamBegin(&kve, "aps/0", 10));
  TEST_ASSERT_TRUE(kveStreamWrite(&kve, "aps/0", 8, pattern, 2));
  TEST_ASSERT_TRUE(kveStreamWrite(&kve, "aps/0", 10, pattern, 0));
  TEST_ASSERT_FALSE(kveStreamWrite(&kve, "aps/0", 8, pattern, 3));
  TEST_ASSERT_FALSE(kveStreamWrite(&kve, "aps/0", 11, pattern, 0));
  TEST_ASSERT_TRUE(kveCheck(&kve));
}

void testWriteAndCommitWithoutAPendingValueAreRefused(void) {
  TEST_ASSERT_TRUE(kveStore(&kve, "aps/0", pattern, 4));
  TEST_ASSERT_FALSE(kveStreamWrite(&kve, "aps/0", 0, pattern, 1));
  TEST_ASSERT_FALSE(kveStreamCommit(&kve, "aps/0"));
  assertValue("aps/0", pattern, 4);
}

void testAbortDropsThePendingValue(void) {
  TEST_ASSERT_TRUE(kveStore(&kve, "aps/0", pattern, 4));
  streamPattern("aps/0", 100, 100);

  TEST_ASSERT_TRUE(kveStreamAbort(&kve, "aps/0"));

  TEST_ASSERT_FALSE(kveStreamWrite(&kve, "aps/0", 0, pattern, 1));
  TEST_ASSERT_FALSE(kveStreamCommit(&kve, "aps/0"));
  assertValue("aps/0", pattern, 4);
  // True also without a pending value
  TEST_ASSERT_TRUE(kveStreamAbort(&kve, "aps/0"));
  TEST_ASSERT_TRUE(kveStreamAbort(&kve, "aps/9"));
}

void testBeginAgainDropsTheEarlierPendingValue(void) {
  TEST_ASSERT_TRUE(kveStreamBegin(&kve, "aps/0", 10));
  streamPattern("aps/0", 300, 100);
  TEST_ASSERT_TRUE(kveStreamCommit(&kve, "aps/0"));
  assertValue("aps/0", pattern, 300);

  kveStats_t stats;
  kveGetStats(&kve, &stats);
  TEST_ASSERT_EQUAL_UINT(1, stats.totalItems);
}

void testPendingValuesOfSeveralKeys(void) {
  streamPattern("aps/0", 30, 30);
  TEST_ASSERT_TRUE(kveStreamBegin(&kve, "aps/1", 20));
  TEST_ASSERT_TRUE(kveStreamWrite(&kve, "aps/1", 0, &pattern[50], 20));

  TEST_ASSERT_TRUE(kveStreamCommit(&kve, "aps/1"));
  TEST_ASSERT_TRUE(kveStreamCommit(&kve, "aps/0"));
  assertValue("aps/0", pattern, 30);
  assertValue("aps/1", &pattern[50], 20);
}

void testDefragmentationMovesThePendingValue(void) {
  TEST_ASSERT_TRUE(kveStore(&kve, "prm/a", pattern, 100));
  TEST_ASSERT_TRUE(kveStore(&kve, "aps/0", &pattern[7], 50));
  TEST_ASSERT_TRUE(kveStreamBegin(&kve, "aps/0", 500));
  TEST_ASSERT_TRUE(kveStreamWrite(&kve, "aps/0", 0, pattern, 250));
  TEST_ASSERT_TRUE(kveDelete(&kve, "prm/a"));

  kveDefrag(&kve);
  // The hole is gone: the items moved down
  kveStats_t stats;
  kveGetStats(&kve, &stats);
  TEST_ASSERT_EQUAL_UINT(0, stats.holeSize);

  TEST_ASSERT_TRUE(kveStreamWrite(&kve, "aps/0", 250, &pattern[250], 250));
  assertValue("aps/0", &pattern[7], 50);
  TEST_ASSERT_TRUE(kveStreamCommit(&kve, "aps/0"));
  assertValue("aps/0", pattern, 500);
  TEST_ASSERT_TRUE(kveCheck(&kve));
}

void testBeginDefragmentsWhenTheTailIsShort(void) {
  // Fill most of the memory, then free its first part
  TEST_ASSERT_TRUE(kveStore(&kve, "prm/a", pattern, 2000));
  TEST_ASSERT_TRUE(kveStore(&kve, "prm/b", pattern, 2000));
  TEST_ASSERT_TRUE(kveStore(&kve, "prm/c", pattern, 2000));
  TEST_ASSERT_TRUE(kveDelete(&kve, "prm/a"));

  streamPattern("aps/0", 1500, 229);
  TEST_ASSERT_TRUE(kveStreamCommit(&kve, "aps/0"));

  assertValue("aps/0", pattern, 1500);
  assertValue("prm/c", pattern, 2000);
  TEST_ASSERT_TRUE(kveCheck(&kve));
}

void testBeginWithoutRoomFailsAndKeepsTheTable(void) {
  TEST_ASSERT_TRUE(kveStore(&kve, "prm/a", pattern, 2000));
  TEST_ASSERT_TRUE(kveStore(&kve, "prm/b", pattern, 2000));
  TEST_ASSERT_TRUE(kveStore(&kve, "aps/0", pattern, 2000));

  TEST_ASSERT_FALSE(kveStreamBegin(&kve, "aps/0", 2000));

  assertValue("aps/0", pattern, 2000);
  TEST_ASSERT_FALSE(kveStreamCommit(&kve, "aps/0"));
  TEST_ASSERT_TRUE(kveCheck(&kve));
}

void testBeginReservesWithoutWritingTheData(void) {
  TEST_ASSERT_TRUE(kveStreamBegin(&kve, "aps/0", 1000));
  // The end tag, the key, then the length: no data
  TEST_ASSERT_EQUAL_UINT(3, writes);
  TEST_ASSERT_TRUE(kveCheck(&kve));
}

void testDropPendingRemovesEveryPendingValue(void) {
  TEST_ASSERT_TRUE(kveStore(&kve, "aps/0", pattern, 4));
  streamPattern("aps/0", 200, 100);
  TEST_ASSERT_TRUE(kveStore(&kve, "prm/x", &pattern[9], 4));
  streamPattern("aps/1", 300, 100);

  kveDropPending(&kve);

  TEST_ASSERT_FALSE(kveStreamCommit(&kve, "aps/0"));
  TEST_ASSERT_FALSE(kveStreamCommit(&kve, "aps/1"));
  assertValue("aps/0", pattern, 4);
  assertValue("prm/x", &pattern[9], 4);
  assertAbsent("aps/1");
  TEST_ASSERT_TRUE(kveCheck(&kve));

  kveDefrag(&kve);
  kveStats_t stats;
  kveGetStats(&kve, &stats);
  TEST_ASSERT_EQUAL_UINT(2, stats.totalItems);
  TEST_ASSERT_EQUAL_UINT(0, stats.holeSize);
}

void testPendingKeyIsTheKeyWithBit7OfItsFirstByteSet(void) {
  TEST_ASSERT_TRUE(kveStreamBegin(&kve, "aps/3", 4));
  // Version byte, then the first item: full_length, key_length, key
  const uint8_t expected[] = {12, 0, 5, 'a' | 0x80, 'p', 's', '/', '3'};
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, &kveData[1], sizeof(expected));

  TEST_ASSERT_TRUE(kveStreamCommit(&kve, "aps/3"));
  TEST_ASSERT_EQUAL_HEX8('a', kveData[4]);
}

void testKeysThatAreNotAsciiAreRefused(void) {
  TEST_ASSERT_FALSE(kveStore(&kve, "\xe1ps/3", pattern, 4));
  TEST_ASSERT_FALSE(kveStreamBegin(&kve, "\xe1ps/3", 4));
  TEST_ASSERT_FALSE(kveStreamBegin(&kve, "", 4));
}

void testStreamKeysMustBeShorterThan64Bytes(void) {
  char key[65];
  memset(key, 'k', sizeof(key));
  key[64] = '\0';
  TEST_ASSERT_FALSE(kveStreamBegin(&kve, key, 4));
  key[63] = '\0';
  TEST_ASSERT_TRUE(kveStreamBegin(&kve, key, 4));
  TEST_ASSERT_TRUE(kveStreamCommit(&kve, key));
}

// ---- Write failures ----

void testCommitFailsWhenTheHoleCannotBeWritten(void) {
  TEST_ASSERT_TRUE(kveStore(&kve, "aps/0", pattern, 4));
  streamPattern("aps/0", 40, 40);

  writesBeforeFailure = 0;
  TEST_ASSERT_FALSE(kveStreamCommit(&kve, "aps/0"));

  writesBeforeFailure = UINT32_MAX;
  assertValue("aps/0", pattern, 4);
  TEST_ASSERT_TRUE(kveStreamAbort(&kve, "aps/0"));
}

void testCommitFailsWhenTheNewValueCannotBeMarkedLive(void) {
  TEST_ASSERT_TRUE(kveStore(&kve, "aps/0", pattern, 4));
  streamPattern("aps/0", 40, 40);

  // The hole goes in, the flag write fails: the old value is gone.
  writesBeforeFailure = 1;
  TEST_ASSERT_FALSE(kveStreamCommit(&kve, "aps/0"));

  writesBeforeFailure = UINT32_MAX;
  assertAbsent("aps/0");
  TEST_ASSERT_TRUE(kveStreamAbort(&kve, "aps/0"));
  TEST_ASSERT_TRUE(kveCheck(&kve));
}

void testBeginAndAbortReportWriteFailures(void) {
  writesBeforeFailure = 0;
  TEST_ASSERT_FALSE(kveStreamBegin(&kve, "aps/0", 10));
  writesBeforeFailure = UINT32_MAX;
  TEST_ASSERT_TRUE(kveCheck(&kve));

  TEST_ASSERT_TRUE(kveStreamBegin(&kve, "aps/0", 10));
  writesBeforeFailure = 0;
  TEST_ASSERT_FALSE(kveStreamAbort(&kve, "aps/0"));
  TEST_ASSERT_FALSE(kveStreamBegin(&kve, "aps/0", 10));
}
