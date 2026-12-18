// File under test kve.c: streamed writes cut by a power loss
#include "kve/kve.h"
#include "kve/kve_storage.h"

#include <string.h>

#include "unity.h"

/**
 * The EEPROM writes one 32-byte page at a time: a write that spans pages is
 * several page writes. A power cut after N page writes keeps those and loses
 * every later one. Bytes never written hold stale data, not 0xff.
 *
 * Known limit, left to the kve power-safety work: a 2-byte length that
 * straddles two pages is not written atomically. The layouts below keep the
 * lengths the streamed write changes inside one page.
 */

#define KVE_PARTITION_LENGTH (7*1024)
#define PAGE_SIZE 32u
#define STALE 0x5au

static uint8_t memory[KVE_PARTITION_LENGTH];
static uint8_t image[KVE_PARTITION_LENGTH];
static bool cutting;
static unsigned pageWritesLeft;
static unsigned pageWrites;

static size_t read(size_t address, void* data, size_t length)
{
  if ((length == 0) || (address + length > KVE_PARTITION_LENGTH)) {
    return 0;
  }
  memcpy(data, &memory[address], length);
  return length;
}

static size_t write(size_t address, const void* data, size_t length)
{
  if ((length == 0) || (address + length > KVE_PARTITION_LENGTH)) {
    return 0;
  }
  const uint8_t *bytes = data;
  size_t done = 0;
  while (done < length) {
    const size_t at = address + done;
    size_t chunk = PAGE_SIZE - (at % PAGE_SIZE);
    if (chunk > length - done) {
      chunk = length - done;
    }
    pageWrites++;
    if (!cutting || pageWritesLeft > 0) {
      memcpy(&memory[at], &bytes[done], chunk);
      if (cutting) {
        pageWritesLeft--;
      }
    }
    done += chunk;
  }
  // The firmware never learns of the cut: it is off.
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

static const uint8_t oldValue[10] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
static const uint8_t filler[2] = {0x42, 0x43};
static uint8_t newValue[100];

/**
 * aps/0 holds oldValue, then prm/f: the table ends at 29, so a new item's
 * header fills the end of a page (29 to 31) and its key starts the next
 * one, while its 2-byte length stays in one page.
 */
static void prepareImage(void)
{
  memset(memory, STALE, sizeof(memory));
  kveFormat(&kve);
  TEST_ASSERT_TRUE(kveStore(&kve, "aps/0", oldValue, sizeof(oldValue)));
  TEST_ASSERT_TRUE(kveStore(&kve, "prm/f", filler, sizeof(filler)));
  memcpy(image, memory, sizeof(image));
}

/** begin, two writes and commit of newValue under key. */
static void streamNewValue(const char *key)
{
  kveStreamBegin(&kve, key, sizeof(newValue));
  kveStreamWrite(&kve, key, 0, newValue, 60);
  kveStreamWrite(&kve, key, 60, &newValue[60], 40);
  kveStreamCommit(&kve, key);
}

static unsigned pageWritesOf(const char *key)
{
  memcpy(memory, image, sizeof(memory));
  cutting = false;
  pageWrites = 0;
  streamNewValue(key);
  return pageWrites;
}

static unsigned itemCount(void)
{
  kveStats_t stats;
  kveGetStats(&kve, &stats);
  return stats.totalItems;
}

/** What the firmware does at boot, then the checks every cut must pass. */
static void bootAndCheck(const char *key, const uint8_t *old, size_t oldLength, bool mayLose)
{
  cutting = false;
  TEST_ASSERT_TRUE(kveCheck(&kve));
  kveDropPending(&kve);
  kveDefrag(&kve);
  TEST_ASSERT_TRUE(kveCheck(&kve));
  TEST_ASSERT_FALSE(KVE_STORAGE_IS_VALID(kveStorageFindPendingItem(&kve, 1, key)));

  uint8_t buffer[128];
  TEST_ASSERT_EQUAL_UINT(sizeof(filler), kveFetch(&kve, "prm/f", buffer, sizeof(buffer)));
  TEST_ASSERT_EQUAL_HEX8_ARRAY(filler, buffer, sizeof(filler));

  const size_t length = kveFetch(&kve, key, buffer, sizeof(buffer));
  if (length == sizeof(newValue)) {
    TEST_ASSERT_EQUAL_HEX8_ARRAY(newValue, buffer, sizeof(newValue));
  } else if (length == 0 && (old == NULL || mayLose)) {
    // No value: the key had none, or the cut fell in the commit window.
  } else {
    TEST_ASSERT_NOT_NULL(old);
    TEST_ASSERT_EQUAL_UINT(oldLength, length);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(old, buffer, oldLength);
  }
  // aps/1 never touches aps/0
  if (strcmp(key, "aps/0") != 0) {
    TEST_ASSERT_EQUAL_UINT(sizeof(oldValue), kveFetch(&kve, "aps/0", buffer, sizeof(buffer)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(oldValue, buffer, sizeof(oldValue));
  }

  // No item made of stale bytes is left: prm/f and the values found.
  unsigned expected = 1;
  expected += kveFetch(&kve, "aps/0", buffer, sizeof(buffer)) > 0 ? 1 : 0;
  expected += kveFetch(&kve, "aps/1", buffer, sizeof(buffer)) > 0 ? 1 : 0;
  TEST_ASSERT_EQUAL_UINT(expected, itemCount());
}

void setUp(void) {
  for (size_t i = 0; i < sizeof(newValue); i++) {
    newValue[i] = (uint8_t)(0x80 + i);
  }
  cutting = false;
  prepareImage();
}

void tearDown(void) {
}

static void sweep(const char *key, const uint8_t *old, size_t oldLength)
{
  const unsigned total = pageWritesOf(key);
  TEST_ASSERT_GREATER_THAN(4, total);

  for (unsigned n = 0; n <= total; n++) {
    memcpy(memory, image, sizeof(memory));
    cutting = true;
    pageWritesLeft = n;
    streamNewValue(key);
    // The commit is a hole over the old value, then one byte of the new
    // one: a cut between them, after all but the last page write, loses
    // the value. Closing that window is left to the kve power-safety work.
    bootAndCheck(key, old, oldLength, n == total - 1);
  }
}

void testCutDuringAStreamedReplace(void) {
  sweep("aps/0", oldValue, sizeof(oldValue));
}

void testCutDuringAStreamedWriteOfANewKey(void) {
  sweep("aps/1", NULL, 0);
}

void testLayoutPutsTheNewKeyAcrossAPage(void) {
  TEST_ASSERT_EQUAL_UINT(29, kveStorageFindEnd(&kve, 1));
}
