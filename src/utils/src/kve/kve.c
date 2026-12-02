
#include "kve/kve.h"
#include "kve/kve_storage.h"

#include "debug.h"

#include <stdbool.h>
#include <string.h>



#define VERSION_ADDRESS (0)
#define FIRST_ITEM_ADDRESS (1)

// Current version of the KVE table is 1
#define KVE_VERSION (1)

static size_t min(size_t a, size_t b)
{
    if (a < b) {
        return a;
    } else {
        return b;
    }
}

// Utility functions

static bool keyIsAscii(const char* key) {
    return ((uint8_t)key[0] & KVE_PENDING_FLAG) == 0;
}

static bool streamKeyIsValid(const char* key) {
    const size_t length = strlen(key);
    return length > 0 && length < KVE_STREAM_KEY_MAX_LENGTH && keyIsAscii(key);
}

// Find room for an item of fullLength at the end of the table, with the end
// tag after it. Defragment when the free tail is too short.
// Return the address of the current end tag, where the item goes, or an
// invalid address when there is no room.
static size_t findRoomAtEnd(kveMemory_t *kve, size_t fullLength) {
    size_t itemAddress = kveStorageFindEnd(kve, FIRST_ITEM_ADDRESS);

    // If it is over the end of the memory, table corrupted
    // Do not write anything ...
    if (KVE_STORAGE_IS_VALID(itemAddress) == false) {
        DEBUG_PRINT("Error: table corrupted!\n");
        return KVE_STORAGE_INVALID_ADDRESS;
    }

    if ((itemAddress + fullLength + KVE_END_TAG_LENDTH) < kve->memorySize) {
        return itemAddress;
    }

    // Otherwise, defrag and try again!
    kveDefrag(kve);

    itemAddress = kveStorageFindEnd(kve, FIRST_ITEM_ADDRESS);

    if (KVE_STORAGE_IS_VALID(itemAddress) &&
        (itemAddress + fullLength + KVE_END_TAG_LENDTH) < kve->memorySize) {
        return itemAddress;
    }

    // Memory full!
    DEBUG_PRINT("Error: memory full!");
    return KVE_STORAGE_INVALID_ADDRESS;
}

static bool appendItemToEnd(kveMemory_t *kve, const char* key, const void* buffer, size_t length) {
    size_t itemAddress = findRoomAtEnd(kve, sizeof(kveItemHeader_t) + strlen(key) + length);

    if (KVE_STORAGE_IS_VALID(itemAddress) == false) {
        return false;
    }

    itemAddress += kveStorageWriteItem(kve, itemAddress, key, buffer, length);
    kveStorageWriteEnd(kve, itemAddress);

    return true;
}

// Public API

void kveDefrag(kveMemory_t *kve) {
    size_t holeAddress = kveStorageFindHole(kve, FIRST_ITEM_ADDRESS);
    size_t itemAddress;
    size_t nextHoleAddress;

    while(KVE_STORAGE_IS_VALID(holeAddress)) {
        itemAddress = kveStorageFindNextItem(kve, holeAddress);

        if (KVE_STORAGE_IS_VALID(itemAddress) == false) {
            // This hole is at the end, lets crop it
            kveStorageWriteEnd(kve, holeAddress);
            break;
        }

        nextHoleAddress = kveStorageFindHole(kve, itemAddress);

        if(KVE_STORAGE_IS_VALID(nextHoleAddress) == false) {
            // If there is the end after this group of item, lets copy up to the end
            nextHoleAddress = kveStorageFindEnd(kve, itemAddress);
        }

        size_t lengthToMove = nextHoleAddress - itemAddress;

        kveStorageMoveMemory(kve, itemAddress, holeAddress, lengthToMove);

        kveStorageWriteHole(kve, holeAddress + lengthToMove, itemAddress - holeAddress);

        holeAddress = holeAddress + lengthToMove;
    }
}

bool kveStore(kveMemory_t *kve, const char* key, const void* buffer, size_t length) {
    size_t itemAddress;

    // The first key bit 7 marks pending items
    if (!keyIsAscii(key)) {
        return false;
    }

    // Search if the key is already present in the table
    itemAddress = kveStorageFindItemByKey(kve, FIRST_ITEM_ADDRESS, key);
    if (KVE_STORAGE_IS_VALID(itemAddress) == false) {
        // Item does not exit, find the end of the table to insert it
        return appendItemToEnd(kve, key, buffer, length);
    } else {
        // Item exist, verify that the data has the same size
        kveItemHeader_t currentItem = kveStorageGetItemInfo(kve, itemAddress);
        uint16_t newLength = length + 3 + strlen(key);
        if (currentItem.full_length != newLength) {
            // If not, delete the item and find the end of the table
            kveStorageWriteHole(kve, itemAddress, currentItem.full_length);
            return appendItemToEnd(kve, key, buffer, length);
        } else {
            kveStorageWriteItem(kve, itemAddress, key, buffer, length);
        }
    }

    return true;
}

//
// We will use the function kveStorageFindItemByPrefix to find the first item
// with a key that matches our prefix.
// The function will return the size of that item, which we can use to then
// look for the next item that after that that matches our prefix.
//
// The function kveStorageFindItemByPrefix also gives us the key and item
// address as out-arguments, which we can use as arguments to the supplied
// user function that will be run for each item found.
//
// We keep going until we get an invalid address back, which mean we have
// reached the end.
//
bool kveForeach(kveMemory_t *kve, const char *prefix, kveFunc_t func)
{
    static char keyBuffer[64] = { 0, };
    size_t itemAddress;
    size_t itemSize = kveStorageFindItemByPrefix(kve, FIRST_ITEM_ADDRESS, prefix, keyBuffer, &itemAddress);

    while (KVE_STORAGE_IS_VALID(itemAddress)) {
        const int bufferLength = 8;
        char buffer[bufferLength];

        kveItemHeader_t header = kveStorageGetItemInfo(kve, itemAddress);
        const size_t storeSize = header.full_length - header.key_length - sizeof(header);
        size_t readLength = min(storeSize, bufferLength);

        if (kveStorageGetBuffer(kve, itemAddress, header, buffer, readLength)) {
            if (!func((const char *) keyBuffer, buffer, readLength)) {
                return false;
            }
        } else {
            return false;
        }
        itemSize = kveStorageFindItemByPrefix(kve, itemAddress + itemSize, prefix, keyBuffer, &itemAddress);
    }
    return true;
}


size_t kveFetch(kveMemory_t *kve, const char* key, void* buffer, size_t bufferLength)
{
    return kveFetchAt(kve, key, 0, buffer, bufferLength);
}

size_t kveFetchAt(kveMemory_t *kve, const char *key, size_t offset, void *buffer, size_t length)
{
    size_t itemAddress = kveStorageFindItemByKey(kve, FIRST_ITEM_ADDRESS, key);

    if (KVE_STORAGE_IS_VALID(itemAddress) == false) {
        return 0;
    }

    kveItemHeader_t header = kveStorageGetItemInfo(kve, itemAddress);
    const size_t storeSize = kveStorageGetBufferLength(header);
    if (offset >= storeSize) {
        return 0;
    }

    const size_t readLength = min(storeSize - offset, length);
    if (kve->read(itemAddress + sizeof(header) + header.key_length + offset, buffer, readLength) != readLength) {
        return 0;
    }
    return readLength;
}

bool kveGetSize(kveMemory_t *kve, const char *key, size_t *size)
{
    size_t itemAddress = kveStorageFindItemByKey(kve, FIRST_ITEM_ADDRESS, key);

    if (KVE_STORAGE_IS_VALID(itemAddress) == false) {
        return false;
    }

    *size = kveStorageGetBufferLength(kveStorageGetItemInfo(kve, itemAddress));
    return true;
}

bool kveDelete(kveMemory_t *kve, const char* key) {
    size_t itemAddress = kveStorageFindItemByKey(kve, FIRST_ITEM_ADDRESS, key);

    if (KVE_STORAGE_IS_VALID(itemAddress)) {
        kveItemHeader_t itemInfo = kveStorageGetItemInfo(kve, itemAddress);
        kveStorageWriteHole(kve, itemAddress, itemInfo.full_length);
        return true;
    }

    return false;
}

// Streamed write

bool kveStreamBegin(kveMemory_t *kve, const char *key, size_t length)
{
    if (!streamKeyIsValid(key)) {
        return false;
    }

    if (!kveStreamAbort(kve, key)) {
        return false;
    }

    const size_t fullLength = sizeof(kveItemHeader_t) + strlen(key) + length;
    if (fullLength >= KVE_END_TAG) {
        return false;
    }

    size_t itemAddress = findRoomAtEnd(kve, fullLength);
    if (KVE_STORAGE_IS_VALID(itemAddress) == false) {
        return false;
    }

    // The new end tag first: the table keeps its old end until the pending
    // item's header replaces it.
    return kveStorageWriteEnd(kve, itemAddress + fullLength) != 0 &&
           kveStorageWritePendingItem(kve, itemAddress, key, length) != 0;
}

bool kveStreamWrite(kveMemory_t *kve, const char *key, size_t offset, const void *data, size_t length)
{
    if (!streamKeyIsValid(key)) {
        return false;
    }

    size_t itemAddress = kveStorageFindPendingItem(kve, FIRST_ITEM_ADDRESS, key);
    if (KVE_STORAGE_IS_VALID(itemAddress) == false) {
        return false;
    }

    kveItemHeader_t header = kveStorageGetItemInfo(kve, itemAddress);
    const size_t dataLength = kveStorageGetBufferLength(header);
    if (offset > dataLength || length > dataLength - offset) {
        return false;
    }
    if (length == 0) {
        return true;
    }

    const bool written = kve->write(itemAddress + sizeof(header) + header.key_length + offset, data, length) == length;
    kve->flush();

    return written;
}

bool kveStreamCommit(kveMemory_t *kve, const char *key)
{
    if (!streamKeyIsValid(key)) {
        return false;
    }

    size_t pendingAddress = kveStorageFindPendingItem(kve, FIRST_ITEM_ADDRESS, key);
    if (KVE_STORAGE_IS_VALID(pendingAddress) == false) {
        return false;
    }

    // Replace the live value: a hole over it, then the pending item becomes
    // the key's item.
    size_t liveAddress = kveStorageFindItemByKey(kve, FIRST_ITEM_ADDRESS, key);
    if (KVE_STORAGE_IS_VALID(liveAddress)) {
        kveItemHeader_t header = kveStorageGetItemInfo(kve, liveAddress);
        if (kveStorageWriteHole(kve, liveAddress, header.full_length) == 0) {
            return false;
        }
    }

    return kveStorageClearPending(kve, pendingAddress, key);
}

bool kveStreamAbort(kveMemory_t *kve, const char *key)
{
    if (!streamKeyIsValid(key)) {
        return false;
    }

    size_t itemAddress = kveStorageFindPendingItem(kve, FIRST_ITEM_ADDRESS, key);
    if (KVE_STORAGE_IS_VALID(itemAddress)) {
        kveItemHeader_t header = kveStorageGetItemInfo(kve, itemAddress);
        return kveStorageWriteHole(kve, itemAddress, header.full_length) != 0;
    }

    return true;
}

void kveDropPending(kveMemory_t *kve)
{
    size_t itemAddress = FIRST_ITEM_ADDRESS;

    while (itemAddress < (kve->memorySize - sizeof(kveItemHeader_t))) {
        kveItemHeader_t header = kveStorageGetItemInfo(kve, itemAddress);

        if (header.full_length == KVE_END_TAG || header.full_length < sizeof(header)) {
            break;
        }

        if (header.key_length != 0 && kveStorageIsPending(kve, itemAddress)) {
            kveStorageWriteHole(kve, itemAddress, header.full_length);
        }

        itemAddress += header.full_length;
    }
}

void kveFormat(kveMemory_t *kve) {
    uint8_t version = KVE_VERSION;
    kve->write(VERSION_ADDRESS, &version, 1);
    kveStorageWriteEnd(kve, FIRST_ITEM_ADDRESS);
}

bool kveCheck(kveMemory_t *kve) {

    // Check version
    uint8_t version;
    kve->read(VERSION_ADDRESS, &version, 1);
    if (version != KVE_VERSION) {
        return false;
    }

    // Check table consistency
    size_t endAddress = kveStorageFindEnd(kve, FIRST_ITEM_ADDRESS);

    // If it is not possible to get to the end tag, the table is corupted
    if (!KVE_STORAGE_IS_VALID(endAddress)) {
        return false;
    }

    return true;
}

void kveGetStats(kveMemory_t *kve, kveStats_t *stats) {
    size_t item_address = FIRST_ITEM_ADDRESS;

    size_t end_address = kveStorageFindEnd(kve, FIRST_ITEM_ADDRESS);

    size_t total_size = 0;
    size_t total_items = 0;
    size_t hole_size = 0;
    size_t item_size = 0;
    size_t data_size = 0;
    size_t key_size = 0;
    size_t metadata_size = 0;

    while (item_address < end_address) {
        kveItemHeader_t itemInfo = kveStorageGetItemInfo(kve, item_address);

        if (itemInfo.full_length == KVE_END_TAG) {
            break;
        }

        total_size += itemInfo.full_length;

        if (itemInfo.key_length == 0) {
            hole_size += itemInfo.full_length;
        } else {
            item_size += itemInfo.full_length;
            total_items++;

            key_size += itemInfo.key_length;
            metadata_size += sizeof(itemInfo);
            data_size += itemInfo.full_length - itemInfo.key_length - sizeof(itemInfo);
        }

        item_address = item_address + itemInfo.full_length;
    }

    stats->totalSize = kve->memorySize;
    stats->totalItems = total_items;
    stats->itemSize = item_size;
    stats->keySize = key_size;
    stats->dataSize = data_size;
    stats->metadataSize = metadata_size;
    stats->holeSize = hole_size;
    stats->freeSpace = kve->memorySize - item_size;
    stats->fragmentation = (hole_size * 100) / (kve->memorySize - item_size);
    stats->spaceLeftUntilForcedDefrag = kve->memorySize - total_size;
}
