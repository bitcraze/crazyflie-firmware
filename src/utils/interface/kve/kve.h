/**
 * ,---------,       ____  _ __
 * |  ,-^-,  |      / __ )(_) /_______________ _____  ___
 * | (  O  ) |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * | / ,--´  |    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *    +------`   /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie control firmware
 *
 * Copyright (C) 2019 - 2020 Bitcraze AB
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, in version 3.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 *
 *
 * kveStorage.h - Low level storage functions
 *
 */

#pragma once

#include "kve/kve_common.h"

#include <stddef.h>
#include <stdbool.h>

typedef bool (*kveFunc_t)(const char *key, void *buffer, size_t length);

void kveDefrag(kveMemory_t *kve);

bool kveStore(kveMemory_t *kve, const char* key, const void* buffer, size_t length);

size_t kveFetch(kveMemory_t *kve, const char* key, void* buffer, size_t bufferLength);

bool kveDelete(kveMemory_t *kve, const char* key);

void kveFormat(kveMemory_t *kve);

bool kveCheck(kveMemory_t *kve);

bool kveForeach(kveMemory_t *kve, const char *prefix, kveFunc_t func);

/**
 * Read part of a value.
 *
 * @return the bytes read into buffer: up to length bytes of the value from
 *         offset. 0 when the key is absent or offset is at or past the end.
 */
size_t kveFetchAt(kveMemory_t *kve, const char *key, size_t offset, void *buffer, size_t length);

/** Size of a value. False when the key is absent. */
bool kveGetSize(kveMemory_t *kve, const char *key, size_t *size);

/**
 * Streamed write: a value written in parts, then made the key's value in
 * one step.
 *
 * kveStreamBegin() reserves a pending value of its final size. The pending
 * value is an item of its own, stored under the key with bit 7 of its first
 * byte set: lookups and kveForeach() do not see it, and the live value of the
 * key, if any, stays visible until kveStreamCommit(). kve keeps no RAM state
 * between the calls, so other kve calls, a defragmentation included, may
 * happen between them.
 *
 * Keys must be ASCII (bit 7 of the first byte clear) and, for a streamed
 * write, shorter than 64 bytes.
 */

/**
 * Reserve a pending value of length bytes for key. An earlier pending value
 * of key is dropped first. The reserved bytes are not written: they hold
 * whatever was there until kveStreamWrite() fills them. May defragment.
 *
 * @return false when the key is not valid or there is no room.
 */
bool kveStreamBegin(kveMemory_t *kve, const char *key, size_t length);

/**
 * Write data at offset into the pending value of key.
 *
 * @return false when there is no pending value or the data does not fit it.
 */
bool kveStreamWrite(kveMemory_t *kve, const char *key, size_t offset, const void *data, size_t length);

/**
 * Make the pending value the value of key, replacing the live value: the
 * live value becomes a hole, then the pending value becomes the key's.
 *
 * @return false when there is no pending value, or a write failed. When the
 *         second write fails, the live value is already gone; the pending
 *         value is then dropped at the next boot, or by kveStreamAbort().
 */
bool kveStreamCommit(kveMemory_t *kve, const char *key);

/** Drop the pending value of key. True also when there was none; false when
 * the write failed. */
bool kveStreamAbort(kveMemory_t *kve, const char *key);

/** Drop every pending value, for example at boot after a power cut. */
void kveDropPending(kveMemory_t *kve);

typedef struct kveStats {
    size_t totalSize;
    size_t totalItems;
    size_t itemSize;
    size_t keySize;
    size_t dataSize;
    size_t metadataSize;
    size_t holeSize;
    size_t freeSpace;
    size_t fragmentation;
    size_t spaceLeftUntilForcedDefrag;
} kveStats_t;

void kveGetStats(kveMemory_t *kve, kveStats_t *stats);