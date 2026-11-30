/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie control firmware
 *
 * Copyright (C) 2026 Bitcraze AB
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
 * apiservice_storage.h - API storage: stored API Service scripts, replayed to
 * an endpoint each time it comes up.
 */

#ifndef APISERVICE_STORAGE_H_
#define APISERVICE_STORAGE_H_

/**
 * The store serves the bitcraze.storage contract under the `storage`
 * namespace of the local endpoint `cf:stm32` (see
 * docs/functional-areas/apiservice-storage.md). A script is a list of SET and
 * CMD requests for one endpoint, kept in the persistent storage. The store
 * sends them through the router, as any originator, when the endpoint goes
 * from not ready to ready, and on `storage.run`.
 *
 * Everything runs in the local endpoint's task: EEPROM writes may defragment
 * the storage, and a run waits for each step's response.
 */

/**
 * Register the `storage` module with the local endpoint. Call from the
 * startup task, before apiserviceLocalInit() and apiserviceEndpointFreeze().
 */
void apiserviceStorageInit(void);

#ifdef UNIT_TEST_MODE
#include <stdbool.h>
#include <stdint.h>

/** Forget the index, results and readiness between host tests. */
void apiserviceStorageResetForTest(void);
/**
 * Called where the store waits for a step to complete, so a test can
 * complete it then, or not to simulate a provider that never answers.
 */
void apiserviceStorageSetWaitHookForTest(void (*hook)(void));
/** The store's test clock, in ms: only its busy retry delays move it. */
uint32_t apiserviceStorageNowMsForTest(void);
/** Move the test clock, for example by the time an answer takes. */
void apiserviceStorageAdvanceMsForTest(uint32_t ms);
/** Called with each console line, as formatted, without its prefix. */
void apiserviceStorageSetPrintHookForTest(void (*hook)(const char *line));
/** True when no buffer of the store holds step bytes any more. */
bool apiserviceStorageBuffersAreClearForTest(void);
#endif

#endif /* APISERVICE_STORAGE_H_ */
