/**
 * Transmit and receive of raw API Service frames, and their credit. The only unit
 * that calls the runtime.
 *
 * See docs/functional-areas/camera-deck-apiservice.md, syslink2_apiservice_channel.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bccam_uart_runtime.h"
#include "syslink2_apiservice_types.h"

/** Store the runtime instance used for all runtime calls. */
void syslink2_apiservice_channel_init(bccam_uart_runtime_t *runtime);

/** Pass on bccam_uart_runtime_apiservice_ready(). */
bool syslink2_apiservice_channel_runtime_ready(void);

/**
 * Pass on bccam_uart_runtime_apiservice_namespace_flags(). Callable from any
 * task.
 */
bool syslink2_apiservice_channel_namespace_flags(const uint8_t *ns, size_t length,
                                                 uint8_t *flags);

/**
 * Pass on bccam_uart_runtime_apiservice_find_contract(). Callable from any
 * task.
 */
bool syslink2_apiservice_channel_find_contract(const uint8_t *id, size_t length,
                                               bccam_uart_apiservice_contract_t *contract);

/** Grant the first receive credit. */
void syslink2_apiservice_channel_open(void);

/** True when there is transmit credit. */
bool syslink2_apiservice_channel_can_send(void);

/** Send a raw frame and sort the runtime result into a send result. */
syslink2_apiservice_send_result_t syslink2_apiservice_channel_send(
  const syslink2_apiservice_frame_t *frame);

/**
 * Copy a received frame out of the receive slot and grant receive credit at
 * once. False when there was none; frame must then not be used.
 */
bool syslink2_apiservice_channel_receive(syslink2_apiservice_frame_t *frame);
