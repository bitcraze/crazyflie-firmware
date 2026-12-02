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
 * apiservice_protocol.h - bitcraze.api message constants for code in the
 * Crazyflie that builds or reads API Service messages itself.
 */

#ifndef APISERVICE_PROTOCOL_H_
#define APISERVICE_PROTOCOL_H_

#include <stdbool.h>
#include <stdint.h>

/**
 * The router only reads the first two bytes of a message. Firmware that
 * serves or originates requests itself, such as the local endpoint, needs the
 * rest of the encoding: the message kinds, value types and error codes of the
 * bitcraze.api protocol (camera-deck-firmware, docs/protocol/common/apiservice.md).
 */

/** Message kinds, byte 0. */
#define APISERVICE_KIND_GET 0x01u
#define APISERVICE_KIND_SET 0x02u
#define APISERVICE_KIND_CMD 0x03u
#define APISERVICE_KIND_OK 0x80u
#define APISERVICE_KIND_VALUE 0x81u
#define APISERVICE_KIND_ERROR 0x82u

/** Value TLV types. */
#define APISERVICE_TYPE_NULL 0x00u
#define APISERVICE_TYPE_BOOL 0x01u
#define APISERVICE_TYPE_U8 0x10u
#define APISERVICE_TYPE_I8 0x11u
#define APISERVICE_TYPE_U16 0x12u
#define APISERVICE_TYPE_I16 0x13u
#define APISERVICE_TYPE_U32 0x14u
#define APISERVICE_TYPE_I32 0x15u
#define APISERVICE_TYPE_U64 0x16u
#define APISERVICE_TYPE_I64 0x17u
#define APISERVICE_TYPE_STRING 0x20u
#define APISERVICE_TYPE_BYTES 0x21u

/** Bytes before the data of a value TLV: type, len. */
#define APISERVICE_TLV_HEADER 2u

/** Error codes of an ERROR response. */
#define APISERVICE_ERROR_MALFORMED_MESSAGE 1u
#define APISERVICE_ERROR_UNKNOWN_OPERATION 2u
#define APISERVICE_ERROR_UNKNOWN_PATH 3u
#define APISERVICE_ERROR_UNSUPPORTED_VALUE_TYPE 4u
#define APISERVICE_ERROR_INVALID_VALUE 5u
#define APISERVICE_ERROR_OPERATION_NOT_SUPPORTED 6u
#define APISERVICE_ERROR_COMMAND_REJECTED 7u
#define APISERVICE_ERROR_BUSY 8u
#define APISERVICE_ERROR_INTERNAL_ERROR 9u
/**
 * The link the request came from may not make it. Produced by the Crazyflie
 * itself, never by a device on its wired links.
 */
#define APISERVICE_ERROR_ACCESS_DENIED 10u

/**
 * Flags of a contract in the meta.schema_module entries. Bit 0: a SET or CMD
 * under the contract's namespace needs a trusted link. The other bits are
 * reserved and ignored.
 */
#define APISERVICE_CONTRACT_TRUSTED_WRITE 0x01u

/**
 * Data length of a value type: -1 for a variable-length type (string,
 * bytes), -2 for a type this firmware does not know.
 */
static inline int apiserviceValueFixedLength(uint8_t type)
{
  switch (type) {
    case APISERVICE_TYPE_NULL:
      return 0;
    case APISERVICE_TYPE_BOOL:
    case APISERVICE_TYPE_U8:
    case APISERVICE_TYPE_I8:
      return 1;
    case APISERVICE_TYPE_U16:
    case APISERVICE_TYPE_I16:
      return 2;
    case APISERVICE_TYPE_U32:
    case APISERVICE_TYPE_I32:
      return 4;
    case APISERVICE_TYPE_U64:
    case APISERVICE_TYPE_I64:
      return 8;
    case APISERVICE_TYPE_STRING:
    case APISERVICE_TYPE_BYTES:
      return -1;
    default:
      return -2;
  }
}

#endif /* APISERVICE_PROTOCOL_H_ */
