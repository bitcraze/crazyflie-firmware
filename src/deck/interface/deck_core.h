/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie control firmware
 *
 * Copyright (C) 2011-2012 Bitcraze AB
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
 * deck_core.h - Definitions and interface to handle deck init and drivers
 *               Implementation is in deck.c, deck_info.c and deck_drivers.c
 */

#ifndef __DECK_CODE_H__
#define __DECK_CODE_H__


#include <stdint.h>
#include <stdbool.h>

#include "estimator.h"

/* Forward declaration to avoid circular dependency */
typedef struct deckDiscoveryBackend_s DeckDiscoveryBackend_t;

/* Maximum number of decks that can be enumerated */
#define DECK_MAX_COUNT 4

/* Main functions to init and test the decks, called during system initialisation */
void deckInit(void);
bool deckTest(void);

/***** Driver TOC definitions ******/

/* Used GPIO */
#define DECK_USING_PC11 (1<<0)
#define DECK_USING_PC10 (1<<1)
#define DECK_USING_PB7  (1<<2)
#define DECK_USING_PB6  (1<<3)
#define DECK_USING_IO_1 (1<<4)
#define DECK_USING_IO_2 (1<<5)
#define DECK_USING_IO_3 (1<<6)
#define DECK_USING_IO_4 (1<<7)
#define DECK_USING_PA2  (1<<8)
#define DECK_USING_PA3  (1<<9)
#define DECK_USING_PA5  (1<<10)
#define DECK_USING_PA6  (1<<11)
#define DECK_USING_PA7  (1<<12)


/* Used peripherals */
#define DECK_USING_UART1   (DECK_USING_PC10 | DECK_USING_PC11)
#define DECK_USING_UART2   (DECK_USING_PA2  | DECK_USING_PA3)
#define DECK_USING_SPI     (DECK_USING_PA5  | DECK_USING_PA6 | DECK_USING_PA7)
#define DECK_USING_I2C     (DECK_USING_PB6  | DECK_USING_PB7)
#define DECK_USING_TIMER3  (1 << 13)
#define DECK_USING_TIMER5  (1 << 14)
#define DECK_USING_TIMER10 (1 << 16)
#define DECK_USING_TIMER14 (1 << 15)
#define DECK_USING_TIMER9  (1 << 17)
#define DECK_USING_TIMER4  (1 << 18)

struct deckInfo_s;
struct deckFwUpdate_s;
typedef struct deckMemDef_s deckMemDef_t;

/* Structure definition and registering macro */
typedef struct deck_driver {
  /* Identification of the deck (written in the board) */
  uint8_t vid;
  uint8_t pid;
  char *name;

  /*
   * Peripheral and Gpio used _directly_ by the driver.
   *
   * Include the pin in usedGpio if it's used directly by the driver, do not
   * add the pin to usedGpio if it used as part of a peripheral.
   *
   * For example: If a deck driver uses SPI we add DECK_USING_SPI to
   * usedPeriph. If the deck uses the MOSI, MISO or SCK pins for other stuff
   * than SPI it would have to specify DECK_USING_[PA7|PA6|PA5].
   *
   */
  uint32_t usedPeriph;
  uint32_t usedGpio;

  /* Required system properties */
  StateEstimatorType requiredEstimator;
  bool requiredLowInterferenceRadioMode;
  bool requiredKalmanEstimatorAttitudeReversionOff;
  // The deck makes absolute yaw directly observable while stationary (e.g.
  // Lighthouse). The Kalman estimator uses this to start with a wide initial
  // yaw prior so it can converge from an arbitrary heading. Decks that only
  // observe yaw indirectly through motion (e.g. UWB/TDoA) must leave this
  // false and rely on the drone starting at a known yaw.
  bool observesAbsoluteYawAtRest;

  // Deck memory access definitions
  const struct deckMemDef_s* memoryDef;

  // Secondary memory area for instance for decks with two firmwares.
  const struct deckMemDef_s* memoryDefSecondary;

  /* Init and test functions */
  void (*init)(struct deckInfo_s *);
  bool (*test)(void);

  /* Runtime hardware status probe. Return 0 if the deck is healthy, a non-zero
   * error code otherwise. Set to NULL if the deck has no status probe (it is
   * then never probed).
   *
   * The deck supervisor polls this from the system supervisor's safety path at
   * the supervisor rate, so it must be cheap and non-blocking (no waits on
   * mutexes, no slow bus transactions in the call itself - cache results from
   * the deck task instead).
   *
   * IMPORTANT: when CONFIG_DECK_SUPERVISOR is enabled a non-zero return blocks
   * arming and, while flying, immediately cuts the motors. The result must
   * therefore be debounced in the driver - a single transient non-zero reading
   * will trigger the cut, so do not report short, recoverable glitches as an
   * error. Return non-zero if the deck failed to initialize, since its state
   * cannot be trusted to be probed. */
  uint8_t (*status)(void);
} DeckDriver;

#ifndef UNIT_TEST_MODE
#define DECK_DRIVER(NAME) const struct deck_driver * driver_##NAME __attribute__((section(".deckDriver." #NAME), used)) = &(NAME)
#else
// Unit tests access the registration pointer directly and do not use the firmware linker section.
#define DECK_DRIVER(NAME) const struct deck_driver * driver_##NAME = &(NAME)
#endif

/****** Deck_info *******/

#define DECK_INFO_HEADER_ID 0xeb
#define DECK_INFO_HEADER_SIZE 7
#define DECK_INFO_TLV_VERSION 0
#define DECK_INFO_TLV_VERSION_POS 8
#define DECK_INFO_TLV_LENGTH_POS 9
#define DECK_INFO_TLV_DATA_POS 10

typedef struct {
  uint8_t *data;
  int length;
} TlvArea;

typedef struct deckInfo_s {

  union {
    struct {
      uint8_t header;
      uint32_t usedPins;
      uint8_t vid;
      uint8_t pid;
      uint8_t crc;

      uint8_t rawTlv[104];
    } __attribute__((packed));

    uint8_t raw[112];
  };

  TlvArea tlv;
  const DeckDriver *driver;

  /* Track which discovery backend found this deck */
  const DeckDiscoveryBackend_t *discoveryBackend;
  /* Backend-specific context pointer, this is private for each backend */
  void* backendContext;

  /* Generic deck information fields, NULL if not set */
  char * productName;
  char * boardRevision;

  uint8_t production_year;
  uint8_t production_month;
  uint8_t production_day;

} DeckInfo;

/**
 * @brief Definition of function that is called when a block of a new firmware is uploaded to the deck.
 * The upload will be done in small but continouse pieces.
 * @param vAddr: Address where the buffer should be written. The start of the firmware is at address 0.
 * @param len: Buffer length
 * @param buffer: Buffer to write in the firmware memory
 * @param memDef: The memory def for the device the write is related to
 *
 * @return True if the buffer could be written successfully, false otherwise (if the deck is not in bootloader
 *         mode for example)
 */
typedef bool (deckMemoryWrite)(const uint32_t vAddr, const uint8_t len, const uint8_t* buffer, const struct deckMemDef_s* memDef);

/**
 * @brief Definition of function to read the firmware
 *
 * @param vAddr: Address where the data should be read. The start of the firmware is at address 0.
 * @param len: Length to read.
 * @param buffer: Buffer where to output the data
 *
 * @return True if the buffer could be read successully, false otherwise (if the deck if not in bootloader
 *         mode for example)
 */
typedef bool (deckMemoryRead)(const uint32_t vAddr, const uint8_t len, uint8_t* buffer);

#define DECK_MEMORY_MASK_STARTED 1
#define DECK_MEMORY_MASK_UPGRADE_REQUIRED 2
#define DECK_MEMORY_MASK_BOOT_LOADER_ACTIVE 4
#define DECK_MEMORY_MASK_SUPPORTS_HOT_RESTART 8
// The deck supports upgrades, but not right now, for example because another
// deck uses a peripheral needed for flashing. Clients then see the memory as
// not supporting upgrades, and skip it.
#define DECK_MEMORY_MASK_UPGRADE_BLOCKED 16

/**
 * @brief Definition of function to query a deck for properties related to memory
 *
 * @return bitfield using the DECK_MEMORY_MASK_XXX definitions
 */
typedef uint8_t (deckMemoryProperties)();

/**
 * @brief Definition of function to execute a command
 */
typedef void (deckMemoryCommandCallback)();

#define DECK_MEMORY_SHA256_SIZE 32

typedef enum {
  DECK_MEMORY_HASH_IDLE = 0,    // No hash computation has been started
  DECK_MEMORY_HASH_BUSY = 1,    // The hash is being computed
  DECK_MEMORY_HASH_DONE = 2,    // The hash is available
  DECK_MEMORY_HASH_FAILED = 3,  // The hash could not be computed
} deckMemoryHashStatus_t;

/**
 * @brief Definition of function to start computing the SHA-256 of a part of the deck memory
 *
 * The function is called from the memory task and must not block, the hash is computed in the background.
 * The deck may require to be in bootloader mode to compute the hash.
 *
 * @param vAddr: Start address of the data to hash. The start of the firmware is at address 0.
 * @param len: Number of bytes to hash.
 *
 * @return True if the computation was started, false otherwise
 */
typedef bool (deckMemoryHashStart)(const uint32_t vAddr, const uint32_t len);

/**
 * @brief Definition of function to get the result of the last hash computation
 *
 * @param sha256: Buffer of DECK_MEMORY_SHA256_SIZE bytes, filled in with the hash when the status is
 *                DECK_MEMORY_HASH_DONE
 *
 * @return The status of the last computation started with deckMemoryHashStart
 */
typedef deckMemoryHashStatus_t (deckMemoryHashResult)(uint8_t sha256[DECK_MEMORY_SHA256_SIZE]);

/**
 * @brief This struct defines the firmware required by the deck and the function
 * to use to flash new firmware to the deck.
 */
typedef struct deckMemDef_s {
  // Functions that will be called to read or write to the deck memory.
  deckMemoryWrite* write;
  deckMemoryRead* read;

  // Function to query properties of the deck memory
  deckMemoryProperties* properties;

  // Set to true if the deck supports FW upgrades
  bool supportsUpgrade;

  // A pointer to a uint32_t that holds the size of a new FW to be flashed to the device (if supported)
  // Updated by the cfloader during flashing and should be considered read-only
  uint32_t* newFwSizeP;

  // Definition of the required firmware for the deck (if supported)
  uint32_t requiredHash;
  uint32_t requiredSize;

  // Optional id, if non-null will be added to the name as [drivername:id]
  const char *id;

  // Optional command callbacks
  deckMemoryCommandCallback* commandResetToFw;
  deckMemoryCommandCallback* commandResetToBootloader;

  // Optional, SHA-256 of the deck memory. Lets a client verify the full content of the memory, for instance
  // to skip flashing a firmware that is already on the deck. Both functions must be set.
  deckMemoryHashStart* hashStart;
  deckMemoryHashResult* hashResult;
} DeckMemDef_t;

int deckCount(void);

DeckInfo * deckInfo(int i);

/**
 * @brief Find another installed deck that uses a peripheral
 *
 * For a deck that needs a peripheral only at times, for example to flash its
 * firmware. Such a peripheral is not declared in usedPeriph, as that would stop
 * the deck from being used together with other decks. Instead, the driver calls
 * this function before using the peripheral.
 *
 * A deck using the pins of the peripheral as GPIOs is also a user of it. Shared
 * buses (I2C and SPI) are ignored.
 *
 * The result does not change after the deck enumeration.
 *
 * @param self   The deck asking, it is not considered as a user
 * @param periph The peripheral(s), DECK_USING_XXX definitions
 * @return The first other deck using one of the peripherals, NULL if there is none
 */
const DeckInfo *deckFindPeriphUser(const DeckInfo *self, uint32_t periph);

/* Defined Types */
#define DECK_INFO_NAME 1
#define DECK_INFO_REVISION 2
#define DECK_INFO_CUSTOMDATA 3

/***** Drivers introspection API ******/

/* Returns the number of driver registered */
int deckDriverCount();

/* Returns one driver definition */
const struct deck_driver* deckGetDriver(int i);

/* Find driver by pid/vid */
const struct deck_driver* deckFindDriverByVidPid(uint8_t vid, uint8_t pid);

/*find driver by name */
const struct deck_driver* deckFindDriverByName(char* name);

StateEstimatorType deckGetRequiredEstimator();

bool deckGetRequiredLowInterferenceRadioMode();
bool deckGetRequiredKalmanEstimatorAttitudeReversionOff();
bool deckGetObservesAbsoluteYawAtRest();

// Including deck-discovery.h here to avoid circular dependency
#include "deck_discovery.h"

#endif //__DECK_CODE_H__
