---
title: Deck memory - MEM_TYPE_DECK_MEM
page_id: mem_type_deck_mem
---

This memory is used to access memory on decks when available. Decks that have firmware may also
support firmware updates through write operations to the memory.

The information section contains information that allows a client to enumerate installed decks,
identify decks with firmware that needs to be updated and the address to write new firmware to.

The information in a `Deck memory info` record is only valid if the `Is valid` bit is set to 1. The `Is Valid` bit
is always valid, also when set to 0.

Some decks may take a while to boot, the `Is started` bit indicates if the deck has started and is ready.
Data in the `Deck memory info` record should only be used if both the `Is Valid` and the `Is started`
bits are set.

A deck driver may implement read and/or write operations to data on a deck, a camera deck could for
instance provide image data through a memory read operation. The deck driver can freely choose the addresses
where data is mapped. From a client point of view the address will be relative to the base address of the deck,
the base address is acquired by a client from the information section.

If a deck has firmware upgrade capabilities, the write address for firmware upgrades must always be at 0 (relative
to the base address). A deck is ready to receive FW if the `Bootloader active` flag is set.

The firmware that is required by a deck is uniquely identified through the tuple `(required hash, required length, name)`.

Some decks have two hardware devices that requires two firmwares and memory mappings, like the AI deck with the ESP and
the GAP8 modules. For this purpose the system supports two mappings per deck.

A deck may support commands, currently three flavors are available: reset to firmware, reset to bootloader and
SHA-256 of the memory. The deck signals the availability of the commands in the info bit fields.

The SHA-256 command lets a client verify the full content of the deck memory, for instance to skip flashing a firmware
that is already on the deck. See [SHA-256 of the deck memory](#sha-256-of-the-deck-memory).

Some decks can not be reset to bootloader mode by a client and will automatically be set in bootloader mode when the
Crazyflie detects that the deck firmware is incompatible with the Crazyflie firmware.

The `Supports upgrade` bit tells if the firmware can be upgraded with the decks that are currently installed. It is 0
when another deck uses a peripheral that is needed for flashing, for instance for a Camera Deck installed together with
a Lighthouse deck. Clients must check this bit before resetting a deck to bootloader mode, and skip the deck if it is 0.


## Memory layout

| Address                            | Type            | Description                                              |
|------------------------------------|-----------------|----------------------------------------------------------|
| 0x0000                             | Info section    | Information on installed decks and the mapping to memory |
| 0x1000                             | Command section | Commands sent to the decks for control                   |
| 0x2000                             | Hash section    | Result of the SHA-256 command                            |
| deck 1, main mem base address      | raw memory      | Mapped to address 0 in the main memory on deck 1         |
| deck 1, secondary mem base address | raw memory      | Mapped to address 0 in the secondary memory on deck 1    |
| deck 2, main mem base address      | raw memory      | Mapped to address 0 in the main memory on deck 2         |
| deck 2, secondary mem base address | raw memory      | Mapped to address 0 in the secondary memory on deck 2    |
| deck 3, main mem base address      | raw memory      | Mapped to address 0 in the main memory on deck 3         |
| deck 3, secondary mem base address | raw memory      | Mapped to address 0 in the secondary memory on deck 3    |
| deck 4, main mem base address      | raw memory      | Mapped to address 0 in the main memory on deck 4         |
| deck 4, secondary mem base address | raw memory      | Mapped to address 0 in the secondary memory on deck 4    |


### Info section memory layout

| Address | Type             | Description                              |
|---------|------------------|------------------------------------------|
| 0x0000  | uint8            | Version, currently 3                     |
| 0x0001  | Deck memory info | Information for deck 1, main memory      |
| 0x0021  | Deck memory info | Information for deck 1, secondary memory |
| 0x0041  | Deck memory info | Information for deck 2, main memory      |
| 0x0061  | Deck memory info | Information for deck 2, secondary memory |
| 0x0081  | Deck memory info | Information for deck 3, main memory      |
| 0x00A1  | Deck memory info | Information for deck 3, secondary memory |
| 0x00C1  | Deck memory info | Information for deck 4, main memory      |
| 0x00E1  | Deck memory info | Information for deck 4, secondary memory |


### Deck memory info memory layout

Addresses relative to the deck memory info base address

| Address | Type        | Description                                                         |
|---------|-------------|---------------------------------------------------------------------|
| 0x0000  | uint8       | Bit field 1 describing the properties of the deck memory, see below |
| 0x0001  | uint8       | Bit field 2 describing the properties of the deck memory, see below |
| 0x0002  | uint32      | required hash - the hash for the reuired firmware                   |
| 0x0006  | uint32      | required length - the length of the required firmware               |
| 0x000A  | uint32      | base address - the start address of the deck memory                 |
| 0x000E  | uint8\[19\] | name - zero terminated string, max 18 bytes in total.               |


### Deck memory info bit fields

Bit field 1:

| Bit | Property                | 0                                                          | 1                                                   |
|-----|-------------------------|------------------------------------------------------------|-----------------------------------------------------|
| 0   | Is valid                | no deck is installed or does not support memory operations | a deck is installed and the data is valid           |
| 1   | Is started              | the deck is in start up mode, data is not reliable yet     | deck has started, data is reliable                  |
| 2   | Supports read           | read not supported                                         | memory is readable                                  |
| 3   | Supports write          | write not supported                                        | memory is writeable                                 |
| 4   | Supports upgrade        | no upgradable firmware, or not with the installed decks    | firmware upgrades possible                          |
| 5   | Upgrade required        | the firmware is up to date                                 | the firmware must be be upgraded                    |
| 6   | Bootloader active       | the deck is running FW                                     | the deck is in bootloader mode, ready to receive FW |
| 7   | Reserved                |                                                            |                                                     |

Bit field 2:

| Bit | Property                | 0                                                          | 1                                                   |
|-----|-------------------------|------------------------------------------------------------|-----------------------------------------------------|
| 0   | Can reset deck          | the deck does not support the reset command                | the deck supports the reset command                 |
| 1   | Can reset to bootloader | the deck does not support reset to bootloader mode         | the deck supports reset to bootloader mode          |
| 2   | Supports SHA-256        | the deck does not support the SHA-256 command              | the deck supports the SHA-256 command               |
| 3-7 | Reserved                |                                                            |                                                     |

### Command section memory layout

| Address | Type                     | Description                               |
|---------|--------------------------|-------------------------------------------|
| 0x1000  | Deck memory command data | Command data for deck 1, main memory      |
| 0x1020  | Deck memory command data | Command data for deck 1, secondary memory |
| 0x1040  | Deck memory command data | Command data for deck 2, main memory      |
| 0x1060  | Deck memory command data | Command data for deck 2, secondary memory |
| 0x1080  | Deck memory command data | Command data for deck 3, main memory      |
| 0x10A0  | Deck memory command data | Command data for deck 3, secondary memory |
| 0x10C0  | Deck memory command data | Command data for deck 4, main memory      |
| 0x10E0  | Deck memory command data | Command data for deck 4, secondary memory |

### Deck memory command data memory layout

Addresses relative to the deck memory command data base address

| Address | Type        | Description                                                        |
|---------|-------------|--------------------------------------------------------------------|
| 0x0000  | uint32      | Size of binary that will be written to flash                       |
| 0x0004  | uint8       | A bit field representing commands                                  |
| 0x0008  | uint32      | Start address of the data to hash with the SHA-256 command         |
| 0x000C  | uint32      | Number of bytes to hash with the SHA-256 command                   |

### Deck memory command bit field

| Bit | Command                    | 0         | 1                                   |
|-----|----------------------------|-----------|-------------------------------------|
| 0   | Reset device to firmware   | no action | reset the device                    |
| 1   | Reset device to bootloader | no action | reset the device to bootloader mode |
| 2   | SHA-256                    | no action | start computing the SHA-256         |

The command bit field is handled after the other bytes of the same write, the hash address and length can be written
together with the SHA-256 bit, or before it.

### Hash section memory layout

| Address | Type             | Description                                    |
|---------|------------------|------------------------------------------------|
| 0x2000  | Deck hash result | Hash result for deck 1, main memory            |
| 0x2040  | Deck hash result | Hash result for deck 1, secondary memory       |
| 0x2080  | Deck hash result | Hash result for deck 2, main memory            |
| 0x20C0  | Deck hash result | Hash result for deck 2, secondary memory       |
| 0x2100  | Deck hash result | Hash result for deck 3, main memory            |
| 0x2140  | Deck hash result | Hash result for deck 3, secondary memory       |
| 0x2180  | Deck hash result | Hash result for deck 4, main memory            |
| 0x21C0  | Deck hash result | Hash result for deck 4, secondary memory       |

### Deck hash result memory layout

Addresses relative to the deck hash result base address

| Address | Type        | Description                                                                 |
|---------|-------------|-----------------------------------------------------------------------------|
| 0x0000  | uint8       | Status: 0 = not started, 1 = busy, 2 = done, 3 = failed                     |
| 0x0004  | uint32      | Start address of the last SHA-256 command                                   |
| 0x0008  | uint32      | Number of bytes of the last SHA-256 command                                 |
| 0x000C  | uint8\[32\] | SHA-256 of the data, only valid when the status is done, zeros otherwise    |

The deck hash result of a memory that does not support the SHA-256 command reads as zeros.

### SHA-256 of the deck memory

1. Check the `Supports SHA-256` bit of the deck memory info.
2. Write the start address and the length to the command data of the deck memory.
3. Set the `SHA-256` bit in the command bit field.
4. Read the status in the hash section until it is not busy.
5. If the status is done, read the deck hash result. The address and length are the ones of the last request, check
   that they match.

A deck computes one hash at a time. A SHA-256 command sent while a hash is being computed is refused, its status is
failed. The maximum length depends on the deck, it is the flash size for the Camera Deck (4 MB).

The hash may take a while to compute, for instance about 0.2 s for 1 MB on the Camera Deck. Some decks only support
the command in bootloader mode, the status is then failed when the deck runs its firmware. A client flashing a deck
can therefore compute the hash once the deck is in bootloader mode, and skip the flashing if it matches the SHA-256 of
the firmware to flash.

## Using deck memory in a deck driver

To use the deck memory functionality, define a `DeckMemDef_t` struct in your deck driver.

```
static const DeckMemDef_t myDeckMemoryDef = {
  .write = write_mem,
  .read = read_mem,
  .properties = propertiesQuery,
  .supportsUpgrade = true,

  .requiredSize = ...,
  .requiredHash = ...,
};
```

and add it to the deck driver struct

```
static const DeckDriver my_dek = {
  // ...
  .memoryDef = &myDeckMemoryDef,
  // ...
};
```

Set `hashStart` and `hashResult` to support the SHA-256 command. `hashStart()` is called from the memory task and must
not block, the hash is computed in the background and `hashResult()` returns the status and the hash. Once `hashStart()`
has returned true, `hashResult()` must report busy until the new hash is available, never the result of a previous
computation. `hashStart()` should return false while a computation is in progress.

Implement the `propertiesQuery()` function to let the system know what properties and capabilities the memory mapping
for your deck supports.

If the firmware can not be upgraded with the decks that are installed, include `DECK_MEMORY_MASK_UPGRADE_BLOCKED` in the
returned properties to clear the `Supports upgrade` bit. The driver must also refuse to enter bootloader mode, since the
reset command is still forwarded to it. Use `deckFindPeriphUser()` to find out if another deck uses a
peripheral that is only needed for flashing.

Also implement the `write_mem` and `read_mem` functions as needed, depending on the capabilities of the deck.

### Secondary memory mapping

Some decks have the need to support two hardware devices with two firmwares and memory mappings, like the AI deck with
the ESP and the GAP8 modules. To support this, it is possible to add a second `DeckMemDef_t` definition:

```
static const DeckMemDef_t memoryDefEsp = {
  .write = write_esp,
  .read = read_esp,
  .properties = properties_esp,
  .supportsUpgrade = true,

  .requiredSize = ...,
  .requiredHash = ...,

  .id = "esp"
};

static const DeckMemDef_t memoryDefGap8 = {
  .write = write_gap8,
  .read = read_gap8,
  .properties = properties_gap8,
  .supportsUpgrade = true,

  .requiredSize = ...,
  .requiredHash = ...,

  .id = "gap8"
};
```
And then you can add them like:

```
static const DeckDriver aideck_deck = {
    .vid = 0xBC,
    .pid = 0x12,
    .name = "bcAI",

    .usedGpio = DECK_USING_IO_4,
    .usedPeriph = DECK_USING_UART1,

    .init = aideckInit,
    .test = aideckTest,

    .memoryDef = memoryDefEsp,
    .memoryDefSecondary = memoryDefGap8,
};
```

And the names visible to the lib would be:
    "bcAI:esp" and
    "bcAI:gap8"
