---
title: DeckCtrl protocol specification
page_id: deckctrl_protocol
---

## DeckCtrl protocol specification

The DeckCtrl backend implements an I2C-based deck and control discovery mechanism that uses microcontrollers on deck boards (_deck controllers_) to enable dynamic enumeration of multiple decks.
The microcontroller implementing the DeckCtrl protocol is exclusively used for that purpose, deck functionalities are implemented on
another chip/microcontroller.

## Discovery Sequence

The DeckCtrl backend performs the following sequence during initialization:

### 1. Reset Phase (Address 0x41)

All deck controllers on the bus listen to the reset address. A read operation to this address causes all controllers to reset their I2C configuration and return to default state.

```c
i2cdevReadReg16(I2C1_DEV, 0x41, 0x0000, 2, dummy_buffer);
vTaskDelay(10);  // Wait for controllers to restart
```

### 2. Listening Mode (Address 0x42)

After reset, the unconfigured deck controllers must be told to enter listening mode. In this state, they monitor the bus for address assignment.

```c
i2cdevReadReg16(I2C1_DEV, 0x42, 0x0000, 2, dummy_buffer);
```

### 3. Enumeration

For each deck to be discovered:

#### 3a. Read CPU ID (Address 0x43, Register 0x1900)

We read the next unconfigured deck with the lowest ID.
The other decks will observe a bus collision and back-off, they will then be ready to be put back in listening mode in step 2.

```c
uint8_t cpu_id[12];
i2cdevReadReg16(I2C1_DEV, 0x43, 0x1900, 12, cpu_id);
```

*Note: This is the core of the discovery protocol, it uses the native anticollision behavior of
I2C to be able to detect decks one by one. I2C detects a collision if it tries to let the open-collector data line high
while another deck is pulling it low. The deck that wanted it high will detect the line low, assume a collision, and back-off*

#### 3b. Assign Address (Address 0x43, Register 0x1800)

Write a unique I2C address to the deck controller. The address range starts at 0x44:

```c
uint8_t deck_address = 0x44 + deck_count;
i2cdevWriteReg16(I2C1_DEV, 0x43, 0x1800, 1, &deck_address);
```

After receiving its address, the deck removes itself from the default addresses and begins responding only to its assigned address.

#### 3c. Read Deck Information (Assigned Address, Register 0x0000)

Read the deck's identification and capability information from its newly assigned address:

```c
uint8_t deck_info[21];
i2cdevReadReg16(I2C1_DEV, deck_address, 0x0000, 21, deck_info);
```

### 4. Repeat

Return to step 2 (listening mode) to discover the next deck. Continue until no more decks respond.

## I2C Address Map

| Address | Purpose | Description |
|---------|---------|-------------|
| 0x41 | Reset | Broadcast reset to all deck controllers |
| 0x42 | Listen | Put unconfigured controllers in listening mode |
| 0x43 | Default | Read CPU ID and assign unique address |
| 0x44-0x4F | Assigned | Individual deck addresses (up to 12 decks) |

The maximum number of decks is configured via `CONFIG_DECK_BACKEND_DECKCTRL_MAX_DECKS`.

## Memory Layout

### Register Map

Once configured, the deck-control behaves like an I2C memory with the following memory map:

| Register | Size | Description                                 |
|----------|------|---------------------------------------------|
|   0x0000 |   32 | Deck identification information (Read-only) |
|   0x0020 | 2016 | ROM partitions                              |
|   0x1000 |    4 | GPIO                                        |
|   0x1800 |    1 | Address assignment (write-only)             |
|   0x1900 |   12 | CPU unique ID (read-only)                   |

### Deck Information Format (Register 0x0000)

The 32-byte deck information block contains:

| Offset | Size | Field | Description |
|--------|------|-------|-------------|
| 0x00   |    2 | Magic | Magic number 0xBCDC (big-endian) |
| 0x02   |    1 | Major Version | Firmware major version |
| 0x03   |    1 | Minor Version | Firmware minor version |
| 0x04   |    1 | Vendor ID | Deck vendor ID |
| 0x05   |    1 | Product ID | Deck product ID |
| 0x06   |    1 | Board Revision | Board revision character |
| 0x07   |   15 | Product Name | Null-terminated product name string |
| 0x16   |    1 | Manufacturing year | Year of manufacture (from 2000) |
| 0x17   |    1 | Manufacturing month | Month of manufacture (1-12) |
| 0x18   |    1 | Manufacturing day | Day of manufacture (1-31) |
| 0x19   |    6 | Reserved | Reserved for future use |
| 0x1F   |    1 | Checksum | Value to make the checksum (modulo 256) of bytes 0-31 equal to zero |

#### Magic Number

All valid DeckCtrl decks must return the magic number **0xBCDC** in the first two bytes. This validates that the device is a proper DeckCtrl deck.

Format: Big-endian (0xBC at offset 0, 0xDC at offset 1)

#### Vendor ID and Product ID

The VID/PID pair uniquely identifies the deck type and is used to match with the appropriate deck driver in firmware. These should match the `vid` and `pid` fields in the `DeckDriver` structure.

#### Product Name

A human-readable name for the deck (up to 14 characters plus null terminator). This is used for logging and debugging.

## Backend Context

Each discovered DeckCtrl deck receives a `DeckCtrlContext` structure that contains backend-specific data:

```c
typedef struct deckCtrlContext_s {
    uint8_t i2cAddress;  // Assigned I2C address (0x44+)
} DeckCtrlContext;
```

Deck drivers can access this context through the `DeckInfo` structure passed to their `init()` function:

```c
void myDeckInit(DeckInfo *info) {
    DeckCtrlContext *ctx = (DeckCtrlContext *)info->backendContext;
    uint8_t address = ctx->i2cAddress;

    // Use address for I2C communication with the deck
}
```

### ROM partitions (address 0x0020)

The 2016 bytes at 0x0020 hold the deck's partition table. Partitions are extra data attached to the deck,
each identified by its type. The table format is generic, so new partition types can be added for new uses
without affecting the existing ones.

The partition types defined so far describe how the Crazyflie can manage the deck without deck-specific code:

- the **platform** (`PLAT`): how to power the deck, update its firmware and start it;
- the **links** (`LINK`): where the deck firmware exposes a communication link, and with which protocol.

The table is written once, during production, and never changes afterwards. It is a ROM table, not a
storage area: the Crazyflie trusts its shape and does not try to recover from a malformed table.

All multi-byte integers in the partition table are little-endian. This includes the `Length` field.
The magic number of the deck information block is not affected and stays as documented above.

#### Table layout

The table is a sequence of partitions, one after the other, terminated by a length of 0x0000:

| Offset          |            Size | Field  | Description                                                     |
|-----------------|-----------------|--------|-----------------------------------------------------------------|
| 0x00            |               2 | Length | Size of the whole partition, header and CRC included. 0x0000 ends the table |
| 0x02            |               4 | Type   | Partition type, a four-character code                           |
| 0x06            | *Length* - 10   | Data   | Partition data, starting with a format byte                     |
| *Length* - 4    |               4 | CRC    | CRC-32 of `Length`, `Type` and `Data`                           |

The next partition starts at offset *Length*. A length between 1 and 9 included is invalid.

- **Type** is four ASCII characters stored in order and compared byte by byte, for example `PLAT` is
  stored as `50 4C 41 54`. Codes made only of lowercase letters are reserved for experiments and will
  never be used by Bitcraze.
- **CRC** is the standard CRC-32 (IEEE 802.3, as computed by zlib's `crc32()`: polynomial 0x04C11DB7
  reflected, initial value 0xFFFFFFFF, final XOR 0xFFFFFFFF), stored little-endian.
- **Format**: the first byte of every partition's data is a format number. A format only grows: fields can
  be appended at the end of the data, and a reader ignores bytes after the fields it knows. A layout change
  that is not an append uses a new format number.

#### Reading the table

The Crazyflie reads the table as follows:

1. Starting at 0x0020, read `Length`. If it is 0x0000, the table ends.
2. If `Length` is between 1 and 9, or the partition would end past the 2016-byte area, the table is
   malformed: reading stops and an error is printed on the console. Partitions read before are kept.
3. Check the CRC. If it does not match, the partition is ignored with an error on the console, and reading
   continues with the next partition.
4. Hand the partition (length, type, data) to the subsystem handling its type. Unknown types are skipped
   silently. A subsystem that does not know the partition's format ignores it with a warning on the console.

A deck with no partitions has an empty table: `00 00`. Such a deck, or a deck without a DeckCtrl partition
area, is handled only by its deck driver, matched by VID/PID.

Each partition is used on its own: a corrupted `LINK` does not prevent the platform from starting, and the
other way around. A deck has at most one `PLAT` partition, and zero or more `LINK` partitions.

#### Platform partition (`PLAT`)

The platform partition names the platform of the deck and maps the platform's pins to DeckCtrl GPIOs.
A platform is a deck design and its behaviour: how the deck's CPU is wired, how to bring it to each state
(off, firmware update, firmware running), and what the deck firmware must do at runtime. It is usually named
after the CPU, with a number for each wiring (for example `QCC-1`). The Crazyflie handles it with a platform
driver matched by name. Each platform defines its pin roles and options in its own specification.

| Field         | Encoding                         | Description                                                   |
|---------------|----------------------------------|---------------------------------------------------------------|
| format        | u8 = 1                           | Layout version of this partition                              |
| platform_id   | u8 length, then that many ASCII characters | Platform name, 1 to 15 characters, not null-terminated |
| pin_count     | u8                               | Number of pin entries                                         |
| pins          | *pin_count* × 6 bytes            | Pin entries, see below                                        |
| options_len   | u8                               | Length of the platform options, 0 if none                     |
| options       | *options_len* bytes              | Platform options, defined by the platform's specification     |

Each pin entry:

| Field | Encoding | Description |
|-------|----------|-------------|
| role  | 4 ASCII characters | Role of the pin, a four-character code defined by the platform (for example `PWR `, padded with spaces) |
| gpio  | u8       | GPIO number, as used in the GPIO registers of this deck's DeckCtrl (bit number at 0x1000) |
| flags | u8       | Bit 0: the signal is active low on this board. Other bits are reserved and must be 0 |

The GPIO number only has meaning for the DeckCtrl on the same deck: it is the number the Crazyflie uses when
talking to that DeckCtrl. A DeckCtrl firmware must never change the numbering of its own GPIOs.

The platform driver checks the pins against its role list: each required role is mapped exactly once, no
role is unknown and no GPIO is used twice. Otherwise the platform is not started and an error is printed on
the console.

How each pin is driven (push-pull, or pulled and released), the timing, the update method and the DeckCtrl
features the platform relies on are part of the platform's specification and are implemented in the
platform driver. They are not described in the partition.

#### Link partition (`LINK`)

A link partition tells the Crazyflie where the deck firmware exposes a link, and which protocol runs on it.
The Crazyflie opens it once the deck firmware is started.

| Field         | Encoding | Description                                                     |
|---------------|----------|-----------------------------------------------------------------|
| format        | u8 = 1   | Layout version of this partition                                |
| protocol      | u8       | Link protocol. `0x01`: Syslink2. Other values are reserved      |
| port          | u8       | Where the link is, see below                                    |
| port settings | depends on the port | See below                                            |

| Port   | Meaning                                   | Port settings |
|--------|-------------------------------------------|---------------|
| `0x00` | The port provided by the platform         | Depends on the port the platform provides. For a UART: `baud` (u32) |
| `0x01` | Deck connector UART1                      | `baud` (u32): bit rate, 8N1, no flow control |
| `0x02` | Deck connector UART2                      | `baud` (u32): bit rate, 8N1, no flow control |
| `0x03` | Deck connector I2C bus                    | `address` (u8): 7-bit I2C address of the deck firmware |

Other port values are reserved. A link with an unknown protocol or port is ignored with a warning on the
console. Port `0x00` requires a platform partition whose platform provides a port: for example the `QCC-1`
platform selects which UART the deck firmware uses, and reports it when it starts the firmware.

The link version, the MTU and the available services are negotiated by the link protocol itself and are not
stored in the partition.

I2C addresses for links on the deck I2C bus are allocated by Bitcraze, one address per product. They must not
collide with the DeckCtrl addresses (0x41 to 0x4F) or with other decks.

#### Platforms

| Platform   | Roles                                                    | Provides a port | Options |
|------------|----------------------------------------------------------|-----------------|---------|
| `QCC-1`    | `PWR ` deck power, `EN  ` QCC enable/reset, `BOOT` QCC boot mode select, `USEL` UART selection read by the deck firmware at boot | Yes, UART1 or UART2 | None |

#### Example: QCC-1 deck

This example shows the partition table of a deck using the `QCC-1` platform, here the pin mapping of the
WiFi Camera Deck, with Syslink2 at 1 Mbaud on the UART selected by the platform. It illustrates the encoding
and is not the reference for any product. The table is 62 bytes:

```
0x0020  PLAT, 43 bytes
2B 00              length = 43
50 4C 41 54        type = "PLAT"
01                 format = 1
05 51 43 43 2D 31  platform_id = "QCC-1"
04                 pin_count = 4
50 57 52 20 0C 00  "PWR " -> GPIO 12
45 4E 20 20 02 00  "EN  " -> GPIO 2
42 4F 4F 54 07 00  "BOOT" -> GPIO 7
55 53 45 4C 00 00  "USEL" -> GPIO 0
00                 options_len = 0
6E F8 21 09        CRC = 0x0921F86E

0x004B  LINK, 17 bytes
11 00              length = 17
4C 49 4E 4B        type = "LINK"
01                 format = 1
01                 protocol = Syslink2
00                 port = provided by the platform
40 42 0F 00        baud = 1000000
FC 5D 06 B8        CRC = 0xB8065DFC

0x005C  end of table
00 00
```

### GPIO control

|  Offset | Size |     Field | Reset value | Description                               |
|---------|------|-----------|-------------|-------------------------------------------|
|    0x00 |    2 | Direction |        0x00 | GPIO Direction. 0 for input, 1 for output |
|    0x02 |    2 | Value     |           * | GPIO Value                                |

