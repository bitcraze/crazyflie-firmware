---
title: Camera Deck with other decks
page_id: camera_deck_compatibility
---

The Camera Deck uses UART2 for the link to its firmware, and UART1 to flash it.
UART1 is not used unless the deck is being flashed.

| Other deck                                                          | Both decks start | Camera Deck can be flashed |
|---------------------------------------------------------------------|------------------|----------------------------|
| No use of UART1, UART2 or their pins                                | yes              | yes                        |
| Uses UART1 or its pins, such as the Lighthouse and Loco decks       | yes              | no                         |
| Uses UART2, such as the AI deck                                     | no               | no                         |
| Uses the UART2 pins as GPIOs, such as the BigQuad and RPM decks     | not supported    | not supported              |
| A second Camera Deck                                                | no               | no                         |

The Loco deck uses the UART1 pins as GPIOs, unless the firmware is built with
`CONFIG_DECK_LOCODECK_USE_ALT_PINS`.

A deck using the UART2 pins as GPIOs is not detected as a conflict: both decks
start, but they disturb each other.

## Flashing

The bootloader of the Camera Deck is only reachable on UART1. The `bcCam` driver
refuses to enter the bootloader, without interrupting the camera firmware, if:

- another deck uses UART1 or its pins,
- an app has initialized UART1,
- or the firmware is built with `CONFIG_DEBUG_PRINT_ON_UART1`.

The reason is printed at startup, if it is known by then, and every time the
bootloader is requested:

```
BCCAM: bcCam firmware can not be updated, UART1 is used by bcLighthouse4
BCCAM: ERROR: bcCam can not enter bootloader, UART1 is used by bcLighthouse4
```

The [deck memory](memory-subsystem/MEM_TYPE_DECK_MEM.md) of the Camera Deck then has the `Supports upgrade` bit
cleared, for clients to skip it and update the other decks. To flash the Camera
Deck, remove the other deck.

## One Camera Deck at a time

Only one Camera Deck is supported. With two of them, no deck is initialized,
including the decks that are not Camera Decks, and the Crazyflie console shows:

```
DECK_INFO: ERROR: Two decks use the bcCam driver, only one is supported
DECK_INFO: ERROR: Deck conflict, no decks will be initialized!
```

As a consequence there is at most one `deck:bcCam` API Service endpoint and
console source. How two Camera Decks would be told apart is not defined.
Clients should not assume that there will always be only one: they should keep
the endpoint path as a variable, and find endpoints from the contracts they
provide.
