---
title: EEPROM - MEM_TYPE_EEPROM
page_id: mem_type_eeprom
---

This memory is mapped to the config block area of the EEPROM in the Crazyflie, its first 1024 bytes, and supports
both read and write operations. The config block, which holds the radio settings among others, starts at address 0.

This mapping enables direct access to that area, including writing without any checks. Writing may corrupt the
config block.

The rest of the EEPROM, the [persistent storage](../persistent_storage.md) partition, is not exposed: reads and
writes that reach past the config block area fail. The partition holds parameters and scripts that may carry
secret values, such as Wi-Fi passwords, and only its owner, the storage subsystem, may write it.
