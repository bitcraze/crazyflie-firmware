---
title: bitcraze.wifi contract
page_id: apiservice_contract_wifi
---

> **Status: Draft, version 0.1.** Paths and values may still change. See
> [API Service contracts](index.md) for the conventions and the version rule.

`bitcraze.wifi` is the WiFi link of a device: as a station that joins a
network, or as an access point (AP) that other devices join. It covers the
radio, scanning and the state of the link. The address and the name of the
device on the network belong to [`bitcraze.network`](network.md), which a
device with WiFi also implements.

| | |
|---|---|
| Contract ID | `bitcraze.wifi` |
| Version | 0.1 |
| Trusted-write | Yes: `SET` and `CMD` only over USB, see [Trusted-write](index.md#trusted-write) |

Paths below are relative to the namespace the endpoint mounts the contract
at, see [Namespaces and paths](index.md#namespaces-and-paths).

## Overview

After boot the radio is idle and the device is on no network. A client
writes the settings, then runs `connect`, which applies the settings of both
`bitcraze.wifi` and `bitcraze.network` and brings the link and the network up.
`disconnect` takes them down and leaves the radio idle.

```text
SET  ssid       "lab"            stored, nothing runs yet
SET  password   "secret-pw"      stored
CMD  connect                     applies wifi and network settings, joins
     ... NOTIFY state = connected
     ... NOTIFY ipv4.state = up    of bitcraze.network
CMD  disconnect                  radio idle
```

The Crazyflie keeps these steps in [API storage](../apiservice-storage.md)
and replays them each time the device comes up, so a device on a Crazyflie
gets that Crazyflie's network. Nothing is stored in the device. These steps
are written over USB: the contract is [trusted-write](index.md#trusted-write),
and so is `bitcraze.network`.

## Paths

| Path | Op | Type | Default | Meaning |
|---|---|---|---|---|
| `mode` | GET SET | `u8` | 0, station | Link mode: 0 station, 1 access point |
| `ssid` | GET SET | `bytes` 0 to 32 | - | Station: network to join. AP: name of the device's network. |
| `password` | SET | `string` 0 or 8 to 63 | - | Station: passphrase of the network to join. AP: WPA2 passphrase of the device's network. Write-only. Empty for an open network. Printable ASCII only, 0x20 to 0x7e. |
| `ap_channel` | GET SET | `u8` | 6 | AP: channel, 1 to 13, one of the channels of `country` |
| `country` | GET SET | `string` 2 | `WW` | Country the device is used in: the channels it may use, see [Countries](#countries) |
| `connect` | CMD | none → OK | - | Apply the settings and bring the link and the network up |
| `disconnect` | CMD | none → OK | - | Take the link and the network down, radio idle |
| `state` | GET NOTIFY | `u8` | - | Link state, see [State](#state) |
| `fail_reason` | GET NOTIFY | `u8` | - | Why the link last failed, see [Fail reasons](#fail-reasons) |
| `rssi` | GET | `i8` | - | Signal of the AP joined, in dBm, see [Signal](#signal). 0 when not available. |
| `channel` | GET | `u8` | - | Channel in use. 0 when not connected. For a 40 MHz channel, its primary 20 MHz channel. |
| `channel_width` | GET | `u8` | - | Width of the channel in use, in MHz: 20 or 40. 0 when not connected, or not known. |
| `center_freq` | GET | `u16` | - | Centre frequency of the whole channel in use, in MHz. 0 when not connected, or not known. |
| `bssid` | GET | `bytes` 6 | - | Station: BSSID of the AP joined. AP: own BSSID. Zeros when not connected. |
| `mac` | GET | `bytes` 6 | - | MAC address of the station interface. Does not change. |
| `ap_clients` | GET NOTIFY | `u8` | - | AP: number of stations joined. 0 in station mode. |
| `scan` | CMD | none → OK | - | Start a scan, see [Scan](#scan) |
| `scan_state` | GET NOTIFY | `u8` | - | 0 idle, 1 scanning, 2 done, 3 failed |
| `scan_count` | GET | `u8` | - | Number of APs found by the last scan. 0 unless the scan is done. |
| `scan_result` | CMD | `u8` index → `bytes` | - | One AP of the last scan, see [Scan result](#scan-result) |

The settings (`mode`, `ssid`, `password`, `ap_channel`, `country`) are
staged: a `SET` stores them, and `connect` applies them. `scan` also applies
`country`, see [Scan](#scan). A `GET` returns the stored value. The password
is never returned: `GET` on it answers `operation_not_supported`.

One `ssid` and `password` serve both modes, and `mode` decides how they are
used. `password` is a WPA passphrase: 8 to 63 printable ASCII characters,
0x20 to 0x7e, as WPA2 defines it. A raw 64-hex-digit PSK is not supported.

## connect

`connect` applies the settings of `bitcraze.wifi` and `bitcraze.network`
together, then:

- in station mode, joins `ssid` with `password`, and keeps joining again after
  a failed join or a loss of the network, until `disconnect`. When several
  APs have `ssid`, the device chooses which one to join, and it chooses how
  often it tries again.
- in AP mode, starts an AP named `ssid` on `ap_channel`, open when
  `password` is empty, WPA2-PSK otherwise. The SSID is broadcast, not
  hidden, and the device chooses how many stations it accepts.

It answers `OK` once this has started; progress is reported on `state`,
`fail_reason`, and on `ipv4.state` of `bitcraze.network`. `connect` while the
link is up, or coming up, takes it down and brings it up again with the
settings stored now.
It is safe to repeat, so a stored script may end with it.

`connect` answers `command_rejected`, and changes nothing, when:

- `ssid` is empty, in either mode,
- in AP mode, `ap_channel` is not one of the channels of `country`,
- the settings of `bitcraze.network` are not valid together, or not with the
  mode, see [Combining with bitcraze.wifi](network.md#combining-with-bitcrazewifi).

It answers `busy` while the radio is not ready yet, after boot.

## disconnect

Takes the link and the network down and stops joining again. The radio is
idle, `state` goes to 0. The settings are kept. `disconnect` while idle
answers `OK`.

## State

`state` is the state of the link only. Whether the device has an address is
reported by [`bitcraze.network`](network.md).

| Value | Name | Station | AP |
|---|---|---|---|
| 0 | idle | Radio idle, after boot or `disconnect` | same |
| 1 | connecting | Joining | Starting the AP |
| 2 | connected | Joined to the AP | AP running |
| 3 | failed | The last join failed, or the network was lost, see `fail_reason`. The device keeps trying. | The AP could not start, or stopped. The device does not retry. |

```text
          connect               joined / AP up
  idle ───────────► connecting ───────────────► connected
   ▲                    │                        │    ▲
   │ disconnect         │ join failed,     lost, │    │ joined again
   │ (from any state)   │ AP start failed  AP    │    │ (station)
   │                    ▼                stopped │    │
   └──────────────── failed ◄────────────────────┘    │
                       │                              │
                       └──────────────────────────────┘
```

In station mode `failed` means that the device is trying to join again: it
stays at `failed` while the join keeps failing, and goes to `connected` when
a join succeeds. A further failure while retrying only updates
`fail_reason`. A client that gives up runs `disconnect`.

A device reports a lost network within 5 s of the last sign of the AP, also
when the AP disappears without telling the device: then `state` goes to 3
(failed) with `fail_reason` 5 (lost), and `ipv4.state` of
[`bitcraze.network`](network.md) to 0. On a weak or disturbed link this may
happen although the AP is still there. `state` then goes back to 2
(connected) shortly after, with or without a new join, and `ipv4.state` comes
up again as after a join: a client waits for it, and reads the address again,
as it may have changed.

`fail_reason` is set before `state` goes to 3, and set back to 0 by
`connect` and when `state` goes back to 2. 5 (lost) covers every loss after
the join, whether the AP ended it or went silent. The device then tries to
join again, and a join that fails replaces 5 with its own reason, such as 1
(not_found), while `state` stays at 3. A client that has to know about the
loss itself, and not only why the device is not back yet, remembers that
`state` was 2 or that it saw the 5.

`bssid` changes only when `state` does, so a client reads it after a `state`
change. `channel`, `channel_width` and `center_freq` may also change while
connected, when the AP changes its channel or its width, without a `NOTIFY`:
a client that depends on them reads them again from time to time. `rssi`
changes all the time and is not sent with `NOTIFY` either: a client that
shows the signal reads it, about once a second.

### Signal

`rssi` is the signal of the AP joined, in dBm, as well as the device can
measure it. 0 means that no value is available, and a client shows it as
such, not as 0 dBm. `rssi` is 0:

- in AP mode, always,
- in station mode, when the device is not joined to an AP, or when it cannot
  give a value now.

A device may also always answer 0 in station mode, if it cannot measure the
signal.

The channel in use covers `center_freq` ± `channel_width` / 2. For example
channel 6 is centred on 2437 MHz when it is 20 MHz wide, and on 2427 or
2447 MHz when it is 40 MHz wide. This is the channel that the device uses for
the link. In a [scan result](#scan-result) it is the channel that the AP
announces, which may be wider: a device that only supports 20 MHz joins a
40 MHz AP on 20 MHz.

## Fail reasons

| Value | Name | Meaning |
|---|---|---|
| 0 | none | No failure since `connect`, or since the device last joined |
| 1 | not_found | Station: no AP with `ssid` was found that takes the credentials. This includes a secured network joined without a password, and an open network joined with one |
| 2 | auth | Station: authentication failed during a join, usually a wrong password |
| 3 | ap_start | AP: the AP could not start |
| 4 | other | Any other failure |
| 5 | lost | Station: the network was lost after it was joined, whatever the cause |

## Scan

`scan` starts a scan for APs. It answers `OK` once the scan has started, and
`scan_state` reports its progress:

1. If `state` is not 0 (idle), `CMD disconnect`.
2. `CMD scan`. While it answers `busy`, send it again after a short delay.
3. Wait for `scan_state` to leave 1 (scanning), from a `NOTIFY` or by polling.
4. `GET scan_count`, then `CMD scan_result` with each index from 0.

A scan works only while the link is idle, `state` 0: after boot or after
`disconnect`. In every other state, in either mode, `scan` answers
`command_rejected`: from a `connect` until `disconnect`, failed included.
A scan covers the channels of `country`. `scan` first applies the stored
`country`, so that a client can set the country and scan without a
`connect`.

`scan` answers `busy` while a scan runs, or while the radio cannot scan now.
The list of the last scan is kept until the next scan starts, so it does not
change while a client reads it. Hidden networks are listed with an empty
SSID. A device may limit the number of APs it lists.

`scan_result` answers `command_rejected` when no scan is done, and
`invalid_value` when the index is not below `scan_count`.

### Scan result

```text
ssid_len:u8       0 to 32, 0 for a hidden network
ssid              ssid_len bytes, not NUL-terminated, not necessarily UTF-8
rssi:i8           dBm
channel:u8        primary 20 MHz channel
auth:u8           0 open, 1 WEP, 2 WPA-PSK, 3 WPA2-PSK, 4 WPA/WPA2-PSK,
                  5 WPA-Enterprise, 6 WPA3-SAE, 7 WPA2-PSK/WPA3-SAE,
                  0xff unknown
bssid             6 bytes
channel_width:u8  MHz, 20 or 40, 0 unknown
center_freq:u16   MHz, centre of the whole channel, 0 unknown
```

At most 45 bytes. A client must accept, and ignore, bytes after
`center_freq`: a later minor version may add fields.

## Countries

`country` is the country the device is used in. It decides the channels the
device uses: the ones it scans, the ones it joins an AP on, and the ones its
AP may use. It is one of the codes below: two uppercase letters, ISO 3166-1
alpha-2 except `EU` and `WW`. Any other value, lowercase included, answers
`invalid_value`. A device that implements `bitcraze.wifi` 0.1 accepts every
code of the list.

`WW`, the default, stands for the whole world: the channels allowed
everywhere. `EU` stands for any member state of the European Union, which
also has a code of its own.

The device keeps the country that `connect` applied, whatever the APs
announce: it does not take the country of the AP it joins (802.11d).

Channel 14, in `JP`, is used by a station only: `ap_channel` stays within 1
to 13.

| Code | Country | Channels |
|---|---|---|
| `AT` | Austria | 1 to 13 |
| `AU` | Australia | 1 to 13 |
| `BE` | Belgium | 1 to 13 |
| `BG` | Bulgaria | 1 to 13 |
| `BR` | Brazil | 1 to 13 |
| `CA` | Canada | 1 to 11 |
| `CH` | Switzerland | 1 to 13 |
| `CN` | China | 1 to 13 |
| `CY` | Cyprus | 1 to 13 |
| `CZ` | Czechia | 1 to 13 |
| `DE` | Germany | 1 to 13 |
| `DK` | Denmark | 1 to 13 |
| `EE` | Estonia | 1 to 13 |
| `ES` | Spain | 1 to 13 |
| `EU` | European Union | 1 to 13 |
| `FI` | Finland | 1 to 13 |
| `FR` | France | 1 to 13 |
| `GB` | United Kingdom | 1 to 13 |
| `GR` | Greece | 1 to 13 |
| `HR` | Croatia | 1 to 13 |
| `HU` | Hungary | 1 to 13 |
| `IE` | Ireland | 1 to 13 |
| `IN` | India | 1 to 13 |
| `IT` | Italy | 1 to 13 |
| `JP` | Japan | 1 to 14 |
| `KR` | South Korea | 1 to 13 |
| `LT` | Lithuania | 1 to 13 |
| `LU` | Luxembourg | 1 to 13 |
| `LV` | Latvia | 1 to 13 |
| `MT` | Malta | 1 to 13 |
| `NL` | Netherlands | 1 to 13 |
| `NZ` | New Zealand | 1 to 13 |
| `PL` | Poland | 1 to 13 |
| `PT` | Portugal | 1 to 13 |
| `RO` | Romania | 1 to 13 |
| `SE` | Sweden | 1 to 13 |
| `SI` | Slovenia | 1 to 13 |
| `SK` | Slovakia | 1 to 13 |
| `TH` | Thailand | 1 to 13 |
| `TW` | Taiwan | 1 to 11 |
| `US` | United States | 1 to 11 |
| `WW` | World | 1 to 11 |

A later minor version may add codes. A client that reads a code it does not
know shows it as it is.

## Message size

An endpoint that implements `bitcraze.wifi` 0.1 at a namespace of n bytes
needs a `max_request` of at least 77 + n bytes, and a `max_response` of at
least 49 bytes, or 17 + n bytes when n is above 32, see
[Message size](index.md#message-size):

- The longest request is `SET password` with a 63-byte passphrase:
  5 + (n + 9) + 63 = 77 + n bytes.
- The longest response is the `VALUE` of `scan_result`, with 45 bytes of
  data: 49 bytes.
- The longest `NOTIFY` is the one of `fail_reason`: 4 + (n + 12) + 1 =
  17 + n bytes.

## Errors

| Error | Cause |
|---|---|
| `invalid_value` | `SET` of a value outside its range: an SSID longer than 32 bytes, a password of 1 to 7 or more than 63 bytes, or with a character outside 0x20 to 0x7e, a channel outside 1 to 13, an unknown `mode`, a `country` not in [Countries](#countries). `scan_result` with an index not below `scan_count`. |
| `command_rejected` | `connect` with settings that cannot be applied, see [connect](#connect). `scan` while `state` is not 0 (idle), in either mode. `scan_result` without a done scan. |
| `busy` | `connect` before the radio is ready after boot. `scan` while a scan runs or the radio cannot scan now. |
| `operation_not_supported` | `GET password`. `SET` on a status path. |
| `access_denied` | Any `SET` or `CMD`, `scan` and `scan_result` included, over a link other than USB. Sent by the Crazyflie. |

## Example: station, stored in the Crazyflie

Each step names the contract of its path. The client puts the path under the
namespace the endpoint mounts that contract at.

```text
bitcraze.wifi     SET  mode       u8 0
bitcraze.wifi     SET  country    string "SE"
bitcraze.wifi     SET  ssid       bytes "lab"
bitcraze.wifi     SET  password   string "secret-pw"   (stored as a secret step)
bitcraze.network  SET  ipv4.mode  u8 1                 (auto)
bitcraze.wifi     CMD  connect
```

## Example: access point with a DHCP server

```text
bitcraze.wifi     SET  mode                    u8 1
bitcraze.wifi     SET  country                 string "SE"
bitcraze.wifi     SET  ssid                    bytes "device-1a2b3c"
bitcraze.wifi     SET  password                string "secret-pw"
bitcraze.network  SET  ipv4.mode               u8 3                (server)
bitcraze.network  SET  ipv4.static_address     bytes c0 a8 04 01   (192.168.4.1)
bitcraze.network  SET  ipv4.static_prefix_len  u8 24               (255.255.255.0)
bitcraze.wifi     CMD  connect
```

The device then answers DHCP requests from the stations that join it. A
client that sets up an AP for a user should propose these values: the
`hostname` of `bitcraze.network` as `ssid`, 192.168.4.1/24, and a DHCP
server. A client that sets up a link, in either mode, should ask the user
for the country rather than keep `WW`, which leaves out channels 12 and 13
in most countries.
