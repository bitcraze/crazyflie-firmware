---
title: bitcraze.network contract
page_id: apiservice_contract_network
---

> **Status: Draft, version 0.1.** Paths and values may still change. See
> [API Service contracts](index.md) for the conventions and the version rule.

`bitcraze.network` is the device on an IP network: its name and its IPv4
configuration. It does not depend on the link that carries the network. The
link has its own contract, such as [`bitcraze.wifi`](wifi.md), and the link
brings the network up and down. Services that use the network, such as a
video stream, are not part of it.

| | |
|---|---|
| Contract ID | `bitcraze.network` |
| Version | 0.1 |
| Trusted-write | Yes: `SET` and `CMD` only over USB, see [Trusted-write](index.md#trusted-write) |

Paths below are relative to the namespace the endpoint mounts the contract
at, see [Namespaces and paths](index.md#namespaces-and-paths).

IPv6 is not part of 0.1. It is planned as `ipv6.*` paths in a later minor
version, next to `ipv4.*`. IPv4 can be disabled so that a device can then run
IPv6 only.

## Paths

| Path | Op | Type | Default | Meaning |
|---|---|---|---|---|
| `hostname` | GET SET | `string` 0 to 63 | the device's own | Name of the device on the network, see [Hostname](#hostname) |
| `ipv4.mode` | GET SET | `u8` | 1, auto | 0 disabled, 1 auto, 2 static, 3 server, see [IPv4 modes](#ipv4-modes) |
| `ipv4.static_address` | GET SET | `bytes` 4 | - | Address in static and server modes |
| `ipv4.static_prefix_len` | GET SET | `u8` 0 to 30 | - | Prefix length of the subnet in static and server modes, 24 for 255.255.255.0. 0 for none. |
| `ipv4.static_gateway` | GET SET | `bytes` 4 | - | Gateway in static and server modes. 0.0.0.0 for none. |
| `ipv4.static_dns` | GET SET | `bytes` 4 | - | DNS server in static and server modes. 0.0.0.0 for none. |
| `ipv4.dhcp_first` | GET SET | `bytes` 4 | - | Server mode: first address handed out. 0.0.0.0 lets the device choose. |
| `ipv4.dhcp_count` | GET SET | `u8` | - | Server mode: number of addresses handed out. 0 lets the device choose. |
| `ipv4.state` | GET NOTIFY | `u8` | - | 0 down, 1 configuring, 2 up |
| `ipv4.address` | GET | `bytes` 4 | - | Address in use. 0.0.0.0 unless `ipv4.state` is up. |
| `ipv4.prefix_len` | GET | `u8` | - | Prefix length in use. 0 unless `ipv4.state` is up. |
| `ipv4.gateway` | GET | `bytes` 4 | - | Gateway in use. 0.0.0.0 for none, and unless `ipv4.state` is up. |
| `ipv4.dns` | GET | `bytes` 4 | - | DNS server in use. In auto mode, the first one of the lease. 0.0.0.0 for none, and unless `ipv4.state` is up. |

All settings are staged: a `SET` stores them and checks each value alone, and
the link's start command, `connect` of `bitcraze.wifi` for WiFi, applies them
all and checks them together. A `GET` on a setting returns the stored value.
The status paths, `ipv4.state` and the addresses in use, report what runs.

## Hostname

The hostname names the device on the network. A device uses it wherever it
gives its name:

- as the DHCP client's host name (option 12) in auto mode,
- as its mDNS name, `<hostname>.local`, when it answers mDNS.

A hostname is 1 to 63 bytes of ASCII letters, digits and hyphens, and does
not start or end with a hyphen: one DNS label. Case does not matter on the
network. A `SET` of the empty string restores the device default, which
`GET` then returns. Any other value outside these rules answers
`invalid_value`.

Each device has its own default, unique enough to tell two devices apart on
one network: for example a product prefix and the last 3 bytes of the MAC
address in lower-case hex, such as `device-1a2b3c`.

## IPv4 modes

| Value | Name | Address from | DHCP server |
|---|---|---|---|
| 0 | disabled | No IPv4 | no |
| 1 | auto | DHCP client | no |
| 2 | static | `ipv4.static_*` | no |
| 3 | server | `ipv4.static_*` | yes, for the stations on the link |

**Auto.** The device asks for an address with DHCP when the link is up, and
asks again until it gets one: `ipv4.state` stays 1 (configuring) meanwhile. A
client decides how long it waits. The `ipv4.static_*` settings are ignored.
The address, prefix length, gateway and DNS server in use come from the
lease. When the lease lists several DNS servers, `ipv4.dns` reports the first
one.

**Static.** The device uses `ipv4.static_address` and
`ipv4.static_prefix_len`, and `ipv4.static_gateway` and `ipv4.static_dns` when
they are not 0.0.0.0. `ipv4.state` is 2 (up) as soon as the link is.

**Server.** As static, and the device also hands out addresses with DHCP to
the other devices on the link, such as the stations joined to its WiFi AP. A
lease gives:

- an address from `ipv4.dhcp_first`, `ipv4.dhcp_count` addresses in a row,
- the device's subnet mask, from its prefix length,
- `ipv4.static_gateway` as router and `ipv4.static_dns` as DNS server, when
  they are not 0.0.0.0. Without them, the clients get no route and no DNS
  server, which is right for a network with only the device on it.

When `ipv4.dhcp_first` is 0.0.0.0 the device starts the pool at the address
after its own, or at the first address of the subnet when its own is the
last one; when `ipv4.dhcp_count` is 0 it chooses the size, within the
subnet.

**Disabled.** The device has no IPv4 address. `ipv4.state` stays 0.

### Valid static settings

In static and server modes, applying the settings answers
`command_rejected` unless:

- `ipv4.static_prefix_len` is not 0,
- `ipv4.static_address` is a unicast address and is not the network or
  broadcast address of its subnet,
- `ipv4.static_gateway` is 0.0.0.0, or a unicast address in that subnet that
  is not its network or broadcast address, nor the device's own address,
- `ipv4.static_dns` is 0.0.0.0 or a unicast address.

A unicast address is not in 0.0.0.0/8, 127.0.0.0/8 (loopback), 224.0.0.0/4
(multicast) or 240.0.0.0/4 (reserved, with 255.255.255.255).

In server mode also:

- the pool, from `ipv4.dhcp_first` for `ipv4.dhcp_count` addresses, is inside
  the subnet and does not hold the device's own address, the network address,
  the broadcast address, the gateway or the DNS server.

## IPv4 state

| Value | Name | Meaning |
|---|---|---|
| 0 | down | The link is down, or IPv4 is disabled |
| 1 | configuring | Auto mode: waiting for a DHCP lease |
| 2 | up | The device has an address. `ipv4.address` and the others are valid. |

`ipv4.state` is sent with `NOTIFY` when it changes. In auto mode it goes from
2 back to 1 when the lease is lost, and to 0 when the link goes down.

## Combining with bitcraze.wifi

On a WiFi device, `connect` of `bitcraze.wifi` applies the settings of both
contracts. It
answers `command_rejected`, and changes nothing, when they do not fit
together:

| `mode` of `bitcraze.wifi` | `ipv4.mode` allowed |
|---|---|
| 0 station | auto, static, server, disabled |
| 1 AP | static, server, disabled |

- Auto needs a DHCP server on the network, which an AP is not.
- A device may refuse server mode on a link where it would compete with
  another DHCP server.
- A device without IPv6 refuses `ipv4.mode` disabled, since it would have no
  address at all.

## Message size

An endpoint that implements `bitcraze.network` 0.1 at a namespace of n bytes
needs a `max_request` of at least 77 + n bytes, and a `max_response` of at
least 67 bytes, or 16 + n bytes when n is above 51, see
[Message size](index.md#message-size):

- The longest request is `SET hostname` with 63 bytes:
  5 + (n + 9) + 63 = 77 + n bytes.
- The longest response is the `VALUE` of `GET hostname`, with 63 bytes of
  data: 67 bytes.
- The only `NOTIFY` is the one of `ipv4.state`: 4 + (n + 11) + 1 = 16 + n
  bytes.

## Errors

| Error | Cause |
|---|---|
| `invalid_value` | `SET` of a value outside its range: a hostname that is not one DNS label, an unknown `ipv4.mode`, an address that is not 4 bytes, a prefix length above 30. |
| `command_rejected` | From the link's start command: settings that are not [valid together](#valid-static-settings), or that do not fit the link, see [Combining with bitcraze.wifi](#combining-with-bitcrazewifi). |
| `operation_not_supported` | `SET` on a status path. |
| `access_denied` | Any `SET` over a link other than USB. Sent by the Crazyflie. |
