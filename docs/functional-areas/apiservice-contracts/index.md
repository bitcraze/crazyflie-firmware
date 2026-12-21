---
title: API Service contracts
page_id: apiservice_contracts_index
---

A *contract* is a versioned set of paths of the
`api` service. It says which paths exist, their types, what they mean
and how they behave. An endpoint lists the contracts it implements in its
`meta` namespace, each mounted at a namespace: `GET meta.contract_count`
gives their number, and `CMD meta.contract <u8 index>` one entry:

```text
ns_len, ns, id_len, id, major, minor, flags
```

Bit 0 of `flags` marks a [trusted-write](#trusted-write) contract. The other
bits are reserved: a Target sends them as 0, and a client ignores them.

A client that asks for a contract, rather than for an endpoint and a
namespace, works with every device that implements it. The Crazyflie is the
Initiator of the API Service, so the contracts are documented here. Each
device documents how it implements them.

| Contract | Version | Trusted-write | Scope |
|---|---|---|---|
| [`wifi`](wifi.md) | 1.0 | yes | The WiFi link: station and access point, scan, link state |
| [`network`](network.md) | 1.0 | yes | The device on the network: hostname, IPv4 |
| [`storage`](../apiservice-storage.md) | 0.3 | no | API storage on the `cf:stm32` endpoint |

By convention, a contract ID of one segment, such as `wifi`, names a contract
shared by Bitcraze products, as the ones above are. A contract that belongs
to one product has the product's name as its first segment, such as
`bcCam.camera` for the WiFi Camera Deck, which the deck documents. A contract
ID may hold uppercase letters.

## Versions

A contract version is `major.minor`, each a `u8`. A client asks for
`id@major.minor`, and a contract serves that request when:

- it has the same ID and the same major, and
- for a major of 1 or more, its minor is at least the one asked for, or
- for a major of 0, its minor is exactly the one asked for.

A minor bump of a major ≥ 1 only adds: new paths, new values of an enum
that clients must already tolerate, new optional behaviour. Anything else
(renaming or removing a path, changing a type, a range or a meaning) is a
major bump. A major of 0 is a contract in development: any change can break
it, so each minor only matches itself.

This is the version rule of the `api` protocol specification,
`docs/protocol/common/apiservice.md` in the camera-deck-firmware repository,
repeated here.

## Namespaces and paths

A contract does not name a namespace: the endpoint chooses where it mounts
the contract, and a client takes the namespace from the endpoint's
`meta.contract` entries. The paths of a contract are written relative
to that namespace: on an endpoint that mounts `wifi` at `net0`, the
contract's `ssid` is the path `net0.ssid`.

A contract that refers to a path of another contract names that contract:
`ipv4.state` of `network`.

## Trusted-write

A contract that decides how a device reaches a network must not be changed
by anyone within radio range. Such a contract is *trusted-write*: the
Crazyflie accepts a `SET` or a `CMD` on its paths only when it comes over a
trusted link, and answers the others with `ERROR access_denied` itself. The
refused request never reaches the device.

- Protection covers the whole contract: every `SET` and `CMD` under the
  namespace the endpoint mounts it at, the first segment of the path. A
  contract that needs some changes to stay open over an untrusted link is not
  trusted-write.
- `GET` is allowed over any link.
- USB is the only trusted link. The Crazyradio, BLE and CPX are not.
- In [API storage](../apiservice-storage.md), writing a script that holds a
  `SET` or `CMD` of a trusted-write contract needs a trusted link. Replaying
  the stored scripts, running, reading and deleting a script, and writing a
  script without such steps, are allowed over any link. A stored script
  therefore only holds protected steps that were written over a trusted
  link.

Each contract says in its header table whether it is trusted-write. The
endpoint declares it for each contract it implements, with bit 0 of the
`flags` of its `meta.contract` entry, and the Crazyflie applies the rule
by namespace. A device without that declaration, such as one whose
contracts do not fit the Crazyflie's list, is refused as incompatible rather
than served unprotected. See
[CRTP API Service](../crtp/crtp_apiservice.md#trusted-links-and-protected-contracts)
for how the Crazyflie applies it.

## Message size

An API Service message has no length field and is never split: it fits in
one message of the link. An endpoint has a limit for each direction, which
the Crazyflie reports as `max_request` and `max_response` (see
[CRTP API Service](../crtp/crtp_apiservice.md), `GET_STATUS`).

Each contract states the smallest `max_request` and `max_response` that an
endpoint needs to implement it: the size of its longest request, and of its
longest response or `NOTIFY`. A message that carries a path carries the full
path, namespace included, so these sizes depend on the namespace the endpoint
chooses. A contract gives them in terms of *n*, the length in bytes of that
namespace: a path `p` of the contract takes n + 1 + the length of `p` bytes
in a message, the 1 being the dot. An endpoint that implements the contract
supports at least these sizes for the namespace it mounts it at.

The sizes follow from the `api` message layout:

```text
GET     3 + full path
SET     5 + full path + value data
CMD     3 + full path, plus 2 + argument data with an argument
OK      2
VALUE   4 + value data
NOTIFY  4 + full path + value data
```

`ERROR` is not counted: it is 4 bytes and the detail, which may be empty.

## Conventions

These apply to every contract in this folder unless it says otherwise.

**Kinds of path.** A contract has three kinds of path:

- *Settings* are read with `GET` and written with `SET`. Some are write-only,
  such as passwords.
- *Status* paths are read with `GET`, and many are also sent with `NOTIFY`
  when they change. They report what is running.
- *Commands* are run with `CMD`.

**Staged settings.** A `SET` on a setting stores the value and checks it
alone: a value out of range answers `invalid_value` and is not stored. It does
not change what is running. A contract names the command that applies its
settings, all together, and checks that they make sense together; an
inconsistent set answers `command_rejected` and changes nothing. A `GET` on a
setting returns the stored value, which is not necessarily the one running;
the status paths report what runs.

**Defaults.** The Default column of a contract's paths gives the value a
setting has after boot, where a client relies on it. `-` marks the others,
and the status paths and commands. A setting marked `-` starts at zero: 0,
empty, or 0.0.0.0, which means none.

**No persistence in the target.** A target starts with the default settings
of the contract after every boot. Settings that must survive a reboot are
kept by the Crazyflie in [API storage](../apiservice-storage.md) and replayed
to the target when it comes up. A stored script must therefore only hold
steps that are safe to repeat. A script can target the contract itself, such
as `bcCam.camera 1.0`, rather than one endpoint: it is then replayed under
the namespace the endpoint mounts it at, either to the one endpoint that
serves the contract, such as a deck's Wi-Fi, or to every endpoint that does,
such as two LED decks.

**Values.**

- Integers are little endian, as everywhere in `api`.
- An IPv4 address is `bytes` of length 4, in network byte order, the order of
  the dotted notation: 192.168.1.5 is `c0 a8 01 05`. `0.0.0.0` means none.
- A MAC address or BSSID is `bytes` of length 6, in transmission order.
- An SSID is `bytes`, since it is not guaranteed to be UTF-8.
- An enum is a `u8`. A client must accept values it does not know, and show
  them as unknown.

**Errors.** The contracts use the `api` error codes this way:

| Error | Meaning in a contract |
|---|---|
| `invalid_value` | A value is outside its range or malformed. Nothing is stored. |
| `command_rejected` | The request is valid, but not now or not with the other settings, for example applying settings that conflict. |
| `busy` | Transient: the same request, sent again unchanged, will succeed. Clients and API storage retry it. |
| `operation_not_supported` | `GET` on a write-only setting, or `SET` on a status path. |
| `access_denied` | A `SET` or `CMD` of a trusted-write contract over an untrusted link. Sent by the Crazyflie, not by the target. |
| `internal_error` | A fault in the target. |

The `ERROR` detail is a short English text for people. Each device words its
own details, and contracts do not fix them: a client acts on the error code.

{% sub_page_menu %}
