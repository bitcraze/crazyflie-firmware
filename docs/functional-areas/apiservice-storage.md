---
title: API storage
page_id: apiservice_storage
---

API storage keeps scripts of `api` requests in the Crazyflie's
persistent storage and sends them to an endpoint each time it comes up. A
client uses it to make settings stick: for example, a script for the Camera
Deck (`deck:bcCam`) that sets its exposure is sent every time the deck's link
comes up, after every boot, without a client connected.

The store is served by the Crazyflie's own [API Service](crtp/crtp_apiservice.md)
endpoint, `cf:stm32`, under the `storage` contract, version
0.3, mounted at the namespace `storage`. A client reaches it like any other
endpoint, through the CRTP port 10 tunnel.

This version has some limits:

- A script targets one endpoint, by its path, or a contract, by its ID and
  version, on the one endpoint that serves it or on every endpoint that
  does, see [script_id](#script_id).
- Only writing a step under a trusted-write contract needs a trusted link
  (USB), see [Trusted links](#trusted-links). Over any link, a client can
  read, delete and run scripts, and write scripts whose steps are all
  unprotected.
- A step flagged secret is masked when read back: its content is hidden,
  not its length. `storage.free` and the `storage full` refusal count the
  bytes really stored, so with the masked size they tell the total length
  of a script's secret values, see [Steps](#steps).
- A step flagged secret is stored in clear in the EEPROM. A deleted or
  rewritten script, secrets included, also stays in the EEPROM bytes until
  the persistent storage reuses that space. These bytes are not readable
  over CRTP: the EEPROM memory
  ([`MEM_TYPE_EEPROM`](memory-subsystem/MEM_TYPE_EEPROM.md)) exposes only
  the config block. Physical access to the EEPROM is out of scope.
- The persistent storage is not power-safe yet: a power cut while a script
  is written can lose it, see [Power cuts](#power-cuts).

## The cf:stm32 endpoint

`cf:stm32` is an endpoint served by the STM32 firmware itself. It is always
ready, and takes requests and returns responses of up to 256 bytes. It serves:

- `GET meta.contract_count`: the number of contracts it implements, as
  `u8`. With API storage: 1.
- `CMD meta.contract <u8 index>`: one contract, as `bytes`:
  `ns_len, ns, id_len, id, major, minor, flags`. An index past the count
  answers `invalid_value`. With API storage, index 0:

  ```text
  07 "storage" 07 "storage" 00 03 00
  ```

  `storage` is not trusted-write (`flags` 0), so camera settings
  can be stored over the Crazyradio.
- the `storage.*` paths below.

Any other path answers `unknown_path`. A path is either a state, read with
`GET`, or a command, run with `CMD`. `GET` or `SET` on a command, and `CMD` on
a state, answer `unknown_path`. `SET` on a read-only state answers
`operation_not_supported`.

Requests to `cf:stm32` are answered one at a time by the firmware's local
API Service task, which also runs the replays. A `storage.run` is answered
when the run ends, after the steps' own responses. A run, a `storage.run` or
a [replay](#replay), holds the following requests until it ends, its
[busy retries](#busy-steps) included: up to about 3 s for each step. The
endpoint holds two requests; more answer `ENOBUFS` in the tunnel.

## Trusted links

Rule: **writing a step under a trusted-write namespace needs a trusted link.
Everything else is open over any link.** Trusted links and trusted-write
contracts are described in the
[API Service](crtp/crtp_apiservice.md#trusted-links-and-protected-contracts):
only USB is trusted, and the Camera Deck's `wifi` is trusted-write.

- `storage.write` and `storage.write_chunk` check each step against the
  contract the target mounts at the step's namespace, the path up to its
  first `.`. Every step of a contract target is under that contract, as
  each endpoint that serves it declares it. When the request did not come
  over a trusted link and a step is under a trusted-write contract, the
  whole request answers
  `access_denied` (`0x0a`) and nothing is stored. A refused chunk ends its
  write session, as any refused chunk does.
- The target is online when steps are written, so its contracts are known.
  If it does not know them at that moment, an untrusted write answers
  `command_rejected` (`target not online`).
- Open over any link: deleting a script, overwriting it with steps that are
  all unprotected, `storage.run`, and reading (secret values stay masked).
- Replays and `storage.run` send their steps as trusted: under this rule,
  every protected step in the store was written over a trusted link.

Known, accepted limitation: a radio client can delete the Wi-Fi script, or
overwrite it with unprotected steps. After the next boot, the deck then no
longer joins its network. This is a denial of service, not a change of
credentials.

## Encodings

All integers are little endian.

### script_id

A script is named by its `script_id`, which says how long it is:

```text
Endpoint target:                  [0x00, path_len, path, name_len, name]
Contract target, one endpoint:    [0x01, id_len, contract_id, major, minor, name_len, name]
Contract target, every endpoint:  [0x02, id_len, contract_id, major, minor, name_len, name]
```

The first byte is the target type. Another type is refused
(`unknown target type`).

- `path` is the endpoint path, 1 to 27 printable ASCII bytes (0x20 to 0x7e),
  such as `deck:bcCam`. The endpoint must be online when a script with
  steps is written; a delete does not need it, see
  [storage.write](#storagewrite).
- `contract_id` is the contract's ID, 1 to 24 printable ASCII bytes, such as
  `bcCam.camera`, and `major`, `minor` its version, one byte each. An
  endpoint serves the script when it declares that contract at a version
  that serves the request, see
  [Versions](apiservice-contracts/index.md#versions): the same major and at
  least that minor, or exactly that minor for a major of 0. A script for
  `bcCam.camera 1.0` goes to a deck with `bcCam.camera 1.2`, not to one with
  `bcCam.camera 2.0`, and a script for `foo 0.1` not to one with `foo 0.2`. The steps' paths are relative to the contract: at run
  time, the namespace the endpoint mounts the contract at and a `.` go
  before each path, see [Steps](#steps). A contract target never reaches
  `cf:stm32`.
- The target type says which of the endpoints that serve the contract get
  the script:
  - **one endpoint** (`0x01`): the script is for a single endpoint, such as
    a deck's Wi-Fi settings, which must not go to two decks. It runs only
    while one ready endpoint serves the contract. While several do, it is
    not written (`target ambiguous`) and not run: its steps get `ENOTUNIQ`.
    See [Replay](#replay) for a second deck that comes up later.
  - **every endpoint** (`0x02`): the script is for each endpoint that serves
    the contract, such as the same settings for an LED deck on top and one
    below. It runs on each of them, and must fit and be allowed on each.

  To target one deck among several that serve a contract, use an endpoint
  target, by the deck's path.
- `name` is 0 to 40 bytes of `[a-z0-9_.]`. The empty name is the endpoint's
  default script. A client that stores a single setting may name its one-step
  script with the setting's path, such as `camera.exposure`; a path outside
  these rules cannot be used as a name.

Default script of `deck:bcCam`:

```text
00 0a 64 65 63 6b 3a 62 63 43 61 6d 00
```

Script `my_settings` of `deck:bcCam`:

```text
00 0a 64 65 63 6b 3a 62 63 43 61 6d 0b 6d 79 5f 73 65 74 74 69 6e 67 73
```

Default script of `bcCam.camera 1.0`, for one endpoint:

```text
01 0c 62 63 43 61 6d 2e 63 61 6d 65 72 61 01 00 00
```

The same contract, for every endpoint:

```text
02 0c 62 63 43 61 6d 2e 63 61 6d 65 72 61 01 00 00
```

The target type is part of the script_id: these are two scripts, and
changing a script's type means writing the new one and deleting the old.

A script for a contract keeps working when the deck moves to another
endpoint path, or when another deck that serves the same contract replaces
it. A script for an endpoint can also hold steps of several contracts of
that endpoint.

### Steps

A script is one or more steps, one after the other:

```text
[len, kind, flags, path_len, path, value TLV?]
```

- `len` counts the bytes after itself.
- From `kind` on, a step is an API Service request whose `request_id` byte holds
  the step flags. `kind` is `SET` (0x02), with exactly one value, or `CMD`
  (0x03), with zero or one value. `path` is at least one byte of printable
  ASCII (0x20 to 0x7e), as it is printed on the console. A value is a TLV
  `type, len, data` that ends exactly with the step.
- The store only checks the framing of a value: a known fixed-size type
  (`null`, `bool`, the integers) must have its length, and any other type,
  known or not, is kept as opaque bytes. The endpoint validates the values
  when the script runs.
- `flags` bit 0 is secret; the other bits must be 0.

Step `SET camera.auto_exposure = false`:

```text
1a 02 00 14 "camera.auto_exposure" 01 01 00
```

Step `SET camera.exposure = u32 10000` (10 ms, in microseconds):

```text
18 02 00 0f "camera.exposure" 14 04 10 27 00 00
```

At run time the store copies the step's request, puts 0 in its `request_id`
byte and submits it to the endpoint through the router, like any originator.
The router puts its own ID there. For a contract target, the copy has the
namespace and a `.` before its path, and `path_len` counts them: the step
`SET auto_exposure = false` of a `bcCam.camera` script goes to the Camera
Deck as `SET camera.auto_exposure = false`. `storage.read` returns the steps
as written, without the namespace.

Step `SET auto_exposure = false`, for a `bcCam.camera` script:

```text
13 02 00 0d "auto_exposure" 01 01 00
```

A script's `crc` and `size` are the CRC-32 (IEEE, as `zlib.crc32` and the
[console catalog](crtp/crtp_console.md)) and the length of its steps **as
`storage.read` returns them**: with every secret value replaced by a null TLV
`00 00`. A CRC of the stored bytes would tell a short secret, as CRC-32 is
linear. A client can check `storage.read`'s answer against its `crc`, and
compare it with the masked form of its own copy to skip a write.

Masking hides the content of secret values, not their length:
`storage.free` and the `storage full` refusal count the bytes really
stored, so comparing them with the masked size tells the total length of
a script's secret values. This is a known limitation of this version.

### Results

The results of a script's last run are a group:

```text
[script_id, count, count × record]
record: [step, endpoint_id, status, api_error]
```

- `step` is the step index, from 0.
- `endpoint_id` is the endpoint's catalog ID, or `0xff` when no endpoint has
  the script's path, or for a contract target when no endpoint serves its
  contract now, or, for one endpoint, when several do.
- `status` is 0 when the step was answered, otherwise a
  [firmware error number](crtp/crtp_error_numbers.md): `ENOTCONN` (128) when
  the endpoint is not ready, `ENOENT` (2) when it does not exist, `ENOTUNIQ`
  (80) when several endpoints serve the contract of a script for one
  endpoint, `ETIMEDOUT`
  (116) when it did not answer, `ECANCELED` (140) when the step was skipped,
  `EBUSY` (16) while an earlier step that timed out is still held by its
  endpoint (see [Replay](#replay)), or another error from the router or the
  endpoint's link.
- `api_error` is 0 when the response was `OK` or `VALUE`, otherwise the code
  of its `ERROR`.

A step fails when its `status` or its `api_error` is not 0. A failed step
stops its script: the following steps are not sent and get `ECANCELED`.
Other scripts still run.
A step answered `busy` is first retried for a while, see
[Busy steps](#busy-steps); its record holds its last answer.

## Paths

| Path | Op | Argument | Answer |
|---|---|---|---|
| `storage.free` | GET | | `u16`: bytes left in the storage budget |
| `storage.max_script` | GET | | `u16`: largest steps size of one script |
| `storage.max_steps` | GET | | `u8`: most steps in one script |
| `storage.count` | GET | | `u8`: number of stored scripts |
| `storage.list` | CMD | `u8` first | `bytes`: records `[script_id, crc u32, size u16]` |
| `storage.read` | CMD | `bytes` `[script_id]` or `[script_id, first u8]` | `bytes`: `[crc u32, steps]` |
| `storage.write` | CMD | `bytes` `[script_id, steps]` | `OK` |
| `storage.write_begin` | CMD | `bytes` `[script_id, size u16]` | `u8`: session |
| `storage.write_chunk` | CMD | `bytes` `[session u8, offset u16, steps]` | `OK` |
| `storage.write_commit` | CMD | `bytes` `[session u8, crc u32]` | `OK` |
| `storage.write_abort` | CMD | `u8` session | `OK` |
| `storage.run` | CMD | `bytes` script_id, or none | `bytes`: results groups |
| `storage.results` | CMD | `bytes` script_id | `bytes`: one results group |

`storage.write` writes a script in one request, and deletes scripts. A
script that does not fit one request is written in a
[write session](#write-sessions), `storage.write_begin` to
`storage.write_commit`, and read in pages with `storage.read`.

### storage.list

Lists the scripts in replay order (see [Replay](#replay)), from index
`first`: as many whole records as fit in the response. `size` is the steps
size, as `storage.read` returns the steps. The answer is empty when `first` is at or past `storage.count`, so a
client lists everything by asking again from the next index until it gets an
empty answer. Without an argument, the list starts at 0.

### storage.read

Answers the script's `crc` and its steps. A secret step comes back with its
value replaced by a null TLV `00 00`, and its `len` fixed to match; a secret
`CMD` step without value comes back as is. The `crc` is always that of the
whole script as returned, the same as in `storage.list`.

- With `first`, the answer holds as many whole steps as fit, from the step
  with index `first`, counted from 0. It holds none when `first` is at or
  past the step count. A client reads a script by asking again from the
  next step index until an answer has no steps, then checks the steps it
  got against `crc`. Every step fits an answer. A `crc` that changes
  between answers means the script was rewritten in between.
- Without `first`, the answer holds the whole script. A script whose
  returned steps take more than 248 bytes does not fit one answer, and
  answers `command_rejected` (`script too large for one read`).

Pages count steps, not bytes, because masking changes the size of the
steps.

An unknown script answers a `crc` of 0 and no steps, and a script that
cannot be read back from the persistent storage answers `internal_error`.

### storage.write

Replaces the script with the given steps, or adds it. A write without steps
deletes the script, and answers `OK` also when there was none. The new
script has no results until it runs.

A script with steps can only be written while its target is online: the
endpoint is in the catalog and ready, as `GET_STATUS` reports it. A contract
target is online when a ready endpoint serves its contract at a matching
version, see [script_id](#script_id). Otherwise the write answers
`command_rejected` (`target not online`) and changes nothing. Settings such
as the Camera Deck's Wi-Fi therefore cannot be changed for a deck that is
not there. A contract target for one endpoint must also have only one: while
several ready endpoints serve the contract, the write answers
`command_rejected` (`target ambiguous`) and changes nothing. A malformed
write still answers `invalid_value`, online or not.

A delete does not need the target: it is accepted whether the endpoint is
ready, not ready or not in the catalog at all, so the scripts of a deck that
was removed can be removed too, and so can a script that makes its deck
crash each time it is replayed. A delete sends nothing to the endpoint. It
waits for a run in progress to end, as every request does, and a script
deleted before its endpoint comes up is not replayed. Reading, listing and
running scripts do not need the target online either.

Each step's request, its bytes after `len`, must also fit the target
endpoint's own `max_request`, as `GET_STATUS` reports it: the Camera Deck
takes 85 bytes. For a contract target, the namespace and its `.` count too,
and a target for every endpoint must fit each of them. A larger step could
never be sent, so the write answers `invalid_value` (`step too large for
target`) and changes nothing.

The script must have at most `storage.max_steps` steps, otherwise the write
answers `invalid_value` (`too many steps`).

The whole `storage.write` request must fit the 256-byte messages of
`cf:stm32` and of the CRTP bridge, whose `max_message` is at least 256 bytes
in a firmware with API storage: 18 bytes of `CMD` overhead (kind,
request_id, the path `storage.write` with its length, the value's type and
length), the script_id, then the steps. A larger script is written in a
[write session](#write-sessions).

A replace keeps the old script until the new one is stored whole: when it
fails, the old script stays.

While a [write session](#write-sessions) writes a script, a `storage.write`
or a delete of that script answers `busy`: sent again once the session has
ended, it succeeds. A write or delete of another script is not affected.

A step under a trusted-write contract of the target can only be written over
a trusted link, see [Trusted links](#trusted-links).

## Write sessions

A write session writes a script in chunks: `storage.write_begin`, one or
more `storage.write_chunk`, then `storage.write_commit`. The script the
session replaces, if any, stays stored and in use, by replays and by
`storage.run`, until the commit replaces it. A session that does not
commit leaves it untouched. The commit does not run the new script, and
the new script has no results until it runs.

There is at most one write session in the store. No other request ends it:
while it is open, another `storage.write_begin`, and a `storage.write` or
a delete of the script it writes, answer `busy`, and succeed when sent
again once it has ended. It ends only:

| Event | Effect |
|---|---|
| `storage.write_commit` | The script is replaced, or not, by its answer. The session ends whatever the answer. |
| `storage.write_abort` | The session is aborted. |
| An error answer to one of its chunks | The session is aborted. |
| No request for the session for `APISERVICE_STORAGE_WRITE_TIMEOUT_MS` (10 s) | The session is aborted. Time the store spends running scripts does not count. A client that disconnects is covered by this. |
| A reformat of the persistent storage, a reboot | The session is gone. |

An aborted session keeps nothing of what it wrote. A request with a
session token that is not the open session's answers `command_rejected`
(`no write session`), and does not end the open session. Neither does a
request with the wrong value type, which answers
`unsupported_value_type`.

The target endpoint does not have to stay online for the chunks: the commit
checks it.

### storage.write_begin

`[script_id, size u16]`: opens a session for a script of `size` bytes of
steps, secret values in clear, and answers its session token. The token is
never 0, and changes at every begin. The checks run in this order, and the
first failure answers:

1. a malformed script_id or argument, or a script for `cf:stm32`:
   `invalid_value`;
2. a `size` of 0: `invalid_value` (`no steps`); deletes use
   `storage.write`;
3. a `size` over `storage.max_script`: `invalid_value` (`script too large`);
4. a target that is not online: `command_rejected` (`target not online`),
   or a contract target for one endpoint that several serve:
   `command_rejected` (`target ambiguous`);
5. a write session is open: `busy`;
6. no script slot left, or a script of this size does not fit the budget:
   `command_rejected` (`storage full`), see [Budget](#budget);
7. the persistent storage has no room for the script: `command_rejected`
   (`not enough room in persistent storage`);
8. the persistent storage fails to write: `internal_error`.

### storage.write_chunk

`[session u8, offset u16, steps]`: `offset` is the number of step bytes the
session received so far, and `steps` is one or more whole steps. A chunk
request has 27 bytes of overhead, so it carries at most 229 bytes of
steps. Each step is checked when its chunk arrives, as in
`storage.write`, and the step count against `storage.max_steps`. Errors:
`invalid_value` with `chunk out of order`, `chunk past the declared
size`, `truncated step`, the step errors of `storage.write`,
`too many steps` or `step too large for target`; `access_denied` for a
protected step over an untrusted link, see [Trusted links](#trusted-links);
`command_rejected` (`target not online`) when the targets are no longer the
ones `storage.write_begin` found, such as another endpoint that now serves
the contract, or one that mounts it at another namespace, or
`command_rejected` (`target ambiguous`) when the change is a second endpoint
serving the contract of a script for one endpoint;
`internal_error` when the persistent storage fails to write. Each chunk is
checked against the targets, as `storage.write` checks its steps.

### storage.write_commit

`[session u8, crc u32]`: `crc` is the CRC-32 of the steps as sent, secret
values in clear, all the chunks put together. It goes from the client to the
Crazyflie only. The commit answers `invalid_value` (`script incomplete`)
when fewer than `size` bytes arrived, `invalid_value` (`crc mismatch`),
`command_rejected` (`target ambiguous`), or `command_rejected` (`target not
online`), also when the targets are no longer the ones `storage.write_begin`
found, such as a contract now served by another endpoint or mounted at
another namespace; the old script is then kept. An
`internal_error` means the persistent storage failed a write during the
commit. The commit turns the old script into a hole, then makes the new one
live: when the first write fails, the old script is kept; when the second
one fails, both are gone. `storage.read` or `storage.list` tell which.

### storage.write_abort

`u8` session: ends that session and drops what it wrote. A token that is
not the open session's answers `OK` and does nothing.

### storage.run

Runs one script now, whatever the state of its endpoint, and answers its
results group when it ends; an unknown script answers a group with a count of
0. Without an argument (or with a null value), runs every script in replay
order, then answers their groups in that order, as many whole groups as fit
in the response. `storage.results` has the ones left out.

### storage.results

Answers the results group of the script's last run since boot. The count is 0
when the script never ran or is unknown.

## Errors

| Error | Cause |
|---|---|
| `invalid_value` | Malformed script_id, steps or argument, a path or contract ID that is not printable ASCII, a script for `cf:stm32` itself, steps larger than `storage.max_script` (`script too large`), more steps than `storage.max_steps` (`too many steps`), a step larger than the target's `max_request` (`step too large for target`), or a chunk or commit that does not match its session, see [Write sessions](#write-sessions). |
| `unsupported_value_type` | Wrong argument type, such as a `u8` where `bytes` is expected. |
| `command_rejected` | `target not online`: a write with steps, a `storage.write_begin` or a `storage.write_commit` while the target endpoint is absent or not ready, or no ready endpoint serves the target contract at a matching version (a delete is accepted), or the targets changed during a write session. `target ambiguous`: the same, for a contract target for one endpoint while several ready endpoints serve the contract. `storage full`: no script slot left, or the script does not fit the budget. `not enough room in persistent storage`: the budget has room, but the persistent storage, shared with the parameters and the Lighthouse system, has not. `no write session`: the session token is not the open session's. `script too large for one read`: a `storage.read` without `first` of a script that needs pages. |
| `access_denied` | A `storage.write` or `storage.write_chunk` with a step under a trusted-write contract of the target, from a link that is not trusted, see [Trusted links](#trusted-links). |
| `busy` | A write session is open: another `storage.write_begin`, or a `storage.write` or delete of the script it writes. Send the same request again once the session has ended. |
| `internal_error` | The persistent storage failed to write, or to read a script back. A failed write keeps the old script, except a commit that fails after removing it, see [storage.write_commit](#storagewrite_commit). |

The `ERROR` detail is a short English text for people, not for programs, with five
exceptions: the `command_rejected` details `target not online`, `target
ambiguous`, `storage full`, `not enough room in persistent storage` and `no
write session` are stable, so a client can tell these cases apart.

## Limits

Two kinds of limits apply. The configuration and validation limits are this
firmware's choice and may be raised later, so a client must decode longer
values, in a `storage.list` or `storage.results` answer for example, without
failing. The wire limits come from the encodings and do not change within
this contract version.

| Limit | Value | Kind |
|---|---|---|
| Target path length | 1 to 27 bytes | configuration and validation |
| Target contract ID length | 1 to 24 bytes | configuration and validation |
| Namespace of a contract target | 1 to 24 bytes, as the endpoint mounts it | configuration and validation |
| Script name length | 0 to 40 bytes of `[a-z0-9_.]` | configuration and validation |
| Steps size of one script | `storage.max_script`, 1024 bytes by default | configuration and validation |
| Steps of one script | `storage.max_steps`, 40 by default | configuration and validation |
| API Service message | 256 bytes on `cf:stm32`; the CRTP bridge's `max_message` is 256 bytes or more | configuration and validation |
| One step's request | the target endpoint's `max_request` | configuration and validation |
| Budget | `storage.free` and `APISERVICE_STORAGE_BYTES`, 2048 bytes by default | configuration and validation |
| Number of scripts | `APISERVICE_STORAGE_MAX_SCRIPTS`, 8 by default | configuration and validation |
| One step | 229 bytes with its `len` in a write session, the room of a `storage.write_chunk`; a `storage.write` is bounded by the message | wire |
| One value | 255 bytes of data (`u8` length of the `api` TLV) | wire |
| Steps of one script | 255 (`u8` step index and record count) | wire |

A `storage.write` must also fit the message, see
[storage.write](#storagewrite).

At boot, a firmware checks each stored script against its own per-script
limits and deletes the ones that break them (see
[Storage layout](#storage-layout)): a script that does not parse, a target
path, a contract ID or a name longer than it takes, steps larger than its
`storage.max_script`, more steps than its `storage.max_steps`, a script
for `cf:stm32`, a second copy of a
script_id, and a script in a slot beyond its number of scripts. After a
downgrade, such a script written by a newer firmware is lost: a firmware
with `storage` 0.2 or older deletes every contract target. The budget and
the message size are not checked at boot: scripts that take more than the
budget are kept, see [Budget](#budget).

## Replay

The store checks every endpoint's readiness every
`APISERVICE_STORAGE_POLL_MS`. When an endpoint goes from not ready to ready,
including the first check after boot, it runs that endpoint's scripts: the
scripts for the contracts it serves at a matching version, then the scripts
for its path. The broadest scope runs first, so a script for one deck can
change a setting that a script for its contract set, much as a narrower CSS
rule wins over a broader one. The order is:

1. for one endpoint path, the default script first, then the named scripts in
   byte order of their names;
2. for one contract, by major then minor version, then as above;
3. by target type: contract targets for every endpoint, then contract targets
   for one endpoint, then endpoint targets; across endpoints and contracts
   (`storage.list` and running every script), by endpoint path or contract ID
   in byte order, then as above.

A script for every endpoint runs on each endpoint that serves its contract,
as each one comes up. A script for one endpoint runs on the endpoint that
comes up only when no other ready endpoint serves its contract; otherwise it
is not run, its steps get `ENOTUNIQ` and the console says so. When two such
decks come up in the same check, neither gets it. Only a deck coming up
replays: when one of two such decks goes away, the other one gets the script
the next time it comes up, or with `storage.run`. When a second one comes up
later, the first one keeps what it got, and the second one gets nothing: a
script for one endpoint never goes to two, but which one gets it can depend
on which comes up first. Use an endpoint target for a given deck.

`storage.run` runs a script at once:

- an endpoint target on its endpoint, ready or not;
- a contract target for one endpoint on the endpoint that serves the
  contract; while several do, its steps get `ENOTUNIQ` and nothing is sent;
- a contract target for every endpoint on each endpoint that serves the
  contract, in catalog order. Its results are those of the first run that
  failed, or of the last one when all succeeded: they say OK only when every
  endpoint took the script. A replay keeps the results of its own run.

With no endpoint that serves the contract, the steps get `ENOENT`.

Readiness is sampled, not followed: an endpoint that goes down and up again
between two checks, or while the store is busy running scripts or writing,
is not seen to come up. A run in which a step gets `ENOTCONN`, or
`ECONNRESET` (104) when the link drops with the step in flight, catches the
common case: the endpoint is then replayed at the next check that finds it
ready.

Steps are sent one at a time, each after the previous one is answered. A step
the endpoint does not answer is failed after a guard time of 5 s; it is
normally the endpoint's link that times out first (the Camera Deck after 1 s).
The store has one request in flight: until the endpoint finally completes
a step that hit the guard time, every step to every endpoint fails with
`EBUSY` (16).

### Busy steps

By the `api` protocol, `busy` is transient: the same request, sent
again unchanged, will succeed. An endpoint can answer it for a path that is
not up yet, such as the Camera Deck's camera settings right after its link
comes up. So a step answered `busy`, during a replay or a `storage.run`, is
sent again, unchanged, every `APISERVICE_STORAGE_BUSY_RETRY_MS` (100 ms),
until it gets another answer. It is not sent later than
`APISERVICE_STORAGE_BUSY_TIMEOUT_MS` (3 s) after its first send: when the
next send would fall after that, the retries stop. The last answer is the step's
result: a step still answered `busy` then fails with `api_error` `busy`, and
the rest of its script is skipped. The next step is never sent while one is
being retried. Other errors, and transport failures such as `ENOTCONN` when
the link goes down, are not retried.

Retrying adds to how long a run takes: each step can be retried for up to
3 s, so a script whose every step is busy for almost that long takes about
3 s per step. A client waiting for `storage.run` should allow for it.

Every run prints one line on the console, without any value:

```text
APISTORE: deck:bcCam "my_settings": 3 steps OK
APISTORE: bcCam.camera 1.0 "": 4 steps OK
APISTORE: led.ring 1.0 every "": 2 steps OK
APISTORE: bcCam.camera 1.0 "": served by several endpoints, not run
APISTORE: deck:bcCam "": 2 steps OK after 7 busy retries
APISTORE: deck:bcCam "": step 1 SET camera.exposure: invalid_value, 1 skipped
APISTORE: deck:bcCam "": step 0 SET camera.exposure: errno 128, 1 skipped
```

## Budget

`storage.free` is what is left of `APISERVICE_STORAGE_BYTES` after what the
stored scripts take in the persistent storage. A script takes

```text
3 (kve item header) + key (5 or 6 bytes, aps/<slot>) + script_id + steps
```

A rewrite only needs room in the budget for the difference between its new
and old sizes, so the budget does not refuse a rewrite at the same size or
smaller, even when the store is full, with one exception: when the stored
scripts take more than the budget, after `APISERVICE_STORAGE_BYTES` was
lowered or after a downgrade to a firmware with a smaller budget. Boot keeps
such scripts, `storage.free` is then 0, and a write that leaves more than the
budget used, a rewrite at the same size included, answers `storage full`
until scripts are deleted. The budget does not know the free
space of the persistent storage, which it shares with the parameters and
the Lighthouse system: a write can still be refused there, with
`command_rejected` (`not enough room in persistent storage`).

A write session counts toward the budget from its `storage.write_begin`,
with the size it declared in place of the script it replaces: other writes
during the session see the new size. The persistent storage holds the old
and the new script together until the commit, so a rewrite needs up to
`storage.max_script` bytes of free space there beyond the budget.

## Storage layout

This section describes the firmware's own format, for people changing it.
Clients never see it.

Each script takes a slot, and is stored in the
[persistent storage](persistent_storage.md) under the slot's key
`aps/<slot>` as one blob:

```text
[script_id, steps]
```

the argument of a `storage.write`. Every write uses the persistent
storage's streamed store: the begin reserves the new blob as a pending
value, invisible to lookups, the steps are written into it in place, and
the commit makes it the value of the key, replacing the old one. A
`storage.write` writes the whole blob at once; a write session writes it a
chunk at a time. A failed write leaves the old blob. A delete removes the
key. At boot the store reads every
slot's blob and deletes the ones it cannot use, so they do not hold budget:
a blob that does not parse or breaks this firmware's per-script limits (such
as a longer name or a larger script left by a newer firmware), one that
targets `cf:stm32`, a later copy of a script_id already found, and an
`aps/<n>` key beyond the `APISERVICE_STORAGE_MAX_SCRIPTS` slots. It does not
check the budget, see [Budget](#budget). Each deletion prints one console
line.

The index of the scripts is kept in RAM; the steps are read from the
persistent storage when a script is read or run, through a 256-byte window:
each fetch at an offset brings every whole step that fits it, so a 1 KB
script takes a few fetches. A run first reads the whole script and checks
it against the index, then reads it again to send the steps, so a script
whose blob is corrupted sends nothing. The buffers that held steps are
cleared afterwards. No buffer holds a whole script.

A reformat of the persistent storage (the `system.storageReformat`
parameter) erases every script. The store sees it, from the persistent
storage's count of reformats, before its next request or readiness check,
and rebuilds its index: the scripts and their results are gone without a
reboot.

The store and the `cf:stm32` endpoint run in their own task, as writes to
the persistent storage can take long when it needs to be defragmented.

### Power cuts

The persistent storage is not power-safe yet. A power cut while it appends
a value or defragments its table can corrupt the table, which the firmware
then reformats at the next boot, losing the stored scripts and every other
stored value, such as persistent parameters. A write's begin appends the
pending value and may defragment, so it is exposed to this.

Once the begin has reserved the new script (once `storage.write_begin`
has answered, and between chunks), a power cut leaves the old script, and
the persistent storage drops the pending new one at boot. The commit is two
small writes, a hole over the old script then one byte of the new one; a
power cut between them loses the script. Making the persistent storage
power-safe is a separate piece of work, not done here.

A pending script left by a power cut takes room in the persistent storage
until the next boot of a firmware with this version of the store. A firmware
with `storage` 0.1 does not know pending values: after a
downgrade, it keeps one until the persistent storage is reformatted. It
never reads it as a script.

## Firmware configuration

| Kconfig | Default | Meaning |
|---|---|---|
| `APISERVICE_STORAGE` | y | Build the store and the `cf:stm32` endpoint. |
| `APISERVICE_STORAGE_MAX_SCRIPT` | 1024 | 16 to 2048, and at most `APISERVICE_STORAGE_BYTES`. Largest steps size of one script. |
| `APISERVICE_STORAGE_MAX_STEPS` | 40 | 1 to 47. Most steps in one script. Each step of each script takes 2 bytes of RAM for its results; 47 is the most whose results group fits one response. |
| `APISERVICE_STORAGE_BYTES` | 2048 | 256 to 4096. Budget for all scripts, with their kve header and key, see [Budget](#budget). |
| `APISERVICE_STORAGE_MAX_SCRIPTS` | 8 | 1 to 32. Number of scripts. |
| `APISERVICE_STORAGE_POLL_MS` | 100 | 10 to 10000. Readiness check period for replay. |
| `APISERVICE_STORAGE_BUSY_RETRY_MS` | 100 | 10 to 1000. Delay before sending again a step answered `busy`. |
| `APISERVICE_STORAGE_BUSY_TIMEOUT_MS` | 3000 | 0 to 30000. How long a step is retried while answered `busy`, from its first send. 0 turns retrying off. |
| `APISERVICE_STORAGE_WRITE_TIMEOUT_MS` | 10000 | 1000 to 60000. Idle time that aborts a write session, see [Write sessions](#write-sessions). |
