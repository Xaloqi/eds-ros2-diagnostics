# KEYS.md: the /diagnostics contract

Status: **draft 0.1** (eds-ros2-diagnostics 0.1.0). The names below are the
bridge's interface. Once 1.0 is tagged, renaming or removing a key, or changing
a value's format, needs a major version; adding a key does not.

The bridge publishes `diagnostic_msgs/msg/DiagnosticArray` on `/diagnostics`
after every fault-memory poll (default once per second). Each array holds,
for every configured ECU:

- one **ECU status**, and
- one **DTC status** for each DTC the ECU lists under the status mask
  (default `0xAF`), plus one final status for a DTC that has just left the list.

All values are strings (`diagnostic_msgs/KeyValue`). Booleans are `true` /
`false`. Hex values are `0x` + upper-case digits, zero-padded to their width
(DTC 6 digits, byte 2 digits, CAN ID 3 digits for 11-bit). Byte strings
are upper-case hex pairs separated by spaces (`01 2C`). Timestamps are UTC ISO
8601 with milliseconds (`2026-12-12T18:40:01.123Z`) and are **observed by the
bridge** when it polled. UDS does not carry ECU timestamps.

Names in `<angle brackets>` come from `eds_description.json`: `<ECU>` is
`ecu.name`, `<DID name>` is `dids[].name`. Nothing is hand-mapped.

---

## 1. ECU status

| Field | Value |
|---|---|
| `name` | `<prefix>/<ECU>`, prefix `eds` by default (parameter `status_prefix`). Example: `eds/RobotJointController` |
| `hardware_id` | `<ECU>@<interface>:<request CAN ID>`. Example: `RobotJointController@can0:0x7E0` |
| `level` | `WARN` while polling is paused because another tester has the ECU in a non-default session; `STALE` when the last poll got no valid answer; otherwise the highest level of the ECU's listed DTCs; `OK` with none |
| `message` | `no DTC` · `1 DTC: 1 failing` · `3 DTCs: 1 failing, 2 confirmed` · `no response since <utc>` · `ECU does not serve 0xF186: EDS firmware older than v1.34.0` · `ECU in extended session: another tester is active, polling paused` (session named `default`/`programming`/`extended`/`safety system`, or `session 0x<NN>`; `ECU busy (NRC 0x21): another tester is active, polling paused` only against EDS 1.34.0 to 1.35.x on a CAN and DoIP ECU; from EDS 1.36.0 that ECU answers `22 F1 86` and the first message is used) |

| Key | Value |
|---|---|
| `ecu.name` | `ecu.name` |
| `ecu.version` | `ecu.version` (the ECU configuration's version) |
| `description.version` | `description_version`, e.g. `1.1.0` |
| `description.generator` | `generator.name` + `generator.version`, e.g. `Xaloqi EDS codegen 1.34.0` |
| `transport` | `<interface> <request ID>/<response ID>`, e.g. `can0 0x7E0/0x7E8` |
| `comm` | `ok` · `no_response` · `negative_response 0x<NRC>` · `error <text>` (result of the last `19 02`, or of the `22 F1 86` check when that failed) · `paused_other_tester` (another tester's session; nothing but `22 F1 86` is sent) · `f186_not_served` (the ECU answered NRC 0x31 to `22 F1 86`: EDS firmware older than v1.34.0; nothing else is sent) |
| `session` | the ECU's active session from the last `22 F1 86`: `0x01` default · `0x02` programming · `0x03` extended · `0x04` safety system. Absent before the first check and while the ECU does not answer it |
| `last_poll_utc` | time of the last `19 02` |
| `dtc.status_mask` | the mask sent in `19 02`, e.g. `0xAF` |
| `dtc.status_availability_mask` | the ECU's DTCStatusAvailabilityMask from the last answer |
| `dtc.count` | DTCs listed under the mask |
| `dtc.failing` · `dtc.pending` · `dtc.confirmed` | how many of them are in that `state` (section 2) |
| `did.last_read_utc` | time of the last data-DID read (only when `data_dids` is set) |
| `did.<DID name>` … | each configured data DID, decoded (section 3) |
| `did.<DID name>.error` | instead of the value, when the last read failed: `no_response`, `negative_response 0x31`, … |

## 2. DTC status

| Field | Value |
|---|---|
| `name` | `<prefix>/<ECU>/dtc/0x<DTC>`, e.g. `eds/RobotJointController/dtc/0xA00101` |
| `hardware_id` | as the ECU status |
| `level` | from the status byte (below); `STALE` when the ECU stopped answering or polling is paused (the data is not refreshed); `OK` in the final `not_present` status |
| `message` | `<state>: <text or description>`, e.g. `failing: Axis 0 motor over-temperature (> 85 °C)` |

**Level** (parameters `level_test_failed`, `level_pending_or_confirmed`,
`level_other`; defaults shown):

| Status byte | Level |
|---|---|
| testFailed (bit 0) set | `ERROR` |
| pendingDTC (bit 2) or confirmedDTC (bit 3) set, testFailed clear | `WARN` |
| anything else listed | `OK` |

| Key | Value |
|---|---|
| `dtc` | `0x<DTC>`, e.g. `0xA00101` |
| `status` | the DTC status byte, e.g. `0x2B`; `0x00` in the final `not_present` status |
| `state` | one word, first match wins: `failing` (bit 0) · `pending` (bit 2) · `confirmed` (bit 3) · `healed` (bit 5 testFailedSinceLastClear only) · `not_tested` (only "not completed" bits) · `passed` · `not_present` (left the list since the last poll; published once, then dropped) |
| `status.testFailed` | bit 0 |
| `status.testFailedThisOperationCycle` | bit 1 |
| `status.pendingDTC` | bit 2 |
| `status.confirmedDTC` | bit 3 |
| `status.testNotCompletedSinceLastClear` | bit 4 |
| `status.testFailedSinceLastClear` | bit 5 |
| `status.testNotCompletedThisOperationCycle` | bit 6 |
| `status.warningIndicatorRequested` | bit 7 |
| `text` | `dtcs[].text`, when the description has one |
| `description` | `dtcs[].description`; `not in the description` for a DTC the ECU reports but the description lacks |
| `severity` | `dtcs[].severity`: `none`, `maintenance_only`, `check_at_next_halt`, `check_immediately` |
| `severity_byte` | `dtcs[].severity_byte`, e.g. `0x81` |
| `first_seen_utc` | first poll that listed this DTC (since the node was configured) |
| `last_change_utc` | last poll in which its status byte changed |
| `snapshot.0x<RR>.<DID name>` … | each DID of snapshot record `RR`, decoded (section 3). Only for records the description lists for this DTC |
| `extended.0x<RR>.occurrence_counter` | extended-data record `RR` with content `occurrence_counter`: decimal |
| `extended.0x<RR>.app` | extended-data record `RR` with content `app`: hex bytes |
| `snapshot.error` · `extended.error` | instead of the records, when reading them failed |

Snapshot and extended data are read with `19 04 <DTC> FF` and
`19 06 <DTC> FF` **only when the DTC's status byte changes** (and when it
first appears), and only when the description lists such records for it.
Between changes the last values are repeated.

## 3. Decoded values

A DID value under base key `K` (`did.<DID name>` or
`snapshot.0x<RR>.<DID name>`) follows the DID's `encoding` in the
description. `physical = raw × scale + offset`.

| Encoding | Keys |
|---|---|
| `uint8` … `int32` | `K` = physical value, decimals as in `scale`/`offset` (`-62.658`, `3.00`, `31`); `K.unit` = `unit` when given |
| `float32` | `K` = physical value, 7 significant digits; `K.unit` |
| `enum` | `K` = the value's name, or the raw number when unnamed; `K.raw` = raw number |
| `bitfield` | `K` = raw value in hex (`0x1D`); `K.<bit name>` = `true`/`false` per named bit |
| `ascii` | `K` = text, trailing NUL and spaces removed |
| `bytes`, or no `encoding` | `K` = hex bytes (`58 41 4C …`) |
| record (`fields`) | per field `F`: `K.F` plus that field's own suffixes (`K.F.unit`, `K.F.raw`, …) |
| length mismatch | `K` = hex bytes and `K.error` = `<n> bytes, description says <m>` |

## 4. Example

Captured from `robot_joint_controller_ecu` on native_sim (EDS `faef895`) with
the five live DIDs configured, 57 s after boot, just after its simulated
over-temperature fault (interface shown as `can0`):

```
name: eds/RobotJointController   level: ERROR   message: 1 DTC: 1 failing
hardware_id: RobotJointController@can0:0x7E0
  ecu.name: RobotJointController
  ecu.version: 1.0.0
  description.version: 1.1.0
  description.generator: Xaloqi EDS codegen 1.34.0
  transport: can0 0x7E0/0x7E8
  comm: ok
  session: 0x01
  last_poll_utc: 2026-12-12T18:53:22.866Z
  dtc.status_mask: 0xAF
  dtc.status_availability_mask: 0xFF
  dtc.count: 1
  dtc.failing: 1
  dtc.pending: 0
  dtc.confirmed: 0
  did.last_read_utc: 2026-12-12T18:53:22.868Z
  did.Axis0Position: -29.196
  did.Axis0Position.unit: deg
  did.Axis0Velocity: -3.00
  did.Axis0Velocity.unit: rpm
  did.Axis0Torque: -0.98
  did.Axis0Torque.unit: Nm
  did.Axis0MotorTemperature: 86
  did.Axis0MotorTemperature.unit: degC
  did.Axis0StatusBitmask: 0x1D
  did.Axis0StatusBitmask.ENABLED: true
  did.Axis0StatusBitmask.IN_POSITION: false
  did.Axis0StatusBitmask.FAULT_ACTIVE: true
  did.Axis0StatusBitmask.HOME_COMPLETE: true
  did.Axis0StatusBitmask.OVERTEMP: true
  did.Axis0StatusBitmask.OVERCURRENT: false
name: eds/RobotJointController/dtc/0xA00101   level: ERROR   message: failing: Axis 0 motor over-temperature (> 85 °C)
hardware_id: RobotJointController@can0:0x7E0
  dtc: 0xA00101
  status: 0x2B
  state: failing
  status.testFailed: true
  status.testFailedThisOperationCycle: true
  status.pendingDTC: false
  status.confirmedDTC: true
  status.testNotCompletedSinceLastClear: false
  status.testFailedSinceLastClear: true
  status.testNotCompletedThisOperationCycle: false
  status.warningIndicatorRequested: false
  description: Axis 0 motor over-temperature (> 85 °C)
  severity: check_immediately
  severity_byte: 0x81
  first_seen_utc: 2026-12-12T18:53:22.866Z
  last_change_utc: 2026-12-12T18:53:22.866Z
```

A DTC with records (from `bms_ecu`, recorded on native_sim; see
`test/test_poller_recorded.py`) adds keys such as
`snapshot.0x01.<DID name>: 25`, `snapshot.0x01.<DID name>.unit: degC`,
`snapshot.0x02.<DID name>: …`, `extended.0x01.occurrence_counter: 1` and
`extended.0x10.app: 01`.

## 5. The read_did service

`~/read_did` (`eds_ros2_diagnostics_interfaces/srv/ReadDid`, by default
`/eds_diagnostics/read_did`) answers with the same `did.<DID name>` keys as
section 3, plus `raw_hex`. It sends `22 <DID>` and nothing else.
