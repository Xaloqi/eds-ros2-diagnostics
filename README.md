# eds-ros2-diagnostics

**A ROS 2 node that publishes EDS fault memory on `/diagnostics`.**

It reads the fault memory (UDS 0x19) and selected data identifiers (0x22) of
microcontroller nodes running [Xaloqi EDS](https://github.com/Xaloqi/EDS),
and publishes them as `diagnostic_msgs/DiagnosticArray`. The mapping comes
from each ECU's `eds_description.json`, which EDS `codegen --description`
writes from the same `diagnostics_config.yaml` that generates the firmware.
There is no hand-written mapping file.

- ROS 2 **Humble** and **Jazzy**, Python (`ament_python`), Apache-2.0
- Transport: Linux **kernel ISO-TP** sockets over SocketCAN, through the
  Python standard library. No python-can, no EDS code.
- **Read-only.** A hard-coded allowlist; nothing that writes or clears can be
  sent (see [Read-only guarantee](#read-only-guarantee))
- A lifecycle node; the key names are a documented contract: [KEYS.md](KEYS.md)

Status: **0.1.0, first version.** Tested on `native_sim` over virtual CAN
(see [Testing](#testing)), not on a hardware bus yet.

---

## Requirements

| | |
|---|---|
| ROS 2 | Humble (Ubuntu 22.04, Python 3.10) or Jazzy (Ubuntu 24.04, Python 3.12) |
| Kernel | Linux ≥ 5.10 with the `can-isotp` module (mainline since 5.10; Ubuntu 22.04 and 24.04 ship it: `sudo modprobe can-isotp`) |
| CAN | a SocketCAN interface (`can0`, or `vcan` for testing). Classic CAN and CAN FD, 11- and 29-bit IDs, as the description says |
| EDS firmware | **v1.34.0 or newer.** Every poll cycle starts with `22 F1 86` (see [Two clients on one bus](#two-clients-on-one-bus)), and the stack serves 0xF186 itself only from v1.34.0. An older ECU answers NRC 0x31: the bridge then polls nothing for it and publishes it `STALE` with `ECU does not serve 0xF186: EDS firmware older than v1.34.0` (`comm: f186_not_served`) |
| Description | one `eds_description.json` per ECU (`description_version` 1.x). EDS `codegen --description` writes it; regenerating it needs an EDS Developer licence. The example ECU's description is included in `config/` |
| Python | standard library only; `jsonschema` (rosdep `python3-jsonschema`) validates the description when installed |

Check the kernel module:

```bash
sudo modprobe can-isotp && lsmod | grep can_isotp
```

## Quick start

```bash
mkdir -p ~/eds_ws/src && cd ~/eds_ws/src
git clone https://github.com/Xaloqi/eds-ros2-diagnostics.git
cd ~/eds_ws
rosdep install --from-paths src --ignore-src -y
colcon build && source install/setup.bash

# one robot_joint_controller_ecu on can0, configured and activated at start-up
ros2 launch eds_ros2_diagnostics robot_joint_controller.launch.py interface:=can0

ros2 topic echo /diagnostics
ros2 service call /eds_diagnostics/read_did eds_ros2_diagnostics_interfaces/srv/ReadDid \
  "{ecu: '', did: 'Axis0MotorTemperature'}"
```

Three joint controllers on one bus (EDS `examples/robot_arm_three_joints`, IDs
0x7E1-0x7E3 / 0x7E9-0x7EB), one node, three ECU statuses:

```bash
ros2 launch eds_ros2_diagnostics robot_arm_three_joints.launch.py interface:=can0
```

For your own ECU, pass its description:

```bash
ros2 run eds_ros2_diagnostics eds_diagnostics --ros-args \
  -p descriptions:="['/path/to/eds_description.json']" -p interface:=can0 -p autostart:=true
```

Without `autostart`, drive the lifecycle yourself (`ros2 lifecycle set
/eds_diagnostics configure`, then `activate`) or with a lifecycle manager.

### Without hardware: EDS native_sim on virtual CAN

Build EDS's `examples/robot_joint_controller_ecu` with its SocketCAN variant
(see that example's README); it uses the interface `zcan0`. Then run the ECU and
the bridge in one network namespace with a `vcan` named `zcan0`. Without root,
`unshare -rn` gives you one. A container with `--cap-add NET_ADMIN` works too,
which is what `scripts/container_test.sh` does.

## Lifecycle

| Transition | What happens |
|---|---|
| configure | loads the descriptions, opens one ISO-TP socket per ECU, sends `3E 00` and expects `7E 00`, compares `19 0A` with the description's DTC list (warnings only), creates `/diagnostics` and `~/read_did` |
| activate | starts polling and publishing; every cycle starts with `22 F1 86` (see [Two clients on one bus](#two-clients-on-one-bus)) |
| deactivate | stops polling; sockets stay open |
| cleanup / shutdown | closes the sockets |

`configure` fails when an ECU does not answer, unless
`require_ecu_on_configure` is false (the ECU is then published as `STALE`
until it answers).

## Parameters

| Name | Default | |
|---|---|---|
| `descriptions` | (required) | paths to `eds_description.json`, one per ECU |
| `interface` | `can0` | SocketCAN interface (all ECUs on one interface in 0.1) |
| `dtc_poll_period` | `1.0` | seconds between `19 02` polls of each ECU |
| `did_poll_period` | `1.0` | seconds between data-DID reads |
| `data_dids` | `[]` | DIDs to publish: `0xA003`, `Axis0MotorTemperature`, or `<ECU>/<DID>` |
| `dids_per_request` | `3` | DIDs per `0x22` request (3 keeps the request in one classic frame); a refused batch falls back to one DID per request |
| `dtc_status_mask` | `0xAF` | mask for `19 02`: every bit except the two "test not completed" bits, so a DTC that has never run its test is not listed |
| `p2_margin_ms` | `50` | added to the description's P2server_max / P2*server_max for the client timeouts |
| `level_test_failed` | `ERROR` | level of a DTC with testFailed |
| `level_pending_or_confirmed` | `WARN` | level of a pending or confirmed DTC without testFailed |
| `level_other` | `OK` | level of any other listed DTC |
| `require_ecu_on_configure` | `true` | fail configure when an ECU does not answer `3E 00` |
| `tx_padding`, `padding_byte` | `true`, `0xCC` | ISO-TP frame padding |
| `status_prefix` | `eds` | first part of every status name |
| `autostart` | `false` | configure and activate at start-up |

## What is published

See [KEYS.md](KEYS.md) for every key. In short: one status per ECU (level =
worst DTC, `STALE` when it does not answer; the configured DIDs as physical
values with units), and one status per listed DTC (level from the status
byte: testFailed → ERROR, pending or confirmed → WARN, else OK; every status
bit by name; text and severity from the description; snapshot and
extended-data records decoded through the description).

Snapshot and extended data are read only when a DTC's status changes. The
timeouts come from the description's P2 and P2*; a `0x78` response-pending
extends the wait to P2*.

## Read-only guarantee

The bridge can send exactly these requests, and nothing else:

| Service | Requests |
|---|---|
| 0x22 ReadDataByIdentifier | `22 <DID>…` |
| 0x19 ReadDTCInformation | `19 02 <mask>`, `19 04 <DTC> <rec>`, `19 06 <DTC> <rec>`, `19 0A` |
| 0x3E TesterPresent | `3E 00`, `3E 80` |

The allowlist is in code (`allowlist.py`) and is checked in the transport,
the only code that writes to the socket, and again in the UDS client. No
parameter, description or service can extend it. The tests prove it: every
other service ID is refused, a full poll with the example's writable DIDs and
its `0x2E`/`0x14`/`0x31` services in the description sends only allowlisted
requests, and the integration test checks every request frame the bridge put
on the bus.

The bridge never changes the diagnostic session. It stays in the default
session, so it never needs a `3E 80` keep-alive and sends none. (`22 F1 86`
only reads which session the ECU is in.) `configure`
sends `3E 00` (not `3E 80`), because `3E 80` asks the ECU not to answer.

There is no write service and none is planned in this package. Writes on an
EDS ECU need an extended session and SecurityAccess as the ECU's YAML sets
them, so a misconfigured monitor cannot write even through another tool.

## Two clients on one bus

With normal 11-bit addressing an ECU has one physical request/response pair
(for the example, `0x7E0`/`0x7E8`). Two testers on that pair would receive
each other's answers. **The rule: while it is active, the bridge owns the
pair.** Other ROS nodes read `/diagnostics`, or call `~/read_did`, which goes
through the bridge's queue. A workshop tester that needs the pair
(for writes, a session change, a flash) waits until the bridge is
deactivated.

Two consequences:

- **The bridge does not keep another tester's session alive.** On CAN every
  request, whoever sent it, restarts the ECU's S3 timer (all requests have the
  same source; EDS `core/uds_server.c:278`). A tester that opened an extended
  session (`10 03`) and walked away would therefore never time out while the
  bridge polled. So every poll cycle starts with `22 F1 86`
  (ActiveDiagnosticSession, which the EDS stack serves in every session
  without SecurityAccess; it is `served_by: stack` in the description):
  - default session (`01`): the bridge polls as usual;
  - any other session: the bridge sends **nothing else**, publishes the ECU as
    `WARN` with the message `ECU in extended session: another tester is
    active, polling paused` (`comm: paused_other_tester`, `session: 0x03`;
    its DTC statuses go `STALE`), and does not look again for **S3 + 1 s**
    (S3 from the description's `s3_server_timeout_ms`; 6 s when the description
    has none). The check itself is a request and restarts S3 once, so an
    abandoned session ends at most S3 after the bridge's last check, and the
    next check, one back-off period after that, finds the default session and
    resumes. From the tester's last request to the bridge polling again takes
    at most S3 + one back-off period plus one poll period (12 s measured, 11 s + 1 s,
for the example ECU).
  - `~/read_did` is refused with the same message while the pause lasts.

  The back-off uses the description's `s3_server_timeout_ms`. If the firmware's
  S3 is configured longer than its description says (a description generated from
  another YAML), the back-off is too short and the bridge can still hold the
  session: regenerate the description from the YAML the firmware was built from.

  A tester that is still working keeps its session; it sees one extra
  `22 F1 86` per back-off period, which is harmless. The bridge's one request
  per period does extend the session by one S3. `configure` still sends `3E 00`
  once without looking first.
- Two bridges on one bus must not serve the same ECU. One bridge rejects two
  descriptions with the same request/response pair.

On CAN there is one session per ECU, not one per tester, so the ECU cannot
tell the bridge's requests from the workshop tester's, and EDS has no per-tester
S3 on CAN (decided: document it, [Xaloqi/EDS#757](https://github.com/Xaloqi/EDS/issues/757);
EDS `docs/INTEGRATION_GUIDE.md` §1.5). The pause above is what keeps the bridge
out of another tester's session. A DoIP ECU in EDS does keep one source per
connection; the bridge is CAN only in 0.1, but it also pauses on NRC 0x21.

On an ECU that serves CAN and DoIP, a DoIP tester can own the session while the
bridge is the other source. With **EDS 1.36.0 or newer** that ECU answers the
bridge's `22 F1 86` (`62 F1 86 03`, no restart of S3), so the bridge pauses with
`comm: paused_other_tester` and the extended-session message. EDS 1.34.0 and
1.35.x answered NRC 0x21 to it instead, and the bridge then paused with
`ECU busy (NRC 0x21): another tester is active, polling paused`; that message
only appears against those versions.

## Bus load

Measured on `vcan` against `robot_joint_controller_ecu` on native_sim, both
CAN IDs counted (requests, responses, flow control), 10 s windows, in the
integration test (Humble and Jazzy gave the same numbers):

| Configuration | Frames/s per ECU | Share of 500 kbit/s |
|---|---|---|
| **defaults**: `22 F1 86` + `19 02` once per second, no data DIDs | **4.0** | ≤ 0.11 % |
| + the example's 5 live DIDs once per second (2 requests of ≤ 3 DIDs; one `22 F1 86` per cycle) | **11.0** | ≤ 0.30 % |

The share uses at most 135 bits per frame (8 data bytes, worst-case bit
stuffing, interframe space). At the defaults, 30 joints come to 120 frames/s
(≤ 3.3 % of a 500 kbit/s bus); with five DIDs each, 330 frames/s (≤ 8.9 %). The
session check is two of those frames per cycle.

Not measured, computed: each `19 02` answer stays one frame up to one listed
DTC; with n ≥ 2 DTCs it becomes a multi-frame answer (2 DTCs: 4 frames per
poll, 5 DTCs: 6). A status change adds one `19 04` and one `19 06` exchange,
only for DTCs whose description lists such records. Polling stays the
mechanism in 0.1. Report-on-change (0x86 ResponseOnEvent) is not built in
EDS yet.

## Limitations (0.1)

- CAN only; DoIP descriptions are refused at configure. All ECUs on one interface.
- Polling only (no 0x86 / 0x2A push).
- Timestamps are when the bridge polled; UDS has no ECU timestamp.
- DIDs without an `encoding` in the description are published as hex bytes.
- Aging and operation cycles are what the ECU reports in the status byte; the
  bridge adds no logic of its own.

## From YAML to /diagnostics

One file, `diagnostics_config.yaml`, describes the ECU. EDS turns it into the
firmware and into the description this bridge reads, so the two cannot drift.
The walk-through uses EDS `examples/robot_joint_controller_ecu`.

**1. The YAML says what the bytes mean.** A DID with an `encoding` is published
as a physical value; one without is published as hex bytes.

```yaml
  - id:   "0xA003"
    name: "Axis0MotorTemperature"
    data_length: 1
    encoding: {type: uint8, offset: -40, unit: degC}
```

A DTC lists the snapshot and extended-data records it stores, which the bridge
decodes the same way:

```yaml
dtc_snapshots:
  - {name: joint, record_number: "0x01", update: latest, dids: ["0xA003", "0xA000"]}
dtc_extended_data:
  - {record_number: "0x01", content: occurrence_counter}
dtcs:
  - {code: "0xA00101", description: "Axis 0 motor over-temperature (> 85 °C)",
     severity: immediate_display, snapshots: [joint], extended_data: ["0x01"]}
```

**2. EDS codegen writes the firmware sources and the description.**

```bash
python3 tools/codegen.py --config examples/robot_joint_controller_ecu/diagnostics_config.yaml \
    --out examples/robot_joint_controller_ecu/generated/ --description
```

`eds_description.json` lands next to the C files. Regenerating needs an EDS
Developer licence; the descriptions of the EDS examples are in `config/`.

**3. The bridge reads the description.** No mapping file: the CAN IDs, P2
timing, DID names and encodings, DTC texts and record layouts all come from it.

```bash
ros2 run eds_ros2_diagnostics eds_diagnostics --ros-args \
  -p descriptions:="['eds_description.json']" -p interface:=can0 \
  -p data_dids:="['Axis0MotorTemperature']" -p autostart:=true
```

**4. On `/diagnostics`.** The ECU status carries the DID as a physical value
(`did.Axis0MotorTemperature: 30`, `did.Axis0MotorTemperature.unit: degC`). When
the motor overheats, a DTC status appears under it:

```
name: eds/RobotJointController/dtc/0xA00101      level: ERROR
message: failing: Axis 0 motor over-temperature (> 85 °C)
status: 0x2B   state: failing   status.testFailed: true   status.confirmedDTC: true
snapshot.0x01.Axis0MotorTemperature: 100   snapshot.0x01.Axis0MotorTemperature.unit: degC
snapshot.0x01.Axis0Position: -88.200       snapshot.0x01.Axis0Position.unit: deg
extended.0x01.occurrence_counter: 1
```

When the fault heals, `status.testFailed` turns false, the DTC stays confirmed
and the level drops to WARN. Every key is in [KEYS.md](KEYS.md).

**Several ECUs** are several descriptions to one node. EDS
`examples/robot_arm_three_joints` generates three joint YAMLs from one
template, so the three descriptions differ only in name and CAN IDs;
`launch/robot_arm_three_joints.launch.py` serves them, each under its own
status name (`eds/RobotArmJoint1` to `3`).

## Testing

```bash
# unit tests (recorded frames from EDS native_sim ECUs), no ROS needed
python3 -m pytest eds_ros2_diagnostics/test

# full build + tests in the ros:<distro>-ros-base images from Docker Hub
docker run --rm -v "$PWD":/src:ro ros:jazzy-ros-base /src/scripts/container_test.sh unit

# integration: the node against robot_joint_controller_ecu on vcan
sudo modprobe vcan can-isotp
docker run --rm --cap-add NET_ADMIN -v "$PWD":/src:ro -v /path/to/build/zephyr:/ecu:ro \
  ros:jazzy-ros-base /src/scripts/container_test.sh integration /ecu/zephyr.exe
```

Three joints (EDS `examples/robot_arm_three_joints`, firmware with the
`-joint_fault_file` option of EDS#755), one node configured as the launch file
does: OK on all three, a fault on joint 2 only (ERROR with the snapshot and
occurrence counter 1, joints 1 and 3 OK), its heal (WARN, confirmed), a second
fault (counter 2), every request on the allowlist:

```bash
docker run --rm --cap-add NET_ADMIN -v "$PWD":/src:ro -v /path/to/joints:/ecu:ro \
  ros:jazzy-ros-base /src/scripts/container_test.sh three-joints /ecu/j1.exe /ecu/j2.exe /ecu/j3.exe
```

CI runs it on Humble and Jazzy against joints built from EDS v1.35.0.

The integration test starts the ECU, checks OK with no DTC, measures the bus
load, waits for the ECU's simulated over-temperature fault (56 s after boot)
and expects ERROR. It then plays **another tester**: the **test harness**
(not the bridge, which cannot send these) clears the fault while the bridge is
deactivated (`10 03`, `85 02`, `14 FF FF FF`) and keeps the session with
`3E 80`. The bridge is activated and must publish WARN "polling paused", send
nothing but `22 F1 86` (at most one per back-off period), and its DTC statuses
must go STALE. The harness then leaves without `10 01` while the bridge keeps
running; within S3 + one back-off period the session must time out, the fault
must come back and the bridge must publish ERROR again. Last, the harness heals
the fault from the host (`-joint_fault_file`, EDS#755): testFailed clears, the DTC
stays confirmed, the bridge publishes WARN, and no `14 FF FF FF` is sent. CI runs all of
this on Humble and Jazzy (`.github/workflows/ci.yml`), on GitHub's standard
hosted runners.

## Licence

Apache-2.0 (see [LICENSE](LICENSE) and [NOTICE](NOTICE)). The bridge contains
no EDS runtime code. `schema/eds_description.schema.json` is vendored from
EDS, where it is also Apache-2.0 (see `schema/SOURCE.md`). The EDS runtime on
the microcontroller is GPL-2.0 or commercial. That licence covers the
firmware, not this bridge on the host.

Support: GitHub Issues, best effort.
