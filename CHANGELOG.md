# Changelog

## 0.1.0 (unreleased)

First version.

- Lifecycle node `eds_diagnostics`: EDS fault memory (`19 02`, `19 04`,
  `19 06`) and data DIDs (`22`) on `/diagnostics`, configured from
  `eds_description.json` (description_version 1.x).
- Kernel ISO-TP transport (standard library), classic CAN and CAN FD, 11/29-bit.
- Hard-coded read-only allowlist: 0x22; 0x19 0x02/0x04/0x06/0x0A; 0x3E.
- `~/read_did` service (`eds_ros2_diagnostics_interfaces/srv/ReadDid`).
- KEYS.md draft 0.1.
- Every poll cycle starts with `22 F1 86`; while another tester has the ECU in a
  non-default session the bridge sends nothing else for S3 + 1 s, so that
  session can time out (`comm: paused_other_tester`, level WARN, new key
  `session`). `~/read_did` is refused meanwhile.
- Documentation only: an EDS 1.36.0 or newer ECU on CAN and DoIP answers `22 F1 86` while another tester owns the
  session, so `paused_other_tester` replaces `ECU busy (NRC 0x21)` there (README, KEYS.md). No code change; the NRC 0x21
  path stays for EDS 1.34.0 to 1.35.x, and `test_busy_nrc_pauses_too` keeps testing it.
- CI: Humble and Jazzy; integration test against EDS native_sim on vcan.
- Firmware older than EDS v1.34.0 (no 0xF186): `comm: f186_not_served`, message
  `ECU does not serve 0xF186: EDS firmware older than v1.34.0`, nothing polled;
  README states the minimum firmware and that the back-off follows the
  description's S3 (#4).
- `launch/robot_arm_three_joints.launch.py` and the three descriptions of EDS
  `examples/robot_arm_three_joints` in `config/`; README "From YAML to
  /diagnostics"; opt-in integration test `test_integration_three_joints.py`
  (`container_test.sh three-joints`).
- Vendored schema, the example descriptions and the CI ECUs are from the EDS v1.35.0
  release (description_version 1.1.0, codegen 1.35.0); `recorded_frames.json`
  re-recorded on v1.35.0 (the robot example now has a snapshot and extended data).
  Integration test: heal step restored with `-joint_fault_file`. CI runs
  `container_test.sh three-joints` on Humble and Jazzy (#2).
