# Contributing

Thanks for helping. This repository is Apache-2.0, and contributions are
accepted under the same licence.

## Developer Certificate of Origin (DCO)

Every commit must carry a `Signed-off-by:` line, which certifies the
[Developer Certificate of Origin 1.1](https://developercertificate.org/):
you wrote the change, or have the right to submit it under the project's
licence.

```bash
git commit -s -m "Describe the change"
```

No CLA is needed for this repository.

## What fits

- Bug reports with the description file, the ROS distro, the kernel version
  and, if you can, a `candump` of the exchange.
- Fixes and tests. Run `python3 -m pytest eds_ros2_diagnostics/test` and,
  if you touch the node, `scripts/container_test.sh` in both distros.
- New keys: propose them in an issue first, since [KEYS.md](KEYS.md) is a
  contract.

## What does not fit

- Anything that lets the bridge write, clear, reset, change the session or
  run routines. The read-only allowlist is the design, not a default.
- Copying EDS runtime (GPL-2.0) code into this repository.

Maintainer: Xaloqi (contact@xaloqi.com). Support is best effort through
GitHub Issues.
