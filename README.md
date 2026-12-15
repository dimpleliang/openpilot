# RAV4 ARS510 · comma 3X experimental installer
Parked bench testing only. No on-device startup, vehicle replay, braking or collision system validation. Do not rely on this build on public roads.
The launcher downloads pinned upstream source into runtime/ on first boot, fetches submodules and standard model assets, applies the ACC profile, verifies 13 files, then runs upstream's launcher. Requires Wi-Fi and free storage. No automatic upgrade path for this pinned build is promised. Restore official software with openpilot.comma.ai via normal device setup.
- https://github.com/commaai/openpilot/commit/5df3948e31e94c423a7402d06a19d7c3cf64383d
- https://github.com/commaai/opendbc/tree/66b4002800e30b0ca28f91f73e7dd872da147c76
- https://github.com/ds-sebastian/ars510-radar/tree/b61481a1d9984f193f362f6fafbcf43a407f81e9
Patch generated with the ARS510 project's install.py --profile acc. See LICENSE-ARS510 and LICENSE-opendbc. Driver monitoring and panda are unchanged.
