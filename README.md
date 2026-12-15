# RAV4 ARS510 · comma 3X experimental installer
Parked bench testing only. No on-device startup, vehicle replay, braking or collision system validation. Do not rely on this build on public roads.
The launcher downloads pinned upstream source into runtime/ on first boot, fetches submodules and standard model assets, applies the ACC profile, verifies 19 files, then runs upstream's launcher. Requires Wi-Fi and free storage. No automatic upgrade path for this pinned build is promised. Restore official software with openpilot.comma.ai via normal device setup.
- https://github.com/commaai/openpilot/commit/5df3948e31e94c423a7402d06a19d7c3cf64383d
- https://github.com/commaai/opendbc/tree/66b4002800e30b0ca28f91f73e7dd872da147c76
- https://github.com/ds-sebastian/ars510-radar/tree/b61481a1d9984f193f362f6fafbcf43a407f81e9
Patch generated with the ARS510 project's install.py --profile acc. See LICENSE-ARS510 and LICENSE-opendbc. Driver monitoring unchanged. Toyota Panda diagnostic permissions extended for this experimental build.

## Enhanced BSM lab
Adapted from dimpleliang/openpilot ars510-dev (sunnypilot/opendbc #502, arne182 and rav4kumar). Only RAV4 TSS2 2022 and 2023 platforms with factory BSM detected. D or Sport only, including standstill. Requests diagnostic sessions on both sides and polls each at 5 Hz. Exit requested on loss of valid CAN or leaving these forward gears. No guarantees of ECU acknowledgement, camera availability, stock rear cross traffic alert or fault recovery. Original low-speed mode assumed aftermarket 360 camera. Never test around moving traffic. This branch changes the Toyota diagnostic allowlist for six specific BSM messages on flagged vehicles. Not tested on 3X. No steering or brake tuning changes.
For workstation testing, run test_bsm.py with PYTHONPATH pointing to the patched opendbc_repo. Frames are synthetic. The ARS510 decoder and BSM are separate inputs.

## 台灣國道提醒與首次啟動設定
首次啟動會套用公制和繁體中文一次，之後可在設定中變更。國道提醒沿用 ars510-dev 0c00c941 的路段資料、事件篩選和中文語音。每 60 秒讀取 https://tisvcloud.freeway.gov.tw/history/motc20/LiveEvents.xml ，在車機上核對 GPS、里程與方向。連續定位且曾在該路段達 60 km/h 才開始提示。資料過期 5 分鐘停止使用。主要提醒前方 3 公里內事件，首次提示時距離至少 1.5 公里且資料夠新才於 1 公里內再播報。施工僅顯示文字。無 TDX 快速公路服務。原警示音優先。網路、定位、路況資料可能延遲或缺漏。沒有提示不代表路況正常。
