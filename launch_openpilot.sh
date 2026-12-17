#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
cd "$root"
if [[ "${1:-}" == --prepare-only ]]; then
  [[ -f runtime/.git/ars510-ready ]] || exit 1
elif [[ -f .overlay_init ]]; then
  python3 ./activate.py || {
    rc=$?
    if [[ $rc == 42 ]]; then
      cd -P "$root"
      exec "$root/launch_openpilot.sh"
    fi
    exit "$rc"
  }
fi
op=5df3948e31e94c423a7402d06a19d7c3cf64383d
dbc=66b4002800e30b0ca28f91f73e7dd872da147c76
echo 'd50d4edbaa955e4b529a79d566f800d2c721396a3b815020ffeed5545599ade0  ARS510.patch' | sha256sum -c -
trap 'echo "ARS510 setup stopped at line $LINENO. Check network, disk and source versions. No controller started." >&2' ERR
if [[ ! -d runtime/.git ]]; then
  mkdir -p runtime
  git init -q runtime
fi
cd runtime
if ! git remote get-url origin >/dev/null 2>&1; then
  git remote add origin https://github.com/commaai/openpilot.git
fi
[[ "$(git remote get-url origin)" == https://github.com/commaai/openpilot.git ]]
if ! git rev-parse --verify HEAD >/dev/null 2>&1; then
  echo "Fetching openpilot 1.0"
  git fetch --depth=1 --no-tags origin "$op"
  GIT_LFS_SKIP_SMUDGE=1 git checkout -b rav4-ars510 "$op"
fi
[[ "$(git rev-parse HEAD)" == "$op" ]]
[[ "$(git rev-parse HEAD:opendbc_repo)" == "$dbc" ]]
if [[ ! -f .git/ars510-ready ]]; then
  git submodule update --init --recursive --depth 1 --jobs 3
  unset GIT_LFS_SKIP_SMUDGE
  ./tools/lfs.sh pull --exclude='openpilot/selfdrive/modeld/models/big_*'
fi
(
  cd opendbc_repo
  [[ "$(git rev-parse HEAD)" == "$dbc" ]]
  if ! sha256sum -c "$root/installed.sha256" >/dev/null 2>&1; then
    git apply --check "$root/ARS510.patch"
    git apply "$root/ARS510.patch"
  fi
  sha256sum -c "$root/installed.sha256" --quiet
)
if ! sha256sum -c "$root/edges.sha256" --quiet >/dev/null 2>&1; then
  if ! sha256sum -c "$root/zh-tw.sha256" --quiet >/dev/null 2>&1; then
    ui=openpilot/selfdrive/ui/onroad/augmented_road_view.py
    if [[ "$(sha256sum "$ui" | cut -d" " -f1)" == "bcd9dc6a5d525f1ee466c3abca8d648a0227e72c7eff99cbf1b4458e1d98b712" ]]; then
      git apply "$root/font56.patch"
    fi
    if ! sha256sum -c "$root/taiwan.sha256" --quiet >/dev/null 2>&1; then
      if ! git apply --reverse --check "$root/taiwan.patch" >/dev/null 2>&1; then
        ui=openpilot/selfdrive/ui/onroad/augmented_road_view.py
        if [[ "$(sha256sum "$ui" | cut -d' ' -f1)" != "f684316031805ab8a6aa5d2fca0b5d6116b180e3d8240c8339033ba3a28c196b" ]]; then
          git apply --check "$root/bsm-ui.patch"
          git apply "$root/bsm-ui.patch"
        fi
        echo 'f684316031805ab8a6aa5d2fca0b5d6116b180e3d8240c8339033ba3a28c196b  openpilot/selfdrive/ui/onroad/augmented_road_view.py' | sha256sum -c -
        git apply --check "$root/taiwan.patch"
        git apply "$root/taiwan.patch"
      fi
      mkdir -p openpilot/selfdrive/assets/sounds
      cp "$root/twassets/freeway_sections.json.gz" openpilot/selfdrive/hwyalert/
      cp "$root"/twassets/hwy_*.wav openpilot/selfdrive/assets/sounds/
    fi
    sha256sum -c "$root/taiwan.sha256" --quiet
    git apply --check "$root/zh-tw.patch"
    git apply "$root/zh-tw.patch"
  fi
  sha256sum -c "$root/zh-tw.sha256" --quiet
  git apply --check "$root/edges.patch"
  git apply "$root/edges.patch"
fi
sha256sum -c "$root/edges.sha256" --quiet
# The translation file is extended later by alerts-zh.patch and verified there.
grep -vE '  openpilot/selfdrive/ui/(onroad/augmented_road_view\.py|translations/app_zh-CHT\.po)$' "$root/zh-tw.sha256" | sha256sum -c - --quiet
grep -vE '  openpilot/system/manager/process_config\.py$|  openpilot/common/params_keys\.h$|  openpilot/(system/ui/lib/application|selfdrive/ui/onroad/augmented_road_view)\.py$' "$root/taiwan.sha256" | sha256sum -c - --quiet
# params_keys.h and developer.py are extended later by hooks.patch and verified there.
if ! grep -vE '  openpilot/(common/params_keys\.h|selfdrive/ui/layouts/settings/developer\.py)$' "$root/vehicle.sha256" | sha256sum -c - --quiet >/dev/null 2>&1; then
  # Update an existing pinned runtime without reapplying the original picker.
  if sha256sum -c --quiet - >/dev/null 2>&1 <<'PREVIOUS_VEHICLE'
3fab0d6125e00213d972c54d6d0f538df6ea8150a326b986b7784ed3ae6e4f58  openpilot/selfdrive/car/card.py
f6782b7633d5fc8127010e573c840666baec9eadf51b80696fae10ef944bc775  openpilot/selfdrive/car/vehicle_selection.py
54c883a0a307c0efb36dc835f505fd39498814fc2e38d23a063a76d501fe373b  openpilot/selfdrive/ui/layouts/settings/vehicle_picker.py
PREVIOUS_VEHICLE
  then
    git apply --check "$root/vehicle-passive-upgrade.patch"
    git apply "$root/vehicle-passive-upgrade.patch"
  fi
  # The passive-test picker (fresh or just migrated above) becomes the direct manual selector.
  if sha256sum -c --quiet - >/dev/null 2>&1 <<'PASSIVE_VEHICLE'
b419b40c5e59fdb9dd9cd12720b889af5f3ddf152108fd9080aea306bc599449  openpilot/selfdrive/car/card.py
25124f04bdb49baf74f3b8a1394cd40602e5c45598bf2208ba16e9cf15e581ba  openpilot/selfdrive/car/vehicle_selection.py
fd33e6ebb78f3daab3137369370be81c9c8ccbf9d0eb8c2ed0c51f72682dfa00  openpilot/selfdrive/ui/layouts/settings/vehicle_picker.py
PASSIVE_VEHICLE
  then
    git apply --check "$root/vehicle-sp-upgrade.patch"
    git apply "$root/vehicle-sp-upgrade.patch"
  fi
  # The direct selector with (Torque)/(Angle) suffixes only needs its model names updated.
  if sha256sum -c --quiet - >/dev/null 2>&1 <<'SUFFIX_VEHICLE'
acc55fdf18c395d9b30ee03bb7694339de22142eda9e2e4efe8e3b3b27d5b3f3  openpilot/selfdrive/car/vehicle_selection.py
a92d98406df6abe0ddd0acd0560fa09a2d6382d82f49ff6c5ff04e76a71b07be  openpilot/selfdrive/ui/layouts/settings/vehicle_models.py
SUFFIX_VEHICLE
  then
    git apply --check "$root/vehicle-labels-upgrade.patch"
    git apply "$root/vehicle-labels-upgrade.patch"
  else
    git apply --check "$root/vehicle.patch"
    git apply "$root/vehicle.patch"
  fi
fi
grep -vE '  openpilot/(common/params_keys\.h|selfdrive/ui/layouts/settings/developer\.py)$' "$root/vehicle.sha256" | sha256sum -c - --quiet
# process_config.py is extended later by hooks.patch and verified there.
if ! grep -v '  openpilot/system/manager/process_config\.py$' "$root/observer.sha256" | sha256sum -c - --quiet >/dev/null 2>&1; then
  # An installed observer with the cyan markers only needs the marker colour and size updated.
  if echo '4116c397b61faefef98c3a2cdd4c0a0f25e854b9fc3fd386f98dd75c39a89273  openpilot/selfdrive/ui/onroad/model_renderer.py' | sha256sum -c - --quiet >/dev/null 2>&1; then
    git apply --check "$root/observer-red-upgrade.patch"
    git apply "$root/observer-red-upgrade.patch"
  fi
  # All-red markers (fresh or just migrated above) get the own-lane / other-lane colours.
  if echo 'd667ccd4632e613e82dc35d7e7bd0f0cbbf87fbb388c57e7a844d953ae93be96  openpilot/selfdrive/ui/onroad/model_renderer.py' | sha256sum -c - --quiet >/dev/null 2>&1; then
    git apply --check "$root/observer-lane-upgrade.patch"
    git apply "$root/observer-lane-upgrade.patch"
  fi
  # Lane colours from a fixed 1.8 m band move to the model's own lane lines.
  if echo 'd69acb6d7674fa5d06a5096b850e45671fdb38e8559a3185cae282d17c23adb6  openpilot/selfdrive/ui/onroad/model_renderer.py' | sha256sum -c - --quiet >/dev/null 2>&1; then
    git apply --check "$root/observer-lines-upgrade.patch"
    git apply "$root/observer-lines-upgrade.patch"
  fi
  # Lane lines alone become lane lines, then road edges, then the last measured lane width.
  if echo '8b820eedcfdf53ab73c3a4a4b28c5653966dd9359cb7332138822746352ef32e  openpilot/selfdrive/ui/onroad/model_renderer.py' | sha256sum -c - --quiet >/dev/null 2>&1; then
    git apply --check "$root/observer-edges-upgrade.patch"
    git apply "$root/observer-edges-upgrade.patch"
  fi
  # The observer gains the cut-in prediction (overlay: ars510_cutin.py) and the screen draws its marks.
  if echo '45ab432ac51122f4b115e508024e257d6ec4628303bf8aed61b9215cdc060ee7  openpilot/selfdrive/ui/onroad/model_renderer.py' | sha256sum -c - --quiet >/dev/null 2>&1; then
    git apply --check "$root/observer-cutin-upgrade.patch"
    git apply "$root/observer-cutin-upgrade.patch"
  fi
  # Drawing of the cut-in marks moves out of the stock renderer into the overlay (ars510_cutin_ui.py).
  if echo '0482b66e78472e897f82de7ea062e87f35a5cfcd371cff41bb34acf5b93c9483  openpilot/selfdrive/ui/onroad/model_renderer.py' | sha256sum -c - --quiet >/dev/null 2>&1; then
    git apply --check "$root/observer-mark-upgrade.patch"
    git apply "$root/observer-mark-upgrade.patch"
  fi
  # The sizes of the usual radar markers move to the overlay as well (ars510_cutin_ui.py).
  if echo 'eaaa9e7441cfe581ab3eb700c51fbf13007d61a19ac422829431e3dd38fe2a2b  openpilot/selfdrive/ui/onroad/model_renderer.py' | sha256sum -c - --quiet >/dev/null 2>&1; then
    git apply --check "$root/observer-size-upgrade.patch"
    git apply "$root/observer-size-upgrade.patch"
  else
    git apply --check "$root/observer.patch"
    git apply "$root/observer.patch"
  fi
fi
grep -v '  openpilot/system/manager/process_config\.py$' "$root/observer.sha256" | sha256sum -c - --quiet
if ! sha256sum -c "$root/updater.sha256" --quiet >/dev/null 2>&1; then
  git apply --check "$root/updater.patch"
  git apply "$root/updater.patch"
fi
sha256sum -c "$root/updater.sha256" --quiet
# Driving alerts and offroad notices in Traditional Chinese (display only, logs stay English).
if ! sha256sum -c "$root/alerts-zh.sha256" --quiet >/dev/null 2>&1; then
  if ! grep -v '  openpilot/selfdrive/assets/fonts/' "$root/alerts-zh.sha256" | sha256sum -c - --quiet >/dev/null 2>&1; then
    git apply --check "$root/alerts-zh.patch"
    git apply "$root/alerts-zh.patch"
  fi
  # The stock Traditional Chinese font only holds the characters of the stock UI text;
  # this one adds the characters of the translated alerts and the vehicle picker.
  cp "$root/twassets/NotoSansCJKtc-Regular.otf" openpilot/selfdrive/assets/fonts/
fi
sha256sum -c "$root/alerts-zh.sha256" --quiet
# Hooks: the few lines this branch adds to stock files so that its own modules (overlay/) get called.
# Upgrading the pinned openpilot version means redoing hooks.patch; the overlay files carry over unchanged.
if ! sha256sum -c "$root/hooks.sha256" --quiet >/dev/null 2>&1; then
  # Versions installed before the overlay existed already hold most of these lines: move them over.
  if echo '484241ae5c30e7a808f0a20d911ebe57e28226cea68684ae4d2cd4ea32f8be10  openpilot/selfdrive/ui/layouts/settings/developer.py' | sha256sum -c - --quiet >/dev/null 2>&1; then
    git apply --check "$root/hooks-from-sentry.patch"
    git apply "$root/hooks-from-sentry.patch"
  elif echo '939cfb63cc0f868916606533d9deeb2810852a92b10cbe6cda8ad97628fb466c  openpilot/selfdrive/ui/layouts/settings/developer.py' | sha256sum -c - --quiet >/dev/null 2>&1; then
    git apply --check "$root/hooks-from-farlead.patch"
    git apply "$root/hooks-from-farlead.patch"
  fi
  # The first overlay version (or one just moved over above): the settings hook changes and ArsOptions is added.
  if echo '7668f961cdedca708deb35c93e1ff2c02a7119ce5e9fd3b31db1af8be9aeab86  openpilot/selfdrive/ui/layouts/settings/developer.py' | sha256sum -c - --quiet >/dev/null 2>&1; then
    git apply --check "$root/hooks-options-upgrade.patch"
    git apply "$root/hooks-options-upgrade.patch"
  else
    git apply --check "$root/hooks.patch"
    git apply "$root/hooks.patch"
  fi
fi
sha256sum -c "$root/hooks.sha256" --quiet
# Overlay: this branch's own files, copied as they are. No patch, so changing one of them needs no migration step.
while read -r _ f; do
  if ! cmp -s "$root/overlay/$f" "$f"; then
    mkdir -p "$(dirname "$f")"
    cp "$root/overlay/$f" "$f"
  fi
done < "$root/overlay.sha256"
sha256sum -c "$root/overlay.sha256" --quiet
touch .git/ars510-ready
if [[ "${1:-}" == --prepare-only ]]; then exit 0; fi
if [[ -f .overlay_init ]]; then mv .overlay_init .git/legacy-overlay-init; fi
echo "Launching openpilot 1.0 with ARS510 ACC and RAV4 BSM + Taiwan lab"
exec ./launch_openpilot.sh
