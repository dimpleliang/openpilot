#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
cd "$root"
op=5df3948e31e94c423a7402d06a19d7c3cf64383d
dbc=66b4002800e30b0ca28f91f73e7dd872da147c76
echo 'bd3cb78638b40be3a39ab861919226d37c73ddee3249ecd855cbf0348224bad5  ARS510.patch' | sha256sum -c -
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
touch .git/ars510-ready
echo "Launching openpilot 1.0 with ARS510 ACC target decoder"
exec ./launch_openpilot.sh
