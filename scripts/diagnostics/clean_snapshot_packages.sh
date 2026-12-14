#!/usr/bin/env bash
# Prepare alternate APT inputs and install dependencies exclusively in the release-audit guest.
set -euo pipefail
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin LC_ALL=C DEBIAN_FRONTEND=noninteractive
umask 077
state=/var/tmp/panda-jazzy-clean-preflight
[[ ${WSL_DISTRO_NAME:-} == PandaJazzyAudit && $(id -u) == 0 && -f $state/resolve.ok &&
   -z ${AMENT_PREFIX_PATH:-} && -z ${CMAKE_PREFIX_PATH:-} ]] || { echo 'wrong guest or inherited overlay' >&2;exit 2; }
[[ $(cat "$state/machine.sha256") == "$(sha256sum /etc/machine-id)" ]] || exit 2
phase=${1:-}; src=${2:-}
[[ $phase == resolve || $phase == install || $phase == resume ]] || { echo 'expected resolve, install or resume' >&2;exit 2; }
[[ ! -e $state/snapshot-$phase.ok ]] || { echo 'completed phase exists' >&2;exit 2; }
attempt=$(mktemp -d "$state/snapshot-$phase.XXXXXXXX");echo "$attempt";cd "$attempt"
trap 'printf "%s\n" "$?" > exit_code' EXIT
conf=/etc/apt/panda-jazzy-audit
export APT_CONFIG="$conf/apt.conf"
if [[ $phase == resolve ]]; then
  [[ ${src%/*} == "$state" && ${src##*/} == snapshot-2026-04-13.* && ! -L $src ]] || exit 2
  python3 - "$src" <<'PY'
from hashlib import sha256
import json,sys
from pathlib import Path
p=Path(sys.argv[1]);r=json.loads((p/'result.json').read_bytes())
assert r['snapshot']=='2026-04-13' and r['sdk_exact'] and all(r['reference_versions_match'].values())
assert sha256((p/'Packages.gz').read_bytes()).hexdigest()==r['signed_index_sha256']=='a36ea9b75877c702437a9229618d242018ea946f5aa3282c552bf0f3e624f6fe'
PY
  fpr=$(gpg --homedir "$src/gnupg" --batch --with-colons --show-keys "$src/snapshot.gpg" | awk -F: '$1=="fpr"{print $10;exit}')
  [[ $fpr == 4B63CF8FDE49746E98FA01DDAD19BAB3CBF125EA ]] || exit 2
  install -d -m 0755 "$conf" "$conf/sources"
  install -m 0644 "$src/snapshot.gpg" "$conf/snapshot.gpg"
  ln -sfn /etc/apt/sources.list.d/ubuntu.sources "$conf/sources/ubuntu.sources"
  printf '%s\n' 'Types: deb' 'URIs: http://snapshots.ros.org/jazzy/2026-04-13/ubuntu' 'Suites: noble' \
    'Components: main' 'Architectures: amd64' "Signed-By: $conf/snapshot.gpg" > "$conf/sources/ros.sources"
  install -d -m 0755 /var/lib/apt/lists-panda-jazzy-audit
  printf '%s\n' 'Dir::Etc::sourcelist "/dev/null";' "Dir::Etc::sourceparts \"$conf/sources\";" \
    'Dir::State::lists "/var/lib/apt/lists-panda-jazzy-audit";' > "$APT_CONFIG"
  chmod 0644 "$conf/sources/ros.sources" "$APT_CONFIG"
else
  [[ -f $state/snapshot-resolve.ok && -f $APT_CONFIG ]] || exit 2
fi
apt=(apt-get -o APT::Update::Error-Mode=any -o Acquire::Retries=1 -o Acquire::http::Timeout=30)
vendor='ros-jazzy-gz-sim-vendor=0.0.10-1noble.20260318.175144'
moveit='ros-jazzy-moveit-core=2.12.4-1noble.20260412.053952'
packages=(build-essential cmake git python3-opencv python3-pytest python3-rosdep python3-colcon-common-extensions python3-vcstool
  ros-jazzy-ros-base ros-jazzy-moveit ros-jazzy-gz-ros2-control ros-jazzy-ros-gz
  ros-jazzy-moveit-task-constructor-core ros-jazzy-moveit-resources-panda-moveit-config ros-jazzy-ros2-controllers
  "$vendor" "$moveit")
if [[ $phase == resolve ]]; then
  "${apt[@]}" update > update.log 2>&1
  apt-cache policy ros-jazzy-gz-sim-vendor ros-jazzy-moveit-core > candidates.txt
  grep -q 'snapshots.ros.org/jazzy/2026-04-13/ubuntu' candidates.txt
  if grep -q 'packages.ros.org' candidates.txt; then echo 'main ROS origin leaked into signed snapshot resolution';exit 1;fi
  for spec in "$vendor" "$moveit"; do
    [[ $(apt-cache policy "${spec%%=*}" | awk '$1=="Candidate:"{print $2}') == "${spec#*=}" ]] || exit 1
  done
fi
if [[ $phase == resume ]]; then
  [[ ${src%/*} == "$state" && ${src##*/} == snapshot-install.* && ! -L $src && ! -e $state/snapshot-install.ok ]] || exit 2
  prior=$(cat "$state/snapshot-resolve.ok")
  cmp "$src/resolution.txt" "$prior/resolution.txt"
  sha256sum "$src/resolution.txt" "$src/install.log" > interrupted.sha256
  if pgrep -x apt-get >/dev/null || pgrep -x dpkg >/dev/null; then echo 'package manager is still running';exit 2;fi
  dpkg --configure -a > configure.log 2>&1
fi
"${apt[@]}" -s --no-install-recommends install "${packages[@]}" > resolution.txt 2>&1
if [[ $phase != resolve ]]; then
  prior=$(cat "$state/snapshot-resolve.ok")
  offline=()
  if [[ $phase == resume ]]; then
    python3 - "$prior/resolution.txt" <<'PY'
from pathlib import Path
import re,sys
def versions(path):
    rows=Path(path).read_text().splitlines()
    if any(s.startswith(('Remv ','Purg ')) for s in rows):
        raise SystemExit('removal in APT plan')
    result={}
    for s in rows:
        if s.startswith('Inst '):
            match=re.match(r'Inst (\S+)(?: \[[^\]]+\])? \((\S+)',s)
            if not match:raise SystemExit('unrecognized package row: '+s)
            result[match[1]]=match[2]
    return result
original,remaining=versions(sys.argv[1]),versions('resolution.txt')
if not remaining.items() <= original.items():
    raise SystemExit('remaining package versions differ from frozen plan')
Path('expected.tsv').write_text(''.join(f'{k}\t{v}\n' for k,v in original.items()))
print(f'Resuming {len(remaining)} of {len(original)} pinned package entries.')
PY
    offline=(--no-download)
  else
    cmp "$prior/resolution.txt" resolution.txt || { echo 'dependency resolution changed; not installing' >&2;exit 1; }
  fi
  "${apt[@]}" install -y --no-install-recommends "${offline[@]}" "${packages[@]}" > install.log 2>&1
  dpkg --audit > dpkg-audit.log
  [[ ! -s dpkg-audit.log ]] || exit 2
  if [[ $phase == resume ]]; then
    while IFS=$'\t' read -r pkg ver; do
      [[ $(dpkg-query -W -f='${Version} ${db:Status-Status}' "$pkg") == "$ver installed" ]] ||
        { echo "installed version/status differs: $pkg";exit 1; }
    done < expected.tsv
  fi
  dpkg-query -W -f='${binary:Package}\t${Version}\n' > installed.tsv
  sdk=/opt/ros/jazzy/opt/gz_sim_vendor/lib/cmake/gz-sim8/gz-sim8-config-version.cmake
  grep -Fxq 'set(PACKAGE_VERSION "8.11.0")' "$sdk"
fi
if [[ $phase == resume ]]; then
  printf '%s\n' "$attempt" > "$state/snapshot-install.ok"
fi
printf '%s\n' "$attempt" > "$state/snapshot-$phase.ok"
echo "Completed snapshot $phase; no build or test credit."
