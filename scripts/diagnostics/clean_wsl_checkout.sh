#!/usr/bin/env bash
# Independent local Git objects, clean HOME, native Linux checkout, pinned rosdep input.
set -euo pipefail
umask 077
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin LC_ALL=C.UTF-8 DEBIAN_FRONTEND=noninteractive
state=/var/tmp/panda-jazzy-clean-preflight
[[ ${WSL_DISTRO_NAME:-} == PandaJazzyAudit && $(id -u) == 0 && -f $state/snapshot-install.ok ]] || exit 2
[[ $(cat "$state/machine.sha256") == "$(sha256sum /etc/machine-id)" ]] || exit 2
phase=${1:-};rev=${2:-}
[[ $rev =~ ^[0-9a-f]{40}$ && $phase =~ ^(checkout|rosdep)$ ]] || exit 2
[[ ! -e $state/$phase-$rev.ok ]] || { echo "completed $phase already exists" >&2;exit 2; }
attempt=$(mktemp -d "$state/$phase-$rev.XXXXXXXX");echo "$attempt";cd "$attempt"
trap 'printf "%s\n" "$?" > exit_code' EXIT
export APT_CONFIG=/etc/apt/panda-jazzy-audit/apt.conf
user=panda-audit;home=/home/$user
as_user() { runuser -u "$user" -- env -i HOME="$home" USER="$user" PATH="$PATH" LANG=C.UTF-8 \
    sh -c 'cd "$HOME" && exec "$@"' sh "$@"; }
if [[ $phase == checkout ]]; then
  src=${3:-}
  ws=$home/source-$rev-${attempt##*.}
  [[ $src == /mnt/* && -d $src/.git && ! -e $ws ]] || exit 2
  if ! id "$user" >/dev/null 2>&1; then useradd --create-home --shell /bin/bash "$user";fi
  [[ $(getent passwd "$user" | cut -d: -f6) == "$home" && $(id -u "$user") != 0 ]] || exit 2
  as_user git init -q "$ws"
  # Git does not forward command-line safe.directory to its file:// upload-pack child.
  [[ $src != *"'"* && "$src" == "$(realpath -- "$src")" ]] || exit 2
  as_user git -C "$ws" fetch --no-tags --upload-pack="git -c 'safe.directory=$src/.git' upload-pack" \
    "file://$src" "$rev" > fetch.log 2>&1
  as_user git -C "$ws" -c advice.detachedHead=false checkout --detach FETCH_HEAD > checkout.log 2>&1
  [[ $(as_user git -C "$ws" rev-parse HEAD) == "$rev" && ! -e $ws/.git/objects/info/alternates &&
     ! -e $ws/install && ! -e $ws/build && ! -e $ws/log && $(findmnt -n -o FSTYPE --target "$ws") == ext4 &&
     -z $(as_user git -C "$ws" status --porcelain) ]] || exit 2
  printf '%s\n' "$ws" > checkout-path
else
  checkout=$(cat "$state/checkout-$rev.ok")
  ws=$(cat "$checkout/checkout-path")
  [[ $ws == "$home/source-$rev-"* && $(as_user git -C "$ws" rev-parse HEAD) == "$rev" &&
     -z $(as_user git -C "$ws" status --porcelain) ]] || exit 2
  # gdb is used by the Linux debugger integration test, but is not a rosdep key.
  debugger=$(apt-cache policy gdb | awk '$1=="Candidate:"{print $2}')
  [[ -n $debugger && $debugger != '(none)' ]] || exit 2
  apt-get -s --no-install-recommends install "gdb=$debugger" > debugger-plan.log 2>&1
  apt-get -o Acquire::Retries=1 -o Acquire::http::Timeout=30 install -y --no-install-recommends \
    "gdb=$debugger" > debugger-install.log 2>&1
  tag=d124a7698aafdf19e1920436b4ec2d3b76e3fec2
  base=https://raw.githubusercontent.com/ros/rosdistro/$tag
  export ROSDEP_SOURCE_PATH="$attempt/sources" ROSDISTRO_INDEX_URL="$base/index-v4.yaml" ROS_HOME="$attempt/ros-home"
  mkdir "$ROSDEP_SOURCE_PATH" "$ROS_HOME"
  printf 'yaml %s/rosdep/%s.yaml\n' "$base" base "$base" python "$base" ruby > "$ROSDEP_SOURCE_PATH/20-pinned.list"
  rosdep update --rosdistro jazzy > rosdep-update.log 2>&1
  set +u;source /opt/ros/jazzy/setup.bash;set -u
  rosdep install --simulate --rosdistro jazzy --from-paths "$ws/src" --ignore-src > rosdep-plan.log 2>&1
  rosdep install -y --rosdistro jazzy --from-paths "$ws/src" --ignore-src > rosdep-install.log 2>&1
  rosdep check --rosdistro jazzy --from-paths "$ws/src" --ignore-src > rosdep-check.log 2>&1
  dpkg-query -W -f='${binary:Package}\t${Version}\n' > installed.tsv
fi
printf '%s\n' "$attempt" > "$state/$phase-$rev.ok"
echo "Completed clean $phase for $rev; build/tests/graph are separate."
