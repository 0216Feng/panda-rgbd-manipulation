#!/usr/bin/env bash
# Only the separate, named release-audit distribution may be provisioned here.
set -euo pipefail
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin LC_ALL=C DEBIAN_FRONTEND=noninteractive
umask 077
die() { printf '%s\n' "$*" >&2; exit 2; }
[[ ${WSL_DISTRO_NAME:-} == PandaJazzyAudit && $(id -u) == 0 ]] || die 'use root inside PandaJazzyAudit only'
[[ -z ${AMENT_PREFIX_PATH:-} && -z ${CMAKE_PREFIX_PATH:-} && -z ${PYTHONPATH:-} ]] || die 'unexpected inherited overlay'
source /etc/os-release
[[ $ID == ubuntu && $VERSION_ID == 24.04 && $VERSION_CODENAME == noble && $(dpkg --print-architecture) == amd64 ]] ||
  die 'Ubuntu Noble amd64 required'
[[ $(findmnt -n -o FSTYPE --target /var/tmp) == ext4 ]] || die 'private Linux storage required'
state=/var/tmp/panda-jazzy-clean-preflight
stage=${1:-}
key_version=1.3.0
key_sha=f31d84adf5054c7d60ded0e82c0f776a77ea33af53d08f40b9ad7c94cca55296
key_deb=ros2-apt-source_${key_version}.noble_all.deb
apt=(apt-get -o Acquire::Retries=1 -o Acquire::http::Timeout=25 -o Acquire::https::Timeout=25 -o APT::Update::Error-Mode=any)
case $stage in
  inventory)
    [[ ! -e $state && ! -e /opt/ros && ! -e /etc/ros ]] || die 'initial empty ROS userland not established'
    mkdir "$state"
    ;;
  repository|resolve)
    [[ -f $state/inventory.ok ]] || die 'missing original pre-install inventory'
    (cd "$state" && sha256sum -c initial.sha256 >/dev/null) || die 'inventory changed'
    [[ $(cat "$state/machine.sha256") == "$(sha256sum /etc/machine-id)" ]] || die 'distribution identity changed'
    ;;
  *) die 'usage: clean_wsl_preflight.sh inventory|repository|resolve' ;;
esac
[[ ! -e $state/$stage.ok ]] || die "completed phase already exists: $stage"
attempt=$(mktemp -d "$state/$stage.XXXXXXXX")
printf '%s\n' "$attempt"
trap 'printf "%s\n" "$?" > "$attempt/exit_code"' EXIT
cd /
case $stage in
  inventory)
    dpkg-query -W -f='${binary:Package}\t${Version}\t${db:Status-Status}\n' > "$state/pristine.tsv"
    if grep -q '^ros-jazzy-' "$state/pristine.tsv"; then die 'Jazzy packages preinstalled'; fi
    cp /etc/os-release "$state/os-release"
    sha256sum /etc/machine-id > "$state/machine.sha256"
    (cd "$state" && sha256sum pristine.tsv os-release machine.sha256 > initial.sha256)
    ;;
  repository)
    # Use the signed Ubuntu sources of the new image; never copy the development host's sources or libraries.
    "${apt[@]}" update > "$attempt/ubuntu-update.log" 2>&1
    "${apt[@]}" install -y --no-install-recommends ca-certificates curl > "$attempt/bootstrap-tools.log" 2>&1
    curl --proto '=https' --fail --show-error --silent --location --max-time 90 \
      "https://github.com/ros-infrastructure/ros-apt-source/releases/download/$key_version/$key_deb" -o "$attempt/$key_deb"
    printf '%s  %s\n' "$key_sha" "$attempt/$key_deb" | sha256sum -c -
    [[ $(dpkg-deb -f "$attempt/$key_deb" Package) == ros2-apt-source ]] || die 'unexpected package name'
    dpkg -i "$attempt/$key_deb" > "$attempt/install-source.log" 2>&1
    "${apt[@]}" update > "$attempt/ros-update.log" 2>&1
    ;;
  resolve)
    [[ -f $state/repository.ok ]] || die 'signed repository not initialized'
    packages=(ros-jazzy-ros-base ros-dev-tools ros-jazzy-moveit ros-jazzy-gz-sim-vendor ros-jazzy-gz-ros2-control
      ros-jazzy-moveit-task-constructor-core ros-jazzy-moveit-resources-panda-moveit-config ros-jazzy-ros2-controllers)
    apt-cache policy "${packages[@]}" > "$attempt/candidates.txt"
    "${apt[@]}" -s --no-install-recommends install "${packages[@]}" > "$attempt/resolution.txt" 2>&1
    sha256sum "$attempt/candidates.txt" "$attempt/resolution.txt"
    ;;
esac
printf '%s\n' "$attempt" > "$state/$stage.ok"
printf 'Completed %s; not a clean build/test/graph acceptance.\n' "$stage"
