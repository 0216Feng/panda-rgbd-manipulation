#!/usr/bin/env bash
# Inspect a package authenticated by the new userland's signed APT index without installing it.
set -euo pipefail
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin LC_ALL=C
umask 077
state=/var/tmp/panda-jazzy-clean-preflight
[[ ${WSL_DISTRO_NAME:-} == PandaJazzyAudit && $(id -u) == 0 && -f $state/resolve.ok && ! -f $state/sdk.ok ]] ||
  { echo 'expected independent resolved userland and a new SDK probe' >&2; exit 2; }
(cd "$state" && sha256sum -c initial.sha256 >/dev/null)
[[ $(cat "$state/machine.sha256") == "$(sha256sum /etc/machine-id)" ]] || exit 2
attempt=$(mktemp -d "$state/sdk.XXXXXXXX");echo "$attempt";cd "$attempt"
trap 'printf "%s\n" "$?" > exit_code' EXIT
pkg=ros-jazzy-gz-sim-vendor
apt-cache policy "$pkg" > candidates.txt
version=$(awk '$1=="Candidate:" {print $2}' candidates.txt)
[[ -n $version && $version != '(none)' ]] || exit 2
apt-cache show "$pkg=$version" > package.txt
if [[ ${1:-} == --mirror-tuna ]]; then
  path=$(awk '/^Filename:/{print $2;exit}' package.txt)
  [[ $path =~ ^pool/main/r/ros-jazzy-gz-sim-vendor/[A-Za-z0-9._+-]+_amd64\.deb$ ]] || exit 2
  # Transport only. The digest below still comes from the independently verified upstream APT index.
  curl --proto '=https' --tlsv1.2 -fLsS --max-time 90 "https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu/$path" \
    -o "./${path##*/}" 2> download.log
elif [[ $# == 0 ]]; then
  apt-get -o Acquire::Retries=1 -o Acquire::http::Timeout=30 download "$pkg=$version" > download.log 2>&1
else
  echo 'unsupported transport' >&2;exit 2
fi
shopt -s nullglob; deb=(./*.deb)
[[ ${#deb[@]} == 1 && $(dpkg-deb -f "${deb[0]}" Version) == "$version" ]] || exit 2
hash=$(awk '/^SHA256:/{print $2;exit}' package.txt)
printf '%s  %s\n' "$hash" "${deb[0]}" | sha256sum -c -
cfg=./opt/ros/jazzy/opt/gz_sim_vendor/lib/cmake/gz-sim8/gz-sim8-config-version.cmake
dpkg-deb --fsys-tarfile "${deb[0]}" | tar -xOf - "$cfg" > sdk.cmake
actual=$(sed -nE 's/^set\(PACKAGE_VERSION "([0-9]+\.[0-9]+\.[0-9]+)"\)$/\1/p' sdk.cmake)
[[ $actual =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || { echo 'missing unique literal SDK version' >&2;exit 2; }
printf 'deb_version=%s\ndeb_sha256=%s\nsdk_version=%s\nrequired=8.11.0\n' "$version" "$hash" "$actual" | tee verdict.txt
[[ $actual == 8.11.0 ]] || { echo 'refused: exact SDK prerequisite not available from selected candidate' >&2; exit 1; }
printf '%s\n' "$attempt" > "$state/sdk.ok"
