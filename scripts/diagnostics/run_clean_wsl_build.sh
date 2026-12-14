#!/usr/bin/env bash
# Run the existing supervised software acceptance inside the separately provisioned guest.
set -euo pipefail
umask 077
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin LC_ALL=C.UTF-8
state=/var/tmp/panda-jazzy-clean-preflight
rev=${1:-}
[[ ${WSL_DISTRO_NAME:-} == PandaJazzyAudit && $(id -u) == 0 && $rev =~ ^[a-f0-9]{40}$ &&
   -f $state/snapshot-install.ok && -f $state/rosdep-$rev.ok &&
   -z ${AMENT_PREFIX_PATH:-} && -z ${CMAKE_PREFIX_PATH:-} ]] || exit 2
[[ $(cat "$state/machine.sha256") == "$(sha256sum /etc/machine-id)" ]] || exit 2
[[ ! -e $state/software-$rev.ok ]] || { echo 'software check already passed';exit 2; }
attempt=$(mktemp -d "$state/software-$rev.XXXXXXXX");echo "$attempt"
trap 'printf "%s\n" "$?" > "$attempt/exit_code"' EXIT
home=/home/panda-audit
checkout=$(cat "$state/checkout-$rev.ok")
ws=$(cat "$checkout/checkout-path")
[[ $ws == "$home/source-$rev-"* ]] || exit 2
run_id=${attempt##*.};out=$ws/artifacts/runs/clean-wsl-$run_id
as_user() { runuser -u panda-audit -- env -i HOME="$home" USER=panda-audit PATH=/usr/bin:/bin LANG=C.UTF-8 PYTHONNOUSERSITE=1 \
    bash --noprofile --norc -c 'cd "$1"; shift; exec "$@"' bash "$ws" "$@"; }
[[ $(findmnt -n -o FSTYPE --target "$ws") == ext4 && $(as_user git rev-parse HEAD) == "$rev" &&
   -z $(as_user git status --porcelain) && ! -e $ws/.git/objects/info/alternates ]] || exit 2
grep -Fxq 'set(PACKAGE_VERSION "8.11.0")' /opt/ros/jazzy/opt/gz_sim_vendor/lib/cmake/gz-sim8/gz-sim8-config-version.cmake
dpkg-query -W -f='${binary:Package}\t${Version}\n' > "$attempt/packages-before.tsv"
printf '%s\n' "$out" > "$attempt/output"
as_user /usr/bin/python3 scripts/run_isolated_software_check.py --output-dir "$out" --jobs 2 --execute \
  > "$attempt/software.log" 2>&1
dpkg-query -W -f='${binary:Package}\t${Version}\n' > "$attempt/packages-after.tsv"
cmp "$attempt/packages-before.tsv" "$attempt/packages-after.tsv"
python3 - "$out" "$rev" <<'PY'
import json,sys
from pathlib import Path
d=Path(sys.argv[1]);commit=sys.argv[2]
def read(name):return json.loads((d/name).read_text())
r=read('result.json');w=read('worker_result.json');p=read('installed_prefixes.json')
assert r['final_state']==w['final_state']=='SUCCESS' and r['source_commit']==w['source_commit']==commit
assert [x['stage'] for x in w['reports']]==['build','prefixes','test','test_result','graph']
assert all(x['return_code']==0 and not x['cancelled'] and not x['cleanup']['forced']
           and not x['cleanup']['remaining'] for x in w['reports'])
assert len(p['prefixes'])==3 and r['same_host_fresh_workspace_verified']
print('Build, installed prefixes, tests and installed ROS graph verified in the independent guest.')
PY
printf '%s\n' "$attempt" > "$state/software-$rev.ok"
