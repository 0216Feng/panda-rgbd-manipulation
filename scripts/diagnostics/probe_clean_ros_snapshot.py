"""Read a signed historical Jazzy snapshot in isolation; do not reconfigure APT or install a package."""
import argparse
from email.parser import Parser
from hashlib import sha256
import gzip
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile

STATE=Path('/var/tmp/panda-jazzy-clean-preflight')
FPR='4B63CF8FDE49746E98FA01DDAD19BAB3CBF125EA'
VENDOR='ros-jazzy-gz-sim-vendor'
REFERENCE={VENDOR:'0.0.10-1noble.20260318.175144',
           'ros-jazzy-moveit-core':'2.12.4-1noble.20260412.053952'}
CFG='./opt/ros/jazzy/opt/gz_sim_vendor/lib/cmake/gz-sim8/gz-sim8-config-version.cmake'


def require(ok,message):
    if not ok:raise ValueError(message)


def fetch(url,out):
    require(not out.exists(),'refusing to replace '+out.name)
    subprocess.run(['curl','--proto','=http,https','--fail','--show-error','--silent','--location',
                    '--connect-timeout','15','--max-time','480',url,'-o',str(out)],check=True)


def verified(path,digest,size):
    require(re.fullmatch(r'[0-9a-f]{64}',digest) and path.stat().st_size==int(size)
            and sha256(path.read_bytes()).hexdigest()==digest,'signed digest or size differs: '+path.name)


def probe(date):
    require(os.environ.get('WSL_DISTRO_NAME')=='PandaJazzyAudit' and os.geteuid()==0
            and (STATE/'resolve.ok').is_file(),'independent resolved userland required')
    require(re.fullmatch(r'\d{4}-\d{2}-\d{2}',date),'use an exact snapshot date')
    out=Path(tempfile.mkdtemp(prefix='snapshot-'+date+'.',dir=STATE));print(out,flush=True)
    phase='snapshot key'
    try:
        fetch('https://keyserver.ubuntu.com/pks/lookup?op=get&search=0x'+FPR,out/'key.asc')
        gnupg=out/'gnupg';gnupg.mkdir(mode=0o700)
        gpg=['gpg','--homedir',str(gnupg),'--batch']
        keys=subprocess.check_output([*gpg,'--with-colons','--show-keys',str(out/'key.asc')],text=True).splitlines()
        require(sum(k.startswith('pub:') for k in keys)==1 and next(k for k in keys if k.startswith('fpr:')).split(':')[9]==FPR,
                'wrong snapshot signing key')
        subprocess.run([*gpg,'--dearmor','--output',str(out/'snapshot.gpg'),str(out/'key.asc')],check=True)
        phase='signed snapshot index';origin=f'http://snapshots.ros.org/jazzy/{date}/ubuntu'
        fetch(origin+'/dists/noble/InRelease',out/'InRelease')
        subprocess.run(['gpgv','--homedir',str(gnupg),'--keyring',str(out/'snapshot.gpg'),'--output',str(out/'Release'),
                        str(out/'InRelease')],check=True)
        rel=Parser().parsestr((out/'Release').read_text())
        require(rel['Origin']=='ROS' and rel['Label']==f'jazzy/{date}/ubuntu noble' and rel['Codename']=='noble',
                'signed release identity differs')
        index='main/binary-amd64/Packages.gz'
        sha,size,_=next(line.split() for line in rel['SHA256'].splitlines() if line.split()[-1:]==[index])
        fetch(origin+'/dists/noble/'+index,out/'Packages.gz');verified(out/'Packages.gz',sha,size)
        rows={}
        for stanza in gzip.decompress((out/'Packages.gz').read_bytes()).decode().strip().split('\n\n'):
            if stanza.splitlines()[0].removeprefix('Package: ') not in REFERENCE:continue
            vals=Parser().parsestr(stanza);name=vals['Package']
            require(name not in rows and vals['Architecture']=='amd64','ambiguous snapshot package')
            rows[name]={k:vals[k] for k in ('Version','SHA256','Filename','Size')}
        require(set(rows)==set(REFERENCE),'missing required snapshot package')
        phase='vendor package';pkg=rows[VENDOR];path=pkg['Filename']
        require(re.fullmatch(r'pool/[A-Za-z0-9_./+~-]+\.deb',path) and '..' not in Path(path).parts,'invalid package path')
        fetch(origin+'/'+path,out/'vendor.deb');verified(out/'vendor.deb',pkg['SHA256'],pkg['Size'])
        # Read the packaged CMake file without executing maintainer scripts or installing the SDK.
        with (out/'sdk.cmake').open('xb') as f, subprocess.Popen(['dpkg-deb','--fsys-tarfile',str(out/'vendor.deb')],stdout=subprocess.PIPE) as proc:
            extracted=subprocess.run(['tar','-xOf','-',CFG],stdin=proc.stdout,stdout=f)
            proc.stdout.close()
            require(proc.wait()==0 and extracted.returncode==0,'SDK package extraction failed')
        sdk,=re.findall(r'^set\(PACKAGE_VERSION "(\d+\.\d+\.\d+)"\)$',(out/'sdk.cmake').read_text(),re.M)
        result=dict(snapshot=date,suite='noble',architecture='amd64',key_fingerprint=FPR,signed_index_sha256=sha,
                    packages=rows,sdk=sdk,sdk_exact=(sdk=='8.11.0'),
                    reference_versions_match={k:rows[k]['Version']==v for k,v in REFERENCE.items()},
                    installed=False,clean_build_verified=False,gate_closed=False)
        (out/'result.json').write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps(result),flush=True)
        return int(not result['sdk_exact'] or not all(result['reference_versions_match'].values()))
    except Exception as e:
        (out/'failure.json').write_text(json.dumps(dict(phase=phase,reason=str(e),installed=False))+'\n')
        raise


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('date');a=p.parse_args()
    raise SystemExit(probe(a.date))
