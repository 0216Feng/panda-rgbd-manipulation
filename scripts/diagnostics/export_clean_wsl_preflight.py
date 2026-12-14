"""Export package and SDK provenance only, never a clean-build verdict."""
import argparse
from hashlib import sha256
import json
import os
import re
from pathlib import Path
import xml.etree.ElementTree as ET

STATE=Path('/var/tmp/panda-jazzy-clean-preflight')


def require(ok,message):
    if not ok:raise ValueError(message)


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def software(commit):
    require(re.fullmatch(r'[a-f0-9]{40}',commit),'invalid commit')
    entry=STATE/('software-'+commit+'.ok')
    folder=Path(entry.read_text().strip())
    require(folder.parent==STATE and folder.name.startswith('software-'+commit+'.') and
            (folder/'exit_code').read_text().strip()=='0','software launcher not complete')
    root=Path((folder/'output').read_text().strip())
    require(root.is_relative_to('/home/panda-audit') and root.is_dir(),'not an independent Linux checkout')
    get=lambda name: json.loads((root/name).read_bytes())
    plan=get('plan.json')
    r,w,p=map(get,('result.json','worker_result.json','installed_prefixes.json'))
    require(r['final_state']==w['final_state']=='SUCCESS' and
            r['source_commit']==w['source_commit']==plan['body']['source_commit']==commit and
            r['same_host_fresh_workspace_verified'] and not r['physical_execution_verified'],'invalid software outcome')
    packages=['panda_manipulation','panda_manipulation_cpp','panda_gazebo_sensors']
    require(plan['body']['packages']==packages and set(p['prefixes'])==set(packages),'installed package coverage')
    stages=w['reports']
    require([s['stage'] for s in stages]==['build','prefixes','test','test_result','graph'],'incomplete stage inventory')
    require(all(s['return_code']==0 and not s['cancelled'] and not s['cleanup']['forced'] and
                not s['cleanup']['remaining'] and not s['cleanup'].get('visibility_error') for s in stages),
            'stage exit or cleanup not verified')
    graphs=list((root/'graph').rglob('result.json'))
    require(len(graphs)==1,'missing or ambiguous graph result')
    graph=json.loads(graphs[0].read_bytes())
    require(graph['final_state']=='SUCCESS' and graph['scope']=='synthetic_pose_ros_wiring_only' and
            graph['shutdown']['verified'] and not graph['physical_execution_verified'],'invalid graph outcome')
    test_index={}
    checkout=Path(plan['body']['source_root'])
    for file in sorted((checkout/'build').rglob('*.xml')):
        # Include only reported test XML, not arbitrary model/package XML stored in the build.
        if 'test_results' not in file.parts and file.name!='pytest.xml':continue
        node=ET.parse(file).getroot()
        if node.tag not in ('testsuite','testsuites'):continue
        suites=[node] if node.tag=='testsuite' else node.findall('testsuite')
        counts={k:sum(int(s.get(k,'0')) for s in suites) for k in ('tests','failures','errors','skipped')}
        require(counts['failures']==counts['errors']==0,'nonpassing XML: '+file.name)
        test_index[file.relative_to(checkout).as_posix()]=dict(counts,sha256=digest(file))
    require(test_index and any(v['tests']>0 for v in test_index.values()),'missing test XML')
    before,after=(digest(folder/(name+'.tsv')) for name in ('packages-before','packages-after'))
    require(before==after,'package manifest changed during validation')
    report=dict(commit=commit,plan_id=plan['plan_id'],package_inventory_sha256=before,packages=packages,
                build_passed=True,tests_passed=True,installed_graph_passed=True,graph_sha256=digest(graphs[0]),
                stage_return_codes={s['stage']:s['return_code'] for s in stages},
                source_bytes_result_sha256=digest(root/'result.json'),sensor_binary_sha256=p['sensor_sha256'],
                test_xml=test_index,physical_execution_verified=False,
                scope='Independent Ubuntu 24.04 WSL2 userland; shared WSL kernel; synthetic installed ROS graph, no physics.')
    verifier=root/'installed-verifier/result.json'
    if verifier.is_file():
        v=json.loads(verifier.read_bytes())
        verdicts=v['verdicts']
        require(v['session_jobs']==len(verdicts)==3 and v['commands_sent']==0 and v['physical_test'] is False and
                verdicts[0]==verdicts[2]=='OPEN 0 0 0' and verdicts[1].startswith('OPEN 0 1 1 obstacle_block/'),
                'installed verifier did not recognize the changed collision scene')
        binary=Path(v['installation'])
        require(binary.is_relative_to(checkout/'install/panda_manipulation_cpp') and
                digest(binary)==v['checker_sha256'],'verifier binary is outside the frozen installation')
        report['installed_verifier']=dict(checker_sha256=v['checker_sha256'],result_sha256=digest(verifier),
            cases=['clear','collision_detected','clear'],commands_sent=0,physical_test=False)
    return report


def failed_software(attempt):
    require(attempt.parent==STATE and attempt.name.startswith('software-') and
            (attempt/'exit_code').read_text().strip()!='0','not a failed guest attempt')
    root=Path((attempt/'output').read_text().strip())
    r=json.loads((root/'result.json').read_bytes())
    w=json.loads((root/'worker_result.json').read_bytes())
    require(r['final_state']==w['final_state']=='FAILED' and r['source_commit']==w['source_commit']
            and r['failed_stage']=='test' and not (root/'graph.log').exists(),'unexpected failed stage')
    stages=w['reports']
    require([s['stage'] for s in stages]==['build','prefixes'] and all(s['return_code']==0 for s in stages),
            'build prefixes were not verified')
    xml=root/'checkout/build/panda_manipulation/pytest.xml'
    tests=ET.parse(xml).getroot().find('testsuite')
    cases=list(tests.findall('testcase'))
    failures=[c for c in cases if c.find('failure') is not None or c.find('error') is not None]
    skipped=[c for c in cases if c.find('skipped') is not None]
    classes={}
    for c in failures:
        key=c.get('classname','').rsplit('.',1)[-1]
        classes[key]=classes.get(key,0)+1
    require(failures and len(cases)==int(tests.attrib['tests']),'invalid failure inventory')
    return dict(commit=r['source_commit'],build_passed=True,installed_prefixes_passed=True,
                failed_stage='test',python_total=len(cases),python_passed=len(cases)-len(failures)-len(skipped),
                python_failed=len(failures),python_skipped=len(skipped),failing_modules=classes,
                test_xml_sha256=digest(xml),result_sha256=digest(root/'result.json'),
                test_log_sha256=digest(root/'test.log'),installed_graph_run=False,gate_closed=False)


def report():
    require(os.environ.get('WSL_DISTRO_NAME')=='PandaJazzyAudit','not the audit userland')
    names=[]
    for line in (STATE/'initial.sha256').read_text().splitlines():
        h,name=line.split('  ',1)
        require(name in ('pristine.tsv','os-release','machine.sha256') and digest(STATE/name)==h,'initial inventory changed')
        names.append(name)
    require(sorted(names)==['machine.sha256','os-release','pristine.tsv'],'incomplete initial manifest')
    require((STATE/'machine.sha256').read_text().split()[0]==digest(Path('/etc/machine-id')),'different userland')
    pkgs=[s.split('\t') for s in (STATE/'pristine.tsv').read_text().splitlines()]
    require(pkgs and all(len(row)==3 for row in pkgs) and not any(row[0].startswith('ros-jazzy-') for row in pkgs),'not a pristine ROS inventory')
    osrel=dict(s.split('=',1) for s in (STATE/'os-release').read_text().splitlines() if '=' in s)
    data=dict(policy='separate_noble_userland_preflight_v1',ubuntu=osrel['VERSION_ID'].strip('"'),
              description=osrel['PRETTY_NAME'].strip('"'),initial_package_records=len(pkgs),initial_jazzy_packages=0,
              package_inventory_sha256=digest(STATE/'pristine.tsv'),stages={},clean_build_verified=False,
              tests_verified=False,installed_graph_verified=False,stable_gate_awarded=False)
    for stage in ('inventory','repository','resolve','sdk'):
        tries=sorted(STATE.glob(stage+'.*'))
        outcomes=[int((p/'exit_code').read_text()) if (p/'exit_code').is_file() else None for p in tries if p.is_dir()]
        marker=STATE/(stage+'.ok');success=marker.is_file()
        if success:
            folder=Path(marker.read_text().strip())
            require(folder in tries and (folder/'exit_code').read_text().strip()=='0','invalid phase marker')
        data['stages'][stage]=dict(passed=success,attempt_exit_codes=outcomes)
        if stage=='repository' and success:
            deb,=folder.glob('ros2-apt-source*.deb')
            require(digest(deb)=='f31d84adf5054c7d60ded0e82c0f776a77ea33af53d08f40b9ad7c94cca55296','bootstrap package changed')
            data.update(repository_bootstrap=deb.name,bootstrap_sha256=digest(deb))
        if stage=='resolve' and success:
            rows=(folder/'resolution.txt').read_text().splitlines()
            data.update(simulated_package_installs=sum(s.startswith('Inst ') for s in rows),
                        candidates_sha256=digest(folder/'candidates.txt'),resolution_sha256=digest(folder/'resolution.txt'))
    versions=[]
    for v in sorted(STATE.glob('sdk.*/verdict.txt')):
        vals=dict(line.split('=',1) for line in v.read_text().splitlines() if '=' in line)
        require(set(vals)=={'deb_version','deb_sha256','sdk_version','required'} and vals['required']=='8.11.0','invalid SDK probe')
        deb,=v.parent.glob('*.deb');require(vals['deb_sha256']==digest(deb),'candidate package bytes differ')
        versions_in_config=re.findall(r'^set\(PACKAGE_VERSION "(\d+\.\d+\.\d+)"\)$',(v.parent/'sdk.cmake').read_text(),re.M)
        require(versions_in_config==[vals['sdk_version']],'SDK verdict differs from extracted literal version')
        versions.append(vals)
    data['sdk_verdicts']=versions
    snaps=[]
    for path in sorted(STATE.glob('snapshot-????-??-??.*/result.json')):
        r=json.loads(path.read_bytes())
        require(digest(path.parent/'Packages.gz')==r['signed_index_sha256'] and
                digest(path.parent/'vendor.deb')==r['packages']['ros-jazzy-gz-sim-vendor']['SHA256'],'snapshot bytes differ')
        snaps.append(r)
    data['snapshots']=snaps
    for phase in ('resolve','install'):
        marker=STATE/('snapshot-'+phase+'.ok')
        if not marker.exists():continue
        attempt=Path(marker.read_text().strip())
        require(attempt.parent==STATE and (attempt/'exit_code').read_text().strip()=='0','missing snapshot phase exit')
        records=(attempt/'resolution.txt').read_text().splitlines()
        value=dict(passed=True,package_installs=sum(s.startswith('Inst ') for s in records),
                   resolution_sha256=digest(attempt/'resolution.txt'))
        if phase=='install':value['installed_packages_sha256']=digest(attempt/'installed.tsv')
        if phase=='install' and (attempt/'interrupted.sha256').is_file():
            want=(STATE/'snapshot-resolve.ok').read_text().strip()
            value['resumed_from_same_plan']=digest(Path(want)/'resolution.txt') in (attempt/'interrupted.sha256').read_text()
            require(value['resumed_from_same_plan'] and (attempt/'dpkg-audit.log').stat().st_size==0,
                    'resume did not verify original plan and healthy dpkg')
            value['original_plan_versions_verified']=len((attempt/'expected.tsv').read_text().splitlines())
            value['original_install_completed']=False
        data['stages']['snapshot-'+phase]=value
    return data


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path);p.add_argument('--software-commit')
    p.add_argument('--failed-software',type=Path);a=p.parse_args()
    value=report()
    if a.software_commit:
        value.update(software=software(a.software_commit),clean_build_verified=True,tests_verified=True,installed_graph_verified=True)
    if a.failed_software:value['failed_software']=failed_software(a.failed_software)
    if a.output:
        with a.output.open('x',encoding='utf-8',newline='\n') as f:json.dump(value,f,indent=2);f.write('\n')
    print(json.dumps(value))
