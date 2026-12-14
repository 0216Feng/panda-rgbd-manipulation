"""Explicit new-input/sensor protocol; original cohort counts/limits/order retained."""
from copy import deepcopy
from hashlib import sha256
import json
import re
from . import regression_cohorts as original
from . import fixed_regression as base

POLICY='release_candidate_regression_v2'
RUNNER_POLICY='frozen_sensor_fixed_regression_v2'
SPEC=deepcopy(original.SPEC)
SPEC.update(policy=POLICY,
    fixed_snapshot_id='b37302d2ead81535ab38bf4989844a6d2507edc22be6a0a75df1907ef2a947f8',
    fixed_world_sha256='9062d121a992fd9d6b0c9a77a665887df8378d0f9d2b71040e6752c127f782c1',
    base_world_sha256=original.SPEC['fixed_world_sha256'],
    sensor_implementation='serialized',sensor_binding='absolute_sdf',
    sdk_sha256='13a84480024cf3c2565c547d64101e5be3d0c2d6ba8c885b5c8275e03ceb1b24',
    sensor_sha256='c7f04de5711fe2bd62631330abe1893b85ec0eba2d3a92b9c89884ec6caeacc5',
    source_capture_commit='5a156dd5a9cf95c77bf966dd2db95573897db5a6',
    candidate_source_commit='2896d77d9b333240e360d021d9a2ceaa7c99e06a',
    actual_untraced_owned_sensor_map_required=True)


def canonical(value):
    return json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False)


def protocol_manifest():
    body=original.protocol_manifest()['body']
    body['spec']=deepcopy(SPEC)
    body.update(predecessor_policy=original.POLICY,predecessor_protocol_unchanged=True,
        sensor_map_scope='one owned untraced map in capture loop, not a motion interlock',
        input_acquisition='new action-free RGB-D source for explicit derived world; changed random/obstacle worlds still require new acquisition',
        random_and_obstacle_adapters_ready=False)
    return dict(manifest_id=sha256(json.dumps(body,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest(),body=body)


def validate_context(context,snapshot):
    if canonical(context)!=canonical(protocol_manifest()):raise ValueError('sensor regression protocol differs')
    if snapshot['snapshot_id']!=SPEC['fixed_snapshot_id'] or snapshot['body']['world_sha256']!=SPEC['fixed_world_sha256']:
        raise ValueError('new sensor snapshot/world differs')
    return deepcopy(SPEC)


def plan(source_commit,snapshot):
    if not re.fullmatch(r'[0-9a-f]{40}',source_commit):raise ValueError('exact committed source required')
    validate_context(protocol_manifest(),snapshot)
    body=dict(policy=RUNNER_POLICY,protocol=protocol_manifest(),source_commit=source_commit,
        snapshot_id=snapshot['snapshot_id'],world_sha256=SPEC['fixed_world_sha256'],
        cases=original.matrix('fixed'),debugger_enabled=False,replacements_allowed=False,
        execution_qualification_required=True,stable_acceptance_completed=False)
    return dict(plan_id=sha256(json.dumps(body,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest(),body=body)


def initial_journal(frozen):
    if canonical(frozen)!=canonical(plan(frozen['body']['source_commit'],dict(snapshot_id=frozen['body']['snapshot_id'],
                                                     body=dict(world_sha256=frozen['body']['world_sha256'])))):
        raise ValueError('new sensor plan changed after freezing')
    return [dict(case,status='UNRUN',verdict=None) for case in frozen['body']['cases']]


def command(case,output,snapshot_file,executable):
    return base.command(case,output,snapshot_file,executable)+[
        '--sensor-implementation',SPEC['sensor_implementation'],'--sensor-binding',SPEC['sensor_binding']]


def summary(journal):
    report=base.summary(journal)
    report.update(policy=RUNNER_POLICY,protocol_id=protocol_manifest()['manifest_id'],
                  snapshot_id=SPEC['fixed_snapshot_id'],world_sha256=SPEC['fixed_world_sha256'])
    return report


def reports(journal):
    csv,markdown=base.reports(journal)
    markdown=markdown.replace('# Frozen Fixed Regression','# Explicit Sensor Fixed Regression v2',1)
    return csv,markdown+'\n\nProtocol: '+POLICY+'. New input/sensor identity, original counts and limits. Old protocol unchanged.\n'


def execute(frozen,journal,**callbacks):
    if canonical(journal)!=canonical(initial_journal(frozen)):raise ValueError('existing sensor cohort cannot be resumed or replaced')
    _,halt=base.execute_fixed_cases(frozen['body']['cases'],journal,**callbacks)
    return summary(journal),halt
