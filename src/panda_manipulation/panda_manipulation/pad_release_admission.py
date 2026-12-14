"""Bind the complete same-source qualification set to a formal pad run."""
from copy import deepcopy
from pathlib import Path
import re

from . import bounded_obstacle_qualification as bounded, regression_scene, resumable_experiment as flow
from .random_regression import envelope
from .arm_stop_clock import POLICY as STOP_CLOCK_POLICY
from .qualified_python_success import runtime_policy as python_success_policy


POLICY='flat_pad_release_admission_v1'
QUAL_COUNTS={'obstacle':6,'fixed':2,'random':6,'stop':2}
FORMAL_COUNTS={'fixed':20,'random':60,'obstacle':60,'stop':20}


def digest_ok(value,length=64):
    return isinstance(value,str) and re.fullmatch('[0-9a-f]{'+str(length)+'}',value) is not None


def well_formed_ref(value):
    return (isinstance(value,dict) and set(value)=={'directory','plan_id','head_event_id'}
            and isinstance(value['directory'],str) and Path(value['directory']).is_absolute()
            and digest_ok(value['plan_id']) and digest_ok(value['head_event_id']))


def seal(runtime,references):
    regression_scene.world_options(runtime)
    python_success_policy(runtime)
    if (runtime.get('dirty')!='' or not digest_ok(runtime.get('source_commit'),40)
            or runtime.get(bounded.PAD_STOP_CLOCK_KEY)!=STOP_CLOCK_POLICY
            or any(not digest_ok(runtime.get(key)) for key in (bounded.PAD_MODEL_KEY,bounded.PAD_SPAWN_KEY))):
        raise ValueError('formal pad admission requires clean source, both models and the observed stop clock policy')
    if (not isinstance(references,dict) or set(references)!=set(QUAL_COUNTS)
            or not all(well_formed_ref(ref) for ref in references.values())
            or any(len({ref[key] for ref in references.values()})!=4 for key in ('directory','plan_id','head_event_id'))):
        raise ValueError('formal pad admission requires four distinct qualification receipts')
    return envelope(dict(policy=POLICY,source_commit=runtime['source_commit'],runtime_sha256=flow.digest(runtime),
                         qualification_receipts=deepcopy(references),formal_slots=dict(FORMAL_COUNTS)), 'admission_id')


def validate(certificate,runtime):
    if not isinstance(certificate,dict) or not isinstance(certificate.get('body'),dict):
        raise ValueError('immutable formal pad admission required')
    refs=certificate['body'].get('qualification_receipts')
    if certificate!=seal(runtime,refs):
        raise ValueError('formal pad admission source/runtime or evidence differs')
    return refs
