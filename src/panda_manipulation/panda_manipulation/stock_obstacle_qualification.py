"""Prospective stock-centered qualification only. No old source, task, or gate is reused."""
from copy import deepcopy
from math import isfinite
from . import goal_scene_regression as parent
from .stock_pinch_support import MESH_SHA
from .grasp_selection_bias import OUTSIDE_SCORE
from .outside_grasp import CENTERED

POLICY='centered_stock_obstacle_qualification_v1'
canonical=parent.canonical
envelope=parent.envelope
SOURCE_FILES=parent.SOURCE_FILES
SPEC=dict(candidate=CENTERED,mesh_sha256=MESH_SHA,physical_slots=6,source_slots=3,
    python_selection=OUTSIDE_SCORE,native_selection='native_mtc_complete_solution',
    extra_contact_observer=False,physical_pose_trace=True,no_replacements=True,
    conditional_pregrasp='matched analytical wrist and branch at approach and pick',
    limitations='MTC connects complete stage solutions; Python ranks checked suffixes and stages Cartesian transfer/descent',
    input_qualification_only=True,stable_acceptance_completed=False)


class StockProtocol:
    parent=parent
    def __init__(self,policy,spec):
        self.policy=policy;self.spec=deepcopy(spec)

    def plan(self,commit,family,mode,run_id):
        if (family,mode)!=('obstacle','qualification'):raise ValueError('only three-scene centered obstacle qualification is registered')
        base=self.parent.plan(commit,family,mode,run_id)
        return envelope(dict(base['body'],parent_plan=base,policy=self.policy,stock_workcell=deepcopy(self.spec)),'plan_id')


    def initial_journal(self,frozen):
        b=frozen['body']
        if canonical(frozen)!=canonical(self.plan(b['source_commit'],b['family'],b['mode'],b['run_id'])):
            raise ValueError('centered stock plan differs')
        j=self.parent.initial_journal(b['parent_plan']);j.update(policy=self.policy,plan_id=frozen['plan_id']);return j


    def source_capture_binding(self,frozen,scene_id):
        self.initial_journal(frozen)
        return dict(self.parent.source_capture_binding(frozen['body']['parent_plan'],scene_id),
                    policy=self.policy,plan_id=frozen['plan_id'],candidate=self.spec['candidate'])


    def _binding(self,frozen,value,scene_id):
        if canonical(value['acquisition_binding'])!=canonical(self.source_capture_binding(frozen,scene_id)):
            raise ValueError('missing centered qualification source purpose')
        return dict(value,acquisition_binding=self.parent.source_capture_binding(frozen['body']['parent_plan'],scene_id))


    def validate_binding(self,binding,row,commit,sensor,frozen):
        self.parent.validate_binding(self._binding(frozen,binding,row['scene_id']),row,commit,sensor,frozen['body']['parent_plan'])


    def project(self,frozen,journal):
        self.initial_journal(frozen)
        if journal['policy']!=self.policy or journal['plan_id']!=frozen['plan_id']:raise ValueError('centered journal binding differs')
        p=frozen['body']['parent_plan'];j=deepcopy(journal);j.update(plan_id=p['plan_id'],policy=self.parent.POLICY)
        for row in j['sources']:
            if row['status']=='RECORDED' and row['verdict']['passed']:
                row['verdict']['input_binding']=self._binding(frozen,row['verdict']['input_binding'],row['scene_id'])
        return p,j


    def validate_journal(self,frozen,journal):self.parent.validate_journal(*self.project(frozen,journal))


    def make_corpus(self,frozen,journal,runtime):
        p,j=self.project(frozen,journal);checked=self.parent.make_corpus(p,j,runtime)
        return envelope(dict(checked['body'],policy=self.policy,plan_id=frozen['plan_id'],
            inputs=[deepcopy(row['verdict']['input_binding']) for row in journal['sources']]),'corpus_id')


    def summary(self,frozen,journal):
        value=self.parent.summary(*self.project(frozen,journal));value.update(policy=self.policy,plan_id=frozen['plan_id'])
        return value


_legacy=StockProtocol(POLICY,SPEC)
plan=_legacy.plan
initial_journal=_legacy.initial_journal
source_capture_binding=_legacy.source_capture_binding
validate_binding=_legacy.validate_binding
project=_legacy.project
validate_journal=_legacy.validate_journal
make_corpus=_legacy.make_corpus
summary=_legacy.summary


def task_command(command,backend):
    if backend not in ('python','native'):raise ValueError('unknown centered backend')
    cmd=list(command);i=cmd.index('--grasp-selection-policy')+1
    if cmd[i]!='upright_cost_bias_v1' or '--verify-workcell-fk' in cmd:raise ValueError('base task profile changed')
    cmd[i]=OUTSIDE_SCORE if backend=='python' else 'none'
    return cmd+['--verify-workcell-fk']+(['--outside-branch-proposals','--center-stock-pinch'] if backend=='python'
                                        else ['--native-center-stock-pinch'])


def native_loaded_clearance_errors(events):
    required={'ATTACHED_TRANSFER':'move to place','ATTACHED_DESCENT':'lower object'}
    observed=set()
    for event in events:
        phase=event.get('phase')
        if phase not in required:
            continue
        distance=event.get('minimum_world_clearance_m')
        if (event.get('stage')!=required[phase] or type(distance) not in (float,int)
                or not isfinite(distance) or distance<.005):
            return ['native loaded stage or measured clearance differs']
        if event.get('controller_commanded') is True:
            observed.add(phase)
    return [] if observed==set(required) else ['missing commanded native transfer or descent clearance']


def capture_errors(backend,cfg,t,*,connected=False,directory=None,pitched=False,settled=False,scene_sync=False,envelope_timing=False,origin=False,postplan=False,contact_profile='stock'):
    from .admission_model import installed_descriptions
    from .outside_grasp import branch_queue,upright_readback_errors
    from .native_outside import readback_errors as native_errors
    from .grasp_selection_bias import python_readback_errors as rank_errors
    from .finger_contact_geometry import STOCK,task_contact_profile
    if (not cfg.get('verify_workcell_fk') or cfg.get('finger_contact_profile',STOCK)!=contact_profile
            or task_contact_profile(t)!=contact_profile or cfg.get('observe_probe_contacts')
            or bool(cfg.get('peer_flat_pad_urdf_sha256'))!=(contact_profile!=STOCK and backend=='native')):
        return ['centered qualification model, FK admission or extra observer differs']
    from .outside_grasp import CLEAR_PALM,PITCHED
    if any(r.get('stock_pitch_compensation',False) is not pitched for r in (cfg,t)):
        return ['grasp pitch profile differs']
    if backend=='python' and any(r.get('settled_transfer_handoff',False) is not settled for r in (cfg,t)):
        return ['stationary handoff differs from registered qualification']
    if backend=='python' and any(r.get('require_scene_handoff',False) is not scene_sync for r in (cfg,t)):
        return ['scene handoff differs from registered qualification']
    if backend=='python' and any(r.get('bound_transfer_derivatives',False) is not envelope_timing for r in (cfg,t)):
        return ['transfer envelope differs from registered qualification']
    if backend=='python' and any(r.get('use_scene_origin',False) is not origin for r in (cfg,t)):
        return ['scene producer policy differs from registered qualification']
    variant='native_model_palm_clearance' if backend=='native' else 'model_palm_clearance'
    if any(r.get(variant,False) is not connected for r in (cfg,t)):return ['stock palm clearance policy differs']
    if backend=='python' and any(r.get(k,False) is not connected for r in (cfg,t) for k in ('online_outside_connection','outside_shape_timing')):
        return ['connected planning/time-law profile differs']
    if backend=='python' and any(r.get('outside_release_midpoints',False) is not pitched for r in (cfg,t)):
        return ['release seeds differ from registered qualification']
    if backend=='native':
        if any(r.get('native_postplan_hold',False) is not postplan for r in (cfg,t)):
            return ['native postplan holding profile differs']
        if any(r.get('native_release_midpoints',False) is not pitched for r in (cfg,t)) or (
                pitched and t.get('native_calibrated_floor_screen') is not True):
            return ['native release grid or calibrated floor differs from registered qualification']
        if cfg.get('native_center_stock_pinch') is not True:return ['centered native generator not requested']
        errors=native_errors(t)
        if postplan:
            from .postplan_hold import hold_errors
            errors+=hold_errors(t,require_witness=contact_profile!=STOCK)
        if t['final_state']=='SUCCESS':
            from .geometry import PoseSpec,Quaternion,Vector3
            from .controlled_target_snapshot import target_pose
            from .shared_grasp_candidates import shared_payload
            from .shared_nominal_geometry import POLICY as GEOMETRY
            goal=PoseSpec('panda_link0',Vector3(*cfg['place_position']),Quaternion(0.,0.,0.,1.))
            contract=shared_payload(target_pose(t['controlled_target_snapshot']),goal,GEOMETRY)['shared_grasp_contract']
            _,expected=branch_queue(contract,t['start_scene_admission'],installed_descriptions(contact_profile)[0],
                                    center_stock=True,clear_palm=connected,release_midpoints=pitched,pitched=pitched,
                                    contact_profile=contact_profile)
            ids={f"{PITCHED if pitched else CLEAR_PALM if connected else CENTERED}_w{row['wrist']}_b{row['branch']}" for row in t['native_outside_branches']
                 if not row['release'] and row['pregrasp_matched']}
            if ids!=set(expected['candidate_ids']):errors.append('native eligible kinematic inventory differs from common contract')
            if connected:
                errors+=native_loaded_clearance_errors(t['command_clearance_events'])
        return errors
    if (not cfg.get('outside_branch_proposals') or not cfg.get('center_stock_pinch') or not t.get('outside_branch_proposals')):
        return ['centered Python generator not requested or not active']
    errors=upright_readback_errors(t)+rank_errors(t,OUTSIDE_SCORE)
    if connected:
        from .outside_route import readback_errors
        errors+=readback_errors(t,directory/'outside_timing')
        for e in t['private_prediction_events']:
            if e.get('service')=='/verify_outside_cartesian_segment' and e['source_acquisition_report']['valid']:
                m=e.get('outside_clearance',{})
                if not m.get('minimum_m',0.)>=.005 or m.get('samples')!=2*e['outside_reference']['knots']-1:
                    errors.append('missing outside segment clearance evidence');break
    if t.get('outside_branch_receipt') is not None or t['final_state']=='SUCCESS':
        _,expected=branch_queue(t['shared_grasp_contract'],t['start_scene_admission'],installed_descriptions(contact_profile)[0],
                                center_stock=True,clear_palm=connected,release_midpoints=pitched,pitched=pitched,
                                contact_profile=contact_profile)
        if canonical(expected)!=canonical(t['outside_branch_receipt']):errors.append('Python online centered branches do not replay')
    return errors
