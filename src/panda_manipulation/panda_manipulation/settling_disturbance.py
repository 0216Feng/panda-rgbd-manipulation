"""Explicit simulation-only pulse; commands are not proof of physical motion."""
from copy import deepcopy
from math import isfinite
import json

from .payload_settling_reset import POLICY as SETTLING_POLICY

PROFILE='settling_x025n_050ms_v1'
HAND_PROFILE='settling_hand_y025n_050ms_v1'
PROFILES=(PROFILE,HAND_PROFILE)
SPEC=dict(trigger_step='payload_settling',delay_s=.25,duration_s=.05,
    force_n=[.25,0.,0.],target='target_cube')
LIMITS=dict(maximum_trigger_age_s=.15,maximum_future_stamp_ns=15000000,
    maximum_apply_wall_delay_s=.5,maximum_force_wall_s=.2)


def spec(profile):
    if profile==PROFILE:return deepcopy(SPEC)
    if profile==HAND_PROFILE:return dict(deepcopy(SPEC),force_n=[0.,.25,0.],force_frame='panda_hand')
    raise ValueError('unknown settling disturbance profile')


def hand_force_projection(profile,parent,child,rotation,transform_stamp_ns,sampled_stamp_ns):
    if profile!=HAND_PROFILE or parent!='world' or child!='panda_hand':
        raise ValueError('hand force projection frame/profile differs')
    for stamp in (transform_stamp_ns,sampled_stamp_ns):
        if type(stamp) is not int or stamp<=0:raise ValueError('hand force projection timestamp invalid')
    age=sampled_stamp_ns-transform_stamp_ns
    if not -LIMITS['maximum_future_stamp_ns']<=age<=150000000:
        raise ValueError('hand force projection is stale or future')
    from .execution_scene_readback import _pose
    from .geometry import Quaternion,Vector3,rotate_vector
    _pose(dict(position=dict(x=0.,y=0.,z=0.),orientation=rotation))
    local=spec(profile)['force_n']
    vector=rotate_vector(Vector3(*local),Quaternion(*(rotation[k] for k in ('x','y','z','w'))))
    return dict(policy='hand_axis_force_projection_v1',source_frame=child,target_frame=parent,
        rotation=deepcopy(rotation),transform_stamp_ns=transform_stamp_ns,sampled_stamp_ns=sampled_stamp_ns,
        force_in_hand_n=local,force_world_n=[vector.x,vector.y,vector.z],
        application_target='target_cube',application_point_modified=False,translation_applied=False)


def require_profile(profile,settling_policy,conflicting=False):
    if profile=='none':return
    spec(profile)
    if settling_policy!=SETTLING_POLICY or conflicting:
        raise ValueError('settling disturbance requires isolated v2 observation without other faults or route diagnostics')


def launch_fixture(context):
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import Node
    profile=LaunchConfiguration('settling_disturbance_profile',default='none').perform(context)
    if profile=='none':return []
    conflict=any(LaunchConfiguration(name,default='false').perform(context).lower()=='true'
        for name in ('recovery_probe_disturbance','enable_physical_disturbance','native_hand_cancel_probe','native_arm_cancel_probe'))
    conflict=conflict or any(LaunchConfiguration(name,default='none').perform(context)!='none'
        for name in ('native_probe_force_profile','native_source_fault_profile','computation_budget_fault_profile'))
    require_profile(profile,LaunchConfiguration('payload_settling_policy').perform(context),conflict)
    value=spec(profile)
    return [Node(package='panda_manipulation',executable='physical_disturbance_injector',
        name='settling_disturbance_injector',output='screen',parameters=[dict(use_sim_time=True,
            settling_disturbance_profile=profile,trigger_step=value['trigger_step'],
            force_frame=value.get('force_frame','world'),
            trigger_delay_s=value['delay_s'],duration_s=value['duration_s'],target_model_name=value['target'],
            force_x_n=value['force_n'][0],force_y_n=value['force_n'][1],force_z_n=value['force_n'][2])])]


def number(value):
    if type(value) not in (int,float) or not isfinite(value):
        raise ValueError('nonfinite settling disturbance clock')
    return value


def fresh_trigger(payload,wall_s,stamp_ns):
    try:
        age=number(wall_s)-number(payload['started_monotonic_s'])
        if (type(stamp_ns) is not int or stamp_ns<=0 or type(payload['stamp_ns']) is not int
                or payload['stamp_ns']<=0):return False
        delta=stamp_ns-payload['stamp_ns']
        return (payload['step']=='payload_settling' and payload['mode']=='observing'
            and payload['settling_policy']==SETTLING_POLICY
            and type(payload['transaction']) is int and payload['transaction']==1
            and 0.<=age<=LIMITS['maximum_trigger_age_s']
            and -LIMITS['maximum_future_stamp_ns']<=delta<=150000000)
    except (ValueError,KeyError,TypeError,AttributeError):return False


class Pulse:
    def __init__(self,profile):
        self.profile=profile;self.spec=spec(profile);self.state='IDLE'
        self.trigger=None;self.armed_wall=None;self.armed_stamp=None
        self.applied_wall=None;self.applied_stamp=None;self.latest=None

    def _event(self,state,wall,stamp,reason=''):
        self.state=state
        self.latest=dict(kind='settling_disturbance_v1',profile=self.profile,state=state,
            spec=deepcopy(self.spec),limits=deepcopy(LIMITS),trigger=deepcopy(self.trigger),
            monotonic_s=wall,stamp_ns=stamp,reason=reason,
            measurement_modified=False,controller_commanded=False,
            physical_motion_proven=False)

    def arm(self,payload,wall,stamp):
        if self.state!='IDLE' or not fresh_trigger(payload,wall,stamp):return False
        self.trigger=deepcopy(payload);self.armed_wall=wall;self.armed_stamp=stamp
        self._event('ARMED',wall,stamp);return True

    def tick(self,wall,stamp):
        if self.state in ('IDLE','CLEARED','ABORTED'):return None
        number(wall)
        if type(stamp) is not int or stamp<=0:
            if self.state=='APPLIED':self._event('CLEARED',wall,stamp,'invalid_sim_clock');return 'CLEAR'
            self._event('ABORTED',wall,stamp,'invalid_sim_clock');return 'ABORT'
        if wall<self.armed_wall or stamp<self.armed_stamp:
            if self.state=='APPLIED':self._event('CLEARED',wall,stamp,'clock_reordered');return 'CLEAR'
            self._event('ABORTED',wall,stamp,'clock_reordered');return 'ABORT'
        if self.state=='ARMED':
            if wall-self.armed_wall>LIMITS['maximum_apply_wall_delay_s']:
                self._event('ABORTED',wall,stamp,'apply_wall_deadline');return 'ABORT'
            if (stamp-self.armed_stamp)*1e-9<self.spec['delay_s']:return None
            self.applied_wall=wall;self.applied_stamp=stamp
            self._event('APPLIED',wall,stamp);return 'APPLY'
        if wall<self.applied_wall or stamp<self.applied_stamp:
            self._event('CLEARED',wall,stamp,'clock_reordered');return 'CLEAR'
        if wall-self.applied_wall>=LIMITS['maximum_force_wall_s']:
            self._event('CLEARED',wall,stamp,'force_wall_deadline');return 'CLEAR'
        if (stamp-self.applied_stamp)*1e-9>=self.spec['duration_s']:
            self._event('CLEARED',wall,stamp,'duration');return 'CLEAR'
        return None

    def shutdown(self,wall,stamp):
        if self.state=='APPLIED':
            self._event('CLEARED',number(wall),stamp,'shutdown');return 'CLEAR'
        if self.state=='ARMED':self._event('ABORTED',number(wall),stamp,'shutdown')
        return None

    def cancel_unpublished_application(self,wall,stamp,reason):
        if self.state!='APPLIED':raise ValueError('pulse application was not pending')
        self._event('ABORTED',number(wall),stamp,reason)


def events_from_lines(lines):
    events=[]
    for line in lines:
        if '[settling_disturbance_injector]' not in line or '{' not in line:continue
        try:value=json.loads(line[line.index('{'):])
        except json.JSONDecodeError:continue
        if isinstance(value,dict) and value.get('kind')=='settling_disturbance_v1':events.append(value)
    return events


def report(lines,task,profile):
    events=events_from_lines(lines);errors=[]
    observed=False;admitted=False
    try:
        expected=spec(profile)
        if [e['state'] for e in events]!=['ARMED','APPLIED','CLEARED']:
            raise ValueError('one complete settling pulse lifecycle was not observed')
        for event in events:
            if (event['profile']!=profile or event['spec']!=expected or event['limits']!=LIMITS
                    or event['measurement_modified'] is not False or event['controller_commanded'] is not False
                    or event['physical_motion_proven'] is not False):
                raise ValueError('settling pulse contract or provenance differs')
            number(event['monotonic_s'])
            force=event['spec']['force_n']
            if not isinstance(force,list) or len(force)!=3:
                raise ValueError('settling pulse force shape differs')
            for component in force:number(component)
            if type(event['stamp_ns']) is not int or event['stamp_ns']<=0:
                raise ValueError('settling pulse simulation clock missing')
        armed,applied,cleared=events
        if profile==HAND_PROFILE:
            if (armed.get('force_projection') is not None or armed.get('commanded_force_world_n') is not None
                    or armed.get('commanded_force_frame') is not None):
                raise ValueError('hand projection was not sampled at application')
            projected=applied['force_projection']
            expected_projection=hand_force_projection(profile,projected['target_frame'],projected['source_frame'],
                projected['rotation'],projected['transform_stamp_ns'],projected['sampled_stamp_ns'])
            for vector in (applied['commanded_force_world_n'],cleared.get('commanded_force_world_n')):
                if not isinstance(vector,list) or len(vector)!=3:raise ValueError('world force shape differs')
                for component in vector:number(component)
            if (projected!=expected_projection or cleared.get('force_projection')!=projected
                    or projected['sampled_stamp_ns']!=applied['stamp_ns']
                    or applied['commanded_force_world_n']!=projected['force_world_n']
                    or cleared.get('commanded_force_world_n')!=applied['commanded_force_world_n']
                    or applied.get('commanded_force_frame')!='world' or cleared.get('commanded_force_frame')!='world'):
                raise ValueError('applied hand-axis projection differs from its raw TF')
        if not fresh_trigger(armed['trigger'],armed['monotonic_s'],armed['stamp_ns']):
            raise ValueError('settling pulse trigger is stale or not the first v2 observation')
        if any(e['trigger']!=armed['trigger'] for e in events):
            raise ValueError('settling pulse trigger changed')
        if (not 0.<applied['monotonic_s']-armed['monotonic_s']<=LIMITS['maximum_apply_wall_delay_s']
                or applied['stamp_ns']-armed['stamp_ns']<250000000
                or cleared['reason']!='duration'
                or not 50000000<=cleared['stamp_ns']-applied['stamp_ns']<=150000000
                or not 0.<cleared['monotonic_s']-applied['monotonic_s']<=LIMITS['maximum_force_wall_s']):
            raise ValueError('settling pulse missed its declared duration or wall lease')
        window=task['payload_settling_events'][0]
        if task['payload_settling_policy']!=SETTLING_POLICY or window['started_monotonic_s']!=armed['trigger']['started_monotonic_s']:
            raise ValueError('settling pulse is not bound to the runtime observation')
        from .payload_settling_reset import event_errors
        if window.get('accepted') is True:
            if event_errors(window):raise ValueError('settling admission does not replay')
            observed=any(row.get('ready') is False and row.get('reset_reason')=='finite_speed'
                and applied['monotonic_s']<=row['observed_monotonic_s']<=cleared['monotonic_s']+.15
                for row in window['observations'])
            admitted=observed and window['completed_monotonic_s']>=cleared['monotonic_s']
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError) as error:
        errors.append('settling disturbance: '+str(error))
    return dict(profile=profile,events=events,injection_errors=errors,injection_verified=not errors,
        measured_motion_reset_observed=observed,reset_then_admitted=admitted,
        pipeline_state=task.get('final_state'),causal_improvement_proven=False)


def report_errors(value):
    errors=list(value['injection_errors'])
    if not value['reset_then_admitted']:
        errors.append('declared settling disturbance did not exercise an admitted finite-motion reset')
    return errors
