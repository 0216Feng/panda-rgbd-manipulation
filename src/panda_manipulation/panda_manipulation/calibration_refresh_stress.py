"""Explicit simulator-only torque pulse; never unmodified-operation evidence."""
from copy import deepcopy
import json
from . import settling_disturbance as bounded
from .native_calibration_refresh import POLICY as REFRESH

PROFILES=('refresh_y005nm_050ms_v1','refresh_y010nm_050ms_v1','refresh_y015nm_050ms_v1')
KIND='native_refresh_stress_v1'


def spec(profile):
    if profile not in PROFILES:raise ValueError('unknown calibration stress profile')
    torque=(.005,.010,.015)[PROFILES.index(profile)]
    return dict(trigger_step='native_calibration_suffix',delay_s=.01,duration_s=.05,
        force_n=[0.,0.,0.],torque_nm=[0.,torque,0.],target='target_cube')


def fresh_trigger(payload,wall,stamp):
    try:
        return (payload['step']=='native_calibration_suffix' and payload['mode']=='observing'
            and payload['refresh_policy']==REFRESH and payload['phase']=='ATTACHED_LIFT'
            and payload['model_applied'] is False and type(payload['transaction']) is int and payload['transaction']==1
            and type(payload['stamp_ns']) is int and payload['stamp_ns']>0 and type(stamp) is int and stamp>0
            and 0<=bounded.number(wall)-bounded.number(payload['started_monotonic_s'])<=.15
            and -15000000<=stamp-payload['stamp_ns']<=150000000)
    except (ValueError,KeyError,TypeError):return False


class Pulse(bounded.Pulse):
    def __init__(self,profile):
        self.profile=profile;self.spec=spec(profile);self.state='IDLE'
        self.trigger=None;self.armed_wall=self.armed_stamp=self.applied_wall=self.applied_stamp=self.latest=None

    def _event(self,state,wall,stamp,reason=''):
        super()._event(state,wall,stamp,reason)
        self.latest.update(kind=KIND,controlled_intervention=True,unmodified_operation=False)

    def arm(self,payload,wall,stamp):
        if self.state!='IDLE' or not fresh_trigger(payload,wall,stamp):return False
        self.trigger=deepcopy(payload);self.armed_wall=wall;self.armed_stamp=stamp
        self._event('ARMED',wall,stamp);return True


def launch_fixture(context):
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import Node
    get=lambda name,default='none':LaunchConfiguration(name,default=default).perform(context)
    profile=get('calibration_refresh_stress_profile')
    if profile=='none':return []
    if (get('native_calibration_refresh_policy')!=REFRESH or get('payload_settling_policy')!='shared_payload_settling_reset_v2'
            or any(get(k)!='none' for k in ('native_probe_force_profile','native_source_fault_profile','computation_budget_fault_profile','settling_disturbance_profile'))
            or any(get(k,'false').lower()=='true' for k in ('native_hand_cancel_probe','native_arm_cancel_probe'))):
        raise ValueError('stress requires isolated explicit refresh without other faults')
    value=spec(profile)
    return [Node(package='panda_manipulation',executable='physical_disturbance_injector',name='native_refresh_stress_injector',
        output='screen',parameters=[dict(use_sim_time=True,calibration_refresh_stress_profile=profile,
        trigger_step=value['trigger_step'],trigger_delay_s=value['delay_s'],duration_s=value['duration_s'],
        force_frame='world',force_x_n=0.,force_y_n=0.,force_z_n=0.,torque_x_nm=0.,
        torque_y_nm=value['torque_nm'][1],torque_z_nm=0.,target_model_name='target_cube')])]


def report(lines,task,profile):
    events=[];errors=[]
    for line in lines:
        if '[native_refresh_stress_injector]' not in line or '{' not in line:continue
        try:value=json.loads(line[line.index('{'):])
        except ValueError:continue
        if value.get('kind')==KIND:events.append(value)
    try:
        expected=spec(profile)
        if [e['state'] for e in events]!=['ARMED','APPLIED','CLEARED']:raise ValueError('one full stress pulse lifecycle required')
        armed,applied,cleared=events
        for event in events:
            if (event['profile']!=profile or event['spec']!=expected or event['limits']!=bounded.LIMITS
                    or event['controlled_intervention'] is not True or event['unmodified_operation'] is not False
                    or event['measurement_modified'] is not False or event['controller_commanded'] is not False
                    or event['physical_motion_proven'] is not False or event['trigger']!=armed['trigger']):
                raise ValueError('stress provenance or fixed parameters differ')
            bounded.number(event['monotonic_s'])
            if type(event['stamp_ns']) is not int or event['stamp_ns']<=0:raise ValueError('stress clock invalid')
        if not fresh_trigger(armed['trigger'],armed['monotonic_s'],armed['stamp_ns']):raise ValueError('stress trigger stale or wrong transaction')
        for event in (applied,cleared):
            if (event['commanded_torque_world_nm']!=expected['torque_nm'] or event['commanded_force_world_n']!=expected['force_n']
                    or event['commanded_force_frame']!='world'):raise ValueError('published wrench differs from declaration')
        if (not 0<applied['monotonic_s']-armed['monotonic_s']<=.5 or applied['stamp_ns']-armed['stamp_ns']<10000000
                or cleared['reason']!='duration'
                or not 50000000<=cleared['stamp_ns']-applied['stamp_ns']<=150000000
                or not 0<cleared['monotonic_s']-applied['monotonic_s']<=.2):raise ValueError('stress duration/cleanup deadline differs')
        checkpoints=task['calibration_stress_checkpoints']
        if not checkpoints or armed['trigger']!=checkpoints[0]:raise ValueError('stress not bound to actual first calibration checkpoint')
    except (ValueError,KeyError,TypeError,IndexError) as error:errors.append('calibration stress: '+str(error))
    return dict(profile=profile,events=events,injection_errors=errors,command_lifecycle_verified=not errors,
        physical_refresh_proven=False,qualification_input_allowed=False,controlled_intervention=True)
