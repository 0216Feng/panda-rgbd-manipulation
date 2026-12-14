"""Readback of actual IK consistency-vector application; never a task success override."""
from math import isfinite
from hashlib import sha256
import json
import re
import xml.etree.ElementTree as ET

POLICY='panda_joint7_consistency_0p05_v1'
SURVEY_POLICY='consistent_wrist_endpoint_survey_v3'
WINDOW=.05
ARM=[f'panda_joint{i}' for i in range(1,8)]
FINGERS=['panda_finger_joint1','panda_finger_joint2']
MODEL_SOURCE_KEY='src/panda_manipulation/urdf/panda_balanced.urdf.xacro'


def number(value):return type(value) in (int,float) and isfinite(value)


def source_position_domains(xml):
    """Actual URDF domains, separate from conservative trajectory quality metrics."""
    root=ET.fromstring(xml);lower=[];upper=[]
    if root.tag!='robot':raise ValueError('source model root is not robot')
    for name in ARM:
        matches=root.findall(f"joint[@name='{name}']")
        if len(matches)!=1 or matches[0].get('type')!='revolute':raise ValueError('source arm joint missing/ambiguous')
        joint=matches[0];limits=joint.findall('limit');safeties=joint.findall('safety_controller')
        if len(limits)!=1 or len(safeties)>1:raise ValueError('source arm limits missing/ambiguous')
        limit=limits[0]
        if limit.get('lower') is None or limit.get('upper') is None:raise ValueError('source hard bound missing')
        low,high=float(limit.get('lower')),float(limit.get('upper'))
        if not number(low) or not number(high) or low>=high:raise ValueError('source hard limits malformed')
        safety=safeties[0] if safeties else None
        if safety is not None:
            if safety.get('soft_lower_limit') is None or safety.get('soft_upper_limit') is None:
                raise ValueError('source safety bound missing')
            soft_low=float(safety.get('soft_lower_limit'));soft_high=float(safety.get('soft_upper_limit'))
            if not number(soft_low) or not number(soft_high) or soft_low>=soft_high:
                raise ValueError('source safety limits malformed')
            low,high=max(low,soft_low),min(high,soft_high)
        if low>=high:raise ValueError('source hard/safety intersection empty')
        lower.append(low);upper.append(high)
    return dict(policy='source_urdf_position_domains_v1',joint_names=list(ARM),lower_bounds=lower,upper_bounds=upper)


def model_domains(model):
    if (model['policy']!='source_panda_wrist_chain_v1' or model['source_key']!=MODEL_SOURCE_KEY
            or not isinstance(model['source_sha256'],str) or not re.fullmatch('[0-9a-f]{64}',model['source_sha256'])):
        raise ValueError('positive consistency requires a source-bound model')
    value=model['variable_domains']
    if value['policy']!='source_urdf_position_domains_v1' or value['joint_names']!=ARM:
        raise ValueError('source variable-domain policy/order differs')
    lower,upper=value['lower_bounds'],value['upper_bounds']
    if (not isinstance(lower,list) or not isinstance(upper,list) or len(lower)!=7 or len(upper)!=7
            or any(not number(v) for v in lower+upper) or any(a>=b for a,b in zip(lower,upper))):
        raise ValueError('source variable-domain bounds malformed')
    return lower,upper


def source_model_errors(model,xml):
    try:
        model_domains(model)
        if (model['source_sha256']!=sha256(xml).hexdigest()
                or json.dumps(model['variable_domains'],sort_keys=True,allow_nan=False)!=
                    json.dumps(source_position_domains(xml),sort_keys=True,allow_nan=False)):
            raise ValueError('variable domains differ from exact registered source XML')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,ET.ParseError) as error:
        return ['IK source-model binding: '+str(error)]


def observation(response):
    applied=response.ik_consistency_applied;available=response.ik_consistency_solution_available
    seed=response.ik_consistency_seed_joint7;solution=response.ik_consistency_solution_joint7
    delta=response.ik_consistency_solution_delta_rad
    if any(not number(v) for v in (seed,solution,delta)):raise ValueError('nonfinite or malformed consistency transport scalar')
    if not applied and seed!=0.:raise ValueError('unapplied consistency transport has invented seed')
    if not available and (solution!=0. or delta!=0.):raise ValueError('unavailable consistency transport has invented solution')
    return dict(policy=POLICY,applied=applied,seed_joint7=seed if applied else None,
        lower_bounds=list(response.ik_consistency_lower_bounds),upper_bounds=list(response.ik_consistency_upper_bounds),
        limits=list(response.ik_consistency_limits),solution_available=available,
        solution_joint7=solution if available else None,solution_delta_rad=delta if available else None,
        verified=response.ik_consistency_verified)


def errors(value,request,audit,ik_available,returned_joint7=None,model=None):
    try:
        window=request.get('ik_joint7_consistency_rad',0.)
        if (not number(window) or window not in (0.,WINDOW) or value['policy']!=POLICY
                or any(type(value[key]) is not bool for key in ('applied','solution_available','verified'))):
            raise ValueError('consistency policy/window or boolean type differs')
        if window==0.:
            if (value['applied'] or value['solution_available'] or value['verified']
                    or any(value[key] for key in ('lower_bounds','upper_bounds','limits'))
                    or any(value[key] is not None for key in ('seed_joint7','solution_joint7','solution_delta_rad'))):
                raise ValueError('disabled consistency contains invented observations')
            return []
        if (type(request['mode']) is not int or request['mode']!=0 or request['phase']!='ATTACHED_DESCENT'
                or request['source_phase']!='READY_WORLD' or value['applied'] is not ik_available):
            raise ValueError('consistency mode/phase/application differs')
        if not value['applied']:
            if audit['valid'] is True or audit.get('failure_stage') in ('ik','ik_consistency'):
                raise ValueError('solver result lacks its required consistency application')
            if (value['solution_available'] or value['verified'] or value['seed_joint7'] is not None
                    or value['limits'] or value['lower_bounds'] or value['upper_bounds']):
                raise ValueError('consistency was not applied before solver evidence')
            return []
        lower,upper=model_domains(model)
        for key,expected in (('lower_bounds',lower),('upper_bounds',upper),
                ('limits',[b-a for a,b in zip(lower,upper)][:6]+[WINDOW])):
            actual=value[key]
            if (not isinstance(actual,list) or len(actual)!=7 or any(not number(v) for v in actual)
                    or any(abs(v-e)>1e-8 for v,e in zip(actual,expected))):
                raise ValueError('actual model consistency vector differs from original full joint domains')
        joints=request['start_state']['joint_state'];names=joints['name'];positions=joints['position']
        if len(names)!=9 or set(names)!=set(ARM+FINGERS) or len(positions)!=9 or any(not number(v) for v in positions):
            raise ValueError('consistency actual request seed incomplete')
        seed=dict(zip(names,positions))['panda_joint7']
        if not number(value['seed_joint7']) or abs(seed-value['seed_joint7'])>1e-12:
            raise ValueError('consistency source seed differs from actual request')
        span=upper[6]-lower[6]
        if min(seed-WINDOW-lower[6],upper[6]-seed-WINDOW)/span<.01:
            raise ValueError('consistency neighborhood violates original joint margin')
        if value['solution_available']:
            solution=value['solution_joint7'];delta=value['solution_delta_rad']
            if (not number(solution) or not number(delta) or delta<0.
                    or abs(delta-abs(solution-seed))>1e-12 or value['verified'] is not (delta<=WINDOW)
                    or not value['verified'] or audit['valid'] is not True):
                raise ValueError('returned IK violated its requested wrist consistency')
            if returned_joint7 is not None and (not number(returned_joint7) or abs(solution-returned_joint7)>1e-12):
                raise ValueError('consistency scalar differs from actual returned RobotState')
        elif (value['solution_joint7'] is not None or value['solution_delta_rad'] is not None
                or value['verified'] or audit['valid'] is True):
            raise ValueError('consistency solution availability differs from solver result')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError) as error:
        return ['private IK consistency evidence: '+str(error)]
