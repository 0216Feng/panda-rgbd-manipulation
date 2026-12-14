"""Reconstruct command feedforward from JTC telemetry, never contact force."""
from math import isfinite

from .bounded_hand_effort import JOINTS,finite

POLICY='jtc_output_minus_reserved_pid_v1'
DELIVERY_POLICY='hand_state_rmw_delivery_observation_v1'
DELIVERY_KEYS=('source_timestamp','received_timestamp','publication_sequence_number','reception_sequence_number')
SPEC=dict(policy=POLICY,maximum_age_s=.5,maximum_output_n=20.,numeric_effort_tolerance_n=1e-6,
    minimum_hold_simulation_s=1.,minimum_hold_samples=10,maximum_sample_gap_s=.15,
    maximum_samples=4096,reference_effort_published=False,contact_force_measured=False)


def vector(values):
    return isinstance(values,list) and len(values)==2 and all(finite(value) for value in values)


def delivery_record(info, callback_s, callback_wall_ns):
    """Record clocks without treating unsupported middleware fields as observations."""
    def usable(value):
        return value if type(value) is int and 0 < value < (1 << 63)-1 else None
    fields={name:usable((info or {}).get(name)) for name in DELIVERY_KEYS}
    gid=(info or {}).get('publisher_gid')
    if isinstance(gid,(bytes,bytearray,list,tuple)) and 1<=len(gid)<=32 and all(
            type(v) is int and 0<=v<=255 for v in gid) and any(gid):
        fields['publisher_gid']=list(gid)
    else:
        fields['publisher_gid']=None
    return dict(policy=DELIVERY_POLICY,callback_monotonic_s=callback_s,callback_wall_ns=callback_wall_ns,**fields)


def validate_delivery(value, observation):
    mono, wall=value['callback_monotonic_s'],value['callback_wall_ns']
    if (not finite(mono) or mono<0. or type(wall) is not int or wall<=0
            or value!=delivery_record(value,mono,wall)
            or abs(mono-(observation['observed_monotonic_s']-observation['receipt_age_s']))>1e-9):
        raise ValueError('controller delivery evidence differs from the sampled callback')


def delivery_span(first, following):
    """Compare adjacent clock deltas, not UNIX/monotonic epochs or missing fields."""
    a,b=(r['snapshot'] for r in (first,following))
    result=dict(first_sim_ns=a['stamp_ns'],last_sim_ns=b['stamp_ns'],
                observation_gap_s=b['observed_monotonic_s']-a['observed_monotonic_s'])
    x,y=(r.get('delivery') for r in (first,following))
    if x is None or y is None:
        return dict(result,metadata_available=False)
    validate_delivery(x,a);validate_delivery(y,b)
    local_gap=y['callback_monotonic_s']-x['callback_monotonic_s']
    wall_gap=(y['callback_wall_ns']-x['callback_wall_ns'])*1e-9
    stable=local_gap>0. and abs(local_gap-wall_gap)<=.01
    same_publisher=x['publisher_gid'] is not None and x['publisher_gid']==y['publisher_gid']
    def delta(key, scale):
        left,right=x[key],y[key]
        return (right-left)*scale if left is not None and right is not None and right>=left else None
    return dict(result,metadata_available=True,callback_gap_s=local_gap,stable_local_wall_span=stable,
                same_publisher_verified=same_publisher,
                publication_gap_s=delta('source_timestamp',1e-9) if stable else None,
                middleware_receipt_gap_s=delta('received_timestamp',1e-9) if stable else None,
                publication_sequence_gap=delta('publication_sequence_number',1) if same_publisher else None,
                reception_sequence_gap=delta('reception_sequence_number',1) if same_publisher else None)


def reconstruct(position_error,velocity_error,output):
    if not all(vector(v) for v in (position_error,velocity_error,output)):
        raise ValueError('complete finite controller errors/output required')
    raw=[1200.*p+4.*v for p,v in zip(position_error,velocity_error)]
    if not all(isfinite(value) for value in raw):raise ValueError('nonfinite configured PID reconstruction')
    pid=[max(-17.,min(17.,value)) for value in raw]
    ff=[actual-p for actual,p in zip(output,pid)]
    eps=SPEC['numeric_effort_tolerance_n']
    if any(abs(v)>20.+eps for v in output) or any(not -3.-eps<=v<=eps for v in ff):
        raise ValueError('output or reconstructed feedforward outside reserved contract')
    return dict(raw_pid_n=raw,bounded_pid_n=pid,reconstructed_feedforward_n=ff)


def sample(message,now_ros_ns,receipt_age_s,observed_monotonic_s):
    if (type(now_ros_ns) is not int or now_ros_ns<=0 or not finite(receipt_age_s)
            or not 0.<=receipt_age_s<=.5 or not finite(observed_monotonic_s) or observed_monotonic_s<0.):
        raise ValueError('invalid controller observation clock')
    stamp=message.header.stamp
    if type(stamp.sec) is not int or type(stamp.nanosec) is not int or stamp.sec<0 or not 0<=stamp.nanosec<1000000000:
        raise ValueError('invalid controller header stamp')
    stamp_ns=stamp.sec*1000000000+stamp.nanosec
    age=(now_ros_ns-stamp_ns)*1e-9
    if stamp_ns<=0 or not 0.<=age<=.5:raise ValueError('controller header is stale or future')
    if list(message.joint_names)!=JOINTS or list(message.reference.effort):
        raise ValueError('unexpected JTC joint ordering or reference-effort telemetry')
    arrays=dict(reference_positions_m=list(message.reference.positions),reference_velocities_m_s=list(message.reference.velocities),
        feedback_positions_m=list(message.feedback.positions),feedback_velocities_m_s=list(message.feedback.velocities),
        error_positions_m=list(message.error.positions),error_velocities_m_s=list(message.error.velocities),
        commanded_output_effort_n=list(message.output.effort))
    if not all(vector(values) for values in arrays.values()):raise ValueError('controller observation arrays incomplete/nonfinite')
    for key in ('positions_m','velocities_m_s'):
        if any(abs(e-(r-f))>1e-9 for e,r,f in zip(arrays['error_'+key],arrays['reference_'+key],arrays['feedback_'+key])):
            raise ValueError('controller error is inconsistent with reference/feedback')
    if (any(not 0.<=v<=.040001 for key in ('reference_positions_m','feedback_positions_m') for v in arrays[key])
            or any(abs(v)>.200001 for key in ('reference_velocities_m_s','feedback_velocities_m_s') for v in arrays[key])):
        raise ValueError('controller reference/feedback outside original finger limits')
    derived=reconstruct(arrays['error_positions_m'],arrays['error_velocities_m_s'],arrays['commanded_output_effort_n'])
    return dict(policy=POLICY,joint_names=JOINTS[:],stamp_ns=stamp_ns,observed_monotonic_s=observed_monotonic_s,
        observed_ros_ns=now_ros_ns,header_age_s=age,receipt_age_s=receipt_age_s,reference_effort_available=False,
        contact_force_measured=False,**arrays,**derived)


def stationary_hold_sample(row,target,feedforward):
    """Use the same stationary criteria to begin and to verify a hold window."""
    return (all(abs(v-target)<=1e-9 for v in row['reference_positions_m'])
            and all(abs(v)<=1e-8 for v in row['reference_velocities_m_s'])
            and all(abs(v-target)<=.004 for v in row['feedback_positions_m'])
            and all(abs(v)<=.002 for v in row['feedback_velocities_m_s'])
            and all(abs(v-feedforward)<=1e-6 for v in row['reconstructed_feedforward_n']))


def hold_errors(samples,target,feedforward,*,terminal_ros_ns,terminal_monotonic_s):
    try:
        if (not finite(target) or not finite(feedforward) or target not in (.024,.035)
                or feedforward!=(-3. if target==.024 else 0.)):
            raise ValueError('undeclared holding target/effort')
        if (type(terminal_ros_ns) is not int or terminal_ros_ns<=0 or not finite(terminal_monotonic_s)
                or terminal_monotonic_s<0.):raise ValueError('action terminal clock proof missing')
        if not isinstance(samples,list) or not 10<=len(samples)<=4096:raise ValueError('holding sample count outside bound')
        previous=None
        for row in samples:
            if (row['policy']!=POLICY or row['joint_names']!=JOINTS or row['reference_effort_available'] is not False
                    or row['contact_force_measured'] is not False):raise ValueError('holding observation scope differs')
            derived=reconstruct(row['error_positions_m'],row['error_velocities_m_s'],row['commanded_output_effort_n'])
            if any(not vector(row[key]) or row[key]!=value for key,value in derived.items()):
                raise ValueError('holding reconstruction was changed')
            for key in ('positions_m','velocities_m_s'):
                arrays=[row[prefix+key] for prefix in ('reference_','feedback_','error_')]
                if (not all(vector(values) for values in arrays) or
                        any(abs(e-(r-f))>1e-9 for r,f,e in zip(*arrays))):
                    raise ValueError('holding reference/feedback/error differs')
            if (type(row['stamp_ns']) is not int or row['stamp_ns']<=0 or type(row['observed_ros_ns']) is not int
                    or not finite(row['observed_monotonic_s']) or row['observed_monotonic_s']<0.
                    or not finite(row['header_age_s']) or not finite(row['receipt_age_s'])
                    or not 0.<=row['header_age_s']<=.5 or not 0.<=row['receipt_age_s']<=.5
                    or abs(row['header_age_s']-(row['observed_ros_ns']-row['stamp_ns'])*1e-9)>1e-12):
                raise ValueError('holding clock proof differs')
            if not stationary_hold_sample(row,target,feedforward):
                raise ValueError('post-success target, stationary feedback or derived effort differs')
            if previous is not None and (not 0<row['stamp_ns']-previous['stamp_ns']<=150000000
                    or not 0.<row['observed_monotonic_s']-previous['observed_monotonic_s']<=.15):
                raise ValueError('holding samples duplicate, reorder or have excessive gap')
            previous=row
        if samples[-1]['stamp_ns']-samples[0]['stamp_ns']<1000000000:
            raise ValueError('post-success simulation hold did not reach one second')
        if (samples[0]['stamp_ns']<terminal_ros_ns or samples[0]['observed_monotonic_s']<terminal_monotonic_s
                or samples[0]['observed_monotonic_s']-samples[0]['receipt_age_s']<terminal_monotonic_s):
            raise ValueError('holding samples predate the acknowledged action terminal')
        return []
    except (KeyError,TypeError,ValueError,AttributeError,OverflowError) as error:
        return ['hand effort hold evidence: '+str(error)]
