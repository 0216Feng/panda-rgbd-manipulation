"""Independent obstacle qualification for the stationary handoff and exact twofold transfer time."""
from . import pitched_obstacle_qualification as previous
from . import stock_obstacle_qualification as stock

POLICY='stock_pivot40_settled_obstacle_qualification_v1'
SPEC=dict(previous.SPEC,handoff_s=.15,handoff_limits='original nine-joint freshness, velocity, drift and ownership checks',
          boundary_policy='exact_dyadic_boundary_time_v1; only actual typed carry entry rejection, at most one proposal',
          timing_scope=previous.SPEC['timing_scope']+'; entry speed in (1e-4,2e-4] may use exact twofold canonical time, with independent live final checks')
parent=stock.parent;canonical=stock.canonical;envelope=stock.envelope;SOURCE_FILES=stock.SOURCE_FILES
_registered=stock.StockProtocol(POLICY,SPEC)
plan=_registered.plan
initial_journal=_registered.initial_journal
source_capture_binding=_registered.source_capture_binding
validate_binding=_registered.validate_binding
validate_journal=_registered.validate_journal
make_corpus=_registered.make_corpus
summary=_registered.summary


def task_command(cmd,backend):
    return previous.task_command(cmd,backend)+(['--settled-transfer-handoff'] if backend=='python' else [])


def capture_errors(backend,cfg,task,*,directory):
    return stock.capture_errors(backend,cfg,task,directory=directory,connected=True,pitched=True,settled=True)


class SceneRegistry(stock.StockProtocol):
    POLICY='scene_agreed_stock_pivot40_obstacle_v1'
    SPEC=dict(SPEC,scene_handoff='full 1023-component independent reads; unchanged static world, payload and ACM',
              shared_handoff_wall_s=.15,maximum_scene_reads=6,recheck_spacing_s=.020,
              scene_joint_limits=dict(arm_rad=.005,finger_m=.001),zero_scene_stamp='untimed; compare observed values only')
    parent=stock.parent
    canonical=staticmethod(stock.canonical)
    envelope=staticmethod(stock.envelope)
    SOURCE_FILES=stock.SOURCE_FILES

    def __init__(self):
        super().__init__(self.POLICY,self.SPEC)

    def plan(self,commit,family,mode,run_id):
        if mode!='cohort':return super().plan(commit,family,mode,run_id)
        if family!='obstacle':raise ValueError('only the independent obstacle family is registered')
        base=self.parent.plan(commit,family,mode,run_id)
        if len(base['body']['sources'])!=30 or len(base['body']['tasks'])!=60:raise ValueError('obstacle matrix differs')
        spec=dict(self.spec,physical_slots=60,source_slots=30,input_qualification_only=False,
                  obstacle_family_required_per_backend=9,obstacle_family_trials_per_backend=10)
        return stock.envelope(dict(base['body'],parent_plan=base,policy=self.policy,stock_workcell=spec),'plan_id')

    @staticmethod
    def task_command(cmd,backend):
        return task_command(cmd,backend)+(['--require-scene-handoff'] if backend=='python' else [])

    @staticmethod
    def capture_errors(backend,cfg,task,*,directory):
        return stock.capture_errors(backend,cfg,task,directory=directory,connected=True,pitched=True,settled=True,scene_sync=True)


scene_registry=SceneRegistry()


class EnvelopeRegistry(SceneRegistry):
    POLICY='scene_agreed_bounded_transfer_obstacle_v1'
    SPEC=dict(SceneRegistry.SPEC,boundary_policy='bounded_boundary_envelope_v1; verified dyadic time law, then subdivide only if derivative envelope requires it')

    @staticmethod
    def task_command(cmd,backend):
        return SceneRegistry.task_command(cmd,backend)+(['--bound-transfer-derivatives'] if backend=='python' else [])

    @staticmethod
    def capture_errors(backend,cfg,task,*,directory):
        return stock.capture_errors(backend,cfg,task,directory=directory,connected=True,pitched=True,settled=True,
                                    scene_sync=True,envelope_timing=True)


envelope_registry=EnvelopeRegistry()


class OriginRegistry(EnvelopeRegistry):
    POLICY='measured_move_group_origin_obstacle_v1'
    SPEC=dict(EnvelopeRegistry.SPEC,producer='move_group SceneOrigin capability; measured stamp watermark only',
              monitor_sync='waitForCurrentRobotState only after monitor reaches watermark; no client state applied',
              final_authority='/get_planning_scene checked again before controller dispatch')

    @staticmethod
    def task_command(cmd,backend):
        return EnvelopeRegistry.task_command(cmd,backend)+(['--use-scene-origin'] if backend=='python' else [])

    @staticmethod
    def capture_errors(backend,cfg,task,*,directory):
        return stock.capture_errors(backend,cfg,task,directory=directory,connected=True,pitched=True,settled=True,
                                    scene_sync=True,envelope_timing=True,origin=True)


origin_registry=OriginRegistry()


class HeldRegistry(OriginRegistry):
    POLICY='postplan_hold_scene_origin_obstacle_v1'
    SPEC=dict(OriginRegistry.SPEC,native_postplan_policy='postplan_contact_hold_v1',hold_s=.15,hold_distinct_stamp_span_ns=10000000,
              hold_speed_limits=[.02,.002],hold_position_limits=[.001,.0001],hold_contacts='bilateral target-finger receipts; no observed loss')

    @staticmethod
    def task_command(cmd,backend):
        return OriginRegistry.task_command(cmd,backend)+(['--native-postplan-hold'] if backend=='native' else [])

    @staticmethod
    def capture_errors(backend,cfg,task,*,directory):
        return stock.capture_errors(backend,cfg,task,directory=directory,connected=True,pitched=True,settled=True,
                                    scene_sync=True,envelope_timing=True,origin=True,postplan=True)


held_registry=HeldRegistry()
