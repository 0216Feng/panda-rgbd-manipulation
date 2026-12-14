"""Apply one bounded Gazebo wrench during a declared executing motion."""

from __future__ import annotations

import json
from copy import deepcopy
import re
import time
from typing import Dict, List, Optional

from .ros_helpers import require_ros2


SERVO_STAGE_PATTERN = re.compile(
    r"^servo_place_descent_stage_(?P<stage>\d+)_of_(?P<total>\d+)$"
)


def servo_stage_from_demo_state(payload: Dict[str, object]) -> Optional[int]:
    """Return the active Servo stage only for an executing stage event."""
    if payload.get("mode") != "executing":
        return None
    match = SERVO_STAGE_PATTERN.fullmatch(str(payload.get("step") or ""))
    if match is None:
        return None
    stage = int(match.group("stage"))
    total = int(match.group("total"))
    if stage < 1 or total < 1 or stage > total:
        return None
    return stage


def trigger_matches(payload, step, stage):
    if step:
        return step == 'cartesian_grasp_probe' and payload.get('mode') == 'executing' and payload.get('step') == step
    return servo_stage_from_demo_state(payload) == stage


def main(args: List[str] | None = None) -> None:
    rclpy = require_ros2()
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from ros_gz_interfaces.msg import Entity, EntityWrench
    from std_msgs.msg import String

    class PhysicalDisturbanceInjector(Node):
        def __init__(self) -> None:
            super().__init__("physical_disturbance_injector")
            self.declare_parameter("trigger_stage", 3)
            self.declare_parameter('trigger_step', '')
            self.declare_parameter('recovery_disturbance_profile', '')
            self.declare_parameter('settling_disturbance_profile', 'none')
            self.declare_parameter('calibration_refresh_stress_profile','none')
            for axis in 'xyz':self.declare_parameter('torque_'+axis+'_nm',0.0)
            self.declare_parameter('force_frame', 'world')
            self.declare_parameter("trigger_delay_s", 0.5)
            self.declare_parameter("duration_s", 0.10)
            self.declare_parameter("force_x_n", 0.0)
            self.declare_parameter("force_y_n", 2.0)
            self.declare_parameter("force_z_n", 0.0)
            self.declare_parameter("target_model_name", "target_cube")
            self.declare_parameter(
                "wrench_topic",
                "/gazebo/target_wrench/persistent",
            )
            self.declare_parameter(
                "clear_topic",
                "/gazebo/target_wrench/clear",
            )

            self.trigger_stage = max(
                1,
                int(self.get_parameter("trigger_stage").value),
            )
            self.trigger_step = str(self.get_parameter('trigger_step').value)
            if self.trigger_step not in ('', 'cartesian_grasp_probe', 'payload_settling','native_calibration_suffix'):
                raise ValueError('unsupported named physical disturbance trigger')
            self.trigger_delay_s = max(
                0.0,
                float(self.get_parameter("trigger_delay_s").value),
            )
            self.duration_s = max(
                0.001,
                float(self.get_parameter("duration_s").value),
            )
            self.force = (
                float(self.get_parameter("force_x_n").value),
                float(self.get_parameter("force_y_n").value),
                float(self.get_parameter("force_z_n").value),
            )
            self.target_model_name = str(
                self.get_parameter("target_model_name").value
            )
            self.torque=tuple(float(self.get_parameter('torque_'+axis+'_nm').value) for axis in 'xyz')
            self.calibration_stress_profile=str(self.get_parameter('calibration_refresh_stress_profile').value)
            self.recovery_disturbance_profile = str(self.get_parameter('recovery_disturbance_profile').value)
            self.settling_pulse = None
            self.force_frame = str(self.get_parameter('force_frame').value)
            self.force_projection = None
            self.applied_force_world_n = None
            self.applied_force_frame = None
            settling_profile = str(self.get_parameter('settling_disturbance_profile').value)
            if self.calibration_stress_profile!='none':
                from .calibration_refresh_stress import Pulse
                if settling_profile!='none' or self.recovery_disturbance_profile or self.get_parameter('use_sim_time').value is not True:
                    raise ValueError('calibration stress requires isolated simulation mode')
                self.settling_pulse=Pulse(self.calibration_stress_profile)
                actual=dict(trigger_step=self.trigger_step,delay_s=self.trigger_delay_s,duration_s=self.duration_s,
                    force_n=list(self.force),torque_nm=list(self.torque),target=self.target_model_name)
                if actual!=self.settling_pulse.spec or self.force_frame!='world':raise ValueError('calibration stress fixed wrench differs')
                if (str(self.get_parameter('wrench_topic').value)!='/gazebo/target_wrench/persistent'
                        or str(self.get_parameter('clear_topic').value)!='/gazebo/target_wrench/clear'):
                    raise ValueError('calibration stress is limited to the simulator wrench/clear topics')
            elif any(v!=0. for v in self.torque):raise ValueError('torque requires the declared calibration stress profile')
            if self.trigger_step=='native_calibration_suffix' and self.calibration_stress_profile=='none':
                raise ValueError('calibration trigger requires declared stress policy')
            if settling_profile != 'none':
                from .settling_disturbance import Pulse
                if self.recovery_disturbance_profile or self.get_parameter('use_sim_time').value is not True:
                    raise ValueError('settling wrench requires simulation time without recovery fault mixing')
                self.settling_pulse = Pulse(settling_profile)
                actual = dict(trigger_step=self.trigger_step, delay_s=self.trigger_delay_s,
                              duration_s=self.duration_s, force_n=list(self.force), target=self.target_model_name)
                if self.force_frame != self.settling_pulse.spec.get('force_frame','world'):
                    raise ValueError('settling force frame differs from its declared profile')
                if 'force_frame' in self.settling_pulse.spec:actual['force_frame']=self.force_frame
                if actual != self.settling_pulse.spec:
                    raise ValueError('settling wrench parameters differ from the fixed bounded profile')
            if self.force_frame != 'world':
                if self.settling_pulse is None:
                    raise ValueError('non-world force requires the declared hand-axis settling profile')
                from tf2_ros import Buffer, TransformListener
                self.tf_buffer = Buffer()
                self.tf_listener = TransformListener(self.tf_buffer, self)
            if self.trigger_step == 'payload_settling' and self.settling_pulse is None:
                raise ValueError('settling trigger requires a declared bounded profile')
            if self.recovery_disturbance_profile:
                from .shared_recovery import disturbance_spec
                spec = disturbance_spec(self.recovery_disturbance_profile)
                actual = dict(trigger_step=self.trigger_step, delay_s=self.trigger_delay_s,
                              duration_s=self.duration_s, force_n=list(self.force), target=self.target_model_name)
                if actual != spec:
                    raise ValueError('injector readback differs from the declared recovery fault profile')

            self.wrench_publisher = self.create_publisher(
                EntityWrench,
                str(self.get_parameter("wrench_topic").value),
                10,
            )
            self.clear_publisher = self.create_publisher(
                Entity,
                str(self.get_parameter("clear_topic").value),
                10,
            )
            self.event_publisher = self.create_publisher(
                String,
                "/physical_disturbance_event",
                10,
            )
            demo_qos = QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.create_subscription(
                String,
                "/pick_demo_state",
                self.on_demo_state,
                demo_qos,
            )
            self.armed_time = None
            self.applied_time = None
            self.applied = False
            self.cleared = False
            if self.settling_pulse is not None:
                from rclpy.clock import Clock, ClockType
                self.timer = self.create_timer(0.01, self.update, clock=Clock(clock_type=ClockType.STEADY_TIME))
            else:
                self.timer = self.create_timer(0.01, self.update)

        def on_demo_state(self, message: String) -> None:
            if self.armed_time is not None:
                return
            try:
                payload = json.loads(message.data)
            except json.JSONDecodeError:
                return
            if self.settling_pulse is not None:
                now = self.get_clock().now()
                if self.settling_pulse.arm(payload, time.monotonic(), now.nanoseconds):
                    self.armed_time = now
                    self.publish_settling_event()
                return
            if not trigger_matches(payload, self.trigger_step, self.trigger_stage):
                return
            self.armed_time = self.get_clock().now()
            self.publish_event("ARMED")
            self.get_logger().warn(
                "Physical target disturbance armed for "
                f"{self.trigger_step or ('Servo stage '+str(self.trigger_stage))}: force={self.force}N, delay="
                f"{self.trigger_delay_s:.3f}s, duration={self.duration_s:.3f}s."
            )

        def update(self) -> None:
            if self.armed_time is None or self.cleared:
                return
            now = self.get_clock().now()
            if self.settling_pulse is not None:
                action = self.settling_pulse.tick(time.monotonic(), now.nanoseconds)
                if action == 'APPLY':
                    if self.force_frame != 'world':
                        try:
                            from rclpy.time import Time
                            from .settling_disturbance import hand_force_projection
                            transform = self.tf_buffer.lookup_transform('world','panda_hand',Time())
                            stamp = transform.header.stamp.sec*1000000000+transform.header.stamp.nanosec
                            q = transform.transform.rotation
                            self.force_projection = hand_force_projection(self.settling_pulse.profile,
                                transform.header.frame_id,transform.child_frame_id,
                                {k:getattr(q,k) for k in ('x','y','z','w')},stamp,now.nanoseconds)
                        except Exception as error:
                            self.settling_pulse.cancel_unpublished_application(time.monotonic(),now.nanoseconds,
                                'hand_projection: '+str(error))
                            self.cleared = True
                            self.publish_settling_event()
                            return
                    self.apply_wrench(now)
                    self.publish_settling_event()
                elif action == 'CLEAR':
                    self.clear_wrench(now)
                elif action == 'ABORT':
                    self.cleared = True
                    self.publish_settling_event()
                return
            if not self.applied:
                if now - self.armed_time < Duration(seconds=self.trigger_delay_s):
                    return
                self.apply_wrench(now)
                self.publish_event("APPLIED")
                return
            if self.applied_time is None:
                return
            if now - self.applied_time < Duration(seconds=self.duration_s):
                return
            self.clear_wrench(now)

        def apply_wrench(self, now) -> None:
            if self.force_frame != 'world' and self.force_projection is None:
                raise ValueError('hand-frame wrench cannot be published without a valid projection')
            force = self.force_projection['force_world_n'] if self.force_frame != 'world' else self.force
            command = EntityWrench()
            command.header.stamp = now.to_msg()
            if self.force_frame != 'world':command.header.frame_id='world'
            command.entity = Entity(name=self.target_model_name, type=Entity.MODEL)
            command.wrench.force.x = force[0]
            command.wrench.force.y = force[1]
            command.wrench.force.z = force[2]
            torque=getattr(self,'torque',(0.,0.,0.))
            if getattr(self,'calibration_stress_profile','none')!='none':
                command.wrench.torque.x,command.wrench.torque.y,command.wrench.torque.z=torque
                command.header.frame_id='world'
            self.applied_time = now
            self.applied = True
            self.applied_force_world_n=[command.wrench.force.x,command.wrench.force.y,command.wrench.force.z]
            self.applied_force_frame=command.header.frame_id
            self.applied_torque_world_nm=list(torque)
            self.wrench_publisher.publish(command)

        def clear_wrench(self, now) -> None:
            if self.cleared:
                return
            self.clear_publisher.publish(
                Entity(name=self.target_model_name, type=Entity.MODEL)
            )
            self.cleared = True
            if self.settling_pulse is not None:
                if self.settling_pulse.state != 'CLEARED':
                    self.settling_pulse.shutdown(time.monotonic(), now.nanoseconds)
                self.publish_settling_event()
                return
            self.publish_event("CLEARED", now=now)
            self.get_logger().warn(
                f"Cleared physical disturbance after {self.duration_s:.3f}s."
            )

        def publish_event(self, state: str, now=None) -> None:
            event_time = now or self.get_clock().now()
            message = String()
            message.data = json.dumps(
                {
                    "state": state,
                    "stage": self.trigger_stage,
                    "trigger_step": self.trigger_step,
                    "profile": self.recovery_disturbance_profile,
                    "force_n": list(self.force),
                    "delay_s": self.trigger_delay_s,
                    "duration_s": self.duration_s,
                    "target": self.target_model_name,
                    "stamp_ns": event_time.nanoseconds,
                    "monotonic_ns": time.monotonic_ns(),
                }
            )
            self.event_publisher.publish(message)
            self.get_logger().info(message.data)

        def publish_settling_event(self) -> None:
            message = String()
            event = deepcopy(self.settling_pulse.latest)
            if getattr(self,'calibration_stress_profile','none')!='none':
                event.update(commanded_torque_world_nm=getattr(self,'applied_torque_world_nm',None),
                    commanded_force_world_n=self.applied_force_world_n,commanded_force_frame=self.applied_force_frame)
            if self.force_frame != 'world':
                event['force_projection']=deepcopy(self.force_projection)
                event['commanded_force_world_n']=deepcopy(self.applied_force_world_n)
                event['commanded_force_frame']=self.applied_force_frame
            message.data = json.dumps(event, allow_nan=False)
            self.event_publisher.publish(message)
            self.get_logger().info(message.data)

    rclpy.init(args=args)
    node = None
    try:
        node = PhysicalDisturbanceInjector()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if node is not None:
                if node.applied and not node.cleared and rclpy.ok():
                    node.clear_wrench(node.get_clock().now())
                node.destroy_node()
        finally:
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
