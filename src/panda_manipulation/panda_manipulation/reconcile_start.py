"""Candidate startup contract: reconcile a lost load reply, never replay a write."""

from dataclasses import dataclass
from typing import Callable, Iterable


LOAD_POLICY = 'single_load_authoritative_readback_v1'
CONTROLLER_TYPES = {
    'joint_state_broadcaster': 'joint_state_broadcaster/JointStateBroadcaster',
    'panda_arm_controller': 'joint_trajectory_controller/JointTrajectoryController',
    'panda_hand_controller': 'joint_trajectory_controller/JointTrajectoryController',
}
LOAD_DISPOSITIONS = ('acknowledged', 'confirmed_unconfigured_after_missing_reply')


@dataclass(frozen=True)
class ControllerState:
    name: str
    type: str
    state: str


class StartupRefused(RuntimeError):
    pass


def read_state(read: Callable[[], Iterable[ControllerState] | None], name: str,
               expected_type: str, *, phase: str) -> str | None:
    observed = read()
    if observed is None:
        raise StartupRefused(f'{phase}: no authoritative controller readback')
    matches = [row for row in observed if row.name == name]
    if len(matches) > 1:
        raise StartupRefused(f'{phase}: ambiguous controller readback')
    if not matches:
        return None
    row, = matches
    if row.type != expected_type:
        raise StartupRefused(f'{phase}: unexpected controller type')
    if row.state not in ('unconfigured', 'inactive', 'active', 'finalized'):
        raise StartupRefused(f'{phase}: unknown controller state')
    return row.state


def start_controller(name: str, expected_type: str, *,
                     read: Callable[[], Iterable[ControllerState] | None],
                     load: Callable[[str], bool | None],
                     configure: Callable[[str], bool | None],
                     activate: Callable[[str], bool | None]) -> str:
    """Return the accepted load disposition only after measured active-state readback.

    A mutation returning None timed out after dispatch. Service discovery errors
    must raise instead. Every passed-in service call is bounded by the caller.
    """
    if read_state(read, name, expected_type, phase='initial') is not None:
        raise StartupRefused('initial: controller already present in a fresh startup')
    reply = load(name)
    if reply is not True and reply is not None:
        raise StartupRefused('load: request explicitly rejected')
    if read_state(read, name, expected_type, phase='post-load') != 'unconfigured':
        raise StartupRefused('post-load: expected newly loaded unconfigured controller')
    disposition = LOAD_DISPOSITIONS[0] if reply is True else LOAD_DISPOSITIONS[1]
    if configure(name) is not True:
        raise StartupRefused('configure: no positive acknowledgment')
    if read_state(read, name, expected_type, phase='post-configure') != 'inactive':
        raise StartupRefused('post-configure: expected inactive controller')
    if activate(name) is not True:
        raise StartupRefused('activate: no positive acknowledgment')
    if read_state(read, name, expected_type, phase='post-activate') != 'active':
        raise StartupRefused('post-activate: expected active controller')
    return disposition
