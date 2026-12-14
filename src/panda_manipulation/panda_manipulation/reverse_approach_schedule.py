"""Evaluate the full forward inventory before spending on reverse recovery."""

from .grasp_selection_bias import complete_suffix


ENV = 'PANDA_DIAGNOSTIC_REVERSE_APPROACH_SCHEDULE'
FIELD = 'reverse_approach_scheduling_diagnostic'
POLICY = 'forward_inventory_then_reverse_recovery_v1'
SCENE = 'random.negative_y.02'
EVALUATION = 'reverse_approach_evaluation'
DEFERRED = 'deferred_until_full_forward_inventory'
SKIPPED = 'not_evaluated_complete_forward_suffix_available'
EVALUATED = 'evaluated_in_reverse_fallback'


def _require(condition, reason):
    if not condition:
        raise ValueError('reverse approach scheduling: ' + reason)


def _forward_rejection(row):
    return (row.get('feasible') is False and row.get('place_endpoint_valid') is True
            and row.get('loaded_path_valid') is False and bool(row.get('approach_rejection_reason'))
            and 'reverse_approach_probe' not in row and not row.get('reverse_connection_attempted'))


def _original_seeds(row):
    probes = row.get('reverse_approach_probe', [])
    return ([probe['seed_index'] for probe in probes] == [0, 1, 2]
            and all(probe.get('executed') is False for probe in probes))


class ReverseApproachSchedule:
    def __init__(self, inventory):
        self.inventory = list(inventory)
        _require(self.inventory and len(self.inventory) == len(set(self.inventory)),
                 'candidate inventory is empty or ambiguous')
        self.deferred = []
        self.forward_eligible = None
        self.evaluated = []

    @property
    def forward_pending(self):
        return self.forward_eligible is None

    @property
    def next_slot(self):
        if self.forward_eligible == [] and len(self.evaluated) < len(self.deferred):
            return self.deferred[len(self.evaluated)][0]
        return None

    def defer(self, slot, identifier, result):
        _require(self.forward_pending and type(slot) is int and slot >= 0
                 and (not self.deferred or slot > self.deferred[-1][0])
                 and identifier in self.inventory and identifier == result.get('candidate_id')
                 and EVALUATION not in result and _forward_rejection(result),
                 'only an original rejected forward approach can be deferred')
        result[EVALUATION] = DEFERRED
        self.deferred.append((slot, identifier, result))

    def finish_forward(self, rows, eligible):
        ids = [row['candidate_id'] for row in rows]
        _require(self.forward_pending and len(ids) == len(self.inventory) and set(ids) == set(self.inventory)
                 and all(any(row is result for row in rows) for _, _, result in self.deferred),
                 'forward inventory not fully checked')
        winners = [row['candidate_id'] for row in eligible]
        deferred_ids = {identifier for _, identifier, _ in self.deferred}
        _require(set(winners) <= (set(ids) - deferred_ids), 'an unchecked reverse branch is not a forward winner')
        self.forward_eligible = winners
        if winners:
            for _, _, row in self.deferred:
                row[EVALUATION] = SKIPPED

    def require_next(self, slot, identifier, result):
        _require(slot is not None and slot == self.next_slot, 'reverse candidate order differs')
        _, expected, row = self.deferred[len(self.evaluated)]
        _require(identifier == expected and result is row and row.get(EVALUATION) == DEFERRED,
                 'reverse candidate identity differs')

    def finish_reverse(self, slot, result):
        identifier = result.get('candidate_id')
        self.require_next(slot, identifier, result)
        _require(_original_seeds(result), 'original reverse seed inventory not verified')
        result[EVALUATION] = EVALUATED
        self.evaluated.append(identifier)

    def report(self):
        return dict(policy=POLICY, inventory=list(self.inventory),
                    forward_eligible_ids=None if self.forward_pending else list(self.forward_eligible),
                    deferred_ids=[identifier for _, identifier, _ in self.deferred],
                    evaluated_reverse_ids=list(self.evaluated))


def readback(task):
    return verify_report(task, task[FIELD])


def verify_report(task, report):
    """Verify that complete candidates and deferred motions came from different rows."""
    from .pick_plan_pipeline import grasp_candidate_clearance_eligible

    inventory = task['outside_branch_receipt']['candidate_ids']
    rows = task['grasp_candidate_prevalidation_results']
    ids = [row['candidate_id'] for row in rows]
    _require(set(report) == {'policy', 'inventory', 'forward_eligible_ids', 'deferred_ids', 'evaluated_reverse_ids'}
             and report['policy'] == POLICY and report['inventory'] == inventory
             and len(ids) == len(set(ids)) == len(inventory) and set(ids) == set(inventory),
             'reported inventory differs from the original proposals')
    eligible = [row for row in rows if complete_suffix(row, task['private_prediction_events'])
                and grasp_candidate_clearance_eligible(row, task['grasp_candidate_min_obstacle_clearance_m'])]
    forward_ids = [row['candidate_id'] for row in eligible if row.get(EVALUATION) != EVALUATED]
    allowed = SKIPPED if forward_ids else EVALUATED
    deferred_ids = []
    for row in rows:
        if EVALUATION not in row:
            _require('reverse_approach_probe' not in row and not _forward_rejection(row),
                     'untracked reverse recovery option')
            continue
        _require(row[EVALUATION] == allowed and
                 (_forward_rejection(row) if forward_ids else _original_seeds(row)),
                 'skipped and executed reverse candidates do not match the decision')
        deferred_ids.append(row['candidate_id'])
    _require(report['forward_eligible_ids'] == forward_ids and report['deferred_ids'] == deferred_ids
             and deferred_ids == [identifier for identifier in inventory if identifier in deferred_ids]
             and report['evaluated_reverse_ids'] == ([] if forward_ids else deferred_ids),
             'forward/reverse audit cannot be reconstructed')
    return report


def in_progress(task, report):
    """Recognize incomplete planning evidence; it cannot justify a command."""
    if (not isinstance(report, dict)
            or set(report) != {'policy', 'inventory', 'forward_eligible_ids', 'deferred_ids', 'evaluated_reverse_ids'}
            or report['policy'] != POLICY):
        return False
    inventory = task['outside_branch_receipt']['candidate_ids']
    rows = task['grasp_candidate_prevalidation_results']
    ids = [row['candidate_id'] for row in rows]
    deferred, evaluated = report['deferred_ids'], report['evaluated_reverse_ids']
    if (report['inventory'] != inventory or len(ids) != len(set(ids)) or not set(ids) <= set(inventory)
            or deferred != [row['candidate_id'] for row in rows if EVALUATION in row]
            or deferred != [identifier for identifier in inventory if identifier in deferred]
            or evaluated != deferred[:len(evaluated)]):
        return False
    in_forward = report['forward_eligible_ids'] is None
    if in_forward:
        if evaluated:
            return False
    elif report['forward_eligible_ids'] != [] or set(ids) != set(inventory) or len(evaluated) >= len(deferred):
        return False
    next_id = None if in_forward else deferred[len(evaluated)]
    for row in rows:
        identifier = row['candidate_id']
        if identifier in evaluated:
            if row.get(EVALUATION) != EVALUATED or not _original_seeds(row):
                return False
        elif identifier in deferred:
            if row.get(EVALUATION) != DEFERRED:
                return False
            if identifier == next_id and 'reverse_approach_probe' in row:
                if not _original_seeds(row):
                    return False
            elif not _forward_rejection(row):
                return False
        elif 'reverse_approach_probe' in row or _forward_rejection(row):
            return False
    return True
