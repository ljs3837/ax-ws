"""Check a prepared initial assignment against the optional D4 fleet roster."""


def _stamp(meta):
    stamp = meta.header.stamp
    return stamp.sec * 10**9 + stamp.nanosec if 0 <= stamp.nanosec < 10**9 else 0


def _fresh(meta, now, age_s):
    stamp = _stamp(meta)
    return (meta.valid and bool(meta.source_id and meta.source_session_id) and meta.revision > 0
            and stamp > 0 and 0 <= now.sim_time_s - stamp / 1e9 < age_s)


class FleetAssignmentInput:
    """This input can block a proposed pair before assignment."""

    TTL_S = 3.

    def __init__(self, source):
        self.source = source
        self.snapshot = None
        self.received_s = 0.
        self.retired = set()

    def update(self, snapshot, now):
        meta = snapshot.meta
        stamp = _stamp(meta)
        if (meta.schema_version != 1 or meta.source_id != self.source or not meta.source_session_id
                or meta.source_session_id in self.retired or not snapshot.snapshot_id or not meta.revision
                or stamp <= 0):
            return
        previous = self.snapshot
        if previous is not None:
            before = previous.meta
            if meta.source_session_id == before.source_session_id:
                if (snapshot.snapshot_id < previous.snapshot_id or meta.revision < before.revision
                        or stamp < _stamp(before)):
                    return
                if (meta.revision, stamp) == (before.revision, _stamp(before)):
                    if snapshot != previous:
                        self.received_s = float('-inf')
                    return
            else:
                self.retired.add(before.source_session_id)
        self.received_s = now.boottime_s
        self.snapshot = snapshot

    def current(self, now):
        snapshot = self.snapshot
        if (snapshot is None or not now.time_valid or not _fresh(snapshot.meta, now, self.TTL_S)
                or not 0 <= now.boottime_s - self.received_s < self.TTL_S):
            return None
        return snapshot

    def block_reason(self, spec, assignment, now, *, replacement=False):
        snapshot = self.current(now)
        if snapshot is None:
            return 'D4_FLEET_UNAVAILABLE'
        inventory = snapshot.inventory
        if (inventory.map_revision != spec.map_revision or inventory.meta.schema_version != 1
                or not _fresh(inventory.meta, now, self.TTL_S)):
            return 'D4_INVENTORY_UNCONFIRMED'
        for location_id, revision in (
                (spec.source_location_id, spec.source_location_revision),
                (spec.destination_location_id, spec.destination_location_revision)):
            rows = [row for row in inventory.locations if row.location_id == location_id]
            if (len(rows) != 1 or rows[0].map_revision != spec.map_revision
                    or rows[0].location_revision != revision or rows[0].state in (rows[0].UNKNOWN, rows[0].INACTIVE)):
                return 'D4_LOCATION_UNCONFIRMED'

        tasks = [task for task in snapshot.tasks if task.task_id == spec.task_id and task.team_id == spec.team_id]
        if len(tasks) != 1:
            return 'D4_TASK_ASSIGNMENT_UNCONFIRMED'
        task = tasks[0]
        expected = task.ASSIGNED if replacement else task.QUEUED
        if (task.task_revision != spec.task_revision or task.state != expected or task.deferred or task.hold_ids
                or (replacement and (task.assignment_generation != assignment.assignment_generation
                                     or (task.manipulator_robot_id, task.transporter_robot_id) != assignment.robots()))):
            return 'D4_TASK_ASSIGNMENT_UNCONFIRMED'

        for robot_id, role, capability in (
                (assignment.manipulator_robot_id, 'MANIPULATOR', 'SUCTION_PICK'),
                (assignment.transporter_robot_id, 'TRANSPORTER', 'CARRY')):
            rows = [row for row in snapshot.robots if row.robot_id == robot_id]
            if len(rows) != 1:
                return 'D4_ROBOT_UNCONFIRMED'
            robot = rows[0]
            if replacement and (robot.availability != 'BUSY' or robot.assignment_id != assignment.assignment_id
                                or robot.assignment_generation != assignment.assignment_generation):
                return 'D4_ROBOT_ASSIGNMENT_UNCONFIRMED'
            if not replacement and (robot.availability != 'AVAILABLE' or robot.assignment_id):
                return 'D4_ROBOT_UNAVAILABLE'
            if robot.role != role or capability not in robot.capabilities:
                return 'D4_ROBOT_CAPABILITY_UNCONFIRMED'
        return ''
