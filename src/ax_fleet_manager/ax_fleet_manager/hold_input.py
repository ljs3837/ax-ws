"""Consume the D4 hold list in a development executor with explicit source binding."""

from dataclasses import dataclass

from . import group_model as gm


@dataclass(frozen=True)
class OwnerHold:
    hold_id: str
    task_id: str
    robots: tuple
    objects: tuple
    released: bool

    def applies(self, state, robots):
        return (self.task_id == state.spec.task_id or state.spec.object_id in self.objects
                or any(robot in self.robots for robot in robots))


class HoldInput:
    TTL_S = 3.

    def __init__(self, source):
        self.source = source
        self.cursor = None
        self.retired = set()
        self.received = None
        self.rows = None
        self.signature = None

    def update(self, message, now):
        meta = message.meta
        stamp = meta.header.stamp.sec * 10**9 + meta.header.stamp.nanosec
        session = meta.source_session_id
        if (meta.source_id != self.source or meta.schema_version != 1 or not session
                or session in self.retired or meta.revision <= 0 or stamp <= 0
                or not 0 <= meta.header.stamp.nanosec < 10**9):
            return False
        if self.cursor is not None:
            old_session, old_revision, old_stamp = self.cursor
            if session == old_session and (meta.revision < old_revision or stamp < old_stamp):
                return False
            if session != old_session:
                self.retired.add(old_session)
        else:
            old_session, old_revision = None, None
        rows = self._parse(message)
        if session == old_session and meta.revision == old_revision and rows != self.signature:
            self.rows = None
            return True
        if self.cursor is None or session != old_session or stamp > old_stamp:
            self.received = now.boottime_s
        elif meta.revision == old_revision:
            return False
        self.cursor = session, meta.revision, stamp
        self.signature = rows
        self.rows = rows
        return True

    @staticmethod
    def _parse(message):
        if not message.meta.valid or len(message.holds) > 256:
            return None
        rows = {}
        for hold in message.holds:
            if (not gm.ID_PATTERN.fullmatch(hold.hold_id)
                    or hold.hold_id in rows or hold.state not in (0, 1, 2, 3, 4)
                    or not (hold.task_id or hold.scope_robot_ids or hold.scope_object_ids)):
                return None
            rows[hold.hold_id] = OwnerHold(hold.hold_id, hold.task_id, tuple(sorted(hold.scope_robot_ids)),
                                          tuple(sorted(hold.scope_object_ids)), hold.state == hold.RELEASED)
        return tuple(rows[key] for key in sorted(rows))

    def current(self, now):
        if self.rows is None or not now.time_valid or self.received is None:
            return None
        stamp_s = self.cursor[2] / 1e9
        if (not 0. <= now.sim_time_s - stamp_s < self.TTL_S
                or not 0. <= now.boottime_s - self.received < self.TTL_S):
            return None
        return self.rows

    def matching(self, state, now, robots=()):
        rows = self.current(now)
        if rows is None:
            return None
        if not robots and state.assignment is not None:
            robots = state.assignment.robots()
        return tuple(row for row in rows if row.applies(state, robots))
