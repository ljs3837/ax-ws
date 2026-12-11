"""Track fresh D snapshots and per-Agent receiver state."""

from collections import deque
from time import monotonic

from ax_interfaces.msg import AgentReceiveState


TTL_NS = 3_000_000_000


def stamp_ns(meta):
    stamp = meta.header.stamp
    return stamp.sec * 10**9 + stamp.nanosec if 0 <= stamp.nanosec < 10**9 else 0


def fresh(meta, now_ns, ttl_ns=TTL_NS):
    stamp = stamp_ns(meta)
    return (meta.valid and meta.schema_version == 1 and meta.revision > 0
            and bool(meta.source_id and meta.source_session_id)
            and stamp > 0 and 0 <= now_ns - stamp < ttl_ns)


def evidence_id(meta):
    return f'state:{meta.source_id}:{meta.source_session_id}:{meta.revision}'


def same_producer_session(snapshot, listing):
    return (snapshot.meta.source_id != listing.meta.source_id
            or snapshot.meta.source_session_id == listing.meta.source_session_id)


class InputStream:
    """Keep the newest source in the subscriber and exclude retired sessions."""

    def __init__(self, expected_source=''):
        self.expected_source = expected_source
        self.message = None
        self.received = 0.
        self.retired = deque(maxlen=32)

    def update(self, message):
        meta = message.meta
        if (meta.schema_version != 1 or not meta.source_id or not meta.source_session_id
                or (self.expected_source and meta.source_id != self.expected_source)
                or stamp_ns(meta) <= 0 or meta.revision <= 0):
            return False
        if self.message is not None:
            previous = self.message.meta
            if meta.source_id != previous.source_id or meta.source_session_id in self.retired:
                return False
            if meta.source_session_id == previous.source_session_id:
                if (meta.revision < previous.revision or stamp_ns(meta) < stamp_ns(previous)
                        or getattr(message, 'snapshot_id', 0) < getattr(self.message, 'snapshot_id', 0)):
                    return False
                if (meta.revision, stamp_ns(meta)) == (previous.revision, stamp_ns(previous)):
                    if message == self.message:
                        return False
                    self.received = float('-inf')
                    return True
            else:
                self.retired.append(previous.source_session_id)
        self.message, self.received = message, monotonic()
        return True

    def current(self, now_ns):
        if (self.message is not None and 0 <= monotonic() - self.received < TTL_NS / 1e9
                and fresh(self.message.meta, now_ns)):
            return self.message
        return None


def receiver_for(listing, agent):
    matching = [row for row in listing.agents if row.sender_agent_id == agent]
    if len(matching) != 1:
        return None
    row = matching[0]
    if row.agent_receive_generation and row.state in (AgentReceiveState.ACTIVE, AgentReceiveState.RECOVERY_SHADOW):
        return row
    return None
