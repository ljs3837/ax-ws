"""Match an already accepted D4 candidate preference to a pending D2 dispatch."""

from collections import OrderedDict

from ax_interfaces.msg import AgentDecision, AgentProposal, AgentReceiveState, OperationMode
from rosidl_runtime_py.convert import message_to_ordereddict


def _fresh(meta, now, ttl_s):
    stamp = meta.header.stamp
    return (meta.valid and meta.schema_version == 1 and meta.revision > 0
            and bool(meta.source_id and meta.source_session_id) and 0 <= stamp.nanosec < 10**9
            and (stamp.sec > 0 or stamp.sec == 0 and stamp.nanosec > 0)
            and 0 <= now - (stamp.sec + stamp.nanosec / 1e9) < ttl_s)


class AgentPreferences:
    def __init__(self, source):
        self.source = source
        self.state = {}
        self.retired = {'snapshot': set(), 'receivers': set()}
        self.proposals = OrderedDict()
        self.decisions = OrderedDict()
        self.plans = OrderedDict()
        self.plan_decisions = OrderedDict()

    def received(self):
        """Show which agent input never arrived (diagnostics only)."""
        return dict(snapshot='snapshot' in self.state, receivers='receivers' in self.state,
                    plans=len(self.plans), plan_decisions=len(self.plan_decisions))

    def observe(self, kind, message, now):
        meta = message.meta
        if meta.source_id != self.source or meta.source_session_id in self.retired[kind]:
            return
        previous = self.state.get(kind)
        if previous:
            old = previous[0].meta
            if old.source_session_id != meta.source_session_id:
                self.retired[kind].add(old.source_session_id)
                self.proposals.clear()
                self.decisions.clear()
                self.plans.clear()
                self.plan_decisions.clear()
            elif meta.revision < old.revision or (
                    meta.header.stamp.sec, meta.header.stamp.nanosec) < (
                    old.header.stamp.sec, old.header.stamp.nanosec):
                return
            elif (meta.revision, meta.header.stamp) == (old.revision, old.header.stamp):
                if message != previous[0]:
                    self.state[kind] = previous[0], float('-inf')
                return
        self.state[kind] = message, now.boottime_s

    def cache(self, table, identifier, message, now):
        if not identifier:
            return
        previous = table.get(identifier)
        if previous:
            if previous[0] != message:
                table[identifier] = None, now.boottime_s
            return
        table[identifier] = message, now.boottime_s
        if len(table) > 128:
            table.popitem(last=False)

    def proposal(self, robot, message, now):
        if (message.sender_agent_id == 'agent_' + robot and message.target_robot_id == robot
                and message.action == AgentProposal.PREFER_CANDIDATE and message.schema_version == 1
                and message.agent_session_id):
            self.cache(self.proposals, message.proposal_id, message, now)

    def decision(self, message, now):
        if not message.plan_id and not message.plan_revision:
            self.cache(self.decisions, message.proposal_id, message, now)
        elif message.sender_agent_id == 'agent_central' and not message.proposal_id and message.plan_revision:
            self.cache(self.plan_decisions, (message.plan_id, message.plan_revision), message, now)

    def plan(self, message, now):
        if (message.sender_agent_id == 'agent_central' and message.schema_version == 1
                and message.agent_session_id and message.plan_id and message.plan_revision):
            self.cache(self.plans, (message.plan_id, message.plan_revision), message, now)

    def _assisted_context(self, now, agent_id):
        if not now.time_valid:
            return None
        snapshot_entry, receivers_entry = self.state.get('snapshot'), self.state.get('receivers')
        if not snapshot_entry or not receivers_entry:
            return None
        stamp = now.sim_time_s
        if any(not _fresh(msg.meta, stamp, 3.) or not 0 <= now.boottime_s - received < 3.
               for msg, received in (snapshot_entry, receivers_entry)):
            return None
        snapshot, receivers = snapshot_entry[0], receivers_entry[0]
        mode = snapshot.mode
        if (snapshot.meta.source_session_id != receivers.meta.source_session_id
                or not _fresh(mode.meta, stamp, 3.) or mode.meta.source_id != self.source
                or mode.meta.source_session_id != snapshot.meta.source_session_id
                or mode.mode != OperationMode.ASSISTED or mode.system_state != OperationMode.SYSTEM_NORMAL
                or mode.restoring or snapshot.missing_sources):
            return None
        active = [row for row in receivers.agents if row.sender_agent_id == agent_id]
        if len(active) != 1 or active[0].state != AgentReceiveState.ACTIVE:
            return None
        return snapshot, active[0]

    def accepted_plan(self, now):
        context = self._assisted_context(now, 'agent_central')
        if context is None:
            return None
        snapshot, receiver = context
        for identifier, (plan, received) in reversed(self.plans.items()):
            decision, decided = self.plan_decisions.get(identifier, (None, 0.))
            if (plan is not None and decision is not None and decision.decision == AgentDecision.ACCEPTED
                    and plan.snapshot_id == decision.snapshot_id == snapshot.snapshot_id
                    and plan.agent_receive_generation == receiver.agent_receive_generation > 0
                    and 0 <= now.boottime_s - received < 3. and 0 <= now.boottime_s - decided < 3.):
                return plan, snapshot
        return None

    def choose(self, intent, now, matches_target):
        if intent.operation != 'PICK_AND_STOW':
            return None
        agent_id = 'agent_' + intent.robot_id
        context = self._assisted_context(now, agent_id)
        if context is None:
            return None
        snapshot, receiver = context
        for identifier, (proposal, received) in reversed(self.proposals.items()):
            decision, decided = self.decisions.get(identifier, (None, 0.))
            if (proposal is None or decision is None or decision.decision != AgentDecision.ACCEPTED
                    or decision.sender_agent_id != agent_id or proposal.sender_agent_id != agent_id
                    or not 0 <= now.boottime_s - received < 3. or not 0 <= now.boottime_s - decided < 3.
                    or proposal.snapshot_id != snapshot.snapshot_id or decision.snapshot_id != snapshot.snapshot_id
                    or not proposal.agent_receive_generation
                    or proposal.agent_receive_generation != receiver.agent_receive_generation
                    or not matches_target(snapshot, proposal)):
                continue
            return message_to_ordereddict(proposal.candidate)
        return None
