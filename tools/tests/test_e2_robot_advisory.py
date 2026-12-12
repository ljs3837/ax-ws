from copy import deepcopy
from types import SimpleNamespace

from ax_e1.agent_inputs import InputStream
from ax_e1.robot_advisory import RobotAdvisory
from ax_interfaces.msg import AgentDecision, AgentProposal, AgentReceiveState, AgentReceiveStateList
from ax_interfaces.msg import CandidateSet, FleetSnapshot, GraspCandidate, GroupTaskStatus, LoadState
from ax_interfaces.msg import LocalizationHealth, OperationMode, RobotSummary, StateMeta
from builtin_interfaces.msg import Time


class AdvisoryProbe:
    consider = RobotAdvisory.consider
    on_snapshot = RobotAdvisory.on_snapshot
    on_decision = RobotAdvisory.on_decision
    can_send = RobotAdvisory.can_send
    send = RobotAdvisory.send

    def __init__(self, robot, role):
        self.robot, self.role = robot, role
        self.manipulator = role == 'MANIPULATOR'
        self.agent = 'agent_' + robot
        self.session, self.team = 'e2-session', 'team_dev'
        self.operational, self.modes = True, (OperationMode.ASSISTED,)
        self.now = 10_000_000_000
        self.receivers = InputStream('d4')
        self.snapshots = InputStream('d4')
        self.assignment_scope = self.last_opinion = self.retry_after_snapshot = None
        self.messages = []
        self.publisher = SimpleNamespace(publish=self.messages.append)

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=self.now))


def evidence(probe):
    meta = StateMeta(valid=True, revision=1, schema_version=1, source_id='d4', source_session_id='session')
    meta.header.stamp = Time(sec=10)
    probe.receivers.update(AgentReceiveStateList(meta=meta, agents=[AgentReceiveState(
        sender_agent_id=probe.agent, agent_receive_generation=7, state=AgentReceiveState.ACTIVE)]))
    robot = RobotSummary(robot_id=probe.robot, role=probe.role, assignment_id='assignment-a',
                         assignment_generation=1, localization_meta=deepcopy(meta),
                         localization_state=LocalizationHealth.OK, load_meta=deepcopy(meta),
                         load_state=LoadState.STOWED, load_applicable=not probe.manipulator)
    task = GroupTaskStatus(team_id=probe.team, task_id='task-a', object_id='box-a', task_revision=1,
                           manipulator_robot_id='robot_1', transporter_robot_id='robot_2',
                           assignment_generation=1, state=GroupTaskStatus.RUNNING)
    mode = OperationMode(meta=deepcopy(meta), mode=OperationMode.ASSISTED, system_state=OperationMode.SYSTEM_NORMAL)
    return FleetSnapshot(meta=meta, snapshot_id=1, mode=mode, robots=[robot], tasks=[task])


def advance(snapshot):
    newer = deepcopy(snapshot)
    newer.meta.revision += 1
    newer.snapshot_id += 1
    return newer


def test_transporter_proposal_rejects_stale_load_and_changed_assignment():
    probe = AdvisoryProbe('robot_2', 'TRANSPORTER')
    snapshot = evidence(probe)
    snapshot.robots[0].load_meta.header.stamp = Time(sec=9, nanosec=500_000_000)
    probe.on_snapshot(snapshot)
    assert probe.messages == []

    newer = advance(snapshot)
    newer.robots[0].load_meta.header.stamp = Time(sec=10)
    newer.robots[0].assignment_generation = 2
    probe.on_snapshot(newer)
    assert probe.messages == []

    matched = advance(newer)
    matched.tasks[0].assignment_generation = 2
    probe.on_snapshot(matched)
    proposal, = probe.messages
    assert proposal.action == AgentProposal.NO_ACTION
    assert proposal.target_robot_id == 'robot_2'
    assert proposal.assignment_generation == 2


def test_manipulator_only_recommends_own_valid_candidate_and_retries_once():
    probe = AdvisoryProbe('robot_1', 'MANIPULATOR')
    snapshot = evidence(probe)
    snapshot.robots.append(RobotSummary(robot_id='robot_2'))
    own = CandidateSet(meta=deepcopy(snapshot.meta), robot_id=probe.robot, object_id='box-a',
                       candidate_set_id='own', scene_revision=2,
                       default_ranking=['collides', 'reachable'], candidates=[
                           GraspCandidate(candidate_id='collides', reachable=True, collision_free=False),
                           GraspCandidate(candidate_id='reachable', reachable=True, collision_free=True)])
    foreign = deepcopy(own)
    foreign.robot_id = 'robot_3'
    snapshot.candidate_sets = [foreign, own]
    probe.on_snapshot(snapshot)
    assert probe.messages == []

    scoped = advance(snapshot)
    scoped.robots = scoped.robots[:1]
    probe.on_snapshot(scoped)
    first, = probe.messages
    assert first.action == AgentProposal.PREFER_CANDIDATE
    assert first.candidate.candidate_set_id == 'own'
    assert first.candidate.candidate_id == 'reachable'

    probe.on_decision(AgentDecision(sender_agent_id=probe.agent, proposal_id=first.proposal_id,
                                    snapshot_id=first.snapshot_id, reason_code='STALE_SNAPSHOT',
                                    decision=AgentDecision.REJECTED))
    newer = advance(scoped)
    probe.on_snapshot(newer)
    _, retry = probe.messages
    assert retry.proposal_id != first.proposal_id
    probe.on_decision(AgentDecision(sender_agent_id=probe.agent, proposal_id=retry.proposal_id,
                                    snapshot_id=retry.snapshot_id, reason_code='STALE_SNAPSHOT',
                                    decision=AgentDecision.REJECTED))
    probe.on_snapshot(advance(newer))
    assert len(probe.messages) == 2
