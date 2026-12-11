"""Publish robot-scoped manipulation and transport opinions for development review."""

import re
from uuid import uuid4

from ax_interfaces.msg import AgentDecision, AgentProposal, AgentReceiveStateList
from ax_interfaces.msg import CandidatePreference, FleetSnapshot, GroupTaskStatus, LoadState
from ax_interfaces.msg import LocalizationHealth, OperationMode
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .agent_inputs import InputStream, evidence_id, fresh, receiver_for, same_producer_session
from .central_planner import EVENT, STATE


DEVELOPMENT_ROOT = '/ax/dev/team_sim/agent'
OPERATIONAL_ROOT = '/ax/fleet/agent'
ROLES = {'robot_1': 'MANIPULATOR', 'robot_2': 'TRANSPORTER',
         'robot_3': 'MANIPULATOR', 'robot_4': 'TRANSPORTER'}


class RobotAdvisory(Node):
    def __init__(self):
        super().__init__('robot_advisory')
        self.robot = self.declare_parameter('robot_id', '').value
        self.role = self.declare_parameter('role', ROLES.get(self.robot, '')).value
        self.team = self.declare_parameter('team_id', '').value
        profile = self.declare_parameter('topics_profile', 'development').value
        source = self.declare_parameter('d4_source_id', '').value
        if (not re.fullmatch(r'[a-z][a-z0-9_]{0,63}', self.robot)
                or self.role not in ('MANIPULATOR', 'TRANSPORTER')
                or self.role != ROLES.get(self.robot, self.role)
                or profile not in ('development', 'operational')
                or (source and not re.fullmatch(r'[a-z][a-z0-9_]{0,63}', source))
                or (profile == 'operational' and not re.fullmatch(r'[a-z][a-z0-9_]{0,63}', self.team))):
            raise ValueError('The team advisory requires a configured robot and its registered role')
        self.manipulator = self.role == 'MANIPULATOR'
        self.agent = 'agent_' + self.robot
        self.session = uuid4().hex
        self.receivers = InputStream(source)
        self.snapshots = InputStream(source)
        self.operational = profile == 'operational'
        self.assignment_scope = None
        self.last_opinion = None
        self.retry_after_snapshot = None
        root = DEVELOPMENT_ROOT
        snapshot_topic = f'{root}/{self.robot}/snapshot'
        self.modes = (OperationMode.ADVISORY,)
        if profile == 'operational':
            root = OPERATIONAL_ROOT
            snapshot_topic = f'/ax/{self.robot}/agent/snapshot'
            self.modes += (OperationMode.ASSISTED,)
        elif self.declare_parameter('enable_development_assisted', False).value:
            self.modes += (OperationMode.ASSISTED,)
        self.publisher = self.create_publisher(AgentProposal, root + '/' + self.agent + '/proposal', EVENT)
        self.create_subscription(AgentReceiveStateList, root + '/receive_state', self.on_receivers, STATE)
        self.create_subscription(FleetSnapshot, snapshot_topic, self.on_snapshot, STATE)
        self.create_subscription(AgentDecision, root + '/decision', self.on_decision, EVENT)

    def on_receivers(self, message):
        if self.receivers.update(message):
            self.consider()

    def on_snapshot(self, message):
        if self.snapshots.update(message):
            self.consider()

    def consider(self):
        now = self.get_clock().now().nanoseconds
        snapshot, listing = self.snapshots.current(now), self.receivers.current(now)
        if (snapshot is None or listing is None or not snapshot.snapshot_id
                or not same_producer_session(snapshot, listing)
                or not fresh(snapshot.mode.meta, now) or snapshot.mode.mode not in self.modes
                or snapshot.mode.system_state != OperationMode.SYSTEM_NORMAL or snapshot.mode.restoring):
            return
        if self.operational and (
                any(row.robot_id != self.robot for row in snapshot.robots)
                or any(row.team_id != self.team
                       or self.robot not in (row.manipulator_robot_id, row.transporter_robot_id)
                       for row in snapshot.tasks)):
            return
        receiver = receiver_for(listing, self.agent)
        robots = [row for row in snapshot.robots if row.robot_id == self.robot]
        tasks = [row for row in snapshot.tasks
                 if (row.manipulator_robot_id if self.manipulator else row.transporter_robot_id) == self.robot
                 and row.state in (GroupTaskStatus.ASSIGNED, GroupTaskStatus.RUNNING)
                 and (not self.team or row.team_id == self.team) and not row.hold_ids and not row.deferred]
        if receiver is None or len(robots) != 1 or len(tasks) != 1:
            return
        robot, task = robots[0], tasks[0]
        if (robot.role != self.role or not robot.assignment_id or not robot.assignment_generation
                or task.assignment_generation != robot.assignment_generation
                or robot.localization_state != LocalizationHealth.OK
                or not fresh(robot.localization_meta, now, 1_000_000_000)):
            return
        scope = (snapshot.meta.source_session_id, listing.meta.source_session_id,
                 receiver.agent_receive_generation, receiver.state, task.team_id, task.task_id,
                 robot.assignment_id, robot.assignment_generation, task.task_revision)
        if scope != self.assignment_scope:
            self.assignment_scope = scope
            self.last_opinion = None
            self.retry_after_snapshot = None
        common = dict(sender_agent_id=self.agent, agent_session_id=self.session,
                      agent_receive_generation=receiver.agent_receive_generation, schema_version=1,
                      team_id=task.team_id, target_robot_id=self.robot, task_id=task.task_id,
                      task_revision=task.task_revision, snapshot_id=snapshot.snapshot_id,
                      assignment_id=robot.assignment_id, assignment_generation=robot.assignment_generation,
                      object_id=task.object_id)
        if not self.manipulator:
            key = (robot.load_state, robot.load_meta.source_session_id, robot.localization_meta.source_session_id)
            if (not self.can_send(key, snapshot.snapshot_id) or not robot.load_applicable
                    or robot.load_state not in (LoadState.EMPTY, LoadState.STOWED)
                    or not fresh(robot.load_meta, now, 500_000_000)):
                return
            self.send(key, AgentProposal(
                **common, proposal_id='proposal-' + str(uuid4()), action=AgentProposal.NO_ACTION,
                evidence_state_ids=[evidence_id(robot.load_meta), evidence_id(robot.localization_meta)],
                explanation='Transporter has a known cargo state and fresh localization for this assignment',
            ))
            return
        candidates = [group for group in snapshot.candidate_sets
                      if group.robot_id == self.robot and group.object_id == task.object_id
                      and group.scene_revision and group.candidate_set_id
                      and fresh(group.meta, now, 1_000_000_000)]
        if len(candidates) != 1:
            return
        group = candidates[0]
        ids = [row.candidate_id for row in group.candidates]
        if '' in ids or len(ids) != len(set(ids)):
            return
        usable = {row.candidate_id for row in group.candidates if row.reachable and row.collision_free}
        preferred = next((key for key in group.default_ranking if key in usable), None)
        key = (group.meta.source_session_id, group.candidate_set_id, group.scene_revision,
               group.constraint_version, preferred)
        if not preferred or not self.can_send(key, snapshot.snapshot_id):
            return
        identifier = 'proposal-' + str(uuid4())
        self.send(key, AgentProposal(
            **common, proposal_id=identifier, action=AgentProposal.PREFER_CANDIDATE,
            evidence_state_ids=[evidence_id(group.meta)],
            candidate=CandidatePreference(proposal_id=identifier, candidate_set_id=group.candidate_set_id,
                                          candidate_id=preferred, scene_revision=group.scene_revision),
            explanation='Highest ranked reachable and collision-free candidate in the scoped snapshot',
        ))

    def can_send(self, key, snapshot_id):
        return (self.last_opinion is None or key != self.last_opinion[0]
                or (self.retry_after_snapshot is not None and snapshot_id > self.retry_after_snapshot))

    def send(self, key, message):
        attempted_again = self.last_opinion is not None and key == self.last_opinion[0]
        self.publisher.publish(message)
        self.last_opinion = (key, message.proposal_id, message.snapshot_id, attempted_again)
        self.retry_after_snapshot = None

    def on_decision(self, message):
        if (self.last_opinion is None or message.sender_agent_id != self.agent
                or message.plan_id or message.plan_revision != 0):
            return
        _, proposal_id, snapshot_id, attempted_again = self.last_opinion
        if (message.proposal_id != proposal_id or message.snapshot_id != snapshot_id
                or message.decision != message.REJECTED or message.reason_code != 'STALE_SNAPSHOT'
                or attempted_again):
            return
        self.retry_after_snapshot = snapshot_id
        self.consider()


def main():
    rclpy.init()
    node = None
    try:
        node = RobotAdvisory()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
