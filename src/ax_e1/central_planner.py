"""Read fleet snapshots, validate one draft per snapshot and submit it to D4."""

from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import re
import subprocess
import time
from uuid import uuid4

from ax_interfaces.msg import AgentDecision, AgentPlan, AgentReasoningState
from ax_interfaces.msg import AgentReceiveState, AgentReceiveStateList, FleetSnapshot, GroupTaskStatus
from ax_interfaces.msg import OperationMode
from jsonschema import ValidationError
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields

from .agent_inputs import InputStream, fresh, receiver_for, same_producer_session
from .inference_adapter import PROMPT, infer
from .planning import SCHEMA, validate_draft


AGENT = 'agent_central'
ROOT = '/ax/fleet/agent'
STATE = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
EVENT = QoSProfile(depth=50)


def read_route_policy(regions_file, policy_file, *, use_sim_time, profile):
    if not regions_file and not policy_file:
        return None
    if not (regions_file and policy_file):
        raise ValueError('Provide both the D3 policy and its B3 regions')

    from ax_corridor_manager.policy import load_policy
    from ax_environment.regions import parse_regions

    raw = Path(regions_file).read_bytes()
    regions = parse_regions(raw.decode('utf-8'))
    task_topic = '/ax/fleet/tasks' if profile == 'operational' else '/ax/dev/team_sim/fleet_tasks'
    corridors, entry, _ = load_policy(policy_file, raw, regions,
                                      use_sim_time=use_sim_time, task_topic=task_topic)
    if not corridors:
        return None
    policy = json.loads(Path(policy_file).read_text(encoding='utf-8'))
    return {'map_revision': regions['map_revision'], 'allowed_entry_side': entry,
            'corridors': list(corridors), 'emergency_destinations': policy.get('emergency_destinations', {})}


class CentralPlanner(Node):
    def __init__(self):
        super().__init__('e1_central_planner')
        self.team = self.declare_parameter('team_id', 'team_1').value
        self.model = self.declare_parameter('model_id', '').value
        self.command = json.loads(self.declare_parameter('inference_argv_json', '[]').value)
        self.timeout = self.declare_parameter('inference_timeout_s', 1.5).value
        self.predicates = json.loads(self.declare_parameter('predicates_json', '{}').value)
        self.registered_steps = json.loads(self.declare_parameter('registered_transfer_steps_json', '[]').value)
        source = self.declare_parameter('d4_source_id', '').value
        profile = self.declare_parameter('topics_profile', 'operational').value
        regions = self.declare_parameter('route_regions_file', '').value
        policy = self.declare_parameter('route_policy_file', '').value
        if (not self.team or not isinstance(self.command, list)
                or not isinstance(self.registered_steps, list)
                or profile not in ('development', 'operational')
                or (source and not re.fullmatch(r'[a-z][a-z0-9_]{0,63}', source))
                or not all(isinstance(arg, str) and arg for arg in self.command)
                or not isinstance(self.predicates, dict)
                or any(owner not in 'ABCD' or len(owner) != 1 or not isinstance(values, list)
                       or any(not isinstance(value, str) for value in values)
                       for owner, values in self.predicates.items())
                or not 0 < self.timeout < 3):
            raise ValueError('Invalid central planner configuration')
        self.route_policy = read_route_policy(regions, policy,
                                              use_sim_time=self.get_parameter('use_sim_time').value,
                                              profile=profile)
        self.session = uuid4().hex
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.accepted_modes = (OperationMode.ADVISORY, OperationMode.ASSISTED)
        if profile == 'development' and not self.declare_parameter('enable_development_assisted', False).value:
            self.accepted_modes = (OperationMode.ADVISORY,)
        self.snapshot = InputStream(source)
        self.receivers = InputStream(source)
        self.pending = self.awaiting = self.attempted = None
        self.pending_obsolete = False
        self.status = AgentReasoningState.DISABLED
        self.latency = 0.
        self.revision = 0
        self.plan_pub = self.create_publisher(AgentPlan, ROOT + '/' + AGENT + '/plan', EVENT)
        self.state_pub = self.create_publisher(
            AgentReasoningState, ROOT + '/' + AGENT + '/reasoning_state', STATE)
        self.create_subscription(FleetSnapshot, ROOT + '/snapshot',
                                 self.snapshot.update, STATE)
        self.create_subscription(AgentReceiveStateList, ROOT + '/receive_state',
                                 self.receivers.update, STATE)
        self.create_subscription(AgentDecision, ROOT + '/decision', self.decision, EVENT)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.1, self.tick, clock=self.steady)
        self.create_timer(1., self.publish_state, clock=self.steady)

    def active_inputs(self):
        clock = self.get_clock().now().nanoseconds
        snapshot, listing = self.snapshot.current(clock), self.receivers.current(clock)
        if snapshot is None or listing is None or not same_producer_session(snapshot, listing):
            return None
        mode = snapshot.mode
        if (not snapshot.snapshot_id or not fresh(mode.meta, clock) or mode.restoring
                or mode.system_state != OperationMode.SYSTEM_NORMAL
                or mode.mode not in self.accepted_modes
                or snapshot.missing_sources or not fresh(snapshot.inventory.meta, clock)):
            return None
        receiver = receiver_for(listing, AGENT)
        if receiver is None:
            return None
        return snapshot, receiver

    def tick(self):
        inputs = self.active_inputs()
        if self.pending:
            future, identity, started, context = self.pending
            self.pending_obsolete |= inputs is None or self.identity(*inputs) != identity
            if not future.done():
                if self.pending_obsolete:
                    # The worker can finish, but a quarantined or superseded generation cannot publish.
                    self.set_status(AgentReasoningState.DISABLED if not inputs else AgentReasoningState.FALLBACK)
                return
            self.pending = None
            self.latency = time.monotonic() - started
            if self.pending_obsolete or self.latency >= 3.:
                self.set_status(AgentReasoningState.DISABLED if not inputs else AgentReasoningState.FALLBACK)
                return
            try:
                draft = validate_draft(future.result(), context)
            except (ValueError, ValidationError, TypeError, KeyError, OSError, RecursionError,
                    subprocess.SubprocessError) as error:
                self.get_logger().warning(f'Central draft discarded: {type(error).__name__}')
                self.set_status(AgentReasoningState.FALLBACK)
                return
            if draft['decision'] == 'NO_ACTION':
                self.set_status(AgentReasoningState.IDLE)
                return
            plan = AgentPlan(sender_agent_id=AGENT, agent_session_id=self.session,
                             agent_receive_generation=identity[3], plan_id='plan-' + str(uuid4()),
                             plan_revision=1, schema_version=1)
            try:
                set_message_fields(plan, {key: value for key, value in draft.items() if key != 'decision'})
            except (AssertionError, AttributeError, TypeError, ValueError) as error:
                self.get_logger().warning(f'Central draft could not be encoded: {type(error).__name__}')
                self.set_status(AgentReasoningState.FALLBACK)
                return
            self.plan_pub.publish(plan)
            self.awaiting = (plan.plan_id, plan.snapshot_id, time.monotonic() + 3., identity)
            self.set_status(AgentReasoningState.VALIDATING)
            return
        if not inputs:
            self.awaiting = None
            self.set_status(AgentReasoningState.DISABLED)
            return
        if self.awaiting:
            if time.monotonic() >= self.awaiting[2] or self.identity(*inputs) != self.awaiting[3]:
                self.awaiting = None
                self.set_status(AgentReasoningState.FALLBACK)
            return
        snapshot, receiver = inputs
        identity = self.identity(snapshot, receiver)
        if identity == self.attempted:
            return
        self.attempted = identity
        context = self.planning_context(snapshot)
        if not context['tasks']:
            self.set_status(AgentReasoningState.IDLE)
            return
        payload = dict(prompt=PROMPT, schema=SCHEMA, context=context,
                       snapshot=message_to_ordereddict(snapshot))
        view = payload['snapshot']
        scoped_tasks = [task for task in view['tasks'] if task['task_id'] in context['tasks']]
        task_robots = {task[role] for task in scoped_tasks
                       for role in ('manipulator_robot_id', 'transporter_robot_id') if task[role]}
        object_ids = {task['object_id'] for task in scoped_tasks}
        hold_ids = {identifier for task in scoped_tasks for identifier in task['hold_ids']}
        failures = {task['failure_event_id'] for task in scoped_tasks if task['failure_event_id']}
        view['tasks'] = scoped_tasks
        view['inventory']['items'] = [item for item in view['inventory']['items'] if item['object_id'] in object_ids]
        view['candidate_sets'] = [group for group in view['candidate_sets']
                                  if group['object_id'] in object_ids and group['robot_id'] in task_robots]
        view['holds'] = [hold for hold in view['holds'] if hold['hold_id'] in hold_ids]
        view['open_failures'] = [failure for failure in view['open_failures']
                                 if failure['failure_event_id'] in failures]
        started = time.monotonic()
        self.pending_obsolete = False
        self.pending = (self.pool.submit(infer, self.command, self.model, payload, self.timeout),
                        identity, started, context)
        self.set_status(AgentReasoningState.REASONING)

    def identity(self, snapshot, receiver):
        return (snapshot.meta.source_session_id, snapshot.snapshot_id, snapshot.mode.mode,
                receiver.agent_receive_generation, receiver.state,
                self.receivers.message.meta.source_session_id)

    def planning_context(self, snapshot):
        allowed = (GroupTaskStatus.QUEUED, GroupTaskStatus.ASSIGNED, GroupTaskStatus.RUNNING)
        route_policy = self.route_policy
        if route_policy is not None and route_policy['map_revision'] != snapshot.inventory.map_revision:
            route_policy = None
        return dict(snapshot_id=snapshot.snapshot_id, usable=True, team_id=self.team,
                    tasks={
                        task.task_id: {'object_id': task.object_id,
                                       'assignment': {'MANIPULATOR': task.manipulator_robot_id,
                                                      'TRANSPORTER': task.transporter_robot_id}}
                        for task in snapshot.tasks if task.team_id == self.team and task.state in allowed
                        and not task.hold_ids and not task.deferred},
                    locations={loc.location_id: loc.purpose for loc in snapshot.inventory.locations
                               if loc.location_revision and loc.map_revision == snapshot.inventory.map_revision
                               and loc.state not in (loc.UNKNOWN, loc.INACTIVE)},
                    robot_roles={robot.robot_id: robot.role for robot in snapshot.robots
                                 if robot.role in ('MANIPULATOR', 'TRANSPORTER')},
                    route_policy=route_policy,
                    registered_transfer_steps=self.registered_steps,
                    predicates=self.predicates)

    def decision(self, message):
        if (not self.awaiting or time.monotonic() >= self.awaiting[2]
                or message.sender_agent_id != AGENT or message.plan_revision != 1
                or message.proposal_id
                or (message.plan_id, message.snapshot_id) != self.awaiting[:2]):
            return
        inputs = self.active_inputs()
        if inputs is None or self.identity(*inputs) != self.awaiting[3]:
            return
        if message.decision == message.ACCEPTED and (
                inputs[0].mode.mode != OperationMode.ASSISTED or inputs[1].state != AgentReceiveState.ACTIVE):
            self.awaiting = None
            self.set_status(AgentReasoningState.FALLBACK)
            return
        states = {message.ACCEPTED: AgentReasoningState.ACCEPTED,
                  message.REJECTED: AgentReasoningState.REJECTED,
                  message.RECORDED_ONLY: AgentReasoningState.IDLE}
        if message.decision in states:
            self.awaiting = None
            self.set_status(states[message.decision])

    def set_status(self, status):
        if self.status != status:
            self.status = status
            self.publish_state()

    def publish_state(self):
        now = self.get_clock().now()
        if now.nanoseconds <= 0:
            return
        self.revision += 1
        message = AgentReasoningState(sender_agent_id=AGENT, state=self.status,
                                      model_id=self.model, last_latency_s=self.latency)
        message.meta.header.stamp = now.to_msg()
        message.meta.schema_version = 1
        message.meta.source_id = AGENT
        message.meta.source_session_id = self.session
        message.meta.revision = self.revision
        message.meta.valid = True
        self.state_pub.publish(message)


def main():
    rclpy.init()
    node = None
    try:
        node = CentralPlanner()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.pool.shutdown()
            node.destroy_node()
        rclpy.try_shutdown()
