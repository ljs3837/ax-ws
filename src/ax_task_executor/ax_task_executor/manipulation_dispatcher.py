"""A3 ExecuteLocalTask와 C4 ManipulateObject Action 사이의 내부 dispatcher."""

import json
import time

from ax_interfaces.action import ExecuteLocalTask, ManipulateObject
from ax_interfaces.msg import ResultStatus
from rclpy.action import ActionClient
from rclpy.action import CancelResponse, GoalResponse
from rclpy.clock import Clock, ClockType
from rclpy.task import Future
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields


class ManipulationDispatcher:
    """배정 확인·C4 Goal·A3 원장 수명을 하나의 실행 경로로 묶습니다."""

    TASK_OPERATIONS = {
        ExecuteLocalTask.Goal.PICK_AND_STOW: ManipulateObject.Goal.PICK,
        ExecuteLocalTask.Goal.UNLOAD_AND_PLACE: ManipulateObject.Goal.PLACE,
    }

    def __init__(self, node):
        """
        A3 요청을 C4 조작 Action으로 전달할 실행 연결을 준비한다.

        입력은 상위 A3 노드이며 결과는 C4 Action 결과와 A3 실행 원장으로
        돌아간다. Action client는 지정된 로봇의 C4 서버에만 연결한다.
        """
        self.node = node
        self.assignment_wait_s = 2.0
        self.timeout_s = 30.0
        self.client = ActionClient(
            node, ManipulateObject,
            f'/ax/{node.robot_id}/manipulation/execute',
            callback_group=node.action_group)
        self._cancelled = set()

    def accept(self, request):
        """
        상위 작업 요청의 형식과 필수 실행 식별자를 먼저 검사한다.

        지원하지 않는 작업, 배정·물체·상대 로봇·목표 pose가 없으면 물리
        실행 전에 거부한다. 반환값은 ROS GoalResponse이다.
        """
        # C4가 재검증할 수 있도록 execution, peer, object, pose를 모두 요구합니다.
        if request.task_kind not in self.TASK_OPERATIONS:
            return GoalResponse.REJECT
        execution = request.execution
        if (not execution.execution_id or not execution.assignment_id
                or execution.assignment_generation <= 0 or not request.object_id
                or not request.peer_robot_id):
            return GoalResponse.REJECT
        operation = self.TASK_OPERATIONS[request.task_kind]
        pose = request.pick_pose if operation == ManipulateObject.Goal.PICK else request.place_pose
        if not pose.header.frame_id:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def admitted(self, _handle):
        """A3 Goal 접수 뒤 별도 상태 변경 없이 C4 전달을 준비한다."""
        # 실제 C4 UUID는 send_goal_async가 반환한 뒤에만 알 수 있으므로 여기서는 기록하지 않습니다.
        return None

    def cancel(self, handle):
        """상위 Goal 취소를 내부 목록에 기록해 실행 루프에 전달한다."""
        # 실행 중인 child Goal은 execute 루프가 cancel ACK를 확인한 뒤 정리합니다.
        self._cancelled.add(self._goal_key(handle))
        return CancelResponse.ACCEPT

    async def execute(self, handle):
        """
        A3 실행을 예약하고 C4 조작 결과를 상위 결과로 변환한다.

        실행 ID 중복, 오래된 배정, C4 미준비, 취소, 시간 초과와 예외는
        물리 실행을 중단하거나 불확실 결과로 기록한다.
        """
        execution = handle.request.execution
        key = self._goal_key(handle)
        child = None
        registered = False
        claimed = False
        try:
            cached = self.node.store.cached_result(execution.execution_id)
            # 같은 execution_id의 완료 결과는 물리 동작을 다시 만들지 않고 재사용한다.
            if cached is not None:
                result = ExecuteLocalTask.Result()
                set_message_fields(result, cached)
                self._finish_handle(handle, result)
                return result

            request_fingerprint = json.dumps(
                message_to_ordereddict(handle.request), sort_keys=True,
                separators=(',', ':'))
            if not self.node.store.reserve(execution.execution_id,
                                           request_fingerprint, 'OPERATIONAL'):
                # 동일 ID에 다른 요청이 있으면 중복 물리 실행을 막기 위해 거부한다.
                return self._failed(handle, 'EXECUTION_ID_CONFLICT')
            claimed = self.node.state.claim(execution.execution_id, False)[1]
            self.node.start_task_authority(execution)
            if not await self._wait_for_assignment(handle, execution):
                # 현재 배정 세대가 확인되지 않으면 C4가 작업을 시작할 수 없다.
                return self._failed(handle, 'ASSIGNMENT_STALE')

            if not self.client.wait_for_server(timeout_sec=1.0):
                # C4 서버가 준비되지 않은 상태에서는 상위 작업을 성공으로 보지 않는다.
                return self._failed(handle, 'C4_UNAVAILABLE')
            goal = self._make_goal(handle.request)
            send_future = self.client.send_goal_async(goal)
            child = await self._wait_future(send_future, 1.0, handle)
            if child is None or not child.accepted:
                return self._failed(handle, 'C4_GOAL_REJECTED')

            child_uuid = bytes(child.goal_id.uuid).hex()
            self.node.register_manipulation_goal(
                execution, child_uuid, goal.budgets)
            registered = True
            result_future = child.get_result_async()
            deadline = time.monotonic() + self.timeout_s
            while not result_future.done():
                if (handle.is_cancel_requested or key in self._cancelled
                        or not self._authority_valid(execution)):
                    # 취소·권한 상실은 하위 Goal을 먼저 정지시킨 뒤 불확실 결과로 남긴다.
                    await self._cancel_child(child, result_future)
                    return self._failed(handle, 'CANCEL_UNCERTAIN')
                if time.monotonic() >= deadline:
                    # 제한 시간을 넘긴 하위 동작은 완료를 기다리지 않고 안전한 실패로 끝낸다.
                    await self._cancel_child(child, result_future)
                    return self._failed(handle, 'C4_TIMEOUT')
                await self._pause(0.05)

            response = result_future.result()
            result = self._map_result(response.result)
            return self._finish(handle, execution, child_uuid, result)
        except Exception as error:
            self.node.get_logger().error(f'A3 C4 dispatcher failed: {error!r}')
            return self._failed(handle, 'DISPATCHER_UNCERTAIN', str(error))
        finally:
            if registered:
                self.node.finish_manipulation_goal(execution.execution_id,
                                                   bytes(child.goal_id.uuid).hex())
            self.node.stop_task_authority(execution.execution_id)
            if claimed:
                self.node.state.release(execution.execution_id)
            self._cancelled.discard(key)

    def _make_goal(self, request):
        """상위 A3 요청을 C4 ManipulateObject Goal 형식으로 변환한다."""
        # ExecuteLocalTask의 작업별 pose만 C4 계약의 단일 target_pose로 변환합니다.
        operation = self.TASK_OPERATIONS[request.task_kind]
        pose = request.pick_pose if operation == ManipulateObject.Goal.PICK else request.place_pose
        goal = ManipulateObject.Goal()
        goal.peer_robot_id = request.peer_robot_id
        goal.execution = request.execution
        # 상위 A3 단계명은 PICK_AND_STOW/UNLOAD_AND_PLACE이지만 C4의
        # ExecutionRef.operation은 실제 하위 동작 PICK/PLACE로 정규화합니다.
        goal.execution.operation = ('PICK' if operation == ManipulateObject.Goal.PICK
                                    else 'PLACE')
        goal.object_id = request.object_id
        goal.operation = operation
        goal.target_pose = pose
        goal.budgets = request.budgets
        goal.lease_generation = 0
        goal.has_candidate_preference = False
        return goal

    async def _wait_for_assignment(self, handle, execution):
        """현재 배정 세대가 요청 세대와 일치할 때까지 제한 시간 동안 기다린다."""
        deadline = time.monotonic() + self.assignment_wait_s
        while time.monotonic() < deadline:
            if handle.is_cancel_requested:
                return False
            with self.node.authority.lock:
                if self.node.authority.assignment == (
                        execution.assignment_id, execution.assignment_generation):
                    return True
            await self._pause(0.05)
        return False

    async def _wait_future(self, future, timeout_s, handle):
        """ROS Future를 기다리고 완료 결과 또는 제한 초과 시 None을 반환한다."""
        deadline = time.monotonic() + timeout_s
        while not future.done() and time.monotonic() < deadline:
            if handle is not None and handle.is_cancel_requested:
                return None
            await self._pause(0.02)
        return future.result() if future.done() else None

    async def _cancel_child(self, child, result_future):
        """C4 하위 Goal에 취소를 요청하고 결과 도착 여부를 확인한다."""
        cancel_future = child.cancel_goal_async()
        await self._wait_future(cancel_future, 1.0, None)
        if not result_future.done():
            return

    async def _pause(self, seconds):
        """ROS steady timer로 비동기 루프를 잠시 양보한다."""
        # rclpy Action callback에는 asyncio event loop이 없으므로 ROS Future와
        # STEADY timer로 양보하여 다른 lease·assignment callback을 계속 처리합니다.
        wake = Future()
        timer = self.node.create_timer(
            seconds, lambda: wake.set_result(True) if not wake.done() else None,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
            callback_group=self.node.action_group)
        try:
            await wake
        finally:
            self.node.destroy_timer(timer)

    def _authority_valid(self, execution):
        """현재 배정 세대와 lease가 상위 실행의 권한과 일치하는지 확인한다."""
        with self.node.authority.lock:
            context = self.node.authority.context
            return (self.node.authority.assignment ==
                    (execution.assignment_id, execution.assignment_generation)
                    and context is not None and not context.revoked)

    def _map_result(self, c4_result):
        """C4 결과의 상태·적재·예산 정보를 A3 결과 메시지로 복사한다."""
        result = ExecuteLocalTask.Result()
        result.status = c4_result.status
        result.load_state = c4_result.object_hold_state
        result.object_hold_state = c4_result.object_hold_state
        result.usage = c4_result.usage
        result.need_reobservation_move = c4_result.need_reobservation_move
        result.observation_reason = c4_result.observation_reason
        return result

    def _failed(self, handle, code, detail=''):
        """실패 또는 실행 불확실 결과를 만들고 상위 Action을 종료한다."""
        result = ExecuteLocalTask.Result()
        result.status.outcome = (
            ResultStatus.UNCERTAIN if 'UNCERTAIN' in code else ResultStatus.FAILED)
        result.status.error_code = code
        result.status.detail = detail
        self._finish_handle(handle, result)
        return result

    def _finish(self, handle, execution, child_uuid, result):
        """최종 결과를 A3 원장에 저장하고 상위 Goal을 완료한다."""
        saved = self.node.store.result(
            execution.execution_id, lambda _value: message_to_ordereddict(result))
        final = ExecuteLocalTask.Result()
        set_message_fields(final, saved)
        self._finish_handle(handle, final)
        return final

    @staticmethod
    def _finish_handle(handle, result):
        """결과 상태에 따라 ROS Action handle을 성공·취소·중단으로 마감한다."""
        if result.status.outcome == ResultStatus.SUCCEEDED:
            handle.succeed()
        elif result.status.outcome == ResultStatus.CANCELED and handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.abort()

    @staticmethod
    def _goal_key(handle):
        """ROS Goal UUID를 취소 목록에서 사용할 문자열 키로 변환한다."""
        return bytes(handle.goal_id.uuid).hex()
