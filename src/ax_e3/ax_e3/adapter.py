"""E3 W6 inference adapter core.

이 모듈은 추론 결과를 계약에 맞는 제안/계획으로 변환하지만,
직접적인 로봇 작동이나 실행 승인을 수행하지 않는다.
"""

from __future__ import annotations

import json
import re
import uuid
from dataclasses import dataclass
from enum import IntEnum, StrEnum
from pathlib import Path
from typing import Any, Callable, Mapping


class AdapterError(ValueError):
    """계약 또는 안전 전제조건을 만족하지 못한 추론 결과."""


class AgentReasoningState(IntEnum):
    """E3 Agent 추론의 비활성·진행·수락·거부·fallback 상태를 나타낸다."""
    DISABLED = 0
    IDLE = 1
    REASONING = 2
    VALIDATING = 3
    ACCEPTED = 4
    REJECTED = 5
    FALLBACK = 6


class AgentAction(StrEnum):
    """E3가 D4에 전달할 수 있는 제안 동작의 제한된 목록이다."""
    NO_ACTION = "NO_ACTION"
    ASSIGN_TASK = "ASSIGN_TASK"
    DEFER_TASK = "DEFER_TASK"
    RECOMMEND_RETRY = "RECOMMEND_RETRY"
    RECOMMEND_REASSIGN = "RECOMMEND_REASSIGN"
    REQUEST_HOLD = "REQUEST_HOLD"
    REQUEST_RESUME_REVIEW = "REQUEST_RESUME_REVIEW"
    PREFER_CANDIDATE = "PREFER_CANDIDATE"
    MOVE_TO_LOCATION = "MOVE_TO_LOCATION"
    WAIT_AT_LOCATION = "WAIT_AT_LOCATION"


@dataclass(frozen=True)
class TrustedIdentity:
    """D4/SROS2 경로에서 주입되는 신뢰 메타데이터."""

    sender_agent_id: str
    agent_session_id: str
    agent_receive_generation: int
    schema_version: int = 1
    authenticated: bool = False

    def validate(self) -> None:
        """발신자 ID·세션·세대·schema·인증 상태를 검증한다.

        입력값이 하나라도 맞지 않으면 E3 어댑터가 제안이나 계획을 만들지
        않도록 예외를 발생시킨다. 이는 인증되지 않은 Agent 출력의 전파를 막는다.
        """
        # 허용된 Agent 이름만 D4 검증 경로에 들어오도록 제한한다.
        if not re.fullmatch(r"agent_[a-z0-9_]+|agent_central", self.sender_agent_id):
            raise AdapterError("invalid sender_agent_id")
        if not re.fullmatch(r"[a-zA-Z0-9_.:-]+", self.agent_session_id):
            raise AdapterError("invalid agent_session_id")
        if self.agent_receive_generation < 0:
            raise AdapterError("invalid agent_receive_generation")
        if self.schema_version != 1:
            raise AdapterError("unsupported schema_version")
        # SROS2 또는 상위 인증 결과가 없으면 fail-closed로 종료한다.
        if not self.authenticated:
            raise AdapterError("authentication is not verified")


class AgentAdapter:
    """추론 출력을 AgentProposal/AgentPlan 데이터로 제한하는 어댑터."""

    _ID = re.compile(r"^[A-Za-z0-9_.:@-]+$")
    _UUID_ID = re.compile(r"^[A-Za-z0-9_.:@-]+-[0-9a-f]{8}-[0-9a-f]{4}-4[0-9a-f]{3}-[89ab][0-9a-f]{3}-[0-9a-f]{12}$")
    _PROPOSAL_ACTIONS = {item.value for item in AgentAction}

    def __init__(self, identity: TrustedIdentity, *, clock: Callable[[], float] | None = None) -> None:
        """검증된 발신자 정보를 보관하고 추론 상태를 IDLE로 시작한다."""
        identity.validate()
        self.identity = identity
        self._clock = clock
        self.state = AgentReasoningState.IDLE

    @staticmethod
    def parse_json(output: str | Mapping[str, Any]) -> dict[str, Any]:
        """JSON 객체만 허용하고 중복 키와 비객체 루트를 차단한다."""
        if isinstance(output, Mapping):
            value = dict(output)
        elif isinstance(output, str):
            try:
                value = json.loads(output, object_pairs_hook=AgentAdapter._reject_duplicates)
            except (json.JSONDecodeError, AdapterError) as exc:
                raise AdapterError(f"invalid inference JSON: {exc}") from exc
        else:
            raise AdapterError("inference output must be JSON object or mapping")
        if not isinstance(value, dict):
            raise AdapterError("inference output root must be an object")
        return value

    @staticmethod
    def _reject_duplicates(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
        """JSON 객체의 중복 키를 거부해 마지막 값으로 덮어쓰는 입력을 막는다."""
        value: dict[str, Any] = {}
        for key, item in pairs:
            if key in value:
                raise AdapterError(f"duplicate JSON key: {key}")
            value[key] = item
        return value

    @classmethod
    def _require_id(cls, value: Any, field: str) -> str:
        """식별자가 문자열이며 허용된 문자 집합인지 확인하고 반환한다."""
        if not isinstance(value, str) or not cls._ID.fullmatch(value):
            raise AdapterError(f"invalid {field}")
        return value

    @classmethod
    def _require_uuid_id(cls, value: Any, field: str) -> str:
        """일반 식별자 뒤에 UUIDv4가 붙은 형식인지 확인한다."""
        text = cls._require_id(value, field)
        if not cls._UUID_ID.fullmatch(text):
            raise AdapterError(f"{field} must end with UUIDv4")
        return text

    def _metadata(self, snapshot_id: int) -> dict[str, Any]:
        """D4가 발신자·세대·schema와 대조할 메타데이터를 구성한다."""
        return {
            "sender_agent_id": self.identity.sender_agent_id,
            "agent_session_id": self.identity.agent_session_id,
            "agent_receive_generation": self.identity.agent_receive_generation,
            "schema_version": self.identity.schema_version,
            "snapshot_id": snapshot_id,
        }

    @staticmethod
    def _snapshot(value: Any) -> int:
        """snapshot ID가 양의 정수인지 확인해 오래된 입력 판정을 준비한다."""
        if type(value) is not int or value <= 0:
            raise AdapterError("invalid snapshot_id")
        return value

    def begin_reasoning(self) -> int:
        """추론 시작 상태를 기록하고 AgentReasoningState 값을 반환한다."""
        self.state = AgentReasoningState.REASONING
        return int(self.state)

    def reject(self) -> int:
        """현재 Agent 출력을 거부 상태로 바꾸고 상태 값을 반환한다."""
        self.state = AgentReasoningState.REJECTED
        return int(self.state)

    def fallback(self) -> int:
        """검증 실패 시 규칙 기반 대체 경로 상태를 기록하고 반환한다."""
        self.state = AgentReasoningState.FALLBACK
        return int(self.state)

    def build_proposal(self, output: str | Mapping[str, Any], context: Mapping[str, Any]) -> dict[str, Any]:
        """제안 메시지를 생성한다. 반환값은 D4 수신 검증 전의 데이터일 뿐이다."""
        data = self.parse_json(output)
        snapshot_id = self._snapshot(context.get("snapshot_id"))
        # Agent가 본 snapshot과 현재 D4 입력이 다르면 오래된 제안을 전달하지 않는다.
        if data.get("snapshot_id") != snapshot_id:
            self.reject()
            raise AdapterError("stale snapshot_id")
        action = data.get("action")
        if action not in self._PROPOSAL_ACTIONS:
            self.reject()
            raise AdapterError("unsupported proposal action")
        proposal_id = self._require_uuid_id(data.get("proposal_id"), "proposal_id")
        team_id = self._require_id(data.get("target_team_id"), "target_team_id")
        target_robot_id = data.get("target_robot_id")
        if target_robot_id is not None:
            target_robot_id = self._require_id(target_robot_id, "target_robot_id")
            allowed = set(context.get("allowed_robot_ids", ()))
            # 대상 로봇이 이번 입력 범위 밖이면 Agent가 임의 대상을 선택한 것으로 보고 거부한다.
            if allowed and target_robot_id not in allowed:
                self.reject()
                raise AdapterError("target robot is out of scope")
        result = self._metadata(snapshot_id)
        result.update({"proposal_id": proposal_id, "action": action, "target_team_id": team_id})
        if target_robot_id is not None:
            result["target_robot_id"] = target_robot_id
        for field in ("task_id", "assignment_id", "task_revision", "location_id", "candidate_robot_id", "priority"):
            if field in data:
                result[field] = data[field]
        evidence_ids = data.get("evidence_ids", [])
        if not isinstance(evidence_ids, list) or not all(isinstance(item, str) and self._ID.fullmatch(item) for item in evidence_ids):
            self.reject()
            raise AdapterError("invalid evidence_ids")
        result["evidence_ids"] = list(evidence_ids)
        if "explanation" in data:
            if not isinstance(data["explanation"], str):
                raise AdapterError("explanation must be text")
            result["explanation"] = data["explanation"]
        self.state = AgentReasoningState.ACCEPTED
        return result

    def build_plan(self, output: str | Mapping[str, Any], context: Mapping[str, Any]) -> dict[str, Any]:
        """E1 draft를 검증한 뒤 AgentPlan 필드를 추가한다."""
        # 전체 AgentPlan은 중앙 Agent만 발행할 수 있으며 로봇 Agent는 제안만 보낸다.
        if self.identity.sender_agent_id != "agent_central":
            self.reject()
            raise AdapterError("only agent_central may publish AgentPlan")
        data = self.parse_json(output)
        snapshot_id = self._snapshot(context.get("snapshot_id"))
        # 계획의 근거 snapshot이 현재 snapshot과 다르면 stale 계획으로 거부한다.
        if data.get("snapshot_id") != snapshot_id:
            self.reject()
            raise AdapterError("stale snapshot_id")
        try:
            from ax_e1.planning import validate_draft
        except ModuleNotFoundError:
            planning_path = Path(__file__).parents[2] / "ax_e1" / "planning.py"
            import importlib.util
            spec = importlib.util.spec_from_file_location("ax_e1.planning", planning_path)
            if spec is None or spec.loader is None:
                raise AdapterError("E1 planning validator is unavailable")
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            validate_draft = module.validate_draft
        try:
            e1_context = context.get("e1_context", context)
            draft = dict(data)
            draft.pop("plan_id", None)
            draft.pop("plan_revision", None)
            validate_draft(draft, e1_context)
        except Exception as exc:
            self.reject()
            raise AdapterError(f"invalid E1 plan draft: {exc}") from exc
        plan_id = self._require_uuid_id(data.get("plan_id"), "plan_id")
        plan_revision = data.get("plan_revision", 1)
        if not isinstance(plan_revision, int) or plan_revision < 1:
            raise AdapterError("invalid plan_revision")
        result = self._metadata(snapshot_id)
        result.update({
            "plan_id": plan_id,
            "plan_revision": plan_revision,
            "team_id": data["team_id"],
            "task_ids": data["task_ids"],
            "steps": data["steps"],
        })
        if "explanation" in data:
            result["explanation"] = data["explanation"]
        self.state = AgentReasoningState.ACCEPTED
        return result
