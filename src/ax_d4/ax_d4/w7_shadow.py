"""D4 W7 중앙 계획 shadow 검증 결과를 영속화한다."""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
import sqlite3


@dataclass(frozen=True)
class ShadowResult:
    """한 계획의 shadow 판정과 현재 연속 통과 상태를 표현한다."""

    accepted: bool
    duplicate: bool
    consecutive_passes: int
    required_passes: int
    released: bool
    reason: str


class PlanShadowLedger:
    """운영 예산과 분리된 D4 W7 shadow 판정 상태를 SQLite에 기록한다."""

    def __init__(self, connection: sqlite3.Connection, required_passes: int = 10):
        if type(required_passes) is not int or required_passes <= 0:
            raise ValueError("required_passes must be a positive integer")
        self.connection = connection
        self.required_passes = required_passes
        self._initialize()


    def _initialize(self) -> None:
        """shadow 상태와 중복 판정에 필요한 최소 원장을 만든다."""
        self.connection.execute(
            """
            CREATE TABLE IF NOT EXISTS shadow_state (
                agent_id TEXT PRIMARY KEY,
                context_key TEXT NOT NULL,
                consecutive_passes INTEGER NOT NULL,
                total_passes INTEGER NOT NULL,
                total_failures INTEGER NOT NULL,
                released INTEGER NOT NULL,
                last_reason TEXT NOT NULL
            )
            """
        )
        self.connection.execute(
            """
            CREATE TABLE IF NOT EXISTS shadow_plans (
                agent_id TEXT NOT NULL,
                plan_id TEXT NOT NULL,
                plan_revision INTEGER NOT NULL,
                body_digest TEXT NOT NULL,
                accepted INTEGER NOT NULL,
                reason TEXT NOT NULL,
                PRIMARY KEY(agent_id, plan_id, plan_revision)
            )
            """
        )
        self.connection.commit()


    @staticmethod
    def _digest(body: str) -> str:
        """계획 본문을 저장 가능한 고정 길이 식별자로 만든다."""
        if not isinstance(body, str) or not body:
            raise ValueError("plan body must be non-empty")
        return hashlib.sha256(body.encode("utf-8")).hexdigest()


    def record(self, agent_id: str, plan_id: str, plan_revision: int, body: str,
               context_key: str, accepted: bool, reason: str) -> ShadowResult:
        """계획 판정을 기록하고 shadow 연속 통과 상태를 반환한다."""
        if (not isinstance(agent_id, str) or not isinstance(plan_id, str)
                or not isinstance(context_key, str) or not isinstance(reason, str)
                or not agent_id or not plan_id or not context_key or not reason):
            raise ValueError("shadow identifiers and reason are required")
        if type(plan_revision) is not int or plan_revision <= 0:
            raise ValueError("plan_revision must be positive")
        if type(accepted) is not bool:
            raise ValueError("accepted must be a boolean")
        digest = self._digest(body)
        existing = self.connection.execute(
            """
            SELECT body_digest, accepted, reason FROM shadow_plans
            WHERE agent_id=? AND plan_id=? AND plan_revision=?
            """, (agent_id, plan_id, plan_revision)).fetchone()
        if existing:
            if existing[0] != digest:
                raise ValueError("shadow plan body changed for the same plan revision")
            state = self._state(agent_id)
            # 문맥이 바뀐 뒤 과거 계획을 재전송해 해제 상태를 되살리지 않는다.
            if state is None or state[1] != context_key:
                return ShadowResult(False, True, 0, self.required_passes, False,
                                    "STALE_CONTEXT")
            return ShadowResult(bool(existing[1]), True, state[2], self.required_passes,
                                bool(state[5]), existing[2])

        state = self._state(agent_id)
        if state is None or state[1] != context_key:
            consecutive, total_passes, total_failures = 0, 0, 0
        else:
            consecutive, total_passes, total_failures = state[2:5]
        if accepted:
            consecutive += 1
            total_passes += 1
        else:
            consecutive = 0
            total_failures += 1
        released = consecutive >= self.required_passes
        with self.connection:
            self.connection.execute(
                """
                INSERT INTO shadow_plans
                    (agent_id, plan_id, plan_revision, body_digest, accepted, reason)
                VALUES (?, ?, ?, ?, ?, ?)
                """, (agent_id, plan_id, plan_revision, digest, int(accepted), reason))
            self.connection.execute(
                """
                INSERT INTO shadow_state
                    (agent_id, context_key, consecutive_passes, total_passes,
                     total_failures, released, last_reason)
                VALUES (?, ?, ?, ?, ?, ?, ?)
                ON CONFLICT(agent_id) DO UPDATE SET
                    context_key=excluded.context_key,
                    consecutive_passes=excluded.consecutive_passes,
                    total_passes=excluded.total_passes,
                    total_failures=excluded.total_failures,
                    released=excluded.released,
                    last_reason=excluded.last_reason
                """, (agent_id, context_key, consecutive, total_passes,
                       total_failures, int(released), reason))
        return ShadowResult(bool(accepted), False, consecutive, self.required_passes,
                            released, reason)


    def _state(self, agent_id: str):
        """현재 Agent의 shadow 상태를 읽는다."""
        return self.connection.execute(
            """
            SELECT agent_id, context_key, consecutive_passes, total_passes,
                   total_failures, released, last_reason
            FROM shadow_state WHERE agent_id=?
            """, (agent_id,)).fetchone()
