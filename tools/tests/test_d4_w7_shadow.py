"""D4 W7 shadow 판정의 중복·문맥·연속 통과 규칙을 검증한다."""

import sqlite3
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src" / "ax_d4"))

from ax_d4.w7_shadow import PlanShadowLedger


def test_shadow_requires_ten_new_valid_plans_and_ignores_duplicates():
    """동일 계획은 한 번만 세고 새 계획 열 건이 되어야 해제를 허용한다."""
    ledger = PlanShadowLedger(sqlite3.connect(":memory:"))
    for index in range(1, 10):
        result = ledger.record("agent_central", f"plan-{index}", 1, f"body-{index}",
                               "snapshot:1:generation:1", True, "OK")
        assert result.consecutive_passes == index
        assert not result.released
    duplicate = ledger.record("agent_central", "plan-9", 1, "body-9",
                              "snapshot:1:generation:1", True, "OK")
    assert duplicate.duplicate
    assert duplicate.consecutive_passes == 9
    result = ledger.record("agent_central", "plan-10", 1, "body-10",
                           "snapshot:1:generation:1", True, "OK")
    assert result.released


def test_shadow_failure_resets_consecutive_passes_without_counting_operational_budget():
    """실패는 연속 통과를 끊지만 D4 운영 재시도 예산과 별개로 기록한다."""
    ledger = PlanShadowLedger(sqlite3.connect(":memory:"))
    for index in range(1, 4):
        ledger.record("agent_central", f"pass-{index}", 1, f"pass-{index}",
                      "snapshot:1:generation:1", True, "OK")
    failed = ledger.record("agent_central", "bad", 1, "bad", "snapshot:1:generation:1",
                           False, "EVIDENCE_MISMATCH")
    assert failed.consecutive_passes == 0
    assert not failed.released
    row = ledger.connection.execute(
        "SELECT total_passes, total_failures FROM shadow_state WHERE agent_id=?",
        ("agent_central",),
    ).fetchone()
    assert tuple(row) == (3, 1)


def test_shadow_context_change_resets_previous_release():
    """snapshot 또는 수신 세대가 바뀌면 이전 문맥의 통과를 재사용하지 않는다."""
    ledger = PlanShadowLedger(sqlite3.connect(":memory:"), required_passes=2)
    ledger.record("agent_central", "old-1", 1, "old-1", "snapshot:1:generation:1",
                  True, "OK")
    assert ledger.record("agent_central", "old-2", 1, "old-2", "snapshot:1:generation:1",
                         True, "OK").released
    changed = ledger.record("agent_central", "new-1", 1, "new-1",
                            "snapshot:2:generation:1", True, "OK")
    assert changed.consecutive_passes == 1
    assert not changed.released


def test_shadow_rejects_body_change_for_same_plan_revision():
    """같은 계획 ID·revision의 본문 변경은 중복 재사용으로 처리하지 않는다."""
    ledger = PlanShadowLedger(sqlite3.connect(":memory:"))
    ledger.record("agent_central", "plan-1", 1, "body-1", "snapshot:1:generation:1",
                  True, "OK")
    with pytest.raises(ValueError, match="body changed"):
        ledger.record("agent_central", "plan-1", 1, "body-2", "snapshot:1:generation:1",
                      True, "OK")


def test_shadow_does_not_reuse_a_duplicate_from_an_old_context():
    """문맥이 바뀐 뒤 과거 중복 계획은 해제 상태를 되살리지 않는다."""
    ledger = PlanShadowLedger(sqlite3.connect(":memory:"), required_passes=1)
    first = ledger.record("agent_central", "plan-1", 1, "body-1",
                          "snapshot:1:generation:1", True, "OK")
    assert first.released
    current = ledger.record("agent_central", "plan-2", 1, "body-2",
                            "snapshot:2:generation:1", True, "OK")
    assert current.consecutive_passes == 1
    stale = ledger.record("agent_central", "plan-1", 1, "body-1",
                          "snapshot:1:generation:1", True, "OK")
    assert stale.duplicate
    assert not stale.released
    assert stale.reason == "STALE_CONTEXT"


def test_shadow_requires_a_real_boolean_acceptance_value():
    """판정 입력은 정수 0·1이 아닌 실제 bool이어야 한다."""
    ledger = PlanShadowLedger(sqlite3.connect(":memory:"))
    with pytest.raises(ValueError, match="accepted must be a boolean"):
        ledger.record("agent_central", "plan-1", 1, "body-1",
                      "snapshot:1:generation:1", 1, "OK")
