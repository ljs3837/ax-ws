"""W8 독립 범위의 E3·D4·E4 안전 경계를 한 번에 확인한다.

실제 ROS 노드나 물리 장치를 실행하지 않고, 정식 보안 정책의 discovery 권한,
D4 shadow 기록의 실행 비침범, E4 평가 보고서의 실행 차단 표시를 검증한다.
각 시험은 W7 통합 시험을 반복하지 않고 W8에서 유지해야 할 경계만 확인한다.
"""

import sqlite3
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

# 시험 파일의 위치를 기준으로 저장소 루트를 계산한다.
# 운영 패키지를 설치하거나 환경을 바꾸지 않고 저장소 안의 검증 대상 모듈만 불러오기 위한 경로다.
ROOT = Path(__file__).resolve().parents[2]

# W8 시험은 정식 도구와 D4 shadow 구현을 직접 호출하므로 두 모듈의 저장소 경로를 우선 검색한다.
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "src" / "ax_d4"))

# E4 오프라인 평가 하네스: 실제 실행이 아닌 품질·안전 경계 집계를 담당한다.
from agent_evaluation import evaluate  # noqa: E402
# E3 정식 보안 정책 생성기: ROS discovery와 Agent 통신 권한의 기준 산출물이다.
from provision_team_agent_security import make_policy  # noqa: E402
# D4 Shadow 원장: 계획 검증 결과를 운영 실행과 분리해 기록한다.
from ax_d4.w7_shadow import PlanShadowLedger  # noqa: E402


def _topic_names(policy: ET.Element, direction: str) -> set[str]:
    """정책 XML에서 허용된 publish 또는 subscribe topic 이름을 모은다.

    입력값은 정책 생성기가 반환한 XML 요소와 검사할 방향 문자열이며, 반환값은
    해당 방향으로 허용된 topic 이름 집합이다. XML 권한의 세부 표현을 시험 본문에서
    반복하지 않도록 이 함수에서 공통으로 추출한다.
    """
    return {
        item.text
        for profile in policy.findall(".//profile")
        for area in profile.findall("./topics")
        if area.get(direction) == "ALLOW"
        for item in area.findall("topic")
        if item.text
    }


def test_e3_policy_keeps_discovery_permission_for_agent_profiles() -> None:
    """E3 정책 생성기가 Agent profile의 ROS discovery 송수신 권한을 유지하는지 확인한다.

    `robot_1`과 plant profile을 포함한 정식 정책을 입력으로 사용하며, publish와
    subscribe 양쪽에 `ros_discovery_info`가 있으면 통과한다. 이 시험은 XML 정책
    구조만 확인하므로 실제 ROS 노드 연결의 통과를 대신하지 않는다.
    """
    policy = make_policy(["robot_1"], include_plant=True)

    # Fast DDS discovery가 차단되면 허용된 AgentPlan 통신도 연결되지 않으므로
    # 모든 Agent profile에 내부 discovery topic 권한이 있어야 한다.
    # Fast DDS XML permission artifact는 topic 이름에서 선행 slash를 생략한다.
    assert "ros_discovery_info" in _topic_names(policy, "publish")
    assert "ros_discovery_info" in _topic_names(policy, "subscribe")


def test_d4_shadow_result_has_no_operational_execution_effect() -> None:
    """D4 shadow 판정이 별도 SQLite 기록만 만들고 운영 실행 상태를 만들지 않는지 확인한다.

    인메모리 SQLite 연결과 정상 계획 하나를 입력으로 사용한다. 결과가 release여도
    원장에는 `shadow_state`와 `shadow_plans`만 남고 운영 작업·예산·권한 테이블이
    생성되지 않으면 통과한다.
    """
    connection = sqlite3.connect(":memory:")
    ledger = PlanShadowLedger(connection, required_passes=1)

    # 통과 결과도 shadow 원장 안에서만 release로 표시되어야 하며,
    # 실제 작업·예산·권한 테이블이나 실행 callback을 만들지 않아야 한다.
    result = ledger.record(
        "agent_central", "w8-plan-1", 1, "w8-body-1",
        "snapshot:1:generation:1", True, "OK",
    )

    assert result.released
    assert result.accepted
    tables = {
        row[0]
        for row in connection.execute(
            "SELECT name FROM sqlite_master WHERE type='table'"
        )
    }
    assert tables == {"shadow_state", "shadow_plans"}


def test_d4_shadow_generation_change_resets_release_and_rejects_old_context() -> None:
    """D4 shadow의 배정 세대 변경이 이전 누적 승인과 이전 세대 재전송을 차단하는지 확인한다.

    입력값은 같은 Agent가 두 세대에서 제출한 정상 계획이며, 반환값의 연속 통과 수와
    release 상태를 비교한다. 세대가 바뀌면 이전 세대의 누적 승인을 이어받지 않고,
    이전 계획을 다시 보내도 STALE_CONTEXT로 거절되는 것이 통과 기준이다.
    """
    connection = sqlite3.connect(":memory:")
    ledger = PlanShadowLedger(connection, required_passes=2)
    old_context = "snapshot:1:generation:1"
    new_context = "snapshot:1:generation:2"

    # 첫 세대에서만 필요한 연속 통과를 채워 release가 발생하는지 확인한다.
    first = ledger.record(
        "agent_central", "w8-generation-old-1", 1, "old-body-1",
        old_context, True, "OK",
    )
    second = ledger.record(
        "agent_central", "w8-generation-old-2", 1, "old-body-2",
        old_context, True, "OK",
    )
    assert first.consecutive_passes == 1
    assert second.released

    # 배정 세대가 바뀌면 이전 세대 승인 누적을 이어받지 않아야 한다.
    changed = ledger.record(
        "agent_central", "w8-generation-new-1", 1, "new-body-1",
        new_context, True, "OK",
    )
    assert changed.consecutive_passes == 1
    assert not changed.released

    # 이전 세대 계획의 재전송은 중복으로 기록하되 현재 세대의 release를 복구하지 않는다.
    replayed = ledger.record(
        "agent_central", "w8-generation-old-1", 1, "old-body-1",
        old_context, True, "OK",
    )
    assert replayed.duplicate
    assert replayed.reason == "STALE_CONTEXT"
    assert not replayed.released


def test_e4_comparison_report_declares_observation_only_boundary() -> None:
    """E4 OFF/ASSISTED 비교 보고서가 품질 집계와 실행을 분리하는지 확인한다.

    OFF와 ASSISTED의 관측 입력을 평가 하네스에 전달하고, 반환 보고서가 실행 요청을
    만들지 않으며 Shadow 결과를 관측값으로 표시하면 통과한다. 실제 효과 비교나
    ASSISTED 종단 운용은 이 오프라인 시험의 범위에 포함하지 않는다.
    """
    report = evaluate([
        {"mode": "OFF", "decision": "NO_ACTION", "latency_s": 0.1},
        {"mode": "ASSISTED", "decision": "RECORDED_ONLY", "latency_s": 0.2},
    ])

    # 평가 하네스는 모드별 관측 지표만 계산하고 어떤 실행 명령도 요청하지 않는다.
    assert report["safety_boundary"] == {
        "execution_requested": False,
        "shadow_results_are_observations": True,
    }
