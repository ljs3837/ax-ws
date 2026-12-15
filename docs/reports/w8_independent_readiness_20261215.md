# W8 독립 작업 준비·경계 검증 증적

검증일: 2026-12-15
브랜치: `feature/sy`
기준 문서: `docs/management/TEAM_SCHEDULE.md`, `docs/design/INTERFACE_CONTRACT.md`, `docs/design/DETAILED_DESIGN.md`
대상 시험: `tools/tests/test_w8_independent_readiness.py`

## W8 담당과 범위

TEAM_SCHEDULE의 W8 행에 따라 엄승연 담당 독립 범위는 E3 마무리, E4 OFF/ASSISTED 비교 준비,
D4 격리·shadow이다. 이번 작업은 W7 ROS 통합 시험을 반복하지 않고, W8에서 계속 지켜야 하는
보안·실행 분리 경계를 새 회귀 시험으로 고정했다.

## 검증 결과

| 항목 | 구현 상태 | 검증 방식 | 결과 | 실제 검증 여부 |
|---|---|---|---|---|
| E3 정책 discovery 권한 | 기존 정식 정책 생성기 유지 | `make_policy()`가 Agent/plant profile의 `ros_discovery_info` publish·subscribe 권한을 만드는지 확인 | 통과 | 모의 XML 정책 검증 |
| D4 Shadow stale·중복·세대 불일치·실행 분리 | 기존 `PlanShadowLedger` 유지 | 별도 SQLite 기록, 세대 변경 시 누적 승인 초기화, 이전 세대 재전송 차단을 확인 | 통과 | 인메모리 회귀 검증 |
| E4 OFF/ASSISTED 비교 준비 | 기존 `agent_evaluation` 하네스 유지 | 모드별 지표를 계산하면서 `execution_requested=false`, shadow를 관측값으로 표시하는지 확인 | 통과 | 오프라인 검증 |

실행 결과:

```text
...                                                                      [100%]
4 passed in 0.10s
```

## 안전·보안 경계

- E3 XML 정책은 Fast DDS discovery에 필요한 `ros_discovery_info` 권한을 포함한다.
- 실제 SROS2 허용·거부 통신은 W7 증적에서 이미 완료했으며, 이번 시험에서는 중복 실행하지 않았다.
- D4 shadow의 통과는 운영 예산·lease·물리 Action·실행 권한을 만들지 않는다.
- D4 shadow는 `snapshot:1:generation:1`에서 `snapshot:1:generation:2`로 바뀌면
  연속 통과를 다시 세고, 이전 세대 중복 재전송은 `STALE_CONTEXT`로 처리한다.
- E4 하네스는 OFF/ADVISORY/ASSISTED 지표를 집계하지만 실행 명령을 요청하지 않는다.
- 실제 ASSISTED 종단 운용은 E1 중앙 Agent, E2 Agent, D2 입력과 공동 검증 전까지 완료로 표시하지 않는다.

## 미완료·선행 작업

- E1 ASSISTED 연결: 종수 담당 중앙 Agent와 G5 인증·D4 종단 계약 필요
- E2 및 D2 실제 입력 연결: 종수 담당 Agent·관제 구현과 실제 D2/C3 입력 필요
- B3 실제 YOLO 평가: B1 영상·영역 정의·데이터셋·가중치 필요
- E4 실제 OFF/ASSISTED 효과 비교: A~D 종단 입력과 공동 시험 필요

이번 W8 변경은 새 시험 파일과 증적 문서만 추가했으며, 공통 계약·안전 판정·운영 코드·팀원 담당 코드는 변경하지 않았다.
