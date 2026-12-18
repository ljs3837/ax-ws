# T1~T5 최종 시험 준비 점검

점검일: 2026-12-15  
브랜치: `feature/sy`  
기준 문서: [`TEAM_SCHEDULE.md`](../management/TEAM_SCHEDULE.md), [`INTERFACE_CONTRACT.md`](../design/INTERFACE_CONTRACT.md), [`DETAILED_DESIGN.md`](../design/DETAILED_DESIGN.md)

## 1. 점검 범위와 결론

T1~T3는 P6 종단·장애·반복·장시간 시험이고, T4~T5는 P7 결함 수정·회귀·다른 PC 재현·최종 인계 시험이다.
따라서 이미 통과한 W0~W8 단위·계약 시험을 다시 실행하지 않고, 기존 시험을 공동 시험에서 재사용할 수 있는지와
시험 전에 고정해야 할 입력·로그·판정 기준을 확인했다.

이번 점검에서는 운영 코드와 공통 계약을 변경하지 않았다. 기존 시험 스크립트가 필요한 결함 재현 경로를 이미
제공하므로 신규 재현 스크립트는 추가하지 않았다.

## 2. 담당 기능별 시험 준비 상태

| 담당 | 최종 시험 항목 | 준비 상태 | 실제 검증 여부 | 남은 작업 |
|---|---|---|---|---|
| 엄승연 D4 | Shadow stale·중복·세대 불일치·실행 비침범 | 독립 준비 완료 | W7 실제 ROS와 W8 인메모리 회귀 증적 있음 | P6에서 D2·E 입력과 실제 재계획·격리 상태를 공동 관측 |
| 엄승연 D4 | 권한 만료·재시작·복구·실행 ID 중복 | 시험 절차 준비 | 일부 단위·ROS 시험 증적 있음 | A3·D2·E1/E2 연결 후 장애주입 및 원장 대조 |
| 엄승연 E3 | 인증 실패·발신자 위조·stale snapshot·허용/거부 통신 | 독립 준비 완료 | W7 SROS2 허용·거부 통신 및 W8 정책 구조 확인 완료 | 공동 환경에서 키·enclave·domain 재현 및 E1/E2 종단 연결 |
| 엄승연 E4 | OFF/ADVISORY/ASSISTED 품질 비교 | 입력·지표 준비 완료 | 오프라인 하네스 및 JSONL 재현성 검증 완료 | 동일 초기 조건의 실제 A~D 종단 반복시험 |
| 엄승연 B3·A4·C4·D3 | 환경·안전·조작·통로 관련 담당 시험 | 기존 증적 대조 완료 | 단위·모의·일부 ROS 증적 있음 | 공동 P6에서 실제 센서·구동·인계·장애 조건 재확인 |

## 3. 기존 증적과 미검증 항목 대조

### 확인된 증적

- [`w7_ros_runtime_20261215.md`](w7_ros_runtime_20261215.md): ax_interfaces·ax_d4 빌드, AgentPlan→AgentDecision 연결, stale 거부, SROS2 허용·거부 통신.
- [`w8_independent_readiness_20261215.md`](w8_independent_readiness_20261215.md): E3 discovery 권한, D4 Shadow 실행 분리·세대 변경, E4 관측 전용 경계.
- [`test_d4_w7_shadow.py`](../../tools/tests/test_d4_w7_shadow.py): 새 계획만 누적, 중복 무시, 실패 시 연속 승인 초기화, context 변경, 본문 변경, 이전 context 재사용 차단.
- [`test_e3_adapter.py`](../../tools/tests/test_e3_adapter.py): 인증 실패 폐쇄, 신뢰 metadata, stale snapshot·범위·중복 JSON key·Agent 권한 검증.
- [`test_e4_agent_evaluation.py`](../../tools/tests/test_e4_agent_evaluation.py): 모드별 지표, 잘못된 입력 거부, JSONL 재현성.

### 아직 공동시험이 필요한 항목

- 4대 두 역할 쌍의 실제 작업, 반복 입고, 동시 예약, 장시간 부하.
- A4 실제 구동 차단과 D4 계획 검증·예산·격리의 종단 상호작용.
- E1 중앙 Agent·E2 로봇 Agent·D2 실제 snapshot의 ASSISTED 연결.
- 장애 주입 뒤 재시작·복구·예비 재배정·이전 세대 및 이전 실행 ID 차단.
- 동일 초기 조건에서 OFF와 ASSISTED를 각각 최소 10회 이상 비교하는 최종 평가.
- 다른 PC에서 ROS·Gazebo·보안 artifact·모델·데이터 경로를 재현하는 시험.

## 4. 재현 스크립트와 로그 형식 점검

### 기존 스크립트 재사용 순서

1. 순수 계약 시험: D4 Shadow, E3 adapter, E4 평가 하네스를 먼저 실행한다.
2. ROS 시험: 반드시 ROS setup, 격리 build/install, 전용 `ROS_DOMAIN_ID`, 시험 domain 잠금 검사를 먼저 수행한다.
3. SROS2 시험: 생성한 permission artifact의 domain과 실행 셸의 `ROS_DOMAIN_ID`가 같은지 기록한 뒤 허용·거부 통신을 확인한다.
4. 종단시험: A~D 실제 입력과 독립 관측기를 함께 실행하고, 원장 기록만으로 중복 0건을 단정하지 않는다.

### 현재 확인된 로그 형식

- ROS·통합 시험: JUnit XML과 stdout/stderr `.log` 증적을 함께 보존한다.
- E4 평가: 한 줄에 한 건의 JSONL을 입력하고 `mode`, `decision`, `latency_s`, `safety_stop`,
  `human_intervention`, 선택적 `quality_pass`를 기록한다.
- D4 Shadow: `shadow_state`와 `shadow_plans` 원장을 결과 근거로 보존한다.

### T1~T5 공통 기록 필드

공동 시험에서는 다음 필드를 모든 결과에 붙인다. 이는 기존 운영 계약을 바꾸는 것이 아니라 시험 증적의
공통 envelope다.

```json
{
  "run_id": "t1-<uuid>",
  "scenario_id": "TC-xx-or-E-xx",
  "git_commit": "<tested-commit>",
  "host_id": "<host>",
  "ros_distro": "jazzy",
  "ros_domain_id": 0,
  "mode": "OFF|ADVISORY|ASSISTED",
  "sim_time": true,
  "expected": "<pass-condition>",
  "observed": "<observation>",
  "decision": "PASS|FAIL|UNKNOWN",
  "execution_started": false,
  "safety_stop": false,
  "human_intervention": false,
  "error_code": "<contract-code-or-empty>",
  "artifact_paths": ["<log-or-junit-path>"]
}
```

`UNKNOWN`은 실패와 성공 어느 쪽으로도 임의 분류하지 않는다. 특히 실행 결과가 불명확하면 같은 실행을
자동 재전송하지 않고 D4 보류·원장 대조 절차로 넘긴다.

## 5. D4 Shadow 회귀시험 준비

| 조건 | 기대 판정 | 독립 준비 | 공동 확인 |
|---|---|---:|---:|
| 동일 plan·revision 재전송 | 중복 처리, 누적 1회 | 완료 | 실제 ROS 재전송 경로 |
| 같은 revision의 body 변경 | 거부 | 완료 | 실제 Agent 전송 경로 |
| snapshot 또는 generation 변경 | 이전 누적 초기화 | 완료 | D2 snapshot 교체와 종단 재계획 |
| 이전 context의 중복 재전송 | `STALE_CONTEXT` | 완료 | 재시작·복구 뒤 실제 수신 |
| Shadow 통과 | 운영 예산·lease·Action 생성 없음 | 완료 | 독립 실행 관측기와 원장 대조 |

재실행 명령은 공동 시험 시 아래처럼 고정한다. 기존 W7/W8 통과 결과를 지금 반복하지 않는다.

```text
python3 -m pytest -q tools/tests/test_d4_w7_shadow.py tools/tests/test_w8_independent_readiness.py
```

## 6. E3 보안·인증 실패시험 준비

- 허용: 인증된 central enclave의 AgentPlan → D4 수신 → AgentDecision 반환.
- 거부: 비허용 topic publish, 잘못된 sender metadata, stale snapshot·generation, 비중앙 Agent의 전체 계획 제출.
- 환경: Ubuntu 24.04 WSL, ROS 2 Jazzy, 동일 permission artifact, `ROS_DOMAIN_ID=0`, 보안 환경변수와 enclave 경로 기록.
- 판정: 허용 경로는 실제 메시지 수신과 반환을 확인하고, 거부 경로는 `RCLError` 또는 계약 거부 reason을 기록한다.
- 보호: 인증 실패가 물리 Action·예산·운영 모드 상향으로 이어지지 않아야 한다.

이 항목은 W7 실제 증적이 있으므로 변경이 없는 동안 재실행하지 않고, 공동 환경 또는 artifact가 바뀔 때만 재검증한다.

## 7. E4 OFF/ASSISTED 비교 입력과 지표

동일한 초기 상태·작업·seed·모델/프롬프트 버전·도구 스키마·월드·snapshot을 OFF와 ASSISTED에 각각 제공한다.
비교 지표는 다음과 같다.

- 완료율과 실패·미확인 건수
- 계획 수락·거절률과 D4 보류·격리 건수
- 평균 및 p95 지연
- 안전 정지 횟수와 실제 정지 확인 지연
- 사람 개입 횟수와 자동 실패 종료 횟수
- 재계획·재시도·예산 사용량
- 실제 실행 중복 및 독립 관측 누락 여부

ADVISORY는 실제 운반 성능 향상으로 계산하지 않고, 제안 품질·거절 원인·지연·비용만 별도 집계한다.
E4 보고서는 D4의 격리 해제나 운영 모드 변경을 직접 수행하지 않는다.

## 8. 다른 PC 재현 조건

### 필수 환경

- Ubuntu 24.04 WSL과 ROS 2 Jazzy
- 저장소의 정확한 Git commit과 clean build/install 경로
- Python 의존성 및 XGBoost 버전 기록
- Gazebo·ROS package build 결과와 `ax_interfaces` 타입 hash 일치
- 테스트 전용 ROS domain과 보안 artifact·enclave 경로
- 모델·가중치·데이터셋 또는 해당 항목의 `not_available` 상태

### 실행 전 확인

1. `git rev-parse HEAD`와 시험 기록의 commit이 같은지 확인한다.
2. `/opt/ros/jazzy/setup.bash`와 workspace `install/setup.bash`를 순서대로 source한다.
3. build/install/log를 운영 작업공간과 분리한다.
4. 시험 domain에 같은 이름의 잔류 노드가 없는지 확인한다.
5. `ROS_DOMAIN_ID`, SROS2 permission domain, enclave 이름을 기록한다.
6. 시험 종료 뒤 ROS 노드·Gazebo·임시 파일을 정리하고 로그 경로를 보존한다.

## 9. 팀원 선행 작업과 공동 시험 요청

| 담당 | 요청 내용 | 필요한 시점 |
|---|---|---|
| 이종수님 E1 | 중앙 Agent ASSISTED 계획 출력과 D4 전달 경로 제공 | T1/T3 전 |
| 이종수님 E2·D2 | 로봇 Agent 및 실제 FleetSnapshot·작업·관제 입력 연결 | T1/T2 전 |
| B1 담당 | B3 실제 YOLO 평가용 영상·영역·test split·가중치 제공 | ML 평가 전 |
| A·B·C·D 공동 | 실제 구동·센서·인계·통로·실행 원장과 독립 관측기 동시 실행 | T1~T3 |
| K0 공동 | 시험 domain·허용값·반복 수·로그 보존 위치 확정 | T1 시작 전 |

## 10. 최종 판단

- 담당 기능별 최종 시험 절차: **독립 준비 완료**
- 기존 증적·미검증 항목 대조: **완료**
- D4 Shadow 회귀 준비: **독립 완료, 실제 종단은 공동 필요**
- E3 보안 실패시험 준비: **독립 완료, 환경 재현은 공동 필요**
- E4 비교 입력·지표 준비: **독립 완료, 실제 비교는 공동 필요**
- 다른 PC 재현: **조건 정리 완료, 실제 재현 미검증**
- T1~T5 전체 완료: **미완료**

이번 문서는 시험 준비와 증적 정리만 추가하며, 사용자 미커밋 변경사항·stash 6개·기존 검증 증적은 변경하지 않는다.
