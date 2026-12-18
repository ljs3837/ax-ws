# T1~T5 담당 전체 시험 범위 대조 및 독립 검증 결과

점검일: 2026-12-15  
대상 담당: 엄승연의 A3·A4·B3·B4·C3·C4·D3·D4·E3·E4  
기준 문서: [`TEAM_SCHEDULE.md`](../management/TEAM_SCHEDULE.md), [`INTERFACE_CONTRACT.md`](../design/INTERFACE_CONTRACT.md), [`DETAILED_DESIGN.md`](../design/DETAILED_DESIGN.md)

## 1. 판정 원칙

- **구현 완료:** 담당 코드와 계약상 산출물이 저장소에 존재한다는 뜻이다. 종단 시험 통과를 의미하지 않는다.
- **독립 시험 통과:** 팀원 노드·실제 ROS 생성 인터페이스·물리 장치 없이 현재 환경에서 시험을 실행해 통과한 범위다.
- **실제 런타임 통과:** ROS 노드·DDS·SROS2·실제 메시지 연결을 실행한 증적이 있는 범위다.
- **부분 검증:** 단위·계약·모의 시험은 있으나 실제 데이터·물리·팀원 연결 중 일부가 없는 범위다.
- **미검증:** 필요한 시험을 현재 실행하지 못했거나 필수 입력·환경이 없는 범위다.

시험 결과가 없는 기능은 구현 파일이 있더라도 완료로 판정하지 않았다.

## 2. 담당 기능별 대조

| 담당 기능 | 기존 증적·시험 | 독립 시험 결과 | 현재 판정 | 팀원 선행·공동 항목 | 실제 통과 기준 |
|---|---|---|---|---|---|
| A3 로컬 실행기·적재 확인 | A3 lease·원장·중복·취소 시험, 일부 ROS 증적 | Windows 환경에서 `ax_interfaces` 수집 실패로 일부 재실행 불가 | 부분 검증 | D2 작업 입력, C4 Action, A2/A4 lease·실제 정지 | 실행 ID 중복 방지, lease 만료·취소, 실제 상태 확인 후 결과 확정 |
| A4 보호·최종 게이트·감독 | A4 규칙·제어 모니터·보호 팔 회귀 시험 | 순수 A4 시험 통과 | 부분 검증 | A2 실제 구동, B4 위험, 실제 STOPPED·SAFE_STOP | 위험·상태·시간 불명확 시 차단, 실제 정지 확인 전 허용 금지 |
| B3 환경·통로 관측 | 환경 YOLO 계약, 영역·revision·정적 readiness 시험 | 계약·영역 시험 통과 | 부분 검증 | B1 영상·B2 TF/지도·데이터셋·가중치 | test split 기반 Precision/Recall/mAP·지연, 관측 만료·완전 이탈 판정 |
| B4 위험·유효성 | battery·risk·observation 규칙 시험 | 순수 규칙 시험 통과 | 부분 검증 | B1~B3 실제 관측, A4 실제 구동 상태 | 무효·stale·충돌 입력은 UNKNOWN/STOP_REQUIRED, 안전 해제 금지 |
| C3 집기·배치 전략 | 후보 정렬·만료·grasp planner·handoff 시험 | grasp planner 11개 통과. 일부 시험은 `cv2`·ROS 의존성으로 수집 불가 | 부분 검증 | C2 실제 3D 입력, A1 형상·A2 공구, C4 결과 | 도달·충돌·공구 조건을 만족하는 후보만 선택, 오래된 선호 폐기 |
| C4 조작 실행·결과 | state machine·Action contract·lease 시험 | state machine 독립 시험 통과 | 부분 검증 | A3·A2·A4·D2·B2 실제 연결 | lease·Goal UUID·실제 부착/보유/정지 결과가 일치해야 성공 |
| D3 통로 허가·점유 | corridor manager·grant policy·revision·metadata 시험 | 순수 시험 1건은 Windows 시계 API 차이로 최초 실패했으나 monotonic shim에서 통과 | 부분 검증 | B3 진입/완전 이탈, D2 배정, A4 구동 상태 | 점유 중 해제 금지, 완전 이탈 전 release 금지, 만료·단절 시 차단 |
| D4 계획 검증·원장 | W7 실제 ROS, Shadow·execution ID·deadlock·policy 시험 | D4 순수 시험 통과, W7 실제 ROS 증적 유지 | 부분 검증 | D1~D3 실제 실행, E1/E2 입력, 장애·재시작 | sender·session·generation·revision 검증, 중복 실행·예산 우회·stale 계획 차단 |
| E3 추론·도구·인증 | adapter 시험, W7 SROS2 허용·거부, W8 정책 시험 | adapter 독립 시험 통과 | 부분 검증 | 실제 E1/E2 Agent, 동일 보안 artifact·domain | 인증 실패 fail-closed, 비허용 통신·위조 발신자·오래된 입력 거부 |
| E4 평가·비교 하네스 | 평가 하네스·JSONL·W8 실행 비침범 시험 | 독립 시험 통과 | 부분 검증 | A~D 실제 종단 입력 | 동일 조건 OFF/ASSISTED 비교, 지연·품질·정지·개입·실패·중복을 분리 기록 |

## 3. 실제 실행한 독립 시험

### 3.1 기본 독립 묶음

ROS 생성 인터페이스와 Linux 전용 모듈을 import하지 않는 시험을 묶어 실행했다.

```text
143 passed, 1 failed, 1081 subtests passed
```

실패한 1건은 `test_d3_grant_policy.py::test_unlisted_corridor_stays_blocked_and_listed_corridor_keeps_single_owner`였다.
구현 판정 실패가 아니라 Windows에서 `time.CLOCK_BOOTTIME`과 `time.clock_gettime`이 제공되지 않아
부팅 시계 함수를 호출하지 못한 환경 차이였다.

### 3.2 환경 차이 분리 확인

운영 코드에 수정 없이 시험 프로세스에서만 `time.monotonic()`을 부팅 시계 대체값으로 주입해 같은 D3 시험을 다시 실행했다.

```text
1 passed in 0.24s
```

이는 Windows shim 환경에서의 동작 확인이며 Linux ROS 런타임 통과 증적을 대신하지 않는다.

### 3.3 C3 독립 시험

ROS·OpenCV 의존성이 없는 grasp planner 시험을 별도 실행했다.

```text
11 passed, 5 subtests passed
```

후보 정렬·C2 handoff·실제 3D 영상 입력·C4 Action 연결은 별도 공동시험으로 남겼다.

## 4. 수집 단계에서 실행하지 못한 시험

다음 오류는 기능 실패가 아니라 현재 Windows `.venv`가 ROS/Linux 실행 환경이 아니기 때문에 발생했다.

- `ModuleNotFoundError: ax_interfaces`
- `ModuleNotFoundError: ament_index_python`
- `ModuleNotFoundError: cv2`
- `ModuleNotFoundError: fcntl`

따라서 A3 ROS, B4 ROS 관측, C3 ROS/C2 영상, D3 ROS, C4 Action, 실제 A4 구동 시험은 미검증으로 유지한다.
Ubuntu 24.04 WSL·ROS 2 Jazzy·workspace install을 source한 격리 환경에서 별도로 실행해야 한다.

## 5. T1~T5 시험 항목별 판정

| 단계 | 시험 항목 | 기존 증적 | 독립 시험 가능 여부 | 팀원 선행 작업 | 실제 통과 기준 |
|---|---|---|---|---|---|
| T1 | TC-01~14 정상·계약·실행 연결 | W0~W8 단위·계약 및 일부 ROS 증적 | 단위·계약만 가능 | A1/A2/B1/B2/D1/D2 및 C4/A3 연결 | 동일 계약으로 실제 입력·실행·결과·원장 일치 |
| T2 | TC-15~18 장애·복구·재시작 | D4·A4·A3 일부 단위·모의 증적 | 고립 규칙 시험만 가능 | D2·A4·C4·E1/E2 실제 장애 주입 | 재시작 후 중복 실행 없음, 예산·세대·격리 상태 보존 |
| T3 | 반복·장시간·OFF/ASSISTED 비교 | E4 오프라인 하네스, W8 경계 시험 | 입력·보고서 준비 가능 | A~D 종단 시나리오와 동일 초기 조건 | 조건별 반복량·seed·모델 버전 고정, 안전 위반·개입·지연 비교 |
| T4 | 결함 수정·회귀·다른 PC 재현 | 기존 결함별 시험·증적 | 기존 재현 스크립트 점검 가능 | 결함 재현 환경 및 수정 담당자 | 결함 재현→수정→영향 범위 회귀→다른 PC 재현 |
| T5 | 최종 회귀·문서·인계·G6 | 아직 최종 인계 증적 없음 | 문서·체크리스트 준비 가능 | 전체 팀 결과와 K0 공동 승인 | 반복·장애·복구·예비·다른 PC·알려진 제한까지 증거 보존 |

## 6. 팀원 선행 작업 요청

- **이종수님 A1/A2/B1/B2/D1/D2/E1/E2:** 실제 로봇·센서·지도·FleetSnapshot·작업 배정·중앙/로봇 Agent 입력을 격리 시험에서 제공.
- **A2 담당:** A4 게이트를 거친 실제 구동과 정지 피드백 제공.
- **B1/B2 담당:** B3 실제 영상·영역·TF·지도 revision과 YOLO test split 제공.
- **D2 담당:** C4/A3/D4가 사용할 작업 목록·인계 상태·배정 세대·재시작 상태 제공.
- **E1/E2 담당:** 인증된 AgentPlan·AgentProposal 및 stale·세대 변경 입력 제공.
- **K0 공동 담당:** T1~T5의 domain·허용값·반복 수·독립 관측기·로그 보존 위치 확정.

## 7. 최종 상태

- 담당 전체 범위 대조: **완료**
- 독립 실행 가능한 순수 시험: **실행 완료**
- 순수 시험 결과: **143개 통과, 환경 차이 1건, shim 재확인 1개 통과, C3 추가 11개 통과**
- 구현 완료 항목: **코드 존재 기준으로만 구분**
- 부분 검증: **A3·A4·B3·B4·C3·C4·D3·D4·E3·E4 전체**
- 실제 종단 통과: **미완료**
- 실제 미검증: **ROS 생성 인터페이스가 필요한 A3/B4/C3/D3/C4와 실제 B3 데이터 평가**
- T1~T5 공동시험: **팀원 선행 작업 후 진행**

이번 점검에서는 신규 운영 코드나 공통 계약을 추가하지 않았다. 기존 사용자 변경사항과 stash 6개는 보존하며,
커밋·푸시는 수행하지 않는다.

## 8. WSL Ubuntu 24.04 / ROS 2 Jazzy 추가 검증

Windows 수집 오류를 구분하기 위해 기존 WSL 환경을 재설치하지 않고 다음 순서로 확인했다.

1. `/opt/ros/jazzy/setup.bash`를 source하고, 현재 작업공간 mounted install의 `install/setup.bash`를 추가 source했다.
2. `ax_interfaces`, `ament_index_python`, `cv2`, `fcntl`을 실제 WSL Python에서 import했다.
3. Linux의 `time.CLOCK_BOOTTIME`과 `time.clock_gettime` 존재를 확인했다.
4. 기존 install에 있는 A4 보호 팔 실행 파일을 지정해 ROS 시험을 실행했다. 새 build나 재설치는 하지 않았다.

의존성 확인 결과:

| 항목 | WSL 결과 |
|---|---|
| Ubuntu | 24.04 배포판 실행 |
| ROS | Jazzy, `/opt/ros/jazzy/bin/ros2` |
| `ax_interfaces` | import 성공, mounted install prefix 확인 |
| `ament_index_python` | import 성공 |
| `cv2` | import 성공 |
| `fcntl` | import 성공 |
| `CLOCK_BOOTTIME`·`clock_gettime` | Linux에서 실제 제공 |

WSL의 `/home/sy/ax-ws`는 담당 시험 파일이 없는 과거 workspace(`6a15502`)였으므로 최신 담당 코드의
시험 대상으로 사용하지 않았다. 실제 시험은 Windows 작업공간이 mounted 된 WSL 경로에서 수행했다.

### WSL 시험 결과

| 시험 묶음 | 결과 | 판정 |
|---|---:|---|
| A3·B3·B4·C3·D3 독립/ROS 묶음 | 178 통과, 1 실패 | 부분 통과 |
| D3 grant + A4 stop confirmation + C4 Action contract + D4 assignment checks | 19 통과 | 독립 ROS 검증 완료 |
| A4 protected arm schema ROS | 4 통과 | 기존 binary 기준 검증 완료 |

A3 실패는 `LocalTaskExecutorTests.test_lease_latency_under_action_load`이며, 다음 실제 측정값으로 기준을 넘었다.

```text
n=1000
p50=0.032036s
p99=0.110099s
limit=0.1s
action_goals_during=20
sqlite_synchronous=FULL
lease_journal_mode=wal
```

따라서 A3 lease latency는 통과로 처리하지 않는다. 코드 로직을 변경하거나 기준을 완화하지 않았으며,
부하 조건·CPU·SQLite 설정을 포함한 성능 결함/환경 영향 분석이 남아 있다.

A4 보호 팔 schema 시험의 최초 실패 4건은 실행 파일 미지정 때문이었고, 기존
`install_w7_nosym2/lib/ax_safety/a4_protected_arm_server`를 `AX_PROTECTED_ARM_BIN`으로 지정한 뒤
4건 모두 통과했다. 이 binary는 기존 설치 산출물이므로 최신 Windows HEAD와 binary build commit이 일치하는지는
공동 재현시험에서 확인해야 한다.

이번 WSL 검증은 실제 Linux ROS·DDS 환경을 확인했지만, 전체 Gazebo 운반·실제 센서 데이터·팀원 Agent 입력까지
연결한 종단시험은 아니다.

## 9. WSL 검증 후 기능별 최종 분류

| 담당 기능 | 독립 검증 완료 여부 | 팀원 선행 작업 | 남은 작업 |
|---|---|---|---|
| A3 | 부분 완료, latency 기준 실패 | D2 작업·A2/A4 lease 연계 | p99 초과 원인 분석·재현·수정 후 회귀 |
| A4 | 부분 완료, stop·protected-arm 시험 통과 | A2 실제 구동·B4 위험 입력 | 실제 SAFE_STOP·정지 상태·binary commit 일치 확인 |
| B3 | 부분 완료 | B1 영상·영역·test 데이터·가중치 | 실제 YOLO 정밀도·재현율·mAP·지연 평가 |
| B4 | ROS 관측 시험 포함 부분 완료 | B1~B3 실제 관측·A4 상태 | 실제 센서 단절·충돌·복구 종단시험 |
| C3 | 부분 완료 | C2 실제 3D/OpenCV 입력·A1 형상 | 실제 후보 생성·재관측·C4 연결 |
| C4 | ROS Action contract 포함 부분 완료 | A3·A2·A4·D2 실제 연결 | 실제 공구·보유·취소·lease 만료 종단시험 |
| D3 | Linux `CLOCK_BOOTTIME` 및 grant 시험 완료 | B3 완전 이탈·D2 배정·A4 상태 | 실제 통로 점유·마주침·완전 이탈 ROS 종단시험 |
| D4 | ROS assignment·Shadow 부분 완료 | D1~D3 실제 실행·E1/E2 입력 | 재시작·복구·예산·격리·AgentPlan 종단시험 |
| E3 | 독립 adapter·SROS2 기존 증적 유지 | E1/E2 실제 Agent·보안 artifact 일치 | 최신 commit 기준 SROS2 종단 재현 |
| E4 | 오프라인 독립 완료 | A~D 동일 조건 종단 입력 | OFF/ASSISTED 실제 반복 비교 |

신규 운영 코드는 추가하지 않았으므로 W0 수준의 신규 코드 주석 작업은 발생하지 않았다.

## 10. A3 lease latency 원인 분석

### 10.1 시험 조건

기존 개발 기준을 그대로 사용했다.

- lease 왕복 p99 `< 0.1 s`, 최대 `< 0.5 s`
- 4개 client thread가 각각 250회 새 `command_id`를 요청해 총 1000건 처리
- Action Goal 동시 부하를 계속 발생
- `threads=4`, 기본 `lease_mode=reentrant`, `dev_allow`
- 매 요청은 `BEGIN IMMEDIATE`와 수락 원장 저장 후 응답
- SQLite `journal_mode=WAL`, `synchronous=FULL`

### 10.2 동일 조건 반복 측정

WSL Ubuntu 24.04에서 기존 Jazzy 환경과 `/tmp` ext4 경로를 사용해 같은 시험을 3회 반복했다.

| 회차 | p50 | p99 | 최대 | server p99 | Action Goal | 결과 |
|---:|---:|---:|---:|---:|---:|---|
| 1 | 0.0309 s | 0.1078 s | 0.1554 s | 0.0819 s | 19 | 실패 |
| 2 | 0.0310 s | 0.1499 s | 0.2346 s | 0.1400 s | 19 | 실패 |
| 3 | 0.0303 s | 0.0874 s | 0.1838 s | 0.0765 s | 19 | 통과 |

동일 조건에서 통과·실패가 섞였으므로 `/tmp` 결과만으로 고정된 코드 결함이라고 판정하지 않는다.
다만 p99가 기준에 가까워 WSL 스케줄링 부하에 민감한 성능 위험은 확인됐다.

### 10.3 SQLite·Action·executor 경합 분리

시험 코드가 제공하는 진단용 lease mode를 바꾸되 FULL/WAL과 안전 기준은 유지했다.

| mode | p99 | server p99 | 결과 | 해석 |
|---|---:|---:|---|---|
| `dedicated` | 0.0719 s | 0.0217 s | 통과 | lease 서비스를 전용 executor로 분리하면 경계 안으로 회복 |
| `mutex` | 0.1095 s | 0.0293 s | 실패 | 서버 판정은 빠르지만 client 왕복·executor 경합이 남음 |

`dedicated`가 통과하고 `mutex`가 실패했으며, 서버 내부 p99보다 client 왕복 p99가 더 크게 흔들렸다.
따라서 현재 증거는 SQLite FULL/WAL의 내구성 처리 자체보다 ROS executor·DDS·Action 동시 부하가
lease 왕복에 미치는 스케줄링 경합을 주원인 후보로 지지한다. SQLite FULL/WAL은 모든 비교에서 동일했으므로
내구성을 낮춰 해결하는 변경은 하지 않는다.

### 10.4 저장소 경로 영향

동일 시험을 Windows mounted 경로(`/mnt/d`, WSL `9p`/DrvFs)의 임시 저장소에서도 실행했다.

| 경로 | 파일시스템 | p50 | p99 | server p99 | wall | 결과 |
|---|---|---:|---:|---:|---:|---|
| `/tmp` | ext4 | 0.030~0.031 s | 0.087~0.150 s | 0.076~0.140 s | 약 9.4 s | 간헐 실패 |
| `/mnt/d` | 9p/DrvFs | 0.4087 s | 0.7601 s | 0.6451 s | 97.2 s | 명확한 실패 |

`/mnt/d`에서는 WAL/FULL 커밋과 동시 요청이 파일시스템 왕복 비용을 크게 증폭시켰다.
이는 WSL 저장소 경로 영향으로, A3 lease 원장의 SQLite 내구성 정책이나 시험 기준을 완화할 근거가 아니다.
최종 성능시험은 WSL ext4 경로에서 실행하고, `/mnt/d` 결과는 지원 환경 제한으로 기록해야 한다.

### 10.5 WSL 자원 상태

측정 시 WSL은 6 CPU affinity, 메모리 약 15.7 GiB available, cgroup CPU·memory quota 제한 없음으로 확인됐다.
부하 중 load average는 `/tmp` 시험에서 약 0.36~1.01로 변동했고, `/mnt/d` 시험에서는 0.90에서 1.87까지 상승했다.
따라서 `/mnt/d` 결과는 저장소 지연과 동시 부하가 함께 발생한 것으로 분리된다.

### 10.6 빌드·binary 일치 여부

- 최신 Windows `feature/sy` HEAD: `a674940`.
- A3 `lease_check.py`와 `local_task_executor.py`의 source 및 기존 `install_w7_nosym2` Python 파일 SHA-256은 각각 일치했다.
- A4 보호 팔 C++ source의 최신 변경 commit은 `f8ffe41`이고, 기존 binary의 수정 시각은 2026-12-11이다.
- C++ 보호 팔 source 파일은 해당 binary보다 최신 변경이 없으며, 현재 HEAD의 A4 C++ 내용과 whitespace 무시 diff가 없다.
- 다만 binary가 최신 전체 HEAD(`a674940`, W8 문서·주석 커밋)에서 다시 빌드됐다는 manifest는 없으므로
  binary provenance를 최신 HEAD와 완전 일치로 확정하지 않는다. 실제 코드 동작 시험은 통과했지만,
  최종 인계 전에는 동일 commit에서 재빌드한 binary hash를 기록해야 한다.

### 10.7 수정 여부와 결론

- 코드 결함 확정: **아님**
- 코드 수정: **없음**
- 성능 기준 완화: **없음**
- 안전 기준·FULL/WAL 내구성 정책 변경: **없음**
- 원인: **WSL `/mnt/d` 9p 저장소 지연이 가장 명확하며, `/tmp`에서도 Action·executor 경합으로 경계 초과가 간헐 발생**
- 독립 재측정 통과: **`/tmp` 3회 중 1회, `dedicated` 1회, `/mnt/d` 실패**
- 최종 통과 판정: **A3 lease latency 미통과**
- 남은 작업: **A3 성능 담당자와 ext4 기준 반복 측정·executor 구성 확정·동일 commit binary 재빌드 provenance 기록 후 회귀**

### 10.8 공동시험 직전 최신 반복 측정

공동시험 준비 시점에 동일한 WSL Ubuntu 24.04·ROS 2 Jazzy·`/tmp` ext4·SQLite
`FULL/WAL`·4 client/4 thread·Action 19 goals 조건으로 A3 lease latency를 3회
추가 측정했다. 세 회차 모두 시험 프로세스는 정상 종료했지만, p99의 변동성이
남아 있어 단일 통과를 안정성 보증으로 해석하지 않는다.

| 회차 | p50 | p99 | 최대 | server p99 | 결과 |
|---:|---:|---:|---:|---:|---|
| 1 | 31.456 ms | 78.835 ms | 173.038 ms | 67.895 ms | 통과 |
| 2 | 31.611 ms | 79.231 ms | 210.653 ms | 73.906 ms | 통과 |
| 3 | 29.917 ms | 85.076 ms | 168.107 ms | 80.437 ms | 통과 |

이번 측정에서는 p99가 모두 100 ms 미만이었으나, 이전 동일 조건에서 107.8 ms와
149.9 ms가 관측된 이력이 있다. 따라서 SQLite 내구성 설정을 바꾸지 않고,
executor·DDS·Action tail latency의 반복 안정성을 공동시험에서 추가 확인해야 한다.
