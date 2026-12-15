# W7 ROS 런타임 검증 증적

검증일: 2026-12-15
환경: WSL Ubuntu 24.04, ROS 2 Jazzy, `/opt/ros/jazzy/bin/ros2`
브랜치: `feature/sy`

## 빌드 및 Python 환경

- `rosidl_parser`, `rosidl_runtime_py`, `rclpy`는 `/opt/ros/jazzy/lib/python3.12/site-packages`에 존재한다.
- 이전 import 오류는 임시 `PYTHONPATH`가 ROS Python 경로를 덮어쓴 실행 방식이었다.
- `ax_interfaces` typesupport 생성·설치가 완료됐다.
- `ax_d4` 빌드 결과: `Finished <<< ax_d4`.

## D4 비보안 ROS 연결

- `AgentPlan` publish 후 `/ax/dev/team_sim/agent/decision`에서 `AgentDecision`을 수신했다.
- stale generation 계획은 `STALE_GENERATION` 및 `accepted=0`으로 shadow SQLite에 기록됐다.
- 유효한 snapshot/generation/계획은 `MODE_RECORD_ONLY`, `accepted=1`로 기록됐다.
- Advisory 모드에서 `assisted=False`였고 실행 권한 경로를 호출하지 않았다.

## 정식 SROS2 정책

- 정책 생성기는 모든 Agent profile에 `ros_discovery_info` publish/subscribe 권한을 생성한다.
- `ros2 security generate_artifacts` permission에는 domain `0`이 생성되며, 검증 셸은 `ROS_DOMAIN_ID=0`을 사용했다.
- 허용 경로: central enclave의 AgentPlan → D4 enclave 수신 → AgentDecision 반환.
- 거부 경로: central enclave의 비허용 `spare/request` publish가 `RCLError`로 차단됐다.
- D4 shadow 결과는 `accepted=0`, `STALE_GENERATION`으로 남았으며 실제 실행으로 승격되지 않았다.

## 보류

B3 실제 YOLO 평가는 데이터셋·가중치가 작업공간에 없으므로 실행하지 않았다. B1 입력과
팀원 산출물 확보 후 별도 평가한다.
