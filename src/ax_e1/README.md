# E1 중앙 계획과 팀 개발 연동

[프롬프트](PROMPT.md)와 [JSON 스키마](plan_draft.schema.json)는 중앙 Agent의 개발용 출력 계약이다.
D의 스냅샷에서 계획을 만들거나 `NO_ACTION`을 반환한다. 스키마의 PLAN 단계는
`AgentPlan`·`PlanStep`·`PlanCondition` 필드와 D-11 작업 종류를 따른다.

`planning.validate_draft(draft, context)`는 Python `jsonschema`를 사용한다. 스냅샷 어댑터가
`snapshot_id`, `usable`, `team_id`, `tasks`(작업 ID별 `object_id`), `locations`(지점 ID별 용도),
`robot_roles`(로봇 ID별 역할), `predicates`(소유 영역별 등록 판정식)를 공급한다.
만료·누락 등으로 계획을 뒷받침할 수 없으면 `usable=False`로 전달한다.

검사기는 참조·의존 관계·실패 분기·종료점과 조건 대상의 일관성을 확인한다. E3 연결 시에는
어댑터가 발신 ID·세션·수신 세대·계획 ID와 revision을 채우고, D4가 권한·판정 근거·실행 가능성을
독립적으로 검증한다.

`ros2 run ax_e1 central_planner`는 FleetSnapshot과 Agent 수신 상태를 받아 계획을 제출한다.
`model_id`를 지정하면 같은 호스트의 Ollama에 JSON 스키마를 전달한다. 별도 E3 어댑터를 연결하려면
`inference_argv_json`으로 실행 파일과 인자 배열을 설정한다. 이 프로세스는 표준 입력에서 prompt, schema,
context, snapshot이 있는 JSON을 받고 표준 출력으로 초안 JSON 하나를 돌려준다.
두 값이 비어 있으면 `NO_ACTION`으로 처리한다.

팀 통합 런치는 기본 `ADVISORY` 모드에서 E1 계획과 E2 의견을 D4에 기록한다. 개발용 `ASSISTED`에서는
인증된 D4의 승인과 D2의 재확인을 거쳐 등록 작업의 시작 순서와 준비된 집기 후보를 반영한다.
E2는 자기 로봇의 배정과 최신 위치를 확인한다. 조작 로봇은 유효한 집기 후보를, 운송 로봇은 확인된 적재 상태를 근거로 의견을 보낸다.
E2의 `topics_profile` 기본값은 `development`다. `operational`을 선택한 노드는 등록된 팀 ID를 요구하며 계약에 정의된 로봇별 스냅샷을 구독한다.
E1은 추론 중에 스냅샷·운영 모드·수신 세대가 바뀌거나 근거가 만료되면 그 응답을 폐기한다.
D4는 현재 스냅샷과 배정 근거를 확인한 뒤 결과를 SQLite에 남긴다.
개발 결과 조회와 활성화 조건은 [팀 통합 실행 안내](../../docs/management/TEAM_SIMULATION.md#개발-agent-보안과-기록)를 따른다.

## 운영 Agent 실행

`agents.launch.py`는 운영 D4에 연결할 중앙 Agent 1개와 로봇별 Agent를 함께 실행한다.
등록된 팀 ID, D4의 `StateMeta.source_id`, Agent별로 권한을 발급한 SROS2 키 저장소를 사용한다.
아래 예시에서 `/ax/agents` 아래의 `central`, `robot_1`부터 `robot_4`까지 각각 별도 enclave를 사용한다.

```bash
ros2 launch ax_e1 agents.launch.py team_id:=team_1 d4_source_id:=d4_source \
  keystore:=/path/to/keystore enclave_namespace:=/ax/agents
```

`robot_roles_json`으로 운영 등록 목록을 넘길 수 있다. Gazebo에 연결할 때는 `use_sim_time:=true`를 지정한다.
중앙 Agent의 `model_id` 또는 `inference_argv_json`은 기존 모델 설정을 받는다. Agent들은 D4에서 받은
운영 모드와 수신 상태를 기준으로 의견을 제출하며, 실행 반영은 D4가 처리한다.
`route_regions_file`과 `route_policy_file`을 함께 지정하면 현재 지도 revision과 일치하는 D3 정책을 프롬프트에
전달한다. 정상 일방통행로의 진입 방향과 비상 통로에 등록된 충전·오류 복구 목적지를 사용한다.

## 프롬프트 평가 사례

| 스냅샷 조건 | 기대 제안 |
|---|---|
| 정상 운반 중 일방통행로 차단, 비상 통로 가용 | 등록 지점에서 대기 |
| 충전·오류 복구 필요, 등록 목적지와 현행 D3 정책·도달 가능 근거 확보 | 등록된 비상 목적지로 이동 검토 |
| 정상 통로 차단, 가용한 통로·목적지 근거 부족 | 대기 유지 |
| 적재 전 저잔량, 등록 충전 지점 도달 가능 | 충전 우선 |
| 운반 중 저잔량, 하역 및 충전 지점 도달 가능 | 하역 직후 충전소 이동. 이동 단계에 하역 완료 선행 관계 포함 |
| 운반 중 저잔량, 우회 필요, 하역과 충전 지점 도달 가능 여부 불명 | 근거를 적어 `NO_ACTION` |

오프라인 시험은 위 기대 출력의 형식과 참조를 검사한다. 통로 상태·잔량에 따른 선택과
하역 뒤 충전 순서 준수 자체는 모델 응답 평가 항목이다.

```bash
python3 -m unittest discover -s tools/tests -p test_w6_jongsu.py
```


## 빌드·시험 환경

ROS 2 Jazzy와 Ubuntu 24.04의 시스템 Python을 사용한다. WSL에서 Windows `.venv`의
`Lib/site-packages`가 `PYTHONPATH`에 섞이면 NumPy가 `os.add_dll_directory`를 호출하다
실패할 수 있으므로, 시험 전에는 ROS 환경만 초기화한다.

```bash
export PATH=/opt/ros/jazzy/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
unset CMAKE_PREFIX_PATH AMENT_PREFIX_PATH PYTHONPATH PYTHONHOME
unset CPATH CPLUS_INCLUDE_PATH C_INCLUDE_PATH LIBRARY_PATH
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --build-base build_nosym --install-base install_nosym
source install_nosym/setup.bash
```


파일별 제한시간 회귀는 저장소 루트에서 `AX_TEST_TIMEOUT_S=180`
`bash tools/run_clean_ros_regression.sh`로 실행한다. 각 시험은 독립 ROS domain과
로그 파일을 사용하며, Windows `.venv` 또는 NumPy 경로가 감지되면 시험을 시작하지 않는다.

`jsonschema`는 `package.xml`의 `python3-jsonschema`와 Python 패키지 의존성으로
설치한다. 외부 inference 명령이나 Ollama를 연결하지 않은 시험은 fail-closed
`NO_ACTION` 경로를 사용한다.
