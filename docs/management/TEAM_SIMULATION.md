# 팀 통합 개발 실행

`tools/team_simulation.launch.py`에서 Gazebo, A2 구동, A4·B4 안전, B1 센서, B2 위치 추정, D1 Nav2,
A3·B3·C3·C4, D2·D3·D4, 관제, E1·E2를 묶는다. B2가 정해진 지도의 위치 추정을 활성화하면
Nav2와 작업 노드를 시작한다. 한 번의 실행에서 팀 구성에 같은 지도 revision과 D2 작업 토픽을 전달한다.

ROS 2 Jazzy 작업공간을 빌드하고 환경을 불러온 뒤 실행한다. D4 작업 상태 원장에는
`ax_d4`가 선언한 Python 의존성 `rfc8785`가 필요하다. C1은 CPU 구성에서 `.venv-vision`, CUDA 구성에서 `.venv-vision-cuda`를 쓰며 `c1_python`으로 경로를 바꿀 수 있다.

```bash
ros2 launch tools/team_simulation.launch.py
```

격리된 팀 세션은 아래 명령으로 시작한다. 비어 있는 ROS 도메인, 로컬 DDS 탐색 서버, Gazebo 파티션을 확보하고
`sessions/gazebo-*/session.json`에 연결 정보를 기록한다. C1 가중치 파일이 있으면 rev3 입고 관측과 AX_1 카메라
설정을 생성한다. 카메라 검출을 끄려면 `c1_weights:=off`를 붙인다.

```bash
bash tools/run_four_robot_simulation_dev.sh --team --state-dir /tmp/ax-team-development k0_seconds:=300
```

`run-*/configuration.json`에서 실제 적용 지도, 로봇 설정, 모델 파일의 시작 시점 SHA-256과 관측 경로를 확인한다.
B2가 준비되면 Nav2를 로봇별로 활성화하며 `navigation_startup.json`에 결과를 기록한다.

4대 기동 확인에서는 기존 `fastdds_localhost_4robots.xml` 프로필과 로컬 Fast DDS Discovery Server를
사용했다. 별도 셸에서 서버를 시작한 경우 같은 ROS 도메인에서 `RMW_IMPLEMENTATION`,
`FASTRTPS_DEFAULT_PROFILES_FILE`, `ROS_DISCOVERY_SERVER`를 설정한 뒤 런치한다.

기본 초기 자세는 창고 월드의 스폰 위치와 채택 지도의 초기 좌표 변환으로 계산한다.
별도 지도를 쓸 때는 `map_yaml`, `map_revision`, `initial_poses`를 함께 지정한다.
`initial_poses`는 `robot_1=x,y,yaw;robot_2=x,y,yaw` 형식이다. `robot_ids`에 들어 있는 모든 로봇을 채운다.
`gazebo_start_at_initial_poses:=true`를 사용하면 같은 위치로 Gazebo 로봇도 생성한다. `map_info.yaml`의
`T_world_map.initial`을 사용해 map 좌표를 월드 좌표로 변환하며, 실제 적용한 자세는 `simulation.json`에 남는다.
입고 카메라의 관측 위치를 재현할 때 사용할 수 있다.
팔 카메라 관측을 재현하려면 `preview_arm_pose_file`로 초기 관절 위치를 지정한다. 파일은 활성 조작 로봇 ID별
`names`, `positions`, `approved: true`를 담는 JSON이다. 이 인자는 주행과 팔 작업 실행을 모두 끈 Gazebo 구성에서만 사용할 수 있다.
Gazebo 기본 창고 지도는 rev3이며, 관제는 로컬 포트 18780에서 제공한다.
`state_dir`를 지정하면 D2·D3·D4·D1 데이터와 A2의 로봇별 공구 명령 원장이 한 경로에 저장된다. 새 시연은 새 경로에서 시작한다.

| 구성 | 런치 인자 |
|---|---|
| C1 검출·C2 자세 추정 | C1은 로컬 W4 갈색 상자 가중치가 있으면 자동으로 사용한다. `c1_weights:=off`로 끄거나 별도 경로를 지정한다. `c1_device`, `c1_confidence`, `c1_imgsz`, `c1_max_rate_hz`, `c1_cpu_threads`로 개발 조건을 지정한다. `c1_robot_ids:=robot_1,robot_3`은 두 카메라에 각각 C1·C2를 연결한다. 첫 로봇은 카메라 입고 관측에 사용한다. `c2_params_file`에는 활성화한 C2 노드별 설정을 둔다. |
| D1·D3 주행 | 기본 rev3는 B3 영역과 D3 허가 정책을 자동 생성합니다. 사용자 지도에는 `regions_file`과 `grant_policy_file`을 함께 지정합니다. 4대 주행을 켤 때는 `enable_sim_drive:=true`와 로봇별 안전 프로필을 사용합니다. |
| A3·C4 실제 Gazebo 조작 | `enable_sim_arm:=true`, `live_file`, `arm_retraction_profiles_file`, `a3_goal_inputs_file`, `c4_verified_trajectories_file`, `sim_cargo_geometry_file`, `sim_placement_file`. |
| D2 입고·재고 | `intake_file`에 live 카탈로그와 같은 등록 지점 revision을 지정한다. 접수와 live 실행기는 같은 원장과 실행기를 사용하며 접수 작업은 QUEUED로 등록된다. |
| E1 중앙 계획·E2 후보 의견 | `e1_team_id`, `e1_model_id`, `e1_predicates_json`, `e1_inference_argv_json`, `e1_inference_timeout_s`. D4가 기록 전용 개발 토픽으로 관측과 결정을 전달한다. |
| K0·E4 기록 | `k0_seconds`로 독립 관측을 수집한다. `python3 tools/report_team_advisory.py <state_dir>`로 D4 기록을 요약한다. |

## 준비된 신규 입고 작업의 자동 배정

### 입고 준비와 운반 세션

WSL의 ROS 2 작업 환경에서 아래 명령을 사용한다. 실행 중인 세션을 종료한 뒤 같은 상태 폴더로 다음 세션을 시작한다.

```bash
python3 tools/run_gazebo_team_session.py --workflow intake-preview
python3 tools/run_gazebo_team_session.py --workflow intake-prepare --state-dir /tmp/ax-intake
python3 tools/describe_intake_handoff.py /tmp/ax-intake/d2.sqlite --list
```

`intake-preview`는 갈색 상자 초기 배치와 입고 관측을 볼 때 사용한다. `intake-prepare`는 운반 구성과 같은 원장 형식으로
입고를 접수하고 작업을 QUEUED로 저장한다. 두 모드에서 주행·팔 실행은 꺼져 있다.
`intake-transport`는 같은 원장의 미배정 입고 작업을 이어받는다. 이미 로봇에 배정되거나 명령이 전송된 작업에는
기존 재시작 보호를 적용한다.

```bash
python3 tools/run_gazebo_team_session.py --workflow intake-transport --state-dir /tmp/ax-intake \
  arm_retraction_profiles_file:=/path/to/arm_retraction.json \
  sim_placement_file:=/path/to/placement.json \
  safety_robot_params_files:=robot_1=/path/to/robot1.yaml,robot_2=/path/to/robot2.yaml,robot_3=/path/to/robot3.yaml,robot_4=/path/to/robot4.yaml
```

위 경로는 실행 환경에 맞는 설정으로 채운다. 운반에는 C1 가중치, AX_1 카메라의 C2 설정과 C3 관측 경로도
필요하다. 기본 운반 구성은 활성화한 조작 로봇의 카메라를 연결하고 접촉 후 이탈 궤적을 사용한다.
Gazebo의 팔 초기 관절값은 제공한 후퇴 프로필에서 가져온다. A4의 주행 허용 자세와 같은 값을 쓰며, 발행되는
실제 관절 상태와 구동 허가는 각 소비자가 확인한다. [Gazebo ros2_control 초기값 설정](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html)
이 구성은 `/tmp/ax-intake/intake_bundle`에 빈 실행 입력을 생성하고, 아래 준비 도구로 작업의 검증 묶음을
등록할 때까지 배정을 대기시킨다.
기본 창고의 상자 형상은 월드에서 읽어 적재 관측 설정에 넣는다. 별도 입고 프로필로 실행할 때는
`sim_cargo_geometry_file`을 해당 월드의 적재 물체 목록과 함께 지정한다.

`receipt_sample_count:=2`를 준비와 운반 양쪽에 같은 값으로 주면 갈색 상자 두 개를 `station_src`와
`station_src_b`의 등록 위치에 배치한다. 두 상자는 각각 `station_dst`와 `station_dst_b`를 사용한다.
상태 폴더의 `intake-session.json`에는 입고 위치, 모델 및 목적지 규칙이 기록된다.

관제 작업 목록에는 실행 입력·로봇·출발 집기 관측 등 최근 대기 사유가 표시된다. 실행별 `run-*/d2-live.json`을
원장 조회 명령의 `--diagnostics` 인자로 주면 단계와 대기 사유를 터미널에서도 볼 수 있다.

| 확인할 실행 기록 | 내용 |
|---|---|
| `run-*/configuration.json` | 지도, 감지 모델, 실행 입력, 안전 설정의 실제 경로와 시작 시 해시 |
| `run-*/simulation.json` | 적용한 월드, 상자 초기 위치, 팔 관절 초기값, 센서·물리 설정 |
| `run-*/navigation_startup.json` | 로봇별 Nav2 활성화 결과 |
| `run-*/d2-live.json` | 입고 배정·집기 대기 이유, D1 입력 간격, 재대조 상태 |
| `qualification-result.json`과 K0 관측 | 격리 세션의 작업 종료 상태와 실제 C4 응답 근거 |

외부 D4 노드가 개발용 `HoldStatusList`를 발행하는 세션은 `d4_hold_topic`과 `d4_hold_source`에 해당 개발 토픽과
`StateMeta.source_id`를 함께 지정할 수 있다. 연결한 경우 D2는 작업·물체·로봇 범위에 걸리는 보류와 신선한 목록의
부재를 새 단계의 차단 사유로 처리한다. 목록에서 보류가 빠진 경우 기존 원장 보류가 유지되며, 명시적으로 해제된
ID만 보류에서 내려간다. 안전·인계 잠금은 각자의 완료 근거로 처리한다.

`d4_fleet_topic`과 `d4_fleet_source`를 실제 D4 개발 `FleetSnapshot`에 연결하면 배정 전에 작업·지도·등록 지점
revision과 로봇 역할·기능·가용 상태를 대조한다. 이 조회는 새 입고의 최초 배정에 사용한다. 예비 로봇으로의 재배정은
기존 세대의 권한 철회와 새 배정에 대한 D4 판정에 따른다. 팀 런치의 ADVISORY 노드는 유휴 로봇의 배정 권한을 발급하지 않는다.
명령 전 교체가 원장에 기록된 뒤에는 `describe_intake_handoff.py`에서 새 배정 세대와 실행 ID를
출력한다. 해당 작업의 새 검증 묶음이 설치되고 D4가 새 배정 ID와 세대를 발행하면 D2가 실행 입력을 다시 연결한다.

### 작업별 배정·궤적 준비

Gazebo 주행·팔과 `intake_file`을 함께 켜고 `intake_assignments_file`에 작업별 배정 입력을 지정한다.
아래 명령은 접수된 작업의 배정 입력과 실행 ID를 D2 원장에서 읽어 출력한다.

```bash
python3 tools/describe_intake_handoff.py <state_dir>/d2.sqlite <task_id> robot_1 robot_2
```

같은 실행의 `intake.json`을 `--intake-file`로 주면 등록 지점과 역할별 정차 자세도 함께 출력한다.
하위 실행마다 map과 적재함 중 어느 좌표계를 사용할지 출력한다.

캡처 때 `--task`에 작업 설명 JSON을 주고 `--step load_pick_and_stow --operation PICK`을 붙이면 대상 ID, 로봇,
좌표계가 함께 채워진다. 캡처를 `load_pick_and_stow-pick.json`, `load_pick_and_stow-place.json`,
`unload_place-pick.json`, `unload_place-place.json`로 저장하면 조립 도구에 그 폴더를 넘길 수 있다.
`assemble_gazebo_intake_draft.py`에 `--session`과 `--recovery-context`를 주면 해당 세션의 D4에 이미 발급된
예산을 조회해 초안에 결합한다.
캡처에 `--intake-file`로 만든 작업 설명과 `--output-dir`을 사용하면 등록 정차 위치에 도달한 뒤 입력을
파일로 저장한다. 둘째 상자를 배치한 세션에서는 `--simulation-manifest`에 그 실행의 `simulation.json`을 제공한다.

출력의 `assignment_record` 안에 있는 작업별 항목을 배정 파일에 합친다. `handoff_steps`의 A3 실행 ID에
맞춰 두 목표 자세와 예산을 준비하고, PICK·PLACE 실행 ID를 C4 검증 궤적 파일에 추가한다.
각 JSON을 갱신할 때는 같은 폴더에서 임시 파일을 만든 뒤 교체한다. C4는 이전 궤적을 보존하는 추가만
받는다. D2는 작업·지도 revision, 대상 물체, 운송 로봇 프레임, 예산, 목적지 배치 범위, 로봇 준비 및
중복 배정을 확인한 뒤 배정을 원장에 기록하고 기존 실행 흐름으로 시작한다. A3 목표와 C4 목표는 같은 좌표계와 자세를 가져야 한다.
D2 live 진단의 `intake_waiting`에서 작업 ID별 대기 사유를 볼 수 있다.

관측만으로 후보 자세와 충돌 검증 궤적을 만드는 작업은 남아 있다. 운영 ASSISTED는 개발 기록 경로와
별개인 인증·권한·실행 판정 계약을 사용한다.

### C2 관측과 C3 후보 연결

AX_1 카메라의 C2 설정과 `gazebo_surface_evidence_dir`을 함께 지정하면 C3가 실제 관측을 재사용한다.
근거 디렉터리에는 관측 ID를 파일명으로 한 `<observation_id>.json`을 원자적으로 추가한다.

- `simulation_only`, `source_id`, `source_session_id`, `revision`은 Gazebo 사용 범위와 C2 메시지의 출처를 지정한다.
- `association`은 C2 `TargetAssociation` 필드에 대응한다. `metadata`는 `target_association`을 제외한 C2 `AdapterInputs`의 각 필드에 `{value, source}`를 제공한다.
- `frame`은 `observed` 또는 `transformed`, `path_frame_id`는 선택한 기하의 frame, `constraints`는 C3 `Constraints`의 설정이다.
- `checked_paths`는 외부에서 검증한 접근·목표·이탈 자세(`approach`, `target`, `retreat`, 각각 `position`과 `orientation`)를 `reachable`, `collision_free`, `evidence_ref`와 함께 제공한다.

C3는 일치하는 근거를 최대 1초 기다린 뒤 관측과 확인된 경로에 맞는 후보만 게시한다.
D2는 준비된 작업을 배정하고 두 로봇을 출발 지점으로 보낸다. 집기 명령 전에는 두 로봇의 실제 정차와
준비된 집기 자세에 맞는 신선한 C3 관측을 확인한다. Gazebo 상자 자동 대조가 켜진 세션에서는 현재 C2 관측의
ID·시각·생산자 세션과 일치하는 C3 기하 초안도 이 관측 조건에 사용할 수 있다. 이때도 A3 예산과 C4 검증 궤적이 필요하다.

### Gazebo 상자 자동 대조

`gazebo_association_boxes`를 지정하면 C3가 수동 `association` 기록 대신 D2 재고와 Gazebo 모델 자세에서
관측 대상의 등록 ID를 확인한다. 기본 rev3 창고, D2 입고, C2의 `target_frame=map`과 C3 경로 근거가 필요하다.
설정의 `objects` 키는 D2 등록 물체 ID, `entity`는 Gazebo 모델 이름이다. 이 모드는 Gazebo 모델의 원점이
상자 중심인 직립 상자를 대상으로 한다. 카메라에서 혼동할 수 있는 같은 클래스의 상자는 목록에 함께 적는다.

```yaml
simulation_only: true
world: ax_test
map_revision: 3
objects:
  box-registered-id:
    entity: box_model_name
    class_id: box
    size_xyz_m: [0.2, 0.2, 0.2]
```

C3는 관측 시각에 가까운 Gazebo 자세와 윗면의 위치·크기·법선을 비교한다. 같은 클래스의 여러 모델이
일치하거나, 필요한 모델의 자세를 확인할 수 없거나, 출발 지점 재고와 ID가 일치하지 않으면 보류한다.
자동 대조를 켠 경우 경로 파일에는 대상 `metadata.object_id`를 유지하고 `association`, `metadata.normal_outward`,
`metadata.confidence`는 생략할 수 있다. 접근·집기·이탈 경로 검증 데이터는 계속 필요하다.

`gazebo_candidate_drafts_dir`을 사용하면 경로 검사가 아직 없는 관측도 로봇별 최신 기하 초안을 저장한다.
상자 설정의 `draft_planning`에 `mass_kg`, `suction_suitable`, `flatness_definition`, `allow_axis_ambiguous`,
`constraints`를 설정하면 수동 관측 파일 없이 Gazebo 상자 대조에서 이 초안을 만들 수 있다. 일반 C3 후보 토픽에는
검사를 통과한 후보만 게시한다. 장면 캡처에 `candidate_geometry_draft_file`을 주면 같은 시점의 장면을 기록하고,
팔 계획 도구는 이 초안의 후보를 관절 한계와 제공된 충돌 형상으로 차례로 선별한다.

### 팔 궤적 초안 생성

```bash
python3 tools/plan_gazebo_arm_path.py arm_request.json > arm_draft.json
```

Gazebo가 실행 중이면 `python3 tools/capture_gazebo_arm_scene.py scene_profile.json > arm_request.json`으로
대상 AX_1의 정지한 관절 상태와 창고 모델 자세를 받는다. 프로필에는 `simulation_only`, `robot_id`, `world_file`,
`map_info_file`, `contact_model`과 계획에 사용할 후보 또는 자세를 넣는다. `use_live_candidate: true`인
map-frame PICK은 현재 물체의 C3 후보를 읽는다. 설치 후 생성한 주변 모델은 `scene_entities`에 모델 이름과
모델 기준 `position`, `orientation`, `size_xyz_m`를 명시한다. 운송 로봇의 적재함을 다룰 때는 이 목록에 운송
로봇 충돌 외곽을 넣고 `frame_id`를 해당 로봇의 `cargo_link`로 잡는다. 캡처는 움직이는 물체가 멈추고 모델과
관절 시각이 가까워질 때까지 기다리며, 권한 요청이나 제어 명령을 보내지 않는다.

입력은 `simulation_only: true`, `frame_id`, 정지한 로봇의 `base_pose`, 순서가 `ARM_JOINTS`인
`start_positions`, 같은 프레임의 `obstacles`를 사용한다. 장애물은 이름별 위치·quaternion·`size_xyz_m`이고,
`tcp_payload`는 TCP를 기준으로 표현한 상자다. 자세는 `position: [x,y,z]`와 `orientation: [x,y,z,w]`를 사용한다.

- `waypoints`로 이동 자세와 구간별 `carrying`을 지정할 수 있다.
- `candidate_snapshot`과 `candidate_id`, `robot_id`, `scene_revision`, `constraint_version`을 지정하면 C3 후보에서 접근·접촉·이탈 경로를 계산한다. `approach_m`, `retreat_m`에는 해당 C3 제약의 값을 넣고, `execution`에는 C4 실행 ID·물체 ID·`PICK`/`PLACE`를 지정한다. 이탈 초안은 공구 상태가 바뀐 뒤에 사용할 별도 경로로 출력한다.

도구는 URDF 관절 한계, 표본별 자기 충돌, 제공한 정적 장애물과 운반 상자의 겹침을 검사해 시간값과
관절 자세를 만든다. 접촉 대상으로 모델링할 물체와 피해야 할 장애물을 입력에서 명시적으로 구분한다.
출력은 검토용 초안이며 `approved: false`로 유지된다. 움직이는 장애물, 전체 월드 형상 누락, 표본 사이
충돌, 공구 전환 이후 실행은 Gazebo 통합 검증에 포함해야 한다.

`tools/assemble_gazebo_intake_draft.py`는 작업 설명 JSON, 하위 C4 실행별 계획 요청 JSON, 이미 발급된 예산을
한 작업 분량의 배정·A3 목표·C4 초안으로 묶는다. C4 초안의 `approved`는 `false`로 유지된다.
`--capture-scenes`를 주면 계획 요청 대신 네 장면의 캡처 설정을 읽고, 장면 수집과 초안 조립을 한 번에 실행한다.
설정 JSON의 키는 `load_pick_and_stow-pick`, `load_pick_and_stow-place`, `unload_place-pick`,
`unload_place-place`다. 각 항목에는 준비된 장면의 `profile`과 `session` 경로를 넣는다.
새 세션은 기록된 Gazebo 파티션과 ROS 도메인으로 해당 실행의 A1 manifest를 찾는다. 이 정보가 없는 예전
두 상자 세션은 `simulation_manifest`를 지정한다. 각 경로는 설정 JSON의 폴더를 기준으로 읽는다.
장면 프로필에 `automatic_box_path`를 설정하면 등록 SDF에서 대상 상자의 외곽 크기를 읽고, 집기 시점에 관측한
상자 자세로 접근·접촉·이탈 자세를 만든다. `approach_m`과 `retreat_m`를 지정한다. 놓기에는 선택한 장면
좌표계의 `place_center_xyz_m`과 `place_yaw_rad`도 넣는다. 이 모드에서도 기존 관절·충돌 검사와 격리 실행 근거를 사용한다.
이탈 실행을 포함한 검증 카탈로그가 준비되면 통합 런치에 `execute_post_contact:=true`를 추가한다.
이 모드는 카탈로그의 접촉 종료 자세와 이탈 시작 자세가 일치하고 현재 조작·운송 로봇 TF가 카탈로그의
map 자세에 맞을 때만 보호 실행을 요청한다. 접촉 성공 확인 뒤 이탈하고, 이탈이 중단되면 해당 집기·놓기를 재시도하지 않는다.

장면 캡처에 `--session-file <session.json>`을 주면 해당 세션의 로봇 목록, DDS, Gazebo 파티션을 사용한다.
정지한 주변 AX_1의 관절과 AX_2의 몸체 형상도 기록한다. 검증을 마친 초안을 개발 입력에 반영하려면 아래 도구로
초안과 K0 기록의 SHA-256, 해당 C4 실행 네 건의 독립 관측 성공을 확인한다. 검증 JSON에는 `scope`,
`draft_sha256`, `k0_sha256`, `result`, `evidence_id`, `verified_execution_ids`가 필요하다.

준비한 입고 작업과 초안을 격리 Gazebo에서 실행할 때는 새 상태 폴더를 사용한다. 준비 명령은 기존 원장을 읽어
작업 정의와 궤적을 새 폴더에 복사한다. 실제 접촉·이탈을 거쳐 D2 작업이 완료되고 독립 K0가 네 C4 실행을
관측한 경우에만 기록 도구가 검증 JSON을 만든다.

```bash
python3 tools/gazebo_intake_qualification.py prepare /tmp/ax-intake draft.json /tmp/ax-qualification
python3 tools/run_gazebo_team_session.py --workflow intake-qualify --state-dir /tmp/ax-qualification \
  arm_retraction_profiles_file:=/path/to/arm_retraction.json \
  sim_placement_file:=/path/to/placement.json \
  safety_robot_params_files:=robot_1=/path/to/robot1.yaml,robot_2=/path/to/robot2.yaml
python3 tools/gazebo_intake_qualification.py record /tmp/ax-qualification \
  /tmp/ax-qualification/run-XXXX/configuration.json verification.json
```

안전 설정에는 초안에 배정한 로봇의 파일을 지정한다. `record` 출력의 K0 경로를 아래 설치 명령의
`observations.jsonl` 위치에 사용한다.
격리 세션은 D2 작업이 완료·실패·취소되거나 기록 시간이 지나면 종료한다. 종료 상태는
`sessions/gazebo-*/qualification-result.json`에 저장한다.

격리 실행을 마친 뒤 `gazebo_intake_qualification.py publish-qualified`에 격리 상태 폴더,
해당 실행의 `configuration.json`, 운반 세션의 `session.json`, 복구 문맥 ID를 순서대로 주면
K0 근거를 대조하고 D4에서 새 예산을 조회하여 운반 세션의 실행 묶음을 등록한다.
초안 준비부터 격리 실행과 등록까지 한 번에 처리하려면 `qualify-and-publish`에 초안, 새 격리 상태 폴더,
운반 세션의 `session.json`, 복구 문맥 ID를 준다. 격리 런치의 안전·후퇴·배치 파일은 각각 `--launch-arg 이름:=값`으로 전달한다.

```bash
python3 tools/install_verified_gazebo_intake.py draft.json verification.json observations.jsonl /tmp/ax-intake-inputs
```

운반 세션을 사용한다면 설치 경로에 해당 상태 폴더의 `intake_bundle`을 지정한다. 검증 실행으로 예산을 이미
소비한 경우 D4가 발급한 새 예산을 같은 하위 실행 ID에 받아 아래처럼 묶는다. 설치 도구는 원래 검증한
초안과 비교해 A3 예산을 제외한 배정·목표·궤적이 일치하는 경우에만 등록한다.

```bash
python3 tools/prepare_gazebo_intake_budgets.py descriptor.json session.json recovery-context-id \
  --draft qualified-draft.json > transport-draft.json
python3 tools/install_verified_gazebo_intake.py transport-draft.json verification.json observations.jsonl \
  /tmp/ax-intake/intake_bundle --qualified-draft qualified-draft.json
```

배치 확인 파일의 `locations` 항목에는 목적지의 등록 revision과 3축 배치 범위를 둔다. `frame: map`을 쓰면
현재 실행의 지도 메타데이터로 실제 Gazebo 자세를 map 좌표에 옮긴다. `objects`에 등록 ID별
`entity`와 `size_xyz_m`를 지정하면 이름을 대조하고 상자 전체가 범위 안에 안정적으로 남았는지 확인한다.
배치 기록은 하역 결과가 도착한 뒤 수신한 실제 자세부터 모은다.

### Gazebo 입고 관측 자동 발행

`gazebo_receipt_profile`을 지정하면 Gazebo 상자가 등록 입고 구역 안에서 정지한 뒤 D2에 관측을
보낸다. 프로필은 `simulation_only: true`, `world: ax_test`, `map_revision: 3`, 등록 입고 ID별 map 기준
`zones`(`<입고 ID>: [[xmin,xmax],[ymin,ymax],[zmin,zmax]]`), 등록 물체별 `objects`(`entity`, `object_class`,
`size_xyz_m`)를 담는다. 이 경로는 관측 출처를 `GROUND_TRUTH`로 유지하며 작업 생성 여부는 D2 입고 규칙이 판단한다.
`intake_file`을 생략하면 런치가 같은 카탈로그를 공유하는 입고 파일과 빈 D2 작업 파일을 만든다. 기본 목적지는
`station_src`에서 `station_dst`, `station_src_b`에서 `station_dst_b`이며 프로필의 `destination_rules`로 지정할 수 있다.
한 출발 지점의 `destination_rules`를 목적지 목록으로 지정하면 D2가 등록 순서대로 사용 가능 상태, 물품 종류와 남은 용량을 확인해 선택과 예약을 같은 원장 작업으로 처리한다.
`receipt_observation_source:=c2`를 선택하면 구역 안에서 관측한 map 좌표계 C2 표면을 입고 관측으로 전달한다.
물체 ID가 없는 C2 표면은 입고 이력에서 식별 대기 상태로 남는다. `receipt_observation_source:=off`는 관측 생산을 끈다.
`receipt_observation_source:=gazebo_surface`는 Gazebo 입고 ID와 신선한 C2 윗면이 같은 상자에 대응할 때 관측을 보낸다. 이때도 식별 출처는 `GROUND_TRUTH`다.
`stage_receipt_sample:=true`는 새 Gazebo 실행의 임시 월드에서 갈색 상자를 출발 입고 위치에 배치한다.
Gazebo 관측을 선택한 경우 입고 프로필을 생략하면 기본 rev3 프로필을 생성한다. 실행별 `simulation.json`의 `receipt_fixture`에 초기 배치 자세와 월드 해시를 남긴다.
같은 파일에 실제 사용한 센서 갱신율, 이미지 너비, 카메라 지연 구독 여부, 물리 시간 간격을 기록한다.
`shared_sim_battery:=true`를 쓰면 배터리 프로세스 하나가 Gazebo 월드 자세를 구독하고 로봇별 배터리 Topic으로 발행한다. 발행 주기는 STEADY, 잔량 계산은 sim 시간 기준이다.
`separate_camera_bridge:=true`를 쓰면 RGB·RGB-D 영상 변환을 다른 `ros_gz_bridge` 프로세스에서 처리한다. LiDAR와 `/clock`은 기존 구독 주소와 설정을 사용한다.
Gazebo 원시 RGB-D 점군은 해당 Topic에 ROS 구독자가 생길 때 연결된다. B1의 보정 점군은 요청될 때 동기화한 RGB와 깊이로 계산한다.
관제에서 입고 이벤트, 등록 지점별 점유와 적재 상태를 볼 수 있다.

`transporter_first_at_destination:=true`를 켜면 목적지에 운송 로봇을 먼저 보내고, 도착 결과·실제 정지·적재 유지
근거가 확인된 뒤 조작 로봇을 보낸다. 두 차체가 동시에 인계 위치에 접근하는 경우와 비교할 개발용 옵션이다.

## Gazebo 2대 운반 시나리오

```bash
AX_SIM_LOW_LOAD_PROFILE=false AX_SIM_PHYSICS_STEP_MS=2 AX_SIM_CLOCK_MAX_HZ=250 \
AX_SIM_CAMERA_WIDTH=320 AX_SIM_CAMERA_RATE_HZ=3 AX_SIM_LIDAR_RATE_HZ=20 AX_SIM_LAZY_CAMERAS=true \
python3 tools/run_team_transport.py "$(mktemp -d)/trial"
```

새 출력 경로를 사용합니다. 실행 도구가 격리된 ROS 도메인과 Gazebo 파티션을 확보하고 초기 자세,
A4 안전 프로필, D3 정책, 상자, D2 작업, A3 입력과 C4 궤적을 준비합니다.
Gazebo Harmonic Python 바인딩과 SciPy가 필요합니다.
K0가 운반을 독립적으로 관측하고 결과를 `result.json`에 기록합니다.
`arm_feedback.json`에는 운반 결과 직전 AX_1 관절 위치와 속도, JointState 시각 및 관측 노드 시각을 남긴다.
`arm_controller_status.json`에서 팔 제어기의 성공 시각과 정지 확인 구간을 대조할 수 있다.

이 시험은 미리 놓은 상자와 지정한 궤적을 사용한다. 카메라가 새 물체를 찾아 작업을 만드는 과정은 별도 시험이다.
조작 단계에 한해 A3의 작업 대기 상한은 95초, D2의 결과 대기 상한은 100초다.
일반 D2 실행은 기존 60초를 유지한다. 정지 확인은 실제 관절 측정값으로 시뮬레이션 시간 0.5초를 채워야 한다.

두 로봇이 나란히 0.9 m를 이동할 때만 개발용 `handoff_segment:=true`를 사용한다.
출발 자세가 목표 방향과 일치하고 전방 1 m 이내인 경우에 지도에서 직선 경로를 검사한다.
Nav2는 odom 기준으로 이를 추종하고 기존 충돌 검사를 수행한다. 도착 후 지도 기준 자세를 다시 확인한다.
일반 실행에서는 이 옵션이 꺼져 있으며 기존 경로 계획기를 사용한다.

### 두 로봇 직선 운반 검증 결과

| 실행 | D2 성공 단계 | 작업 시간 | 상자 이동 거리 | 상자 ID가 있는 적재 상태 중 무효로 바뀐 기록 |
|---|---:|---:|---:|---:|
| 직선 경로 적용 | 18/18 | 188.3초 | 0.8762 m | 252건 |
| 같은 설정 반복 | 18/18 | 187.1초 | 0.8765 m | 257건 |
| A3 위치·접촉 시각 정합 적용 | 18/18 | 191.9초 | 0.8765 m | 3건 |

작업 시간은 초기 구동을 제외한 D2 작업 관측 시작부터 완료까지다. 세 실행에서 K0의 주행 및 전체 대조는
모두 `MATCH`였다. 상자를 두 번 잡고 두 번 놓았고 최종 좌표는 `station_dst`의 지정 범위 안에 있었다.
적재함은 하역을 위해 상자를 들어 올리는 중에 비게 된다. 최종 배치 뒤의 빈 적재함 확인은
`unload_confirm_empty`의 LIVE 결과와 같은 goal UUID의 A3 성공 기록에서 확인했다.

K0는 상태가 바뀌면 기록한다. 표의 수치는 수신 실패율이 아니며 상자를 옮기는 도중 접촉 근거가 없는 구간도 포함한다.
최종 설정은 한 번 실행했다. 자동 입고 인식, 출발지 복귀, 일반 창고 경로와 4대 동시 운반은 이 시험 범위에 포함되지 않는다.

### 개발 Agent 보안과 기록

```bash
python3 tools/provision_team_agent_security.py /tmp/ax-team-security --gazebo-plant --sign
ros2 launch tools/team_simulation.launch.py agent_keystore:=/tmp/ax-team-security/keystore agent_plant_enclave:=/ax/gazebo_plant
```

처음 생성하는 로컬 디렉터리를 사용한다. 중앙 Agent, D4, 로봇 Agent마다 다른 자격 증명과 토픽 권한을
생성한다. Gazebo 장치들은 개발 전용 공유 enclave를 사용하며 Agent 제안 토픽 권한은 Agent별 enclave에만
부여한다. 사용자가 마련한 장치 정책은 `--plant-policy`로 함께 서명할 수 있다.
공개 설계 및 사용법은 [ROS 2 접근 제어 문서](https://repo.test.ros2.org/en/jazzy/Tutorials/Advanced/Security/Access-Controls.html)를 따른다.

격리 실행에서는 서명할 때와 실행할 때 같은 ROS 도메인을 사용한다. 예제의 225는 사용 가능한 팀 도메인으로 바꿀 수 있다.
서명된 세션은 루프백 프로필의 직접 DDS 탐색을 사용한다.

```bash
ROS_DOMAIN_ID=225 python3 tools/provision_team_agent_security.py /tmp/ax-team-security-225 --gazebo-plant --sign
python3 tools/run_gazebo_team_session.py --domain-id 225 --state-dir /tmp/ax-team-secured-225 \
  agent_keystore:=/tmp/ax-team-security-225/keystore agent_plant_enclave:=/ax/gazebo_plant
```

실행의 `state_dir`를 지정해 제안 판정에서 작업 결과까지 한 번에 조회한다.

```bash
python3 tools/report_team_advisory.py /tmp/ax-intake
```

| 출력 | 확인할 내용 |
|---|---|
| `decisions` | D4가 기록한 계획·후보 의견별 결정 집계. `1`은 승인, `2`는 거절, `3`은 기록 전용이다. |
| `applied_central_plan_orders` | D2가 작업 순서를 원장에 기록한 사건. 계획 ID, 스냅샷 ID, 작업 ID, 선행 작업을 확인한다. 원장이 오래된 사건을 정리한 뒤에는 일부 기록이 없을 수 있다. |
| `current_task_start_constraints` | 현재 원장에 남은 작업별 선행 조건. 원장 파일이 없으면 `null`이다. |
| `central_plan_diagnostics` | 실행별 D2 보고서에 남은 마지막 계획 반영 결과. `AGENT_TASK_ORDER_RECORDED`는 저장, `AGENT_TASK_ORDER_STATE_CHANGED`는 반영 전 상태 변경이다. |
| `task_states`, `observed_action_outcomes` | D2의 작업 상태 집계와 K0가 실제로 관측한 주행·조작 Action 결과다. |

D4 승인, D2 순서 저장, 실제 운반 완료는 각각 다른 근거에서 확인한다.

별도로 인증된 ASSISTED 개발 구성에서 `assisted_agent_root`와 `assisted_d4_source`를 지정하면, D2는
D4가 승인한 로봇 Agent의 후보 선호를 지금 준비된 집기 대상과 대조해 A3 요청에 전달할 수 있다.
권한 정책은 해당 토픽의 상태와 결정 발행을 D4 인증 주체에 허용해야 한다. 중앙 계획의 승인 결정은
`run-*/d2-live.json`의 `accepted_central_plan`에 작업 순서 반영 결과가 기록된다. 지원 범위는 등록된
운반 단계와 정차 지점을 쓰는 작업 사이의 순서다. 앞 작업이 완료될 때까지 뒤 작업의 배정과 시작을 대기시키며,
순서는 원장에 저장된다.

서명한 개발 키 저장소와 plant enclave가 있는 Gazebo 운반 세션은 `agent_mode:=assisted`로 실행할 수 있다.
`enable_development_assisted:=true`와 `agent_mode:=advisory`로 시작한 세션은 인증된 운영자가 도중에 전환할 수 있다.
이 구성의 D4는 최신 상태를 대조해 E1 계획과 조작 로봇 E2 후보 결정을 발행한다. D2는 등록된 운반 순서와 준비된 집기
목표에 해당하는 승인만 반영한다. 기존 키 저장소는 인증된 D2 구독 권한을 포함해 다시 서명해야 한다.

같은 운반 세션에 `enable_development_spare:=true`와 개발 전용 `d4_budget_store`를 지정하면 첫 명령 전 교체를
사용할 수 있다. 한 역할 로봇의 구동 차단을 확인하면 D2가 기존 배정을 원장에 보류한다. D4가 기존 배정에 발행한 명령이
없고 물품이 출발지에 있으며 예비 로봇·통로의 상태가 맞는지 확인하면 새 배정과 실행 ID를 반환한다. D4는 기존 작업의
미사용 예산을 새 실행 ID에 옮긴다. 새 배정에 맞춘 경로·입력을 등록한 후 운반이 시작된다. 실제 운반 중 실패가 확인되면
남은 명령을 취소하고 두 로봇의 정지가 확인된 뒤 실패 종료한다. 물품 회수와 남은 인계 잠금은 별도 물리 근거가 필요하다.

팀 실행 중 `tools/set_gazebo_agent_mode.py <session.json> off`, `advisory`, `assisted`로 개발 모드를 바꾼다.
SROS2 세션은 `--keystore`에 실행 때 사용한 키 저장소를 준다. `d4_budget_store`는 기존 W5 원장의 읽기 전용
조회에 연결한다. AX_1은 현재 작업의 C3 후보를, AX_2는 현재 배정의 위치 추정과 적재 상태를 근거로 의견을 남긴다.

| 기능 | 실행 인자 |
|---|---|
| B2 위치 이상 진단 | `b2_anomaly_model_file`, `b2_diagnostics_dir` |
| A4 제어 진단 수집 및 모델 적용 | `record_a4_diagnostics:=true`, 로봇별 모델 파일을 담은 `a4_diagnostic_models_json` |
| B3 전방 카메라 검출 | `b3_weights`, `b3_robot_id` |
| C3 후보 순위 | `c3_ranking_model_dir` |
| D2 주행 구간 예상 시간 표시 | `eta_model_dir`, `eta_catalog_file` |

B2와 A4 진단 점수는 기존 안전 기준과 독립적으로 기록한다. C3 순위 및 D2 예상 시간 모델을 사용할 수 없으면
기존 규칙과 기준 시간으로 돌아간다.

## 통합 재검증 기록 — 2026-12-11

| 조건 | 확인한 결과 |
|---|---|
| Jazzy 빌드 | ROS 패키지 19개 빌드 성공. 변경한 E1과 D2를 다시 설치했다. |
| rev3 기본 상자 2개 입고 | Gazebo에서 `sample_fit_medium_01`, `sample_fit_medium_02`가 별도 작업으로 등록됐다. 각각 `station_src → station_dst`, `station_src_b → station_dst_b`에 대응했다. |
| C1·C2 센서 입고 | 기본 시작 자세의 AX_1에서 C2가 빈 C1 검출 메시지를 276회 받았다. 일치하는 상자 표면 관측과 입고 작업은 생성되지 않았다. 상자가 보이는 관측 자세에서 다시 확인해야 한다. |
| E1 기록 전용 실험 | 재현용 추론 응답을 사용한 Gazebo `ADVISORY` 세션에서 D4가 계획 53건을 `MODE_RECORD_ONLY`로 기록했다. 두 작업은 `QUEUED`를 유지했고 D2 실행 순서 기록은 0건이었다. |
| E1·D2 승인 및 E2 범위 회귀 | 승인된 선행 조건의 원장 재시작 복원, 선행 작업 실패 시 대기, 같은 시각의 상충 상태 차단을 확인했다. E2는 다른 로봇과 이전 배정 세대의 상태를 걸러 내고 검증된 집기 후보만 제안했다. |
| Gazebo 2대 운반 | 두 차례 모두 출발지 Nav2 도착과 양쪽 인계 잠금에 성공했다. 첫 시험의 집기는 `SAFETY_STOP:SAFETY_STAMP_FUTURE`, `/clock` 발행 상한을 250 Hz로 설정한 재시험은 `ACTUATION_STOP_UNCONFIRMED`에서 멈췄다. 두 경우 모두 D2가 집기를 `UNCERTAIN`으로 기록하고 후속 단계 전송을 막았다. |
| Gazebo 4대 대기 60초, 저부하 프로필 | Nav2 네 대와 대기 D2를 함께 띄웠다. 평균 RTF 0.503, 최저 5초 구간 0.420, LiDAR 8개 중 최대 수신 간격 0.219초였다. 앞·뒤 LiDAR와 위치 입력의 무효 집계는 0회였다. 이 계측 런치에는 통로 관측 생산자가 없어 B4는 네 로봇 모두 `SENSOR_STALE`을 냈다. |

운영 모델로 생성한 `ASSISTED` 계획 반영, 신규 상자의 집기부터 목적지 적치까지, 4대 동시 운반은 미검증이다.
운반에서 가져온 D1 주행 시간 표본은 한 작업의 두 구간이다. ETA 학습에 필요한 서로 다른 작업 최소 10건을 채워야 한다.

## 입고 관측 및 운반 후속 시험 — 2026-12-11

- 새 스폰 위치에 맞춰 B2 초기 위치를 설정하고 AX_2 전방 카메라와 AX_1 팔 카메라에서 갈색 상자를 촬영했다.
  AX_2의 상자가 완전히 보이는 한 프레임에서 기존 모델의 검출 점수는 320 입력에서 0.340, 640 입력에서 0.661이었다.
  기존 가중치와 640 입력의 Gazebo 시험에서 C2는 실제 검출을 깊이와 연결해 유효한 평면을 발행했다.
  지도 좌표에서 관측한 면은 상자의 옆면이었고, 윗면 대조가 필요한 입고 작업은 생성되지 않았다.
  같은 배치의 높이 대조에서 Gazebo의 AX_2 차체 높이는 약 0.290 m였고 `odom → base_link` 높이는 0 m였다.
  지면을 기준으로 쓰는 3D 관측에는 높이 좌표계 정합 확인이 필요하다.
  AX_1 시험에서는 흡착구가 화면 일부를 가렸으며 기본 신뢰도에서 정확한 상자 검출과 C2 입고 등록을 확인하지 못했다.
- 입고 위치의 상자에서 훈련 18장, 검증 8장, 시험 10장을 새로 모았다. 비교 후보는 신뢰도 0.60에서 입고 시험 양성 8개 중
  7개를 검출했다(기존 가중치 4개). 기존 확인 세트의 게시 결과인 검출 24개와 오탐 0개는 유지했다.
  실제 AX_1 팔 카메라 화면에서는 후보가 로봇 부품을 오검출해 기본 가중치 채택을 보류했다.
- Jazzy 시작 도구는 DDS 탐색기 자체 노드와 공유 메모리 잠금 경고를 탐색 결과에서 구분한다. 다른 노드를 발견하면 그 도메인을 건너뛴다.
- 10 ms 저부하 운반 재시험에서 Nav2 출발지 도착은 두 대 모두 성공했다. AX_1은 인계 잠금 확인 단계에서
  `HANDOFF_LOCK_LOST`를 반환했다. 독립 관측 7초의 RTF는 약 0.756이었다. 이 조건에서 집기 이후는 미검증이다.
- 2 ms 운반에서는 두 로봇 주행과 인계 잠금에 성공했고 집기는 `ACTUATION_STOP_UNCONFIRMED`에서 멈췄다.
  마지막 0.983초에 관측한 관절 표본 57개는 모두 위치와 속도 기준 범위에 있었다. 그동안 진행된 시뮬레이션 시간은 0.560초였다.
  제어기 Action 상태를 추가한 반복 시험에서는 첫 집기 동작이 `SAFETY_STAMP_FUTURE`로 중단됐다.
  팔 제어기의 성공 관측은 사전 이동 자세 준비에 해당했고, 집기 정지 확인 구간은 재현하지 못했다.
- 캐시에 남은 rev3 원장 103개에서 학습 필터를 통과한 LIVE 성공 주행 표본은 10개였고, 서로 다른 작업은 5건이었다.
  ETA 모델 학습의 최소 조건은 서로 다른 작업 10건이다.
- 서명한 별도 도메인에서 E1 자격 증명으로 보낸 시험 제안이 D4에 도착했고, D4 자격 증명으로 보낸 기록 전용 응답이 돌아왔다.
  E1 자격 증명으로 D4 결정 발행자를 생성하려는 요청은 거절됐다. 서명된 전체 Gazebo에서는 부팅과 입고 2건까지 확인했다.
  암호화된 지도·센서 메시지 전송의 Fast DDS 버퍼 오류가 남아 전체 `ASSISTED`의 D2 순서 기록은 확인하지 못했다.
- Jazzy에서 담당 기능 회귀 묶음 659건과 탐색·인증·Agent 집중 회귀 묶음 35건이 통과했다. 두 묶음에는 공통 시험이 있다.

## 4대 동시 운반 시험 — 2026-12-27

```bash
AX_SIM_LOW_LOAD_PROFILE=handling AX_SIM_CLOCK_MAX_HZ=250 GALLIUM_DRIVER=d3d12 \
python3 tools/run_team_transport.py "$(mktemp -d)/trial" --pairs 2 --distance 0.8
```

안전 기준(시뮬레이션 0.5초 연속 정지, 벽시계 1.0초 제한)은 바꾸지 않았다. 이 기준에서는 정지 확인 순간의 RTF가 0.5를 충분히 넘어야 한다.

| 실행 | 결과 | 집기 구간 RTF | 내용 |
|---|---|---:|---|
| q1 | 실패 | 0.24 | 이전 센서 주기(카메라 3, LiDAR 25, ToF 30 Hz). `ACTUATION_STOP_UNCONFIRMED` |
| q2 | 실패 | 0.50 | 센서 주기 정렬(2.5, 12.5, 12.5 Hz). 같은 사유, 정지 0.445초와 0.465초 |
| q3 | **통과** | 0.61 | 센서 2.5, 10, 10 Hz와 `HandoffExecutor`. 두 작업 18/18 단계, 상자 0.689 m와 0.838 m 이동, K0 전체 `MATCH` |
| q4 | 실패 | - | 운반 전 `map_server` 전이 알림 유실로 B2 시작 시간 초과 |
| q5, q6, q7 | 실패 | 0.51, 0.47, 0.49 | q3와 같은 센서·실행기 설정. 다른 Windows 프로그램이 CPU 코어 약 5개를 사용하는 중이었다. `ACTUATION_STOP_UNCONFIRMED` |

| q8, q10 | 실패 | 0.69, 0.79 | 상자 4개 모두 목적지 범위에 놓였으나 K0 기록에 흡착 변화가 빠져 `INCONCLUSIVE` |
| q9 | **통과** | 0.67 | 0.843 m, 0.832 m, K0 전체 `MATCH` |
| q11, q12 | **통과** | 0.81, 0.83 | K0 기록기 수정 후. 0.709·0.716 m, 0.836·0.833 m, K0 전체 `MATCH` |
| q13 | 실패 | 0.80 | robot_1 하역 집기에서 `ACTUATION_STOP_UNCONFIRMED`. RTF 부족이 아니라 정지한 `column_yaw_joint` 속도가 한 표본씩 0.0107~0.0108 rad/s로 튀어(기준 0.01) 0.5초 측정이 다시 시작됐다 |

다른 프로그램이 CPU를 쓰지 않는 상태의 q8~q13 여섯 번 중 세 번이 전체 판정을 통과했고, 다섯 번은 상자 운반을 마쳤다.
시험할 때는 CPU를 많이 쓰는 다른 프로그램을 끈다. 속도가 튀는 물리적 원인은 확인하지 못했으며 정지 기준은 바꾸지 않았다.

- 렌더링 센서의 갱신 시점이 어긋나면 WSL에서 물리 계산이 매번 멈춘다. 로봇만 띄운 비교에서 주기를 맞추면 RTF가 0.44에서 1.00으로 올랐다.
- rclpy `MultiThreadedExecutor`는 100 Hz `/clock`만 받아도 코어의 약 75%를 썼다. `ax_c4.handoff_executor`는 약 8%다.
- B2 시작 감시는 전이 알림이 유실되면 3초마다 실제 상태를 조회한다. q4 이후 세 번의 시작은 모두 성공했다.
- K0 기록기는 흡착 상태가 0.5초 이내로 무효였다가 돌아오면 앞뒤 유효 관측을 비교해 변화를 기록하고 `after_invalid`를 남긴다.
  단위 시험으로 확인했고, 이후 Gazebo 세 번에서는 이 상황이 다시 나오지 않아 실제 실행에서는 확인하지 못했다.
- K0 기록기 수정 전의 전체 회귀 시험 파일 181개가 통과했다. 이 중 10개는 빠진 의존성을 연결하거나 타이머 시험을 갱신한 뒤 다시 실행했다.

### 남은 항목

- 자동 입고 작업의 집기: 등록 정차 위치에서 두 로봇 간격은 출발지 1.6 m, 목적지 2.0 m다. 관절 범위 표본 6만 개에서 공구가 아래를 향한 팔 도달 거리는
  높이 0.3~0.5 m에서 1.17~1.31 m, 자세 무관 최대 1.63 m였다. 현재 위치로는 적재함에 옮겨 실을 수 없다. 통과한 시험의 간격은 1.17 m다.
- 창고 간 이동, 출발지 복귀, E1 승인 순서의 실제 실행, 4대 주행 연속 시험은 이번에 실행하지 않았다.
- ETA: rev3 표본 87행(작업 36건)으로 학습했고 채택 규칙을 통과했다. 대부분이 제자리 확인에 해당하는 0.2초 이하 구간이고
  실제 이동은 약 0.8~0.9 m뿐이라 창고 간 주행 예측의 근거로 쓰지 않는다.

## 창고 간 운반 개발 상태 — 2026-12-29 (4대 편도·2대 왕복·4대 왕복 반복 통과)

```bash
AX_SIM_LOW_LOAD_PROFILE=handling AX_SIM_CLOCK_MAX_HZ=250 GALLIUM_DRIVER=d3d12 \
python3 tools/run_team_transport.py "$(mktemp -d)/trial" --pairs 1 --warehouse --intake --return-trip
```

**4대 편도 운반(`--pairs 2 --warehouse --intake`)은 w33~w37에서 5회 연속 통과했다. 2대 왕복(`--pairs 1 --warehouse --intake --return-trip`)은 w24, w42, w43, w49에서 네 번 통과했다. 4대 왕복(`--pairs 2 --warehouse --intake --return-trip`)은 w48, w57, w61, w63에서 네 번 통과했다. w61과 w63은 현재 코드의 결과이며, 그 사이의 w62는 PC 절전으로 중단됐다.** 2대 왕복과 4대 편도는 w56 뒤의 수정으로 다시 실행하지 않았다. 안전 기준은 바꾸지 않았다.

| 단계 | Gazebo 확인 상태 |
|---|---|
| 자동 입고 → D2 작업 생성·배정 | 동작 확인 |
| 2대 편도(18단계) | w14, w16, w17에서 완료 |
| 2대 왕복 | w24, w42, w43, w49에서 두 작업 모두 완료, K0 `MATCH`. 고친 뒤 실패 없음 |
| 4대 편도(`--pairs 2`) | w33~w37 5회 연속 두 작업 모두 완료, K0 `MATCH`, 응답 유실 0. 그 전에는 w22 통과, w32 실패 |
| 4대 왕복 | w48, w57, w61, w63에서 네 작업 모두 완료, K0 `MATCH`, 응답 유실 0. 현재 코드로는 w61, w63 2회 |
| Agent 순서(`--agent-order`) | w31에서 E1 순서 → D4 승인 → D2 기록까지 확인. w38~w41, w44, w46은 모두 주행 전에 실패했다. 운반은 성공한 적 없음 |

| 실행 | 결과 | 원인과 조치 |
|---|---|---|
| w10 | 실패 | 정지한 팔의 한 표본 속도 튐으로 `ACTUATION_STOP_UNCONFIRMED`. `handling` 프로필의 PGS 풀이가 원인이라 DART 기본값(ODE, Dantzig)으로 바꿨다. 같은 동작의 정지 약 38초에서 PGS 13회, 기본값 0회였다 |
| w11 | 실패 | AX_1이 접근 구역 안에서 통로 쪽으로 돌다 D3 허가 전에 A4가 정지시켰다. 통로에서 2.8 m 떨어져 먼저 방향을 맞추게 했다 |
| w12 | 실패 | AX_1이 선반과 0.98 m에서 돌다 B4 회전 금지에 걸렸다. 정차 위치에서 직진해 나오는 거리를 2.25 m로 늘렸다 |
| w13 | 중단 | 사용자 요청으로 싣기 완료 뒤 중단. w12 수정의 효과는 확인하지 못했다 |
| w14 | 실패 | 편도 완료. 복귀한 AX_1이 통로 출구에서 돌며 통로를 다시 향해 A4가 정지시켰다. 같은 D3 허가 안에서 첫 정렬까지 마치게 했다 |
| w15 (4대) | 실패 | 두 조가 서로 먼 선반에 배정됐다. 가장 가까운 조를 배정하고 통로 입구 순서를 정했다 |
| w16 | 실패 | 편도 완료. 복귀 출발의 직진 경로가 costmap 검사에서 거부됐다. 오래된 costmap으로 추정해 지우고 다시 검사하게 했다 |
| w17 | 실패 | 편도 완료. 복귀 정렬의 중간 지점에서 허용 오차 경계에 멈췄다. 중간 지점만 진행 실패를 허용하고 최종 지점 검사는 그대로 두었다 |
| w18 (4대) | 실패 | 한 조는 하역까지 했고 다른 조는 Nav2 결과 응답을 잃었다. UDP 수신 버퍼 유실이 많아 버퍼를 키웠다 |
| w19 (4대) | 실패 | 상자를 든 직후 `ARM_NOT_ALLOWED`. `/clock`보다 먼저 도착한 B4 갱신을 A4가 만료로 보는 결함을 시험으로 재현해 고쳤다. 이 실행의 원인인지는 확정하지 못했다 |
| w20 (4대) | 실패 | AX_1이 통로 앞 2.8 m에서 돌다 접근 구역에 닿았다. 도착 오차를 반영해 3.05 m로 늘렸다. 목표보다 약 30° 더 돈 원인은 확인하지 못했고 다시 나오지 않았다 |
| w21 (4대) | 실패 | AX_1의 목적지 정렬 뒤 정지 상태 위치 재확인이 12초 안에 한 번도 인정되지 않았다. 원인은 미확인이고 진단 기록만 추가했다 |
| w22 (4대) | **통과** | 두 작업 모두 완료. 상자 이동 16.28 m, 21.45 m, UDP 수신 유실 0 |
| w23 | 실패 | 복귀한 AX_1의 `FollowPath` 결과 응답이 189회 연속 유실됐다. UDP 유실은 0이었다. 트리를 바꿀 때 새로 만든 action client를 서버가 발견하지 못한 것으로 보고, 로봇마다 Nav2 서버 3개를 한 프로세스로 묶었다. 파라미터와 토픽은 이전과 같다 |
| w24 | **통과** | 왕복 두 작업 모두 완료. 상자 이동 16.28 m씩, 응답 유실 0 |
| w25, w26 (Agent) | 시작 실패 | 보안 정책에 `ax_sim_clock_bridge`가 없어 `/clock` 발행 노드가 종료됐다. 정책에 추가했다 |
| w27 (Agent) | 시작 실패 | SROS 2에서는 한 프로세스로 묶은 Nav2 서버끼리 연결되지 않았다. 보안 모드에서만 서버를 따로 띄운다 |
| w28~w30 (Agent) | 시작 실패 | 노드가 동시에 뜰 때 인증 통신이 몰려 UDP를 수만~수십만 건 잃고 서로 발견하지 못했다. 통신량이 줄어든 뒤 하나씩 띄우게 했다 |
| w31 (Agent) | 실패 | 순서 기록 뒤 첫 주행 전송이 두 로봇 모두 `DISPATCH_UNCERTAIN`이 됐다. AX_2가 정렬하다 앞쪽 충돌 예측으로 멈췄고, AX_1의 정렬도 이어서 취소됐다. 두 로봇이 옆 선반으로 동시에 출발해 서로의 길을 막은 것으로 본다. 같은 창고 안에서는 길을 막은 로봇이 먼저 도착한 뒤 출발하게 했다 |
| w32 (4대) | 실패 | AX_1의 목적지 정렬 뒤 위치 재확인이 12초를 넘겼다. 팔은 멈춰 있었지만 정지 판정이 세 번 끊겼다. `joint_states`의 시각이 `/clock` 토픽에서 나와, `/clock`이 늦으면 서로 다른 표본 두 개가 같은 시각을 받는다. A4는 이를 모순으로 보고 0.5초 확인을 다시 시작한다. `handling` 프로필에서 `joint_states`를 50 Hz로 낮췄다. A4 규칙과 제어 주기 100 Hz는 그대로다. w21도 같은 원인일 수 있으나 확정하지 못했다 |
| w38, w39 (Agent) | 시작 실패 | 전역 costmap 하나가 `/map`을 60초 동안 받지 못했다. w44, w46에서도 같았다. 별도 실험에서 부하가 큰 노드 36개로는 100 KB 메시지가 약 30% 누락됐고, 부하가 작은 노드 6개로는 286 KB까지 누락이 없었다. 원인은 확인하지 못했다 |
| w40 (Agent) | 시작 실패 | D4는 E1의 계획 252개를 모두 승인했지만 D2는 하나도 기록하지 않았다. D2가 E1이나 D4의 메시지를 받지 못한 것으로 추정한다. D2 진단에 `agent_inputs`를 추가했고, 순서가 기록되지 않으면 E1과 D4를 다시 시작하게 했다 |
| w41 (Agent) | 시작 실패 | 인증 재전송 간격을 늘려 UDP 유실은 0이었다. 입고 노드가 `/clock`을 받기 전에 온 상자 관측 세 번을 모두 `TIME_INVALID`로 거부했고, 발행자는 세 번만 보낸다. 시각이 유효해진 뒤에 관측을 구독하게 했다 |
| w42, w43 | **2회 통과** | 2대 왕복. 두 작업 모두 완료, 상자 이동 16.28 m씩, K0 `MATCH`, 응답 유실 0 |
| w44, w46 (Agent) | 시작 실패 | AX_1의 전역 costmap이 `/map`을 받지 못했다. Nav2 lifecycle 초기화 3회(w44)와 Nav2 프로세스 재시작 3회(w46) 모두 효과가 없어 두 방법을 넣지 않았다. 받는 쪽을 새로 띄워도 같으므로 지도 서버 쪽이나 SROS 2 연결을 확인해야 한다 |
| w45 (4대 왕복) | 실패 | 첫 주행을 시작하자마자 AX_1(`robot_3`)의 앞쪽 LiDAR 자료가 0.5초 넘게 끊겨 D1이 취소했다(`FRONT_STALE`). w52~w54와 같은 원인으로 추정한다 |
| w47 (4대 왕복) | 실패 | 가는 작업 두 개는 완료했다. 돌아온 AX_2(`robot_4`)가 정렬 위치에서 약 32° 더 돌아야 했는데, 마주 보는 정차 자리의 `robot_2`가 앞쪽 0.99 m에 있어 B4가 회전을 막았다(기준 1.0 m). 마주 보는 정차 자리가 2.4 m 안에 있으면 정렬 위치를 2.1 m에서 2.3 m로 물렸다. `station_src`와 `station_src_b`의 TRANSPORTER 자리만 해당한다 |
| w48 (4대 왕복) | **통과** | 상자 이동 16.28 m, 21.45 m, 16.28 m, 21.45 m. 2대 왕복은 w49에서 새 정렬 위치로 다시 확인했다 |
| w49 (2대 왕복) | **통과** | 두 작업 모두 완료, K0 `MATCH` |
| w50 (4대 왕복) | 실패 | A3가 받은 배정 확인이 늦어 팔 임대 시간이 0.16초만 남았고 `LEASE_EXPIRED`가 됐다. 배정 확인 요청 간격을 0.5초에서 0.25초로 줄였다. 임대 만료 규칙은 그대로다 |
| w51 (4대 왕복) | 실패 | 네 작업 중 세 개를 완료했다. `robot_3`이 짝 로봇을 돌아가고 한 번 허용된 주차 보정까지 하느라 정렬 구간의 제한 240초를 넘겼다. 멈춘 구간을 찾는 용도의 제한이라 360초로 늘렸다. 이동 전체 제한 600초는 그대로다 |
| w52~w54 (4대 왕복) | 실패 | 첫 주행에서 `FRONT_STALE`/`REAR_STALE`. D2 실행기가 긴 콜백 뒤에 이미 도착한 스캔보다 감시 타이머를 먼저 실행했다. 긴 콜백 뒤에는 시계·스캔·위치 입력을 먼저 읽고, 경로 처리를 0.05초씩 나누게 했다. LiDAR 0.5초 기준은 그대로다 |
| w55 (4대 왕복) | 실패 | 집는 중에 시뮬레이션 시계가 약 2.6초 멈춰 팔 임대가 끝났다. PC의 다른 부하로 추정하지만 확정하지 못했다. w56~w61, w63에서는 나타나지 않았다 |
| w56 (4대 왕복) | 실패 | `robot_2`가 통로 출구 앞 3.1 m에서 방향을 맞추는 동안 `robot_4`가 통로 허가를 받았고, 도착점이 막혀 경로가 없었다. 출구 가까이에서 정렬할 때 허가를 계속 갖는 거리를 2.8 m에서 3.4 m로 늘렸다. 앞 로봇을 기다리는 시간이 늘어 통로 이동 제한을 360초에서 480초로 바꿨다 |
| w57 (4대 왕복) | **통과** | 네 작업 모두 완료 |
| w58 (4대 왕복) | 실패 | `robot_1`이 통로 끝에서 `COVARIANCE_HIGH`로 정지했다. 실제 위치 오차는 약 0.1 m로 통과한 실행과 같았다. w60의 녹화를 재생해 설정마다 통로 통과 32회를 비교했다. 입자를 500~2000개에서 2000개로 고정하자 위치 표준편차의 최댓값은 0.231 m에서 0.191 m로, 위치 오차(rms)는 0.051 m에서 0.034 m로 줄었다. 한계 0.25 m는 그대로다. 갱신 간격 0.06 m는 표준편차만 줄고 오차가 커져 넣지 않았다 |
| w59 (4대 왕복) | 무효 | 실행 중에 진단용 녹화기를 붙여 통신이 약 0.5초 끊겼다 |
| w60 (4대 왕복) | 실패 | 네 작업 중 세 개를 완료했다. `robot_3`이 먼저 정차한 `robot_4`와 선반 사이의 좁은 틈으로 들어가 돌지 못했다. 짝 로봇이 먼저 정차해 있으면 선반 바깥쪽 지점을 거쳐 정렬하게 했다(`:station-round`) |
| w61, w63 (4대 왕복) | **2회 통과** | 네 작업 모두 완료, K0 `MATCH`, 응답 유실 0. 두 번 모두 `robot_3`이 바깥쪽 길로 도착했다 |
| w62 (4대 왕복) | 중단 | PC가 절전에 들어가 끊겼다 |
| w33~w37 (4대) | **5회 통과** | 상자 이동 16.28 m, 21.45 m. 같은 시각 표본은 로봇당 0회였다(w32는 356~554회) |

- 위 4대 동시 운반 시험(q3~q13)은 PGS 설정의 결과다. 같은 짧은 거리 시나리오는 바꾼 물리 설정과 정차 위치로 다시 실행하지 않았다.
- WSL의 벽시계가 약 8초마다 1.2초 뒤로 갔다 돌아온 것을 측정했다. 벽시계를 쓰는 A4 시험이 가끔 실패하는 원인으로 추정한다. 운반 제어 코드는 벽시계를 쓰지 않는다.
- D1·C4가 `/clock`보다 앞선 TF를 거부하던 문제를 고쳤다. w8, w9 실패의 원인으로 추정하지만 확정하지 못했다.
- 상자는 중심 높이 1.30 m의 선반에서 집는다. 바닥 집기는 지원하지 않는다.
- 월드의 기본 바닥 상자 두 개(map −4.4, −3.8과 −4.4, −5.1)는 LiDAR 높이보다 낮아 감지되지 않는다. `station_src_b` 근처 경로에서 주의한다.
- Nav2 컨테이너는 종료할 때 정리를 마친 뒤 코드 -11로 끝난다(w24). 주행 중에는 나타나지 않았다.
- D2의 주행 소요 시간은 마지막 접근 구간만 재고 있어 창고 간 주행이 약 21초로 기록됐다. 준비 이동 시작부터 재도록 고쳤다. 이전 원장은 ETA 학습에 쓸 수 없다. 통과한 w33~w37, w42, w43, w48의 작업 18개(주행 72건, 창고 간 203~346초)로 다시 학습했다. 떼어 둔 작업 4개(주행 16건)의 평균 절대 오차는 기존 계산식 54초, 모델 6초이고, 작업 합계로는 44초와 15초다. 정해진 두 노선의 왕복 자료라 다른 경로의 정확도는 알 수 없다. 모델 파일은 저장소에 넣지 않았다.
- 전체 회귀 시험(2026-12-29, w63 뒤): 시험 파일 185개 모두 통과. 첫 실행은 176개 통과였고, 환경에 없던 라이브러리(rfc8785, xgboost, Node.js) 때문에 멈춘 9개를 라이브러리를 연결해 다시 실행했다. 벽시계를 쓰는 A4 정지 시험은 WSL 시계가 되돌아가면 가끔 실패한다.
