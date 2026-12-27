"""
D3 정책이 선택한 B3 영역에서 사용 가능한지 확인한다.

정책 파일은 B3 영역 파일의 해시·지도 revision·운영 범위를 함께 확인한 뒤에만
통로 허가 근거로 사용한다. 이 모듈은 통로를 실제로 열거나 로봇을 움직이지 않고,
검토·승인된 정책의 범위만 읽기 전용으로 반환한다.
"""

from hashlib import sha256
import json
from pathlib import Path

from ax_corridor_manager.task_inputs import OPERATIONAL_TASK_TOPIC

POLICY = 'single_owner_fifo_v1'
DIRECTIONAL_POLICY = 'directional_fifo_v1'


def load_policy(path, regions_data, regions, *, use_sim_time, task_topic):
    """
    검토된 정책을 정확히 일치하는 영역·배포 범위에서만 활성화한다.

    입력값은 정책 경로, B3 영역 파일 원문, 영역 정보, 시뮬레이션 시각 사용 여부와
    작업 목록 topic이다. 반환값은 통로 ID·방향 규칙·비상 목적지 집합이며, 형식·해시·
    승인·운영 범위가 하나라도 맞지 않으면 예외를 내거나 빈 허가를 반환한다.
    """
    if not path:
        return (), {}, frozenset()

    record = json.loads(Path(path).read_text(encoding='utf-8'))
    if (
        not isinstance(record, dict)
        or type(record.get('schema_version')) is not int
        or record['schema_version'] != 1
        or record.get('policy') not in (POLICY, DIRECTIONAL_POLICY)
        or type(record.get('approved')) is not bool
    ):
        raise ValueError('Invalid D3 grant policy record')

    region_hash = sha256(regions_data).hexdigest()
    if (
        type(record.get('map_revision')) is not int
        or record['map_revision'] != regions['map_revision']
        or record.get('regions_sha256') != region_hash
    ):
        raise ValueError('D3 grant policy does not match the B3 region file and map revision')

    scope = record.get('scope')
    if scope == 'gazebo':
        if (
            not use_sim_time
            or task_topic == OPERATIONAL_TASK_TOPIC
            or regions.get('simulation_only') is not True
        ):
            raise ValueError(
                'Gazebo D3 policy requires sim time, a development task topic '
                'and simulation-only B3 regions'
            )
    elif scope == 'operational':
        if task_topic != OPERATIONAL_TASK_TOPIC or regions.get('simulation_only', False):
            raise ValueError(
                'Operational D3 policy requires the fleet task topic and operational B3 regions'
            )
    else:
        raise ValueError('D3 grant policy scope must be gazebo or operational')

    corridors = record.get('corridors')
    known = {item['id'] for item in regions['regions'] if item['kind'] == 'corridor'}
    if (
        not isinstance(corridors, list)
        or not corridors
        or any(not isinstance(value, str) or value not in known for value in corridors)
        or len(set(corridors)) != len(corridors)
    ):
        raise ValueError('D3 policy must list distinct corridors in the B3 region file')

    rules = {}
    emergency_destinations = frozenset()
    if record['policy'] == DIRECTIONAL_POLICY:
        rules = record.get('entry_rules')
        if (
            not isinstance(rules, dict)
            or set(rules) != set(corridors)
            or any(rule not in ('west', 'east', 'emergency') for rule in rules.values())
        ):
            raise ValueError(
                'D3 directional policy needs one west, east or emergency rule per corridor'
            )
        destinations = record.get('emergency_destinations')
        if not isinstance(destinations, dict) or set(destinations) != {'charging', 'recovery'}:
            raise ValueError('D3 emergency policy needs charging and recovery destination IDs')
        if any(
            not isinstance(values, list)
            or not values
            or any(not isinstance(value, str) or not value.strip() for value in values)
            for values in destinations.values()
        ):
            raise ValueError('D3 emergency destinations must be nonempty location ID lists')
        all_destinations = destinations['charging'] + destinations['recovery']
        emergency_destinations = frozenset(all_destinations)
        if len(emergency_destinations) != len(all_destinations):
            raise ValueError('D3 emergency destination IDs must be distinct')

    if not record['approved'] or not regions['approved']:
        return (), {}, frozenset()
    return tuple(corridors), rules, emergency_destinations


def approved_corridors(path, regions_data, regions, *, use_sim_time, task_topic):
    """D3 정책 검증을 거친 통로 ID만 반환하고, 실제 허가나 구동을 직접 수행하지 않는다."""
    return load_policy(
        path, regions_data, regions, use_sim_time=use_sim_time, task_topic=task_topic
    )[0]
