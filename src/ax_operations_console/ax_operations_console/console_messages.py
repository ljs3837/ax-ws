"""ROS 메시지 → 판정용 Sample 변환(ROS import 없음, 속성 이름으로만 읽는다).

화면에 필요한 요약 필드만 꺼낸다. 원본 메시지는 보관하지 않는다.
"""
import math

from .console_state import (ACTUATION_NAMES, enum_name, HEALTH_NAMES, RESULT_NAMES, SAFETY_NAMES,
                            Sample, TASK_NAMES, TRANSFER_NAMES)


# builtin_interfaces/Time → 초
def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def display_number(value, places=3):
    value = float(value)
    return round(value, places) if math.isfinite(value) else None


# StateMeta가 있는 메시지의 Sample 틀
def with_meta(meta, value):
    return Sample(value=value, stamp=stamp_s(meta.header.stamp), session=meta.source_session_id,
                  revision=int(meta.revision), valid=bool(meta.valid), reason=meta.validity_reason,
                  source_id=meta.source_id, schema=int(meta.schema_version))


# ActuationState: 상태·두 허가·차단 사유
def actuation(msg):
    return with_meta(msg.meta, {
        'state': enum_name(ACTUATION_NAMES, msg.state),
        'drive_allowed': bool(msg.drive_allowed),
        'arm_allowed': bool(msg.arm_allowed),
        'block_reasons': list(msg.block_reasons),
        'linear_speed': display_number(msg.linear_speed),
    })


# SafetyState: 수준·사유·속도 상한
def safety(msg):
    return with_meta(msg.meta, {
        'level': enum_name(SAFETY_NAMES, msg.level),
        'reason': msg.reason_code,
        'max_linear_speed': display_number(msg.max_linear_speed),
    })


# LocalizationHealth: 상태·위치 표준편차
def health(msg):
    score = float(getattr(msg, 'anomaly_score', 0.))
    return with_meta(msg.meta, {
        'state': enum_name(HEALTH_NAMES, msg.state),
        'position_std_m': display_number(msg.position_std_m),
        'anomaly_score': round(score, 3) if getattr(msg, 'anomaly_model_available', False)
        and 0 <= score <= 1 else None,
    })


def load(msg):
    return with_meta(msg.meta, {
        'robot_id': msg.robot_id,
        'object_id': msg.object_id,
        'state': enum_name(('UNKNOWN', 'STOWED', 'EMPTY', 'LOST'), msg.state),
        'source': enum_name(('UNKNOWN', 'SENSOR', 'GROUND_TRUTH', 'COMBINED'), msg.source),
    })


def inventory(msg):
    object_states = ('UNKNOWN', 'AT_SOURCE', 'HELD_BY_MANIPULATOR', 'STOWED_ON_TRANSPORTER',
                     'AT_DESTINATION', 'LOST')
    locations = [{
        'id': row.location_id, 'revision': row.location_revision, 'purpose': row.purpose,
        'state': enum_name(('UNKNOWN', 'AVAILABLE', 'RESERVED', 'OCCUPIED', 'INACTIVE'), row.state),
        'capacity': row.capacity, 'reservation_id': row.reservation_id,
    } for row in msg.locations[:100] if row.map_revision == msg.map_revision]
    items = [{
        'id': row.object_id, 'revision': row.revision, 'location_id': row.location_id,
        'carrier_robot_id': row.carrier_robot_id, 'state': enum_name(object_states, row.state),
        'isolated': row.isolated,
    } for row in msg.items[:200]]
    return with_meta(msg.meta, {'map_revision': msg.map_revision, 'locations': locations, 'items': items,
                                'truncated': len(msg.locations) > 100 or len(msg.items) > 200})


def fleet(msg):
    holds = [{'id': row.hold_id, 'task_id': row.task_id, 'reason': row.reason_code,
              'state': enum_name(('HOLD_PENDING', 'HELD', 'RECHECK', 'RELEASED', 'FAILED_ISOLATED'), row.state)}
             for row in msg.holds[:64]]
    failures = [{'id': row.failure_event_id, 'task_id': row.task_id, 'robot_id': row.robot_id,
                 'reason': row.code, 'review': bool(row.post_review_required)}
                for row in msg.open_failures[:32]]
    availability = ('AVAILABLE', 'BUSY', 'FAULT', 'STANDBY_SPARE')
    robots = [{'robot_id': row.robot_id, 'role': row.role, 'generation': row.assignment_generation,
               'availability': row.availability if row.availability in availability else 'UNKNOWN'}
              for row in msg.robots[:64]]
    snapshot = with_meta(msg.meta, {'snapshot_id': msg.snapshot_id, 'holds': holds, 'failures': failures,
                                    'robots': robots, 'missing_sources': list(msg.missing_sources[:64])})
    if snapshot.schema != 1 or not snapshot.source_id or not snapshot.session or msg.snapshot_id <= 0:
        snapshot.valid, snapshot.reason = False, 'FLEET_META_INVALID'
    mode = with_meta(msg.mode.meta, {
        'mode': enum_name(('OFF', 'ADVISORY', 'ASSISTED'), msg.mode.mode),
        'system': enum_name(('UNKNOWN', 'NORMAL', 'SAFE_STOP'), msg.mode.system_state),
        'reason': msg.mode.safe_stop_reason, 'restoring': bool(msg.mode.restoring),
    })
    if mode.schema != 1 or not mode.source_id or not mode.session:
        mode.valid, mode.reason = False, 'MODE_META_INVALID'
    return snapshot, mode


# RobotTaskStatus: 로컬 단계·일시 정지·마지막 결과
def executor(msg):
    return with_meta(msg.meta, {
        'task_id': msg.execution.task_id,
        'local_phase': msg.local_phase,
        'paused': bool(msg.paused),
        'last_result': enum_name(RESULT_NAMES, msg.last_result.outcome),
    })


# PoseWithCovarianceStamped(map): 위치·yaw(표시 전용, meta 없음)
def pose(msg):
    q = msg.pose.pose.orientation
    p = msg.pose.pose.position
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    valid = math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(yaw)
    return Sample(value={'x': display_number(p.x), 'y': display_number(p.y), 'yaw': display_number(yaw, 4),
                         'frame': msg.header.frame_id}, stamp=stamp_s(msg.header.stamp),
                  valid=valid, reason='' if valid else 'POSE_NONFINITE')


# BatteryState: 잔량·장착(표시 전용, meta 없음). NaN은 값 없음으로 둔다
def battery(msg):
    percentage = float(msg.percentage)
    value = {'percentage': round(percentage, 3) if math.isfinite(percentage) else None,
             'present': bool(msg.present)}
    return Sample(value=value, stamp=stamp_s(msg.header.stamp))


# GroupTaskList: 작업별 상태·인계·역할 로봇
def tasks(msg):
    rows = [{
        'task_id': t.task_id,
        'state': enum_name(TASK_NAMES, t.state),
        'transfer': enum_name(TRANSFER_NAMES, t.transfer_state),
        'manipulator': t.manipulator_robot_id,
        'transporter': t.transporter_robot_id,
        'source': t.source_location_id,
        'destination': t.destination_location_id,
    } for t in msg.tasks]
    return with_meta(msg.meta, rows)


CONVERTERS = {'actuation': actuation, 'safety': safety, 'health': health, 'executor': executor,
              'pose': pose, 'battery': battery, 'load': load}
