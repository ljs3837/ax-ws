"""Apply the ROS/Gazebo transport settings saved by the team session wrapper."""

import json
import os
from pathlib import Path
import re


PROFILE = Path(__file__).resolve().parents[1] / 'src/ax_description/config/fastdds_localhost_4robots.xml'

CYCLONE = 'rmw_cyclonedds_cpp'
FAST = 'rmw_fastrtps_cpp'
LOOPBACK = """<CycloneDDS><Domain>
<General><Interfaces><NetworkInterface name="lo"/></Interfaces>
<AllowMulticast>false</AllowMulticast></General>
<Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>140</MaxAutoParticipantIndex>
<Peers><Peer address="127.0.0.1"/></Peers></Discovery>
</Domain></CycloneDDS>"""


def configure_transport(env, middleware):
    if middleware not in (FAST, CYCLONE):
        raise ValueError('Unsupported team session middleware')
    env.update(ROS_AUTOMATIC_DISCOVERY_RANGE='SYSTEM_DEFAULT', RMW_IMPLEMENTATION=middleware)
    env.pop('CYCLONEDDS_URI', None)
    env.pop('FASTRTPS_DEFAULT_PROFILES_FILE', None)
    if middleware == CYCLONE:
        env['CYCLONEDDS_URI'] = LOOPBACK
    else:
        env['FASTRTPS_DEFAULT_PROFILES_FILE'] = str(PROFILE)


def use_session(session_file, *, keystore=None, enclave=None):
    manifest = json.loads(Path(session_file).read_text(encoding='utf-8'))
    domain, endpoint, partition = (manifest[name] for name in ('domain', 'discovery', 'gazebo_partition'))
    match = re.fullmatch(r'127\.0\.0\.1:([1-9][0-9]{0,4})', endpoint) if isinstance(endpoint, str) else None
    if (type(domain) is not int or not 141 <= domain < 232
            or (endpoint is not None and (not match or int(match[1]) > 65535))
            or not isinstance(partition, str) or not re.fullmatch(r'ax_team_[0-9a-f]{32}', partition)):
        raise ValueError('Expected a locally isolated team Gazebo session manifest')
    if bool(keystore) != bool(enclave):
        raise ValueError('A secure session client needs both its keystore and enclave')
    for key in ('ROS_LOCALHOST_ONLY', 'ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER', 'ROS_SECURITY_KEYSTORE',
                'ROS_SECURITY_ENABLE', 'ROS_SECURITY_STRATEGY', 'ROS_SECURITY_ENCLAVE_OVERRIDE'):
        os.environ.pop(key, None)
    middleware = manifest.get('middleware', FAST)
    if middleware == CYCLONE and endpoint is not None:
        raise ValueError('Cyclone DDS requires direct discovery')
    configure_transport(os.environ, middleware)
    os.environ.update(ROS_DOMAIN_ID=str(domain), GZ_PARTITION=partition)
    if endpoint is not None:
        os.environ['ROS_DISCOVERY_SERVER'] = endpoint
    if keystore:
        resolved = Path(keystore).resolve(strict=True)
        if not re.fullmatch(r'(?:/[a-zA-Z][a-zA-Z0-9_]*)+', enclave):
            raise ValueError('Invalid enclave path')
        os.environ.update(ROS_SECURITY_KEYSTORE=str(resolved), ROS_SECURITY_ENABLE='true',
                          ROS_SECURITY_STRATEGY='Enforce', ROS_SECURITY_ENCLAVE_OVERRIDE=enclave)
    return manifest


def session_simulation_manifest(session_file, session):
    """Resolve the A1 manifest using the exact isolated launch, including shared state directories."""
    session_path = Path(session_file).resolve(strict=True)
    if session_path.parent.parent.name != 'sessions':
        return None
    state_dir = session_path.parents[2]
    matched = []
    for path in state_dir.glob('run-*/configuration.json'):
        configuration = json.loads(path.read_text(encoding='utf-8'))
        environment = configuration.get('simulation_environment', {})
        if (environment.get('GZ_PARTITION') == session['gazebo_partition']
                and environment.get('ROS_DOMAIN_ID') == str(session['domain'])):
            matched.append(path.parent)
    if len(matched) > 1:
        raise ValueError('The session has multiple matching Gazebo launch records')
    if not matched:
        return None
    path = matched[0] / 'simulation.json'
    if not path.is_file():
        raise ValueError('The verified session has not written its A1 simulation manifest yet')
    return json.loads(path.read_text(encoding='utf-8'))
