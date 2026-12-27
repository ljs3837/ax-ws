"""Resolve the Gazebo sensor settings shared by A1 and team camera clients."""

import math
import os

import yaml


def sensor_profile(package_share, environment=None):
    env = os.environ if environment is None else environment
    name = env.get('AX_SIM_LOW_LOAD_PROFILE', 'false').lower()
    profiles = {'true': 'low_load_profile.yaml', 'standby': 'rtf1_standby_profile.yaml',
                'handling': 'handling_profile.yaml'}
    if name == 'false':
        profile = {}
    elif name in profiles:
        profile = yaml.safe_load((package_share / 'config' / profiles[name]).read_text(encoding='utf-8'))
    else:
        raise ValueError('AX_SIM_LOW_LOAD_PROFILE must be false, true, handling or standby')

    lazy = 'true' if profile else env.get('AX_SIM_LAZY_CAMERAS', 'false').lower()
    if lazy not in ('true', 'false'):
        raise ValueError('AX_SIM_LAZY_CAMERAS must be true or false')
    width = str(profile.get('camera_width', env.get('AX_SIM_CAMERA_WIDTH', '640')))
    if width not in ('320', '640'):
        raise ValueError('AX_SIM_CAMERA_WIDTH must be 320 or 640')
    rate = float(profile.get('camera_rate_hz', env.get('AX_SIM_CAMERA_RATE_HZ', '15')))
    lidar = float(profile.get('lidar_rate_hz', env.get('AX_SIM_LIDAR_RATE_HZ', '10')))
    if not math.isfinite(rate) or rate <= 0:
        raise ValueError('AX_SIM_CAMERA_RATE_HZ must be finite and positive')
    if not math.isfinite(lidar) or lidar <= 0:
        raise ValueError('AX_SIM_LIDAR_RATE_HZ must be finite and positive')
    return profile, lazy, width, rate, lidar
