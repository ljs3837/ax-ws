"""Generate rev3 simulation reception, object matching and camera development profiles."""

import argparse
import hashlib
from importlib.util import module_from_spec, spec_from_file_location
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

from generate_b3_regions import MAP_REVISION, ROOT, build


EXAMPLE_OBJECT = 'sample_fit_medium_01'
SECOND_OBJECT = 'sample_fit_medium_02'
NON_INTAKE_SAMPLE = 'sample_reject_wide_01'
CATALOG = ROOT / 'src/ax_fleet_manager/config/dev_live.json'


def _boxes(world):
    models = {model.get('name'): model for model in ET.parse(world).iter('model')}
    candidates = {EXAMPLE_OBJECT, NON_INTAKE_SAMPLE}
    dynamic = {name for name, model in models.items() if model.findtext('static', 'false').strip() == 'false'}
    if dynamic != candidates:
        raise ValueError('The stock cargo geometry must cover every dynamic object in the world')
    result = {}
    for name in (EXAMPLE_OBJECT, NON_INTAKE_SAMPLE):
        model = models[name]
        if model.findtext('static', 'true').strip() != 'false' or len(model.findall('link')) != 1:
            raise ValueError(f'Expected the dynamic single-link Gazebo sample {name}')
        link = model.find('link')
        collision = link.findall('collision')
        if len(collision) != 1 or link.find('pose') is not None or collision[0].find('pose') is not None:
            raise ValueError(f'Unmodeled pose offset in the Gazebo sample {name}')
        size = [float(value) for value in collision[0].findtext('geometry/box/size').split()]
        mass = float(link.findtext('inertial/mass'))
        if len(size) != 3 or min(size) <= 0 or mass <= 0:
            raise ValueError(f'Invalid Gazebo sample geometry {name}')
        result[name] = size, mass
    return result


def _camera(robot, directory, package_share, camera):
    source = spec_from_file_location('ax_simulation_sensor_profile',
                                     package_share / 'launch' / 'simulation_sensor_profile.py')
    module = module_from_spec(source)
    source.loader.exec_module(module)
    _, _, resolved_width, _, _ = module.sensor_profile(package_share)
    width = int(resolved_width)
    height = width * 3 // 4
    estimation = {
        'depth_min_m': .05, 'depth_max_m': 5., 'min_valid_points': 50, 'min_valid_fraction': .30,
        'inlier_distance_m': .005, 'ransac_iterations': 200, 'ransac_seed': 7,
        'min_inlier_fraction': .80, 'max_second_plane_fraction': .15,
        'min_component_fraction': .90, 'min_extent_m': .02, 'min_extent_ratio': .10,
        'extent_percentile': 0., 'axis_ambiguity_ratio': .05, 'max_incidence_deg': 75.,
    }
    return {f'/ax/{robot}/c2_surface': {'ros__parameters': {
        'use_sim_time': True, 'robot_id': robot, 'camera': camera,
        'camera_frame': f'{robot}/{camera}_optical_frame', 'detection_topic': 'perception/detections',
        'target_frame': 'map', 'time_source': 'sim', 'record_path': str(directory / f'{robot}-surface.jsonl'),
        'settings_source': 'rev3 Gazebo preview; C2 development estimator settings',
        'expected_width': width, 'expected_height': height, 'max_image_bytes': width * height * 4,
        'bundle_capacity': 8, 'part_capacity': 12, 'detection_capacity': 8, 'outcome_history': 32,
        'max_detections_per_array': 4, 'max_hypotheses_per_detection': 2, 'max_text_len': 256,
        'max_distortion_len': 8, 'diagnostic_rows_per_reason': 8, 'max_record_bytes': 64 * 1024 * 1024,
        'tf_pending_capacity': 8, 'max_age_s': .8, 'future_tolerance_s': .05,
        'assembly_wait_s': .6, 'detection_wait_s': .7, 'poll_period_s': .03,
        'state_period_s': 1., 'tf_wait_s': .5, 'tf_cache_s': 10.,
        'estimation': estimation, 'publish_surfaces': True,
    }}}


def generate(directory, robot, package_share=ROOT / 'src/ax_description', *, receipt_only=False,
             camera='arm_rgbd', additional_robots=(), sample_count=1, catalog_file=CATALOG):
    world = package_share / 'worlds/planned/ax_warehouse.world'
    regions = build(world)
    source = next(region for region in regions['regions'] if region['id'] == 'station_src')
    xmin, ymin, xmax, ymax = source['bounds']
    models = _boxes(world)
    size, mass = models[EXAMPLE_OBJECT]
    names = [EXAMPLE_OBJECT] if sample_count == 1 else [EXAMPLE_OBJECT, SECOND_OBJECT]
    registered = json.loads(catalog_file.read_text(encoding='utf-8'))['catalog']
    if registered['map_revision'] != MAP_REVISION or sample_count not in (1, 2):
        raise ValueError('Stock receipt samples require the registered rev3 locations')
    receipt_stations = ['station_src', 'station_src_b'][:sample_count]
    poses = [registered['locations'][station]['pose'] for station in receipt_stations]
    split = (poses[0]['x'] + poses[1]['x']) / 2 if sample_count == 2 else xmax
    zones = {}
    for station, point, (left, right) in zip(receipt_stations, poses, ((xmin, split), (split, xmax))):
        if not left + size[0] / 2 < point['x'] < right - size[0] / 2:
            raise ValueError(f'Registered pose for {station} does not fit its staged receipt zone')
        zones[station] = [[left, right], [ymin, ymax], [-.01, size[2] + .08]]
    common = {'simulation_only': True, 'world': 'ax_test', 'map_revision': MAP_REVISION}
    receipt = {**common, 'world_sha256': hashlib.sha256(world.read_bytes()).hexdigest(),
               'zones': zones,
               'destination_rules': dict(zip(receipt_stations, ('station_dst', 'station_dst_b'))),
               'objects': {name: {'entity': name, 'object_class': 'box_small', 'size_xyz_m': size}
                           for name in names},
               'staged_samples_map': {name: [point['x'], point['y'], point['yaw']]
                                      for name, point in zip(names, poses)}}
    directory.mkdir(parents=True)
    receipt_path = directory / 'receipt.yaml'
    receipt_path.write_text(yaml.safe_dump(receipt, allow_unicode=True, sort_keys=False), encoding='utf-8')
    print(f'gazebo_receipt_profile:={receipt_path}')
    if sample_count == 2:
        models[SECOND_OBJECT] = size, mass
    cargo_path = directory / 'cargo_geometry.json'
    cargo_path.write_text(json.dumps({name: dimensions for name, (dimensions, _) in models.items()},
                                    indent=2, allow_nan=False) + '\n', encoding='utf-8')
    print(f'sim_cargo_geometry_file:={cargo_path}')
    if receipt_only:
        return
    camera_path = directory / 'c2.yaml'
    camera_profiles = _camera(robot, directory, package_share, camera)
    for other in additional_robots:
        other_camera = 'arm_rgbd' if other in ('robot_1', 'robot_3') else 'front_rgbd'
        camera_profiles.update(_camera(other, directory, package_share, other_camera))
    camera_path.write_text(yaml.safe_dump(camera_profiles,
                                         allow_unicode=True, sort_keys=False), encoding='utf-8')
    print(f'c2_params_file:={camera_path}')
    print(f'c1_robot_id:={robot}')
    if camera != 'arm_rgbd' and not {'robot_1', 'robot_3'}.intersection(additional_robots):
        return
    tool = yaml.safe_load((ROOT / 'src/ax_description/config/epick.yaml').read_text(encoding='utf-8'))
    roof = tool['head_visual']
    cargo = yaml.safe_load((ROOT / 'src/ax_description/config/a1_validation.yaml').read_text(encoding='utf-8'))
    max_development_mass = max(cargo['mobility']['robot_2']['test_payloads_kg'])
    association_objects = {name: {'entity': name, 'class_id': 'box', 'size_xyz_m': dimensions}
                           for name, (dimensions, _) in models.items()}
    planning = {
        'mass_kg': mass, 'suction_suitable': True, 'flatness_definition': 'plane_rms_m',
        'allow_axis_ambiguous': True,
        'constraints': {'version': 1, 'contact_width_m': roof['width_m'], 'contact_depth_m': roof['depth_m'],
                        'max_mass_kg': max_development_mass, 'min_confidence': .60},
    }
    for name in names:
        association_objects[name]['draft_planning'] = planning.copy()
    association = directory / 'association.yaml'
    association.write_text(yaml.safe_dump({**common, 'objects': association_objects},
                                         allow_unicode=True, sort_keys=False), encoding='utf-8')
    print(f'gazebo_association_boxes:={association}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='New directory for the development profiles')
    parser.add_argument('--robot', choices=('robot_1', 'robot_2', 'robot_3', 'robot_4'), default='robot_1')
    parser.add_argument('--additional-robots', nargs='+',
                        choices=('robot_1', 'robot_2', 'robot_3', 'robot_4'), default=[])
    parser.add_argument('--camera', choices=('arm_rgbd', 'front_rgbd'))
    parser.add_argument('--description-share', type=Path, default=ROOT / 'src/ax_description')
    parser.add_argument('--receipt-only', action='store_true')
    parser.add_argument('--sample-count', type=int, choices=(1, 2), default=1)
    parser.add_argument('--catalog-file', type=Path, default=CATALOG)
    args = parser.parse_args()
    camera = args.camera or ('arm_rgbd' if args.robot in ('robot_1', 'robot_3') else 'front_rgbd')
    if camera == 'arm_rgbd' and args.robot in ('robot_2', 'robot_4'):
        parser.error('The stock transporter does not have an arm camera')
    robots = [args.robot, *args.additional_robots]
    if len(robots) != len(set(robots)):
        parser.error('C2 profiles need a unique list of camera robots')
    generate(args.output.resolve(), args.robot, args.description_share.resolve(), receipt_only=args.receipt_only,
             camera=camera, additional_robots=args.additional_robots,
             sample_count=args.sample_count, catalog_file=args.catalog_file)


if __name__ == '__main__':
    main()
