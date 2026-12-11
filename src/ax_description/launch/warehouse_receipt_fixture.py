"""Stage the stock sample in the marked intake zone of a private Gazebo world."""

from copy import deepcopy
import math


SAMPLE_NAME = 'sample_fit_medium_01'
SECOND_SAMPLE_NAME = 'sample_fit_medium_02'
ZONE_NAME = 'source_pickup_zone'


def numbers(element, path, count):
    fields = tuple(float(value) for value in element.findtext(path, '').split())
    if len(fields) != count or not all(math.isfinite(value) for value in fields):
        raise ValueError(f'Invalid stock warehouse geometry at {path}')
    return fields


def pose(element):
    value = element.find('pose')
    if value is None:
        return 0., 0., 0., 0.
    if value.attrib:
        raise ValueError('Staging requires parent-relative warehouse poses')
    x, y, z, roll, pitch, yaw = numbers(element, 'pose', 6)
    if abs(roll) > 1e-9 or abs(pitch) > 1e-9:
        raise ValueError('Staging requires upright warehouse poses')
    return x, y, z, yaw


def compose(parent, local):
    x, y, z, yaw = parent
    dx, dy, dz, heading = local
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * dx - s * dy, y + s * dx + c * dy, z + dz, yaw + heading


def dimensions(collision):
    geometry = collision.find('geometry')
    if geometry is None or [element.tag for element in geometry] != ['box']:
        raise ValueError('Staging requires box collision geometry in the stock world')
    size = numbers(geometry, 'box/size', 3)
    if min(size) <= 0:
        raise ValueError('Staging requires positive box dimensions')
    return size


def bounds(box_pose, size):
    x, y, z, yaw = box_pose
    length, width, height = size
    c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
    half = ((c * length + s * width) / 2, (s * length + c * width) / 2, height / 2)
    return tuple((value - extent, value + extent) for value, extent in zip((x, y, z), half))


def overlaps(first, second):
    return all(a < d and c < b for (a, b), (c, d) in zip(first, second))


def stage_stock_samples(tree, protected_points, targets=None):
    world = tree.find('world')
    if (world is None or world.get('name') != 'ax_test'
            or world.findall('include') or world.findall('frame')):
        raise ValueError('Staging requires the self-contained stock warehouse')
    models = world.findall('model')
    names = {model.get('name'): model for model in models}
    if len(names) != len(models) or None in names or ZONE_NAME not in names or SAMPLE_NAME not in names:
        raise ValueError('Missing unique stock receipt models')
    sample = names[SAMPLE_NAME]
    link = sample.findall('link')
    collisions = sample.findall('./link/collision')
    if (sample.findtext('static') != 'false' or len(link) != 1 or len(collisions) != 1
            or link[0].find('pose') is not None or collisions[0].find('pose') is not None):
        raise ValueError('Staging requires the stock dynamic single-box sample')
    size = dimensions(collisions[0])
    marker = names[ZONE_NAME]
    x, y, _, heading = pose(marker)
    targets = {SAMPLE_NAME: [x, y, heading]} if targets is None else targets
    if (not isinstance(targets, dict) or SAMPLE_NAME not in targets
            or not set(targets) <= {SAMPLE_NAME, SECOND_SAMPLE_NAME}
            or SECOND_SAMPLE_NAME in names):
        raise ValueError('Receipt staging requires the stock brown sample IDs')
    marker_visual = marker.find('./link/visual')
    marker_size = dimensions(marker_visual)
    marker_limits = bounds(pose(marker), marker_size)
    staged = {}
    staged_bounds = {}
    for name, value in targets.items():
        if (not isinstance(value, list) or len(value) != 3
                or any(type(item) not in (float, int) or not math.isfinite(item) for item in value)):
            raise ValueError(f'Invalid registered receipt pose for {name}')
        x, y, heading = value
        target = x, y, size[2] / 2 + .002, heading
        area = bounds(target, size)
        if any(lo < start or hi > end for (lo, hi), (start, end) in zip(area[:2], marker_limits[:2])):
            raise ValueError(f'{name} must fit inside the source floor marker')
        if any(math.hypot(x - px, y - py) <= 1.4 for px, py in protected_points):
            raise ValueError(f'{name} would be too close to a robot spawn or charging pad')
        if any(overlaps(area, other) for other in staged_bounds.values()):
            raise ValueError('Staged receipt boxes would overlap')
        staged[name] = target
        staged_bounds[name] = area
    for model in models:
        if model is sample:
            continue
        if any(model.findall(tag) for tag in ('model', 'include', 'frame', 'joint')):
            raise ValueError('Staging requires a flat stock warehouse')
        for item in model.findall('link'):
            for collision in item.findall('collision'):
                box_pose = compose(compose(pose(model), pose(item)), pose(collision))
                obstacle = bounds(box_pose, dimensions(collision))
                if any(overlaps(area, obstacle) for area in staged_bounds.values()):
                    raise ValueError(f'Staged box overlaps {model.get("name")}')
    for name, (x, y, z, yaw) in staged.items():
        target_model = sample
        if name != SAMPLE_NAME:
            target_model = deepcopy(sample)
            target_model.set('name', name)
            world.append(target_model)
        target_model.find('pose').text = f'{x:.9g} {y:.9g} {z:.9g} 0 0 {yaw:.9g}'
    return staged


def stage_stock_sample(tree, protected_points):
    return stage_stock_samples(tree, protected_points)[SAMPLE_NAME]
