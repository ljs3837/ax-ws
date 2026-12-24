#!/usr/bin/env python3
"""3ds Max에서 새로 내보낸 AX_1·AX_2·AX_Box OBJ를 저장소 좌표계로 가져온다.

- 축: 내보내기는 Y축이 위, 저장소는 Z축이 위다. (x, y, z) -> (x, -z, y)로 돌린다. 단위는 mm 그대로다.
- 면: 다각형을 삼각형으로 나눈다. 정점·UV·법선·재질·스무딩 값은 유지하고 중복 UV·법선만 합친다.
- 연동: 기존과 0.001 mm 이내인 정점은 기존 좌표값을 쓴다. 부품 이름이 같고 부품별 경계가 기존 원본과 허용 오차 안일 때만 저장한다. 관절·센서 좌표는
  이 원본 좌표를 기준으로 하므로, 경계가 달라졌다면 URDF 원점을 먼저 검토해야 한다.
- 분리: AX_1과 상자를 parts/에 나눈다. AX_2 분리는 update_ax2_parts.py가 맡는다.

사용: python3 tools/import_robot_cad.py <내보낸 폴더> [--dry-run]
이후: update_ax2_parts.py, generate_asset_v2.py, generate_physical_properties.py,
      generate_robot_specs.py, export_ax1_urdf.py, generate_parts_preview.py
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[1]
MESHES = ROOT / 'src/ax_description/meshes'
KINDS = ('v', 'vt', 'vn')
POLICY = ('Original assembled coordinates, orientation, scale and units preserved; '
          'no recentering. Source units assumed mm.')
COLUMN_COLORS = (
    '# AX support/column display colors; original AX_1.mtl is unchanged.\n'
    'newmtl ax_support_dark_gray\nKa 0.08 0.08 0.08\nKd 0.22 0.25 0.30\n'
    'Ks 0.12 0.12 0.12\nNs 24\nd 1\nillum 2\n\n'
    'newmtl ax_column_orange\nKa 0.08 0.08 0.08\nKd 1.0 0.45 0.05\n'
    'Ks 0.12 0.12 0.12\nNs 24\nd 1\nillum 2\n')


def digest(data):
    return hashlib.sha256(data).hexdigest()


# 표 세 개와 객체별 (면, 재질, 스무딩) 목록, 재질 라이브러리를 읽는다. 인덱스는 0부터로 푼다.
def read_obj(path):
    tables = {kind: [] for kind in KINDS}
    objects, libraries = {}, []
    current, material, smoothing = None, None, 'off'
    for line in path.read_text(encoding='utf-8').splitlines():
        words = line.split('#', 1)[0].split()
        if not words:
            continue
        key = words[0]
        if key in tables:
            tables[key].append(tuple(map(float, words[1:4])))
        elif key == 'mtllib':
            libraries += words[1:]
        elif key == 'o':
            current = objects.setdefault(words[1], [])
        elif key == 'g' and current is None:
            current = objects.setdefault(words[1], [])
        elif key == 'usemtl':
            material = words[1]
        elif key == 's':
            smoothing = words[1]
        elif key == 'f':
            face = []
            for token in words[1:]:
                fields = (token.split('/') + ['', ''])[:3]
                face.append(tuple(
                    None if not field else int(field) - 1 if int(field) > 0
                    else len(tables[kind]) + int(field) for kind, field in zip(KINDS, fields)))
            current.append((face, material, smoothing))
    return tables, objects, libraries


def cross2(a, b, c):
    return (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0])


# 다각형 하나를 귀 자르기로 나눈다. 정점을 새로 만들지 않고, 가능한 귀 중 가장 덜 뾰족한 것을 고른다.
def triangulate(points):
    count = len(points)
    if count == 3:
        return [(0, 1, 2)]
    following = np.roll(points, -1, axis=0)
    normal = np.cross(points, following).sum(0)  # Newell 법선
    length = np.linalg.norm(normal)
    if length < 1e-12:
        raise ValueError('Polygon has no area')
    normal = normal / length
    axis = np.eye(3)[np.argmin(np.abs(normal))]
    u = np.cross(axis, normal)
    u /= np.linalg.norm(u)
    flat = np.stack([points @ u, points @ np.cross(normal, u)], axis=1).tolist()

    def quality(a, b, c):
        sides = sum((p[0]-q[0])**2 + (p[1]-q[1])**2 for p, q in ((a, b), (b, c), (c, a)))
        return cross2(a, b, c) / sides if sides else 0.

    remaining, result = list(range(count)), []
    while len(remaining) > 3:
        best, best_quality = None, 1e-9
        size = len(remaining)
        for i in range(size):
            ids = remaining[i-1], remaining[i], remaining[(i+1) % size]
            a, b, c = (flat[j] for j in ids)
            value = quality(a, b, c)
            if value <= best_quality:
                continue
            if any(cross2(a, b, p) >= -1e-9 and cross2(b, c, p) >= -1e-9 and cross2(c, a, p) >= -1e-9
                   for p in (flat[j] for j in remaining if j not in ids) if p not in (a, b, c)):
                continue
            best, best_quality = i, value
        if best is None:
            raise ValueError('Polygon could not be triangulated')
        result.append((remaining[best-1], remaining[best], remaining[(best+1) % size]))
        del remaining[best]
    result.append(tuple(remaining))
    return result


# 정점 위치 비교용 키(mm, 소수 4자리).
def key(point):
    return tuple(round(float(x), 4) + 0. for x in point)


# 기존 정점과 사실상 같은 위치(0.001 mm 이내)면 기존 좌표값을 쓴다. 충돌 상자 방향은 원형 부품에서
# 반올림 차이에도 바뀌므로, 실제로 달라진 형상만 물리 생성값에 반영되게 한다.
def snap_to_current(tables, objects, old_tables, old_objects):
    for name, faces in objects.items():
        ids = sorted({corner[0] for face, _, _ in faces for corner in face})
        old = np.array(old_tables['v'])[sorted({corner[0] for face, _, _ in old_objects[name] for corner in face})]
        distance, nearest = cKDTree(old).query(np.array(tables['v'])[ids])
        for i, gap, j in zip(ids, distance, nearest):
            if gap <= .001:
                tables['v'][i] = tuple(old[j])
        print(f'{name}: {int((distance > .001).sum())} of {len(ids)} vertices differ from current CAD')


# 기존 CAD의 삼각형을 정점·스무딩별로 찾을 수 있게 모은다. 스무딩은 정점을 공유하는 옆면과 구분한다.
def reference_triangles(tables, objects):
    result = {}
    for name, faces in objects.items():
        table = result[name] = {}
        for face, _, smoothing in faces:
            keys = tuple(key(tables['v'][corner[0]]) for corner in face)
            for item in set(keys):
                table.setdefault((item, smoothing), set()).add(keys)
    return result


# 평면이 아닌 다각형은 나누는 방법에 따라 형상이 달라진다. 기존 CAD의 같은 정점 분할을 그대로 쓴다.
def follow_reference(points, smoothing, table):
    index = {key(point): i for i, point in enumerate(points)}
    triangles = {t for item in index for t in table.get((item, smoothing), ()) if all(k in index for k in t)}
    if len(index) != len(points) or len(triangles) != len(points) - 2:
        raise ValueError(f'Bent {len(points)}-gon has no matching triangles in current CAD: {points.tolist()}')
    return [tuple(index[k] for k in triangle) for triangle in sorted(triangles)]


def plane_distance(points):
    centered = points - points.mean(0)
    return np.linalg.svd(centered, full_matrices=False)[2][2] @ centered.T


# 축을 돌리고 삼각형으로 나눈 뒤, 평면 다각형의 면적이 보존됐는지 확인한다.
def convert(tables, objects, old_tables, old_objects):
    for kind in ('v', 'vn'):
        tables[kind] = [(x, -z + 0., y) for x, y, z in tables[kind]]
    for kind in ('vt', 'vn'):
        unique, remap = {}, []
        for value in tables[kind]:
            remap.append(unique.setdefault(value, len(unique)))
        tables[kind] = list(unique)
        slot = KINDS.index(kind)
        for faces in objects.values():
            for face, _, _ in faces:
                face[:] = [corner[:slot] + (None if corner[slot] is None else remap[corner[slot]],)
                           + corner[slot+1:] for corner in face]
    snap_to_current(tables, objects, old_tables, old_objects)
    reference = reference_triangles(old_tables, old_objects)
    vertices = np.array(tables['v'])
    for name, faces in objects.items():
        output, polygon_area, triangle_area, bent = [], 0., 0., 0
        for face, material, smoothing in faces:
            absolute = vertices[[corner[0] for corner in face]]
            if len(face) > 4 and np.abs(plane_distance(absolute)).max() > .05:
                bent += 1
                output += [([face[i] for i in ids], material, smoothing)
                           for ids in follow_reference(absolute, smoothing, reference[name])]
                continue
            points = absolute - absolute[0]
            polygon_area += np.linalg.norm(np.cross(points, np.roll(points, -1, axis=0)).sum(0)) / 2
            for ids in triangulate(points):
                a, b, c = points[list(ids)]
                triangle_area += np.linalg.norm(np.cross(b-a, c-a)) / 2
                output.append(([face[i] for i in ids], material, smoothing))
        if abs(polygon_area - triangle_area) > 1e-3 * polygon_area:
            raise ValueError(f'{name}: area changed {polygon_area} -> {triangle_area}')
        objects[name] = output
        if bent:
            print(f'{name}: {bent} bent polygons follow the current CAD triangulation')


def surface_area(tables, faces):
    points = np.array(tables['v'])[[[corner[0] for corner in face] for face, _, _ in faces]]
    return np.linalg.norm(np.cross(points[:, 1]-points[:, 0], points[:, 2]-points[:, 0]), axis=1).sum() / 2


def bounds(tables, faces):
    points = np.array(tables['v'])[sorted({corner[0] for face, _, _ in faces for corner in face})]
    return points.min(0), points.max(0)


# 객체 하나를 압축한 인덱스 표와 함께 OBJ 줄로 만든다. offsets는 앞서 쓴 표 길이다.
def object_lines(name, tables, faces, offsets=(0, 0, 0)):
    used = [sorted({corner[i] for face, _, _ in faces for corner in face if corner[i] is not None})
            for i in range(3)]
    maps = [{old: new + 1 + offset for new, old in enumerate(ids)} for ids, offset in zip(used, offsets)]
    lines = [kind + ' ' + ' '.join(f'{value:.4f}' for value in tables[kind][i])
             for kind, ids in zip(KINDS, used) for i in ids]
    lines += [f'o {name}', f'g {name}']
    state = None
    for face, material, smoothing in faces:
        if state != (material, smoothing):
            state = (material, smoothing)
            lines += [f'usemtl {material}', f's {smoothing}']
        lines.append('f ' + ' '.join('/'.join('' if index is None else str(maps[i][index])
                     for i, index in enumerate(corner)) for corner in face))
    return lines, [len(ids) for ids in used]


def write_part(path, name, tables, faces, library):
    lines, counts = object_lines(name, tables, faces)
    data = ('\n'.join(['# Generated by tools/import_robot_cad.py; assembled coordinates preserved.',
                       f'mtllib {library}'] + lines) + '\n').encode()
    path.write_bytes(data)
    return dict(file=path.name, vertices=counts[0], texture_coordinates=counts[1],
                normals=counts[2], faces=len(faces), sha256=digest(data))


# 받침 메시의 연결 성분 중 중앙 원통과 같은 중심의 링 3개를 회전 기둥으로, 나머지를 받침으로 나눈다.
def split_column(folder, tables, faces, source):
    positions = [tuple(round(x, 3) for x in point) for point in tables['v']]
    parent = {}

    def find(key):
        parent.setdefault(key, key)
        while parent[key] != key:
            parent[key] = parent[parent[key]]
            key = parent[key]
        return key

    for face, _, _ in faces:
        for corner in face[1:]:
            parent[find(positions[corner[0]])] = find(positions[face[0][0]])
    groups = {}
    for face in faces:
        groups.setdefault(find(positions[face[0][0][0]]), []).append(face)

    assigned, components, tube_length = {'support': [], 'column': []}, [], None
    column_count = 0
    for group in groups.values():
        lo, hi = bounds(tables, group)
        centered = np.allclose((lo + hi)[:2] / 2, [180, 185], atol=.01)
        width = (hi - lo)[0]
        tube = centered and abs(width - 200) < .01
        part = 'column' if tube or (centered and abs(width - 208) < .01) else 'support'
        if tube:
            tube_length = round(float(hi[2] - lo[2]) * .001, 7)
        column_count += part == 'column'
        assigned[part] += group
        components.append(dict(bounds_mm=[lo.tolist(), hi.tolist()], assignment=part))
    if column_count != 4 or tube_length is None:
        raise ValueError(f'Expected one central tube and three collars, found {column_count}')

    report = dict(source=source['file'], source_sha256=source['sha256'],
                  classification='Central cylindrical surface and 3 collars rotate; all other '
                                 'components remain fixed. Geometry-based assignment; '
                                 'mechanical confirmation required.',
                  tube_length_m=tube_length, components=components, outputs=[])
    entries = []
    for part, label, material in (('column', 'Arm_Turret_Column', 'ax_column_orange'),
                                  ('support', 'Arm_Turret_Support', 'ax_support_dark_gray')):
        name = label.lower()
        info = write_part(folder / (name + '.obj'), name, tables,
                          [(face, material, smooth) for face, _, smooth in assigned[part]],
                          'ax_column_colors.mtl')
        report['outputs'].append(dict(part=part, **info))
        entries.append(dict(source_object=label, **info))
    (folder / 'ax_column_colors.mtl').write_bytes(COLUMN_COLORS.encode())
    (folder / 'column_split_manifest.json').write_bytes((json.dumps(report, indent=2) + '\n').encode())
    return entries


def split_parts(name, folder, tables, objects, source_bytes, material_bytes):
    library = name + '.mtl'
    parts = []
    for obj, faces in objects.items():
        filename = obj.lower().replace('ax1_', 'ax_', 1) + '.obj'
        parts.append(dict(source_object=obj, **write_part(folder / filename, obj, tables, faces, library)))
    if name == 'AX_1':
        mount = next(part for part in parts if part['source_object'] == 'Arm_Base_Mount')
        parts += split_column(folder, tables, objects['Arm_Base_Mount'], mount)
    (folder / library).write_bytes(material_bytes)
    manifest = dict(source=f'../../{name}.obj', source_sha256=digest(source_bytes),
                    coordinate_policy=POLICY, material_libraries={library: digest(material_bytes)},
                    excluded_objects=[], parts=parts)
    (folder / 'manifest.json').write_bytes((json.dumps(manifest, indent=2) + '\n').encode())


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('source', type=Path, help='AX_1·AX_2·AX_Box의 OBJ/MTL이 있는 폴더')
    parser.add_argument('--tolerance-mm', type=float, default=.01, help='로봇 부품 경계 허용 오차')
    parser.add_argument('--dry-run', action='store_true', help='비교만 하고 저장하지 않는다')
    args = parser.parse_args()

    ready, problems = [], []
    for name in ('AX_1', 'AX_2', 'AX_Box'):
        tables, objects, libraries = read_obj(args.source / (name + '.obj'))
        if libraries != [name + '.mtl']:
            raise SystemExit(f'{name}: unexpected material library {libraries}')
        materials = (args.source / (name + '.mtl')).read_bytes()
        declared = {line.split()[1] for line in materials.decode('utf-8').splitlines()
                    if line.startswith('newmtl ')}
        missing = {material for faces in objects.values() for _, material, _ in faces} - declared
        if missing:
            raise SystemExit(f'{name}: undeclared materials {missing}')
        old_tables, old_objects, _ = read_obj(MESHES / (name + '.obj'))
        if set(objects) != set(old_objects):
            raise SystemExit(f'{name}: part names changed {set(objects) ^ set(old_objects)}')
        convert(tables, objects, old_tables, old_objects)
        for obj, faces in objects.items():
            area = 100 * (surface_area(tables, faces) / surface_area(old_tables, old_objects[obj]) - 1)
            shift = float(np.abs(np.array(bounds(tables, faces))
                                 - np.array(bounds(old_tables, old_objects[obj]))).max())
            print(f'{name:7}{obj:24}faces {len(old_objects[obj]):6} -> {len(faces):6}  bounds {shift:.4f} mm  area {area:+.4f}%')
            # 상자는 로봇 관절에 연결되지 않은 독립 물체라 위치 차이를 기록만 한다.
            if shift > args.tolerance_mm and name != 'AX_Box':
                problems.append(f'{obj} {shift:.4f} mm')
        # 저장소의 기존 객체 순서를 유지해 이후 비교를 쉽게 한다.
        ready.append((name, tables, {obj: objects[obj] for obj in old_objects}, materials))
    if problems:
        raise SystemExit('Bounds differ from current CAD; review URDF origins first: ' + ', '.join(problems))
    if args.dry_run:
        return

    for name, tables, objects, materials in ready:
        lines, offsets = [
            f'# {name}: 3ds Max 내보내기를 tools/import_robot_cad.py로 변환한 원본. 단위 mm, +Z 위.',
            '# 조립 좌표를 유지한다. 부품별 메시는 parts/에 있으며 관절·질량·충돌은 URDF/Xacro에서 정의한다.',
            f'mtllib {name}.mtl'], [0, 0, 0]
        for obj, faces in objects.items():
            part, counts = object_lines(obj, tables, faces, offsets)
            lines += part
            offsets = [a + b for a, b in zip(offsets, counts)]
        data = ('\n'.join(lines) + '\n').encode('utf-8')
        (MESHES / (name + '.obj')).write_bytes(data)
        (MESHES / (name + '.mtl')).write_bytes(materials)
        if name != 'AX_2':
            split_parts(name, MESHES / 'parts' / ('boxes' if name == 'AX_Box' else name),
                        tables, objects, data, materials)
    print('Imported. Run update_ax2_parts.py and the generators listed in --help next.')


if __name__ == '__main__':
    main()
