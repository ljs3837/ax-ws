"""Fit a diagnostic-only B2 Isolation Forest from existing localization records."""

import argparse
import json
import math
from pathlib import Path
import re


FEATURES = ('position_std_m', 'yaw_std_rad', 'amcl_age_s')


def diagnostic_features(row, map_id, robot_id=''):
    if (row.get('kind') != 'tick' or row.get('valid') is not True
            or row.get('clock_valid') is not True or row.get('map_id') != map_id
            or (robot_id and row.get('robot_id') != robot_id)):
        return None
    values = [row.get(key) for key in ('position_std_m', 'yaw_std_rad', 'sim', 'amcl_stamp')]
    if any(type(value) not in (float, int) or not math.isfinite(value) for value in values):
        return None
    pos_std, yaw_std, now, observation = values
    if min(pos_std, yaw_std) < 0 or not 0 < observation <= now:
        return None
    return pos_std, yaw_std, now - observation


def training_samples(paths, map_id, limit, robot_id=''):
    records = []
    seen = set()
    sessions = set()
    for path in paths:
        with path.open(encoding='utf-8') as stream:
            for line in stream:
                row = json.loads(line)
                session = row.get('session')
                if (not isinstance(session, str) or not session or row.get('state') != 'OK'
                        or row.get('tf_chain_ok') is not True or row.get('reinit_active') is True):
                    continue
                features = diagnostic_features(row, map_id, robot_id)
                ident = session, row.get('amcl_stamp')
                if features is None or ident in seen:
                    continue
                seen.add(ident)
                sessions.add(session)
                records.append(features)
                if len(records) >= limit:
                    return records, sorted(sessions)
    return records, sorted(sessions)


def samples(paths, map_id, limit):
    return training_samples(paths, map_id, limit)[0]


def fit_forest(records, schema, features, **metadata):
    from sklearn.ensemble import IsolationForest

    if len(records) < 64:
        raise ValueError('At least 64 distinct reviewed diagnostic observations are required')
    model = IsolationForest(n_estimators=32, max_samples=min(len(records), 128),
                            random_state=42, n_jobs=1).fit(records)
    trees = []
    for estimator, feature_map in zip(model.estimators_, model.estimators_features_):
        tree = estimator.tree_
        trees.append([
            [int(left), int(right), int(feature_map[feature]) if feature >= 0 else -1,
             float(threshold), int(count)]
            for left, right, feature, threshold, count in
            zip(tree.children_left, tree.children_right, tree.feature, tree.threshold, tree.n_node_samples)
        ])
    return {'schema': schema, 'diagnostic_only': True, 'features': list(features),
            'training_rows': len(records), 'max_samples': int(model.max_samples_), 'trees': trees, **metadata}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('records', type=Path, nargs='+')
    parser.add_argument('--map-id', required=True)
    parser.add_argument('--robot-id', default='', help='Fit to logs of one robot')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--limit', type=int, default=50_000)
    args = parser.parse_args()
    if not re.fullmatch(r'[a-f0-9]{16}', args.map_id) or args.limit < 64:
        parser.error('Supply the B2 map ID and a sample cap of at least 64')
    if args.robot_id and not re.fullmatch(r'robot_[1-9][0-9]*', args.robot_id):
        parser.error('Expected robot_id such as robot_1')
    records, sessions = training_samples(args.records, args.map_id, args.limit, args.robot_id)
    artifact = fit_forest(records, 'b2-isolation-forest-v1', FEATURES,
                          map_id=args.map_id, robot_id=args.robot_id, training_sessions=sessions)
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(artifact, stream, separators=(',', ':'), allow_nan=False)
        stream.write('\n')


if __name__ == '__main__':
    main()
