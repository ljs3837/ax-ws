"""Score labeled B2 localization logs with the same numeric evaluator used at runtime."""

import argparse
from collections import Counter, defaultdict
import hashlib
import json
import math
from pathlib import Path
from time import perf_counter_ns

from ax_travel_time_ml.diagnostic_forest import DiagnosticForest

from train_b2_diagnostic_forest import FEATURES, diagnostic_features


def labeled_runs(manifest):
    data = json.loads(manifest.read_text(encoding='utf-8'))
    if not isinstance(data, list) or not data:
        raise ValueError('Expected a list of independently labeled diagnostic windows')
    ranges = defaultdict(list)
    sources = {}
    for row in data:
        path = (manifest.parent / row['log']).resolve()
        session = row['session']
        start, end, label = row['start_s'], row['end_s'], row['label']
        if (not isinstance(session, str) or not session or label not in ('normal', 'anomaly')
                or any(type(value) not in (float, int) or not math.isfinite(value) for value in (start, end))
                or not 0 <= start < end):
            raise ValueError('Invalid diagnostic window')
        if sources.setdefault(session, path) != path:
            raise ValueError('Use a single diagnostic log per evaluation session')
        ranges[(path, session)].append((start, end, label))
    for windows in ranges.values():
        windows.sort()
        if any(first[1] > second[0] for first, second in zip(windows, windows[1:])):
            raise ValueError('Labeled diagnostic windows must be disjoint')
    return ranges


def collect(path, session, windows, model, map_id):
    rows = [[] for _ in windows]
    latency = []
    robot_id = model.artifact.get('robot_id', '')
    with path.open(encoding='utf-8') as stream:
        for line in stream:
            row = json.loads(line)
            now = row.get('sim')
            if (row.get('kind') != 'tick' or row.get('session') != session or row.get('map_id') != map_id
                    or type(now) not in (float, int) or not math.isfinite(now)
                    or (robot_id and row.get('robot_id') != robot_id)):
                continue
            for index, (start, end, _) in enumerate(windows):
                if start <= now < end:
                    features = diagnostic_features(row, map_id, robot_id)
                    score = None
                    if features is not None:
                        before = perf_counter_ns()
                        score = model.score(features)
                        latency.append((perf_counter_ns() - before) / 1e6)
                    rows[index].append((now, score))
                    break
    return rows, latency


def report(runs, model, thresholds):
    trained = model.artifact.get('training_sessions')
    map_id = model.artifact.get('map_id')
    if (not isinstance(trained, list) or not trained or not all(isinstance(value, str) and value for value in trained)
            or not isinstance(map_id, str) or not map_id):
        raise ValueError('Use a B2 model with recorded map and training sessions')
    if set(trained).intersection(session for _, session in runs):
        raise ValueError('Evaluation sessions overlap training sessions')
    windows = []
    timing = []
    for (path, session), ranges in runs.items():
        rows, latency = collect(path, session, ranges, model, map_id)
        windows.extend((window, samples) for window, samples in zip(ranges, rows))
        timing.extend(latency)
    labels = {label for (_, _, label), rows in windows if rows}
    if labels != {'normal', 'anomaly'}:
        raise ValueError('Normal and anomaly windows must both contain recorded observations')
    points = []
    for threshold in thresholds:
        samples, episodes = Counter(), Counter()
        delays = []
        for (start, _, label), rows in windows:
            scored = [(stamp, score) for stamp, score in rows if score is not None]
            samples[f'{label}_unscored'] += len(rows) - len(scored)
            if not scored:
                episodes[f'{label}_unscored'] += 1
                continue
            flagged = [stamp for stamp, score in scored if score >= threshold]
            samples[f'{label}_flagged'] += len(flagged)
            samples[f'{label}_clear'] += len(scored) - len(flagged)
            episodes[f'{label}_flagged' if flagged else f'{label}_clear'] += 1
            if label == 'anomaly' and flagged:
                delays.append(min(flagged) - start)
        anomaly_scored = samples['anomaly_flagged'] + samples['anomaly_clear']
        normal_scored = samples['normal_flagged'] + samples['normal_clear']
        points.append({'threshold': threshold, 'samples': dict(samples), 'windows': dict(episodes),
                       'detection_rate': samples['anomaly_flagged'] / anomaly_scored if anomaly_scored else None,
                       'false_alarm_rate': samples['normal_flagged'] / normal_scored if normal_scored else None,
                       'first_detection_delay_s': delays})
    timing.sort()
    return {'map_id': map_id, 'robot_id': model.artifact.get('robot_id', ''), 'score_count': len(timing),
            'score_p95_ms': timing[math.ceil(.95 * len(timing)) - 1] if timing else None,
            'operating_points': points}


def sha256(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model', type=Path)
    parser.add_argument('manifest', type=Path)
    parser.add_argument('--threshold', type=float, action='append', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not all(0. < value <= 1. for value in args.threshold):
        parser.error('Thresholds must be inside (0, 1]')
    model = DiagnosticForest(args.model, 'b2-isolation-forest-v1', FEATURES)
    runs = labeled_runs(args.manifest)
    result = report(runs, model, sorted(set(args.threshold)))
    result.update(model_sha256=sha256(args.model), manifest_sha256=sha256(args.manifest),
                  logs=[{'path': str(path), 'sha256': sha256(path)}
                        for path in sorted({path for path, _ in runs})])
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')


if __name__ == '__main__':
    main()
