#!/usr/bin/env python3
"""Measure C1 box detection at the thresholds used in the robot launch."""

import argparse
from collections import Counter
import hashlib
import json
import math
import os
from pathlib import Path
import statistics
from time import perf_counter_ns

import yaml


IMAGE_SUFFIXES = {'.jpg', '.jpeg', '.png', '.bmp', '.webp'}


def images_for_split(root, entries, name):
    entries = [entries] if isinstance(entries, str) else entries
    if not isinstance(entries, list) or not entries:
        raise ValueError(f'Specify the {name} split in the dataset YAML')
    images = set()
    for entry in entries:
        directory = (root / entry).resolve(strict=True)
        if not directory.is_dir() or not directory.is_relative_to(root / 'images'):
            raise ValueError(f'{name} split entries must be directories inside the dataset images folder')
        for path in directory.rglob('*'):
            if path.is_file() and path.suffix.lower() in IMAGE_SUFFIXES:
                resolved = path.resolve(strict=True)
                if not resolved.is_relative_to(root / 'images'):
                    raise ValueError(f'{name} image resolves outside the dataset images folder')
                images.add(resolved)
    if not images:
        raise ValueError(f'The {name} split has no images')
    return images


def file_digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').digest()


def split_images(dataset_yaml):
    data = yaml.safe_load(dataset_yaml.read_text(encoding='utf-8'))
    root = (dataset_yaml.parent / data.get('path', '')).resolve()
    images = images_for_split(root, data.get('test'), 'test')
    earlier = images_for_split(root, data.get('train'), 'train') | images_for_split(root, data.get('val'), 'val')
    if images & earlier:
        raise ValueError('Test image paths overlap training or validation')
    test_digests = {path: file_digest(path) for path in images}
    seen = set(test_digests.values())
    if any(file_digest(path) in seen for path in earlier):
        raise ValueError('Test image contents overlap training or validation')
    names = data['names']
    names = dict(enumerate(names)) if isinstance(names, list) else {int(k): v for k, v in names.items()}
    return root, sorted(images), names, test_digests


def annotations(path, names):
    rows = []
    # Require even negative frames to have an explicit empty label file.
    for line in path.read_text(encoding='utf-8').splitlines():
        if not line.strip():
            continue
        category, *coordinates = line.split()
        category = int(category)
        if category not in names or len(coordinates) != 4:
            raise ValueError(f'Malformed YOLO label {path}')
        x, y, w, h = (float(value) for value in coordinates)
        if not (0 <= x <= 1 and 0 <= y <= 1 and 0 < w <= 1 and 0 < h <= 1):
            raise ValueError(f'Invalid normalized YOLO box {path}')
        rows.append((category, (x - w / 2, y - h / 2, x + w / 2, y + h / 2)))
    return rows


def intersection_over_union(first, second):
    x0, y0, x1, y1 = first
    a0, b0, a1, b1 = second
    overlap = max(0., min(x1, a1) - max(x0, a0)) * max(0., min(y1, b1) - max(y0, b0))
    union = (x1 - x0) * (y1 - y0) + (a1 - a0) * (b1 - b0) - overlap
    return overlap / union if union > 0 else 0.


def image_counts(labels, predictions, min_confidence, min_iou):
    remaining = set(range(len(labels)))
    counts = Counter()
    for category, score, box in predictions:
        if score < min_confidence:
            break
        candidates = [(intersection_over_union(box, labels[index][1]), -index)
                      for index in remaining if labels[index][0] == category]
        overlap, index = max(candidates, default=(0., 0))
        if overlap >= min_iou:
            remaining.remove(-index)
            counts[category, 'tp'] += 1
        else:
            counts[category, 'fp'] += 1
    counts.update((labels[index][0], 'fn') for index in remaining)
    return counts


def summarize(counts, categories):
    tp, fp, fn = (sum(counts[category, key] for category in categories) for key in ('tp', 'fp', 'fn'))
    return dict(tp=tp, fp=fp, fn=fn, precision=tp / (tp + fp) if tp + fp else None,
                recall=tp / (tp + fn) if tp + fn else None)


def evaluate(dataset, weights, thresholds, min_iou, imgsz, device, threads):
    import cv2
    import torch
    from ultralytics import YOLO, settings

    settings.update({key: False for key in ('sync', 'clearml', 'comet', 'dvc', 'mlflow', 'raytune',
                                            'tensorboard', 'wandb')})
    torch.set_num_threads(threads)
    root, images, names, test_digests = split_images(dataset)
    model = YOLO(str(weights))
    options = dict(imgsz=imgsz, conf=min(thresholds), device=device, verbose=False)
    totals, negative_hits = {point: Counter() for point in thresholds}, Counter()
    timings = []
    negative_images = 0
    dataset_digest = hashlib.sha256(dataset.read_bytes())
    for image in images:
        relative = image.relative_to(root / 'images')
        label_file = (root / 'labels' / relative).with_suffix('.txt')
        labels = annotations(label_file, names)
        dataset_digest.update(str(relative).encode() + b'\0')
        dataset_digest.update(test_digests[image])
        dataset_digest.update(file_digest(label_file))
        pixels = cv2.imread(str(image))
        if pixels is None:
            raise ValueError(f'Unable to read evaluation image {image}')
        if not timings:
            model.predict(source=pixels, **options)
        start = perf_counter_ns()
        result = model.predict(source=pixels, **options)[0]
        if {int(key): value for key, value in result.names.items()} != names:
            raise ValueError('Dataset and detector class identities differ')
        boxes = result.boxes.cpu()
        predictions = sorted(((int(category), float(score), tuple(box))
                              for category, score, box in zip(boxes.cls.tolist(), boxes.conf.tolist(),
                                                              boxes.xyxyn.tolist())),
                             key=lambda row: row[1], reverse=True)
        timings.append((perf_counter_ns() - start) / 1e6)
        negative_images += not labels
        for threshold in thresholds:
            counts = image_counts(labels, predictions, threshold, min_iou)
            totals[threshold].update(counts)
            if not labels and any(counts[category, 'fp'] for category in names):
                negative_hits[threshold] += 1
    return {
        'split': 'test', 'images': len(images), 'negative_images': negative_images,
        'dataset_sha256': dataset_digest.hexdigest(), 'weights_sha256': file_digest(weights).hex(),
        'imgsz': imgsz, 'device': device, 'matching_iou': min_iou,
        'prediction_ms_mean': statistics.fmean(timings),
        'prediction_ms_p95': sorted(timings)[math.ceil(.95 * len(timings)) - 1],
        'operating_points': [dict(confidence=threshold, **summarize(totals[threshold], names),
                                  negative_frames_with_detections=negative_hits[threshold],
                                  per_class={name: summarize(totals[threshold], (category,))
                                             for category, name in names.items()})
                             for threshold in thresholds],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset', type=Path)
    parser.add_argument('weights', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--confidence', type=float, nargs='+', default=[.25, .60])
    parser.add_argument('--iou', type=float, default=.5)
    parser.add_argument('--imgsz', type=int, default=320)
    parser.add_argument('--device', default='cpu')
    parser.add_argument('--threads', type=int, default=2)
    args = parser.parse_args()
    if (not 0 < args.iou <= 1 or any(not 0 < value <= 1 for value in args.confidence)
            or args.imgsz < 32 or args.threads < 1 or args.output.exists()):
        parser.error('Choose positive sizes, thresholds in (0, 1] and a new output file')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    os.environ.setdefault('YOLO_CONFIG_DIR', str(args.output.parent.resolve() / '.config'))
    report = evaluate(args.dataset.resolve(strict=True), args.weights.resolve(strict=True),
                      sorted(set(args.confidence)), args.iou, args.imgsz, args.device, args.threads)
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(report, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write('\n')


if __name__ == '__main__':
    main()
