"""B3 환경 YOLO의 평가 계약과 C1 재사용 launch 경계를 검증한다."""

from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

from evaluate_box_operating_points import image_counts, summarize  # noqa: E402


def test_b3_matching_counts_true_false_and_missing_boxes():
    """환경 검출 평가가 IoU·class를 함께 사용해 TP/FP/FN을 계산한다."""
    labels = [(0, (0.1, 0.1, 0.3, 0.3)), (1, (0.6, 0.6, 0.8, 0.8))]
    predictions = [
        (0, 0.95, (0.1, 0.1, 0.3, 0.3)),
        (0, 0.90, (0.6, 0.6, 0.8, 0.8)),
    ]
    counts = image_counts(labels, predictions, min_confidence=0.60, min_iou=0.5)
    assert counts[0, "tp"] == 1
    assert counts[0, "fp"] == 1
    assert counts[1, "fn"] == 1
    assert summarize(counts, (0, 1)) == {
        "tp": 1, "fp": 1, "fn": 1, "precision": 0.5, "recall": 0.5,
    }


def test_b3_launch_uses_environment_topics_without_changing_detector_contract():
    """role=b3는 같은 영상 검출기를 환경 관측 topic으로만 분리한다."""
    launch = (ROOT / "src/ax_perception/launch/c1_detection.launch.py").read_text(encoding="utf-8")
    assert "role == 'b3'" in launch
    assert "perception/detections" in launch and "environment/detections" in launch
    assert "perception/detection_health" in launch and "environment/detection_health" in launch


def test_b3_evaluation_rejects_missing_test_data_contract():
    """B3 평가 입력은 train/validation과 분리된 test 분할을 요구한다."""
    module = sys.modules["evaluate_box_operating_points"]
    with pytest.raises(ValueError, match="split"):
        module.images_for_split(ROOT, [], "test")

