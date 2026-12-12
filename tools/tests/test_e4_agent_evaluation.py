"""E4 평가 하네스의 입력 경계와 모드별 지표를 검증한다."""

import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

from agent_evaluation import evaluate, load_jsonl, parse_record  # noqa: E402


def test_e4_reports_all_modes_without_treating_missing_modes_as_zero_quality():
    """관측되지 않은 모드는 0이 아니라 미관측(None)으로 남긴다."""
    report = evaluate([
        {"mode": "OFF", "decision": "NO_ACTION", "latency_s": 0.2},
        {"mode": "ADVISORY", "decision": "RECORDED_ONLY", "latency_s": 0.4,
         "quality_pass": True, "human_intervention": False},
        {"mode": "ADVISORY", "decision": "REJECTED", "latency_s": 0.8,
         "quality_pass": False, "safety_stop": True},
    ])
    assert report["records"] == 3
    assert report["modes"]["ASSISTED"]["records"] == 0
    assert report["modes"]["ASSISTED"]["quality_rate"] is None
    assert report["modes"]["ADVISORY"]["quality_rate"] == 0.5
    assert report["modes"]["ADVISORY"]["safety_stop_count"] == 1
    assert report["safety_boundary"]["execution_requested"] is False


def test_e4_rejects_unsafe_or_ambiguous_input_types():
    """bool·지연·결정 입력의 모호한 형식을 보수적으로 거절한다."""
    with pytest.raises(ValueError, match="safety_stop must be a boolean"):
        parse_record({"mode": "OFF", "decision": "NO_ACTION", "safety_stop": 0})
    with pytest.raises(ValueError, match="finite non-negative"):
        parse_record({"mode": "OFF", "decision": "NO_ACTION", "latency_s": -1})
    with pytest.raises(ValueError, match="unsupported decision"):
        parse_record({"mode": "OFF", "decision": "EXECUTE"})


def test_e4_jsonl_loader_and_report_are_reproducible(tmp_path):
    """JSONL 입력 순서와 동일한 데이터로 같은 보고서를 만든다."""
    source = tmp_path / "records.jsonl"
    source.write_text(json.dumps({"mode": "ASSISTED", "decision": "ACCEPTED",
                                  "latency_s": 1.0, "quality_pass": True}) + "\n",
                      encoding="utf-8")
    records = load_jsonl(source)
    assert evaluate(records) == evaluate(records)
    assert evaluate(records)["modes"]["ASSISTED"]["latency_p95_s"] == 1.0

