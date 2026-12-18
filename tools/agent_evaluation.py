"""E4 Agent 모드·shadow 결과를 실행하지 않고 집계하는 오프라인 하네스."""

from __future__ import annotations

from collections import Counter, defaultdict
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Iterable, Mapping


MODES = frozenset(("OFF", "ADVISORY", "ASSISTED"))
DECISIONS = frozenset(("ACCEPTED", "REJECTED", "RECORDED_ONLY", "FALLBACK", "NO_ACTION"))


@dataclass(frozen=True)
class AgentEvaluation:
    """한 실행·제안 기록의 안전한 오프라인 표현."""

    mode: str
    decision: str
    latency_s: float
    safety_stop: bool
    human_intervention: bool
    quality_pass: bool | None


def _bool(value: Any, field: str) -> bool:
    """JSON의 0·1을 bool로 오인하지 않도록 실제 bool만 허용한다."""
    if type(value) is not bool:
        raise ValueError(f"{field} must be a boolean")
    return value


def parse_record(value: Mapping[str, Any]) -> AgentEvaluation:
    """하네스 입력 한 건을 검증한다. 입력은 상태 원장이나 실행 채널에 쓰지 않는다."""
    if not isinstance(value, Mapping):
        raise ValueError("evaluation record must be an object")
    mode, decision = value.get("mode"), value.get("decision")
    if mode not in MODES:
        raise ValueError("mode must be OFF, ADVISORY, or ASSISTED")
    if decision not in DECISIONS:
        raise ValueError("unsupported decision")
    latency_s = value.get("latency_s", 0.0)
    if type(latency_s) not in (int, float) or isinstance(latency_s, bool):
        raise ValueError("latency_s must be a finite non-negative number")
    latency_s = float(latency_s)
    if not math.isfinite(latency_s) or latency_s < 0.0:
        raise ValueError("latency_s must be a finite non-negative number")
    quality = value.get("quality_pass")
    if quality is not None:
        quality = _bool(quality, "quality_pass")
    return AgentEvaluation(mode, decision, latency_s,
                           _bool(value.get("safety_stop", False), "safety_stop"),
                           _bool(value.get("human_intervention", False), "human_intervention"),
                           quality)


def _p95(values: list[float]) -> float | None:
    """작은 표본에서도 보수적인 nearest-rank p95를 계산한다."""
    if not values:
        return None
    ordered = sorted(values)
    index = max(0, math.ceil(len(ordered) * 0.95) - 1)
    return ordered[index]


def _summary(records: list[AgentEvaluation]) -> dict[str, Any]:
    """모드 하나의 결정·안전·개입·지연 지표를 계산한다."""
    decisions = Counter(item.decision for item in records)
    latencies = [item.latency_s for item in records]
    quality = [item.quality_pass for item in records if item.quality_pass is not None]
    count = len(records)
    return {
        "records": count,
        "decisions": dict(sorted(decisions.items())),
        "acceptance_rate": decisions["ACCEPTED"] / count if count else None,
        "quality_rate": sum(quality) / len(quality) if quality else None,
        "safety_stop_count": sum(item.safety_stop for item in records),
        "human_intervention_count": sum(item.human_intervention for item in records),
        "latency_mean_s": sum(latencies) / count if count else None,
        "latency_p95_s": _p95(latencies),
    }


def evaluate(records: Iterable[Mapping[str, Any] | AgentEvaluation]) -> dict[str, Any]:
    """OFF/ADVISORY/ASSISTED를 같은 지표로 비교할 수 있는 보고서를 만든다."""
    parsed = [item if isinstance(item, AgentEvaluation) else parse_record(item) for item in records]
    grouped: dict[str, list[AgentEvaluation]] = defaultdict(list)
    for item in parsed:
        grouped[item.mode].append(item)
    return {
        "schema_version": 1,
        "records": len(parsed),
        "modes": {mode: _summary(grouped.get(mode, [])) for mode in sorted(MODES)},
        "safety_boundary": {
            "execution_requested": False,
            "shadow_results_are_observations": True,
        },
    }


def load_jsonl(path: Path) -> list[dict[str, Any]]:
    """JSONL을 읽고 행 번호를 포함한 입력 오류를 반환한다."""
    records = []
    for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        if not line.strip():
            continue
        try:
            value = json.loads(line)
        except json.JSONDecodeError as error:
            raise ValueError(f"line {number}: invalid JSON") from error
        if not isinstance(value, dict):
            raise ValueError(f"line {number}: record must be an object")
        records.append(value)
    return records

