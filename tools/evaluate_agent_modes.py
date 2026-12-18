#!/usr/bin/env python3
"""E4 OFF/ADVISORY/ASSISTED 및 shadow 기록을 JSON으로 평가한다."""

import argparse
import json
from pathlib import Path
import sys

from agent_evaluation import evaluate, load_jsonl


def main() -> int:
    """입력과 출력 파일만 다루고 ROS 실행·모드 변경은 수행하지 않는다."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("records", type=Path, help="Agent 평가 JSONL")
    parser.add_argument("output", type=Path, help="새로 생성할 JSON 보고서")
    args = parser.parse_args()
    if args.output.exists():
        parser.error(f"output already exists: {args.output}")
    try:
        report = evaluate(load_jsonl(args.records.resolve(strict=True)))
    except (OSError, ValueError) as error:
        print(f"[e4] {error}", file=sys.stderr)
        return 2
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

