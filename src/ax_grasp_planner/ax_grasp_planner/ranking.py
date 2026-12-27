"""
C3 규칙 검사를 통과한 후보의 선택 보조 점수를 계산한다.

채택된 feature·XGBoost 버전·실측 출처가 맞는 모델만 읽고, 이 점수는 후보
안전·도달·충돌 판정을 대체하지 않는다.
"""

import json
import math
from pathlib import Path

FEATURES = (
    'width_m',
    'depth_m',
    'mass_kg',
    'confidence',
    'flatness_error_m',
    'center_offset_m',
    'approach_m',
    'retreat_m',
    'rule_score',
)


def feature_vector(surface, candidate):
    """표면과 후보를 채택된 C3 feature 순서의 숫자 벡터로 변환한다."""
    return (
        surface.width_m,
        surface.depth_m,
        surface.mass_kg,
        surface.confidence,
        surface.flatness_error_m,
        math.dist(surface.center, candidate.target.position),
        math.dist(candidate.approach.position, candidate.target.position),
        math.dist(candidate.retreat.position, candidate.target.position),
        candidate.rule_score,
    )


class CandidateRanker:
    """검증된 C3 ranking artifact로 후보별 성공 확률을 계산한다."""

    def __init__(self, directory):
        import numpy as np
        from xgboost import XGBClassifier, __version__

        directory = Path(directory)
        data = json.loads((directory / 'meta.json').read_text(encoding='utf-8'))
        version = data.get('xgboost_version')
        if (
            data.get('schema') != 'c3-ranking-v1'
            or data.get('features') != list(FEATURES)
            or data.get('origin') != 'live_verified'
            or data.get('adopted') is not True
            or not isinstance(version, str)
            or version.split('.')[0] != __version__.split('.')[0]
        ):
            raise ValueError(
                'C3 ranking artifact is not adopted for these features and XGBoost version'
            )
        self.model = XGBClassifier(n_jobs=1)
        self.model.load_model(str(directory / 'model.json'))
        self.model.get_booster().set_param({'nthread': 1})
        self.as_array = np.asarray

    def __call__(self, surface, candidates):
        """후보 feature를 평가해 확률 목록을 반환하거나 무효 입력을 거부한다."""
        vectors = [feature_vector(surface, candidate) for candidate in candidates]
        if any(not all(math.isfinite(value) for value in row) for row in vectors):
            return None
        probabilities = self.model.predict_proba(self.as_array(vectors))
        if probabilities.shape != (len(candidates), 2):
            return None
        return [float(row[1]) for row in probabilities]
