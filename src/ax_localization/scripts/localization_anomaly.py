"""Load the map-scoped B2 diagnostic forest."""

import re

from ax_travel_time_ml.diagnostic_forest import DiagnosticForest as NumericForest


FEATURES = ('position_std_m', 'yaw_std_rad', 'amcl_age_s')


class DiagnosticForest(NumericForest):
    def __init__(self, filename):
        super().__init__(filename, 'b2-isolation-forest-v1', FEATURES)
        self.map_id = self.artifact.get('map_id')
        if not isinstance(self.map_id, str) or not re.fullmatch(r'[a-f0-9]{16}', self.map_id):
            raise ValueError('B2 diagnostic model requires a recorded map ID')
        self.robot_id = self.artifact.get('robot_id', '')
        if not isinstance(self.robot_id, str) or (self.robot_id and not re.fullmatch(r'robot_[1-9][0-9]*', self.robot_id)):
            raise ValueError('Invalid robot scope in the B2 diagnostic model')
