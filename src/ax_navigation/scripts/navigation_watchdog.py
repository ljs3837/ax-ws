"""D1 input freshness only; no localization decisions or actuation permissions."""
from collections import deque
import math


class InputWatchdog:
    # D-05 health lifetime; scan lifetime matches existing D1 costmap setting.
    LIMITS = {'localization': 1.0, 'front': .5, 'rear': .5}

    def __init__(self, *, scan_receive_timeout_s=.5):
        if not math.isfinite(scan_receive_timeout_s) or scan_receive_timeout_s <= 0:
            raise ValueError('Scan receive timeout must be finite and positive')
        self.scan_receive_timeout_s = scan_receive_timeout_s
        self.samples = {}
        self.pending = {}
        self.last_ros = None
        self.receive_gaps = {source: deque(maxlen=128) for source in self.LIMITS}

    def reset(self):
        self.samples.clear()
        self.pending.clear()
        for gaps in self.receive_gaps.values():
            gaps.clear()

    def observe(self, source, stamp, now_boot, valid=True, *, sim_now=None):
        sample = (stamp, now_boot, valid)
        queued = self.pending.get(source)
        if valid and sim_now is not None and 0 < sim_now < stamp <= sim_now + self.LIMITS[source]:
            # During simulation, sensor messages can arrive before their /clock tick.
            if queued is None or stamp > queued[0]:
                self.pending[source] = sample
            return
        if queued is not None and (not valid or stamp >= queued[0]):
            self.pending.pop(source)
        self._record(source, sample)

    def _record(self, source, sample):
        previous = self.samples.get(source)
        if previous is not None and 0 < sample[0] < previous[0]:
            return
        if (source in ('front', 'rear') and sample[2]
                and previous is not None and sample[0] == previous[0]):
            return
        if previous is not None and previous[2] and sample[2] and sample[0] > previous[0]:
            gap = sample[1] - previous[1]
            if math.isfinite(gap) and gap >= 0:
                self.receive_gaps[source].append(gap)
        self.samples[source] = sample

    def reason(self, now_ros, now_boot):
        if not math.isfinite(now_ros) or now_ros <= 0:
            self.reset()
            self.last_ros = None
            return 'ROS_TIME_INVALID'
        if self.last_ros is not None and now_ros < self.last_ros:
            self.reset()
            self.last_ros = now_ros
            return 'ROS_TIME_REWIND'
        self.last_ros = now_ros
        for source, lifetime in self.LIMITS.items():
            queued = self.pending.get(source)
            if queued is not None and queued[0] <= now_ros:
                self._record(source, self.pending.pop(source))
            sample = self.samples.get(source)
            if sample is None:
                return source.upper() + ('_TIME_INVALID' if queued is not None else '_MISSING')
            stamp, received, valid = sample
            if not valid:
                return source.upper() + '_INVALID'
            if not all(math.isfinite(v) for v in (stamp, received, now_boot)):
                return source.upper() + '_TIME_INVALID'
            if stamp <= 0 or stamp > now_ros + .05 or received > now_boot:
                return source.upper() + '_TIME_INVALID'
            receive_lifetime = lifetime if source == 'localization' else self.scan_receive_timeout_s
            if now_ros - stamp > lifetime or now_boot - received > receive_lifetime:
                return source.upper() + '_STALE'
        return ''

    def diagnostics(self, now_ros, now_boot):
        result = {}
        for source, limit in self.LIMITS.items():
            sample = self.samples.get(source)
            entry = {'sim_limit_s': limit, 'receive_limit_s': limit if source == 'localization'
                     else self.scan_receive_timeout_s, 'waiting_for_clock': source in self.pending}
            if sample is not None:
                stamp, received, valid = sample
                entry.update(valid=valid, sim_age_s=now_ros - stamp if math.isfinite(stamp) else None,
                             receive_age_s=now_boot - received if math.isfinite(received) else None)
            gaps = sorted(self.receive_gaps[source])
            if gaps:
                entry['receive_gap_s'] = {'count': len(gaps), 'min': gaps[0], 'mean': math.fsum(gaps) / len(gaps),
                                          'p95': gaps[math.ceil(.95 * len(gaps)) - 1], 'max': gaps[-1]}
            result[source] = entry
        return result
