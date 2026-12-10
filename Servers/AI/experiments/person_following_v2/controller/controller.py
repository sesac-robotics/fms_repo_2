"""Offline proposals only; no hardware imports or readiness authority."""
from copy import deepcopy
from dataclasses import dataclass
from math import isfinite


def ns(value):
    return type(value) is int and value >= 0


@dataclass(frozen=True)
class SafetyEvidence:
    measured_ns: int
    clock_id: str
    valid_for_ns: int
    uncertainty_ns: int
    clear: bool


class NoMotionSink:
    def emit(self, intent):
        return (0.0, 0.0)


class Controller:
    def __init__(self, *, clock_id, max_age_ns, max_safety_age_ns,
                 stand_off_m, forward_gain, max_forward, max_turn):
        # Caller-selected experimental parameters, never robot safety settings.
        if not isinstance(clock_id, str) or not clock_id:
            raise ValueError('Explicit receiver monotonic clock identity required')
        if not ns(max_age_ns) or not ns(max_safety_age_ns) or min(max_age_ns, max_safety_age_ns) <= 0:
            raise ValueError('Positive explicit age bounds required')
        if any(not self.number(x) or x < 0 for x in (stand_off_m, forward_gain, max_forward, max_turn)):
            raise ValueError('Finite nonnegative proposal parameters required')
        self.clock_id = clock_id
        self.max_age_ns, self.max_safety_age_ns = max_age_ns, max_safety_age_ns
        self.parameters = stand_off_m, forward_gain, max_forward, max_turn
        self.latest, self.identity = None, None
        self.orders = {}
        self.sink = NoMotionSink()

    def disconnect(self):
        self.latest = None

    @staticmethod
    def number(x):
        return type(x) in (int, float) and isfinite(x)

    def receive(self, obs, receive_ns):
        self.latest = None
        try:
            obs = deepcopy(obs)
            source, epoch = obs['source'], obs['source_epoch']
            seq, frame = obs['sequence'], obs['frame_sequence']
            if type(obs['schema_version']) is not int or obs['schema_version'] != 1 or not isinstance(source, str) or not source:
                return False
            if any(not ns(x) for x in (epoch, seq, frame, receive_ns, obs['capture_time_ns'], obs['publish_time_ns'])):
                return False
            if not isinstance(obs['capture_clock_id'], str) or not obs['capture_clock_id']:
                return False
            if obs['status'] not in ('valid', 'lost', 'invalid'):
                return False
            if not ns(obs['target_id']) or not ns(obs['lock_generation']):
                return False
            box = obs['bbox_xyxy']
            if len(box) != 4 or any(not self.number(x) or not 0 <= x <= 1 for x in box):
                return False
            if box[0] >= box[2] or box[1] >= box[3]:
                return False
            if not self.number(obs['confidence']) or not 0 <= obs['confidence'] <= 1:
                return False
            for key in ('range_m', 'bearing_rad'):
                if obs.get(key) is not None and not self.number(obs[key]):
                    return False
            previous = self.orders.get(source)
            if previous and (epoch < previous[0] or (epoch == previous[0] and (seq <= previous[1] or frame <= previous[2]))):
                return False
            self.orders[source] = epoch, seq, frame
            if obs['status'] != 'valid':
                return False
            identity = source, epoch, obs['target_id'], obs['lock_generation']
            if self.identity is None:
                self.identity = identity
            if identity != self.identity:
                return False
            self.latest = obs, receive_ns
            return True
        except (KeyError, TypeError, ValueError):
            return False

    def intent(self, now_ns, *, safety=None):
        """Same-domain capture only; cross-clock uncertainty is unknown: stop.

        Safety timestamps must independently describe measurement in receiver
        monotonic domain. No timestamp conversion or observation authority.
        """
        stop = (0., 0.)
        if not ns(now_ns) or self.latest is None or type(safety) is not SafetyEvidence:
            return stop
        if (safety.clock_id != self.clock_id or safety.clear is not True
                or any(not ns(x) for x in (safety.measured_ns, safety.valid_for_ns, safety.uncertainty_ns))):
            return stop
        safety_age = now_ns - safety.measured_ns
        if safety_age < 0 or safety_age + safety.uncertainty_ns >= min(safety.valid_for_ns, self.max_safety_age_ns):
            return stop
        obs, received = self.latest
        if not 0 <= now_ns - received < self.max_age_ns:
            return stop
        if obs['capture_clock_id'] != self.clock_id or not 0 <= now_ns - obs['capture_time_ns'] < self.max_age_ns:
            return stop
        distance, bearing = obs.get('range_m'), obs.get('bearing_rad')
        if not self.number(distance) or distance <= 0 or not self.number(bearing):
            return stop
        stand_off, gain, forward, turn = self.parameters
        return min(forward, max(0., (distance - stand_off) * gain)), max(-turn, min(turn, bearing))
