"""No-motion JSONL bridge. Trust configuration is external, never inferred."""
import argparse
from copy import deepcopy
from dataclasses import dataclass
import json
from controller import Controller, SafetyEvidence, ns


@dataclass(frozen=True)
class Binding:
    source: str
    epoch: int
    target_id: int
    generation: int
    capture_clock_id: str
    offset_ns: int
    uncertainty_ns: int
    mapping_valid_until_ns: int
    provenance: str


class Harness:
    def __init__(self, controller, binding):
        if binding is None:
            self.controller, self.binding = controller, None
            return
        if (not isinstance(binding, Binding) or not binding.provenance
                or any(not ns(v) for v in (binding.epoch, binding.target_id,
                    binding.generation, binding.uncertainty_ns, binding.mapping_valid_until_ns))
                or type(binding.offset_ns) is not int):
            raise ValueError('Explicit selected session/lock and verified clock mapping required')
        self.controller, self.binding = controller, binding

    def consume(self, message, received_ns, now_ns, safety=None):
        self.controller.disconnect()
        b = self.binding
        if b is None:
            return self.controller.sink.emit((0., 0.))
        item = deepcopy(message)
        # w1 benchmark wrapper; w2 bare v1 envelope. Evidence never grants authority.
        if isinstance(item, dict) and set(item) == {'evidence', 'observation'}:
            item = item['observation']
        if not isinstance(item, dict) or not ns(now_ns) or not ns(received_ns):
            return self.controller.sink.emit((0., 0.))
        if (now_ns > b.mapping_valid_until_ns or received_ns > now_ns
                or (item.get('source'), item.get('source_epoch'), item.get('target_id'), item.get('lock_generation'))
                != (b.source, b.epoch, b.target_id, b.generation)
                or item.get('capture_clock_id') != b.capture_clock_id):
            return self.controller.sink.emit((0., 0.))
        captured = item.get('capture_time_ns')
        if not ns(captured):
            return self.controller.sink.emit((0., 0.))
        mapped = captured + b.offset_ns
        # Entire capture interval must be in the past. Use oldest possible time
        # for maximum age; uncertainty is never silently treated as zero.
        if mapped + b.uncertainty_ns > received_ns or mapped < b.uncertainty_ns:
            return self.controller.sink.emit((0., 0.))
        item['capture_time_ns'] = mapped - b.uncertainty_ns
        item['capture_clock_id'] = self.controller.clock_id
        self.controller.receive(item, received_ns)
        return self.controller.sink.emit(self.controller.intent(now_ns, safety=safety))

    def disconnect(self):
        self.controller.disconnect()
        return self.controller.sink.emit((0., 0.))


class LocalSafetyAdapter:
    """Injected reviewed pure functions only. No hardware module discovery/import.

    geometry is existing path_geometry(scan, original_settings); guard is existing
    MotionGuard instance. Preserve settings unchanged and record their hash outside
    this adapter. Caller owns scan timestamp provenance and calibrated base transform.
    """
    def __init__(self, geometry, guard, settings, provenance):
        if not provenance:
            raise ValueError('Original configuration provenance required')
        self.geometry, self.guard = geometry, guard
        self.settings = deepcopy(settings)
        self.provenance = provenance
        self.fault = None

    def evidence(self, scan, measured_ns, clock_id, valid_for_ns, uncertainty_ns,
                 now_ns, *, rpm, watchdog):
        distances, coverage, _, _ = self.geometry(scan, self.settings)
        fault = self.guard.step(now_ns / 1e9, commanded=False, rpm=rpm, watchdog=watchdog)
        self.fault = self.fault or fault
        # Geometry alone has no stop authority: retain existing configured resume
        # envelope conservatively and require all sectors, coverage and motor health.
        clear = (not self.fault and coverage and all(v is not None for v in distances)
                 and distances[0] >= self.settings['forward_resume_distance_m'])
        self.diagnostic_clear = bool(clear)
        # Full rotation/side envelope policy is not reviewed here; never authorize.
        clear = False
        return SafetyEvidence(measured_ns, clock_id, valid_for_ns, uncertainty_ns, bool(clear))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config', required=True)
    p.add_argument('--input', required=True)
    args = p.parse_args()
    with open(args.config) as f:
        config = json.load(f)
    h = Harness(Controller(**config['controller']), Binding(**config['binding']))
    # Runtime records carry receiver times and optional independent safety evidence.
    # Offline replay timestamps are evidence, never inferred wall-clock conversions.
    with open(args.input) as f:
        for line in f:
            try:
                record = json.loads(line)
                safety = SafetyEvidence(**record['safety']) if record.get('safety') else None
                output = h.consume(record['message'], record['received_ns'], record['now_ns'], safety)
                print(json.dumps({'sink_output': output, 'mode': 'no-motion'}))
            except (ValueError, TypeError, KeyError):
                h.disconnect()
                print(json.dumps({'sink_output': [0, 0], 'mode': 'rejected'}))
    h.disconnect()


if __name__ == '__main__':
    main()
