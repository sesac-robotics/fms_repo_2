"""Immutable v1 boundary. Geometry diagnostics are never extra wire fields."""
from dataclasses import dataclass
import json
from observation import parse


@dataclass(frozen=True)
class TargetObservation:
    wire: str

    @classmethod
    def from_packet(cls,packet):
        wire = json.dumps(packet,allow_nan=False)
        parse(wire)
        return cls(wire)

    def as_dict(self):
        return parse(self.wire)
