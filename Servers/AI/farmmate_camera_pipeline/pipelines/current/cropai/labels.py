"""Existing label mapping, extracted unchanged from project2_test/src/ripeness/adapter.py."""
from __future__ import annotations
from collections.abc import Mapping
LabelMapping = dict[int, str]
Ripeness = str

class ModelLabelError(ValueError):
    """Raised when a model's class names cannot be mapped safely."""

def _normalize_label(label: str) -> str:
    return "".join(character for character in label.casefold() if character.isalnum())

def build_class_mapping(class_names: Mapping[int, str]) -> LabelMapping:
    """Map explicit model labels to the immutable pipeline ripeness labels.

    No missing class is synthesized: a two-class model remains ripe/unripe only.
    """
    aliases: dict[str, Ripeness] = {
        "unripe": "unripe",
        "strawberryunripe": "unripe",
        "semiripe": "semiripe",
        "halfripe": "semiripe",
        "ripe": "ripe",
        "fullripe": "ripe",
        "strawberryripe": "ripe",
    }
    mapping: LabelMapping = {}
    for index, label in class_names.items():
        ripeness = aliases.get(_normalize_label(label))
        if ripeness is None:
            raise ModelLabelError(
                f"cannot map model class {index}={label!r}; expected explicit ripeness labels"
            )
        mapping[int(index)] = ripeness
    if not mapping:
        raise ModelLabelError("model has no classes")
    return mapping
