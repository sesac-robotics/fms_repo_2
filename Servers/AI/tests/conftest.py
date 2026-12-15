"""Resolve inference imports the same way as the worker entry points."""
import sys
from pathlib import Path

INFERENCE_CODE = Path(__file__).resolve().parents[1] / "app" / "strawberry"
sys.path.insert(0, str(INFERENCE_CODE))
