"""Preserve flat imports such as tools.metric_drift after grouping scripts.

Only extend this package's search path. Importing tools never starts ROS,
loads a recording, or imports the serial hardware probes.
"""
from pathlib import Path

_root = Path(__file__).resolve().parent
__path__.extend(str(_root / group) for group in (
    'benchmarking', 'calibration', 'diagnostics', 'mapping', 'recording', 'visualization',
))
