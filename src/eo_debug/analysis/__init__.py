"""Offline tracking analysis of a `--debug-tracking` run (scripts/analyze_tracking.py).

Reads the run's truth, tower recording and frames, checks every link of the
track loop against truth and writes `tracking_analysis/` (findings.json,
signals.csv). NumPy only; nothing here runs inside the simulator.
Methods and finding ids: docs/reference/tracking-debug.md#analysis.
"""
