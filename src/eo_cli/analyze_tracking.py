"""Analyse a --debug-tracking run against simulator truth, link by link.

Reads RUN_DIR (the --output of `run_example.py NAME --debug-tracking`) and writes
RUN_DIR/tracking_analysis/: findings.json (ranked diagnoses with evidence),
signals.csv and measurements.csv (joined time series), summary.txt (printed
here) and report.html (verdict, findings and interactive charts in one file that
opens offline). Incomplete recordings are refused. See docs/how-to/debug-tracking.md.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run_dir", type=Path, help="the run's --output directory")
    parser.add_argument("--target", help="truth target id the tracker should follow "
                        "(default: the one it followed most); see truth_targets.json")
    parser.add_argument("--config", type=Path,
                        help="analysis tolerances (default: config/tracking_analysis.json)")
    parser.add_argument("--force", action="store_true",
                        help="replace an existing RUN_DIR/tracking_analysis")
    parser.add_argument("--no-html", action="store_true", help="do not write report.html")
    args = parser.parse_args(argv)
    from eo_debug.analysis.config import AnalysisConfigError
    from eo_debug.analysis.pipeline import AnalysisExists, RunRefused, analyse, summary_text
    if not args.run_dir.is_dir():
        parser.exit(2, f"{args.run_dir} is not a directory\n")
    try:
        document = analyse(args.run_dir, target=args.target, config_path=args.config, force=args.force,
                           html=not args.no_html)
    except AnalysisExists as error:
        parser.exit(2, f"{error}\n")
    except RunRefused as error:
        parser.exit(2, f"Run refused: {error}\n")
    except AnalysisConfigError as error:
        parser.exit(2, f"Analysis configuration is invalid: {error}\n")
    sys.stdout.write(summary_text(document))
    output = args.run_dir / "tracking_analysis"
    print(f"\nWrote {output}")
    report = output / "report.html"
    if report.is_file():
        print(f"Report: {report.resolve()}")
    return 0
