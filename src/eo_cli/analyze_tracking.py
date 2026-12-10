"""Analyse a --debug-tracking run against simulator truth, link by link.

Reads RUN_DIR (the --output of `run_example.py NAME --debug-tracking`) and writes
RUN_DIR/tracking_analysis/: findings.json (ranked diagnoses with evidence),
signals.csv and measurements.csv (joined time series), summary.txt (printed
here) and report.html (verdict, findings and interactive charts in one file that
opens offline). Incomplete recordings are refused. See docs/how-to/debug-tracking.md.

With --compare RUN_B it also analyses RUN_B in memory (same configuration,
nothing written there) and adds a comparison to RUN_A's findings.json, summary
and report: your tracker against the oracle (RUN_B/oracle/oracle_run.json marks
an oracle run), or your controller against another.

With more than one tower, --tower NAME analyses that tower's recording
(RUN_DIR/operator/NAME/) into RUN_DIR/tracking_analysis_NAME/; --all-towers
analyses every recorded tower. Without either, the first tower is analysed.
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
    parser.add_argument("--compare", type=Path, metavar="RUN_B",
                        help="compare with another --debug-tracking run of the same world and timing profile")
    parser.add_argument("--compare-target", metavar="ID", help="truth target RUN_B's tracker should follow")
    towers = parser.add_mutually_exclusive_group()
    towers.add_argument("--tower", metavar="NAME",
                        help="tower to analyse (default: the first); RUN_B is read for the same tower")
    towers.add_argument("--all-towers", action="store_true",
                        help="analyse every recorded tower, each into its own directory")
    args = parser.parse_args(argv)
    if args.all_towers and (args.target or args.compare):
        parser.error("--all-towers analyses each tower against the target it followed most; "
                     "use --tower NAME with --target or --compare")
    from eo_debug.analysis.config import AnalysisConfigError
    from eo_debug.analysis.load import recorded_towers
    from eo_debug.analysis.pipeline import AnalysisExists, RunRefused, analyse, output_dir, summary_text
    if not args.run_dir.is_dir():
        parser.exit(2, f"{args.run_dir} is not a directory\n")
    if args.compare is not None and not args.compare.is_dir():
        parser.exit(2, f"{args.compare} is not a directory\n")
    if args.compare_target and args.compare is None:
        parser.error("--compare-target needs --compare")
    selected = list(recorded_towers(args.run_dir)) if args.all_towers else [args.tower]
    if not selected:
        parser.exit(2, f"Run refused: {args.run_dir} has no tracking recording\n")
    for index, tower in enumerate(selected):
        if index:
            print()
        try:
            document = analyse(args.run_dir, target=args.target, config_path=args.config, force=args.force,
                               html=not args.no_html, compare=args.compare,
                               compare_target=args.compare_target, tower=tower)
        except AnalysisExists as error:
            parser.exit(2, f"{error}\n")
        except RunRefused as error:
            parser.exit(2, f"Run refused: {error}\n")
        except AnalysisConfigError as error:
            parser.exit(2, f"Analysis configuration is invalid: {error}\n")
        sys.stdout.write(summary_text(document))
        output = output_dir(args.run_dir, tower)
        print(f"\nWrote {output}")
        report = output / "report.html"
        if report.is_file():
            print(f"Report: {report.resolve()}")
    return 0
