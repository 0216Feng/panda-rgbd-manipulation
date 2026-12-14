"""Analyze fixed grasp candidates under legacy and kinematic score profiles."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[1]
PACKAGE_ROOT = REPO_ROOT / "src" / "panda_manipulation"
sys.path.insert(0, str(PACKAGE_ROOT))

from panda_manipulation.grasp_ablation import (  # noqa: E402
    candidate_sets_from_payloads,
    extract_result_payloads,
    run_score_ablation,
    write_ablation_csv,
    write_ablation_markdown,
    write_ablation_svg,
)


def input_files(paths):
    for raw_path in paths:
        path = Path(raw_path)
        if path.is_dir():
            yield from sorted(
                candidate for candidate in path.rglob("*") if candidate.is_file()
            )
        else:
            yield path


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "inputs",
        nargs="+",
        help="Pick result JSON, ROS echo text, launch log, or log directory",
    )
    parser.add_argument("--csv", default="grasp_candidate_ablation.csv")
    parser.add_argument("--markdown", default="grasp_candidate_ablation.md")
    parser.add_argument("--svg", default="grasp_candidate_ablation.svg")
    parser.add_argument("--preserve-trial-ids", action="store_true",
                        help="retain the original trial IDs from one benchmark JSONL")
    args = parser.parse_args()

    payloads = []
    for path in input_files(args.inputs):
        try:
            text = path.read_text(encoding="utf-8", errors="replace")
        except OSError:
            continue
        payloads.extend(extract_result_payloads(text))
    try:
        candidate_sets = candidate_sets_from_payloads(payloads, preserve_trial_ids=args.preserve_trial_ids)
    except ValueError as error:
        parser.error(str(error))
    if not candidate_sets:
        parser.error(
            "no strict-feasible grasp candidate sets with score telemetry were found"
        )
    rows = run_score_ablation(candidate_sets)
    write_ablation_csv(Path(args.csv), rows)
    write_ablation_markdown(Path(args.markdown), rows)
    write_ablation_svg(Path(args.svg), rows)
    print(
        f"Analyzed {len(candidate_sets)} fixed candidate set(s); reports: "
        f"{args.csv}, {args.markdown}, {args.svg}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
