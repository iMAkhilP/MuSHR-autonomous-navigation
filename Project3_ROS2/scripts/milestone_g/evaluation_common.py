"""Workspace paths and JSONL input shared by mission evaluation and ROS regression."""
import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUTPUT_ROOT = Path(os.environ.get("MUSHR_OUTPUT_DIR", ROOT / "outputs")).expanduser().resolve()
NANO = 1_000_000_000
REPLAY_VIDEO = "autonomous_navigation_replay.mp4"


def mission_results_path(recording):
    results = recording / "mission_results.json"
    legacy = recording / "results.json"
    if not results.exists() and legacy.is_file():
        return legacy
    return results


def rows(path):
    return [json.loads(line) for line in path.read_text().splitlines()]
