import collections
import hashlib
import importlib.util
import json
import platform
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

sys.dont_write_bytecode = True
here = Path(__file__).resolve().parent
repo = here.parents[2]
root = repo / "output/report_app1_20261019"
validator = repo / "ProjectAStar/Tests/validate_benchmarks.py"

def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

spec = importlib.util.spec_from_file_location("benchmark_validator", validator)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)

summary = {
    "scope": "Application 1 only; existing report benchmark; no benchmark rerun",
    "benchmark_root": root.relative_to(repo).as_posix(),
    "checked_at_utc": datetime.now(timezone.utc).isoformat(),
    "python": platform.python_version(),
    "git_head": subprocess.check_output(
        ["git", "rev-parse", "HEAD"], cwd=repo, text=True
    ).strip(),
    "records": [],
    "errors": [],
    "sha256": {},
}
outputs = {}
statuses = collections.Counter()
run_count = 0
agreements = 0

def record_hash(path):
    summary["sha256"][path.relative_to(repo).as_posix()] = sha256(path)

record_hash(validator)
record_hash(Path(__file__).resolve())

for experiment in ("E1", "E2", "E3"):
    folder = root / experiment / "result"
    expected = {
        f"benchmark_result_{case}.json" for case in module.ROBOT_CASES
    }
    actual = {p.name for p in folder.glob("*.json")}
    if actual != expected:
        summary["errors"].append({
            "experiment": experiment,
            "missing": sorted(expected - actual),
            "unexpected": sorted(actual - expected),
        })

    for case in module.ROBOT_CASES:
        path = folder / f"benchmark_result_{case}.json"
        log = root / experiment / "log" / f"benchmark_log_{case}.txt"
        try:
            record_hash(path)
            record_hash(log)
            record, details = module.robot_check(path, experiment)
            summary["records"].append(details)
            outputs[experiment, case] = record
            statuses[record["status"]] += 1
            run_count += details["timing"]["run_count"]
        except Exception as exc:
            summary["errors"].append({
                "file": path.relative_to(repo).as_posix(),
                "error": str(exc),
            })

for case in module.ROBOT_CASES:
    first = outputs.get(("E1", case))
    second = outputs.get(("E2", case))
    if first is None or second is None:
        continue
    a, b = first["path_length"], second["path_length"]
    same_cost = (a is None and b is None) or (
        a is not None and b is not None and abs(a - b) <= 1e-9
    )
    if same_cost and first["status"] == second["status"]:
        agreements += 1
    else:
        summary["errors"].append({"case": case, "error": "E1/E2 mismatch"})

summary.update({
    "robot_pairs_verified": len(summary["records"]),
    "paired_robot_cost_agreements": agreements,
    "status_counts": dict(statuses),
    "reported_timing_runs": run_count,
    "timing_limit": (
        "Uses existing validator timing checks; does not prove C++ timer placement."
    ),
})
summary["passed"] = (
    not summary["errors"]
    and len(summary["records"]) == 42
    and agreements == 14
)
target = here / "validation_summary_report_20261019.json"
target.write_text(
    json.dumps(summary, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
    encoding="utf-8",
)

lines = [
    f"passed: {summary['passed']}",
    f"robot_pairs_verified: {len(summary['records'])}/42",
    f"paired_robot_cost_agreements: {agreements}/14",
    f"status_counts: {dict(statuses)}",
    f"reported_timing_runs: {run_count}",
    f"hashed_files: {len(summary['sha256'])}",
    f"errors: {len(summary['errors'])}",
]
if summary["errors"]:
    lines.append(json.dumps(summary["errors"], indent=2, ensure_ascii=False))
text = "\n".join(lines) + "\n"
(here / "validation_run.log").write_text(text, encoding="utf-8")
print(text, end="")
print(f"Summary: {target}")
sys.exit(0 if summary["passed"] else 1)
