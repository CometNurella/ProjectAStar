import hashlib
import heapq
import importlib.util
import json
import math
import platform
import sys
from pathlib import Path

sys.dont_write_bytecode = True
here = Path(__file__).resolve().parent
repo = here.parents[2]
validator = repo / "ProjectAStar/Tests/validate_benchmarks.py"
spec = importlib.util.spec_from_file_location("validator", validator)
v = importlib.util.module_from_spec(spec)
spec.loader.exec_module(v)

map_id, start, goal, _, _ = v.ROBOT_CASES["M3-C5"]
blocked = v.BLOCKED[map_id]
directions = (
    (0, -1), (1, 0), (0, 1), (-1, 0),
    (1, -1), (1, 1), (-1, 1), (-1, -1),
)

def simulate(epsilon):
    def heuristic(cell):
        dx = abs(cell[0] - goal[0])
        dy = abs(cell[1] - goal[1])
        return math.sqrt(2.0) * min(dx, dy) + 1.0 * (
            max(dx, dy) - min(dx, dy)
        )

    scores = {start: 0.0}
    # Exact symbolic cost: a + b * sqrt(2).
    terms = {start: (0, 0)}
    closed = set()
    counts = {}
    events = []
    serial = 0
    stale = 0
    queue = [(heuristic(start), heuristic(start), serial, start, 0.0)]

    while queue:
        _, _, _, cell, saved_g = heapq.heappop(queue)
        if saved_g != scores[cell] or cell in closed:
            stale += 1
            continue
        if cell == goal:
            raise RuntimeError("M3-C5 unexpectedly reachable")

        closed.add(cell)
        counts[cell] = counts.get(cell, 0) + 1

        for dx, dy in directions:
            neighbor = (cell[0] + dx, cell[1] + dy)
            diagonal = bool(dx and dy)
            if not v.free(neighbor, blocked):
                continue
            if diagonal and (
                not v.free((cell[0] + dx, cell[1]), blocked)
                or not v.free((cell[0], cell[1] + dy), blocked)
            ):
                continue

            candidate = scores[cell] + (
                math.sqrt(2.0) if diagonal else 1.0
            )
            previous = scores.get(neighbor, math.inf)
            if candidate < previous - epsilon:
                new_terms = (
                    terms[cell][0] + int(not diagonal),
                    terms[cell][1] + int(diagonal),
                )
                if neighbor in closed:
                    events.append({
                        "cell": neighbor,
                        "old_g": previous,
                        "new_g": candidate,
                        "delta": previous - candidate,
                        "old_terms": terms[neighbor],
                        "new_terms": new_terms,
                        "same_exact_cost": terms[neighbor] == new_terms,
                    })
                    closed.remove(neighbor)

                scores[neighbor] = candidate
                terms[neighbor] = new_terms
                serial += 1
                h = heuristic(neighbor)
                heapq.heappush(
                    queue, (candidate + h, h, serial, neighbor, candidate)
                )

    return {
        "epsilon": epsilon,
        "status": "STATUS_NO_PATH",
        "expansions": sum(counts.values()),
        "unique_expanded_cells": len(counts),
        "reexpansions": sum(count - 1 for count in counts.values()),
        "reopened_cells": len({tuple(e["cell"]) for e in events}),
        "reopening_events": len(events),
        "stale_or_closed_entries_skipped": stale,
        "events": events,
    }

baseline = simulate(0.0)
tolerance = simulate(1e-9)
passed = (
    baseline["expansions"] == 8772
    and baseline["unique_expanded_cells"] == 8736
    and baseline["reexpansions"] == 36
    and baseline["reopening_events"] == 36
    and all(e["same_exact_cost"] for e in baseline["events"])
    and tolerance["expansions"] == 8736
    and tolerance["unique_expanded_cells"] == 8736
    and tolerance["reexpansions"] == 0
    and tolerance["reopening_events"] == 0
)

for name, result in (("baseline", baseline), ("tolerance", tolerance)):
    (here / f"{name}.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )

summary = {
    "case": "M3-C5",
    "experiment": "E1",
    "python": platform.python_version(),
    "scope": "Independent Python simulation; not instrumented C++ output",
    "priority_order": ["f", "h", "insertion_serial"],
    "relaxation": "candidate < previous - epsilon",
    "engine_modified": False,
    "passed": passed,
    "sha256": {
        path.relative_to(repo).as_posix():
            hashlib.sha256(path.read_bytes()).hexdigest()
        for path in (validator, Path(__file__).resolve())
    },
}
(here / "simulation_summary.json").write_text(
    json.dumps(summary, indent=2) + "\n", encoding="utf-8"
)

lines = [
    f"passed: {passed}",
    f"baseline: expansions={baseline['expansions']}, "
    f"unique={baseline['unique_expanded_cells']}, "
    f"reexpansions={baseline['reexpansions']}",
    f"tolerance: expansions={tolerance['expansions']}, "
    f"unique={tolerance['unique_expanded_cells']}, "
    f"reexpansions={tolerance['reexpansions']}",
    "baseline reopenings with identical symbolic cost: "
    f"{sum(e['same_exact_cost'] for e in baseline['events'])}/"
    f"{baseline['reopening_events']}",
    "Scope: independent Python simulation; C++ engine unchanged.",
]
text = "\n".join(lines) + "\n"
(here / "simulation_run.log").write_text(text, encoding="utf-8")
print(text, end="")
sys.exit(0 if passed else 1)
