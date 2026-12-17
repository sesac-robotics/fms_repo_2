"""Apply the tracked patrol route source to the shipped FM and Web map data."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

MAP = Path(__file__).resolve().parent
ROOT = MAP.parents[2]
JS_PREFIX = "  var G = "


def sync(check):
    routes = json.loads((MAP / "patrol_routes.json").read_text(encoding="utf-8"))
    graph_path = MAP / "course_graph.json"
    graph = json.loads(graph_path.read_text(encoding="utf-8"))
    patrol_nodes = {point["id"] for point in graph["locations"] if "patrol" in point["uses"]}
    edges = {tuple(e) for e in graph["edges"] + graph["oneway"]}
    edges.update((end, start) for start, end in graph["edges"])
    for route in routes:
        points = route["points"]
        if not points or set(points) - patrol_nodes:
            raise ValueError(f"{route['id']} must use existing patrol nodes")
        if any(edge not in edges for edge in zip(points, points[1:])):
            raise ValueError(f"{route['id']} has consecutive points without a directed graph edge")
    graph["routes"] = routes
    outputs = {graph_path: json.dumps(graph, ensure_ascii=False, indent=1)}
    for path in (MAP / "farm_data.js", ROOT / "GUI/common/js/farm_data.js"):
        lines = path.read_text(encoding="utf-8").splitlines(keepends=True)
        index, = [i for i, line in enumerate(lines) if line.startswith(JS_PREFIX)]
        data = json.loads(lines[index].removeprefix(JS_PREFIX).removesuffix(";\n"))
        data["routes"] = routes
        lines[index] = JS_PREFIX + json.dumps(data, ensure_ascii=False) + ";\n"
        outputs[path] = "".join(lines)
    stale = [path for path, content in outputs.items() if path.read_text(encoding="utf-8") != content]
    if check and stale:
        raise SystemExit("Patrol route out of sync: " + ", ".join(str(path.relative_to(ROOT)) for path in stale))
    for path in stale:
        path.write_text(outputs[path], encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    sync(parser.parse_args().check)
