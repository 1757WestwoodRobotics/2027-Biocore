import argparse
from dataclasses import dataclass, field
import html
import json
from pathlib import Path
from typing import Any

import wpilog

_REAL_OUTPUTS_PREFIX = "/RealOutputs/"
_LOG_TRACER_PREFIX = "LogTracer/"
_LOGGER_PREFIX = "Logger/"
_TIMING_PREFIX = "Timing/"
_DEFAULT_MAX_BUCKETS = 400


@dataclass(slots=True)
class FlameNode:
    """Hierarchical timing node for flamegraph rendering and folded export."""

    name: str
    total_ms: float = 0.0
    self_ms: float = 0.0
    max_ms: float = 0.0
    calls: int = 0
    has_explicit_total: bool = False
    children: dict[str, "FlameNode"] = field(default_factory=dict)

    def get_or_create_child(self, name: str) -> "FlameNode":
        child = self.children.get(name)
        if child is None:
            child = FlameNode(name=name)
            self.children[name] = child
        return child

    def add_sample(self, value_ms: float, *, is_explicit_total: bool = False) -> None:
        self.total_ms += value_ms
        self.max_ms = max(self.max_ms, value_ms)
        self.calls += 1
        if is_explicit_total:
            self.has_explicit_total = True

    def finalize(self) -> float:
        """Finalize bottom-up inclusive totals and exclusive `self_ms`."""
        if not self.children:
            self.self_ms = self.total_ms
            return self.total_ms

        child_sum = sum(child.finalize() for child in self.children.values())
        if not self.has_explicit_total or child_sum > self.total_ms:
            self.total_ms = child_sum
        self.self_ms = max(0.0, self.total_ms - child_sum)
        return self.total_ms

    def to_dict(self) -> dict[str, Any]:
        """Convert node tree to a JSON-serializable dict for HTML rendering."""
        return {
            "name": self.name,
            "total_ms": round(self.total_ms, 4),
            "self_ms": round(self.self_ms, 4),
            "max_ms": round(self.max_ms, 4),
            "calls": self.calls,
            "children": [
                child.to_dict()
                for child in sorted(
                    self.children.values(), key=lambda c: c.total_ms, reverse=True
                )
            ],
        }


@dataclass(slots=True)
class TimeBucket:
    """Aggregated timing statistics for one `[start_sec, end_sec]` interval."""

    start_sec: float
    end_sec: float
    stats: dict[str, tuple[float, float, int]]

    def to_dict(self) -> dict[str, Any]:
        return {
            "t0": round(self.start_sec, 4),
            "t1": round(self.end_sec, 4),
            "stats": {
                k: [round(s, 4), round(m, 4), c] for k, (s, m, c) in self.stats.items()
            },
        }


@dataclass(slots=True)
class TimelineData:
    """Bucketed `/RealOutputs/` timing timeline for interactive HTML splicing."""

    duration_sec: float
    buckets: list[TimeBucket]

    def aggregate(
        self,
        *,
        start_sec: float | None = None,
        end_sec: float | None = None,
    ) -> dict[str, tuple[float, float, int]]:
        """Merge buckets overlapping `[start_sec, end_sec]` into flat timing stats."""
        merged: dict[str, list[float]] = {}
        for bucket in self.buckets:
            if start_sec is not None and bucket.end_sec < start_sec:
                continue
            if end_sec is not None and bucket.start_sec > end_sec:
                continue
            for key, (val_sum, val_max, count) in bucket.stats.items():
                cur = merged.get(key)
                if cur is None:
                    merged[key] = [val_sum, val_max, float(count)]
                else:
                    cur[0] += val_sum
                    cur[1] = max(cur[1], val_max)
                    cur[2] += float(count)
        return {k: (v[0], v[1], int(v[2])) for k, v in merged.items()}

    def to_dict(self) -> dict[str, Any]:
        return {
            "duration_sec": round(self.duration_sec, 4),
            "buckets": [b.to_dict() for b in self.buckets],
        }


def _read_numeric_ms(
    record: wpilog.DataLogRecord, rec_type: str | None
) -> float | None:
    if rec_type == "double":
        return float(record.get_double())
    if rec_type == "float":
        return float(record.get_float())
    return None


def _is_timing_key(rel_name: str) -> bool:
    return rel_name.endswith("MS") and (
        rel_name.startswith(_LOG_TRACER_PREFIX)
        or rel_name.startswith(_LOGGER_PREFIX)
        or rel_name.startswith(_TIMING_PREFIX)
    )


def _read_raw_samples(
    wpilog_path: str | Path,
    *,
    start_sec: float | None = None,
    end_sec: float | None = None,
) -> tuple[float, list[tuple[float, str, float]]]:
    path = Path(wpilog_path)
    reader = wpilog.DataLogReader(str(path))
    if not reader.is_valid():
        raise ValueError(f"Invalid or unreadable WPILOG file: {path}")

    ts_scale = 1e-9 if reader.get_extra_header() == "PyKit" else 1e-6
    entry_names: dict[int, str] = {}
    entry_types: dict[int, str] = {}
    samples: list[tuple[float, str, float]] = []
    first_ts: int | None = None
    max_rel_sec = 0.0

    for record in reader:
        if record.is_control():
            if record.is_start():
                start_data = record.get_start_data()
                entry_names[start_data.entry] = start_data.name
                entry_types[start_data.entry] = start_data.type
            continue

        entry_id = record.get_entry()
        name = entry_names.get(entry_id)
        if name is None or not name.startswith(_REAL_OUTPUTS_PREFIX):
            continue

        rel_name = name[len(_REAL_OUTPUTS_PREFIX) :].lstrip("/")
        if not _is_timing_key(rel_name):
            continue

        val = _read_numeric_ms(record, entry_types.get(entry_id))
        if val is None or val < 0.0:
            continue

        ts_raw = record.get_timestamp()
        if first_ts is None:
            first_ts = ts_raw
        rel_sec = (ts_raw - first_ts) * ts_scale
        if (start_sec is not None and rel_sec < start_sec) or (
            end_sec is not None and rel_sec > end_sec
        ):
            continue

        max_rel_sec = max(max_rel_sec, rel_sec)
        samples.append((rel_sec, rel_name, val))

    return max_rel_sec, samples


def read_real_outputs_timeline(
    wpilog_path: str | Path,
    *,
    start_sec: float | None = None,
    end_sec: float | None = None,
    max_buckets: int = _DEFAULT_MAX_BUCKETS,
    bucket_sec: float | None = None,
) -> TimelineData:
    """Read `/RealOutputs/` `*MS` timing entries grouped into time buckets."""
    duration_sec, samples = _read_raw_samples(
        wpilog_path, start_sec=start_sec, end_sec=end_sec
    )
    if not samples:
        return TimelineData(duration_sec=0.0, buckets=[])

    step = (
        bucket_sec
        if bucket_sec is not None and bucket_sec > 0.0
        else max(0.02, duration_sec / max(1, max_buckets))
    )
    bucket_map: dict[int, dict[str, list[float]]] = {}
    for rel_sec, rel_name, val in samples:
        idx = int(rel_sec / step) if duration_sec > 0.0 else 0
        stats = bucket_map.setdefault(idx, {})
        cur = stats.get(rel_name)
        if cur is None:
            stats[rel_name] = [val, val, 1.0]
        else:
            cur[0] += val
            cur[1] = max(cur[1], val)
            cur[2] += 1.0

    buckets = [
        TimeBucket(
            start_sec=idx * step,
            end_sec=min(duration_sec, (idx + 1) * step) if duration_sec > 0.0 else 0.0,
            stats={k: (v[0], v[1], int(v[2])) for k, v in raw.items()},
        )
        for idx, raw in sorted(bucket_map.items())
    ]
    return TimelineData(duration_sec=duration_sec, buckets=buckets)


def read_real_outputs_timing(
    wpilog_path: str | Path,
    *,
    start_sec: float | None = None,
    end_sec: float | None = None,
) -> dict[str, tuple[float, float, int]]:
    """Read numeric `*MS` timing series under `/RealOutputs/` from a `.wpilog` file."""
    return read_real_outputs_timeline(
        wpilog_path, start_sec=start_sec, end_sec=end_sec
    ).aggregate()


def build_flame_tree(
    timing_stats: dict[str, tuple[float, float, int]],
    *,
    include_logger: bool = True,
    root_name: str = "RealOutputs",
) -> FlameNode:
    """Build a `FlameNode` call tree from `/RealOutputs/` timing aggregates."""
    root = FlameNode(name=root_name, has_explicit_total=False)
    has_traced_robot_periodic = (
        f"{_LOG_TRACER_PREFIX}RobotPeriodic/TotalMS" in timing_stats
    )

    for rel_key, (total_ms, max_ms, count) in sorted(timing_stats.items()):
        if rel_key.startswith(_LOG_TRACER_PREFIX):
            parts = [p for p in rel_key[len(_LOG_TRACER_PREFIX) :].split("/") if p]
            if not parts:
                continue
            leaf = parts[-1]
            if leaf == "TotalMS":
                stack_parts = parts[:-1]
                is_total = True
            else:
                step_name = leaf[:-2] if leaf.endswith("MS") else leaf
                stack_parts = [*parts[:-1], step_name]
                is_total = False
        elif include_logger and rel_key.startswith(_LOGGER_PREFIX):
            step_name = rel_key[len(_LOGGER_PREFIX) :].removesuffix("MS")
            stack_parts = ["Logger", *step_name.split("/")]
            is_total = False
        elif not has_traced_robot_periodic and rel_key.startswith(_TIMING_PREFIX):
            parts = [p for p in rel_key[len(_TIMING_PREFIX) :].split("/") if p]
            if not parts:
                continue
            leaf = parts[-1]
            if leaf == "TotalMS":
                stack_parts = parts[:-1]
                is_total = True
            else:
                stack_parts = [*parts[:-1], leaf.removesuffix("MS")]
                is_total = False
        else:
            continue

        node = root
        for segment in stack_parts:
            node = node.get_or_create_child(segment)
        node.add_sample(total_ms, is_explicit_total=is_total)
        node.max_ms = max(node.max_ms, max_ms)
        node.calls = max(node.calls, count)

    root.finalize()
    if root.children:
        root.calls = max(child.calls for child in root.children.values())
    return root


def to_folded_stacks(root: FlameNode) -> str:
    """Export the flame tree in Brendan Gregg folded stacks format (microseconds)."""
    lines: list[str] = []

    def walk(node: FlameNode, stack: list[str]) -> None:
        current = [*stack, node.name]
        self_us = round(node.self_ms * 1000.0)
        if self_us > 0 and stack:
            lines.append(f"{';'.join(current[1:])} {self_us}")
        for child in sorted(node.children.values(), key=lambda c: c.name):
            walk(child, current)

    walk(root, [])
    return "\n".join(lines) + ("\n" if lines else "")


def to_html(
    root: FlameNode,
    *,
    title: str = "PyKit WPILOG Flamegraph",
    timeline: TimelineData | None = None,
    include_logger: bool = True,
) -> str:
    """Render a self-contained interactive HTML flamegraph with time-interval splicing."""
    escaped_title = html.escape(title)
    tree_json = json.dumps(root.to_dict())
    timeline_json = json.dumps(timeline.to_dict() if timeline is not None else None)
    include_logger_js = "true" if include_logger else "false"
    return f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>{escaped_title}</title>
<style>
  :root {{
    color-scheme: dark;
    --bg: #111317;
    --panel: #191d24;
    --border: #2a303c;
    --text: #e6edf3;
    --muted: #8b949e;
    --accent: #58a6ff;
  }}
  * {{ box-sizing: border-box; }}
  body {{
    margin: 0;
    padding: 16px 20px;
    font-family: ui-sans-serif, system-ui, -apple-system, sans-serif;
    background: var(--bg);
    color: var(--text);
  }}
  header {{
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
    margin-bottom: 12px;
    padding: 12px 14px;
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 8px;
  }}
  h1 {{ margin: 0; font-size: 16px; font-weight: 600; }}
  .controls {{ display: flex; gap: 8px; align-items: center; flex-wrap: wrap; }}
  input[type="search"], input[type="number"] {{
    background: var(--bg);
    color: var(--text);
    border: 1px solid var(--border);
    border-radius: 6px;
    padding: 6px 10px;
    font-size: 13px;
  }}
  input[type="search"] {{ width: 230px; }}
  input[type="number"] {{ width: 88px; }}
  button {{
    background: #252b36;
    color: var(--text);
    border: 1px solid var(--border);
    border-radius: 6px;
    padding: 6px 12px;
    font-size: 13px;
    cursor: pointer;
  }}
  button:hover {{ background: #303746; }}
  .splice-panel {{
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 10px 14px;
    margin-bottom: 12px;
  }}
  .splice-row {{
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    gap: 10px;
    font-size: 12px;
    color: var(--muted);
    margin-bottom: 8px;
  }}
  .splice-row label {{ display: flex; align-items: center; gap: 6px; color: var(--text); }}
  #timeline-wrap {{
    position: relative;
    height: 46px;
    background: var(--bg);
    border: 1px solid var(--border);
    border-radius: 6px;
    overflow: hidden;
    cursor: crosshair;
    user-select: none;
  }}
  #timeline-bars {{
    display: flex;
    align-items: flex-end;
    height: 100%;
    width: 100%;
    gap: 1px;
    padding: 4px 2px 0;
  }}
  .tbar {{ flex: 1 1 0; background: #3b4a62; min-width: 1px; border-radius: 1px 1px 0 0; }}
  .tbar.in-range {{ background: var(--accent); }}
  #timeline-window {{
    position: absolute;
    top: 0;
    bottom: 0;
    background: rgba(88, 166, 255, 0.14);
    border-left: 2px solid var(--accent);
    border-right: 2px solid var(--accent);
    pointer-events: none;
  }}
  .sliders {{ display: flex; gap: 10px; margin-top: 8px; align-items: center; }}
  .sliders input[type="range"] {{ flex: 1; accent-color: var(--accent); }}
  .meta {{ font-size: 12px; color: var(--muted); margin-bottom: 10px; }}
  #chart {{
    position: relative;
    width: 100%;
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 12px;
    overflow-x: hidden;
  }}
  .frame {{
    position: absolute;
    height: 22px;
    border-radius: 3px;
    border: 1px solid rgba(0, 0, 0, 0.35);
    padding: 0 5px;
    font-size: 11px;
    line-height: 20px;
    color: #111;
    font-weight: 600;
    overflow: hidden;
    text-overflow: ellipsis;
    white-space: nowrap;
    cursor: pointer;
    user-select: none;
  }}
  .frame:hover {{ filter: brightness(1.08); }}
  .frame.dim {{ opacity: 0.28; }}
  .frame.match {{ outline: 2px solid #ffffff; z-index: 2; }}
  #tooltip {{
    position: fixed;
    pointer-events: none;
    display: none;
    background: rgba(17, 19, 23, 0.96);
    border: 1px solid var(--border);
    border-radius: 6px;
    padding: 8px 10px;
    font-size: 12px;
    line-height: 1.45;
    z-index: 10;
    max-width: 420px;
  }}
</style>
</head>
<body>
<header>
  <h1>{escaped_title}</h1>
  <div class="controls">
    <input id="search" type="search" placeholder="Filter frames (e.g. Vision, Swerve)...">
    <button id="reset">Reset Zoom</button>
  </div>
</header>
<section id="splice-panel" class="splice-panel" style="display:none;">
  <div class="splice-row">
    <strong>Time Slice:</strong>
    <label>Start (s) <input id="start-num" type="number" min="0" step="0.05"></label>
    <label>End (s) <input id="end-num" type="number" min="0" step="0.05"></label>
    <button id="full-range">Full Log</button>
    <span id="slice-info"></span>
  </div>
  <div id="timeline-wrap" title="Drag across timeline to splice a time window">
    <div id="timeline-bars"></div>
    <div id="timeline-window"></div>
  </div>
  <div class="sliders">
    <input id="start-slider" type="range" min="0" max="1" step="0.01">
    <input id="end-slider" type="range" min="0" max="1" step="0.01">
  </div>
</section>
<div id="summary" class="meta"></div>
<div id="chart"></div>
<div id="tooltip"></div>
<script>
const INITIAL_ROOT = {tree_json};
const TIMELINE = {timeline_json};
const INCLUDE_LOGGER = {include_logger_js};

let currentRoot = INITIAL_ROOT;
let focusPath = [];
let searchQuery = "";
let sliceStart = 0;
let sliceEnd = TIMELINE ? TIMELINE.duration_sec : 0;

function makeNode(name) {{
  return {{ name, total_ms: 0, self_ms: 0, max_ms: 0, calls: 0, has_explicit_total: false, children_map: {{}} }};
}}

function finalizeNode(node) {{
  const children = Object.values(node.children_map);
  if (children.length === 0) {{
    node.self_ms = node.total_ms;
    node.children = [];
    return node.total_ms;
  }}
  let childSum = 0;
  for (const ch of children) childSum += finalizeNode(ch);
  if (!node.has_explicit_total || childSum > node.total_ms) node.total_ms = childSum;
  node.self_ms = Math.max(0, node.total_ms - childSum);
  node.children = children.sort((a, b) => b.total_ms - a.total_ms);
  return node.total_ms;
}}

function buildTreeForSlice(tStart, tEnd) {{
  if (!TIMELINE || !TIMELINE.buckets || TIMELINE.buckets.length === 0) return INITIAL_ROOT;
  const merged = {{}};
  for (const b of TIMELINE.buckets) {{
    if (b.t1 < tStart || b.t0 > tEnd) continue;
    for (const [k, v] of Object.entries(b.stats)) {{
      const cur = merged[k];
      if (!cur) merged[k] = [v[0], v[1], v[2]];
      else {{
        cur[0] += v[0];
        cur[1] = Math.max(cur[1], v[1]);
        cur[2] += v[2];
      }}
    }}
  }}
  const root = makeNode("RealOutputs");
  const hasTracedRP = Boolean(merged["LogTracer/RobotPeriodic/TotalMS"]);
  for (const [relKey, [totalMs, maxMs, count]] of Object.entries(merged)) {{
    let stackParts = null;
    let isTotal = false;
    if (relKey.startsWith("LogTracer/")) {{
      const parts = relKey.slice("LogTracer/".length).split("/").filter(Boolean);
      if (!parts.length) continue;
      const leaf = parts[parts.length - 1];
      if (leaf === "TotalMS") {{ stackParts = parts.slice(0, -1); isTotal = true; }}
      else stackParts = [...parts.slice(0, -1), leaf.endsWith("MS") ? leaf.slice(0, -2) : leaf];
    }} else if (INCLUDE_LOGGER && relKey.startsWith("Logger/")) {{
      const step = relKey.slice("Logger/".length).replace(/MS$/, "");
      stackParts = ["Logger", ...step.split("/")];
    }} else if (!hasTracedRP && relKey.startsWith("Timing/")) {{
      const parts = relKey.slice("Timing/".length).split("/").filter(Boolean);
      if (!parts.length) continue;
      const leaf = parts[parts.length - 1];
      if (leaf === "TotalMS") {{ stackParts = parts.slice(0, -1); isTotal = true; }}
      else stackParts = [...parts.slice(0, -1), leaf.replace(/MS$/, "")];
    }}
    if (!stackParts) continue;
    let node = root;
    for (const seg of stackParts) {{
      if (!node.children_map[seg]) node.children_map[seg] = makeNode(seg);
      node = node.children_map[seg];
    }}
    node.total_ms += totalMs;
    node.max_ms = Math.max(node.max_ms, maxMs);
    node.calls += count;
    if (isTotal) node.has_explicit_total = true;
  }}
  finalizeNode(root);
  if (root.children.length > 0) {{
    root.calls = Math.max(...root.children.map((c) => c.calls));
  }}
  return root;
}}

function resolveFocusNode(root, path) {{
  let cur = root;
  for (const name of path) {{
    const next = (cur.children || []).find((c) => c.name === name);
    if (!next) return {{ node: root, path: [] }};
    cur = next;
  }}
  return {{ node: cur, path }};
}}

function colorFor(name, isMatch) {{
  if (isMatch) return "#ff4d6d";
  let hash = 2166136261;
  for (let i = 0; i < name.length; i++) {{
    hash ^= name.charCodeAt(i);
    hash = Math.imul(hash, 16777619);
  }}
  const hue = 14 + (Math.abs(hash) % 38);
  const sat = 72 + (Math.abs(hash >> 8) % 20);
  const light = 54 + (Math.abs(hash >> 16) % 16);
  return `hsl(${{hue}}, ${{sat}}%, ${{light}}%)`;
}}

function maxDepth(node) {{
  if (!node.children || node.children.length === 0) return 1;
  let best = 0;
  for (const child of node.children) best = Math.max(best, maxDepth(child));
  return 1 + best;
}}

function renderTimeline() {{
  if (!TIMELINE || !TIMELINE.buckets || TIMELINE.buckets.length === 0) return;
  const panel = document.getElementById("splice-panel");
  panel.style.display = "block";
  const dur = Math.max(TIMELINE.duration_sec, 0.0001);
  const barsEl = document.getElementById("timeline-bars");
  const winEl = document.getElementById("timeline-window");
  const totals = TIMELINE.buckets.map((b) => {{
    let sum = 0;
    for (const [k, v] of Object.entries(b.stats)) {{
      if (k === "LogTracer/RobotPeriodic/TotalMS" || k.endsWith("/TotalMS")) sum += v[0];
    }}
    if (sum === 0) for (const v of Object.values(b.stats)) sum += v[0];
    return sum;
  }});
  const peak = Math.max(...totals, 1e-6);
  barsEl.innerHTML = "";
  TIMELINE.buckets.forEach((b, i) => {{
    const bar = document.createElement("div");
    const inRange = b.t1 >= sliceStart && b.t0 <= sliceEnd;
    bar.className = "tbar" + (inRange ? " in-range" : "");
    bar.style.height = `${{Math.max(8, (totals[i] / peak) * 100)}}%`;
    barsEl.appendChild(bar);
  }});
  const leftPct = (sliceStart / dur) * 100;
  const rightPct = (sliceEnd / dur) * 100;
  winEl.style.left = `${{leftPct}}%`;
  winEl.style.width = `${{Math.max(0.5, rightPct - leftPct)}}%`;
  document.getElementById("slice-info").textContent =
    `${{sliceStart.toFixed(2)}}s - ${{sliceEnd.toFixed(2)}}s of ${{TIMELINE.duration_sec.toFixed(2)}}s`;
}}

function render() {{
  const resolved = resolveFocusNode(currentRoot, focusPath);
  const focusNode = resolved.node;
  focusPath = resolved.path;

  const chart = document.getElementById("chart");
  const summary = document.getElementById("summary");
  const tooltip = document.getElementById("tooltip");
  chart.innerHTML = "";

  const total = focusNode.total_ms || 0;
  const rootTotal = currentRoot.total_ms || 1;
  const depth = maxDepth(focusNode);
  const rowHeight = 24;
  chart.style.height = `${{depth * rowHeight + 24}}px`;

  const avgCycle = focusNode.calls > 0 ? (total / focusNode.calls).toFixed(3) : "0.000";
  summary.textContent = `Focus: ${{focusNode.name}} | Total: ${{total.toFixed(2)}} ms | Avg/call: ${{avgCycle}} ms | Max: ${{focusNode.max_ms.toFixed(3)}} ms | Calls: ${{focusNode.calls}}`;

  const q = searchQuery.trim().toLowerCase();

  function drawNode(node, path, level, leftPct, widthPct) {{
    if (widthPct < 0.08 || node.total_ms <= 0) return;
    const isMatch = q.length > 0 && node.name.toLowerCase().includes(q);
    const el = document.createElement("div");
    el.className = "frame" + (q.length > 0 ? (isMatch ? " match" : " dim") : "");
    el.style.left = `calc(${{leftPct}}% + 12px)`;
    el.style.width = `calc(${{widthPct}}% - 24px * ${{widthPct / 100}})`;
    el.style.top = `${{(depth - 1 - level) * rowHeight + 12}}px`;
    el.style.background = colorFor(node.name, isMatch);
    const pctRoot = ((node.total_ms / rootTotal) * 100).toFixed(1);
    el.textContent = `${{node.name}} (${{node.total_ms.toFixed(2)}} ms, ${{pctRoot}}%)`;

    el.addEventListener("click", (e) => {{
      e.stopPropagation();
      focusPath = path;
      render();
    }});
    el.addEventListener("mousemove", (e) => {{
      const avg = node.calls > 0 ? (node.total_ms / node.calls).toFixed(3) : "0.000";
      tooltip.style.display = "block";
      tooltip.style.left = `${{Math.min(window.innerWidth - 320, e.clientX + 12)}}px`;
      tooltip.style.top = `${{Math.min(window.innerHeight - 130, e.clientY + 12)}}px`;
      tooltip.innerHTML =
        `<strong>${{node.name}}</strong><br>` +
        `Total: ${{node.total_ms.toFixed(3)}} ms (${{pctRoot}}% of root)<br>` +
        `Self: ${{node.self_ms.toFixed(3)}} ms<br>` +
        `Avg/call: ${{avg}} ms | Max: ${{node.max_ms.toFixed(3)}} ms | Calls: ${{node.calls}}`;
    }});
    el.addEventListener("mouseleave", () => {{
      tooltip.style.display = "none";
    }});

    chart.appendChild(el);

    let cursor = leftPct;
    for (const child of node.children || []) {{
      const childPct = total > 0 ? (child.total_ms / total) * widthPct : 0;
      drawNode(child, [...path, child.name], level + 1, cursor, childPct);
      cursor += childPct;
    }}
  }}

  drawNode(focusNode, focusPath, 0, 0, 100);
}}

function applySlice(newStart, newEnd) {{
  if (!TIMELINE) return;
  const dur = TIMELINE.duration_sec;
  sliceStart = Math.max(0, Math.min(dur, newStart));
  sliceEnd = Math.max(sliceStart, Math.min(dur, newEnd));
  document.getElementById("start-num").value = sliceStart.toFixed(2);
  document.getElementById("end-num").value = sliceEnd.toFixed(2);
  document.getElementById("start-slider").value = sliceStart;
  document.getElementById("end-slider").value = sliceEnd;
  currentRoot = buildTreeForSlice(sliceStart, sliceEnd);
  renderTimeline();
  render();
}}

if (TIMELINE && TIMELINE.buckets && TIMELINE.buckets.length > 0) {{
  const dur = TIMELINE.duration_sec;
  const sSlider = document.getElementById("start-slider");
  const eSlider = document.getElementById("end-slider");
  const sNum = document.getElementById("start-num");
  const eNum = document.getElementById("end-num");
  const step = Math.max(0.01, dur / 200);
  for (const el of [sSlider, eSlider, sNum, eNum]) {{
    el.max = dur.toFixed(4);
    el.step = step.toFixed(4);
  }}
  sSlider.addEventListener("input", () => applySlice(parseFloat(sSlider.value), Math.max(parseFloat(sSlider.value), sliceEnd)));
  eSlider.addEventListener("input", () => applySlice(Math.min(sliceStart, parseFloat(eSlider.value)), parseFloat(eSlider.value)));
  sNum.addEventListener("change", () => applySlice(parseFloat(sNum.value) || 0, sliceEnd));
  eNum.addEventListener("change", () => applySlice(sliceStart, parseFloat(eNum.value) || dur));
  document.getElementById("full-range").addEventListener("click", () => applySlice(0, dur));

  const wrap = document.getElementById("timeline-wrap");
  let dragAnchor = null;
  const secFromEvent = (e) => {{
    const rect = wrap.getBoundingClientRect();
    const frac = Math.max(0, Math.min(1, (e.clientX - rect.left) / Math.max(1, rect.width)));
    return frac * dur;
  }};
  wrap.addEventListener("mousedown", (e) => {{ dragAnchor = secFromEvent(e); }});
  window.addEventListener("mousemove", (e) => {{
    if (dragAnchor === null) return;
    const t = secFromEvent(e);
    applySlice(Math.min(dragAnchor, t), Math.max(dragAnchor, t));
  }});
  window.addEventListener("mouseup", () => {{ dragAnchor = null; }});

  applySlice(0, dur);
}} else {{
  render();
}}

document.getElementById("reset").addEventListener("click", () => {{
  focusPath = [];
  render();
}});
document.getElementById("search").addEventListener("input", (e) => {{
  searchQuery = e.target.value;
  render();
}});
window.addEventListener("resize", render);
</script>
</body>
</html>
"""


def write_flamegraph(
    wpilog_path: str | Path,
    output_path: str | Path | None = None,
    *,
    fmt: str = "html",
    start_sec: float | None = None,
    end_sec: float | None = None,
    include_logger: bool = True,
) -> Path:
    """Generate a flamegraph file (`.html` or `.folded`) from `/RealOutputs/` in a `.wpilog`."""
    in_path = Path(wpilog_path)
    if fmt not in ("html", "folded"):
        raise ValueError(f"Unsupported flamegraph format: {fmt}")

    out_path = (
        Path(output_path)
        if output_path is not None
        else in_path.with_name(f"{in_path.stem}_flamegraph.{fmt}")
    )
    timeline = read_real_outputs_timeline(in_path, start_sec=start_sec, end_sec=end_sec)
    tree = build_flame_tree(timeline.aggregate(), include_logger=include_logger)
    content = (
        to_html(
            tree,
            title=f"Flamegraph: {in_path.name}",
            timeline=timeline,
            include_logger=include_logger,
        )
        if fmt == "html"
        else to_folded_stacks(tree)
    )
    out_path.write_text(content, encoding="utf-8")
    return out_path


def main(argv: list[str] | None = None) -> int:
    """CLI entrypoint for generating flamegraphs from `.wpilog` `RealOutputs`."""
    parser = argparse.ArgumentParser(
        description="Generate a flamegraph from /RealOutputs/ timing data in a .wpilog file."
    )
    parser.add_argument("wpilog", help="Path to input .wpilog file")
    parser.add_argument("-o", "--output", help="Output file path (.html or .folded)")
    parser.add_argument(
        "--format",
        choices=("html", "folded"),
        default="html",
        help="Output format (default: html)",
    )
    parser.add_argument(
        "--start", type=float, default=None, help="Start time (seconds)"
    )
    parser.add_argument("--end", type=float, default=None, help="End time (seconds)")
    parser.add_argument(
        "--no-logger",
        action="store_true",
        help="Exclude /RealOutputs/Logger/*MS overhead entries",
    )
    args = parser.parse_args(argv)
    out = write_flamegraph(
        args.wpilog,
        args.output,
        fmt=args.format,
        start_sec=args.start,
        end_sec=args.end,
        include_logger=not args.no_logger,
    )
    print(f"Wrote flamegraph to {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
