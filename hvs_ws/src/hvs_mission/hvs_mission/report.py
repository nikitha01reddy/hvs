"""Mission + inspection report generation (pure Python, pytest-covered).

Builds a Markdown + JSON report from the mission event log and the
inspection session's records.jsonl (written by hvs_inspection.
inspection_recorder). Reports land in reports/ as audit-ready,
date-stamped maintenance evidence.
"""
from __future__ import annotations

import json
import os
from datetime import datetime, timezone
from typing import List, Optional


def load_records(records_path: str) -> List[dict]:
    records = []
    if records_path and os.path.isfile(records_path):
        with open(records_path) as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                try:
                    records.append(json.loads(line))
                except json.JSONDecodeError:
                    continue
    return records


def find_latest_session(data_dir: str) -> Optional[str]:
    """Latest inspection_data/session_*/records.jsonl, or None."""
    if not os.path.isdir(data_dir):
        return None
    sessions = sorted(d for d in os.listdir(data_dir) if d.startswith("session_"))
    for session in reversed(sessions):
        path = os.path.join(data_dir, session, "records.jsonl")
        if os.path.isfile(path):
            return path
    return None


def generate_report(mission_id: str, events: List[dict], records: List[dict],
                    reports_dir: str, summary: dict) -> str:
    """Write <reports_dir>/<mission_id>.md and .json; returns the .md path."""
    os.makedirs(reports_dir, exist_ok=True)
    anomalies = [r for r in records
                 if (r.get("thermal_stats") or {}).get("anomaly")]
    doc = {
        "mission_id": mission_id,
        "generated_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "summary": summary,
        "inspection_records": records,
        "thermal_anomalies": [r["record_id"] for r in anomalies],
        "events": events,
    }
    json_path = os.path.join(reports_dir, mission_id + ".json")
    with open(json_path, "w") as f:
        json.dump(doc, f, indent=2)

    lines = [
        f"# HVS-Bot Mission Report — {mission_id}",
        "",
        f"Generated: {doc['generated_utc']}",
        "",
        "## Summary",
        "",
    ]
    for k, v in summary.items():
        lines.append(f"- **{k.replace('_', ' ')}**: {v}")
    lines += ["", f"## Inspection records ({len(records)})", ""]
    if records:
        lines.append("| Record | Label | Pose (frame x, y, yaw) | T max (°C) | Anomaly |")
        lines.append("|---|---|---|---|---|")
        for r in records:
            pose = r.get("pose") or {}
            ts = r.get("thermal_stats") or {}
            pose_s = f"{pose.get('frame','?')} {pose.get('x','?')}, {pose.get('y','?')}, {pose.get('yaw','?')}"
            lines.append(f"| {r.get('record_id','?')} | {r.get('label','')} | {pose_s} "
                         f"| {ts.get('t_max','–')} | {'**YES**' if ts.get('anomaly') else 'no'} |")
    else:
        lines.append("_No inspection records captured._")
    lines += ["", f"## Thermal anomalies flagged ({len(anomalies)})", ""]
    if anomalies:
        for r in anomalies:
            ts = r["thermal_stats"]
            lines.append(f"- `{r['record_id']}` — max {ts['t_max']} °C "
                         f"(mean {ts['t_mean']} °C, threshold {ts['hotspot_threshold']} °C), "
                         f"pose {r.get('pose')}")
        lines.append("")
        lines.append("> Anomaly flags are threshold classifications from the MLX90640 "
                     "(±1–2 °C typical accuracy, emissivity-dependent). A qualified "
                     "engineer must verify before maintenance action (docs/SAFETY.md).")
    else:
        lines.append("_None._")
    lines += ["", "## Mission events", ""]
    for e in events:
        lines.append(f"- `{e.get('utc','')}` — {e.get('event','')}")
    lines.append("")

    md_path = os.path.join(reports_dir, mission_id + ".md")
    with open(md_path, "w") as f:
        f.write("\n".join(lines))
    return md_path
