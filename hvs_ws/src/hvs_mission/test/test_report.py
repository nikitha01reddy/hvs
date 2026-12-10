"""Unit tests for mission report generation (no ROS)."""
import json
import os

from hvs_mission.report import (find_latest_session, generate_report,
                                load_records)

RECORDS = [
    {"record_id": "20261103T051500Z_transformer_bay_1", "label": "transformer_bay_1",
     "utc": "2026-11-03T05:15:00+00:00",
     "pose": {"frame": "map", "x": 2.0, "y": 0.0, "yaw": 0.0},
     "image": "a_rgb.jpg", "thermal": "a_thermal.npy",
     "thermal_stats": {"t_min": 21.0, "t_max": 84.5, "t_mean": 29.0,
                       "hotspot_count": 6, "hotspot_threshold": 54.0,
                       "anomaly": True, "max_pixel": [11, 17]}},
    {"record_id": "20261103T052000Z_busbar_section", "label": "busbar_section",
     "utc": "2026-11-03T05:20:00+00:00",
     "pose": {"frame": "map", "x": 1.0, "y": 4.0, "yaw": -1.57},
     "image": "b_rgb.jpg", "thermal": "b_thermal.npy",
     "thermal_stats": {"t_min": 20.0, "t_max": 31.0, "t_mean": 24.0,
                       "hotspot_count": 0, "hotspot_threshold": 49.0,
                       "anomaly": False, "max_pixel": [3, 4]}},
]


def _write_session(tmp_path):
    data_dir = tmp_path / "inspection_data"
    for name in ("session_20261101T000000Z", "session_20261103T051000Z"):
        d = data_dir / name
        d.mkdir(parents=True)
        with open(d / "records.jsonl", "w") as f:
            for r in RECORDS:
                f.write(json.dumps(r) + "\n")
    return str(data_dir)


def test_find_latest_session(tmp_path):
    data_dir = _write_session(tmp_path)
    latest = find_latest_session(data_dir)
    assert latest and "session_20261103T051000Z" in latest
    assert find_latest_session(str(tmp_path / "missing")) is None


def test_load_records_skips_bad_lines(tmp_path):
    path = tmp_path / "records.jsonl"
    path.write_text(json.dumps(RECORDS[0]) + "\nnot json\n\n")
    records = load_records(str(path))
    assert len(records) == 1


def test_generate_report(tmp_path):
    reports_dir = str(tmp_path / "reports")
    events = [{"utc": "2026-11-03T05:14:00+00:00", "event": "mission started"},
              {"utc": "2026-11-03T05:30:00+00:00", "event": "home_reached"}]
    md = generate_report("mission_test", events, RECORDS, reports_dir,
                         {"mission_id": "mission_test", "result": "complete"})
    assert os.path.isfile(md)
    text = open(md).read()
    assert "transformer_bay_1" in text
    assert "84.5" in text                       # anomaly temperature surfaced
    assert "qualified engineer" in text         # verification caveat present
    js = json.load(open(os.path.join(reports_dir, "mission_test.json")))
    assert js["thermal_anomalies"] == ["20261103T051500Z_transformer_bay_1"]
    assert len(js["inspection_records"]) == 2
    assert len(js["events"]) == 2
