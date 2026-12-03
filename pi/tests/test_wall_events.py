import subprocess
import sys
from pathlib import Path

import pytest

from swimtrack.main import Tracker
from swimtrack.uplink import build_wall_event

PI_DIR = Path(__file__).resolve().parent.parent
DATA_DIRS = [PI_DIR / "data", PI_DIR.parent / "data"]


def find_data(name):
    return next((d / name for d in DATA_DIRS if (d / name).exists()), None)


def test_wall_event_format():
    msg = build_wall_event("000000000001", 3, 25.0, 1700000012.34567, 1700000013.1, 9)
    assert msg["type"] == "wall_event"
    assert msg["data"] == {"tag_id": "000000000001", "lap_number": 3, "wall_x_m": 25.0,
                           "touch_timestamp": 1700000012.346, "push_off_timestamp": 1700000013.1,
                           "length_stroke_count": 9}


def test_wall_event_without_push_off():
    assert build_wall_event("T", 1, 0.0, 10.0, None, 0)["data"]["push_off_timestamp"] is None


@pytest.mark.skipif(find_data("session7.bin") is None, reason="session7.bin not found")
def test_tracker_queues_one_event_per_wall():
    lines = subprocess.run([sys.executable, str(PI_DIR / "tools" / "sim.py"), str(find_data("session7.bin")),
                            "--speed", "0"], capture_output=True, text=True, check=True).stdout
    tr = Tracker()
    msgs = []
    for line in lines.splitlines():
        tr.handle_line(line)
        msgs += tr.drain_outbox()
    st = tr.tags["000000000001"]
    assert len(msgs) == st.walls.lengths == 5
    data = [m["data"] for m in msgs]
    assert [d["lap_number"] for d in data] == [1, 2, 3, 4, 5]
    assert [d["wall_x_m"] for d in data] == [25.0, 0.0, 25.0, 0.0, 25.0]
    assert [d["length_stroke_count"] for d in data] == st.length_strokes
    assert tr.drain_outbox() == []


def test_outbox_empty_without_walls():
    tr = Tracker()
    assert tr.drain_outbox() == []
