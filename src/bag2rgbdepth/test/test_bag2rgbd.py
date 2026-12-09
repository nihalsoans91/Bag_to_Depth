"""Tests for scripts/bag2rgbd.py. Run with:  pytest src/bag2rgbdepth/test"""

import csv
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import bag2rgbd  # noqa: E402
from bag2rgbd import match_stamps  # noqa: E402

MS = 1_000_000


# ---------------------------------------------------------------- matching --

def test_identical_stamps_pair_up():
    s = [i * 33 * MS for i in range(10)]
    pairs = match_stamps(s, s, 5 * MS)
    assert [(p.rgb_idx, p.depth_idx) for p in pairs] == [(i, i) for i in range(10)]


def test_dropped_depth_frame_does_not_shift_pairs():
    rgb = [i * 33 * MS for i in range(10)]
    depth = [t + 2 * MS for i, t in enumerate(rgb) if i != 4]  # depth #4 dropped
    pairs = match_stamps(rgb, depth, 10 * MS)
    assert len(pairs) == 9
    assert all(abs(p.dt_ns) == 2 * MS for p in pairs)
    assert 4 not in [p.rgb_idx for p in pairs]


def test_different_rates_one_to_one():
    rgb = [i * 33 * MS for i in range(30)]        # 30 Hz
    depth = [i * 66 * MS + MS for i in range(15)]  # 15 Hz
    pairs = match_stamps(rgb, depth, 10 * MS)
    assert len(pairs) == 15
    assert len({p.depth_idx for p in pairs}) == 15
    assert len({p.rgb_idx for p in pairs}) == 15


def test_out_of_tolerance_rejected():
    assert match_stamps([0], [50 * MS], 20 * MS) == []


def test_empty():
    assert match_stamps([], [1], MS) == []


# ------------------------------------------------------------- end-to-end --

def _write_bag(path: Path, rgb_stamps, depth_stamps, depth_encoding="16UC1"):
    from rosbags.rosbag1 import Writer
    from rosbags.typesys import Stores, get_typestore

    ts = get_typestore(Stores.ROS1_NOETIC)
    Image = ts.types["sensor_msgs/msg/Image"]
    Header = ts.types["std_msgs/msg/Header"]
    Time = ts.types["builtin_interfaces/msg/Time"]
    h, w = 4, 6

    def make(stamp_ns, enc, arr, seq):
        return Image(
            header=Header(seq=seq, stamp=Time(sec=stamp_ns // 10**9,
                                              nanosec=stamp_ns % 10**9),
                          frame_id="cam"),
            height=h, width=w, encoding=enc, is_bigendian=0,
            step=w * arr.dtype.itemsize * (3 if arr.ndim == 3 else 1),
            data=np.frombuffer(arr.tobytes(), np.uint8))

    events = []
    for i, t in enumerate(rgb_stamps):
        # RGB pixel value encodes the stamp in ms (mod 256) -> lets us check pairing.
        arr = np.full((h, w, 3), (t // MS) % 256, np.uint8)
        events.append((t, "/camera/rgb/image_raw", make(t, "rgb8", arr, i)))
    for i, t in enumerate(depth_stamps):
        if depth_encoding == "32FC1":
            arr = np.full((h, w), ((t // MS) % 60000) / 1000.0, np.float32)  # metres
        else:
            arr = np.full((h, w), (t // MS) % 60000, np.uint16)
        events.append((t, "/camera/depth_registered/image_raw",
                       make(t, depth_encoding, arr, i)))
    # Record time = stamp + random transport delay, so bag order != stamp order.
    rng = np.random.default_rng(0)
    events = [(t + int(rng.integers(0, 40 * MS)), topic, m) for t, topic, m in events]
    events.sort(key=lambda e: e[0])

    with Writer(path) as wr:
        conns = {
            topic: wr.add_connection(topic, "sensor_msgs/msg/Image", typestore=ts)
            for topic in ("/camera/rgb/image_raw", "/camera/depth_registered/image_raw")
        }
        for rec_t, topic, msg in events:
            wr.write(conns[topic], rec_t,
                     ts.serialize_ros1(msg, "sensor_msgs/msg/Image"))


@pytest.mark.parametrize("depth_encoding", ["16UC1", "32FC1"])
def test_extract_pairs_are_synchronized(tmp_path, depth_encoding):
    rng = np.random.default_rng(1)
    base = 1_700_000_000 * 10**9
    rgb = [base + i * 33 * MS + int(rng.integers(-2, 3)) * MS for i in range(60)]
    depth = [base + i * 66 * MS + 5 * MS for i in range(30)]
    depth = [t for i, t in enumerate(depth) if i not in (7, 8, 20)]  # drops
    bag = tmp_path / "test.bag"
    _write_bag(bag, rgb, depth, depth_encoding)

    out = tmp_path / "out"
    pairs = bag2rgbd.extract(bag, out, rgb_ext="png", log=lambda *_: None)
    assert len(pairs) == 27

    rows = list(csv.DictReader(open(out / "associations.csv")))
    assert len(rows) == 27
    for row in rows:
        n = int(row["index"])
        assert abs(float(row["dt_ms"])) <= 20
        rgb_img = cv2.imread(str(out / row["rgb_file"]))
        depth_mm = cv2.imread(str(out / row["depth_file"]), cv2.IMREAD_UNCHANGED)
        assert depth_mm.dtype == np.uint16
        np.testing.assert_array_equal(np.load(out / f"depth/dframe{n}.npy"), depth_mm)
        rgb_ms = round(float(row["rgb_stamp"]) * 1000)
        depth_ms = round(float(row["depth_stamp"]) * 1000)
        # Image content really comes from the stamps listed in the CSV.
        assert rgb_img[0, 0, 0] == rgb_ms % 256
        assert depth_mm[0, 0] == depth_ms % 60000  # mm, also for 32FC1 metres
        assert abs(rgb_ms - depth_ms) <= 20
