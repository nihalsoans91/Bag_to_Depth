#!/usr/bin/env python3
"""Offline, timestamp-synchronized RGB + depth extraction from ROS bags.

Reads the bag file directly (no roscore, no ``rosbag play``) using the pure
Python ``rosbags`` package, so every message in the bag is seen exactly once
and nothing is dropped. RGB and depth frames are paired by their
``header.stamp`` (nearest neighbour, one-to-one, within ``--max-dt``), and each
pair is written with the *same* index, so ``rgb/frame42`` and
``depth/dframe42`` were captured at (almost) the same instant. A
``associations.csv`` file lists every pair with both timestamps and their
difference.

Works with ROS1 ``.bag`` files and ROS2 bag directories / ``.mcap``.

Usage:
    bag2rgbd.py recording.bag                       # -> recording_rgbd/
    bag2rgbd.py session1/ session2/ -o /data/out    # every bag in folders
    bag2rgbd.py recording.bag --list-topics
"""

from __future__ import annotations

import argparse
import bisect
import csv
import sys
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

DEFAULT_RGB_TOPICS = (
    "/camera/rgb/image_raw",
    "/camera/color/image_raw",
    "/camera/rgb/image_color",
    "/camera/rgb/image_rect_color",
)
DEFAULT_DEPTH_TOPICS = (
    "/camera/depth_registered/image_raw",
    "/camera/aligned_depth_to_color/image_raw",
    "/camera/depth/image_raw",
    "/camera/depth_registered/image",
    "/camera/depth/image_rect_raw",
)
IMAGE_TYPES = {"sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage"}


# --------------------------------------------------------------------------- #
# Synchronization
# --------------------------------------------------------------------------- #

@dataclass(frozen=True)
class Pair:
    rgb_idx: int
    depth_idx: int
    rgb_stamp: int    # nanoseconds
    depth_stamp: int  # nanoseconds

    @property
    def dt_ns(self) -> int:
        return self.depth_stamp - self.rgb_stamp


def _nearest(sorted_stamps: list[int], t: int) -> int:
    """Index of the element of ``sorted_stamps`` closest to ``t``."""
    j = bisect.bisect_left(sorted_stamps, t)
    if j == 0:
        return 0
    if j == len(sorted_stamps):
        return j - 1
    return j if sorted_stamps[j] - t < t - sorted_stamps[j - 1] else j - 1


def match_stamps(rgb_stamps: list[int], depth_stamps: list[int],
                 max_dt_ns: int) -> list[Pair]:
    """Pair RGB and depth timestamps one-to-one.

    A pair (r, d) is kept only if d is r's nearest depth frame AND r is d's
    nearest RGB frame (mutual nearest neighbours) and they are within
    ``max_dt_ns``. This never reuses a frame and never pairs a frame with a
    neighbour's partner, even when the two streams run at different rates or
    one of them drops frames.
    """
    if not rgb_stamps or not depth_stamps:
        return []
    r_order = sorted(range(len(rgb_stamps)), key=rgb_stamps.__getitem__)
    d_order = sorted(range(len(depth_stamps)), key=depth_stamps.__getitem__)
    r_sorted = [rgb_stamps[k] for k in r_order]
    d_sorted = [depth_stamps[k] for k in d_order]

    pairs = []
    for ri, rt in enumerate(r_sorted):
        di = _nearest(d_sorted, rt)
        dt = d_sorted[di]
        if abs(dt - rt) > max_dt_ns:
            continue
        if _nearest(r_sorted, dt) != ri:
            continue
        pairs.append(Pair(r_order[ri], d_order[di], rt, dt))
    return pairs


# --------------------------------------------------------------------------- #
# Image decoding
# --------------------------------------------------------------------------- #

_NP_DTYPES = {
    "8UC1": np.uint8, "8UC3": np.uint8, "8UC4": np.uint8,
    "mono8": np.uint8, "rgb8": np.uint8, "bgr8": np.uint8,
    "rgba8": np.uint8, "bgra8": np.uint8,
    "mono16": np.uint16, "16UC1": np.uint16, "32FC1": np.float32,
}


def decode_image(msg) -> tuple[np.ndarray, str]:
    """Return (array, encoding) for a sensor_msgs Image or CompressedImage."""
    if hasattr(msg, "encoding"):  # sensor_msgs/Image
        enc = msg.encoding
        if enc not in _NP_DTYPES and not enc.startswith("bayer"):
            raise ValueError(f"unsupported encoding {enc!r}")
        dtype = np.dtype(_NP_DTYPES.get(enc, np.uint8))
        if msg.is_bigendian:
            dtype = dtype.newbyteorder(">")
        row = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(
            msg.height, msg.step)
        n_bytes = msg.width * _channels(enc) * dtype.itemsize
        arr = row[:, :n_bytes].copy().view(dtype)
        ch = _channels(enc)
        arr = arr.reshape((msg.height, msg.width, ch) if ch > 1
                          else (msg.height, msg.width))
        return arr.astype(dtype.newbyteorder("=")), enc

    # sensor_msgs/CompressedImage
    fmt = msg.format.lower()
    buf = np.asarray(msg.data, dtype=np.uint8)
    if "compresseddepth" in fmt:
        # compressed_depth_image_transport prepends a 12-byte config header.
        img = cv2.imdecode(buf[12:], cv2.IMREAD_UNCHANGED)
        if img is None:
            raise ValueError("could not decode compressedDepth image")
        if "32fc1" in fmt:
            depth_q_a, depth_q_b = np.frombuffer(buf[4:12].tobytes(), "<f4")
            out = np.zeros(img.shape, np.float32)
            valid = img > 0
            out[valid] = depth_q_a / (img[valid].astype(np.float32) - depth_q_b)
            return out, "32FC1"
        return img, "16UC1"
    img = cv2.imdecode(buf, cv2.IMREAD_UNCHANGED)
    if img is None:
        raise ValueError(f"could not decode compressed image ({msg.format})")
    if img.ndim == 2:
        return img, "mono16" if img.dtype == np.uint16 else "mono8"
    return img, "bgra8" if img.shape[2] == 4 else "bgr8"


def _channels(enc: str) -> int:
    if enc in ("rgb8", "bgr8", "8UC3"):
        return 3
    if enc in ("rgba8", "bgra8", "8UC4"):
        return 4
    return 1


def to_bgr(img: np.ndarray, enc: str) -> np.ndarray:
    conv = {
        "rgb8": cv2.COLOR_RGB2BGR, "rgba8": cv2.COLOR_RGBA2BGR,
        "bgra8": cv2.COLOR_BGRA2BGR, "mono8": cv2.COLOR_GRAY2BGR,
        "8UC1": cv2.COLOR_GRAY2BGR,
        "bayer_rggb8": cv2.COLOR_BayerBG2BGR, "bayer_bggr8": cv2.COLOR_BayerRG2BGR,
        "bayer_gbrg8": cv2.COLOR_BayerGR2BGR, "bayer_grbg8": cv2.COLOR_BayerGB2BGR,
    }.get(enc)
    if enc == "mono16":
        img = (img >> 8).astype(np.uint8)
        conv = cv2.COLOR_GRAY2BGR
    return cv2.cvtColor(img, conv) if conv is not None else img


def depth_to_mm(depth: np.ndarray, enc: str) -> np.ndarray:
    """Depth as uint16 millimetres (0 = invalid)."""
    if enc == "32FC1":  # metres, NaN = invalid
        mm = np.nan_to_num(depth, nan=0.0, posinf=0.0, neginf=0.0) * 1000.0
        return np.clip(np.rint(mm), 0, 65535).astype(np.uint16)
    return depth.astype(np.uint16)


def depth_preview(depth_mm: np.ndarray) -> np.ndarray:
    """8-bit, per-frame normalized depth for quick viewing."""
    max_val = int(depth_mm.max()) if depth_mm.size else 0
    if max_val == 0:
        return np.zeros(depth_mm.shape, np.uint8)
    return (depth_mm.astype(np.float32) * (255.0 / max_val)).astype(np.uint8)


# --------------------------------------------------------------------------- #
# Extraction
# --------------------------------------------------------------------------- #

def _stamp_ns(msg, bag_time_ns: int, use_bag_time: bool) -> int:
    if use_bag_time:
        return bag_time_ns
    st = msg.header.stamp
    ns = st.sec * 1_000_000_000 + st.nanosec
    return ns if ns > 0 else bag_time_ns


def _pick_topic(reader: AnyReader, wanted: str | None,
                defaults: tuple[str, ...], kind: str) -> str:
    image_topics = sorted({c.topic for c in reader.connections
                           if c.msgtype in IMAGE_TYPES})
    if wanted:
        if wanted not in image_topics:
            raise SystemExit(f"{kind} topic {wanted!r} not found. "
                             f"Image topics in bag: {image_topics}")
        return wanted
    for t in defaults:
        if t in image_topics:
            return t
    # Fallback heuristic on topic name.
    keyword = "depth" if kind == "depth" else ("rgb", "color")
    for t in image_topics:
        if (kind == "depth" and keyword in t) or \
           (kind == "rgb" and any(k in t for k in keyword) and "depth" not in t):
            return t
    raise SystemExit(f"Could not find a {kind} topic; pass --{kind}-topic. "
                     f"Image topics in bag: {image_topics}")


def _read_stamps(reader: AnyReader, topic: str, use_bag_time: bool) -> list[int]:
    conns = [c for c in reader.connections if c.topic == topic]
    stamps = []
    for conn, t, raw in reader.messages(connections=conns):
        msg = reader.deserialize(raw, conn.msgtype)
        stamps.append(_stamp_ns(msg, t, use_bag_time))
    return stamps


def extract(bag: Path, out_dir: Path, rgb_topic: str | None = None,
            depth_topic: str | None = None, max_dt: float = 0.02,
            use_bag_time: bool = False, save_npy: bool = True,
            save_preview: bool = True, rgb_ext: str = "jpg",
            log=print) -> list[Pair]:
    typestore = get_typestore(Stores.ROS1_NOETIC)
    with AnyReader([bag], default_typestore=typestore) as reader:
        rgb_topic = _pick_topic(reader, rgb_topic, DEFAULT_RGB_TOPICS, "rgb")
        depth_topic = _pick_topic(reader, depth_topic, DEFAULT_DEPTH_TOPICS, "depth")
        log(f"  rgb topic:   {rgb_topic}")
        log(f"  depth topic: {depth_topic}")

        # Pass 1: timestamps only -> pairing.
        rgb_stamps = _read_stamps(reader, rgb_topic, use_bag_time)
        depth_stamps = _read_stamps(reader, depth_topic, use_bag_time)
        pairs = match_stamps(rgb_stamps, depth_stamps, int(max_dt * 1e9))
        log(f"  {len(rgb_stamps)} rgb msgs, {len(depth_stamps)} depth msgs "
            f"-> {len(pairs)} synchronized pairs (max dt {max_dt * 1e3:.1f} ms)")
        if not pairs:
            return pairs

        # Pass 2: decode and write only the paired frames.
        rgb_out = out_dir / "rgb"
        depth_out = out_dir / "depth"
        rgb_out.mkdir(parents=True, exist_ok=True)
        depth_out.mkdir(parents=True, exist_ok=True)

        out_idx_rgb = {p.rgb_idx: n for n, p in enumerate(pairs)}
        out_idx_depth = {p.depth_idx: n for n, p in enumerate(pairs)}
        counters = {rgb_topic: 0, depth_topic: 0}
        conns = [c for c in reader.connections
                 if c.topic in (rgb_topic, depth_topic)]
        for conn, _t, raw in reader.messages(connections=conns):
            k = counters[conn.topic]
            counters[conn.topic] += 1
            if conn.topic == rgb_topic:
                n = out_idx_rgb.get(k)
                if n is None:
                    continue
                img, enc = decode_image(reader.deserialize(raw, conn.msgtype))
                bgr = to_bgr(img, enc)
                cv2.imwrite(str(rgb_out / f"frame{n}.{rgb_ext}"), bgr)
                if save_npy:
                    np.save(rgb_out / f"frame{n}.npy", bgr)
            else:
                n = out_idx_depth.get(k)
                if n is None:
                    continue
                img, enc = decode_image(reader.deserialize(raw, conn.msgtype))
                mm = depth_to_mm(img, enc)
                cv2.imwrite(str(depth_out / f"dframe{n}.png"), mm)  # lossless 16-bit
                if save_npy:
                    np.save(depth_out / f"dframe{n}.npy", mm)
                if save_preview:
                    cv2.imwrite(str(depth_out / f"dframe{n}.jpg"), depth_preview(mm))

    with open(out_dir / "associations.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["index", "rgb_stamp", "depth_stamp", "dt_ms",
                    "rgb_file", "depth_file"])
        for n, p in enumerate(pairs):
            w.writerow([n, _fmt_ns(p.rgb_stamp), _fmt_ns(p.depth_stamp),
                        f"{p.dt_ns / 1e6:.3f}", f"rgb/frame{n}.{rgb_ext}",
                        f"depth/dframe{n}.png"])
    dts = np.abs([p.dt_ns / 1e6 for p in pairs])
    log(f"  wrote {len(pairs)} pairs to {out_dir}  "
        f"(|dt| mean {dts.mean():.2f} ms, max {dts.max():.2f} ms)")
    return pairs


def _fmt_ns(ns: int) -> str:
    return f"{ns // 1_000_000_000}.{ns % 1_000_000_000:09d}"


def find_bags(inputs: list[Path]) -> list[Path]:
    bags = []
    for p in inputs:
        if p.is_dir() and (p / "metadata.yaml").exists():  # ROS2 bag directory
            bags.append(p)
        elif p.is_dir():
            bags.extend(sorted(p.rglob("*.bag")))
            bags.extend(sorted(m.parent for m in p.rglob("metadata.yaml")))
        elif p.exists():
            bags.append(p)
        else:
            raise SystemExit(f"No such file or directory: {p}")
    return bags


def list_topics(bag: Path) -> None:
    with AnyReader([bag], default_typestore=get_typestore(Stores.ROS1_NOETIC)) as r:
        for c in sorted(r.connections, key=lambda c: c.topic):
            print(f"  {c.topic:50s} {c.msgtype:35s} {c.msgcount} msgs")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("inputs", nargs="+", type=Path,
                    help="bag files, ROS2 bag dirs, or folders to search for bags")
    ap.add_argument("-o", "--output", type=Path,
                    help="output root (default: <bag name>_rgbd next to each bag)")
    ap.add_argument("--rgb-topic", help="default: auto-detect")
    ap.add_argument("--depth-topic", help="default: auto-detect")
    ap.add_argument("--max-dt", type=float, default=0.02,
                    help="max |t_rgb - t_depth| in seconds for a pair (default 0.02)")
    ap.add_argument("--use-bag-time", action="store_true",
                    help="pair by bag record time instead of header.stamp")
    ap.add_argument("--rgb-format", choices=("jpg", "png"), default="jpg")
    ap.add_argument("--no-npy", action="store_true", help="skip .npy files")
    ap.add_argument("--no-preview", action="store_true",
                    help="skip 8-bit depth preview .jpg")
    ap.add_argument("--list-topics", action="store_true",
                    help="print topics in each bag and exit")
    args = ap.parse_args(argv)

    bags = find_bags(args.inputs)
    if not bags:
        print("No bags found.", file=sys.stderr)
        return 1

    for bag in bags:
        print(f"{bag}")
        if args.list_topics:
            list_topics(bag)
            continue
        name = bag.stem if bag.is_file() else bag.name
        out = (args.output / name) if args.output else bag.parent / f"{name}_rgbd"
        if args.output and len(bags) == 1:
            out = args.output
        extract(bag, out, args.rgb_topic, args.depth_topic, args.max_dt,
                args.use_bag_time, not args.no_npy, not args.no_preview,
                args.rgb_format)
    return 0


if __name__ == "__main__":
    sys.exit(main())
