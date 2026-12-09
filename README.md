# bag2rgbdepth

A ROS package for extracting RGB and depth image frames from `.bag` files. Frames are saved as both JPEG (for viewing) and NumPy `.npy` arrays (for processing). Available as both Python scripts and a C++ ROS node.

---

## Prerequisites

| Dependency | Version |
|---|---|
| ROS | Kinetic / Melodic / Noetic |
| Python | 3.8+ |
| OpenCV | 3.x or 4.x |
| NumPy | any recent |
| cv_bridge | (included with ROS desktop-full) |

---

## Installation

### Offline extractor (recommended, no ROS needed)

```bash
pip install -r src/bag2rgbdepth/requirements.txt   # rosbags, numpy, opencv
```

### Live ROS nodes (Python / C++)

```bash
cd Bag_to_Depth/
catkin_make
source devel/setup.bash
```

---

## How synchronization works

RGB and depth come from separate topics and are **not** published at the same
instant (different rates, jitter, dropped frames). All tools here pair frames by
their `header.stamp`. A pair is kept only when the two frames are each other's
nearest neighbour and within `--max-dt` / `slop` (default 20 ms). Both frames of a
pair are saved with **the same index**, and every pair is listed with both stamps
in `associations.csv`, so `rgb/frame42` and `depth/dframe42` always belong together.

> Older versions saved each stream with its own counter, so `frameN` and
> `dframeN` drifted apart. The C++ node also never saved anything because its
> RGB and depth callbacks waited on each other.

---

## Usage

### Option A: Offline extraction straight from the bag (recommended)

Reads the bag file directly: no `roscore`, no `rosbag play`, and no dropped
frames. Works with ROS1 `.bag` and ROS2 bags/`.mcap`.

```bash
# one bag -> recording_rgbd/ next to it
python3 src/bag2rgbdepth/scripts/bag2rgbd.py recording.bag

# every bag under these folders, into /data/out/<bag name>/
python3 src/bag2rgbdepth/scripts/bag2rgbd.py session1/ session2/ -o /data/out

# see which topics a bag has
python3 src/bag2rgbdepth/scripts/bag2rgbd.py recording.bag --list-topics
```

Useful options: `--rgb-topic`, `--depth-topic` (auto-detected by default),
`--max-dt 0.01`, `--use-bag-time` (pair by record time if header stamps are
missing or broken), `--rgb-format png`, `--no-npy`, `--no-preview`.

Batch wrapper (processes every bag under the current directory):
```bash
cd /path/to/bag/folders
bash /path/to/scripts/truedepthandrgb_sync.sh            # or: ... dir1 dir2 --max-dt 0.01
```

---

### Option B: Live synchronized grabber (Python)

For a live camera, or if you must go through `rosbag play`:

```bash
# Terminal 1
roscore
# Terminal 2: start the grabber FIRST
python3 grabrgbdepth.py /output/rgb /output/depth _slop:=0.02
# Terminal 3
rosbag play recording.bag
```

Private params: `_rgb_topic`, `_depth_topic`, `_slop`, `_queue_size`,
`_skip_duplicates:=true` (skips a pair only if *both* images are unchanged).

`grabrgb.py` / `grabdepth.py` grab a single stream and are not synchronized.

---

### Option C: C++ ROS node (synchronized)

```bash
# Terminal 1
roslaunch bag2rgbdepth extractbag_to_rgbd.launch out:=/path/to/output slop:=0.02
# Terminal 2
rosbag play recording.bag
```

Writes `rgb/rgb_N.jpg`, `depth/depth_N.png` (16-bit mm) and `associations.csv`.

---

## Output structure

`bag2rgbd.py` writes, per bag:

```
recording_rgbd/
  associations.csv   <- index, rgb_stamp, depth_stamp, dt_ms, rgb_file, depth_file
  rgb/
    frame0.jpg       <- BGR color image
    frame0.npy       <- uint8 BGR array
  depth/
    dframe0.png      <- 16-bit depth in mm (lossless)
    dframe0.npy      <- uint16 depth in mm
    dframe0.jpg      <- 8-bit normalized preview (for viewing only)
```

`32FC1` depth (metres) is converted to uint16 millimetres; NaN becomes 0.

---

## ROS topics

The defaults match a standard OpenNI camera. `bag2rgbd.py` also auto-detects
RealSense-style topics (`/camera/color/image_raw`,
`/camera/aligned_depth_to_color/image_raw`) and `CompressedImage` /
`compressedDepth` topics.

| Topic | Type | Description |
|---|---|---|
| `/camera/rgb/image_raw` | `sensor_msgs/Image` | Color stream |
| `/camera/depth_registered/image_raw` | `sensor_msgs/Image` | Registered depth stream |

---

## Tests

```bash
pip install -r src/bag2rgbdepth/requirements.txt
pytest src/bag2rgbdepth/test
```

The tests write synthetic bags (30 Hz RGB, 15 Hz depth, jitter, dropped frames)
and check that every saved pair really comes from matching timestamps.
