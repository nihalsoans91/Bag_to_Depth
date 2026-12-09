#!/usr/bin/env python3
"""Live, timestamp-synchronized RGB + depth grabber (ROS1 node).

Prefer ``bag2rgbd.py`` for bag files: it reads the bag directly and cannot drop
frames. Use this node when grabbing from a live camera, or when you must go
through ``rosbag play``. In that case start this node first and then
``rosbag play`` (ideally with ``--clock`` and ``use_sim_time``).

RGB and depth are paired with message_filters.ApproximateTimeSynchronizer on
header.stamp, and each pair is saved under the same index:
    <rgb_folder>/frameN.{jpg,npy}  <->  <depth_folder>/dframeN.{png,npy,jpg}
A pairs.csv with both stamps is written to the depth folder.

Usage: grabrgbdepth.py <rgb_folder> <depth_folder>
       [_rgb_topic:=...] [_depth_topic:=...] [_slop:=0.02] [_skip_duplicates:=false]
"""

import csv
import os
import sys

import cv2
import message_filters
import numpy as np
import rospy
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image

# 4K RGB frames are ~25 MB; the rospy default 64 KB receive buffer causes
# huge latency and dropped messages with image topics.
BUFF_SIZE = 2 ** 26


def depth_to_mm(depth, encoding):
    """Depth as uint16 millimetres. 32FC1 is metres (NaN = invalid)."""
    if encoding == "32FC1":
        mm = np.nan_to_num(depth, nan=0.0, posinf=0.0, neginf=0.0) * 1000.0
        return np.clip(np.rint(mm), 0, 65535).astype(np.uint16)
    return np.asarray(depth, dtype=np.uint16)


def depth_preview(depth_mm):
    max_val = int(depth_mm.max()) if depth_mm.size else 0
    if max_val == 0:
        return np.zeros(depth_mm.shape, np.uint8)
    return (depth_mm.astype(np.float32) * (255.0 / max_val)).astype(np.uint8)


class SyncGrabber:
    def __init__(self, rgb_folder, depth_folder):
        self.rgb_folder = rgb_folder
        self.depth_folder = depth_folder
        self.bridge = CvBridge()
        self.index = 0
        self.prev = None
        self.skip_duplicates = rospy.get_param("~skip_duplicates", False)

        self.csv_file = open(os.path.join(depth_folder, "pairs.csv"), "w", newline="")
        self.csv = csv.writer(self.csv_file)
        self.csv.writerow(["index", "rgb_stamp", "depth_stamp", "dt_ms"])

        rgb_topic = rospy.get_param("~rgb_topic", "/camera/rgb/image_raw")
        depth_topic = rospy.get_param("~depth_topic", "/camera/depth_registered/image_raw")
        slop = rospy.get_param("~slop", 0.02)
        queue = rospy.get_param("~queue_size", 30)

        rgb_sub = message_filters.Subscriber(rgb_topic, Image, buff_size=BUFF_SIZE,
                                             queue_size=queue)
        depth_sub = message_filters.Subscriber(depth_topic, Image, buff_size=BUFF_SIZE,
                                               queue_size=queue)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [rgb_sub, depth_sub], queue_size=queue, slop=slop)
        self.sync.registerCallback(self.callback)
        rospy.loginfo("Syncing %s + %s (slop %.3fs) -> %s, %s",
                      rgb_topic, depth_topic, slop, rgb_folder, depth_folder)

    def callback(self, rgb_msg, depth_msg):
        try:
            rgb = self.bridge.imgmsg_to_cv2(rgb_msg, "bgr8")
            depth = self.bridge.imgmsg_to_cv2(depth_msg, "passthrough")
        except CvBridgeError as e:
            rospy.logerr("cv_bridge error: %s", e)
            return
        depth_mm = depth_to_mm(depth, depth_msg.encoding)

        # Duplicate check on the *pair*, so the two streams never go out of step.
        if self.skip_duplicates and self.prev is not None \
                and np.array_equal(self.prev[0], rgb) and np.array_equal(self.prev[1], depth_mm):
            return
        self.prev = (rgb, depth_mm)

        n = self.index
        rgb_base = os.path.join(self.rgb_folder, "frame{}".format(n))
        depth_base = os.path.join(self.depth_folder, "dframe{}".format(n))
        cv2.imwrite(rgb_base + ".jpg", rgb)
        np.save(rgb_base + ".npy", rgb)
        cv2.imwrite(depth_base + ".png", depth_mm)  # lossless 16-bit
        np.save(depth_base + ".npy", depth_mm)
        cv2.imwrite(depth_base + ".jpg", depth_preview(depth_mm))

        rs, ds = rgb_msg.header.stamp, depth_msg.header.stamp
        self.csv.writerow([n, "{}.{:09d}".format(rs.secs, rs.nsecs),
                           "{}.{:09d}".format(ds.secs, ds.nsecs),
                           "{:.3f}".format((ds - rs).to_sec() * 1e3)])
        self.csv_file.flush()
        self.index += 1
        rospy.loginfo_throttle(2.0, "Saved %d synchronized pairs" % self.index)

    def close(self):
        self.csv_file.close()


if __name__ == "__main__":
    argv = rospy.myargv(sys.argv)
    if len(argv) < 3:
        print("Usage: grabrgbdepth.py <rgb_folder> <depth_folder>")
        sys.exit(1)
    rgb_folder, depth_folder = argv[1], argv[2]
    os.makedirs(rgb_folder, exist_ok=True)
    os.makedirs(depth_folder, exist_ok=True)

    rospy.init_node("grabrgbdepth")
    grabber = SyncGrabber(rgb_folder, depth_folder)
    rospy.on_shutdown(grabber.close)
    rospy.spin()
    rospy.loginfo("Done. Saved %d synchronized RGB+depth pairs.", grabber.index)
